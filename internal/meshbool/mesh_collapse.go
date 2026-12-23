package meshbool

import (
	"context"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/edgetable"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// This file removes the collapsed facets of a rounded stitched mesh
// (mesh_stitch.go). A collapsed facet has three distinct held corners on one
// line, or within flatUlps float steps of one. On one line it has no plane, so
// no later Boolean can read the mesh as an operand (operand_prep.go). Off it by
// less than the rounding, its side of the line is the rounding's choice, and it
// can cross the facet beside it. A sliver along an edge rounds to a row of
// them.
//
// This is part of building a mesh whose facets have planes. It reads one facet
// and its neighbour at a time and does not check that the held mesh is embedded
// (StitchedMesh.Held).

// splitCollapsed removes, in place, the collapsed facets of m. The middle
// corner of such a facet lies on its longest edge, so the neighbour across that
// edge is split there into two facets, which take the neighbour's source. No
// vertex moves. The held surface stays the same point set around a facet on one
// line, and moves by at most the split's lift around one off it. A facet whose
// split would repeat an edge or make another collapsed facet stays. The caller
// charges the returned splits to the vertex bounds (chargeSplits).
func splitCollapsed(ctx context.Context, m *StitchedMesh) ([]facetSplit, error) {
	// The facets on one line go first, so a facet just off one never blocks them.
	var splits []facetSplit
	var edges *edgetable.Table
	for _, near := range []bool{false, true} {
		var collapsed []int
		for t, tri := range m.Tris {
			if t%256 == 0 {
				if err := ctx.Err(); err != nil {
					return nil, err
				}
			}
			if m.collapsed(tri, near) {
				collapsed = append(collapsed, t)
			}
		}
		if len(collapsed) == 0 {
			continue
		}
		if edges == nil {
			edges = edgetable.New(3 * len(m.Tris))
			for t, tri := range m.Tris {
				for k := range 3 {
					edges.Set(tri[k], tri[(k+1)%3], t)
				}
			}
		}
		// Each split leaves one collapsed facet fewer, so the passes end. A facet
		// of a row may have to wait until its neighbour in the row is gone.
		for changed := true; changed; {
			changed = false
			left := collapsed[:0]
			for i, t := range collapsed {
				if i%256 == 0 {
					if err := ctx.Err(); err != nil {
						return nil, err
					}
				}
				// An earlier split may have replaced the facet at t.
				if !m.collapsed(m.Tris[t], near) {
					continue
				}
				if s, ok := m.splitNeighbour(t, edges, near); ok {
					splits = append(splits, s)
					changed = true
					continue
				}
				left = append(left, t)
			}
			collapsed = left
		}
	}
	return splits, nil
}

// RoundedMesh is a held mesh that a rounding, such as a placement's, moved.
// Moved marks the vertices that differ from the exact points they stand for.
// Allow, when not nil, is the distance each vertex's bound already allows its
// rounding to move it, zero for a vertex that did not move.
type RoundedMesh struct {
	Verts       []r3.Vec
	Tris        [][3]int
	Src         []int
	VertexBound []float64
	Moved       []bool
	Allow       []float64
}

// RebuildRounded gives every facet of m a plane, as the stitch does for a
// Boolean's rounding: vertices with one float position become one, the facets
// that collapse under that weld drop, and splitCollapsed removes the rest.
//
// It also welds an edge the rounding can no longer keep apart from its
// neighbours: one no longer than half the Allow of the vertex it moves
// (shortEdgeHosts). Two such corners are often one exact point a Boolean
// rounded twice, and the sliver between them folds when a placement rounds them
// again. The moved vertex stays within the distance its bound already allows.
// When that weld is refused, the rebuild runs without it.
//
// changed is false, and m is returned as it is, when every facet already has a
// plane and no edge is that short, and also when the weld would leave a boundary
// that does not close, would join two fans of facets at one vertex or would
// remove a whole component. That rounding folded the mesh, which verification
// reports from the unwelded vertices, so the rebuild refuses nothing. A changed
// result shares no slice with m.
func RebuildRounded(ctx context.Context, m RoundedMesh) (RoundedMesh, bool, error) {
	hosts, short, err := shortEdgeHosts(ctx, m)
	if err != nil {
		return m, false, err
	}
	if short {
		out, changed, err := rebuildWelded(ctx, m, hosts)
		if err != nil || changed {
			return out, changed, err
		}
	}
	probe := &StitchedMesh{Verts: m.Verts}
	for t, tri := range m.Tris {
		if t%256 == 0 {
			if err := ctx.Err(); err != nil {
				return m, false, err
			}
		}
		if probe.collapsed(tri, true) {
			return rebuildWelded(ctx, m, nil)
		}
	}
	return m, false, nil
}

// shortEdgeHosts returns, for each vertex, the vertex whose position it takes:
// itself, or the lower end of an edge no longer than half its Allow. A vertex
// that takes a position hosts none and the reverse, so no chain of short edges
// moves a vertex further than its own edge. short reports whether any vertex
// moves.
func shortEdgeHosts(ctx context.Context, m RoundedMesh) ([]int, bool, error) {
	if m.Allow == nil {
		return nil, false, nil
	}
	var hosts []int
	var taken []bool
	for t, tri := range m.Tris {
		if t%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, false, err
			}
		}
		for k, a := range tri {
			b := tri[(k+1)%3]
			lo, hi := min(a, b), max(a, b)
			d := m.Verts[hi].Sub(m.Verts[lo])
			limit := m.Allow[hi] / 2
			// The per-coordinate test skips the length of almost every edge.
			if math.Abs(d.X) > limit || math.Abs(d.Y) > limit || math.Abs(d.Z) > limit ||
				d.Len() > limit || limit == 0 {
				continue
			}
			if hosts == nil {
				hosts, taken = make([]int, len(m.Verts)), make([]bool, len(m.Verts))
				for i := range hosts {
					hosts[i] = i
				}
			}
			if hosts[hi] != hi || taken[hi] || hosts[lo] != lo {
				continue
			}
			hosts[hi], taken[lo] = lo, true
		}
	}
	return hosts, hosts != nil, nil
}

// rebuildWelded welds m's vertices by the float position each takes, which is
// its host's when hosts is not nil, and removes the facets that collapse.
func rebuildWelded(ctx context.Context, m RoundedMesh, hosts []int) (RoundedMesh, bool, error) {
	var out RoundedMesh
	at := make(map[r3.Vec]int, len(m.Verts))
	remap := make([]int, len(m.Verts))
	welded := make(map[int]map[int][]int)
	for i, v := range m.Verts {
		if hosts != nil {
			v = m.Verts[hosts[i]]
		}
		j, ok := at[v]
		if !ok {
			j = len(out.Verts)
			at[v] = j
			out.Verts = append(out.Verts, v)
			out.VertexBound = append(out.VertexBound, m.VertexBound[i])
			out.Moved = append(out.Moved, m.Moved[i])
			if m.Allow != nil {
				out.Allow = append(out.Allow, m.Allow[i])
			}
		} else {
			out.VertexBound[j] = max(out.VertexBound[j], m.VertexBound[i])
			out.Moved[j] = true
			welded[j] = map[int][]int{}
		}
		remap[i] = j
	}
	dropped := make([]bool, len(m.Tris))
	for t, tri := range m.Tris {
		a, b, c := remap[tri[0]], remap[tri[1]], remap[tri[2]]
		if a == b || b == c || c == a {
			dropped[t] = true
			continue
		}
		out.Tris = append(out.Tris, [3]int{a, b, c})
		out.Src = append(out.Src, m.Src[t])
	}
	if len(out.Tris) == 0 {
		return m, false, nil
	}
	if err := RefuseWeldedAwayComponent(ctx, m.Tris, dropped); err != nil {
		return m, false, ctx.Err()
	}
	if !stitchEdgesPaired(out.Tris, edgetable.New(3*len(out.Tris))) || weldPinches(out.Tris, welded) {
		return m, false, nil
	}
	stitched := &StitchedMesh{Verts: out.Verts, Tris: out.Tris, Src: out.Src}
	splits, err := splitCollapsed(ctx, stitched)
	if err != nil {
		return m, false, err
	}
	chargeSplits(splits, out.VertexBound)
	for _, s := range splits {
		out.Moved[s.middle] = true
	}
	return out, true, nil
}

// facetSplit is one split: the corner both halves share, the corners of the
// facet that was split, and how far the split moved the held surface.
type facetSplit struct {
	middle int
	around [3]int
	lift   float64
}

// chargeSplits raises the bound of each split's middle corner to the bounds of
// the split facet's corners, plus the split's lift. A facet's true piece lies
// within the largest bound of its corners, and each half has lost one of the
// split facet's corners.
func chargeSplits(splits []facetSplit, vertexBound []float64) {
	for _, s := range splits {
		for _, v := range s.around {
			vertexBound[s.middle] = max(vertexBound[s.middle], vertexBound[v])
		}
		if s.lift > 0 {
			vertexBound[s.middle] = proofbound.AbsSumUpper(vertexBound[s.middle], s.lift)
		}
	}
}

// maxLift is the largest lift of splits.
func maxLift(splits []facetSplit) float64 {
	out := 0.0
	for _, s := range splits {
		out = max(out, s.lift)
	}
	return out
}

// flatUlps is how many float steps of a facet's largest coordinate its middle
// corner may sit from its longest edge for the facet to count as collapsed.
// Rounding three points of one line moves each by at most half a step per
// coordinate.
const flatUlps = 2

// collapsed reports whether the distinct held corners of tri lie on one line,
// or, when near is set, within flatUlps float steps of one.
func (m *StitchedMesh) collapsed(tri [3]int, near bool) bool {
	lift, ok := m.flatness(tri)
	return ok && (near || lift == 0)
}

// flatness reports whether tri is collapsed, and a bound on the distance of its
// middle corner from its longest edge: zero when the three lie on one line. A
// facet off one line counts only when its middle corner stands clear of both
// ends.
func (m *StitchedMesh) flatness(tri [3]int) (float64, bool) {
	// Only a needle can lie this close to one line, so the float reading answers
	// for every other facet.
	k, needle := needleEdge(m.Verts, tri)
	if !needle {
		return 0, false
	}
	normal := proof.XtriangleNormal(proof.XptOf(m.Verts[tri[0]]), proof.XptOf(m.Verts[tri[1]]), proof.XptOf(m.Verts[tri[2]]))
	if zeroXpt(normal) {
		return 0, true
	}
	u, w := m.Verts[tri[k]], m.Verts[tri[(k+1)%3]]
	scale := 0.0
	for _, i := range tri {
		p := m.Verts[i]
		scale = max(scale, math.Abs(p.X), math.Abs(p.Y), math.Abs(p.Z))
	}
	limit := flatUlps * proofbound.UlpOf(scale)
	// A facet with a short edge is as thin without any corner inside an edge,
	// and no split removes it.
	b := m.Verts[tri[(k+2)%3]]
	if min(b.Sub(u).Len(), b.Sub(w).Len()) <= 4*limit {
		return 0, false
	}
	// height^2 = |normal|^2 / |w-u|^2, compared exactly against limit^2.
	square := func(x, y, z, w *big.Int) *big.Rat {
		sum := new(big.Int)
		for _, c := range []*big.Int{x, y, z} {
			sum.Add(sum, new(big.Int).Mul(c, c))
		}
		return new(big.Rat).SetFrac(sum, new(big.Int).Mul(w, w))
	}
	edge := proof.Xsub(proof.XptOf(w), proof.XptOf(u))
	bound := new(big.Rat).SetFloat64(limit)
	bound.Mul(bound, bound)
	bound.Mul(bound, square(edge.X, edge.Y, edge.Z, edge.W))
	if square(normal.X, normal.Y, normal.Z, normal.W).Cmp(bound) > 0 {
		return 0, false
	}
	return limit, true
}

// middleCorner returns the index of the corner of the collapsed facet tri that
// lies between the other two, read on the axis along which the corners spread
// the most, where comparing the held floats is exact. Edge lengths would not do:
// two can round to one float.
func (m *StitchedMesh) middleCorner(tri [3]int) int {
	at := func(axis, k int) float64 {
		v := m.Verts[tri[k]]
		return [3]float64{v.X, v.Y, v.Z}[axis]
	}
	axis, spread := 0, -1.0
	for i := range 3 {
		p, q, r := at(i, 0), at(i, 1), at(i, 2)
		if d := max(p, q, r) - min(p, q, r); d > spread {
			axis, spread = i, d
		}
	}
	for k := range 2 {
		p, q, r := at(axis, k), at(axis, k+1), at(axis, (k+2)%3)
		if (q < p) != (r < p) {
			return k
		}
	}
	return 2
}

// splitNeighbour replaces the collapsed facet t and the facet across its
// longest edge by the two halves of that facet.
func (m *StitchedMesh) splitNeighbour(t int, edges *edgetable.Table, near bool) (facetSplit, bool) {
	tri := m.Tris[t]
	k := m.middleCorner(tri)
	b, u, w := tri[k], tri[(k+1)%3], tri[(k+2)%3]
	o, ok := edges.Get(w, u)
	if !ok || o == t {
		return facetSplit{}, false
	}
	d := -1
	for _, v := range m.Tris[o] {
		if v != u && v != w {
			d = v
		}
	}
	if d < 0 || d == b {
		return facetSplit{}, false
	}
	if _, exists := edges.Get(b, d); exists {
		return facetSplit{}, false
	}
	if _, exists := edges.Get(d, b); exists {
		return facetSplit{}, false
	}
	left, right := [3]int{u, d, b}, [3]int{d, w, b}
	if m.collapsed(left, near) || m.collapsed(right, near) {
		return facetSplit{}, false
	}
	lift, _ := m.flatness(tri)
	for _, e := range [][2]int{{u, w}, {w, b}, {b, u}, {w, u}, {u, d}, {d, w}} {
		edges.Delete(e[0], e[1])
	}
	m.Tris[t], m.Tris[o] = left, right
	m.Src[t] = m.Src[o]
	for k := range 3 {
		edges.Set(left[k], left[(k+1)%3], t)
		edges.Set(right[k], right[(k+1)%3], o)
	}
	return facetSplit{middle: b, around: [3]int{u, w, d}, lift: lift}, true
}

// weldPinches reports whether the facets at a welded vertex form more than one
// fan. links holds an empty link for each welded vertex and is filled here. A
// scan of the welded mesh lets facets meet at a shared vertex, so a weld that
// joins two fans would hide their contact.
func weldPinches(tris [][3]int, links map[int]map[int][]int) bool {
	for _, tri := range tris {
		for k, center := range tri {
			link, ok := links[center]
			if !ok {
				continue
			}
			a, b := tri[(k+1)%3], tri[(k+2)%3]
			link[a] = append(link[a], b)
			link[b] = append(link[b], a)
		}
	}
	for _, link := range links {
		var stack []int
		for v := range link {
			stack = append(stack, v)
			break
		}
		seen := make(map[int]bool, len(link))
		for len(stack) > 0 {
			v := stack[len(stack)-1]
			stack = stack[:len(stack)-1]
			if seen[v] {
				continue
			}
			seen[v] = true
			stack = append(stack, link[v]...)
		}
		if len(seen) != len(link) {
			return true
		}
	}
	return false
}
