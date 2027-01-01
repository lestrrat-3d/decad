package meshbool

import (
	"context"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/edgetable"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
)

// This file removes the collapsed facets of a rounded stitched mesh
// (mesh_stitch.go). A collapsed facet has three distinct held corners on one
// line, or within flatUlps float steps of one. On one line it has no plane, so
// no later Boolean can read the mesh as an operand (operand_prep.go). Off it by
// no more than its corners were rounded, its side of the line is the rounding's
// choice, and it can cross the facet beside it. A facet as thin whose corners
// the rounding did not move that far is the geometry the caller asked for, and
// stays. A sliver along an edge rounds to a row of them.
//
// This is part of building a mesh whose facets have planes. It reads one facet
// and its neighbour at a time and does not check that the held mesh is embedded
// (StitchedMesh.Held).

// splitCollapsed removes, in place, the collapsed facets of m. The middle
// corner of such a facet lies on its longest edge, so the neighbour across that
// edge is split there into two facets, which take the neighbour's source. No
// vertex moves. The held surface stays the same point set around a facet on one
// line, and moves by at most the split's lift around one off it. A facet whose
// split would repeat an edge or make another collapsed facet stays, except that
// two facets to remove may swap a longest edge they share. The caller
// charges the returned splits to the vertex bounds (chargeSplits) and to the
// area and volume bounds (splitCharges).
//
// from gives the exact points the held vertices were rounded from. A facet off
// one line is split only when they show that the rounding could have put it
// there; without them no such facet is.
//
// step is called before each facet, exact point and facet to remove is read, on
// every pass.
func splitCollapsed(ctx context.Context, step func() error, m *StitchedMesh, from roundedFrom) ([]facetSplit, error) {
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
			if err := step(); err != nil {
				return nil, err
			}
			if m.collapsed(tri, near) {
				collapsed = append(collapsed, t)
			}
		}
		if near {
			var err error
			if collapsed, err = m.flattenedByRounding(ctx, step, collapsed, from); err != nil {
				return nil, err
			}
		}
		if len(collapsed) == 0 {
			continue
		}
		if edges == nil {
			edges = edgetable.New(3 * len(m.Tris))
			for t, tri := range m.Tris {
				if err := step(); err != nil {
					return nil, err
				}
				for k := range 3 {
					edges.Set(tri[k], tri[(k+1)%3], t)
				}
			}
		}
		flat := make(map[int]bool, len(collapsed))
		for _, t := range collapsed {
			if err := step(); err != nil {
				return nil, err
			}
			flat[t] = true
		}
		// A facet in the way of one to remove goes too, though the rounding did
		// not flatten it: no split of the first ends while the second stands.
		for i := 0; i < len(collapsed); i++ {
			if err := step(); err != nil {
				return nil, err
			}
			if o, ok := m.acrossLongest(collapsed[i], edges); ok && !flat[o] && m.collapsed(m.Tris[o], near) {
				flat[o] = true
				collapsed = append(collapsed, o)
			}
		}
		// A split leaves one collapsed facet fewer, or as many on shorter edges
		// (splitNeighbour), so the passes end. A facet of a row may have to wait
		// until its neighbour in the row is gone.
		for changed := true; changed; {
			changed = false
			left := collapsed[:0]
			for i, t := range collapsed {
				if i%256 == 0 {
					if err := ctx.Err(); err != nil {
						return nil, err
					}
				}
				if err := step(); err != nil {
					return nil, err
				}
				// An earlier split may have replaced the facet at t.
				if !m.collapsed(m.Tris[t], near) {
					continue
				}
				if s, ok := m.splitNeighbour(t, edges, near, flat); ok {
					splits = append(splits, s)
					changed = true
					if !m.collapsed(m.Tris[t], near) {
						continue
					}
				}
				left = append(left, t)
			}
			collapsed = left
		}
	}
	return splits, nil
}

// roundedFrom is what the vertices of a held mesh were rounded from: exact[i]
// is held as vertex remap[i], or as vertex i when remap is nil.
type roundedFrom struct {
	exact []proof.Xpt
	// exactOf is RoundedMesh.ExactOf.
	exactOf func(int) proof.Xpt
	remap   []int
	// drawn is RoundedMesh.Drawn.
	drawn bool
}

// moves returns, for each vertex of the facets listed, an upper bound
// on the distance from it to the furthest exact point it is held for. Each facet
// and exact point it reads calls step first.
func (r roundedFrom) moves(ctx context.Context, step func() error, m *StitchedMesh, facets []int) (map[int]float64, error) {
	out := make(map[int]float64, 3*len(facets))
	for _, t := range facets {
		if err := step(); err != nil {
			return nil, err
		}
		for _, v := range m.Tris[t] {
			out[v] = 0
		}
	}
	for i := range r.sources(m) {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		if err := step(); err != nil {
			return nil, err
		}
		v := i
		if r.remap != nil {
			v = r.remap[i]
		}
		d, wanted := out[v]
		if !wanted {
			continue
		}
		var p proof.Xpt
		if r.exact != nil {
			p = r.exact[i]
		} else {
			p = r.exactOf(i)
		}
		if gap := CoordDistance(p, m.Verts[v]); gap.Sign() > 0 {
			g, _ := gap.Float64()
			out[v] = max(d, proofbound.Radius3D(proofbound.ProvenUpRound(g)))
		}
	}
	return out, nil
}

// sources is the number of vertices that have an exact point, zero where the
// rounding kept none. ExactOf stands for one point per vertex before the remap.
func (r roundedFrom) sources(m *StitchedMesh) int {
	switch {
	case r.exact != nil || r.exactOf == nil:
		return len(r.exact)
	case r.remap != nil:
		return len(r.remap)
	}
	return len(m.Verts)
}

// flattenedByRounding returns those of the nearly flat facets that the rounding
// may have flattened or folded: the middle corner stands no further from the
// longest edge than that corner and the edge moved between them. A point of the
// edge moves no further than one of its ends. In a drawn mesh every nearly flat
// facet is one.
func (m *StitchedMesh) flattenedByRounding(ctx context.Context, step func() error, facets []int, from roundedFrom) ([]int, error) {
	if from.drawn {
		return facets, nil
	}
	if len(facets) == 0 || from.sources(m) == 0 {
		return nil, nil
	}
	moves, err := from.moves(ctx, step, m, facets)
	if err != nil {
		return nil, err
	}
	var out []int
	for _, t := range facets {
		if err := step(); err != nil {
			return nil, err
		}
		tri := m.Tris[t]
		height2, _, ok := m.flatHeight(tri)
		if !ok {
			continue
		}
		k := m.middleCorner(tri)
		reach := proofbound.AbsSumUpper(moves[tri[k]], max(moves[tri[(k+1)%3]], moves[tri[(k+2)%3]]))
		if proofbound.IsNonFinite(reach) || height2.Cmp(squareRat(reach)) > 0 {
			continue
		}
		out = append(out, t)
	}
	return out, nil
}

// squareRat is the exact square of the finite float f.
func squareRat(f float64) *big.Rat {
	r := new(big.Rat).SetFloat64(f)
	return r.Mul(r, r)
}

// RoundedMesh is a held mesh that a rounding, such as a placement's, moved.
// Moved marks the vertices that differ from the exact points they stand for.
// Allow, when not nil, is the distance each vertex's bound already allows its
// rounding to move it, zero for a vertex that did not move.
// Exact, when not nil, is the exact point each vertex was rounded from. Without
// it no facet counts as flattened unless its corners lie on one line.
// Drawn marks a tessellation of exact faces. It chose its own facets, so one
// within flatUlps of a line is never geometry the caller asked for, and counts as
// flattened by the rounding of the corners without any Exact.
// ExactOf, read where Exact is nil, builds vertex v's point. It runs only for a
// corner of a nearly flat facet that asks how far it moved.
// Dropped holds the facets a rebuild's weld collapsed. RebuildRounded sets it
// and does not read it.
type RoundedMesh struct {
	Verts       []r3.Vec
	Tris        [][3]int
	Src         []int
	VertexBound []float64
	Moved       []bool
	Allow       []float64
	Exact       []proof.Xpt
	ExactOf     func(v int) proof.Xpt
	Drawn       bool
	// SplitArea and SplitVolume are set on a rebuilt mesh. They bound the change
	// in surface area and in occupied volume that the splits of nearly flat
	// facets made, and the caller adds them to its own bounds. A weld needs
	// neither, because it stays inside Allow.
	SplitArea, SplitVolume float64
	// SplitLift is the farthest one of those splits moved the held surface.
	SplitLift float64
	Dropped   DroppedFacets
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
// changed is false, and m is returned as it is, when nothing is welded or split:
// every facet already has a plane, or no split of one that lacks it is possible,
// and no edge is that short. The same holds when the weld would leave a boundary
// that does not close, would join two fans of facets at one vertex or would
// remove a whole component, and a short-edge weld is refused as well where it
// would drop a facet no kept one covers (weldUncovers). That rounding folded the mesh, which verification
// reports from the unwelded vertices, so the rebuild refuses nothing. A changed
// result shares no slice with m, and has no Exact.
func RebuildRounded(ctx context.Context, m RoundedMesh) (RoundedMesh, bool, error) {
	return rebuildRounded(ctx, uncharged, m)
}

// uncharged is the step of a caller that keeps no work budget.
func uncharged() error { return nil }

// RebuildRoundedWithin is RebuildRounded that also charges budget one step
// before each vertex, facet, link and split it reads, on every pass of the
// tests, the welds, the checks on a weld and the splits.
func RebuildRoundedWithin(ctx context.Context, budget *proofbound.WorkBudget, m RoundedMesh) (RoundedMesh, bool, error) {
	return rebuildRounded(ctx, budget.Step, m)
}

func rebuildRounded(ctx context.Context, step func() error, m RoundedMesh) (RoundedMesh, bool, error) {
	hosts, short, err := shortEdgeHosts(ctx, step, m)
	if err != nil {
		return m, false, err
	}
	if short {
		out, changed, err := rebuildWelded(ctx, step, m, hosts)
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
		if err := step(); err != nil {
			return m, false, err
		}
		if probe.collapsed(tri, true) {
			return rebuildWelded(ctx, step, m, nil)
		}
	}
	return m, false, nil
}

// shortEdgeHosts returns, for each vertex, the vertex whose position it takes:
// itself, or the lowest of the vertices that short edges join it to. An edge is
// short when it is no longer than half the Allow of its higher end. Vertices
// join one host only when each lies within half its own Allow of it, so no chain
// of short edges moves a vertex further. short reports whether any vertex moves.
// step is called before each facet, vertex and guest is read.
func shortEdgeHosts(ctx context.Context, step func() error, m RoundedMesh) ([]int, bool, error) {
	if m.Allow == nil {
		return nil, false, nil
	}
	within := func(v, host int) bool {
		d := m.Verts[v].Sub(m.Verts[host])
		limit := m.Allow[v] / 2
		// The per-coordinate test skips the length of almost every edge.
		return limit > 0 && math.Abs(d.X) <= limit && math.Abs(d.Y) <= limit && math.Abs(d.Z) <= limit && d.Len() <= limit
	}
	var hosts []int
	// guests lists the vertices that take the position of a host.
	guests := make(map[int][]int)
	for t, tri := range m.Tris {
		if t%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, false, err
			}
		}
		if err := step(); err != nil {
			return nil, false, err
		}
		for k, a := range tri {
			b := tri[(k+1)%3]
			if lo, hi := min(a, b), max(a, b); !within(hi, lo) {
				continue
			}
			if hosts == nil {
				hosts = make([]int, len(m.Verts))
				for i := range hosts {
					if err := step(); err != nil {
						return nil, false, err
					}
					hosts[i] = i
				}
			}
			host, joins := min(hosts[a], hosts[b]), max(hosts[a], hosts[b])
			for range guests[joins] {
				if err := step(); err != nil {
					return nil, false, err
				}
			}
			if host == joins || !within(joins, host) ||
				slices.ContainsFunc(guests[joins], func(v int) bool { return !within(v, host) }) {
				continue
			}
			for _, v := range append(guests[joins], joins) {
				hosts[v] = host
				guests[host] = append(guests[host], v)
			}
			delete(guests, joins)
		}
	}
	return hosts, hosts != nil, nil
}

// roundedHosts is shortEdgeHosts for the rounded corners of a stitched mesh,
// where an edge is short at steps float steps of its corner's largest
// coordinate. short reports whether a corner takes a position other than its own.
func roundedHosts(ctx context.Context, verts []r3.Vec, tris [][3]int, steps float64) (hosts []int, short bool, err error) {
	return movingHosts(ctx, verts, tris, roundedAllow(verts, steps))
}

// needleHosts is roundedHosts at weldUlps steps, and at needleWeldUlps steps for
// the corners beside a needle (needleCorners). short is false where the mesh has
// no such corner.
func needleHosts(ctx context.Context, verts []r3.Vec, tris [][3]int) (hosts []int, short bool, err error) {
	corners, err := needleCorners(ctx, verts, tris)
	if err != nil || len(corners) == 0 {
		return nil, false, err
	}
	return movingHosts(ctx, verts, tris, needleAllow(verts, corners))
}

// needleAllow is the RoundedMesh.Allow of needleHosts over the corners beside a needle.
func needleAllow(verts []r3.Vec, corners map[int]struct{}) []float64 {
	allow := roundedAllow(verts, weldUlps)
	for v := range corners {
		allow[v] = 2 * needleWeldUlps * proofbound.UlpOf(largestCoord(verts[v]))
	}
	return allow
}

// unwritableSide is the length, in millimetres, under which a side leaves a face no STEP reader accepts: it merges the
// side's ends and reads a face with no area.
const unwritableSide = 1e-10

// unwritableUlps is how many float steps of the mesh's largest coordinate a side under unwritableSide may be long and
// still count as rounding. A longer one is a step the caller modelled, and stays.
const unwritableUlps = 64

// unwritableHosts is needleHosts that also joins the corners of each side that those welds leave apart and that is no
// longer than both unwritableSide and unwritableUlps steps. It is nil where the mesh has no such side.
func unwritableHosts(ctx context.Context, verts []r3.Vec, tris [][3]int) ([]int, error) {
	scale := 0.0
	for _, v := range verts {
		scale = max(scale, largestCoord(v))
	}
	limit := min(unwritableSide, unwritableUlps*proofbound.UlpOf(scale))
	short := func(a, b int) bool { return verts[b].Sub(verts[a]).Len() <= limit }
	if !slices.ContainsFunc(tris, func(t [3]int) bool { return short(t[0], t[1]) || short(t[1], t[2]) || short(t[2], t[0]) }) {
		return nil, nil
	}
	corners, err := needleCorners(ctx, verts, tris)
	if err != nil {
		return nil, err
	}
	allow := needleAllow(verts, corners)
	left := map[int]struct{}{}
	for _, tri := range tris {
		for k, a := range tri {
			b := tri[(k+1)%3]
			if short(a, b) && verts[b].Sub(verts[a]).Len() > allow[max(a, b)]/2 {
				left[a], left[b] = struct{}{}, struct{}{}
			}
		}
	}
	if len(left) == 0 {
		return nil, nil
	}
	for v := range left {
		allow[v] = max(allow[v], 2*limit)
	}
	hosts, _, err := movingHosts(ctx, verts, tris, allow)
	return hosts, err
}

// roundedAllow is a RoundedMesh.Allow that makes an edge short at steps float
// steps of its corner's largest coordinate.
func roundedAllow(verts []r3.Vec, steps float64) []float64 {
	allow := make([]float64, len(verts))
	for i, v := range verts {
		allow[i] = 2 * steps * proofbound.UlpOf(largestCoord(v))
	}
	return allow
}

func movingHosts(ctx context.Context, verts []r3.Vec, tris [][3]int, allow []float64) (hosts []int, short bool, err error) {
	hosts, _, err = shortEdgeHosts(ctx, uncharged, RoundedMesh{Verts: verts, Tris: tris, Allow: allow})
	if err != nil {
		return nil, false, err
	}
	for i, host := range hosts {
		if verts[i] != verts[host] {
			return hosts, true, nil
		}
	}
	return nil, false, nil
}

// needleCorners returns the corners of each edge longer than weldUlps float steps
// and no longer than needleWeldUlps of a facet whose height is at most
// needleThinUlps steps. Two chords that cross at a small angle can put their
// crossing that far from the corner both pass within a step of. The facet between
// the two is thinner than the held floats can state, so the rounding may turn it
// over. A corner the plain weld joins to such a corner is returned with it: left
// behind, it would keep the thin facet.
func needleCorners(ctx context.Context, verts []r3.Vec, tris [][3]int) (map[int]struct{}, error) {
	corners := map[int]struct{}{}
	near := func(a, b int, steps float64) bool {
		limit := steps * proofbound.UlpOf(max(largestCoord(verts[a]), largestCoord(verts[b])))
		d := verts[b].Sub(verts[a])
		// The per-coordinate test skips the length of almost every edge.
		return math.Abs(d.X) <= limit && math.Abs(d.Y) <= limit && math.Abs(d.Z) <= limit && d.Len() <= limit
	}
	for t, tri := range tris {
		if t%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		for k, a := range tri {
			b, c := tri[(k+1)%3], tri[(k+2)%3]
			if !near(a, b, needleWeldUlps) || near(a, b, weldUlps) {
				continue
			}
			u, w := verts[b].Sub(verts[a]), verts[c].Sub(verts[a])
			step := proofbound.UlpOf(max(largestCoord(verts[a]), largestCoord(verts[b]), largestCoord(verts[c])))
			if u.Cross(w).Len() > needleThinUlps*step*max(u.Len(), w.Len()) {
				continue
			}
			corners[a], corners[b] = struct{}{}, struct{}{}
		}
	}
	if len(corners) == 0 {
		return corners, nil
	}
	for t, tri := range tris {
		if t%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		for k, a := range tri {
			b := tri[(k+1)%3]
			_, first := corners[a]
			_, second := corners[b]
			if first != second && near(a, b, weldUlps) {
				corners[a], corners[b] = struct{}{}, struct{}{}
			}
		}
	}
	return corners, nil
}

// largestCoord is v's largest coordinate by size.
func largestCoord(v r3.Vec) float64 {
	return max(math.Abs(v.X), math.Abs(v.Y), math.Abs(v.Z))
}

// rebuildWelded welds m's vertices by the float position each takes, which is
// its host's when hosts is not nil, and removes the facets that collapse.
func rebuildWelded(ctx context.Context, step func() error, m RoundedMesh, hosts []int) (RoundedMesh, bool, error) {
	var out RoundedMesh
	at := make(map[r3.Vec]int, len(m.Verts))
	remap := make([]int, len(m.Verts))
	welded := make(map[int]map[int][]int)
	for i, v := range m.Verts {
		if err := step(); err != nil {
			return m, false, err
		}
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
	held := make([][3]int, len(m.Tris))
	for t, tri := range m.Tris {
		if err := step(); err != nil {
			return m, false, err
		}
		a, b, c := remap[tri[0]], remap[tri[1]], remap[tri[2]]
		held[t] = [3]int{a, b, c}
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
	if whole, err := weldsAwayComponent(ctx, step, m.Tris, dropped); err != nil || whole {
		return m, false, err
	}
	if hosts != nil {
		if bare, err := weldUncovers(step, held, dropped); err != nil || bare {
			return m, false, err
		}
	}
	if paired, err := stitchEdgesPairedStep(step, out.Tris, edgetable.New(3*len(out.Tris))); err != nil || !paired {
		return m, false, err
	}
	if pinched, err := weldPinches(step, out.Tris, welded); err != nil || pinched {
		return m, false, err
	}
	stitched := &StitchedMesh{Verts: out.Verts, Tris: out.Tris, Src: out.Src}
	splits, err := splitCollapsed(ctx, step, stitched, roundedFrom{exact: m.Exact, exactOf: m.ExactOf, remap: remap, drawn: m.Drawn})
	if err != nil {
		return m, false, err
	}
	if len(splits) == 0 && len(out.Verts) == len(m.Verts) && len(out.Tris) == len(m.Tris) {
		return m, false, nil
	}
	// The area, volume, vertex and moved passes read every split.
	for range splits {
		if err := step(); err != nil {
			return m, false, err
		}
	}
	out.SplitArea, out.SplitVolume = splitCharges(splits)
	chargeSplits(splits, out.VertexBound)
	for _, s := range splits {
		out.SplitLift = max(out.SplitLift, s.lift)
	}
	out.Dropped = DroppedFacets{Tris: held, Mask: dropped, splits: splits}
	for _, s := range splits {
		out.Moved[s.middle] = true
	}
	return out, true, nil
}

// facetSplit is one split: the corner both halves share, the corners of the
// facet that was split, how far the split moved the held surface, and bounds on
// the surface area and the occupied volume it changed. The last three are zero
// for a facet on one line.
type facetSplit struct {
	middle       int
	around       [3]int
	lift         float64
	area, volume float64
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

// splitCharges bounds the change in surface area and in occupied volume that
// all of splits made together. No split moves a vertex, so the terms add up.
func splitCharges(splits []facetSplit) (float64, float64) {
	area, volume := 0.0, 0.0
	for _, s := range splits {
		if s.lift > 0 {
			area = proofbound.AbsSumUpper(area, s.area)
			volume = proofbound.AbsSumUpper(volume, s.volume)
		}
	}
	return area, volume
}

// chargeLift sets the area and volume bounds of the split s of the facet flat,
// whose middle corner b stands s.lift or less from the edge it shares with the
// facet around. With b on that edge the halves would cover around exactly. Each
// half has b and one other side of around, so lifting b changes its area by at
// most half the lift times that side, and flat's own area is gone. The four
// facets bound the tetrahedron on the corners of both, whose volume is a third
// of around's area times b's distance from its plane.
func (m *StitchedMesh) chargeLift(s *facetSplit, flat [3]int) {
	if s.lift == 0 {
		return
	}
	u, w, d := m.Verts[s.around[0]], m.Verts[s.around[1]], m.Verts[s.around[2]]
	sides := proofbound.AbsSumUpper(
		proofbound.DvLenUpper(proofbound.HeldDelta(d, u)), proofbound.DvLenUpper(proofbound.HeldDelta(w, d)))
	s.area = proofbound.AbsSumUpper(
		proofbound.PerturbedTriangleAreaUpper(m.Verts[flat[0]], m.Verts[flat[1]], m.Verts[flat[2]], 0),
		proofbound.ProductUpper(s.lift/2, sides))
	s.volume = proofbound.SweptVolumeAllow(s.lift, proofbound.PerturbedTriangleAreaUpper(u, w, d, 0))
}

// flatUlps is how many float steps of a facet's largest coordinate its middle
// corner may sit from its longest edge for the facet to count as collapsed.
// Rounding three points of one line moves each by at most half a step per
// coordinate.
const flatUlps = 2

// weldUlps is how many float steps of its corner's largest coordinate an edge
// of the stitched mesh may be long and still be welded away.
const weldUlps = 8

const (
	// needleWeldUlps is weldUlps for an edge of a facet no thicker than
	// needleThinUlps steps. Rim chords cross at angles down to about a thousandth,
	// where one step sideways moves the crossing a thousand steps along.
	needleWeldUlps = 1024
	needleThinUlps = 4
)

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
	_, lift, ok := m.flatHeight(tri)
	return lift, ok
}

// flatHeight is flatness with the exact square of that distance as well.
func (m *StitchedMesh) flatHeight(tri [3]int) (*big.Rat, float64, bool) {
	// Only a needle can lie this close to one line, so the float reading answers
	// for every other facet.
	k, needle := needleEdge(m.Verts, tri)
	if !needle {
		return nil, 0, false
	}
	normal := proof.XtriangleNormal(proof.XptOf(m.Verts[tri[0]]), proof.XptOf(m.Verts[tri[1]]), proof.XptOf(m.Verts[tri[2]]))
	if zeroXpt(normal) {
		return new(big.Rat), 0, true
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
		return nil, 0, false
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
	height2 := square(normal.X, normal.Y, normal.Z, normal.W)
	height2.Quo(height2, square(edge.X, edge.Y, edge.Z, edge.W))
	if height2.Cmp(squareRat(limit)) > 0 {
		return nil, 0, false
	}
	return height2, limit, true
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

// acrossLongest is the facet across the longest edge of the collapsed facet t.
func (m *StitchedMesh) acrossLongest(t int, edges *edgetable.Table) (int, bool) {
	tri := m.Tris[t]
	k := m.middleCorner(tri)
	o, ok := edges.Get(tri[(k+2)%3], tri[(k+1)%3])
	return o, ok && o != t
}

// splitNeighbour replaces the collapsed facet t and the facet across its
// longest edge by the two halves of that facet. A half may be collapsed only
// when the facet across is one of flat, the facets to remove, and the edge is
// its longest too. The edge that takes its place then joins two corners between
// its ends, so it is shorter, and such swaps end.
func (m *StitchedMesh) splitNeighbour(t int, edges *edgetable.Table, near bool, flat map[int]bool) (facetSplit, bool) {
	tri := m.Tris[t]
	k := m.middleCorner(tri)
	b, u, w := tri[k], tri[(k+1)%3], tri[(k+2)%3]
	o, ok := m.acrossLongest(t, edges)
	if !ok {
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
	row := flat[o] && m.collapsed(m.Tris[o], near) && m.Tris[o][m.middleCorner(m.Tris[o])] == d
	if !row && (m.collapsed(left, near) || m.collapsed(right, near)) {
		return facetSplit{}, false
	}
	split := facetSplit{middle: b, around: [3]int{u, w, d}}
	split.lift, _ = m.flatness(tri)
	if row {
		across, _ := m.flatness(m.Tris[o])
		split.lift = proofbound.AbsSumUpper(split.lift, across)
	}
	m.chargeLift(&split, tri)
	for _, e := range [][2]int{{u, w}, {w, b}, {b, u}, {w, u}, {u, d}, {d, w}} {
		edges.Delete(e[0], e[1])
	}
	m.Tris[t], m.Tris[o] = left, right
	m.Src[t] = m.Src[o]
	for k := range 3 {
		edges.Set(left[k], left[(k+1)%3], t)
		edges.Set(right[k], right[(k+1)%3], o)
	}
	return split, true
}

// weldUncovers reports whether the weld of short edges drops a facet that no
// kept facet covers. tris are the facets on their welded corners, and dropped
// marks those with a repeated corner. Such a facet is held as the segment
// between its two corners, or as one point, and each of its exact points lies
// within the rounding bound of a point there. So the bound covers the facet when
// that segment is an edge of a kept facet, or that point a corner of one.
// Otherwise the weld has flattened a thin spike or fin of any height, whose
// tip may be that height away from the surface that is left. step is called
// before each facet is read, on both passes.
func weldUncovers(step func() error, tris [][3]int, dropped []bool) (bool, error) {
	// Each key holds the segment's ends, lower first, equal for a point.
	bare := make(map[[2]int]struct{})
	for t, tri := range tris {
		if err := step(); err != nil {
			return false, err
		}
		if dropped[t] {
			bare[[2]int{min(tri[0], tri[1], tri[2]), max(tri[0], tri[1], tri[2])}] = struct{}{}
		}
	}
	for t, tri := range tris {
		if len(bare) == 0 {
			return false, nil
		}
		if err := step(); err != nil {
			return false, err
		}
		if dropped[t] {
			continue
		}
		for k, a := range tri {
			b := tri[(k+1)%3]
			delete(bare, [2]int{a, a})
			delete(bare, [2]int{min(a, b), max(a, b)})
		}
	}
	return len(bare) > 0, nil
}

// weldPinches reports whether the facets at a welded vertex form more than one
// fan. links holds an empty link for each welded vertex and is filled here. A
// scan of the welded mesh lets facets meet at a shared vertex, so a weld that
// joins two fans would hide their contact. step is called before each facet,
// welded vertex and visit to a link's end.
func weldPinches(step func() error, tris [][3]int, links map[int]map[int][]int) (bool, error) {
	for _, tri := range tris {
		if err := step(); err != nil {
			return false, err
		}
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
		if err := step(); err != nil {
			return false, err
		}
		var stack []int
		for v := range link {
			stack = append(stack, v)
			break
		}
		seen := make(map[int]bool, len(link))
		for len(stack) > 0 {
			if err := step(); err != nil {
				return false, err
			}
			v := stack[len(stack)-1]
			stack = stack[:len(stack)-1]
			if seen[v] {
				continue
			}
			seen[v] = true
			stack = append(stack, link[v]...)
		}
		if len(seen) != len(link) {
			return true, nil
		}
	}
	return false, nil
}

// FlipCollapsed swaps, in place, the longest edge of each facet of one planar face whose corners lie on one line
// within flatUlps float steps of verts, which rounding can turn over; no vertex or boundary edge moves. tris are wound
// alike, chart gives plane coordinates and rot maps them exactly to verts (massmoment.PrismRotation). By exact signs the
// new pair covers the old pair's chart region once and both stored new facets face the face's side, or the pair stays.
func FlipCollapsed(ctx context.Context, verts []r3.Vec, chart func(int) sectionrecord.Point2, rot [3][3]*big.Rat, tris [][3]int) error {
	axis := func(k int) proof.Xpt { return proof.XptFromRats(rot[0][k], rot[1][k], rot[2][k]) }
	up := proof.Xcross(axis(0), axis(1)) // the side a counterclockwise chart facet faces
	facing := func(tri [3]int) int {
		a, b, c := proof.XptOf(verts[tri[0]]), proof.XptOf(verts[tri[1]]), proof.XptOf(verts[tri[2]])
		return proof.XdotSign(proof.XtriangleNormal(a, b, c), up)
	}
	probe := &StitchedMesh{Verts: verts}
	var across map[[2]int]int // each directed edge's facet; built at the first collapsed facet
	side := func(tri [3]int) int {
		a, b, c := chart(tri[0]), chart(tri[1]), chart(tri[2])
		return proof.Orient2Sign(a.U, a.V, b.U, b.V, c.U, c.V)
	}
	put := func(t int) {
		for k := range 3 {
			across[[2]int{tris[t][k], tris[t][(k+1)%3]}] = t
		}
	}
	for again := true; again; {
		again = false
		for t := range tris {
			if t%256 == 0 {
				if err := ctx.Err(); err != nil {
					return err
				}
			}
			if !probe.collapsed(tris[t], true) {
				continue
			}
			if across == nil {
				across = make(map[[2]int]int, 3*len(tris))
				for i := range tris {
					put(i)
				}
			}
			k, _ := needleEdge(verts, tris[t])
			x, y, b := tris[t][k], tris[t][(k+1)%3], tris[t][(k+2)%3]
			n, ok := across[[2]int{y, x}]
			if !ok {
				continue
			}
			d := tris[n][0] + tris[n][1] + tris[n][2] - x - y
			first, second := [3]int{b, x, d}, [3]int{y, b, d}
			s := side(tris[n])
			if s == 0 || side(tris[t]) == -s || side(first) != s || side(second) != s || facing(first) != s || facing(second) != s ||
				probe.collapsed(first, true) || probe.collapsed(second, true) {
				continue
			}
			delete(across, [2]int{x, y})
			delete(across, [2]int{y, x})
			tris[t], tris[n] = first, second
			put(t)
			put(n)
			again = true // a neighbour passed over may now have a facet to swap with
		}
	}
	return nil
}
