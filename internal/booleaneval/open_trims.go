package booleaneval

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// trimOperand is one operand as the open-trim reading takes it: its mesh at its own place, its faces in group order and
// their groups unmoved. move is how far a gap-shifted attempt left the result's facets from these.
type trimOperand struct {
	mesh   *topo.Mesh
	source []int
	faces  []*topo.Face
	groups []facetedrecord.Group
	move   float64
	// prepared names the true surfaces of mesh's facets, nil where mesh is not the prepared one.
	prepared *meshbool.BoolMesh
}

// trimSegment is one held segment between the facets of two flat faces.
type trimSegment struct {
	u, v int
	// m and n are the normals of the two facets.
	m, n r3.Vec
}

// trimReading holds what openTrims reads for one result.
type trimReading struct {
	groups      []facetedrecord.Group
	targets     int
	verts       []r3.Vec
	vertexBound []float64
	// fans lists, per end of a segment, the groups of the facets around it.
	fans      map[int][]int
	clearance *meshbool.EdgeClearance
	dPair     float64
}

// openTrims returns, per pair of flat result groups whose common edges are not proven whole, what their published
// bounds must add: some part of a held edge comes near a boundary that may trim it, away from the edge's own ends. A
// record an operand's edges carry stays. Only edges between two flat faces are read: they alone publish a length
// (agent-docs/faceted-source-retention-design.md §14).
//
// The first operand's faces are the first groups.
func openTrims(ctx context.Context, operands [2]trimOperand, groups []facetedrecord.Group,
	walls meshbool.ThreadWalls, splits meshbool.SplitSurfaces, dPair float64,
	verts []r3.Vec, tris [][3]int, src []int, vertexBound []float64, adj [][]int) ([]facetedrecord.OpenTrim, error) {
	open := map[[2]int]facetedrecord.OpenTrim{}
	offset := 0
	for _, op := range operands {
		facetedrecord.CarriedTrims(open, op.faces, offset)
		offset += len(op.faces)
	}

	normal := func(i int) r3.Vec {
		t := tris[i]
		return verts[t[1]].Sub(verts[t[0]]).Cross(verts[t[2]].Sub(verts[t[0]]))
	}
	segments := map[[2]int][]trimSegment{}
	var pairs [][2]int
	fans := map[int][]int{}
	for i, t := range tris {
		for _, n := range adj[i] {
			if n <= i || src[n] == src[i] || !groups[src[i]].Planar || !groups[src[n]].Planar {
				continue
			}
			var shared []int
			for _, v := range t {
				if slices.Contains(tris[n][:], v) {
					shared = append(shared, v)
				}
			}
			if len(shared) != 2 {
				continue
			}
			pair := [2]int{min(src[i], src[n]), max(src[i], src[n])}
			if _, ok := segments[pair]; !ok {
				pairs = append(pairs, pair)
			}
			segments[pair] = append(segments[pair], trimSegment{u: shared[0], v: shared[1], m: normal(i), n: normal(n)})
			fans[shared[0]], fans[shared[1]] = nil, nil
		}
	}
	if len(pairs) == 0 {
		return facetedrecord.SortedTrims(open), nil
	}
	for i, t := range tris {
		for _, v := range t {
			if fan, ok := fans[v]; ok && !slices.Contains(fan, src[i]) {
				fans[v] = append(fan, src[i])
			}
		}
	}
	r := &trimReading{groups: groups, targets: len(operands[0].faces), verts: verts, vertexBound: vertexBound,
		fans: fans, clearance: trimClearance(operands, groups, walls, splits), dPair: dPair}
	for i, pair := range pairs {
		if i%64 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		if r.whole(pair, segments[pair]) {
			continue
		}
		found, err := r.widen(ctx, pair, segments[pair])
		if err != nil {
			return nil, err
		}
		old := open[pair]
		open[pair] = facetedrecord.OpenTrim{Faces: pair, Length: proofbound.AbsSumUpper(old.Length, found.Length),
			Curve: proofbound.AbsSumUpper(old.Curve, found.Curve)}
	}
	return facetedrecord.SortedTrims(open), nil
}

// trimClearance is the boundary of both operands, as the reading takes it.
func trimClearance(operands [2]trimOperand, groups []facetedrecord.Group, walls meshbool.ThreadWalls,
	splits meshbool.SplitSurfaces) *meshbool.EdgeClearance {
	clearance := &meshbool.EdgeClearance{
		Delta:   make([]float64, len(groups)),
		Surface: make([]meshbool.TrueSurface, len(groups)),
	}
	offset := 0
	for _, op := range operands {
		first := make([]int, len(groups))
		for i := range first {
			first[i] = -1
		}
		for j := len(op.source) - 1; j >= 0; j-- {
			first[op.source[j]] = j
		}
		ids := make([]int, len(op.groups))
		for i := range ids {
			ids[i] = i
		}
		clearance.Meshes = append(clearance.Meshes,
			&meshbool.TrimMesh{Verts: op.mesh.Vertices, Tris: op.mesh.Triangles, Group: op.source})
		surface, _ := trueSurfaces(walls, splits, op.groups, ids, 0)
		for i, f := range op.faces {
			d, ok := op.mesh.FaceBound[f]
			if !ok {
				d = op.mesh.Bound
			}
			if op.move > 0 {
				d = proofbound.AbsSumUpper(d, op.move)
			}
			clearance.Delta[offset+i] = d
			if !groups[offset+i].Planar {
				continue
			}
			clearance.Surface[offset+i] = surface(i)
			if j := first[offset+i]; j >= 0 && op.prepared != nil {
				clearance.Surface[offset+i] = closerSurface(clearance.Surface[offset+i], op.prepared.SurfaceUnder(j))
			}
		}
		offset += len(op.faces)
	}
	return clearance
}

// skip leaves out the groups that do not trim the edges of pair. The boundary that may trim an edge of one operand is
// the other's. A new edge between a face of each is trimmed by any other face of either.
func (r *trimReading) skip(pair [2]int) func(int) bool {
	f, g := pair[0], pair[1]
	if inherited := (f < r.targets) == (g < r.targets); inherited {
		return func(k int) bool { return (k < r.targets) == (f < r.targets) }
	}
	return func(k int) bool { return k == f || k == g }
}

func (r *trimReading) own(pair [2]int, s trimSegment) float64 {
	return r.clearance.Own(pair[0], pair[1], r.verts[s.u], r.verts[s.v], s.m, s.n, r.dPair)
}

// whole reports that every segment of pair stays off the trimming boundary except at the edge's own ends.
func (r *trimReading) whole(pair [2]int, segments []trimSegment) bool {
	skip := r.skip(pair)
	end := func(v int) meshbool.TrimEnd {
		radius := -1.0
		if slices.ContainsFunc(r.fans[v], func(k int) bool { return !skip(k) }) {
			radius = r.vertexBound[v]
		}
		return meshbool.TrimEnd{At: r.verts[v], Radius: radius}
	}
	for _, s := range segments {
		if !r.clearance.Clear(end(s.u), end(s.v), r.own(pair, s), skip) {
			return false
		}
	}
	return true
}

// trimChain is one connected part of a pair's segments.
type trimChain struct {
	length, unproven, past, own, round float64
	kept                               bool
}

// widen reads how far the published figures of pair's edges may be from the true ones. No end has an allowance here.
// Outside the parts within reach of a trimming facet, held edge and true edge agree, so a chain's true length is at
// least its held length less those parts, and at most its held length and how far the reach goes on past its ends.
func (r *trimReading) widen(ctx context.Context, pair [2]int, segments []trimSegment) (facetedrecord.OpenTrim, error) {
	skip := r.skip(pair)
	root := map[int]int{}
	var find func(int) int
	find = func(v int) int {
		up, ok := root[v]
		if !ok || up == v {
			return v
		}
		top := find(up)
		root[v] = top
		return top
	}
	degree := map[int]int{}
	for _, s := range segments {
		degree[s.u]++
		degree[s.v]++
		if a, b := find(s.u), find(s.v); a != b {
			root[a] = b
		}
	}
	chains := map[int]*trimChain{}
	var order []int
	var spans []meshbool.Span
	for i, s := range segments {
		if i%64 == 0 {
			if err := ctx.Err(); err != nil {
				return facetedrecord.OpenTrim{}, err
			}
		}
		c, ok := chains[find(s.u)]
		if !ok {
			c = &trimChain{}
			chains[find(s.u)] = c
			order = append(order, find(s.u))
		}
		p, q := r.verts[s.u], r.verts[s.v]
		own := r.own(pair, s)
		length := q.Sub(p).Len()
		spans = r.clearance.Unproven(spans[:0], p, q, own, skip)
		covered := 0.0
		for _, span := range spans {
			covered += span.Hi - span.Lo
		}
		c.length = proofbound.AbsSumUpper(c.length, length)
		c.unproven = proofbound.AbsSumUpper(c.unproven, proofbound.ProductUpper(covered, length))
		c.own = max(c.own, own)
		c.round = max(c.round, r.clearance.Round(p, q))
		c.kept = c.kept || len(spans) == 0 || spans[0].Lo > 0 || spans[0].Hi < 1
		for _, end := range [2][2]int{{s.u, s.v}, {s.v, s.u}} {
			if degree[end[0]] != 1 {
				continue
			}
			at := r.verts[end[0]]
			u, ok := at.Sub(r.verts[end[1]]).Normalize()
			if !ok {
				continue
			}
			c.past = proofbound.AbsSumUpper(c.past, r.clearance.Walk(at, u, own, r.dPair, skip))
		}
	}
	unproven, past, slope := 0.0, 0.0, 0.0
	curve := 0.0
	for _, key := range order {
		c := chains[key]
		unproven = proofbound.AbsSumUpper(unproven, c.unproven)
		past = proofbound.AbsSumUpper(past, c.past)
		slope = proofbound.AbsSumUpper(slope, proofbound.ProductUpper(2, c.own), c.round)
		// A held point of an unproven run is at most the run away from a kept true point, and a true point past a held
		// end at most the walk away from the held one. With no kept point the true edge may not exist, and the figure
		// holds only where it does: both then lie within the pair's diameter.
		cover := r.dPair
		if c.kept {
			cover = proofbound.AbsSumUpper(max(c.own, c.past, math.Min(c.unproven, c.length)), c.own, c.round)
		}
		curve = max(curve, cover)
	}
	return facetedrecord.OpenTrim{Faces: pair, Length: proofbound.AbsSumUpper(max(unproven, past), slope), Curve: curve}, nil
}

// closerSurface is the one of a face's two stated surfaces that says more: the plane with the smaller uncertainty, or
// the one that states anything.
func closerSurface(tag, prepared meshbool.TrueSurface) meshbool.TrueSurface {
	if prepared == (meshbool.TrueSurface{}) {
		return tag
	}
	if tag.Plane != nil && prepared.Plane != nil && tag.Plane.Uncertainty() <= prepared.Plane.Uncertainty() {
		return tag
	}
	return prepared
}
