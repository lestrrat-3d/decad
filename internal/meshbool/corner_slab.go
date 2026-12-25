package meshbool

import (
	"context"
	"math"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// maxSlidCorners is the most slid corners FacetSlabs reads: it compares each with every other.
const maxSlidCorners = 512

// maxRimFacets is the most long facets at the new rim that FacetSlabs reads. Each reading searches the operand's facets
// near the facet, about 40 µs, so 512 of them cost at most about 20 ms. In a measured chain of 27 joins along one curved
// wall a join had about 230 long facets and took about 250 ms. A result with more is left at its vertex bounds.
const maxRimFacets = 512

// longRimFacet is how many times the largest bound of its corners a facet at the rim must be long for FacetSlabs to read
// it. A pierce uses the slab only far from the rim's vertices, which a shorter facet has no room for: of the 2261 slabs
// that the pierces of that chain used, 2255 were on facets at least 128 times as long.
const longRimFacet = 128

const (
	// minFloatNormal is the least length of a facet's cross product whose float components offPlane reads: a shorter one
	// may have lost digits to underflow.
	minFloatNormal = 0x1p-900
	// maxFloatShare is the largest part of offPlane's bound that may be the rounding of a float reading.
	maxFloatShare = 0x1p-16
)

// FacetSlab states how far the true piece of a held facet lies at most from the facet's own plane (Half), and how far each
// of its points lies at most from some point of the facet (Reach). A plane that turns moves a point of the piece by its
// distance from the facet times the sine of the turn, so no later step can carry Half without Reach.
type FacetSlab struct{ Half, Reach float64 }

// Carried is the slab after a map that stretches a length by at most stretch and keeps a flat facet flat. tri is the
// image of the facet, each corner rounded by at most round. Rounding also turns the facet's plane, and turns the plane
// of a thin facet far (agent-docs/faceted-vertex-bounds-design.md §3.2.4).
func (s FacetSlab) Carried(tri [3]r3.Vec, stretch, round float64) FacetSlab {
	reach := proofbound.ProductUpper(s.Reach, stretch)
	out := FacetSlab{Half: proofbound.ProductUpper(s.Half, stretch), Reach: proofbound.AbsSumUpper(reach, round)}
	if round > 0 {
		out.Half = proofbound.AbsSumUpper(out.Half, round, proofbound.ProductUpper(reach, planeTurn(tri, round)))
	}
	out.Half = min(out.Half, out.Reach)
	return out
}

// Moved is the slab where the true piece itself lies up to by away from the one s states, and the facet stays.
func (s FacetSlab) Moved(by float64) FacetSlab {
	return FacetSlab{Half: proofbound.AbsSumUpper(s.Half, by), Reach: proofbound.AbsSumUpper(s.Reach, by)}
}

// planeTurn bounds the sine of the angle between the plane of tri and the plane of a triangle whose corners each lie within
// round of tri's. With u and v two edges of tri, the cross product of the other triangle's edges differs from u × v by at
// most e = 2·round·(|u| + |v|) + 4·round², so the sine is at most e / |u × v|.
func planeTurn(tri [3]r3.Vec, round float64) float64 {
	edges := [3]proof.DyV3{proofbound.HeldDelta(tri[1], tri[0]), proofbound.HeldDelta(tri[2], tri[1]), proofbound.HeldDelta(tri[0], tri[2])}
	// Any two edges span the same cross product, up to its sign.
	lengths := [3]float64{proofbound.DvLenUpper(edges[0]), proofbound.DvLenUpper(edges[1]), proofbound.DvLenUpper(edges[2])}
	sum := min(proofbound.AbsSumUpper(lengths[0], lengths[1]), proofbound.AbsSumUpper(lengths[1], lengths[2]),
		proofbound.AbsSumUpper(lengths[2], lengths[0]))
	least, _ := proof.DvNormBounds(proof.DvCross(edges[0], edges[1]))
	twice := proofbound.ProductUpper(2, round)
	return min(1, proofbound.DivUpper(proofbound.AbsSumUpper(proofbound.ProductUpper(twice, sum),
		proofbound.ProductUpper(twice, twice)), least))
}

// FacetSlabs returns, for each facet of a result of bm and other, how far its true piece lies at most from its own plane,
// or nil where no facet gains over its vertex bounds. A corner that slid along the rim stays on the true surface of each
// of its faces, so it leaves the plane of a facet by far less than it moved. A vertex of the rim does the same: its bound
// says how far along the face the true rim may lie, and the face itself stays where the operand's facets hold it
// (agent-docs/faceted-vertex-bounds-design.md §3.2.4). ctx only ends the reads.
func (bm *BoolMesh) FacetSlabs(ctx context.Context, other *BoolMesh, out *StitchedMesh) ([]FacetSlab, error) {
	if bm.DecidedBound != nil || other.DecidedBound != nil {
		return nil, nil
	}
	free := func(int) error { return nil }
	pair := [2]*cornerMesh{{ctx: ctx, bm: bm, charge: free}, {ctx: ctx, bm: other, charge: free}}
	side, facet := map[int]int{}, map[int]int{}
	for k, m := range pair {
		for i, src := range m.bm.Src {
			side[src], facet[src] = k, i
		}
	}
	read := map[int]bool{}
	exact := func(src int) bool {
		held, seen := read[src]
		if i, known := facet[src]; known && !seen {
			held = pair[side[src]].bm.exactSlab(i)
			read[src] = held
		}
		return held
	}
	faceOf := func(t int) (int, [2]int, bool) {
		k, known := side[out.Src[t]]
		if !known {
			return 0, [2]int{}, false
		}
		return k, [2]int{k, pair[k].bm.faceOf(out.Src[t])}, true
	}
	reach, err := slideReaches(ctx, pair, bm.Corners.Slid, out, faceOf)
	if err != nil {
		return nil, err
	}
	long, err := longRimFacets(ctx, pair, out, exact)
	if err != nil || len(reach) == 0 && len(long) == 0 {
		return nil, err
	}
	slabs, gains := make([]FacetSlab, len(out.Tris)), false
	for t, tri := range out.Tris {
		if t%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		// kept is the bound that stays: outside the long facets at the rim, that of a corner that did not slide.
		full, kept, wide := 0.0, 0.0, 0.0
		for _, v := range tri {
			at := out.VertexBound[v]
			full = max(full, at)
			if r, ok := reach[v]; ok {
				wide = max(wide, r)
			} else if !long[t] {
				kept = max(kept, at)
			}
		}
		slabs[t] = FacetSlab{Half: full, Reach: max(full, wide)}
		if kept >= full {
			continue
		}
		k, face, known := faceOf(t)
		if !known {
			continue
		}
		off := pair[k].offPlane(face[1], [3]r3.Vec{out.Verts[tri[0]], out.Verts[tri[1]], out.Verts[tri[2]]}, slabs[t].Reach, out.Move, full)
		slabs[t].Half = min(full, max(kept, off))
		gains = gains || slabs[t].Half < full
	}
	if !gains {
		return nil, ctx.Err()
	}
	return slabs, ctx.Err()
}

// longRimFacets lists the facets of out that have a vertex on the new rim and are long against the largest bound of their
// corners. A vertex is on the rim where no operand holds it with the bound it has. It lists none where there are more than
// maxRimFacets. A facet whose source face is exact is left out: Slab reads its plane or cylinder when it is asked.
func longRimFacets(ctx context.Context, pair [2]*cornerMesh, out *StitchedMesh, exact func(src int) bool) (map[int]bool, error) {
	var long []int
	own := map[r3.Vec]float64{}
	for t, tri := range out.Tris {
		if t%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		a, b, c := out.VertexBound[tri[0]], out.VertexBound[tri[1]], out.VertexBound[tri[2]]
		full := max(a, b, c)
		if min(a, b, c) >= full {
			continue
		}
		p, q, r := out.Verts[tri[0]], out.Verts[tri[1]], out.Verts[tri[2]]
		if !(max(q.Sub(p).Len(), r.Sub(p).Len(), r.Sub(q).Len()) >= longRimFacet*full) || exact(out.Src[t]) {
			continue
		}
		long = append(long, t)
		own[p], own[q], own[r] = math.Inf(1), math.Inf(1), math.Inf(1)
	}
	if len(long) == 0 {
		return nil, ctx.Err()
	}
	for _, m := range pair {
		for v, p := range m.bm.Verts {
			if at, ok := own[p]; ok {
				own[p] = min(at, m.bm.VertexBound[v])
			}
		}
	}
	rim := map[int]bool{}
	for _, t := range long {
		for _, v := range out.Tris[t] {
			if own[out.Verts[v]] != out.VertexBound[v] {
				rim[t] = true
			}
		}
		if len(rim) > maxRimFacets {
			return nil, ctx.Err()
		}
	}
	return rim, ctx.Err()
}

// slideReaches gives, for each vertex of out that slid along the rim, how far from it the true corner of each of its faces
// lies at most. Corners whose bounds overlap may trade faces, so they are read as one group, and the true corner of a face
// is that of any corner of the group. A group is left out where a true face that comes near it holds no facet at any of
// its vertices: a true corner there may then lie on a face no facet stands for.
func slideReaches(ctx context.Context, pair [2]*cornerMesh, slid map[r3.Vec]bool, out *StitchedMesh, faceOf func(int) (int, [2]int, bool)) (map[int]float64, error) {
	var at, corners []int
	for v, p := range out.Verts {
		if corner, ok := slid[p]; ok {
			at = append(at, v)
			if corner {
				corners = append(corners, v)
			}
		}
	}
	if len(corners) == 0 || len(corners) > maxSlidCorners {
		return nil, ctx.Err()
	}
	apart := func(v, w int) float64 { return out.Verts[v].Sub(out.Verts[w]).Len() * (1 + cornerSlack) }
	meet := func(v, w int) bool {
		return out.Verts[v].Sub(out.Verts[w]).Len()*(1-cornerSlack) <= proofbound.AbsSumUpper(out.VertexBound[v], out.VertexBound[w])
	}
	group := map[int]int{}
	for i, v := range corners {
		if _, ok := group[v]; ok {
			continue
		}
		group[v] = i
		for next := []int{v}; len(next) > 0; {
			w := next[0]
			next = next[1:]
			for _, u := range corners {
				if _, ok := group[u]; !ok && meet(w, u) {
					group[u] = i
					next = append(next, u)
				}
			}
		}
	}
	// A vertex a corner may have passed joins the groups it can meet; two groups it links stay out.
	groupOf := map[int]int{}
	for _, v := range at {
		if g, ok := group[v]; ok {
			groupOf[v] = g
			continue
		}
		found := -1
		for _, w := range corners {
			if g := group[w]; meet(v, w) {
				if found >= 0 && found != g {
					found = -2
					break
				}
				found = g
			}
		}
		if found >= 0 {
			groupOf[v] = found
		}
	}
	held := map[int]map[[2]int]bool{}
	for t, tri := range out.Tris {
		_, face, known := faceOf(t)
		for _, v := range tri {
			if g, ok := groupOf[v]; ok && known {
				if held[g] == nil {
					held[g] = map[[2]int]bool{}
				}
				held[g][face] = true
			}
		}
	}
	reach, refused := map[int]float64{}, map[int]bool{}
	for _, v := range at {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		g, ok := groupOf[v]
		if !ok || refused[g] {
			continue
		}
		far := out.VertexBound[v]
		for _, w := range corners {
			if group[w] == g {
				far = max(far, proofbound.AbsSumUpper(apart(v, w), out.VertexBound[w]))
			}
		}
		reach[v] = far
		for k, m := range pair {
			for _, f := range m.near(out.Verts[v], proofbound.AbsSumUpper(out.VertexBound[v], out.Move)) {
				refused[g] = refused[g] || !held[g][[2]int{k, m.bm.trueFace(f)}]
			}
		}
	}
	for v := range reach {
		if refused[groupOf[v]] {
			delete(reach, v)
		}
	}
	return reach, ctx.Err()
}

// rimSlab is contactSlab with CornerSlab.
func (bm *BoolMesh) rimSlab(i int) float64 {
	slab := bm.contactSlab(i)
	if bm.CornerSlab != nil {
		slab = min(slab, bm.CornerSlab[i])
	}
	return slab
}

// offPlane bounds how far the true piece of the held facet tri, on the true face face, lies from tri's plane, where each
// of its points x is within beta of a point q of tri. x is in the true piece of some facet f of face, at most f's slab s
// from f's plane. With n the normal of tri and phi the angle between the planes, both of these bound n·(x − q):
//
//   - x is within f's bound d of a point of f, so it is off by s + d·sin(phi) + the largest height of f's corners over tri.
//   - The foot of x on f's plane and the foot of q are both within beta + s of q, and the second at most the largest height h
//     of tri's corners over f's plane away from it, so x is off by s + h + (beta + s)·sin(phi).
//
// Both planes and all six corners are exact. A float reading stands where its rounding, relative to the coordinates of
// both triangles, is a negligible part of the bound. Otherwise the heights and the sine are exact and rounded up, so a
// large source facet cannot hide the distance. The reading ends once it reaches limit, where it is of no more use.
func (m *cornerMesh) offPlane(face int, tri [3]r3.Vec, beta, move, limit float64) float64 {
	plane, ok := slabPlaneThrough(tri[0], tri[1], tri[2])
	if !ok {
		return math.Inf(1)
	}
	// plane.n is exact, because on a thin facet a rounded cross product may point far off. A normal too short to round
	// well leaves the float reading out.
	normal := dyadicVec(plane.n)
	n, long := normal.Normalize()
	long = long && normal.Len() > minFloatNormal
	height := func(n, on r3.Vec, corners [3]r3.Vec) float64 {
		return max(math.Abs(n.Dot(corners[0].Sub(on))), math.Abs(n.Dot(corners[1].Sub(on))), math.Abs(n.Dot(corners[2].Sub(on))))
	}
	box := growBox([2]r3.Vec{
		{X: min(tri[0].X, tri[1].X, tri[2].X), Y: min(tri[0].Y, tri[1].Y, tri[2].Y), Z: min(tri[0].Z, tri[1].Z, tri[2].Z)},
		{X: max(tri[0].X, tri[1].X, tri[2].X), Y: max(tri[0].Y, tri[1].Y, tri[2].Y), Z: max(tri[0].Z, tri[1].Z, tri[2].Z)},
	}, proofbound.AbsSumUpper(beta, move))
	found := m.overlaps(nil, box)
	off, met := 0.0, false
	for _, f := range found {
		if m.bm.trueFace(f) != face {
			continue
		}
		corners, slab, bound := TriCorners(m.bm, f), m.bm.rimSlab(f), m.bm.FacetBound[f]
		reach := proofbound.AbsSumUpper(beta, slab)
		read := func(over, under, sin float64) float64 {
			return proofbound.AbsSumUpper(slab, move, min(proofbound.AbsSumUpper(over, proofbound.ProductUpper(bound, sin)),
				proofbound.AbsSumUpper(under, proofbound.ProductUpper(reach, sin))))
		}
		by, rounding := math.Inf(1), 0.0
		if source := m.bm.Norms[f].Vec(); long && source.Len() > minFloatNormal {
			if u, ok := source.Normalize(); ok {
				rounding = 8 * cornerSlack * max(triScale(tri), triScale(corners))
				by = read(height(n, tri[0], corners)+rounding, height(u, corners[0], tri)+rounding, n.Cross(u).Len()+cornerSlack)
			}
		}
		if by <= off || TriTriDistanceExceeds(tri, corners, proofbound.AbsSumUpper(beta, bound, move)) {
			continue
		}
		if !(rounding <= by*maxFloatShare) || proofbound.IsNonFinite(by) {
			on, ok := slabPlaneThrough(corners[0], corners[1], corners[2])
			if !ok {
				return math.Inf(1)
			}
			by = read(plane.farthestOf(corners), on.farthestOf(tri), plane.sine(on))
		}
		off, met = max(off, by), true
		if off >= limit {
			return off
		}
	}
	if !met {
		return math.Inf(1)
	}
	return off
}
