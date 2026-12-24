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
// of its faces, so it leaves the plane of a facet by far less than it moved
// (agent-docs/faceted-vertex-bounds-design.md §3.2.4). ctx only ends the reads.
func (bm *BoolMesh) FacetSlabs(ctx context.Context, other *BoolMesh, out *StitchedMesh) ([]FacetSlab, error) {
	if len(bm.Corners.Slid) == 0 || bm.DecidedBound != nil || other.DecidedBound != nil {
		return nil, nil
	}
	free := func(int) error { return nil }
	pair := [2]*cornerMesh{{ctx: ctx, bm: bm, charge: free}, {ctx: ctx, bm: other, charge: free}}
	side := map[int]int{}
	for k, m := range pair {
		for _, src := range m.bm.Src {
			side[src] = k
		}
	}
	faceOf := func(t int) (int, [2]int, bool) {
		k, known := side[out.Src[t]]
		if !known {
			return 0, [2]int{}, false
		}
		return k, [2]int{k, pair[k].bm.faceOf(out.Src[t])}, true
	}
	reach, err := slideReaches(ctx, pair, bm.Corners.Slid, out, faceOf)
	if err != nil || len(reach) == 0 {
		return nil, err
	}
	slabs, gains := make([]FacetSlab, len(out.Tris)), false
	for t, tri := range out.Tris {
		if t%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		full, kept, wide := 0.0, 0.0, 0.0
		for _, v := range tri {
			full = max(full, out.VertexBound[v])
			if r, ok := reach[v]; ok {
				wide = max(wide, r)
			} else {
				kept = max(kept, out.VertexBound[v])
			}
		}
		slabs[t] = FacetSlab{Half: full, Reach: max(full, wide)}
		k, face, known := faceOf(t)
		if !known || kept >= full {
			continue
		}
		off := pair[k].offPlane(face[1], [3]r3.Vec{out.Verts[tri[0]], out.Verts[tri[1]], out.Verts[tri[2]]}, slabs[t].Reach, out.Move)
		slabs[t].Half = min(full, max(kept, off))
		gains = gains || slabs[t].Half < full
	}
	if !gains {
		return nil, ctx.Err()
	}
	return slabs, ctx.Err()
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
				if _, ok := group[u]; !ok && apart(w, u) <= out.VertexBound[w]+out.VertexBound[u] {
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
			if g := group[w]; apart(v, w) <= out.VertexBound[v]+out.VertexBound[w] {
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
func (m *cornerMesh) offPlane(face int, tri [3]r3.Vec, beta, move float64) float64 {
	// The cross product is exact, because on a thin facet a rounded one may point far off.
	n, ok := dyadicVec(proof.DvCross(proofbound.HeldDelta(tri[1], tri[0]), proofbound.HeldDelta(tri[2], tri[0]))).Normalize()
	if !ok {
		return math.Inf(1)
	}
	slack := proofbound.AbsSumUpper(move, 8*cornerSlack*(max(largestCoordinate(tri[0]), largestCoordinate(tri[1]),
		largestCoordinate(tri[2]))+beta))
	height := func(n, on r3.Vec, corners [3]r3.Vec) float64 {
		return max(math.Abs(n.Dot(corners[0].Sub(on))), math.Abs(n.Dot(corners[1].Sub(on))), math.Abs(n.Dot(corners[2].Sub(on))))
	}
	m.plant()
	box := growBox([2]r3.Vec{
		{X: min(tri[0].X, tri[1].X, tri[2].X), Y: min(tri[0].Y, tri[1].Y, tri[2].Y), Z: min(tri[0].Z, tri[1].Z, tri[2].Z)},
		{X: max(tri[0].X, tri[1].X, tri[2].X), Y: max(tri[0].Y, tri[1].Y, tri[2].Y), Z: max(tri[0].Z, tri[1].Z, tri[2].Z)},
	}, proofbound.AbsSumUpper(beta, slack))
	found, _ := m.tree.AppendOverlaps(nil, nil, box)
	off, met := 0.0, false
	for _, f := range found {
		if m.bm.trueFace(f) != face {
			continue
		}
		corners, slab, bound := TriCorners(m.bm, f), m.bm.rimSlab(f), m.bm.FacetBound[f]
		u, ok := m.bm.Norms[f].Vec().Normalize()
		if !ok {
			return math.Inf(1)
		}
		over, under := height(n, tri[0], corners), height(u, corners[0], tri)
		sin := n.Cross(u).Len() + cornerSlack
		reach := proofbound.AbsSumUpper(beta, slab)
		by := min(proofbound.AbsSumUpper(slab, over, proofbound.ProductUpper(bound, sin)),
			proofbound.AbsSumUpper(slab, under, proofbound.ProductUpper(reach, sin)))
		if by+slack <= off || TriTriDistanceExceeds(tri, corners, proofbound.AbsSumUpper(beta, bound, slack)) {
			continue
		}
		off, met = max(off, proofbound.AbsSumUpper(by, slack)), true
	}
	if !met {
		return math.Inf(1)
	}
	return off
}
