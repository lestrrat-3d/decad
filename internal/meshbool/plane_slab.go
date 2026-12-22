package meshbool

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// SetSlabBounds sets SlabBound for the facets whose true piece lies in an
// exact plane (agent-docs/faceted-source-retention-design.md §11). planeOf returns
// the frame of facet i's plane and true for such a facet. Every other facet
// keeps FacetBound. SetVertexBounds must have run.
func (bm *BoolMesh) SetSlabBounds(planeOf func(facet int) (r3.Frame, bool)) {
	bm.SetChargedSlabBounds(func(i int) (r3.Frame, float64, bool) {
		frame, ok := planeOf(i)
		return frame, 0, ok
	})
}

// SetChargedSlabBounds is SetSlabBounds for planes the true piece may lie off
// by a proven displacement. planeOf also returns delta, the largest distance
// along the plane's normal between the true piece and the frame's plane. Let
// x be a true point and x_T its foot on T, so |x − x_T| ≤ delta. Then
// |x_T − y| ≤ β + delta and
//
//	dist(x, P) ≤ dist(x_T, P) + delta ≤ h + (β + delta)·sin φ + delta ≤ h + β·sin φ + 2·delta,
//
// so the slab widens by 2·delta. A negative or non-finite delta applies no
// slab, which leaves FacetBound in force.
func (bm *BoolMesh) SetChargedSlabBounds(planeOf func(facet int) (frame r3.Frame, delta float64, ok bool)) {
	for i := range bm.Tris {
		frame, delta, ok := planeOf(i)
		if !ok {
			continue
		}
		if slab, proved := bm.chargedPlaneSlab(i, frame, delta); proved {
			bm.SlabBound[i] = min(bm.SlabBound[i], slab)
		}
	}
}

func (bm *BoolMesh) chargedPlaneSlab(i int, frame r3.Frame, delta float64) (float64, bool) {
	if !(delta >= 0) || math.IsInf(delta, 0) {
		return 0, false
	}
	slab, ok := bm.planeSlab(i, frame)
	if ok && delta != 0 {
		slab = proofbound.AbsSumUpper(slab, 2*delta)
	}
	return slab, ok && !proofbound.IsNonFinite(slab)
}

// planeSlab bounds how far the true piece of facet i lies from the facet's own
// plane, given that the piece lies in the plane T of frame and within
// FacetBound[i] of the facet. Let h be the largest distance of a corner from
// T, so every point y of the facet lies within h of T (the distance to a plane
// is convex), and let φ be the angle between the facet's plane P and T. A
// point x of T within β = FacetBound[i] of y has |x − y_T| ≤ β for y_T the
// projection of y onto T, because the projection is 1-Lipschitz. The distance
// to P is affine on T with slope sin φ, and dist(y_T, P) ≤ |y_T − y| ≤ h, so
//
//	dist(x, P) ≤ h + β·sin φ.
//
// The bound is the slab half-width RimBound reads. Both h and sin φ are
// computed exactly from the held floats and rounded up.
func (bm *BoolMesh) planeSlab(i int, frame r3.Frame) (float64, bool) {
	// These finite held floats and their sums and products are all dyadic.
	// Keep them exact without general-fraction normalization until division.
	o := proof.DyVec(frame.Origin())
	n := proof.DvCross(proof.DyVec(frame.U()), proof.DyVec(frame.V()))
	nn := proof.DvDot(n, n)
	if nn.IsZero() {
		return 0, false
	}
	tri := bm.Tris[i]
	corners := [3]proof.DyV3{proof.DyVec(bm.Verts[tri[0]]), proof.DyVec(bm.Verts[tri[1]]), proof.DyVec(bm.Verts[tri[2]])}
	farthest := proof.DyZero()
	for _, c := range corners {
		s := proof.DvDot(n, proof.DvSub(c, o))
		s = proof.DyMul(s, s)
		if proof.DyCmp(s, farthest) > 0 {
			farthest = s
		}
	}
	h := proofbound.RatSqrtUp(proof.QuoRat(new(big.Rat), farthest.Rat(), nn.Rat()))
	nt := proof.DvCross(proof.DvSub(corners[1], corners[0]), proof.DvSub(corners[2], corners[0]))
	ntnt := proof.DvDot(nt, nt)
	if ntnt.IsZero() {
		return 0, false
	}
	cross := proof.DvCross(nt, n)
	sin2 := proof.QuoRat(new(big.Rat), proof.DvDot(cross, cross).Rat(), proof.DyMul(ntnt, nn).Rat())
	slope := proofbound.RatSqrtUp(sin2)
	slab := proofbound.AbsSumUpper(h, proofbound.ProductUpper(bm.FacetBound[i], slope))
	if proofbound.IsNonFinite(slab) {
		return 0, false
	}
	return slab, true
}

// SetPlanarSlab lowers SlabBound for facet i of a planar face whose corners lie
// within own of the face's true plane T. The distance to T is affine on the
// facet, so it spans at most 2·own over a width no smaller than the facet's
// shortest altitude, its doubled area over its longest edge L. The two planes
// therefore meet at sin φ ≤ 2·own·L/|N|, and planeSlab's bound reads
// own + FacetBound[i]·sin φ.
func (bm *BoolMesh) SetPlanarSlab(i int, own float64) {
	if !(own < bm.SlabBound[i]) {
		return
	}
	tri := bm.Tris[i]
	a, b, c := proof.DyVec(bm.Verts[tri[0]]), proof.DyVec(bm.Verts[tri[1]]), proof.DyVec(bm.Verts[tri[2]])
	ab, bc, ca := proof.DvSub(b, a), proof.DvSub(c, b), proof.DvSub(a, c)
	n := proof.DvCross(ab, ca)
	nn := proof.DvDot(n, n)
	if nn.IsZero() {
		return
	}
	longest := proof.DvDot(ab, ab)
	for _, e := range [2]proof.DyV3{bc, ca} {
		if s := proof.DvDot(e, e); proof.DyCmp(s, longest) > 0 {
			longest = s
		}
	}
	slope := proofbound.ProductUpper(2*own, proofbound.RatSqrtUp(proof.QuoRat(new(big.Rat), longest.Rat(), nn.Rat())))
	slab := proofbound.AbsSumUpper(own, proofbound.ProductUpper(bm.FacetBound[i], slope))
	if !proofbound.IsNonFinite(slab) {
		bm.SlabBound[i] = min(bm.SlabBound[i], slab)
	}
}
