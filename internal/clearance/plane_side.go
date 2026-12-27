package clearance

import (
	"math"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/r3"
)

// A plane face and another plane face, or a straight edge, whose tilt is only rounding are neither exactly parallel nor
// provably crossing through their trims. Where one of the two lies strictly on one side of the face's plane they do not
// meet, and the distance between their trims is least on a boundary: it is affine over the part that lies wholly on one
// side, so the edge and vertex tiers hold the minimum and the pair itself contributes nothing.

// SegmentBesidePlane reports that the segment from a to b lies strictly on one side of the plane face f, farther from it
// than tol. The heights are exact.
func SegmentBesidePlane(f *CFace, a, b r3.Vec, tol float64) bool {
	return oneSide(tol, Height(a, f.O, f.N), Height(b, f.O, f.N))
}

// FaceBesidePlane reports that the whole trim of the plane face g lies strictly
// on one side of the plane of f, farther from it than tol. The affine support of
// the trim's containing square is computed before rounding any world point.
func FaceBesidePlane(f, g *CFace, tol float64) bool {
	// Region2's circular extrema each use one rounded center ± radius.
	s, okScale := proofarith.DyOf(math.Nextafter(g.Region.Scale, math.Inf(1)))
	margin, okMargin := proofarith.DyOf(tol)
	if !(g.Region.Scale > 0 && tol >= 0 && okScale && okMargin) {
		return false
	}
	fo, okFO := DyVecOf(f.O)
	n, okN := DyVecOf(f.N)
	origin, okOrigin := DyVecOf(g.O)
	u, okU := DyVecOf(g.U)
	v, okV := DyVecOf(g.V)
	if !okFO || !okN || !okOrigin || !okU || !okV {
		return false
	}
	norm2 := proofarith.DvDot(n, n)
	if norm2.Sign() <= 0 {
		return false
	}
	center := proofarith.DyAbs(proofarith.DvDot(proofarith.DvSub(origin, fo), n))
	width := proofarith.DyAdd(proofarith.DyAbs(proofarith.DvDot(u, n)), proofarith.DyAbs(proofarith.DvDot(v, n)))
	extent := proofarith.DyMul(s, width)
	minimum := proofarith.DySubScalar(center, extent)
	if minimum.Sign() <= 0 {
		return false
	}
	threshold := proofarith.DyMul(proofarith.DyMul(margin, margin), norm2)
	return proofarith.DyCmp(proofarith.DyMul(minimum, minimum), threshold) > 0
}

func oneSide(tol float64, heights ...Dist) bool {
	above, below := true, true
	for _, h := range heights {
		above = above && h.Lo > tol
		below = below && h.Hi < -tol
	}
	return above || below
}

// SegmentsMeetAtEnds reports that the lines of two segments that are not parallel have their common perpendicular off
// one of the segments, so no two interior points are stationary and the end tiers hold the minimum distance. The line
// parameters are compared exactly, as numerators over the positive denominator.
func SegmentsMeetAtEnds(a0, a1, b0, b1 r3.Vec) bool {
	pa0, okA0 := DyVecOf(a0)
	pa1, okA1 := DyVecOf(a1)
	pb0, okB0 := DyVecOf(b0)
	pb1, okB1 := DyVecOf(b1)
	if !okA0 || !okA1 || !okB0 || !okB1 {
		return false
	}
	da, db, w := proofarith.DvSub(pa1, pa0), proofarith.DvSub(pb1, pb0), proofarith.DvSub(pb0, pa0)
	aa, ab, bb := proofarith.DvDot(da, da), proofarith.DvDot(da, db), proofarith.DvDot(db, db)
	aw, bw := proofarith.DvDot(da, w), proofarith.DvDot(db, w)
	den := proofarith.DySubScalar(proofarith.DyMul(aa, bb), proofarith.DyMul(ab, ab))
	if den.Sign() <= 0 {
		return false
	}
	outside := func(num proofarith.Dyadic) bool { return num.Sign() < 0 || proofarith.DyCmp(num, den) > 0 }
	return outside(proofarith.DySubScalar(proofarith.DyMul(aw, bb), proofarith.DyMul(bw, ab))) ||
		outside(proofarith.DySubScalar(proofarith.DyMul(aw, ab), proofarith.DyMul(bw, aa)))
}
