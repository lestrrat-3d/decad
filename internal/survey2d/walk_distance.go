package survey2d

import (
	"math/big"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// ArcWalkDistances encloses the distances from (u, v) to a partial circular walk.
// For center-to-query vector d and radius r, the squared distance is
// |d|² + r² - 2r(d · n), where n ranges over the arc's radial unit vectors.
func ArcWalkDistances(w SegmentWalk, u, v float64) (float64, float64, bool) {
	x, y := proofarith.FloatRat(u), proofarith.FloatRat(v)
	cu, cv := proofarith.FloatRat(w.CU), proofarith.FloatRat(w.CV)
	radius, reach := proofarith.FloatRat(w.Radius), proofarith.FloatRat(w.RadiusBound)
	if x == nil || y == nil || cu == nil || cv == nil || radius == nil || reach == nil || reach.Sign() < 0 {
		return 0, 0, false
	}
	window, ok := circularWindowOf(SideWalk{SegmentWalk: w})
	if !ok {
		return 0, 0, false
	}
	du, dv := new(big.Rat).Sub(x, cu), new(big.Rat).Sub(y, cv)
	lo, _, _, hi, ok := circularNormalRange(du, dv, window, false)
	if !ok {
		return 0, 0, false
	}
	r := proofbound.Interval(new(big.Rat).Sub(radius, reach), proofbound.RatAdd(radius, reach))
	d2 := proofbound.PointInterval(proofbound.RatAdd(proofbound.RatMul(du, du), proofbound.RatMul(dv, dv)))
	cross := proofbound.IntervalMul(r, proofbound.Interval(lo, hi))
	dist2 := proofbound.IntervalSub(proofbound.IntervalAdd(d2, proofbound.IntervalSquare(r)),
		proofbound.IntervalScale(cross, big.NewRat(2, 1)))
	return proofbound.RatSqrtDown(proofbound.RatMax(dist2.Lo, new(big.Rat))), proofbound.RatSqrtUp(dist2.Hi), true
}
