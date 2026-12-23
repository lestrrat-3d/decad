package facetproof

import (
	"math"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// FacetedCentroidAllowance keeps a positive occupied-volume displacement
// positive even when its product with the pair diameter underflows.
func FacetedCentroidAllowance(sym, diameter, volumeFloor float64) float64 {
	if volumeFloor <= 0 {
		return diameter
	}
	return math.Min(diameter, proofbound.DivUpper(proofbound.ProductUpper(sym, diameter), volumeFloor))
}

// CentroidReach bounds the distance from a held centroid to any point of the
// held solid or the true one. lo and hi are the held extremes, extremeErr the
// per-coordinate error of each, and centroid the held centroid with per-axis
// rounding error round. The true centroid is within
// sym * reach / trueVolume of the held one, because the held first moment
// about the held centroid is zero.
func CentroidReach(centroid, round [3]float64, lo, hi r3.Vec, extremeErr float64) float64 {
	worst := 0.0
	for axis, c := range centroid {
		gap := math.Max(math.Abs(c-meshbool.CoordOf(lo, axis)), math.Abs(meshbool.CoordOf(hi, axis)-c))
		worst = math.Max(worst, proofbound.AbsSumUpper(math.Nextafter(gap, math.Inf(1)), round[axis], extremeErr))
	}
	return proofbound.Radius3D(worst)
}
