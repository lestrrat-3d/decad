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

// CentroidReach bounds the distance from a held centroid, with per-axis
// rounding error round, to any point of the box from lo to hi. The held first
// moment about the held centroid is zero, so when the box contains both the
// held solid and the true one, the true centroid is within
// sym * reach / trueVolume of the held one.
func CentroidReach(centroid, round [3]float64, lo, hi r3.Vec) float64 {
	worst := 0.0
	for axis, c := range centroid {
		gap := math.Max(math.Abs(c-meshbool.CoordOf(lo, axis)), math.Abs(meshbool.CoordOf(hi, axis)-c))
		worst = math.Max(worst, proofbound.AbsSumUpper(math.Nextafter(gap, math.Inf(1)), round[axis]))
	}
	return proofbound.Radius3D(worst)
}
