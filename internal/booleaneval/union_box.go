package booleaneval

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// unionBox is the box of the union of two solids, from their own boxes a and b. The box of a union of two non-empty
// sets is the hull of their boxes. Each of a and b states each coordinate within its Bound, so each coordinate of the
// hull lies between the hulls of the low and the high ends. The result states the middle of that range and half its
// width. It is nil where that is not finite (agent-docs/evaluator-design.md §9).
func unionBox(a, b measurement.Box) *measurement.Box {
	da, db := a.Bound.Base(), b.Bound.Base()
	worst := 0.0
	side := func(x, y, sign float64) float64 {
		// sign is -1 for a low side, which takes the lesser value, and +1 for a high side.
		lo := sign * math.Max(sign*math.Nextafter(x-da, math.Inf(-1)), sign*math.Nextafter(y-db, math.Inf(-1)))
		hi := sign * math.Max(sign*math.Nextafter(x+da, math.Inf(1)), sign*math.Nextafter(y+db, math.Inf(1)))
		mid := lo + (hi-lo)/2
		worst = math.Max(worst, math.Max(math.Nextafter(mid-lo, math.Inf(1)), math.Nextafter(hi-mid, math.Inf(1))))
		return mid
	}
	low := r3.NewVec(side(a.Min.X, b.Min.X, -1), side(a.Min.Y, b.Min.Y, -1), side(a.Min.Z, b.Min.Z, -1))
	high := r3.NewVec(side(a.Max.X, b.Max.X, 1), side(a.Max.Y, b.Max.Y, 1), side(a.Max.Z, b.Max.Z, 1))
	if proofbound.IsNonFinite(worst) {
		return nil
	}
	return &measurement.Box{Min: low, Max: high, Exactness: measurement.ExactnessOf(worst), Bound: units.Millimeters(worst)}
}
