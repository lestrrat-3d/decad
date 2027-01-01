package proofbound

import (
	"math"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/r3"
)

// mostDefect is the largest placement defect PlacementDefect reports; past it the map is taken as unknown.
const mostDefect = 1e-6

// PlacementDefect bounds how far the map that places a record, xform's linear part after frame's basis, is from a rigid
// one: the sum over the entries of |MᵀM - I|, in exact numbers and rounded up. Every length the map stretches, it
// stretches by a factor within that of 1, and it is zero only for an exact isometry. +Inf means the defect is not small.
func PlacementDefect(frame r3.Frame, xform r3.Transform) float64 {
	basis := xform.Basis()
	local := [3]r3.Vec{frame.U(), frame.V(), frame.N()}
	for _, v := range [...]r3.Vec{local[0], local[1], local[2], basis.EX, basis.EY, basis.EZ} {
		if !FiniteVec(v) {
			return math.Inf(1)
		}
	}
	ex, ey, ez := proofarith.DyVec(basis.EX), proofarith.DyVec(basis.EY), proofarith.DyVec(basis.EZ)
	var m [3]proofarith.DyV3
	for i, v := range local {
		d := proofarith.DyVec(v)
		m[i] = proofarith.DvAdd(proofarith.DvScale(ex, d[0]),
			proofarith.DvAdd(proofarith.DvScale(ey, d[1]), proofarith.DvScale(ez, d[2])))
	}
	one := proofarith.MustDyOf(1)
	defect := proofarith.MustDyOf(0)
	for i := range m {
		for j := range m {
			dot := proofarith.DvDot(m[i], m[j])
			if i == j {
				dot = proofarith.DySubScalar(dot, one)
			}
			defect = proofarith.DyAdd(defect, proofarith.DyAbs(dot))
		}
	}
	if defect.Sign() == 0 {
		return 0
	}
	upper, exact := defect.Float64()
	if !exact {
		upper = math.Nextafter(upper, math.Inf(1))
	}
	// A defect too small for a float still counts.
	upper = math.Max(upper, math.SmallestNonzeroFloat64)
	if !(upper <= mostDefect) {
		return math.Inf(1)
	}
	return upper
}

// PlacedRadiusCharge bounds how far a radius of curvature no larger than radius moves under a map of that defect: with
// every stretch within the defect of 1, a curvature radius scales by a factor within four times the defect of 1. Zero
// for an exact isometry.
func PlacedRadiusCharge(radius, defect float64) float64 {
	if defect == 0 {
		return 0
	}
	return ProductUpper(ProductUpper(4, defect), radius)
}
