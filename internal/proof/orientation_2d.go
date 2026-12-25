package proof

import "math"

// orient2Floor is the least sum of the two products' magnitudes at which
// Orient2Sign trusts their float difference: underflow costs far less than the
// margin.
const orient2Floor = 0x1p-900

// Orient2Sign is the exact sign of (b - a) × (c - a). Every coordinate MUST be
// finite.
func Orient2Sign(au, av, bu, bv, cu, cv float64) int {
	// float64() stops a fused multiply-add, which the bound below does not cover.
	l := float64((bu - au) * (cv - av))
	r := float64((bv - av) * (cu - au))
	d, s := l-r, math.Abs(l)+math.Abs(r)
	if s >= orient2Floor && math.Abs(d) > s*0x1p-50 {
		if d > 0 {
			return 1
		}
		return -1
	}
	if sign, ok := Orient2SignExpansion(au, av, bu, bv, cu, cv); ok {
		return sign
	}
	x, y := DyOfFinite(au), DyOfFinite(av)
	return DyCmp(
		DyMul(DySubScalar(DyOfFinite(bu), x), DySubScalar(DyOfFinite(cv), y)),
		DyMul(DySubScalar(DyOfFinite(bv), y), DySubScalar(DyOfFinite(cu), x)))
}
