package revolvemesh

import (
	"math"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// ringGapMinSamples is the meridian sample count from which EmitRings reads its
// intervals as ringTerms. Each angle's three radial terms are converted once and
// read by every ring, so a few rings already repay the conversion.
const ringGapMinSamples = 3

// ringGapSlack covers the relative rounding of ringGapWithin's own sums, some
// forty operations of 2^-53 each, and the upward rounding of the exact reading
// it stands for. ringGapFloor covers their underflow.
const (
	ringGapSlack = 1 + 0x1p-45
	ringGapFloor = 0x1p-1000
)

// ringTerm holds a rational interval as two floats: every value of the interval
// lies within err of the exact sum hi + lo.
type ringTerm struct {
	hi, lo, err float64
}

func ringTermOf(iv proofbound.RatInterval) ringTerm {
	hi, _ := proofarith.RatFloat64(iv.Lo)
	if proofbound.IsNonFinite(hi) {
		return ringTerm{hi: hi, err: math.Inf(1)}
	}
	rest := proofbound.IntervalAdd(iv, proofbound.PointInterval(proofarith.FloatRat(-hi)))
	lo, _ := proofarith.RatFloat64(rest.Lo)
	return ringTerm{hi: hi, lo: lo, err: proofbound.IntervalFloatError(rest, lo)}
}

func ringTermsOf(v proofbound.IvVec3) [3]ringTerm {
	return [3]ringTerm{ringTermOf(v[0]), ringTermOf(v[1]), ringTermOf(v[2])}
}

// ringGapWithin reports whether IntervalFloatError(axial + radial·rho, held) is
// proven to be at most limit, which must be finite. False proves nothing: the
// caller then takes the exact reading.
//
// The two leading floats and held cancel through error-free sums, so what is
// left is the size of the gap itself. Every term dropped, every interval's
// width and every rounding made on the way is added to it.
func ringGapWithin(axial, radial, rho ringTerm, held, limit float64) bool {
	// float64() rounds the product here. Fused into the sum below, it would count productLow a second time.
	product := float64(radial.hi * rho.hi)
	productLow := math.FMA(radial.hi, rho.hi, -product)
	first, firstLow := ringTwoSum(axial.hi, -held)
	lead, leadLow := ringTwoSum(first, product)
	crossA, crossB := radial.hi*rho.lo, radial.lo*rho.hi

	gap := math.Abs(lead + (firstLow + leadLow + productLow + crossA + crossB + axial.lo))
	small := math.Abs(firstLow) + math.Abs(leadLow) + math.Abs(productLow) +
		math.Abs(crossA) + math.Abs(crossB) + math.Abs(axial.lo)
	width := axial.err + math.Abs(radial.lo*rho.lo) + radial.err*rho.err +
		(math.Abs(radial.hi)+math.Abs(radial.lo))*rho.err +
		(math.Abs(rho.hi)+math.Abs(rho.lo))*radial.err
	return (gap+small*0x1p-49+width)*ringGapSlack+ringGapFloor <= limit
}

// ringTwoSum returns the rounded sum of a and b and, when it is finite, the
// exact error of that rounding.
func ringTwoSum(a, b float64) (float64, float64) {
	sum := a + b
	bPart := sum - a
	aPart := sum - bPart
	return sum, (a - aPart) + (b - bPart)
}
