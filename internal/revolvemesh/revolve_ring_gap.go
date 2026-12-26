package revolvemesh

import (
	"math"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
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

// PlacedRound is the largest ExactRigidPointRound over the vertices held that xform carried unplaced to. A coordinate proven
// within the largest gap read so far takes no exact reading, so the answer is the same.
func PlacedRound(xform r3.Transform, unplaced, held []r3.Vec) float64 {
	basis, translation, largest := xform.Basis(), xform.Translation(), 0.0
	for j, p := range unplaced {
		within := true
		for i := range 3 {
			within = within && placedGapWithin(
				[3]float64{VecComponent(basis.EX, i), VecComponent(basis.EY, i), VecComponent(basis.EZ, i)},
				p, VecComponent(translation, i), VecComponent(held[j], i), largest)
		}
		if !within {
			largest = max(largest, exactRigidGap(xform, p, held[j]))
		}
	}
	return proofbound.Radius3D(largest)
}

// placedGapWithin reports whether |row·p + t − held| is proven to be at most limit, by ringGapWithin's reasoning. False proves
// nothing.
func placedGapWithin(row [3]float64, p r3.Vec, t, held, limit float64) bool {
	lead, leadLow := ringTwoSum(t, -held)
	low, small, exact := leadLow, math.Abs(leadLow), true
	for i, r := range row {
		x := VecComponent(p, i)
		exact = exact && (r == 0 || math.Abs(r) == 1)
		// float64() rounds the product here, as in ringGapWithin: fused into the sum, it would count productLow twice.
		product := float64(r * x)
		productLow := math.FMA(r, x, -product)
		lead, leadLow = ringTwoSum(lead, product)
		low += leadLow + productLow
		small += math.Abs(leadLow) + math.Abs(productLow)
	}
	if exact && lead == 0 && small == 0 {
		return true // no step rounded, as under a mirror through the origin
	}
	return (math.Abs(lead+low)+small*0x1p-49)*ringGapSlack+ringGapFloor <= limit
}

// ringTwoSum returns the rounded sum of a and b and, when it is finite, the
// exact error of that rounding.
func ringTwoSum(a, b float64) (float64, float64) {
	sum := a + b
	bPart := sum - a
	aPart := sum - bPart
	return sum, (a - aPart) + (b - bPart)
}
