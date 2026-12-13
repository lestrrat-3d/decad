package coil

import "math/big"

// All integral terms use 3 * 2^(4*arcGridShift+3). The station
// primitives feature at most four grid factors and an eighth or third.
// Coefficient products use 2^(2*arcGridShift).
const (
	arcIntegralShift    = 4*arcGridShift + 3
	arcCoefficientShift = 2 * arcGridShift
)

type arcIntIv struct{ lo, hi big.Int }

func arcGridInt(x Iv, shift uint, factor int64) arcIntIv {
	var out arcIntIv
	for i, endpoint := range [...]*big.Rat{x.Lo, x.Hi} {
		power := endpoint.Denom().TrailingZeroBits()
		if power > shift || endpoint.Denom().BitLen() != int(power)+1 {
			panic("arc prefix: endpoint is outside its dyadic grid")
		}
		dst := [...]*big.Int{&out.lo, &out.hi}[i]
		dst.Lsh(endpoint.Num(), shift-power)
		if factor != 1 {
			dst.Mul(dst, big.NewInt(factor))
		}
	}
	return out
}

func arcIntAdd(a, b arcIntIv) arcIntIv {
	var out arcIntIv
	out.lo.Add(&a.lo, &b.lo)
	out.hi.Add(&a.hi, &b.hi)
	return out
}

func arcIntSub(a, b arcIntIv) arcIntIv {
	var out arcIntIv
	out.lo.Sub(&a.lo, &b.hi)
	out.hi.Sub(&a.hi, &b.lo)
	return out
}

func arcIntNeg(a arcIntIv) arcIntIv {
	var out arcIntIv
	out.lo.Neg(&a.hi)
	out.hi.Neg(&a.lo)
	return out
}

func arcIntMul(a, b arcIntIv) arcIntIv {
	var out arcIntIv
	// The spring's frequently used positive coefficient intervals need
	// just two of the four products.
	if a.lo.Sign() >= 0 {
		lo, hi := &a.lo, &a.hi
		if b.lo.Sign() < 0 {
			lo = &a.hi
		}
		if b.hi.Sign() < 0 {
			hi = &a.lo
		}
		out.lo.Mul(lo, &b.lo)
		out.hi.Mul(hi, &b.hi)
		return out
	}
	out.lo.Mul(&a.lo, &b.lo)
	out.hi.Set(&out.lo)
	var product big.Int
	for _, pair := range [...][2]*big.Int{{&a.lo, &b.hi}, {&a.hi, &b.lo}, {&a.hi, &b.hi}} {
		product.Mul(pair[0], pair[1])
		if product.Cmp(&out.lo) < 0 {
			out.lo.Set(&product)
		}
		if product.Cmp(&out.hi) > 0 {
			out.hi.Set(&product)
		}
	}
	return out
}

type arcIntPrimitives struct{ b, b3Third, abHalf, ab4Eighth arcIntIv }

func arcLiftPrimitives(b, b3, ab, ab4 Iv) arcIntPrimitives {
	return arcIntPrimitives{
		b:         arcGridInt(b, arcIntegralShift, 3),
		b3Third:   arcGridInt(b3, arcIntegralShift, 1),
		abHalf:    arcGridInt(ab, arcIntegralShift-1, 3),
		ab4Eighth: arcGridInt(ab4, arcIntegralShift-3, 3),
	}
}

type arcIntPolynomial struct {
	a1, a2, a3, a1Sq, a2Sq, a3Sq                                  arcIntIv
	a0a1, a0a2, a0a3, a1a2, a1a3, a2a3                            arcIntIv
	a0Delta, a0SqDelta, deltaHalf, deltaEighth, deltaThreeEighths arcIntIv
}

func (p *arcIntPolynomial) integrals(lo, hi *arcIntPrimitives) (arcIntIv, arcIntIv) {
	iA := arcIntNeg(arcIntSub(hi.b, lo.b))
	abdHalf := arcIntSub(hi.abHalf, lo.abHalf)
	b3Third := arcIntSub(hi.b3Third, lo.b3Third)
	ab4Eighth := arcIntSub(hi.ab4Eighth, lo.ab4Eighth)
	iA2 := arcIntSub(p.deltaHalf, abdHalf)
	iB2 := arcIntAdd(p.deltaHalf, abdHalf)
	iA3 := arcIntAdd(iA, b3Third)
	iAB2 := arcIntNeg(b3Third)
	iA4 := arcIntSub(arcIntSub(p.deltaThreeEighths, abdHalf), ab4Eighth)
	iB4 := arcIntSub(arcIntAdd(p.deltaThreeEighths, abdHalf), ab4Eighth)
	iA2B2 := arcIntAdd(p.deltaEighth, ab4Eighth)
	add, mul := arcIntAdd, arcIntMul
	ih := add(add(p.a0Delta, mul(p.a1, iA)), add(mul(p.a2, iA2), mul(p.a3, iB2)))
	ih2 := add(p.a0SqDelta, mul(p.a1Sq, iA2))
	ih2 = add(ih2, add(mul(p.a2Sq, iA4), mul(p.a3Sq, iB4)))
	cross := add(add(mul(p.a0a1, iA), mul(p.a0a2, iA2)), add(mul(p.a0a3, iB2), mul(p.a1a2, iA3)))
	cross = add(cross, add(mul(p.a1a3, iAB2), mul(p.a2a3, iA2B2)))
	cross.lo.Lsh(&cross.lo, 1)
	cross.hi.Lsh(&cross.hi, 1)
	return ih, add(ih2, cross)
}

func (x arcIntIv) rats(den *big.Int) Iv {
	return Iv{Lo: new(big.Rat).SetFrac(&x.lo, den), Hi: new(big.Rat).SetFrac(&x.hi, den)}
}
