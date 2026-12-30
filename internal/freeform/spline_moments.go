package freeform

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/polynomial"
	"github.com/lestrrat-3d/decad/internal/proof"
)

// FreeformSpanCeiling is the span length, in control points, past which
// FreeformSpanCost stops evaluating its own formula: a span this wide is
// hopeless at any budget, and cutting off here keeps the cubic term far inside
// uint64 rather than relying on saturation to catch an overflow.
const FreeformSpanCeiling = 1 << 12

// FreeformSpanCost is the conservative preflight of one span's exact
// integration, charged BEFORE any coefficient is allocated. The charge keeps
// its original cubic ceiling even though RpFromBernstein now computes the
// coefficients with a quadratic difference table. Keeping the charge gives
// existing records the same work-budget acceptance and refusal.
//
// The cubic term bounds the former Bernstein expansion's
// p(p+1)(2p+1)/3 products per coordinate. The difference table performs fewer
// products, while the six Green's-theorem products (none above degree 4p, so
// under 24(p+1)² together) and their ∫₀¹ terms remain quadratic in p. The
// unchanged 64(p+1)² term covers those quadratic operations, and it still
// covers them when MomentThirdOrder adds FreeformThirdMoments: its second
// coefficient conversion and its four boundary forms (none above degree 5p)
// bring the total to under 63(p+1)² coefficient products.
func FreeformSpanCost(controls int) uint64 {
	if controls <= 0 {
		return 0
	}
	if controls > FreeformSpanCeiling {
		return FreeformCostCeiling
	}
	p, n := uint64(controls-1), uint64(controls)
	bernstein := 2 * (p * n * (2*p + 1) / 3)
	return CostAdd(bernstein, 64*n*n)
}

// ChargeFreeformSpans preflights the exact integration of a WHOLE converted
// chain, before any of it runs. It is the SINGLE owner of that charge: the
// record-level preflight levies it (internal/momentregion) and the moments pass
// then integrates the chain the preflight already paid for. A record whose
// integration cannot fit the budget must refuse before anything downstream of
// the conversion samples or reconstructs the curve, since the ceiling exists
// precisely because the public MeasuredProfile methods take no context and cannot
// be cancelled.
func ChargeFreeformSpans(spans []BezierSpan, work *FreeformWork) error {
	for _, span := range spans {
		if err := work.Step(FreeformSpanCost(len(span))); err != nil {
			return err
		}
	}
	return nil
}

// RpIntegral01 is the exact ∫₀¹ of a rational polynomial: Σ cᵢ/(i+1).
func RpIntegral01(p polynomial.RatPoly) *big.Rat {
	out := new(big.Rat)
	var term, divisor big.Rat
	for i, coefficient := range p {
		divisor.SetInt64(int64(i) + 1)
		proof.QuoRat(&term, coefficient, &divisor)
		proof.AddRat(out, out, &term)
	}
	return out
}

// RpFromBernstein converts one coordinate's Bézier control values to the
// monomial form of the same polynomial. Its coefficient of tᵏ is
// C(n,k)·Δᵏb₀, where Δ is the forward difference on the control values.
// This is the binomial expansion of Σ bᵢ·C(n,i)·tⁱ·(1−t)ⁿ⁻ⁱ; the difference
// table works over a shared integer denominator for the control values.
func RpFromBernstein(values []*big.Rat) polynomial.RatPoly {
	return polynomial.BernsteinToMonomial(values)
}

// BinomialRat is C(n, k) as an exact rational. n is a Bézier degree, so it is
// small and the multiplicative form cannot overflow the rationals it builds.
func BinomialRat(n, k int) *big.Rat {
	out := big.NewRat(1, 1)
	for i := 1; i <= k; i++ {
		out.Mul(out, big.NewRat(int64(n-k+i), int64(i)))
	}
	return out
}

// SpanCoordinatePolys returns one span's u(t) and v(t) in monomial form.
func SpanCoordinatePolys(span BezierSpan) (polynomial.RatPoly, polynomial.RatPoly) {
	us := make([]*big.Rat, len(span))
	vs := make([]*big.Rat, len(span))
	for i, point := range span {
		us[i], vs[i] = point.U, point.V
	}
	return RpFromBernstein(us), RpFromBernstein(vs)
}

// ExactFreeformMoments integrates the region moments of one converted
// free-form curve exactly. reversed negates every signed result, which is how
// the recorded range order carries the walk direction (spline design §2).
//
// The boundary forms are the same ones the line path integrates, so the two
// implementations are checkable against each other on a degree-1 span:
//
//	A     = ½∮(u dv − v du)
//	∫u dA = ½∮u² dv
//	∫v dA = −½∮v² du
//	∫u² dA = ⅓∮u³ dv
//	∫v² dA = −⅓∮v³ du
//	∫uv dA = ½∮u²v dv
func ExactFreeformMoments(spans []BezierSpan, reversed bool, order MomentIntegralOrder) ExactMoments {
	out := ExactMoments{
		Area: new(big.Rat),
		Mu:   new(big.Rat),
		Mv:   new(big.Rat),
		Muu:  new(big.Rat),
		Muv:  new(big.Rat),
		Mvv:  new(big.Rat),
	}
	for _, span := range spans {
		addSpanMoments(out, span, order)
	}
	if reversed {
		for _, value := range []*big.Rat{out.Area, out.Mu, out.Mv, out.Muu, out.Muv, out.Mvv} {
			value.Neg(value)
		}
	}
	return out
}

// addSpanMoments adds one span's boundary integrals to out. It multiplies the
// coordinate polynomials as integers over their shared denominator D and reduces
// each integral once: an integrand of total degree k in the coordinates lies
// over D^k.
func addSpanMoments(out ExactMoments, span BezierSpan, order MomentIntegralOrder) {
	us := make([]*big.Rat, len(span))
	vs := make([]*big.Rat, len(span))
	for i, point := range span {
		us[i], vs[i] = point.U, point.V
	}
	u, v, den := polynomial.BernsteinToMonomialPair(us, vs)
	du, dv := intDeriv(u), intDeriv(v)
	var term big.Rat
	add := func(total *big.Rat, weight int64, p []*big.Int, scale *big.Int) {
		num, common := intIntegral01(p)
		common.Mul(common, scale)
		common.Mul(common, big.NewInt(weight))
		if weight < 0 {
			num.Neg(num)
			common.Neg(common)
		}
		proof.AddRat(total, total, proof.RatFrac(&term, num, common))
	}
	den2 := new(big.Int).Mul(den, den)
	area := intMul(u, dv)
	for i, c := range intMul(v, du) {
		area[i].Sub(area[i], c)
	}
	add(out.Area, 2, area, den2)
	if order == MomentAreaOrder {
		return
	}
	den3 := new(big.Int).Mul(den2, den)
	uu, vv := intMul(u, u), intMul(v, v)
	add(out.Mu, 2, intMul(uu, dv), den3)
	add(out.Mv, -2, intMul(vv, du), den3)
	if order < MomentSecondOrder {
		return
	}
	den4 := new(big.Int).Mul(den3, den)
	add(out.Muu, 3, intMul(intMul(uu, u), dv), den4)
	add(out.Mvv, -3, intMul(intMul(vv, v), du), den4)
	add(out.Muv, 2, intMul(intMul(uu, v), dv), den4)
}

func intDeriv(p []*big.Int) []*big.Int {
	if len(p) <= 1 {
		return nil
	}
	out := make([]*big.Int, len(p)-1)
	for i := range out {
		out[i] = new(big.Int).Mul(p[i+1], big.NewInt(int64(i)+1))
	}
	return out
}

// intMul returns the product of two coefficient rows. An empty row is zero.
func intMul(a, b []*big.Int) []*big.Int {
	if len(a) == 0 || len(b) == 0 {
		return nil
	}
	out := make([]*big.Int, len(a)+len(b)-1)
	for i := range out {
		out[i] = new(big.Int)
	}
	var term big.Int
	for i, ai := range a {
		if ai.Sign() == 0 {
			continue
		}
		for j, bj := range b {
			out[i+j].Add(out[i+j], term.Mul(ai, bj))
		}
	}
	return out
}

// intIntegral01 is ∫₀¹ of an integer polynomial as num/den with den > 0:
// den is the least common multiple of 1..len(p).
func intIntegral01(p []*big.Int) (*big.Int, *big.Int) {
	den := big.NewInt(1)
	var divisor, gcd, term big.Int
	for i := range p {
		divisor.SetInt64(int64(i) + 1)
		gcd.GCD(nil, nil, den, &divisor)
		den.Mul(den, divisor.Quo(&divisor, &gcd))
	}
	num := new(big.Int)
	for i, c := range p {
		divisor.SetInt64(int64(i) + 1)
		num.Add(num, term.Mul(c, divisor.Quo(den, &divisor)))
	}
	return num, den
}

// PolyThirdMoments integrates one polynomial boundary path's third-order
// contributions exactly, through the dv form every third-order contribution
// takes (internal/momentregion's MomentThirdOrder):
//
//	∫u³ dA  = ¼∮u⁴ dv
//	∫u²v dA = ⅓∮u³v dv
//	∫uv² dA = ½∮u²v² dv
//	∫v³ dA  = ∮uv³ dv
//
// A line is the degree-1 path, so internal/momentregion's line arm and this file's span
// arm share it.
func PolyThirdMoments(u, v polynomial.RatPoly) [4]*big.Rat {
	dv := polynomial.RpDeriv(v)
	uu, vv := polynomial.RpMul(u, u), polynomial.RpMul(v, v)
	uuu := polynomial.RpMul(uu, u)
	return [4]*big.Rat{
		new(big.Rat).Mul(big.NewRat(1, 4), RpIntegral01(polynomial.RpMul(polynomial.RpMul(uu, uu), dv))),
		new(big.Rat).Mul(big.NewRat(1, 3), RpIntegral01(polynomial.RpMul(polynomial.RpMul(uuu, v), dv))),
		new(big.Rat).Mul(big.NewRat(1, 2), RpIntegral01(polynomial.RpMul(polynomial.RpMul(uu, vv), dv))),
		RpIntegral01(polynomial.RpMul(polynomial.RpMul(u, polynomial.RpMul(vv, v)), dv)),
	}
}

// FreeformThirdMoments integrates one converted free-form curve's third-order
// contributions about the plane origin. The spans must be the RECORDED
// control points, before regionIntegrals.add shifts them to the walk anchor,
// because the third-order sum is kept about the origin. reversed negates
// every term, as it does in ExactFreeformMoments.
func FreeformThirdMoments(spans []BezierSpan, reversed bool) [4]*big.Rat {
	out := [4]*big.Rat{new(big.Rat), new(big.Rat), new(big.Rat), new(big.Rat)}
	for _, span := range spans {
		u, v := SpanCoordinatePolys(span)
		for i, term := range PolyThirdMoments(u, v) {
			out[i].Add(out[i], term)
		}
	}
	if reversed {
		for _, value := range out {
			value.Neg(value)
		}
	}
	return out
}
