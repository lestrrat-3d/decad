// Package intervaljet is outward-rounded float interval arithmetic with
// first- and second-order derivative jets in two parameters, as the interval
// cell proofs of rolling-ball pipes use it (agent-docs/modify-design.md Part E
// §4.10). Each primitive computes one float operation per bound and then steps
// one ulp outward, so it holds with or without fused multiply-add.
package intervaljet

import (
	"math"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
)

// Interval is a float interval with outward rounding. Every operation rounds
// its float result one ulp outward, which covers the half-ulp error of a
// correctly rounded IEEE operation, so an Interval computed from enclosures
// encloses the exact value. Each operation is its own function call, so no
// two roundings fuse.
type Interval struct{ Lo, Hi float64 }

// Down and Up are math.Nextafter toward -Inf and +Inf, bit for bit, through
// the proof package's cheaper steps. They stay separate non-inlined calls so
// the rounding before each step cannot fuse with it. The step itself is
// proof.StepDown's inlined arithmetic where it answers, so a race build pays
// one function entry per step rather than two.
//
//go:noinline
func Down(x float64) float64 {
	if y, ok := proofarith.StepDown(x); ok {
		return y
	}
	return proofarith.NextDown(x)
}

// Up is math.Nextafter toward +Inf; see Down.
//
//go:noinline
func Up(x float64) float64 {
	if y, ok := proofarith.StepUp(x); ok {
		return y
	}
	return proofarith.NextUp(x)
}

// The step. With u = 2^-53 and stepRel = u·(1 + 2u), a bound x steps to
// x ± (stepRel·|x| + 2^-1074), one formula for every sign. For normal x with
// 2^E ≤ |x| < 2^(E+1) and spacing U = 2^(E-52), the rounded offset is more than
// U/2 and at most U·(1 + 2u), so x rounds to its neighbour on either side; at
// |x| = 2^E, whose spacing toward zero is U/2, the offset U/2·(1 + 2u) rounds
// to that neighbour too. The added 2^-1074
// is at most U/4, and U/8 at a power of two, which changes none of these. Below 2^-1022, stepRel·|x| rounds to 0 and 2^-1074 is the spacing, so
// the step is again to the neighbour, from zero included. For |x| from 2^-1022
// to 2^-1020 stepRel·|x| rounds to a subnormal, and the step can go one float
// past the neighbour; it never stops short of it. An infinite x steps to
// itself or to NaN, never to a finite bound.
//
// The float64 conversion keeps the product from fusing into the sum on targets
// with fused multiply-add.
const (
	stepRel = 0x1.0000000000001p-53
	stepAbs = 0x1p-1074
)

// add is a + b inlined, for the jet operations, which do up to 27 interval
// operations each: a call costs more than an addition, several times more
// under -race. Its bounds are Add's bit for bit while each sum is finite and
// is neither -2^-1074 nor from 2^-1022 to 2^-1020 in size. In those sizes a bound may
// be one float wider, or +0 for −0; past MaxFloat64 a bound is infinite or NaN,
// which no sign or finiteness test accepts.
func add(a, b Interval) Interval {
	lo, hi := a.Lo+b.Lo, a.Hi+b.Hi
	return Interval{lo - (float64(stepRel*max(lo, -lo)) + stepAbs), hi + (float64(stepRel*max(hi, -hi)) + stepAbs)}
}

// sub is a − b inlined; see add.
func sub(a, b Interval) Interval {
	lo, hi := a.Lo-b.Hi, a.Hi-b.Lo
	return Interval{lo - (float64(stepRel*max(lo, -lo)) + stepAbs), hi + (float64(stepRel*max(hi, -hi)) + stepAbs)}
}

// nonNegative reports whether scaled may multiply by k: 0 ≤ k.Lo ≤ k.Hi, all finite.
func (k Interval) nonNegative() bool { return k.Lo >= 0 && k.Lo <= k.Hi && k.Hi <= math.MaxFloat64 }

// scaled is a·k inlined for a nonNegative k, for the jet operations, which multiply every part of a jet by one
// factor. The least product takes k.Hi where a.Lo is negative and k.Lo elsewhere, the largest k.Hi where a.Hi is
// positive and k.Lo elsewhere: the products Mul picks. The bounds step as add's do, so they are Mul's bit for bit
// outside the sizes add names. A NaN bound of a stays NaN.
func scaled(a, k Interval) Interval {
	kl, kh := k.Lo, k.Lo
	if a.Lo < 0 {
		kl = k.Hi
	}
	if a.Hi > 0 {
		kh = k.Hi
	}
	return stepped(float64(a.Lo*kl), float64(a.Hi*kh))
}

// stepped is [lo, hi] with each bound stepped outward as add steps its sums.
func stepped(lo, hi float64) Interval {
	return Interval{lo - (float64(stepRel*max(lo, -lo)) + stepAbs), hi + (float64(stepRel*max(hi, -hi)) + stepAbs)}
}

// outward rounds both already-computed bounds one float outward, as
// math.Nextafter does, bit for bit. The non-inlined boundary keeps the bound
// operations separate from the steps. It steps by stepRel's formula and leaves
// the values where that is not math.Nextafter to outwardSteps. Add, Sub, Sq and
// Mul use this function.
//
//go:noinline
func outward(lo, hi float64) Interval {
	al, ah := max(lo, -lo), max(hi, -hi)
	r := Interval{lo - (float64(stepRel*al) + stepAbs), hi + (float64(stepRel*ah) + stepAbs)}
	if !(r.Lo >= -math.MaxFloat64 && r.Hi <= math.MaxFloat64) || hi == -stepAbs ||
		(al <= 0x1p-1020 && al >= 0x1p-1022) || (ah <= 0x1p-1020 && ah >= 0x1p-1022) {
		return outwardSteps(lo, hi)
	}
	return r
}

// outwardSteps is outward by proof.StepDown and proof.StepUp, for every input.
// A nonzero subnormal is an integer multiple of the smallest subnormal, so
// adding or subtracting that value steps exactly one representable number,
// including at the normal boundary. Preserve negative zero when stepping
// -SmallestNonzeroFloat64 upward.
//
//go:noinline
func outwardSteps(lo, hi float64) Interval {
	low, ok := proofarith.StepDown(lo)
	if !ok {
		if lo == 0 {
			low = -0x1p-1074
		} else if lo > -0x1p-1022 && lo < 0x1p-1022 {
			low = lo - 0x1p-1074
		} else {
			low = proofarith.NextDown(lo)
		}
	}
	high, ok := proofarith.StepUp(hi)
	if !ok {
		if hi == 0 {
			high = 0x1p-1074
		} else if hi == -0x1p-1074 {
			high = math.Copysign(0, -1)
		} else if hi > -0x1p-1022 && hi < 0x1p-1022 {
			high = hi + 0x1p-1074
		} else {
			high = proofarith.NextUp(hi)
		}
	}
	return Interval{low, high}
}

// Point is the degenerate interval [x, x].
func Point(x float64) Interval { return Interval{x, x} }

// Add is a + b.
func (a Interval) Add(b Interval) Interval { return outward(a.Lo+b.Lo, a.Hi+b.Hi) }

// Sub is a − b.
func (a Interval) Sub(b Interval) Interval { return outward(a.Lo-b.Hi, a.Hi-b.Lo) }

// Neg is −a.
func (a Interval) Neg() Interval { return Interval{-a.Hi, -a.Lo} }

// FiniteOrdered reports whether both bounds are finite and Lo <= Hi. NaN
// bounds and infinities report false.
func (a Interval) FiniteOrdered() bool {
	return a.Lo >= -math.MaxFloat64 && a.Lo <= a.Hi && a.Hi <= math.MaxFloat64
}

// Mul picks the bound products by the operands' signs and rounds them as
// outward does; operands that are not ordered, and results that are not
// finite, take the four-product table. An infinite bound enters some picked
// product, which is then infinite or NaN, so a finite result had finite
// operands. A subnormal product differs from the exact one by at most half of
// 2^-1074, so the step of one spacing outward encloses it. The float64
// conversions keep a product from fusing into the step on FMA targets.
func (a Interval) Mul(b Interval) Interval {
	if !(a.Lo <= a.Hi && b.Lo <= b.Hi) {
		return a.MulFour(b)
	}
	var lo, hi float64
	if a.Lo >= 0 {
		switch {
		case b.Lo >= 0:
			lo, hi = a.Lo*b.Lo, a.Hi*b.Hi
		case b.Hi <= 0:
			lo, hi = a.Hi*b.Lo, a.Lo*b.Hi
		default:
			lo, hi = a.Hi*b.Lo, a.Hi*b.Hi
		}
	} else if a.Hi <= 0 {
		switch {
		case b.Lo >= 0:
			lo, hi = a.Lo*b.Hi, a.Hi*b.Lo
		case b.Hi <= 0:
			lo, hi = a.Hi*b.Hi, a.Lo*b.Lo
		default:
			lo, hi = a.Lo*b.Hi, a.Lo*b.Lo
		}
	} else if b.Lo >= 0 {
		lo, hi = a.Lo*b.Hi, a.Hi*b.Hi
	} else if b.Hi <= 0 {
		lo, hi = a.Hi*b.Lo, a.Lo*b.Lo
	} else {
		p0, p1 := a.Lo*b.Hi, a.Hi*b.Lo
		q0, q1 := a.Lo*b.Lo, a.Hi*b.Hi
		lo, hi = min(p0, p1), max(q0, q1)
	}
	lo, hi = float64(lo), float64(hi)
	al, ah := max(lo, -lo), max(hi, -hi)
	r := Interval{lo - (float64(stepRel*al) + stepAbs), hi + (float64(stepRel*ah) + stepAbs)}
	if !(r.Lo >= -math.MaxFloat64 && r.Hi <= math.MaxFloat64) {
		return a.MulFour(b)
	}
	if hi == -stepAbs || (al <= 0x1p-1020 && al >= 0x1p-1022) || (ah <= 0x1p-1020 && ah >= 0x1p-1022) {
		return outwardSteps(lo, hi)
	}
	return r
}

// MulFour is a·b from the table of all four bound products.
func (a Interval) MulFour(b Interval) Interval {
	p := [4]float64{a.Lo * b.Lo, a.Lo * b.Hi, a.Hi * b.Lo, a.Hi * b.Hi}
	return Interval{Down(min(p[0], p[1], p[2], p[3])), Up(max(p[0], p[1], p[2], p[3]))}
}

// Sq is a².
func (a Interval) Sq() Interval {
	switch {
	case a.Lo >= 0:
		return outward(a.Lo*a.Lo, a.Hi*a.Hi)
	case a.Hi <= 0:
		return outward(a.Hi*a.Hi, a.Lo*a.Lo)
	}
	return Interval{0, Up(max(a.Lo*a.Lo, a.Hi*a.Hi))}
}

// Div is a/b; ok is false when b may hold zero.
func (a Interval) Div(b Interval) (Interval, bool) {
	if !(b.Lo > 0 || b.Hi < 0) {
		return Interval{}, false
	}
	q := [4]float64{a.Lo / b.Lo, a.Lo / b.Hi, a.Hi / b.Lo, a.Hi / b.Hi}
	return Interval{Down(min(q[0], q[1], q[2], q[3])), Up(max(q[0], q[1], q[2], q[3]))}, true
}

// Sqrt encloses the root of a value known to be non-negative: a lower end
// below zero is read as zero. ok is false when the whole interval is negative.
func (a Interval) Sqrt() (Interval, bool) {
	if a.Hi < 0 || a.Lo != a.Lo || a.Hi != a.Hi {
		return Interval{}, false
	}
	return Interval{max(0, Down(math.Sqrt(max(a.Lo, 0)))), Up(math.Sqrt(a.Hi))}, true
}

// Width is an upper bound on Hi − Lo.
func (a Interval) Width() float64 { return Up(a.Hi - a.Lo) }

// Abs is an upper bound on the largest absolute value in a.
func (a Interval) Abs() float64 { return max(math.Abs(a.Lo), math.Abs(a.Hi)) }

// Hull is the smallest interval holding a and b.
func (a Interval) Hull(b Interval) Interval { return Interval{min(a.Lo, b.Lo), max(a.Hi, b.Hi)} }

// Grad is a value with its two partial derivatives, ∂/∂a and ∂/∂b in the two
// parameters, each an Interval.
type Grad struct{ V, A, B Interval }

// GradConst is the constant x, whose partials are zero.
func GradConst(x Interval) Grad { return Grad{V: x, A: Point(0), B: Point(0)} }

// Add is x + y.
func (x Grad) Add(y Grad) Grad { return Grad{add(x.V, y.V), add(x.A, y.A), add(x.B, y.B)} }

// Sub is x − y.
func (x Grad) Sub(y Grad) Grad { return Grad{sub(x.V, y.V), sub(x.A, y.A), sub(x.B, y.B)} }

// Neg is −x.
func (x Grad) Neg() Grad { return Grad{x.V.Neg(), x.A.Neg(), x.B.Neg()} }

// Mul is x·y by the product rule. For y.V ≤ 0 it reads (−x)·(−y), whose bound products are the same ones.
func (x Grad) Mul(y Grad) Grad {
	if y.V.Hi <= 0 {
		x, y = x.Neg(), y.Neg()
	}
	if y.V.nonNegative() {
		return Grad{scaled(x.V, y.V), add(scaled(x.A, y.V), x.V.Mul(y.A)), add(scaled(x.B, y.V), x.V.Mul(y.B))}
	}
	return Grad{x.V.Mul(y.V), add(x.A.Mul(y.V), x.V.Mul(y.A)), add(x.B.Mul(y.V), x.V.Mul(y.B))}
}

// Div is x/y by the quotient rule; ok is false when y's value may hold zero.
func (x Grad) Div(y Grad) (Grad, bool) {
	v, ok := x.V.Div(y.V)
	if !ok {
		return Grad{}, false
	}
	y2 := y.V.Sq()
	a, ok1 := sub(x.A.Mul(y.V), x.V.Mul(y.A)).Div(y2)
	b, ok2 := sub(x.B.Mul(y.V), x.V.Mul(y.B)).Div(y2)
	return Grad{v, a, b}, ok1 && ok2
}

// Sqrt is √x; ok is false unless the root's enclosure is strictly positive.
func (x Grad) Sqrt() (Grad, bool) {
	v, ok := x.V.Sqrt()
	if !ok || !(v.Lo > 0) {
		return Grad{}, false
	}
	two := v.Mul(Point(2))
	a, ok1 := x.A.Div(two)
	b, ok2 := x.B.Div(two)
	return Grad{v, a, b}, ok1 && ok2
}

// Jet is a value with its partial derivatives to second order in the two
// parameters (a, b): V, ∂a, ∂b, ∂aa, ∂ab, ∂bb, each an Interval.
type Jet struct{ V, A, B, AA, AB, BB Interval }

// JetConst is the constant x, whose partials are zero.
func JetConst(x Interval) Jet { z := Point(0); return Jet{x, z, z, z, z, z} }

// Add is x + y.
func (x Jet) Add(y Jet) Jet {
	return Jet{add(x.V, y.V), add(x.A, y.A), add(x.B, y.B), add(x.AA, y.AA), add(x.AB, y.AB), add(x.BB, y.BB)}
}

// Sub is x − y.
func (x Jet) Sub(y Jet) Jet {
	return Jet{sub(x.V, y.V), sub(x.A, y.A), sub(x.B, y.B), sub(x.AA, y.AA), sub(x.AB, y.AB), sub(x.BB, y.BB)}
}

// Neg is −x.
func (x Jet) Neg() Jet {
	return Jet{x.V.Neg(), x.A.Neg(), x.B.Neg(), x.AA.Neg(), x.AB.Neg(), x.BB.Neg()}
}

// Scale is x·k for a constant k.
func (x Jet) Scale(k Interval) Jet {
	if k.nonNegative() {
		return Jet{scaled(x.V, k), scaled(x.A, k), scaled(x.B, k), scaled(x.AA, k), scaled(x.AB, k), scaled(x.BB, k)}
	}
	return Jet{x.V.Mul(k), x.A.Mul(k), x.B.Mul(k), x.AA.Mul(k), x.AB.Mul(k), x.BB.Mul(k)}
}

// Mul is x·y by the product rule to second order. For y.V ≤ 0 it reads (−x)·(−y); see Grad.Mul.
func (x Jet) Mul(y Jet) Jet {
	if y.V.Hi <= 0 {
		x, y = x.Neg(), y.Neg()
	}
	if two := Point(2); y.V.nonNegative() {
		return Jet{
			V:  scaled(x.V, y.V),
			A:  add(scaled(x.A, y.V), x.V.Mul(y.A)),
			B:  add(scaled(x.B, y.V), x.V.Mul(y.B)),
			AA: add(add(scaled(x.AA, y.V), scaled(x.A.Mul(y.A), two)), x.V.Mul(y.AA)),
			AB: add(add(add(scaled(x.AB, y.V), x.A.Mul(y.B)), x.B.Mul(y.A)), x.V.Mul(y.AB)),
			BB: add(add(scaled(x.BB, y.V), scaled(x.B.Mul(y.B), two)), x.V.Mul(y.BB)),
		}
	}
	return Jet{
		V:  x.V.Mul(y.V),
		A:  add(x.A.Mul(y.V), x.V.Mul(y.A)),
		B:  add(x.B.Mul(y.V), x.V.Mul(y.B)),
		AA: add(add(x.AA.Mul(y.V), x.A.Mul(y.A).Mul(Point(2))), x.V.Mul(y.AA)),
		AB: add(add(add(x.AB.Mul(y.V), x.A.Mul(y.B)), x.B.Mul(y.A)), x.V.Mul(y.AB)),
		BB: add(add(x.BB.Mul(y.V), x.B.Mul(y.B).Mul(Point(2))), x.V.Mul(y.BB)),
	}
}

// Chain applies a scalar function with value f0 and derivatives f1, f2 at x.
// For f1 ≤ 0 it reads f1·y as (−f1)·(−y); see Grad.Mul.
func (x Jet) Chain(f0, f1, f2 Interval) Jet {
	d, k := x, f1
	if k.Hi <= 0 {
		d, k = x.Neg(), k.Neg()
	}
	if k.nonNegative() {
		return Jet{
			V:  f0,
			A:  scaled(d.A, k),
			B:  scaled(d.B, k),
			AA: add(f2.Mul(x.A.Sq()), scaled(d.AA, k)),
			AB: add(f2.Mul(x.A.Mul(x.B)), scaled(d.AB, k)),
			BB: add(f2.Mul(x.B.Sq()), scaled(d.BB, k)),
		}
	}
	return Jet{
		V:  f0,
		A:  f1.Mul(x.A),
		B:  f1.Mul(x.B),
		AA: add(f2.Mul(x.A.Sq()), f1.Mul(x.AA)),
		AB: add(f2.Mul(x.A.Mul(x.B)), f1.Mul(x.AB)),
		BB: add(f2.Mul(x.B.Sq()), f1.Mul(x.BB)),
	}
}

// Square is x.Mul(x), bit for bit, with the products the rule repeats read once.
func (x Jet) Square() Jet {
	if x.V.Hi <= 0 {
		x = x.Neg()
	}
	if !x.V.nonNegative() || !x.A.FiniteOrdered() || !x.B.FiniteOrdered() ||
		!x.AA.FiniteOrdered() || !x.AB.FiniteOrdered() || !x.BB.FiniteOrdered() {
		return x.squareAny()
	}
	two := Point(2)
	av, bv := scaled(x.A, x.V), scaled(x.B, x.V)
	aav, abv, bbv := scaled(x.AA, x.V), scaled(x.AB, x.V), scaled(x.BB, x.V)
	ab := x.A.Mul(x.B)
	return Jet{
		V:  scaled(x.V, x.V),
		A:  add(av, av),
		B:  add(bv, bv),
		AA: add(add(aav, scaled(x.A.Mul(x.A), two)), aav),
		AB: add(add(add(abv, ab), ab), abv),
		BB: add(add(bbv, scaled(x.B.Mul(x.B), two)), bbv),
	}
}

// squareAny is Square for a value of either sign.
func (x Jet) squareAny() Jet {
	if !x.V.FiniteOrdered() || !x.A.FiniteOrdered() || !x.B.FiniteOrdered() ||
		!x.AA.FiniteOrdered() || !x.AB.FiniteOrdered() || !x.BB.FiniteOrdered() {
		return x.Mul(x)
	}
	two := Point(2)
	av, bv := x.A.Mul(x.V), x.B.Mul(x.V)
	aav, abv, bbv := x.AA.Mul(x.V), x.AB.Mul(x.V), x.BB.Mul(x.V)
	ab := x.A.Mul(x.B)
	return Jet{
		V:  x.V.Mul(x.V),
		A:  add(av, av),
		B:  add(bv, bv),
		AA: add(add(aav, scaled(x.A.Mul(x.A), two)), aav),
		AB: add(add(add(abv, ab), ab), abv),
		BB: add(add(bbv, scaled(x.B.Mul(x.B), two)), bbv),
	}
}

// Recip is 1/x; ok is false when x's value may hold zero.
func (x Jet) Recip() (Jet, bool) {
	r, ok := Point(1).Div(x.V)
	if !ok {
		return Jet{}, false
	}
	r2 := r.Sq()
	return x.Chain(r, r2.Neg(), r2.Mul(r).Mul(Point(2))), true
}

// Div is x/y; ok is false when y's value may hold zero.
func (x Jet) Div(y Jet) (Jet, bool) {
	r, ok := y.Recip()
	return x.Mul(r), ok
}

// Sqrt is √x; ok is false unless the root's enclosure is strictly positive.
func (x Jet) Sqrt() (Jet, bool) {
	s, ok := x.V.Sqrt()
	if !ok || !(s.Lo > 0) {
		return Jet{}, false
	}
	d1, ok1 := Point(1).Div(s.Mul(Point(2)))
	d2, ok2 := Point(-1).Div(s.Mul(s.Sq()).Mul(Point(4)))
	return x.Chain(s, d1, d2), ok1 && ok2
}

// Grad returns the first-order view of x: its value and gradient.
func (x Jet) Grad() Grad { return Grad{x.V, x.A, x.B} }

// DA and DB return the first-order views of ∂a x and ∂b x.
func (x Jet) DA() Grad { return Grad{x.A, x.AA, x.AB} }

// DB returns the first-order view of ∂b x; see DA.
func (x Jet) DB() Grad { return Grad{x.B, x.AB, x.BB} }

// JVec is a point or vector of Jet coordinates.
type JVec [3]Jet

// Add is p + q.
func (p JVec) Add(q JVec) JVec { return JVec{p[0].Add(q[0]), p[1].Add(q[1]), p[2].Add(q[2])} }

// Mul is p·k for a scalar jet k.
func (p JVec) Mul(k Jet) JVec { return JVec{p[0].Mul(k), p[1].Mul(k), p[2].Mul(k)} }

// Dot is p·q.
func (p JVec) Dot(q JVec) Jet { return p[0].Mul(q[0]).Add(p[1].Mul(q[1])).Add(p[2].Mul(q[2])) }

// Div is p/k: each coordinate's Jet.Div, bit for bit, with k's reciprocal
// read once. ok is false when k's value may hold zero.
func (p JVec) Div(k Jet) (JVec, bool) {
	r, ok := k.Recip()
	return p.Mul(r), ok
}

// Cross3 is a × b.
func Cross3(a, b [3]Grad) [3]Grad {
	return [3]Grad{
		a[1].Mul(b[2]).Sub(a[2].Mul(b[1])),
		a[2].Mul(b[0]).Sub(a[0].Mul(b[2])),
		a[0].Mul(b[1]).Sub(a[1].Mul(b[0])),
	}
}

// Dot3 is a·b.
func Dot3(a, b [3]Grad) Grad { return a[0].Mul(b[0]).Add(a[1].Mul(b[1])).Add(a[2].Mul(b[2])) }

// MeanValue encloses q over a cell from its value at the expansion point
// and its gradient over the cell: q(mid) + ∂a q·dA + ∂b q·dB.
func MeanValue(mid, cell Grad, dA, dB Interval) Interval {
	return add(add(mid.V, cell.A.Mul(dA)), cell.B.Mul(dB))
}
