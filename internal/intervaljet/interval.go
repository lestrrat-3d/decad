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

// outward rounds both already-computed bounds in one call. The non-inlined
// boundary keeps the bound operations separate from the outward steps.
// A nonzero subnormal is an integer multiple of the smallest subnormal, so
// adding or subtracting that value steps exactly one representable number,
// including at the normal boundary. Preserve negative zero when stepping
// -SmallestNonzeroFloat64 upward. Zero, infinities, and NaNs use the prior
// paths, and all other numbers retain the existing stepping rules. Add, Sub,
// and Sq use this function. The new subnormal branches run only in race builds:
// plain-build StepDown and StepUp already handle every input.
//
//go:noinline
func outward(lo, hi float64) Interval {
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

// Mul takes the sign-case fast path for finite, ordered operands and falls
// back to the four-product table otherwise. Every finite product is rounded
// before the bounds step outward. A subnormal result has spacing 2^-1074 and
// differs from the exact product by at most half that spacing, so stepping one
// spacing outward encloses it. Underflow to either zero has the same half-step
// error, while an exact zero product is enclosed trivially. On overflow,
// NextDown(+Inf) is MaxFloat64, no larger than the exact positive product;
// the negative case is symmetric. Non-finite or unordered operands use MulFour.
// The float64 conversions below prevent a product and outward subtraction from
// fusing, preserving the separate rounded steps on FMA targets. The new
// subnormal stepping branches are reached only by race builds; plain-build
// StepDown and StepUp already handle every input.
func (a Interval) Mul(b Interval) Interval {
	if !a.FiniteOrdered() || !b.FiniteOrdered() {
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
	// Keep each product rounded before stepping, including on fused-multiply-add targets.
	// As in outward, a subnormal steps exactly by the smallest subnormal.
	lo, hi = float64(lo), float64(hi)
	low, ok := proofarith.StepDown(lo)
	if !ok {
		if lo == 0 {
			low = -0x1p-1074
		} else if lo > -0x1p-1022 && lo < 0x1p-1022 {
			low = lo - 0x1p-1074
		} else if lo > 0 && lo < 0x1p-969 {
			low = math.Float64frombits(math.Float64bits(lo) - 1)
		} else if lo < 0 && lo > -0x1p-969 {
			low = math.Float64frombits(math.Float64bits(lo) + 1)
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
		} else if hi > 0 && hi < 0x1p-969 {
			high = math.Float64frombits(math.Float64bits(hi) + 1)
		} else if hi < 0 && hi > -0x1p-969 {
			high = math.Float64frombits(math.Float64bits(hi) - 1)
		} else {
			high = proofarith.NextUp(hi)
		}
	}
	return Interval{low, high}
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
func (x Grad) Add(y Grad) Grad { return Grad{x.V.Add(y.V), x.A.Add(y.A), x.B.Add(y.B)} }

// Sub is x − y.
func (x Grad) Sub(y Grad) Grad { return Grad{x.V.Sub(y.V), x.A.Sub(y.A), x.B.Sub(y.B)} }

// Mul is x·y by the product rule.
func (x Grad) Mul(y Grad) Grad {
	return Grad{x.V.Mul(y.V), x.A.Mul(y.V).Add(x.V.Mul(y.A)), x.B.Mul(y.V).Add(x.V.Mul(y.B))}
}

// Div is x/y by the quotient rule; ok is false when y's value may hold zero.
func (x Grad) Div(y Grad) (Grad, bool) {
	v, ok := x.V.Div(y.V)
	if !ok {
		return Grad{}, false
	}
	y2 := y.V.Sq()
	a, ok1 := x.A.Mul(y.V).Sub(x.V.Mul(y.A)).Div(y2)
	b, ok2 := x.B.Mul(y.V).Sub(x.V.Mul(y.B)).Div(y2)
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
	return Jet{x.V.Add(y.V), x.A.Add(y.A), x.B.Add(y.B), x.AA.Add(y.AA), x.AB.Add(y.AB), x.BB.Add(y.BB)}
}

// Sub is x − y.
func (x Jet) Sub(y Jet) Jet {
	return Jet{x.V.Sub(y.V), x.A.Sub(y.A), x.B.Sub(y.B), x.AA.Sub(y.AA), x.AB.Sub(y.AB), x.BB.Sub(y.BB)}
}

// Neg is −x.
func (x Jet) Neg() Jet {
	return Jet{x.V.Neg(), x.A.Neg(), x.B.Neg(), x.AA.Neg(), x.AB.Neg(), x.BB.Neg()}
}

// Scale is x·k for a constant k.
func (x Jet) Scale(k Interval) Jet {
	return Jet{x.V.Mul(k), x.A.Mul(k), x.B.Mul(k), x.AA.Mul(k), x.AB.Mul(k), x.BB.Mul(k)}
}

// Mul is x·y by the product rule to second order.
func (x Jet) Mul(y Jet) Jet {
	return Jet{
		V:  x.V.Mul(y.V),
		A:  x.A.Mul(y.V).Add(x.V.Mul(y.A)),
		B:  x.B.Mul(y.V).Add(x.V.Mul(y.B)),
		AA: x.AA.Mul(y.V).Add(x.A.Mul(y.A).Mul(Point(2))).Add(x.V.Mul(y.AA)),
		AB: x.AB.Mul(y.V).Add(x.A.Mul(y.B)).Add(x.B.Mul(y.A)).Add(x.V.Mul(y.AB)),
		BB: x.BB.Mul(y.V).Add(x.B.Mul(y.B).Mul(Point(2))).Add(x.V.Mul(y.BB)),
	}
}

// JetTimes is a jet x with every product of Mul(x, k) that does not read k's value, for a scalar jet k whose
// derivatives stay the same while its value changes.
type JetTimes struct {
	x                                     Jet
	va, vb, aa, vaa, ab, ba, vab, bb, vbb Interval
}

// Times readies x for Mul by jets with k's derivatives. It does not read k's value.
func (x Jet) Times(k Jet) JetTimes {
	return JetTimes{
		x:  x,
		va: x.V.Mul(k.A), vb: x.V.Mul(k.B),
		aa: x.A.Mul(k.A).Mul(Point(2)), vaa: x.V.Mul(k.AA),
		ab: x.A.Mul(k.B), ba: x.B.Mul(k.A), vab: x.V.Mul(k.AB),
		bb: x.B.Mul(k.B).Mul(Point(2)), vbb: x.V.Mul(k.BB),
	}
}

// Mul is x·k, Jet.Mul bit for bit, for the k of Times with the value v: the same products, added in the same order.
func (t *JetTimes) Mul(v Interval) Jet {
	x := &t.x
	return Jet{
		V:  x.V.Mul(v),
		A:  x.A.Mul(v).Add(t.va),
		B:  x.B.Mul(v).Add(t.vb),
		AA: x.AA.Mul(v).Add(t.aa).Add(t.vaa),
		AB: x.AB.Mul(v).Add(t.ab).Add(t.ba).Add(t.vab),
		BB: x.BB.Mul(v).Add(t.bb).Add(t.vbb),
	}
}

// Chain applies a scalar function with value f0 and derivatives f1, f2 at x.
func (x Jet) Chain(f0, f1, f2 Interval) Jet {
	return Jet{
		V:  f0,
		A:  f1.Mul(x.A),
		B:  f1.Mul(x.B),
		AA: f2.Mul(x.A.Sq()).Add(f1.Mul(x.AA)),
		AB: f2.Mul(x.A.Mul(x.B)).Add(f1.Mul(x.AB)),
		BB: f2.Mul(x.B.Sq()).Add(f1.Mul(x.BB)),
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
	return mid.V.Add(cell.A.Mul(dA)).Add(cell.B.Mul(dB))
}
