package intervaljet

// Jet1 is a Jet without its second partials: the value and ∂a, ∂b. Every Jet
// operation computes its V, A and B parts from the V, A and B parts of its
// operands alone, and each Jet1 method repeats those formulas operation for
// operation, so a Jet1 result equals the first-order part of the matching Jet
// result bit for bit, ok included. A reading that needs only values and first
// partials, such as a cell's value at its midpoint, costs about a third of
// the Jet reading.
type Jet1 struct{ V, A, B Interval }

// Jet1Const is the constant x, whose partials are zero.
func Jet1Const(x Interval) Jet1 { z := Point(0); return Jet1{x, z, z} }

// First is x's value and first partials.
func (x Jet) First() Jet1 { return Jet1{x.V, x.A, x.B} }

// Add is x + y.
func (x Jet1) Add(y Jet1) Jet1 { return Jet1{add(x.V, y.V), add(x.A, y.A), add(x.B, y.B)} }

// Sub is x − y.
func (x Jet1) Sub(y Jet1) Jet1 { return Jet1{sub(x.V, y.V), sub(x.A, y.A), sub(x.B, y.B)} }

// Neg is −x.
func (x Jet1) Neg() Jet1 { return Jet1{x.V.Neg(), x.A.Neg(), x.B.Neg()} }

// Scale is x·k for a constant k.
func (x Jet1) Scale(k Interval) Jet1 {
	if k.nonNegative() {
		return Jet1{scaled(x.V, k), scaled(x.A, k), scaled(x.B, k)}
	}
	return Jet1{x.V.Mul(k), x.A.Mul(k), x.B.Mul(k)}
}

// Mul is x·y by the product rule, as Jet.Mul's first-order part.
func (x Jet1) Mul(y Jet1) Jet1 {
	if y.V.Hi <= 0 {
		x, y = x.Neg(), y.Neg()
	}
	if y.V.nonNegative() {
		return Jet1{
			V: scaled(x.V, y.V),
			A: add(scaled(x.A, y.V), x.V.Mul(y.A)),
			B: add(scaled(x.B, y.V), x.V.Mul(y.B)),
		}
	}
	return Jet1{
		V: x.V.Mul(y.V),
		A: add(x.A.Mul(y.V), x.V.Mul(y.A)),
		B: add(x.B.Mul(y.V), x.V.Mul(y.B)),
	}
}

// Chain applies a scalar function with value f0 and derivative f1 at x, as
// Jet.Chain's first-order part.
func (x Jet1) Chain(f0, f1 Interval) Jet1 { return Jet1{V: f0, A: f1.Mul(x.A), B: f1.Mul(x.B)} }

// Recip is 1/x; ok is false when x's value may hold zero.
func (x Jet1) Recip() (Jet1, bool) {
	r, ok := Point(1).Div(x.V)
	if !ok {
		return Jet1{}, false
	}
	return x.Chain(r, r.Sq().Neg()), true
}

// Div is x/y; ok is false when y's value may hold zero.
func (x Jet1) Div(y Jet1) (Jet1, bool) {
	r, ok := y.Recip()
	return x.Mul(r), ok
}

// Sqrt is √x; ok is false unless the root's enclosure is strictly positive.
// ok also carries Jet.Sqrt's test of its second-derivative factor, so it is
// Jet.Sqrt's ok.
func (x Jet1) Sqrt() (Jet1, bool) {
	s, ok := x.V.Sqrt()
	if !ok || !(s.Lo > 0) {
		return Jet1{}, false
	}
	d1, ok1 := Point(1).Div(s.Mul(Point(2)))
	_, ok2 := Point(-1).Div(s.Mul(s.Sq()).Mul(Point(4)))
	return x.Chain(s, d1), ok1 && ok2
}

// JVec1 is a point or vector of Jet1 coordinates.
type JVec1 [3]Jet1

// First is p's coordinates' values and first partials.
func (p JVec) First() JVec1 { return JVec1{p[0].First(), p[1].First(), p[2].First()} }

// Add is p + q.
func (p JVec1) Add(q JVec1) JVec1 { return JVec1{p[0].Add(q[0]), p[1].Add(q[1]), p[2].Add(q[2])} }

// Mul is p·k for a scalar k.
func (p JVec1) Mul(k Jet1) JVec1 { return JVec1{p[0].Mul(k), p[1].Mul(k), p[2].Mul(k)} }

// Dot is p·q.
func (p JVec1) Dot(q JVec1) Jet1 { return p[0].Mul(q[0]).Add(p[1].Mul(q[1])).Add(p[2].Mul(q[2])) }

// Div is p/k, each coordinate's Jet1.Div with k's reciprocal read once.
func (p JVec1) Div(k Jet1) (JVec1, bool) {
	r, ok := k.Recip()
	return p.Mul(r), ok
}

// Cross3V is the value of Cross3(a, b) for gradients whose values are a and
// b: the same interval operations in the same order, without the partials.
func Cross3V(a, b [3]Interval) [3]Interval {
	return [3]Interval{
		sub(a[1].Mul(b[2]), a[2].Mul(b[1])),
		sub(a[2].Mul(b[0]), a[0].Mul(b[2])),
		sub(a[0].Mul(b[1]), a[1].Mul(b[0])),
	}
}

// Dot3V is the value of Dot3(a, b) for gradients whose values are a and b.
func Dot3V(a, b [3]Interval) Interval {
	return add(add(a[0].Mul(b[0]), a[1].Mul(b[1])), a[2].Mul(b[2]))
}
