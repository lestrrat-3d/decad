package cornerfamily

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// This file reads a corner's own curve between amounts 0 and d, lifted with
// height = rise·t: its arc length, the points where it turns along an axis, and
// how far its chords stand from it.

// hyperbolaPieces is how many pieces a hyperbolic corner's length is enclosed
// over. The curve is plane and convex, so its chords are shorter than it and
// its tangents longer.
const hyperbolaPieces = 64

// Length is the arc length of the corner's curve from amount 0 to d.
func (c *Corner) Length(d, rise IV) (IV, error) {
	return c.length(d, rise, hyperbolaPieces)
}

// LengthIn is Length with a hyperbolic corner's length enclosed over pieces
// pieces: fewer pieces cost less and enclose it more widely.
func (c *Corner) LengthIn(d, rise IV, pieces int) (IV, error) {
	return c.length(d, rise, int64(pieces))
}

func (c *Corner) length(d, rise IV, pieces int64) (IV, error) {
	switch c.Kind {
	case Parabolic:
		x1, err := c.Param(d)
		if err != nil {
			return IV{}, err
		}
		return parabolaLength([]Poly{c.U, c.V, c.T.Scale(rise)}, c.X0, x1)
	case Hyperbolic:
		return c.hyperbolaLength(d, rise, pieces)
	}
	p, err := c.At(Q(0, 1))
	if err != nil {
		return IV{}, err
	}
	q, err := c.At(d)
	if err != nil {
		return IV{}, err
	}
	w, z := Minus(q, p), Mul(d, rise)
	return Root(Add(Dot(w, w), Square(z)))
}

// hyperbolaLength encloses the length of z = rise·t, s = √((R − σt)² − a₀²).
// In (s, t) the curve is convex, so the chords through evenly spaced amounts
// bound it below and the tangents at them bound it above.
func (c *Corner) hyperbolaLength(d, rise IV, pieces int64) (IV, error) {
	abs := c.absA()
	// at is (s, ds/dt) at amount t: s² = r² − a₀², ds/dt = −σ·r/s.
	at := func(t IV) (IV, IV, error) {
		r := Sub(c.radius, Mul(Q(c.sigma, 1), t))
		s, err := Root(Sub(Square(r), Square(abs)))
		if err != nil {
			return IV{}, IV{}, err
		}
		slope, err := Quo(Mul(Q(-c.sigma, 1), r), s)
		return s, slope, err
	}
	speed := func(ds IV) (IV, error) { return Root(Add(Square(ds), Square(rise))) }
	lower, upper := Q(0, 1), Q(0, 1)
	s0, m0, err := at(Q(0, 1))
	if err != nil {
		return IV{}, err
	}
	step := Mul(d, Q(1, pieces))
	for i := int64(1); i <= pieces; i++ {
		s1, m1, err := at(Mul(d, Q(i, pieces)))
		if err != nil {
			return IV{}, err
		}
		ds := Sub(s1, s0)
		chord, err := Root(Add(Square(ds), Square(Mul(step, rise))))
		if err != nil {
			return IV{}, err
		}
		lower = Add(lower, chord)
		// The two tangents meet first of the way along the step.
		first, err := Quo(Sub(ds, Mul(m1, step)), Sub(m0, m1))
		if err != nil {
			return IV{}, err
		}
		a, err := speed(m0)
		if err != nil {
			return IV{}, err
		}
		b, err := speed(m1)
		if err != nil {
			return IV{}, err
		}
		upper = Add(upper, Add(Mul(first, a), Mul(Sub(step, first), b)))
		s0, m0 = s1, m1
	}
	if Below(upper) { // d is negative
		lower, upper = Neg(lower), Neg(upper)
	}
	return Hull(lower, upper), nil
}

// parabolaLength is the arc length of the quadratic curve p between x0 and x1:
// its speed squared is α·x² + β·x + γ, whose root integrates to a square root
// and an inverse hyperbolic sine.
func parabolaLength(p []Poly, x0, x1 IV) (IV, error) {
	alpha, beta, gamma := Q(0, 1), Q(0, 1), Q(0, 1)
	for _, q := range p {
		b, c := q.Coef(1), q.Coef(2)
		alpha = Add(alpha, Mul(Q(4, 1), Square(c)))
		beta = Add(beta, Mul(Q(4, 1), Mul(b, c)))
		gamma = Add(gamma, Square(b))
	}
	disc := Sub(Mul(Q(4, 1), Mul(alpha, gamma)), Square(beta))
	if !Above(alpha) || !Above(disc) {
		return IV{}, ErrUnbounded
	}
	rootAlpha, err := Root(alpha)
	if err != nil {
		return IV{}, err
	}
	rootDisc, err := Root(disc)
	if err != nil {
		return IV{}, err
	}
	primitive := func(x IV) (IV, error) {
		slope := Add(Mul(Q(2, 1), Mul(alpha, x)), beta)
		speed, err := Root(Add(Add(Mul(alpha, Square(x)), Mul(beta, x)), gamma))
		if err != nil {
			return IV{}, err
		}
		first, err := Quo(Mul(slope, speed), Mul(Q(4, 1), alpha))
		if err != nil {
			return IV{}, err
		}
		arg, err := Quo(slope, rootDisc)
		if err != nil {
			return IV{}, err
		}
		second, err := Quo(Mul(disc, trim(proofbound.AsinhInterval(arg))), Mul(Q(8, 1), Mul(alpha, rootAlpha)))
		if err != nil {
			return IV{}, err
		}
		return Add(first, second), nil
	}
	a, err := primitive(x0)
	if err != nil {
		return IV{}, err
	}
	b, err := primitive(x1)
	if err != nil {
		return IV{}, err
	}
	out := Sub(b, a)
	if Below(out) {
		out = Neg(out)
	}
	return out, nil
}

// Turns are the points of the corner's curve, strictly between amounts 0 and d,
// where gu·u + gv·v + gt·t is stationary: each as (u, v, t).
func (c *Corner) Turns(gu, gv, gt, d IV) ([][3]IV, error) {
	at := func(x IV) [][3]IV { return [][3]IV{{c.U.Eval(x), c.V.Eval(x), c.T.Eval(x)}} }
	switch c.Kind {
	case Parabolic:
		q := c.U.Scale(gu).Add(c.V.Scale(gv)).Add(c.T.Scale(gt))
		c2, c1 := q.Coef(2), q.Coef(1)
		if !Above(c2) && !Below(c2) {
			return nil, nil
		}
		x, err := Quo(Neg(c1), Mul(c2, Q(2, 1)))
		if err != nil {
			return nil, err
		}
		x1, err := c.Param(d)
		if err != nil {
			return nil, err
		}
		span := Hull(c.X0, x1)
		if x.Hi.Cmp(span.Lo) < 0 || x.Lo.Cmp(span.Hi) > 0 {
			return nil, nil
		}
		return at(x), nil
	case Hyperbolic:
		// With a = α·x and b = β/x the reading is (a + b) plus a constant, which
		// is stationary at x² = β/α.
		q := c.U.Scale(gu).Add(c.V.Scale(gv)).Add(c.T.Scale(gt))
		alpha, beta := q.Coef(1), q.Coef(-1)
		if !Above(alpha) && !Below(alpha) {
			return nil, nil
		}
		s, err := Quo(beta, alpha)
		if err != nil {
			return nil, err
		}
		if !Above(s) {
			return nil, nil
		}
		x, err := Root(s)
		if err != nil {
			return nil, err
		}
		x1, err := c.Param(d)
		if err != nil {
			return nil, err
		}
		span := Hull(c.X0, x1)
		if x.Hi.Cmp(span.Lo) < 0 || x.Lo.Cmp(span.Hi) > 0 {
			return nil, nil
		}
		return at(x), nil
	}
	return nil, nil
}

// Sag bounds how far the chords of the corner's curve between levels equal
// steps of the amount stand from it.
func (c *Corner) Sag(d, rise IV, levels int) (float64, error) {
	upper := func(a IV) float64 { return proofbound.RatFloatUp(proofbound.IntervalAbsUpper(a)) }
	part := func(j int) IV { return Mul(d, Q(int64(j), int64(levels))) }
	switch c.Kind {
	case Parabolic:
		curve, err := Root(Add(Add(Square(c.U.Coef(2)), Square(c.V.Coef(2))), Square(Mul(c.T.Coef(2), rise))))
		if err != nil {
			return 0, err
		}
		prev, err := c.Param(part(0))
		if err != nil {
			return 0, err
		}
		worst := 0.0
		for j := 1; j <= levels; j++ {
			next, err := c.Param(part(j))
			if err != nil {
				return 0, err
			}
			h := upper(Sub(next, prev))
			worst = math.Max(worst, proofbound.ProductUpper(upper(curve), proofbound.ProductUpper(h, h))/4)
			prev = next
		}
		return worst, nil
	case Hyperbolic:
		// s(t) has |s″| = a₀²/s³, largest where s is least, and a chord over a
		// step h stands within |s″|·h²/8 of it.
		s, err := Root(Sub(Square(c.radius), Square(c.absA())))
		if err != nil {
			return 0, err
		}
		end, err := Root(Sub(Square(Sub(c.radius, Mul(Q(c.sigma, 1), d))), Square(c.absA())))
		if err != nil {
			return 0, err
		}
		if end.Lo.Cmp(s.Lo) < 0 {
			s = end
		}
		bend, err := Quo(Square(c.absA()), Mul(s, Square(s)))
		if err != nil {
			return 0, err
		}
		h := upper(Mul(d, Q(1, int64(levels))))
		return proofbound.ProductUpper(upper(bend), proofbound.ProductUpper(h, h)) / 8, nil
	}
	return 0, nil
}
