package cornerfamily

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// This file resolves the walls and corners of the family. Take an arc's centre
// c, radius R and σ = +1 where its material is inside (a counter-clockwise
// walk), and a line's inward unit normal n. At offset amount t a moving line is
// n·p = h₀ + t and a moving arc has radius R − σt; the others stay. A corner of
// a line and an arc is c + a·n + s·τ, τ = n turned a quarter turn left, with
//
//   - both moving: a = a₀ + t and s² = (R − σt)² − a² = k − m·t, so
//     t = (k − s²)/m: the corner is quadratic in s, a parabola;
//   - the line staying: a = a₀ and s² = r² − a₀², r = R − σt, a hyperbola. With
//     x = (r + |s|)/|a₀| the corner is a Laurent polynomial in x. Through the
//     centre (a₀ = 0) it is affine in t.
//
// Every other admitted corner is affine in t.

// CornerKind says which parameter a corner's polynomials take.
type CornerKind int

const (
	// Affine corners take x = t.
	Affine CornerKind = iota
	// Parabolic corners take x = s.
	Parabolic
	// Hyperbolic corners take x = (r + |s|)/|a₀|.
	Hyperbolic
)

// Corner is one corner of the family: the point (U, V) and the amount T as
// polynomials in the corner's own parameter.
type Corner struct {
	U, V, T Poly
	Kind    CornerKind
	// X0 is the parameter at amount zero.
	X0 IV
	// Curved corners only: a is the corner's distance from the arc's centre
	// along the line's normal at amount zero, and rate what t adds to it.
	a0     IV
	up     bool // s > 0
	sigma  int64
	radius IV
	// Parabolic only: s² = k − m·t.
	k, m IV
	// The last amount read and the parameter and turn there: one reading asks
	// for the far end many times.
	memoAt            IV
	memoParam, turned IV
	// logs holds the logarithms of the last two parameters integrated between:
	// every reading of one corner integrates between the same two.
	logs [2]struct{ of, is IV }
	next int
}

// logarithm is the package's logarithm of x, kept for the corner.
func (c *Corner) logarithm(x IV) IV {
	for _, e := range c.logs {
		if e.of.Lo == x.Lo && e.of.Hi == x.Hi {
			return e.is
		}
	}
	out := logarithm(x)
	c.logs[c.next].of, c.logs[c.next].is = x, out
	c.next = 1 - c.next
	return out
}

// Curved reports a corner that is not a straight line in the amount.
func (c *Corner) Curved() bool { return c.Kind != Affine }

// Param is the corner's parameter at amount t.
func (c *Corner) Param(t IV) (IV, error) {
	if c.Kind == Affine {
		return t, nil
	}
	if t.Lo == c.memoAt.Lo && t.Hi == c.memoAt.Hi {
		return c.memoParam, nil
	}
	var out IV
	switch c.Kind {
	case Parabolic:
		s2 := Sub(c.k, Mul(c.m, t))
		if !Above(s2) {
			return IV{}, ErrRange
		}
		s, err := Root(s2)
		if err != nil {
			return IV{}, err
		}
		if !c.up {
			s = Neg(s)
		}
		out = s
	default:
		r := Sub(c.radius, Mul(Q(c.sigma, 1), t))
		abs := c.absA()
		s2 := Sub(Square(r), Square(abs))
		if !Above(r) || !Above(s2) {
			return IV{}, ErrRange
		}
		s, err := Root(s2)
		if err != nil {
			return IV{}, err
		}
		if out, err = Quo(Add(r, s), abs); err != nil {
			return IV{}, err
		}
	}
	c.memoAt, c.memoParam, c.turned = t, out, IV{}
	return out, nil
}

// absA is |a₀| of a hyperbolic corner.
func (c *Corner) absA() IV {
	if Below(c.a0) {
		return Neg(c.a0)
	}
	return c.a0
}

// At is the corner at amount t.
func (c *Corner) At(t IV) (Vec, error) {
	x, err := c.Param(t)
	if err != nil {
		return Vec{}, err
	}
	return Vec{c.U.Eval(x), c.V.Eval(x)}, nil
}

// alongS is the signed distance s along the line's τ as a polynomial in x.
func (c *Corner) alongS() Poly {
	if c.Kind == Parabolic {
		return P(Q(0, 1), Q(1, 1))
	}
	half := Mul(c.absA(), Q(1, 2))
	if !c.up {
		half = Neg(half)
	}
	return Poly{Lo: -1, C: []IV{Neg(half), Q(0, 1), half}}
}

// Swung is the angle the corner has turned about its arc's centre since t = 0.
// A tangent corner stays on one radial, so it turns by nothing.
func (c *Corner) Swung(t IV) (IV, error) {
	if c.Kind == Affine {
		return Q(0, 1), nil
	}
	x, err := c.Param(t)
	if err != nil {
		return IV{}, err
	}
	if c.turned.Lo == nil {
		if c.Kind == Parabolic {
			c.turned = Sub(Angle(x, Add(c.a0, t)), Angle(c.X0, c.a0))
		} else {
			s := c.alongS()
			c.turned = Sub(Angle(s.Eval(x), c.a0), Angle(s.Eval(c.X0), c.a0))
		}
	}
	return c.turned, nil
}

// Walk is one wall of a loop: corner From to corner To.
type Walk struct {
	survey2d.SideWalk
	// Moving is set when the wall moves inward with the amount.
	Moving   bool
	From, To int // corner indices; -1 for a whole circle
	// Line: the inward unit normal N, the walk direction E = N turned a
	// quarter turn right, and the line's offset N·p at t = 0.
	N, E Vec
	H0   IV
	// Arc: centre, recorded radius, σ and the signed sweep at t = 0.
	C      Vec
	Rad    IV
	Sigma  int64
	Sweep0 IV
	// start is the arc's start angle at t = 0, kept from its first read.
	start IV
}

// RadiusPoly is r = R − σ·t(x) of a moving arc, and R of one that stays.
func (w *Walk) RadiusPoly(t Poly) Poly {
	if !w.Moving {
		return P(w.Rad)
	}
	return P(w.Rad).Add(t.Scale(Q(-w.Sigma, 1)))
}

// OffsetPoly is the line's offset h₀ + t(x) of a moving line, and h₀ of one
// that stays.
func (w *Walk) OffsetPoly(t Poly) Poly {
	if !w.Moving {
		return P(w.H0)
	}
	return P(w.H0).Add(t)
}

// Loop is one loop of the family.
type Loop struct {
	Record  sectionrecord.LoopRecord
	Walks   []Walk
	Corners []Corner
}

// Family is every loop of a section, the outer one first.
type Family struct {
	Loops []Loop
}

// G1 reports two walls that meet tangentially within the shell tolerance.
func G1(prev, cur survey2d.SideWalk) bool {
	au, av, _ := offset2d.Normalize(prev.TanOutU, prev.TanOutV)
	bu, bv, _ := offset2d.Normalize(cur.TanInU, cur.TanInV)
	return math.Abs(float64(au*bv)-float64(av*bu)) <= offset2d.ShellTol && au*bu+av*bv > 0
}

// New resolves the family of the walls of a section, walks[li] the merged walks
// of records[li] and moving[li] which of them move; a nil moving moves them
// all. A corner outside the family is ErrUnbounded.
func New(records []sectionrecord.LoopRecord, walks [][]survey2d.SideWalk, moving [][]bool) (*Family, error) {
	out := &Family{Loops: make([]Loop, len(records))}
	for li := range records {
		cl := Loop{Record: records[li]}
		for i, w := range walks[li] {
			cw, err := wall(w)
			if err != nil {
				return nil, err
			}
			cw.Moving = moving == nil || moving[li][i]
			cl.Walks = append(cl.Walks, cw)
		}
		n := len(cl.Walks)
		if n == 1 {
			cl.Walks[0].From, cl.Walks[0].To = -1, -1
			out.Loops[li] = cl
			continue
		}
		for i := range n {
			c, err := join(&cl.Walks[(i+n-1)%n], &cl.Walks[i])
			if err != nil {
				return nil, err
			}
			cl.Corners = append(cl.Corners, c)
			cl.Walks[i].From, cl.Walks[(i+n-1)%n].To = i, i
		}
		for i := range n {
			if err := cl.startSweep(i); err != nil {
				return nil, err
			}
		}
		out.Loops[li] = cl
	}
	return out, nil
}

// wall reads one walk's carrier exactly from its recorded numbers. An
// endpoint the walk states only within a bound is widened by it.
func wall(w survey2d.SideWalk) (Walk, error) {
	out := Walk{SideWalk: w}
	wide := func(v, bound float64) (IV, error) {
		if proofbound.IsNonFinite(v) || proofbound.IsNonFinite(bound) {
			return IV{}, ErrUnbounded
		}
		return proofbound.IntervalWiden(F(v), new(big.Rat).SetFloat64(bound)), nil
	}
	su, err := wide(w.StartU, w.StartBound.U)
	if err != nil {
		return out, err
	}
	sv, err := wide(w.StartV, w.StartBound.V)
	if err != nil {
		return out, err
	}
	if w.IsCircular() {
		out.C = PointVec(w.CU, w.CV)
		if w.Closed {
			if out.Rad, err = wide(w.Radius, w.RadiusBound); err != nil {
				return out, err
			}
		} else {
			d := Minus(Vec{su, sv}, out.C)
			if out.Rad, err = Root(Dot(d, d)); err != nil {
				return out, err
			}
		}
		out.Sigma = 1
		if w.Th1 < w.Th0 {
			out.Sigma = -1
		}
		out.Sweep0 = Mul(proofbound.TwoPiInterval(), Q(out.Sigma, 1))
		return out, nil
	}
	eu, err := wide(w.EndU, w.EndBound.U)
	if err != nil {
		return out, err
	}
	ev, err := wide(w.EndV, w.EndBound.V)
	if err != nil {
		return out, err
	}
	d := Vec{Sub(eu, su), Sub(ev, sv)}
	length, err := Root(Dot(d, d))
	if err != nil {
		return out, err
	}
	for i := range out.E {
		if out.E[i], err = Quo(d[i], length); err != nil {
			return out, err
		}
	}
	out.N = Vec{Neg(out.E[1]), out.E[0]}
	out.H0 = Dot(out.N, Vec{su, sv})
	return out, nil
}

// join is the corner at cur's start as a function of the offset amount.
func join(prev, cur *Walk) (Corner, error) {
	v := PointVec(cur.StartU, cur.StartV)
	t := P(Q(0, 1), Q(1, 1))
	affine := func(du, dv IV) Corner {
		return Corner{U: P(v[0], du), V: P(v[1], dv), T: t}
	}
	fixed := Corner{U: P(v[0]), V: P(v[1]), T: t}
	if G1(prev.SideWalk, cur.SideWalk) {
		switch {
		case prev.Moving != cur.Moving:
			return Corner{}, ErrUnbounded
		case !cur.Moving:
			return fixed, nil
		case !cur.IsCircular():
			return affine(cur.N[0], cur.N[1]), nil
		case !prev.IsCircular():
			return affine(prev.N[0], prev.N[1]), nil
		}
		var d [2]IV
		for i := range d {
			q, err := Quo(Mul(Sub(cur.C[i], v[i]), Q(cur.Sigma, 1)), cur.Rad)
			if err != nil {
				return Corner{}, err
			}
			d[i] = q
		}
		return affine(d[0], d[1]), nil
	}
	if !prev.Moving && !cur.Moving {
		return fixed, nil
	}
	if !prev.IsCircular() && !cur.IsCircular() {
		// n1·W = the first rate and n2·W = the second.
		det := Cross(prev.N, cur.N)
		var nu, nv IV
		switch {
		case prev.Moving && cur.Moving:
			nu, nv = Sub(cur.N[1], prev.N[1]), Sub(prev.N[0], cur.N[0])
		case prev.Moving:
			nu, nv = cur.N[1], Neg(cur.N[0])
		default:
			nu, nv = Neg(prev.N[1]), prev.N[0]
		}
		wu, err := Quo(nu, det)
		if err != nil {
			return Corner{}, err
		}
		wv, err := Quo(nv, det)
		if err != nil {
			return Corner{}, err
		}
		return affine(wu, wv), nil
	}
	if prev.IsCircular() && cur.IsCircular() {
		return Corner{}, ErrUnbounded
	}
	line, arc := prev, cur
	if prev.IsCircular() {
		line, arc = cur, prev
	}
	if !arc.Moving {
		return Corner{}, ErrUnbounded // an ellipse
	}
	n := line.N
	tau := Vec{Neg(n[1]), n[0]}
	q := Minus(v, arc.C)
	c := Corner{Kind: Parabolic, a0: Sub(line.H0, Dot(n, arc.C)), sigma: arc.Sigma, radius: arc.Rad}
	side := Dot(tau, q)
	if !Above(side) && !Below(side) {
		return c, ErrRange
	}
	c.up = Above(side)
	if line.Moving {
		return parabola(c, arc.C, n, tau)
	}
	if c.a0.Lo.Sign() == 0 && c.a0.Hi.Sign() == 0 {
		// The line runs through the centre: s = ±(R − σt).
		along := P(c.radius, Q(-c.sigma, 1))
		if !c.up {
			along = along.Scale(Q(-1, 1))
		}
		return Corner{T: t, U: P(arc.C[0]).Add(along.Scale(tau[0])), V: P(arc.C[1]).Add(along.Scale(tau[1]))}, nil
	}
	return hyperbola(c, arc.C, n, tau)
}

func parabola(c Corner, centre, n, tau Vec) (Corner, error) {
	c.k = Sub(Square(c.radius), Square(c.a0))
	c.m = Mul(Q(2, 1), Add(c.a0, Mul(Q(c.sigma, 1), c.radius)))
	inv, err := Quo(Q(1, 1), c.m)
	if err != nil {
		return c, err
	}
	c.T = P(Mul(c.k, inv), Q(0, 1), Neg(inv))
	a := P(c.a0).Add(c.T)
	c.U = P(centre[0]).Add(a.Scale(n[0])).Add(P(Q(0, 1), tau[0]))
	c.V = P(centre[1]).Add(a.Scale(n[1])).Add(P(Q(0, 1), tau[1]))
	c.X0, err = c.Param(Q(0, 1))
	return c, err
}

func hyperbola(c Corner, centre, n, tau Vec) (Corner, error) {
	c.Kind = Hyperbolic
	if !Above(c.a0) && !Below(c.a0) {
		return c, ErrUnbounded
	}
	// r = |a₀|(x + 1/x)/2 and t = σ(R − r).
	half := Mul(c.absA(), Q(1, 2))
	scaled := Mul(half, Q(-c.sigma, 1))
	c.T = Poly{Lo: -1, C: []IV{scaled, Mul(c.radius, Q(c.sigma, 1)), scaled}}
	s := c.alongS()
	c.U = P(Add(centre[0], Mul(c.a0, n[0]))).Add(s.Scale(tau[0]))
	c.V = P(Add(centre[1], Mul(c.a0, n[1]))).Add(s.Scale(tau[1]))
	var err error
	c.X0, err = c.Param(Q(0, 1))
	return c, err
}

// startSweep encloses arc walk i's signed sweep at t = 0 from its two corners,
// choosing the turn the recorded walk states.
func (cl *Loop) startSweep(i int) error {
	w := &cl.Walks[i]
	if !w.IsCircular() {
		return nil
	}
	from, err := cl.Corners[w.From].At(Q(0, 1))
	if err != nil {
		return err
	}
	to, err := cl.Corners[w.To].At(Q(0, 1))
	if err != nil {
		return err
	}
	p, q := Minus(from, w.C), Minus(to, w.C)
	y, x := Cross(p, q), Dot(p, q)
	if Below(x) && !Above(y) && !Below(y) {
		return ErrUnbounded
	}
	w.Sweep0 = Angle(y, x)
	turns := math.Round((w.Th1 - w.Th0 - FloatOf(w.Sweep0)) / (2 * math.Pi))
	w.Sweep0 = Add(w.Sweep0, Mul(proofbound.TwoPiInterval(), F(turns)))
	if math.Abs(FloatOf(w.Sweep0)-(w.Th1-w.Th0)) > 1e-6 {
		return ErrUnbounded
	}
	return nil
}

// Sweep is arc walk w's signed sweep at amount t.
func (cl *Loop) Sweep(w *Walk, t IV) (IV, error) {
	if w.From < 0 {
		return w.Sweep0, nil
	}
	a, err := cl.Corners[w.From].Swung(t)
	if err != nil {
		return IV{}, err
	}
	b, err := cl.Corners[w.To].Swung(t)
	if err != nil {
		return IV{}, err
	}
	return Add(w.Sweep0, Sub(b, a)), nil
}

// RequireWalls proves that every wall keeps a positive length and every arc a
// sweep short of a full turn at every amount between lo and hi, halving the
// range until an enclosure decides. A wall it cannot prove present refuses.
func (f *Family) RequireWalls(budget *proofbound.WorkBudget, lo, hi *big.Rat, depth int) error {
	if err := survey2d.WallBudgetStep(budget); err != nil {
		return err
	}
	t := proofbound.Interval(lo, hi)
	ok := true
	for li := range f.Loops {
		cl := &f.Loops[li]
		for i := range cl.Walks {
			w := &cl.Walks[i]
			if w.IsCircular() {
				sweep, err := cl.Sweep(w, t)
				if err != nil {
					return err
				}
				sweep = Mul(sweep, Q(w.Sigma, 1))
				r := w.RadiusPoly(P(Q(0, 1), Q(1, 1))).Eval(t)
				ok = ok && Above(r) && (w.From < 0 || (Above(sweep) && Below(Sub(sweep, proofbound.TwoPiInterval()))))
				continue
			}
			p, err := cl.Corners[w.From].At(t)
			if err != nil {
				return err
			}
			q, err := cl.Corners[w.To].At(t)
			if err != nil {
				return err
			}
			ok = ok && Above(Dot(w.E, Minus(q, p)))
		}
	}
	if ok {
		return nil
	}
	if depth == 0 {
		return ErrRange
	}
	mid := new(big.Rat).Add(lo, hi)
	mid.Quo(mid, big.NewRat(2, 1))
	if err := f.RequireWalls(budget, lo, mid, depth-1); err != nil {
		return err
	}
	return f.RequireWalls(budget, mid, hi, depth-1)
}
