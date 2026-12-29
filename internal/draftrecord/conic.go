package draftrecord

import (
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// This file is the offset family of a section where a line meets an arc at an
// angle (agent-docs/modify-design.md Part D §15). Take the arc's centre c,
// radius R and σ = +1 where its material is inside (a counter-clockwise walk),
// and the line's inward unit normal n. At offset amount t the corner is
// c + a·n + s·τ with a = a0 + t, τ = n turned a quarter turn left, and
// s² = (R − σt)² − a² = k − m·t, so t = (k − s²)/m: the corner is a quadratic
// polynomial in s, a parabola. Every other corner of the family is affine in t.
// Each reading of the section is therefore a sum over its corners of a
// polynomial in the corner's parameter and, at an arc's end, of r^p·t^q times
// the corner's angle, which integration by parts turns into a polynomial and
// one arctangent at the far end. Everything is enclosed in rational intervals.

// iv is a rational interval; poly is a polynomial with interval coefficients,
// lowest degree first.
type (
	iv   = proofbound.RatInterval
	poly []iv
	vec  [2]iv
)

func ivF(v float64) iv          { return proofbound.PointInterval(new(big.Rat).SetFloat64(v)) }
func ivQ(n, d int64) iv         { return proofbound.PointInterval(big.NewRat(n, d)) }
func add(a, b iv) iv            { return trim(proofbound.IntervalAdd(a, b)) }
func sub(a, b iv) iv            { return trim(proofbound.IntervalSub(a, b)) }
func mul(a, b iv) iv            { return trim(proofbound.IntervalMul(a, b)) }
func neg(a iv) iv               { return proofbound.IntervalNeg(a) }
func sq(a iv) iv                { return trim(proofbound.IntervalSquare(a)) }
func above(a iv) bool           { return a.Lo.Sign() > 0 }
func below(a iv) bool           { return a.Hi.Sign() < 0 }
func floatOf(a iv) float64      { f, _ := new(big.Rat).Add(a.Lo, a.Hi).Float64(); return f / 2 }
func errorOf(a iv) float64      { return proofbound.IntervalFloatError(a, floatOf(a)) }
func dot(a, b vec) iv           { return add(mul(a[0], b[0]), mul(a[1], b[1])) }
func cross(a, b vec) iv         { return sub(mul(a[0], b[1]), mul(a[1], b[0])) }
func vsub(a, b vec) vec         { return vec{sub(a[0], b[0]), sub(a[1], b[1])} }
func pointVec(u, v float64) vec { return vec{ivF(u), ivF(v)} }

// gridBits is the dyadic grid every interval is rounded outward to, so that
// the denominators of a long chain stay short.
const gridBits = 96

func trim(a iv) iv {
	lo, hi := a.Lo, a.Hi
	if lo.Denom().BitLen() > gridBits {
		lo = proofbound.RatFloorGrid(lo, gridBits)
	}
	if hi.Denom().BitLen() > gridBits {
		hi = new(big.Rat).Neg(proofbound.RatFloorGrid(new(big.Rat).Neg(hi), gridBits))
	}
	return proofbound.Interval(lo, hi)
}

func quo(a, b iv) (iv, error) {
	out, ok := proofbound.IntervalQuo(a, b)
	if !ok {
		return iv{}, errConicUnbounded
	}
	return trim(out), nil
}

func root(a iv) (iv, error) {
	out, ok := proofbound.SqrtInterval(a)
	if !ok {
		return iv{}, errConicUnbounded
	}
	return out, nil
}

// angle encloses atan2(y, x) over a box that does not meet the branch cut.
func angle(y, x iv) iv {
	var out iv
	for i, p := range [][2]*big.Rat{{y.Lo, x.Lo}, {y.Lo, x.Hi}, {y.Hi, x.Lo}, {y.Hi, x.Hi}} {
		a := proofbound.Atan2Interval(p[0], p[1], false)
		if i == 0 {
			out = a
			continue
		}
		out = hull(out, a)
	}
	return trim(out)
}

func hull(a, b iv) iv {
	lo, hi := a.Lo, a.Hi
	if b.Lo.Cmp(lo) < 0 {
		lo = b.Lo
	}
	if b.Hi.Cmp(hi) > 0 {
		hi = b.Hi
	}
	return proofbound.Interval(lo, hi)
}

func pk(c ...iv) poly { return poly(c) }

func (p poly) add(o poly) poly {
	out := make(poly, max(len(p), len(o)))
	for i := range out {
		out[i] = ivQ(0, 1)
		if i < len(p) {
			out[i] = add(out[i], p[i])
		}
		if i < len(o) {
			out[i] = add(out[i], o[i])
		}
	}
	return out
}

func (p poly) scale(k iv) poly {
	out := make(poly, len(p))
	for i := range p {
		out[i] = mul(p[i], k)
	}
	return out
}

func (p poly) mul(o poly) poly {
	out := make(poly, len(p)+len(o)-1)
	for i := range out {
		out[i] = ivQ(0, 1)
	}
	for i := range p {
		for j := range o {
			out[i+j] = add(out[i+j], mul(p[i], o[j]))
		}
	}
	return out
}

func (p poly) derivative() poly {
	out := make(poly, max(len(p)-1, 1))
	out[0] = ivQ(0, 1)
	for i := 1; i < len(p); i++ {
		out[i-1] = mul(p[i], ivQ(int64(i), 1))
	}
	return out
}

func (p poly) eval(x iv) iv {
	out := ivQ(0, 1)
	for _, c := range slices.Backward(p) {
		out = add(mul(out, x), c)
	}
	return out
}

// integral is ∫ p dx from x0 to x1.
func (p poly) integral(x0, x1 iv) iv {
	anti := make(poly, len(p)+1)
	anti[0] = ivQ(0, 1)
	for i := range p {
		anti[i+1] = mul(p[i], ivQ(1, int64(i+1)))
	}
	return sub(anti.eval(x1), anti.eval(x0))
}

// conicCorner is one corner of the offset family: the point (u, v) and the
// amount t as polynomials in the corner's own parameter x. An affine corner's
// x is t itself. A parabolic corner's x is s, with a(x) = a0 + t(x) and s of
// the sign of x0.
type conicCorner struct {
	u, v, t   poly
	parabolic bool
	// Parabolic only.
	k, m, a0 iv
	x0       iv
	up       bool // s > 0
	// The last amount read and the parameter and turn there: one reading asks
	// for the far end many times.
	memoAt            iv
	memoParam, turned iv
}

// param is the corner's parameter at amount t.
func (c *conicCorner) param(t iv) (iv, error) {
	if !c.parabolic {
		return t, nil
	}
	if t.Lo == c.memoAt.Lo && t.Hi == c.memoAt.Hi {
		return c.memoParam, nil
	}
	s2 := sub(c.k, mul(c.m, t))
	if !above(s2) {
		return iv{}, errConicRange
	}
	s, err := root(s2)
	if err != nil {
		return iv{}, err
	}
	if !c.up {
		s = neg(s)
	}
	c.memoAt, c.memoParam, c.turned = t, s, iv{}
	return s, nil
}

func (c *conicCorner) at(t iv) (vec, error) {
	x, err := c.param(t)
	if err != nil {
		return vec{}, err
	}
	return vec{c.u.eval(x), c.v.eval(x)}, nil
}

// swung is the angle the corner has turned about its arc's centre since t = 0.
// A G1 corner stays on one radial, so it turns by nothing.
func (c *conicCorner) swung(t iv) (iv, error) {
	if !c.parabolic {
		return ivQ(0, 1), nil
	}
	s, err := c.param(t)
	if err != nil {
		return iv{}, err
	}
	if c.turned.Lo == nil {
		c.turned = sub(angle(s, add(c.a0, t)), angle(c.x0, c.a0))
	}
	return c.turned, nil
}

// conicWalk is one wall of a loop: corner from to corner to.
type conicWalk struct {
	survey2d.SideWalk
	from, to int // corner indices; -1 for a whole circle
	// Line: the inward unit normal n, the walk direction e = n turned a
	// quarter turn right, and the line's offset n·p at t = 0.
	n, e vec
	h0   iv
	// Arc: centre, recorded radius, σ and the signed sweep at t = 0.
	c      vec
	radius iv
	sigma  int64
	sweep0 iv
}

type conicLoop struct {
	loop    sectionrecord.LoopRecord
	walks   []conicWalk
	corners []conicCorner
}

// radiusPoly is r = R − σ·t(x).
func (w *conicWalk) radiusPoly(t poly) poly {
	return pk(w.radius).add(t.scale(ivQ(-w.sigma, 1)))
}

var (
	errConicUnbounded = fmt.Errorf(`%w: this evaluator cannot enclose a corner where a line meets an arc at an angle for this section (draft SD24)`, decaderr.ErrUnsupported)
	errConicRange     = fmt.Errorf(`%w: the taper carries a corner where a line meets an arc to the point the two no longer meet, or consumes a wall there, before the far end (draft SD24)`, decaderr.ErrUnsupported)
)

// analyzeConic resolves a section that holds a corner where a line meets an arc
// at an angle. It returns nil loops and no error for every other section,
// including one with an arc-arc corner or a free-form walk, which the
// straight-ruled path refuses under its own rows.
func analyzeConic(budget *proofbound.WorkBudget, profile momentinput.Profile, work *freeform.FreeformWork) ([]conicLoop, error) {
	records := append([]sectionrecord.LoopRecord{profile.Outer}, profile.Holes...)
	walks := make([][]survey2d.SideWalk, len(records))
	found := false
	for li, loop := range records {
		raw := make([]survey2d.SideWalk, len(loop.Segments))
		for i, seg := range loop.Segments {
			if err := survey2d.WallBudgetStep(budget); err != nil {
				return nil, err
			}
			w, err := boundarywalk.WalkOf(seg, work)
			if err != nil {
				return nil, err
			}
			analytic := boundarywalk.RequireAnalyticWalk(w, "a tapered extrude") == nil
			if !analytic {
				return nil, nil
			}
			raw[i] = survey2d.SideWalk{SegmentWalk: w, Segs: []int{i}}
		}
		merged, err := boundarywalk.CoalesceWalksBudget(raw, budget)
		if err != nil {
			return nil, err
		}
		if len(merged) == 0 || (len(merged) == 1 && !merged[0].Closed) {
			return nil, nil
		}
		walks[li] = merged
		for i := range merged {
			prev, cur := merged[(i+len(merged)-1)%len(merged)], merged[i]
			if cur.Closed || g1Corner(prev, cur) {
				continue
			}
			switch {
			case prev.IsCircular() && cur.IsCircular():
				return nil, nil
			case prev.IsCircular() || cur.IsCircular():
				found = true
			}
		}
	}
	if !found {
		return nil, nil
	}
	out := make([]conicLoop, len(records))
	for li := range records {
		cl := conicLoop{loop: records[li]}
		for _, w := range walks[li] {
			cw, err := conicWall(w)
			if err != nil {
				return nil, err
			}
			cl.walks = append(cl.walks, cw)
		}
		n := len(cl.walks)
		if n == 1 {
			cl.walks[0].from, cl.walks[0].to = -1, -1
			out[li] = cl
			continue
		}
		for i := range n {
			c, err := conicJoin(&cl.walks[(i+n-1)%n], &cl.walks[i])
			if err != nil {
				return nil, err
			}
			cl.corners = append(cl.corners, c)
			cl.walks[i].from, cl.walks[(i+n-1)%n].to = i, i
		}
		for i := range n {
			if err := cl.startSweep(i); err != nil {
				return nil, err
			}
		}
		out[li] = cl
	}
	return out, nil
}

func g1Corner(prev, cur survey2d.SideWalk) bool {
	au, av, _ := offset2d.Normalize(prev.TanOutU, prev.TanOutV)
	bu, bv, _ := offset2d.Normalize(cur.TanInU, cur.TanInV)
	return math.Abs(float64(au*bv)-float64(av*bu)) <= offset2d.ShellTol && au*bu+av*bv > 0
}

// conicWall reads one walk's carrier exactly from its recorded numbers. An
// endpoint the walk states only within a bound is widened by it.
func conicWall(w survey2d.SideWalk) (conicWalk, error) {
	out := conicWalk{SideWalk: w}
	wide := func(v, bound float64) (iv, error) {
		if proofbound.IsNonFinite(v) || proofbound.IsNonFinite(bound) {
			return iv{}, errConicUnbounded
		}
		return proofbound.IntervalWiden(ivF(v), new(big.Rat).SetFloat64(bound)), nil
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
		out.c = pointVec(w.CU, w.CV)
		if w.Closed {
			if out.radius, err = wide(w.Radius, w.RadiusBound); err != nil {
				return out, err
			}
		} else {
			d := vsub(vec{su, sv}, out.c)
			if out.radius, err = root(dot(d, d)); err != nil {
				return out, err
			}
		}
		out.sigma = 1
		if w.Th1 < w.Th0 {
			out.sigma = -1
		}
		out.sweep0 = mul(proofbound.TwoPiInterval(), ivQ(out.sigma, 1))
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
	d := vec{sub(eu, su), sub(ev, sv)}
	length, err := root(dot(d, d))
	if err != nil {
		return out, err
	}
	for i := range out.e {
		if out.e[i], err = quo(d[i], length); err != nil {
			return out, err
		}
	}
	out.n = vec{neg(out.e[1]), out.e[0]}
	out.h0 = dot(out.n, vec{su, sv})
	return out, nil
}

// conicJoin is the corner at cur's start as a function of the offset amount.
func conicJoin(prev, cur *conicWalk) (conicCorner, error) {
	v := pointVec(cur.StartU, cur.StartV)
	t := pk(ivQ(0, 1), ivQ(1, 1))
	affine := func(du, dv iv) conicCorner {
		return conicCorner{u: pk(v[0], du), v: pk(v[1], dv), t: t}
	}
	if g1Corner(prev.SideWalk, cur.SideWalk) {
		if !cur.IsCircular() {
			return affine(cur.n[0], cur.n[1]), nil
		}
		if !prev.IsCircular() {
			return affine(prev.n[0], prev.n[1]), nil
		}
		var d [2]iv
		for i := range d {
			q, err := quo(mul(sub(cur.c[i], v[i]), ivQ(cur.sigma, 1)), cur.radius)
			if err != nil {
				return conicCorner{}, err
			}
			d[i] = q
		}
		return affine(d[0], d[1]), nil
	}
	if !prev.IsCircular() && !cur.IsCircular() {
		// n1·W = 1 and n2·W = 1.
		det := cross(prev.n, cur.n)
		wu, err := quo(sub(cur.n[1], prev.n[1]), det)
		if err != nil {
			return conicCorner{}, err
		}
		wv, err := quo(sub(prev.n[0], cur.n[0]), det)
		if err != nil {
			return conicCorner{}, err
		}
		return affine(wu, wv), nil
	}
	line, arc := prev, cur
	if prev.IsCircular() {
		line, arc = cur, prev
	}
	n := line.n
	tau := vec{neg(n[1]), n[0]}
	q := vsub(v, arc.c)
	c := conicCorner{parabolic: true, a0: sub(line.h0, dot(n, arc.c))}
	side := dot(tau, q)
	if !above(side) && !below(side) {
		return c, errConicRange
	}
	c.up = above(side)
	c.k = sub(sq(arc.radius), sq(c.a0))
	c.m = mul(ivQ(2, 1), add(c.a0, mul(ivQ(arc.sigma, 1), arc.radius)))
	inv, err := quo(ivQ(1, 1), c.m)
	if err != nil {
		return c, err
	}
	c.t = pk(mul(c.k, inv), ivQ(0, 1), neg(inv))
	a := pk(c.a0).add(c.t)
	c.u = pk(arc.c[0]).add(a.scale(n[0])).add(pk(ivQ(0, 1), tau[0]))
	c.v = pk(arc.c[1]).add(a.scale(n[1])).add(pk(ivQ(0, 1), tau[1]))
	c.x0, err = c.param(ivQ(0, 1))
	return c, err
}

// startSweep encloses arc walk i's signed sweep at t = 0 from its two corners,
// choosing the turn the recorded walk states.
func (cl *conicLoop) startSweep(i int) error {
	w := &cl.walks[i]
	if !w.IsCircular() {
		return nil
	}
	from, err := cl.corners[w.from].at(ivQ(0, 1))
	if err != nil {
		return err
	}
	to, err := cl.corners[w.to].at(ivQ(0, 1))
	if err != nil {
		return err
	}
	p, q := vsub(from, w.c), vsub(to, w.c)
	y, x := cross(p, q), dot(p, q)
	if below(x) && !above(y) && !below(y) {
		return errConicUnbounded
	}
	w.sweep0 = angle(y, x)
	turns := math.Round((w.Th1 - w.Th0 - floatOf(w.sweep0)) / (2 * math.Pi))
	w.sweep0 = add(w.sweep0, mul(proofbound.TwoPiInterval(), ivF(turns)))
	if math.Abs(floatOf(w.sweep0)-(w.Th1-w.Th0)) > 1e-6 {
		return errConicUnbounded
	}
	return nil
}

// sweep is arc walk w's signed sweep at amount t.
func (cl *conicLoop) sweep(w *conicWalk, t iv) (iv, error) {
	if w.from < 0 {
		return w.sweep0, nil
	}
	a, err := cl.corners[w.from].swung(t)
	if err != nil {
		return iv{}, err
	}
	b, err := cl.corners[w.to].swung(t)
	if err != nil {
		return iv{}, err
	}
	return add(w.sweep0, sub(b, a)), nil
}

// requireWalls proves that every wall keeps a positive length and every arc a
// sweep short of a full turn at every amount between lo and hi, halving the
// range until an enclosure decides. A wall it cannot prove present refuses.
func requireWalls(budget *proofbound.WorkBudget, loops []conicLoop, lo, hi *big.Rat, depth int) error {
	if err := survey2d.WallBudgetStep(budget); err != nil {
		return err
	}
	t := proofbound.Interval(lo, hi)
	ok := true
	for li := range loops {
		cl := &loops[li]
		for i := range cl.walks {
			w := &cl.walks[i]
			if w.IsCircular() {
				sweep, err := cl.sweep(w, t)
				if err != nil {
					return err
				}
				sweep = mul(sweep, ivQ(w.sigma, 1))
				r := w.radiusPoly(pk(ivQ(0, 1), ivQ(1, 1))).eval(t)
				ok = ok && above(r) && (w.from < 0 || (above(sweep) && below(sub(sweep, proofbound.TwoPiInterval()))))
				continue
			}
			p, err := cl.corners[w.from].at(t)
			if err != nil {
				return err
			}
			q, err := cl.corners[w.to].at(t)
			if err != nil {
				return err
			}
			ok = ok && above(dot(w.e, vsub(q, p)))
		}
	}
	if ok {
		return nil
	}
	if depth == 0 {
		return errConicRange
	}
	mid := new(big.Rat).Add(lo, hi)
	mid.Quo(mid, big.NewRat(2, 1))
	if err := requireWalls(budget, loops, lo, mid, depth-1); err != nil {
		return err
	}
	return requireWalls(budget, loops, mid, hi, depth-1)
}

// conicReading is every section reading a body needs, over the amounts from 0
// to d: the area integrated (volume), the area times t (axial moment), the two
// section moments integrated, the area at d (far cap), and each wall's length
// integrated, by loop and walk.
type conicReading struct {
	area, areaT, mu, mv, farArea iv
	lengths                      [][]iv
}

// angleIntegral is ∫ t^q r^p·δ dt from 0 to d over one parabolic corner of arc
// w. W is the antiderivative of t^q r^p in t that r² divides, and δ' in s is
// (a − s·a')/r².
func angleIntegral(c *conicCorner, w *conicWalk, q, p int, d iv) (iv, error) {
	if !c.parabolic {
		return ivQ(0, 1), nil
	}
	x1, err := c.param(d)
	if err != nil {
		return iv{}, err
	}
	sigma := ivQ(w.sigma, 1)
	r := w.radiusPoly(c.t)
	rD := w.radiusPoly(pk(ivQ(0, 1), ivQ(1, 1))).eval(d)
	var weight poly // W/r², in x
	var atD iv      // W at t = d
	switch {
	case q == 0 && p == 1:
		weight = pk(mul(neg(sigma), ivQ(1, 2)))
		atD = mul(weight[0], sq(rD))
	case q == 0 && p == 2:
		weight = r.scale(mul(neg(sigma), ivQ(1, 3)))
		atD = mul(mul(neg(sigma), ivQ(1, 3)), mul(rD, sq(rD)))
	default: // q == 1, p == 2
		weight = r.scale(mul(w.radius, ivQ(-1, 3))).add(r.mul(r).scale(ivQ(1, 4)))
		atD = mul(sq(rD), add(mul(mul(w.radius, ivQ(-1, 3)), rD), mul(sq(rD), ivQ(1, 4))))
	}
	delta, err := c.swung(d)
	if err != nil {
		return iv{}, err
	}
	a := pk(c.a0).add(c.t)
	turn := a.add(pk(ivQ(0, 1), ivQ(1, 1)).mul(a.derivative()).scale(ivQ(-1, 1)))
	return sub(mul(atD, delta), weight.mul(turn).integral(c.x0, x1)), nil
}

// nearArea is the section's area at t = 0.
func nearArea(budget *proofbound.WorkBudget, loops []conicLoop) (iv, error) {
	r, err := readConic(budget, loops, ivQ(0, 1), true)
	return r.farArea, err
}

// readConic integrates the section readings from 0 to d. With areaOnly it
// reads only the area at d.
func readConic(budget *proofbound.WorkBudget, loops []conicLoop, d iv, areaOnly bool) (conicReading, error) {
	zero := ivQ(0, 1)
	out := conicReading{area: zero, areaT: zero, mu: zero, mv: zero, farArea: zero, lengths: make([][]iv, len(loops))}
	half := ivQ(1, 2)
	third := ivQ(1, 3)
	for li := range loops {
		cl := &loops[li]
		out.lengths[li] = make([]iv, len(cl.walks))
		for i := range cl.walks {
			if err := survey2d.WallBudgetStep(budget); err != nil {
				return out, err
			}
			w := &cl.walks[i]
			length := zero
			// end adds corner c's polynomial part, sign +1 at the walk's end
			// and −1 at its start.
			end := func(c *conicCorner, sign int64) error {
				x1, err := c.param(d)
				if err != nil {
					return err
				}
				x0 := zero
				if c.parabolic {
					x0 = c.x0
				}
				k := ivQ(sign, 1)
				dt := c.t.derivative()
				over := func(p poly) iv { return mul(k, p.mul(dt).integral(x0, x1)) }
				var area, mu, mv poly
				if w.IsCircular() {
					wu, wv := c.u.add(pk(neg(w.c[0]))), c.v.add(pk(neg(w.c[1])))
					swept := wv.scale(w.c[0]).add(wu.scale(neg(w.c[1])))
					r2 := w.radiusPoly(c.t)
					r2 = r2.mul(r2)
					area = swept.scale(half)
					mu = swept.scale(w.c[0]).add(wu.mul(swept).scale(half)).add(r2.mul(wv)).scale(third)
					mv = swept.scale(w.c[1]).add(wv.mul(swept).scale(half)).add(r2.mul(wu).scale(ivQ(-1, 1))).scale(third)
				} else {
					beta := c.u.scale(w.e[0]).add(c.v.scale(w.e[1]))
					h := pk(w.h0).add(c.t)
					area = h.mul(beta).scale(neg(half))
					moment := func(j int) poly {
						return h.mul(beta.mul(beta).scale(mul(w.e[j], half)).add(h.mul(beta).scale(w.n[j]))).scale(neg(third))
					}
					mu, mv = moment(0), moment(1)
					if !areaOnly {
						length = add(length, over(beta))
					}
				}
				out.farArea = add(out.farArea, mul(k, area.eval(x1)))
				if areaOnly {
					return nil
				}
				out.area = add(out.area, over(area))
				out.areaT = add(out.areaT, over(area.mul(c.t)))
				out.mu = add(out.mu, over(mu))
				out.mv = add(out.mv, over(mv))
				return nil
			}
			if w.from >= 0 {
				if err := end(&cl.corners[w.to], 1); err != nil {
					return out, err
				}
				if err := end(&cl.corners[w.from], -1); err != nil {
					return out, err
				}
			}
			if w.IsCircular() {
				rt := w.radiusPoly(pk(zero, ivQ(1, 1)))
				r2 := rt.mul(rt)
				if areaOnly {
					farAngle := w.sweep0
					if w.from >= 0 {
						a, err := cl.sweep(w, d)
						if err != nil {
							return out, err
						}
						farAngle = a
					}
					out.farArea = add(out.farArea, mul(mul(r2.eval(d), farAngle), half))
					continue
				}
				// The angle terms: the starting sweep's and each corner's.
				i1 := mul(w.sweep0, rt.integral(zero, d))
				i2 := mul(w.sweep0, r2.integral(zero, d))
				i3 := mul(w.sweep0, r2.mul(pk(zero, ivQ(1, 1))).integral(zero, d))
				farAngle := w.sweep0
				if w.from >= 0 {
					for _, e := range []struct {
						c    int
						sign int64
					}{{w.to, 1}, {w.from, -1}} {
						c := &cl.corners[e.c]
						for _, term := range []struct {
							q, p int
							into *iv
						}{{0, 1, &i1}, {0, 2, &i2}, {1, 2, &i3}} {
							v, err := angleIntegral(c, w, term.q, term.p, d)
							if err != nil {
								return out, err
							}
							*term.into = add(*term.into, mul(ivQ(e.sign, 1), v))
						}
						swung, err := c.swung(d)
						if err != nil {
							return out, err
						}
						farAngle = add(farAngle, mul(ivQ(e.sign, 1), swung))
					}
				}
				length = mul(i1, ivQ(w.sigma, 1))
				out.area = add(out.area, mul(i2, half))
				out.areaT = add(out.areaT, mul(i3, half))
				out.mu = add(out.mu, mul(i2, mul(w.c[0], half)))
				out.mv = add(out.mv, mul(i2, mul(w.c[1], half)))
				out.farArea = add(out.farArea, mul(mul(r2.eval(d), farAngle), half))
			}
			out.lengths[li][i] = length
		}
	}
	return out, nil
}
