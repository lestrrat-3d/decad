package meshbool

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// This file holds the cone charts of the band charge (agent-docs/flush-contact-design.md §4.4.1, "The band
// certificate"). Each band of a crossing lies on the cone of its PlaneRim record (Claim C): ρ = R + k·t at depth t on
// the record's side of the carrier plane, ρ the distance from the axis through the circle's centre. The chart F
// projects a point onto the cone along its meridian and unrolls the cone onto a plane, F = ℓ·e(s·θ), with ℓ the slant
// distance from the apex, s = sin α and tan α = |k|. Unrolling keeps lengths, so a chart distance bounds the distance
// of the two cone points. Every quantity is an interval of rationals rounded outward to floats.

type rival = proofbound.RatInterval

func rpt(r *big.Rat) rival { return proofbound.PointInterval(r) }

func rint(n int64) rival { return rpt(big.NewRat(n, 1)) }

// rround widens an interval outward to float endpoints, which keeps the rationals short.
func rround(a rival) rival {
	return proofbound.Interval(floatRat(proofbound.RatFloatDown(a.Lo)), floatRat(proofbound.RatFloatUp(a.Hi)))
}

func rmul(a, b rival) rival { return rround(proofbound.IntervalMul(a, b)) }

func radd(a, b rival) rival { return rround(proofbound.IntervalAdd(a, b)) }

func rsub(a, b rival) rival { return rround(proofbound.IntervalSub(a, b)) }

func rquo(a, b rival) (rival, bool) {
	q, ok := proofbound.IntervalQuo(a, b)
	return rround(q), ok
}

func rsqrt(a rival) (rival, bool) {
	if a.Lo.Sign() < 0 {
		return rival{}, false
	}
	q, ok := proofbound.IntervalSqrt(a)
	return rround(q), ok
}

func rhull(a, b rival) rival {
	lo, hi := a.Lo, a.Hi
	if b.Lo.Cmp(lo) < 0 {
		lo = b.Lo
	}
	if b.Hi.Cmp(hi) > 0 {
		hi = b.Hi
	}
	return proofbound.Interval(lo, hi)
}

// ratan2 encloses atan2(y, x) over a box with x > 0, where atan2(y, x) = atan(y/x) grows with y/x: its least value
// lies at y.Lo over x.Hi when y.Lo ≥ 0 and over x.Lo otherwise, and its greatest at y.Hi over x.Lo when y.Hi ≥ 0 and
// over x.Hi otherwise.
func ratan2(y, x rival) (rival, bool) {
	if x.Lo.Sign() <= 0 {
		return rival{}, false
	}
	xLo, xHi := x.Hi, x.Lo
	if y.Lo.Sign() < 0 {
		xLo = x.Lo
	}
	if y.Hi.Sign() < 0 {
		xHi = x.Hi
	}
	lo := proofbound.Atan2Interval(y.Lo, xLo, false)
	hi := proofbound.Atan2Interval(y.Hi, xHi, false)
	return rround(proofbound.Interval(lo.Lo, hi.Hi)), true
}

// rsincos encloses sin and cos over an interval.
func rsincos(a rival) (rival, rival, bool) {
	s, c, ok := proofbound.RadSinCosSpan(a)
	return rround(s), rround(c), ok
}

func rup(a rival) float64 { return proofbound.RatFloatUp(a.Hi) }

// rabsUp bounds |a| from above.
func rabsUp(a rival) float64 { return proofbound.RatFloatUp(proofbound.IntervalAbsUpper(a)) }

// chartPt is a box of the chart plane.
type chartPt [2]rival

func (p chartPt) sub(q chartPt) chartPt { return chartPt{rsub(p[0], q[0]), rsub(p[1], q[1])} }

func chartCross(a, b chartPt) rival { return rsub(rmul(a[0], b[1]), rmul(a[1], b[0])) }

func orient2(q, a, b chartPt) rival { return chartCross(a.sub(q), b.sub(q)) }

// lenUp2 bounds |p| from above.
func lenUp2(p chartPt) float64 {
	return proofbound.RatSqrtUp(proofbound.IntervalAdd(proofbound.IntervalSquare(p[0]), proofbound.IntervalSquare(p[1])).Hi)
}

// cone is one band's cone in exact terms: the carrier plane point o, the depth direction n (the record's normal
// turned to its side, not unit) with 1/|n| and |n|², the circle's centre and radius, the slope k, the chart frame
// e1 and e2 = n × e1 (|e2| = |n|·|e1|), sin α and cos α, and the depth H to which Claim C holds.
type cone struct {
	o, n, c, e1, e2 [3]*big.Rat
	nInv            rival
	nn              *big.Rat
	r, k            *big.Rat
	s, cs           rival
	h               float64
}

func newCone(o, c [3]*big.Rat, rec *topo.PlaneRim, e1 [3]*big.Rat) (*cone, bool) {
	n := ratScale(ratVec(rec.N), big.NewRat(int64(rec.Side), 1))
	nn := ratDot(n, n)
	nl, ok := rsqrt(rpt(nn))
	if !ok || nl.Lo.Sign() <= 0 {
		return nil, false
	}
	nInv, ok := rquo(rint(1), nl)
	if !ok {
		return nil, false
	}
	k := floatRat(rec.K)
	k2, ok := rsqrt(rpt(new(big.Rat).Add(big.NewRat(1, 1), new(big.Rat).Mul(k, k))))
	if !ok || k.Sign() == 0 {
		return nil, false
	}
	s, ok1 := rquo(rpt(new(big.Rat).Abs(k)), k2)
	cs, ok2 := rquo(rint(1), k2)
	if !ok1 || !ok2 {
		return nil, false
	}
	return &cone{o: o, n: n, c: c, e1: e1, e2: ratCross(n, e1), nInv: nInv, nn: nn, r: floatRat(rec.R), k: k,
		s: s, cs: cs, h: rec.H}, true
}

// polar encloses the radius ρ about the axis, the depth t and the chart frame angle θ of a box, which must lie on the
// side of e1 where the angle is continuous.
func (cn *cone) polar(x proofbound.IvVec3) (rho, t, theta rival, ok bool) {
	if rho, t, ok = cn.radial(x); !ok {
		return rival{}, rival{}, rival{}, false
	}
	d := proofbound.IvVec3Sub(x, pointIv(cn.c))
	y := rmul(rround(proofbound.IvVec3Dot(d, pointIv(cn.e2))), cn.nInv)
	theta, ok = ratan2(y, rround(proofbound.IvVec3Dot(d, pointIv(cn.e1))))
	return rho, t, theta, ok
}

// radial encloses the radius ρ about the axis and the depth t of a box.
func (cn *cone) radial(x proofbound.IvVec3) (rho, t rival, ok bool) {
	d := proofbound.IvVec3Sub(x, pointIv(cn.c))
	dn := rround(proofbound.IvVec3Dot(d, pointIv(cn.n)))
	q, ok := rquo(rmul(dn, dn), rpt(cn.nn))
	if !ok {
		return rival{}, rival{}, false
	}
	rho2 := rsub(rround(proofbound.IvVec3NormSq(d)), q)
	if rho2.Lo.Sign() < 0 {
		rho2 = proofbound.Interval(new(big.Rat), rho2.Hi)
	}
	if rho, ok = rsqrt(rho2); !ok {
		return rival{}, rival{}, false
	}
	t = rmul(rround(proofbound.IvVec3Dot(proofbound.IvVec3Sub(x, pointIv(cn.o)), pointIv(cn.n))), cn.nInv)
	return rho, t, true
}

// coneDist encloses the distance of a point with radius rho and depth t from the cone: |ρ − R − k·t|·cos α.
func (cn *cone) coneDist(rho, t rival) rival {
	return rmul(rsub(rho, radd(rpt(cn.r), rmul(rpt(cn.k), t))), cn.cs)
}

// chart encloses F(x): the meridian projection's depth u = (k·(ρ − R) + t)·cos²α, its slant ℓ = (R + k·u)/s, and
// ℓ·e(s·θ).
func (cn *cone) chart(x proofbound.IvVec3) (chartPt, bool) {
	rho, t, theta, ok := cn.polar(x)
	if !ok {
		return chartPt{}, false
	}
	u := rmul(radd(rmul(rpt(cn.k), rsub(rho, rpt(cn.r))), t), rmul(cn.cs, cn.cs))
	l, ok := rquo(radd(rpt(cn.r), rmul(rpt(cn.k), u)), cn.s)
	if !ok {
		return chartPt{}, false
	}
	return cn.polarPt(l, rmul(cn.s, theta))
}

func (cn *cone) polarPt(l, phi rival) (chartPt, bool) {
	sn, c, ok := rsincos(phi)
	return chartPt{rmul(l, c), rmul(l, sn)}, ok
}

// chartCurve is a curve of a chart: its points and derivative over a parameter interval.
type chartCurve interface {
	at(p rival) (pos, der chartPt, ok bool)
}

// kCurve is the circle K of the cone at depth 0, by its frame angle θ: (R/s)·e(s·θ), derivative R·e⊥(s·θ).
type kCurve struct{ cn *cone }

func (c kCurve) at(theta rival) (chartPt, chartPt, bool) {
	l, ok := rquo(rpt(c.cn.r), c.cn.s)
	if !ok {
		return chartPt{}, chartPt{}, false
	}
	sn, cs, ok := rsincos(rmul(c.cn.s, theta))
	if !ok {
		return chartPt{}, chartPt{}, false
	}
	r := rpt(c.cn.r)
	return chartPt{rmul(l, cs), rmul(l, sn)}, chartPt{rmul(r, proofbound.IntervalNeg(sn)), rmul(r, cs)}, true
}

// rimCurve is the true rim γ of a crossing in the chart of band f, by depth t: in the plane at depth t, γ(t) is the
// meeting point near the crossing of the circles about C_0 and C_1 with radii r_i(t) = R_i + k_i·t, at a(t) along
// w = C_1 − C_0 from C_0 and h(t) = √(r_0² − a²) across it on the side sgn. Band 0's frame has e1 along w and band 1's
// against it, so θ_0 = atan2(sgn·h, a) and θ_1 = atan2(−sgn·h, D − a).
type rimCurve struct {
	f     int
	cn    [2]*cone
	d, d2 rival
	sgn   int64
	// memo holds polar's readings by depth interval: the certificate reads one rim vertex's window from every facet
	// and test that meets it. Nil reads nothing back.
	memo map[[2]string]rimPolar
}

// rimPolar is one reading of rimCurve.polar.
type rimPolar struct {
	rf, theta, dtheta rival
	ok                bool
}

func (c rimCurve) at(t rival) (chartPt, chartPt, bool) {
	r, theta, dtheta, ok := c.polar(t)
	if !ok {
		return chartPt{}, chartPt{}, false
	}
	cn := c.cn[c.f]
	sn, cs, ok := rsincos(rmul(cn.s, theta))
	if !ok {
		return chartPt{}, chartPt{}, false
	}
	l, ok1 := rquo(r, cn.s)
	kl, ok2 := rquo(rpt(cn.k), cn.s)
	if !ok1 || !ok2 {
		return chartPt{}, chartPt{}, false
	}
	rt := rmul(r, dtheta)
	pos := chartPt{rmul(l, cs), rmul(l, sn)}
	der := chartPt{rsub(rmul(kl, cs), rmul(rt, sn)), radd(rmul(kl, sn), rmul(rt, cs))}
	return pos, der, true
}

// meet encloses, over the depths t, the radii r_i of the two circles, γ's distance a along w from C_0 and D − a, and
// its height h across w.
func (c rimCurve) meet(t rival) (r [2]rival, a, da1, h rival, ok bool) {
	var k [2]rival
	var rr, kk [2]*big.Rat
	for i, cn := range c.cn {
		rr[i], kk[i] = cn.r, cn.k
		k[i] = rpt(cn.k)
		r[i] = radd(rpt(cn.r), rmul(k[i], t))
	}
	// lin is a + b·t with t read once, so its enclosure is as narrow as t's.
	lin := func(a, b *big.Rat) rival { return radd(rpt(a), rmul(rpt(b), t)) }
	neg := func(x *big.Rat) *big.Rat { return new(big.Rat).Neg(x) }
	sum := func(xs ...*big.Rat) *big.Rat {
		out := new(big.Rat)
		for _, x := range xs {
			out.Add(out, x)
		}
		return out
	}
	d := c.d
	two := rint(2)
	// a = ((r_0 − r_1)(r_0 + r_1) + D²)/(2D), D − a = ((r_1 − r_0)(r_1 + r_0) + D²)/(2D), and
	// h² = (D − r_0 + r_1)(r_0 + r_1 − D)(r_0 − r_1 + D)(r_0 + r_1 + D)/(4D²): every factor is linear in t.
	diff := lin(sum(rr[0], neg(rr[1])), sum(kk[0], neg(kk[1])))
	plus := lin(sum(rr[0], rr[1]), sum(kk[0], kk[1]))
	a, ok = rquo(radd(rmul(diff, plus), c.d2), rmul(two, d))
	if !ok {
		return r, rival{}, rival{}, rival{}, false
	}
	da1, ok = rquo(radd(rmul(proofbound.IntervalNeg(diff), plus), c.d2), rmul(two, d))
	if !ok {
		return r, rival{}, rival{}, rival{}, false
	}
	h2 := rmul(rmul(rsub(d, diff), rsub(plus, d)), rmul(radd(diff, d), radd(plus, d)))
	h2, ok = rquo(h2, rmul(rint(4), c.d2))
	if !ok {
		return r, rival{}, rival{}, rival{}, false
	}
	h, ok = rsqrt(h2)
	if !ok || h.Lo.Sign() <= 0 {
		return r, rival{}, rival{}, rival{}, false
	}
	return r, a, da1, h, true
}

// polar encloses γ's radius r_f, frame angle θ_f and dθ_f/dt about band f's axis over the depths t.
func (c rimCurve) polar(t rival) (rf, theta, dtheta rival, ok bool) {
	if c.memo == nil {
		return c.readPolar(t)
	}
	key := [2]string{t.Lo.RatString(), t.Hi.RatString()}
	if got, hit := c.memo[key]; hit {
		return got.rf, got.theta, got.dtheta, got.ok
	}
	rf, theta, dtheta, ok = c.readPolar(t)
	c.memo[key] = rimPolar{rf, theta, dtheta, ok}
	return rf, theta, dtheta, ok
}

func (c rimCurve) readPolar(t rival) (rf, theta, dtheta rival, ok bool) {
	r, a, da1, h, ok := c.meet(t)
	if !ok {
		return rival{}, rival{}, rival{}, false
	}
	var rr, kk [2]*big.Rat
	var k [2]rival
	for i, cn := range c.cn {
		rr[i], kk[i], k[i] = cn.r, cn.k, rpt(cn.k)
	}
	lin := func(a, b *big.Rat) rival { return radd(rpt(a), rmul(rpt(b), t)) }
	neg := func(x *big.Rat) *big.Rat { return new(big.Rat).Neg(x) }
	sum := func(xs ...*big.Rat) *big.Rat {
		out := new(big.Rat)
		for _, x := range xs {
			out.Add(out, x)
		}
		return out
	}
	d := c.d
	// a' = (r_0·k_0 − r_1·k_1)/D, linear in t.
	da, ok := rquo(lin(sum(new(big.Rat).Mul(rr[0], kk[0]), neg(new(big.Rat).Mul(rr[1], kk[1]))),
		sum(new(big.Rat).Mul(kk[0], kk[0]), neg(new(big.Rat).Mul(kk[1], kk[1])))), d)
	if !ok {
		return rival{}, rival{}, rival{}, false
	}
	sg := rint(c.sgn)
	if c.f == 0 {
		// θ_0' = sgn·(a·k_0 − r_0·a')/(h·r_0).
		if theta, ok = ratan2(rmul(sg, h), a); !ok {
			return rival{}, rival{}, rival{}, false
		}
		dtheta, ok = rquo(rmul(sg, rsub(rmul(a, k[0]), rmul(r[0], da))), rmul(h, r[0]))
	} else {
		// θ_1' = −sgn·((D − a)·r_0·k_0 + (r_0² − a·D)·a')/(h·r_1²).
		if theta, ok = ratan2(rmul(proofbound.IntervalNeg(sg), h), da1); !ok {
			return rival{}, rival{}, rival{}, false
		}
		num := radd(rmul(da1, rmul(r[0], k[0])), rmul(rsub(rmul(r[0], r[0]), rmul(a, d)), da))
		dtheta, ok = rquo(rmul(proofbound.IntervalNeg(sg), num), rmul(h, rmul(r[1], r[1])))
	}
	return r[c.f], theta, dtheta, ok
}

// crossMove bounds how far the meeting point of two circles moves when their radii move by at most b_0 and b_1, read
// from enclosures r of the radii, a of the point's distance along the centre line, h of its height across it, and d
// of the centre distance D. With e_i the moves, a' − a = (2r_0e_0 + e_0² − 2r_1e_1 − e_1²)/(2D), so
// |a' − a| ≤ A = (b_0(2r_0 + b_0) + b_1(2r_1 + b_1))/(2D). h'² − h² = 2r_0e_0 + e_0² − (a'² − a²) and h' ≥ 0 while the
// moved circles cross, which the caller shows, so |h' − h| ≤ (b_0(2r_0 + b_0) + A(2|a| + A))/h. The point moves at
// most A plus that.
func crossMove(r [2]rival, a, h, d rival, b [2]float64) (float64, bool) {
	if h.Lo.Sign() <= 0 || d.Lo.Sign() <= 0 {
		return 0, false
	}
	two := big.NewRat(2, 1)
	var grow [2]*big.Rat
	for i := range r {
		bi := floatRat(b[i])
		g := new(big.Rat).Mul(two, proofbound.IntervalAbsUpper(r[i]))
		grow[i] = g.Mul(g.Add(g, bi), bi)
	}
	move := new(big.Rat).Add(grow[0], grow[1])
	move.Quo(move, new(big.Rat).Mul(two, d.Lo))
	across := new(big.Rat).Mul(two, proofbound.IntervalAbsUpper(a))
	across.Mul(across.Add(across, move), move)
	across.Add(across, grow[0])
	across.Quo(across, h.Lo)
	return proofbound.RatFloatUp(move.Add(move, across)), true
}
