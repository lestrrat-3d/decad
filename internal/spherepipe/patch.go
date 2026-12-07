package spherepipe

import (
	"context"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/orderedwork"
	"github.com/lestrrat-3d/r3"
)

type surfaceKind int

const (
	sphereSurface surfaceKind = iota + 1
	cylinderSurface
	planeSurface
)

// Surface is a face a band lies on: the base sphere, a sphere wall, a cylinder wall or a plane wall.
type Surface struct {
	kind   surfaceKind
	centre ivec                 // sphere centre, a point on the cylinder's axis, or the plane's origin
	axis   ivec                 // the cylinder's unit axis or the plane's unit normal
	radius intervaljet.Interval // the sphere's or cylinder's radius
	ok     bool
}

// BaseSurface is the chain's base sphere.
func BaseSurface(b Base) Surface {
	return Surface{kind: sphereSurface, centre: ipt(b.Centre), radius: intervaljet.Point(b.Radius), ok: b.Radius > 0}
}

// WallSurface is a member's wall.
func WallSurface(w Wall) Surface {
	s := Surface{centre: ipt(w.Point), radius: intervaljet.Point(w.Radius)}
	switch w.Kind {
	case SphereWall:
		s.kind, s.ok = sphereSurface, w.Radius > 0
	case CylinderWall:
		s.kind = cylinderSurface
		s.axis, s.ok = ipt(w.Dir).unit()
		s.ok = s.ok && w.Radius > 0
	case PlaneWall:
		s.kind = planeSurface
		s.axis, s.ok = ipt(w.Dir).unit()
	}
	return s
}

// project maps x onto the surface (radially from a sphere's centre, radially
// from a cylinder's axis, identity on a plane) and returns the projected
// point with the surface's outward unit normal there.
func (s Surface) project(x intervaljet.JVec) (intervaljet.JVec, intervaljet.JVec, bool) {
	var d intervaljet.JVec
	for i := range 3 {
		d[i] = x[i].Sub(jconst(s.centre[i]))
	}
	switch s.kind {
	case planeSurface:
		var nu intervaljet.JVec
		for i := range 3 {
			nu[i] = jconst(s.axis[i])
		}
		return x, nu, true
	case cylinderSurface:
		var along intervaljet.Jet
		for i := range 3 {
			along = along.Add(d[i].Scale(s.axis[i]))
		}
		var perp intervaljet.JVec
		for i := range 3 {
			perp[i] = d[i].Sub(along.Scale(s.axis[i]))
		}
		nu, ok := unitJets(perp)
		if !ok {
			return intervaljet.JVec{}, intervaljet.JVec{}, false
		}
		var p intervaljet.JVec
		for i := range 3 {
			p[i] = jconst(s.centre[i]).Add(along.Scale(s.axis[i])).Add(nu[i].Scale(s.radius))
		}
		return p, nu, true
	case sphereSurface:
		nu, ok := unitJets(d)
		if !ok {
			return intervaljet.JVec{}, intervaljet.JVec{}, false
		}
		var p intervaljet.JVec
		for i := range 3 {
			p[i] = jconst(s.centre[i]).Add(nu[i].Scale(s.radius))
		}
		return p, nu, true
	}
	return intervaljet.JVec{}, intervaljet.JVec{}, false
}

// unitJets encloses d/|d|.
func unitJets(d intervaljet.JVec) (intervaljet.JVec, bool) {
	n, ok := squareJet(d[0]).Add(squareJet(d[1])).Add(squareJet(d[2])).Sqrt()
	if !ok {
		return intervaljet.JVec{}, false
	}
	return d.Div(n)
}

// squareJet is x.Mul(x). Reuse equal products of finite ordered intervals
// and keep the product rule's original addition order for each derivative.
func squareJet(x intervaljet.Jet) intervaljet.Jet {
	if !x.V.FiniteOrdered() || !x.A.FiniteOrdered() || !x.B.FiniteOrdered() ||
		!x.AA.FiniteOrdered() || !x.AB.FiniteOrdered() || !x.BB.FiniteOrdered() {
		return x.Mul(x)
	}
	av, bv := x.A.Mul(x.V), x.B.Mul(x.V)
	aav, abv, bbv := x.AA.Mul(x.V), x.AB.Mul(x.V), x.BB.Mul(x.V)
	ab := x.A.Mul(x.B)
	two := intervaljet.Point(2)
	return intervaljet.Jet{
		V:  x.V.Mul(x.V),
		A:  av.Add(av),
		B:  bv.Add(bv),
		AA: aav.Add(x.A.Mul(x.A).Mul(two)).Add(aav),
		AB: abv.Add(ab).Add(ab).Add(abv),
		BB: bbv.Add(x.B.Mul(x.B).Mul(two)).Add(bbv),
	}
}

// project1 is project's first-order part: the same operations on Jet1, so
// each value and first partial equals project's bit for bit, ok included.
func (s Surface) project1(x intervaljet.JVec1) (intervaljet.JVec1, intervaljet.JVec1, bool) {
	var d intervaljet.JVec1
	for i := range 3 {
		d[i] = x[i].Sub(intervaljet.Jet1Const(s.centre[i]))
	}
	switch s.kind {
	case planeSurface:
		var nu intervaljet.JVec1
		for i := range 3 {
			nu[i] = intervaljet.Jet1Const(s.axis[i])
		}
		return x, nu, true
	case cylinderSurface:
		var along intervaljet.Jet1
		for i := range 3 {
			along = along.Add(d[i].Scale(s.axis[i]))
		}
		var perp intervaljet.JVec1
		for i := range 3 {
			perp[i] = d[i].Sub(along.Scale(s.axis[i]))
		}
		nu, ok := unitJets1(perp)
		if !ok {
			return intervaljet.JVec1{}, intervaljet.JVec1{}, false
		}
		var p intervaljet.JVec1
		for i := range 3 {
			p[i] = intervaljet.Jet1Const(s.centre[i]).Add(along.Scale(s.axis[i])).Add(nu[i].Scale(s.radius))
		}
		return p, nu, true
	case sphereSurface:
		nu, ok := unitJets1(d)
		if !ok {
			return intervaljet.JVec1{}, intervaljet.JVec1{}, false
		}
		var p intervaljet.JVec1
		for i := range 3 {
			p[i] = intervaljet.Jet1Const(s.centre[i]).Add(nu[i].Scale(s.radius))
		}
		return p, nu, true
	}
	return intervaljet.JVec1{}, intervaljet.JVec1{}, false
}

// unitJets1 is unitJets' first-order part.
func unitJets1(d intervaljet.JVec1) (intervaljet.JVec1, bool) {
	n, ok := d.Dot(d).Sqrt()
	if !ok {
		return intervaljet.JVec1{}, false
	}
	return d.Div(n)
}

// Curve is a curve on a surface parametrized over a member's station parameter (sealed: unexported method).
type Curve interface {
	at(u intervaljet.Jet) (intervaljet.JVec, bool)
}

// linearMap is the jet of a + (u − s0)·(a1 − a)/(s1 − s0): the affine map
// taking s0 to a and s1 to a1.
func linearMap(u intervaljet.Jet, a, a1, s0, s1 intervaljet.Interval) (intervaljet.Jet, bool) {
	slope, ok := a1.Sub(a).Div(s1.Sub(s0))
	if !ok {
		return intervaljet.Jet{}, false
	}
	return jconst(a).Add(u.Sub(jconst(s0)).Scale(slope)), true
}

type edgeCurve struct {
	m                  Member
	eu0, eu1, su0, su1 intervaljet.Interval
}

// Edge is the member's edge piece reparametrized linearly so that its ends eu0, eu1 (its own parameters at the
// two edge vertices) fall at the station parameters su0, su1.
//
// The edge is the base ∩ wall curve (D1.2): for a ring member the circle
// about â at height n̂·(o − S) from S with radius √(R_s² − (n̂·(o − S))²), for a sphere-wall member the circle
// about â at height (R_s² − R2² + D²)/(2D) from S with the radius √(R_s² − h²) likewise,
// for a canal member E(α) = F0 + R_c·v(α) + σ_h·√(R_s² − |F0 − S + R_c·v(α)|²)·â.
func (m Member) Edge(eu0, eu1, su0, su1 intervaljet.Interval) Curve {
	return edgeCurve{m: m, eu0: eu0, eu1: eu1, su0: su0, su1: su1}
}

func (c edgeCurve) at(u intervaljet.Jet) (intervaljet.JVec, bool) {
	m := c.m
	e, ok := linearMap(u, c.eu0, c.eu1, c.su0, c.su1)
	if !ok {
		return intervaljet.JVec{}, false
	}
	v, ok := m.radial(e)
	if !ok {
		return intervaljet.JVec{}, false
	}
	rs2 := intervaljet.Point(m.base.Radius).Sq()
	var p intervaljet.JVec
	if m.kind == CylinderWall {
		rc := intervaljet.Point(m.wall.Radius)
		var q intervaljet.JVec
		for i := range 3 {
			q[i] = jconst(m.foot[i]).Add(v[i].Scale(rc))
		}
		h, ok := jconst(rs2).Sub(q.Dot(q)).Sqrt()
		if !ok {
			return intervaljet.JVec{}, false
		}
		for i := range 3 {
			p[i] = jconst(m.centre[i]).Add(q[i]).Add(h.Scale(m.axis[i].Mul(intervaljet.Point(m.sigmaH))))
		}
		return p, true
	}
	var d intervaljet.Interval
	if m.kind == SphereWall {
		// base ∩ wall sphere: the circle about â at height h_e = (R_s² − R2² + D²)/(2D) from S.
		d, ok = m.dist.Sq().Add(rs2).Sub(intervaljet.Point(m.wall.Radius).Sq()).Div(m.dist.Mul(intervaljet.Point(2)))
		if !ok {
			return intervaljet.JVec{}, false
		}
	} else {
		d = m.axis.dot(ipt(m.wall.Point).sub(m.centre))
	}
	rho, ok := rs2.Sub(d.Sq()).Sqrt()
	if !ok || !(rho.Lo > 0) {
		return intervaljet.JVec{}, false
	}
	for i := range 3 {
		p[i] = jconst(m.centre[i].Add(m.axis[i].Mul(d))).Add(v[i].Scale(rho))
	}
	return p, true
}

type contactCurve struct {
	m     Member
	which int
}

// Contact is row 0 (T1, which = 0) or row m (T2, which = 1) of the member's pipe.
func (m Member) Contact(which int) Curve { return contactCurve{m: m, which: which} }

func (c contactCurve) at(u intervaljet.Jet) (intervaljet.JVec, bool) {
	b, ok := c.m.makeBaseJet(u)
	if !ok {
		return intervaljet.JVec{}, false
	}
	dir := b.a1
	if c.which != 0 {
		dir = b.a2
	}
	var p intervaljet.JVec
	for i := range 3 {
		p[i] = b.centre[i].Add(dir[i].Scale(c.m.r))
	}
	return p, true
}

// windowCurve is a window side: on a sphere or plane the chord q0 → q1
// mapped onto the surface (a great-circle arc, or the segment), on a
// cylinder the curve z(φ) = z_mid + Δz·sin φ/(2·sin β) cut by the plane
// through q0 and q1 that holds the radial direction m1 at their mid-angle,
// with φ measured from m1 toward m2 = â × m1 and ±β the corners' angles.
// The cylinder curve runs in μ = tan(φ/2), affine in the station parameter.
type windowCurve struct {
	s          Surface
	q0, q1     ivec
	su0, su1   intervaljet.Interval
	m1, m2     ivec
	tanQ, sinB intervaljet.Interval // tan(β/2) and sin β
	zMid, dz   intervaljet.Interval
	ok         bool
}

// WindowSide is the window side on s from corner q0 at station su0 to q1 at su1 (D6.2).
func WindowSide(s Surface, _ Member, q0, q1 r3.Vec, su0, su1 intervaljet.Interval) Curve {
	c := windowCurve{s: s, q0: ipt(q0), q1: ipt(q1), su0: su0, su1: su1, ok: s.ok}
	if s.kind != cylinderSurface || !c.ok {
		return c
	}
	d0, d1 := c.q0.sub(s.centre), c.q1.sub(s.centre)
	z0, z1 := d0.dot(s.axis), d1.dot(s.axis)
	p0, ok0 := d0.sub(s.axis.scale(z0)).unit()
	p1, ok1 := d1.sub(s.axis.scale(z1)).unit()
	m1, ok2 := p0.add(p1).unit()
	if !ok0 || !ok1 || !ok2 {
		c.ok = false
		return c
	}
	m2 := s.axis.cross(m1)
	sinB, cosB := p1.dot(m2), p1.dot(m1)
	if sinB.Hi < 0 {
		m2, sinB = m2.neg(), sinB.Neg()
	}
	tanQ, ok := sinB.Div(intervaljet.Point(1).Add(cosB))
	if !ok || !(sinB.Lo > 0) {
		c.ok = false
		return c
	}
	c.m1, c.m2, c.tanQ, c.sinB = m1, m2, tanQ, sinB
	c.zMid = z0.Add(z1).Mul(intervaljet.Point(0.5))
	c.dz = z1.Sub(z0)
	return c
}

func (c windowCurve) at(u intervaljet.Jet) (intervaljet.JVec, bool) {
	if !c.ok {
		return intervaljet.JVec{}, false
	}
	if c.s.kind != cylinderSurface {
		sigma, ok := linearMap(u, intervaljet.Point(0), intervaljet.Point(1), c.su0, c.su1)
		if !ok {
			return intervaljet.JVec{}, false
		}
		// q0 + σ·(q1 − q0), not (1 − σ)·q0 + σ·q1: see patchJac.
		var x intervaljet.JVec
		for i := range 3 {
			x[i] = jconst(c.q0[i]).Add(sigma.Scale(c.q1[i].Sub(c.q0[i])))
		}
		p, _, ok := c.s.project(x)
		return p, ok
	}
	mu, ok := linearMap(u, c.tanQ.Neg(), c.tanQ, c.su0, c.su1)
	if !ok {
		return intervaljet.JVec{}, false
	}
	mu2 := mu.Mul(mu)
	one := jconst(intervaljet.Point(1))
	// Both quotients share 1/(1 + μ²), read once: each is Jet.Div bit for bit.
	r, ok1 := one.Add(mu2).Recip()
	co, si := one.Sub(mu2).Mul(r), mu.Scale(intervaljet.Point(2)).Mul(r)
	k, ok3 := c.dz.Div(c.sinB.Mul(intervaljet.Point(2)))
	if !ok1 || !ok3 {
		return intervaljet.JVec{}, false
	}
	z := jconst(c.zMid).Add(si.Scale(k))
	var p intervaljet.JVec
	for i := range 3 {
		radial := co.Scale(c.m1[i]).Add(si.Scale(c.m2[i]))
		p[i] = jconst(c.s.centre[i]).Add(radial.Scale(c.s.radius)).Add(z.Scale(c.s.axis[i]))
	}
	return p, true
}

// bandSlices is the number of λ slices of a band patch, and bandStationsPerUnit
// the band's station cells per unit of the station parameter (at least its
// split's minStations).
const (
	bandSlices          = 8
	bandStationsPerUnit = 256
)

func refuseBand() error {
	return fmt.Errorf("%w: the sphere chain's band area has no decided enclosure", decaderr.ErrUnsupported)
}

// bandSub reads one sub-cell of a band patch: the sign of
// J = det[P_u, P_λ, ν] and the area of |J| over it.
type bandSub struct {
	sign           int
	areaLo, areaHi float64
}

// bandCurves holds two curves' jets over one station sub-range and at its
// midpoint: from's jet a and the difference d = to − from over the range,
// and their first-order parts am and dm at the midpoint.
type bandCurves struct {
	lo, mid, hi float64
	a, d        intervaljet.JVec
	am, dm      intervaljet.JVec1
	ok          bool
}

func curvesOver(from, to Curve, lo, hi float64) bandCurves {
	c := bandCurves{lo: lo, mid: lo + (hi-lo)/2, hi: hi}
	var ok [4]bool
	var b, am, bm intervaljet.JVec
	c.a, ok[0] = from.at(uJet(intervaljet.Interval{Lo: lo, Hi: hi}))
	b, ok[1] = to.at(uJet(intervaljet.Interval{Lo: lo, Hi: hi}))
	am, ok[2] = from.at(uJet(intervaljet.Point(c.mid)))
	bm, ok[3] = to.at(uJet(intervaljet.Point(c.mid)))
	c.ok = ok[0] && ok[1] && ok[2] && ok[3]
	for i := range 3 {
		c.d[i] = b[i].Sub(c.a[i])
	}
	c.am, c.dm = am.First(), bm.First()
	for i := range 3 {
		c.dm[i] = c.dm[i].Sub(c.am[i])
	}
	return c
}

// patchJac encloses J over λ ∈ L from the jets of the first curve A and of
// the difference d = B − A.
//
// The blend point is read as A + λ·(B − A), the same function as
// (1 − λ)·A + λ·B. Interval arithmetic treats the two λ factors of the second
// form as independent, so it widens every coordinate by about (|A| + |B|)
// times L's width; the first widens it by |B − A| times that width. A window
// band lies a radius from the origin and is only a margin wide, so the second
// form's enclosures are wider by about that ratio, and a cell needs far finer
// sub-cells to read J's sign.
func patchJac(s Surface, a, d intervaljet.JVec, L intervaljet.Interval) (intervaljet.Grad, bool) {
	zero := intervaljet.Point(0)
	lam := intervaljet.Jet{V: L, A: zero, B: intervaljet.Point(1), AA: zero, AB: zero, BB: zero}
	var x intervaljet.JVec
	for i := range 3 {
		x[i] = a[i].Add(d[i].Mul(lam))
	}
	p, nu, ok := s.project(x)
	if !ok {
		return intervaljet.Grad{}, false
	}
	var pu, pl, nv [3]intervaljet.Grad
	for i := range 3 {
		pu[i], pl[i], nv[i] = p[i].DA(), p[i].DB(), nu[i].Grad()
	}
	return intervaljet.Dot3(intervaljet.Cross3(pu, pl), nv), true
}

// patchJacV is patchJac's value J alone, from the first-order parts of the
// jets: J = det[P_u, P_λ, ν] reads P's first partials and ν's value, which
// first-order arithmetic gives bit for bit, ok included.
func patchJacV(s Surface, a, d intervaljet.JVec1, L intervaljet.Interval) (intervaljet.Interval, bool) {
	lam := intervaljet.Jet1{V: L, A: intervaljet.Point(0), B: intervaljet.Point(1)}
	var x intervaljet.JVec1
	for i := range 3 {
		x[i] = a[i].Add(d[i].Mul(lam))
	}
	p, nu, ok := s.project1(x)
	if !ok {
		return intervaljet.Interval{}, false
	}
	var pu, pl, nv [3]intervaljet.Interval
	for i := range 3 {
		pu[i], pl[i], nv[i] = p[i].A, p[i].B, nu[i].V
	}
	return intervaljet.Dot3V(intervaljet.Cross3V(pu, pl), nv), true
}

func (c bandCurves) read(s Surface, l0, l1 float64) (bandSub, bool) {
	lm := l0 + (l1-l0)/2
	cell, ok1 := patchJac(s, c.a, c.d, intervaljet.Interval{Lo: l0, Hi: l1})
	// The midpoint reading enters MeanValue and cellArea through its value
	// alone.
	jm, ok2 := patchJacV(s, c.am, c.dm, intervaljet.Point(lm))
	mid := intervaljet.Grad{V: jm}
	if !ok1 || !ok2 {
		return bandSub{}, false
	}
	hu, hl := halfSpan(c.lo, c.mid, c.hi), halfSpan(l0, lm, l1)
	j := intervaljet.MeanValue(mid, cell, intervaljet.Interval{Lo: -hu, Hi: hu}, intervaljet.Interval{Lo: -hl, Hi: hl})
	var r bandSub
	switch {
	case j.Lo > 0:
		r.sign = 1
	case j.Hi < 0:
		r.sign = -1
		zero := intervaljet.GradConst(intervaljet.Point(0))
		mid, cell = zero.Sub(mid), zero.Sub(cell)
	default:
		return r, true
	}
	r.areaLo, r.areaHi = cellArea(mid, cell, c.lo, c.hi, c.mid, l0, l1, lm)
	return r, true
}

// bandSplit is how a band cell splits at q = 1, q·u × 2q·l sub-cells, and the fewest station cells a band reads.
type bandSplit struct{ u, l, minStations int }

// areaBand refines every band cell's split, 4 × 8 sub-cells at q = 1, for a
// tight two-sided area enclosure, as areaSplitU and areaSplitT do for the
// blend, on at least 16 station cells. upperBand is D4.5's own split, q × 2q,
// for BandAreaUpper: its cells' sign test is the same, and its area enclosure is
// wider. It reads at least one station cell, so a window side about one pipe
// station wide reads one or two cells rather than 16.
var (
	areaBand  = bandSplit{u: 4, l: 4, minStations: 16}
	upperBand = bandSplit{u: 1, l: 1, minStations: 1}
)

// cellCurves holds the two curves' jets over the station sub-ranges of one
// band cell [a, b], per split level: levels[l] for q = 2^l. A curve does not
// depend on λ, so every λ slice of the cell reads the same jets, computed once
// on the first read.
type cellCurves struct {
	from, to Curve
	a, b     float64
	levels   [][]bandCurves
	filled   [][]bool
}

func newCellCurves(from, to Curve, a, b float64) *cellCurves {
	return &cellCurves{from: from, to: to, a: a, b: b}
}

// over is curvesOver for sub-range i of nu at split level l.
func (c *cellCurves) over(l, i, nu int) bandCurves {
	for len(c.levels) <= l {
		c.levels, c.filled = append(c.levels, nil), append(c.filled, nil)
	}
	if c.levels[l] == nil {
		c.levels[l], c.filled[l] = make([]bandCurves, nu), make([]bool, nu)
	}
	if !c.filled[l][i] {
		c.levels[l][i], c.filled[l][i] = curvesOver(c.from, c.to, splitPoint(c.a, c.b, i, nu),
			splitPoint(c.a, c.b, i+1, nu)), true
	}
	return c.levels[l][i]
}

// bandCell reads band cell [cc.a, cc.b] × [l0, l1] split q·sp.u × 2q·sp.l,
// for q = 1, 2, … maxSplit until every sub-cell's J has one strict sign.
func bandCell(s Surface, cc *cellCurves, l0, l1 float64, sp bandSplit) (int, float64, float64, bool) {
	for q, level := 1, 0; q <= maxSplit; q, level = q*2, level+1 {
		sign, lo, hi, decided := 0, 0.0, 0.0, true
		nu, nl := q*sp.u, 2*q*sp.l
		for i := range nu {
			c := cc.over(level, i, nu)
			if !c.ok {
				return 0, 0, 0, false
			}
			for j := range nl {
				r, ok := c.read(s, splitPoint(l0, l1, j, nl), splitPoint(l0, l1, j+1, nl))
				if !ok {
					return 0, 0, 0, false
				}
				if r.sign == 0 || (sign != 0 && r.sign != sign) {
					decided = false
					break
				}
				sign = r.sign
				lo, hi = intervaljet.Down(lo+r.areaLo), intervaljet.Up(hi+r.areaHi)
			}
			if !decided {
				break
			}
		}
		if decided {
			return sign, lo, hi, true
		}
	}
	return 0, 0, 0, false
}

// BandArea encloses the area of the region of s between curves from and to over [u0, u1], swept by the
// geodesic-like segments of D4.5. It refuses D7 row 18.
//
// The patch P(u, λ) = proj_s((1 − λ)·A(u) + λ·B(u)) is read over N station
// cells by bandSlices λ slices; J = det[P_u, P_λ, ν] must keep one strict
// sign over every cell, so P is a local diffeomorphism onto the band and its
// area is the integral of |J|. The upper end integrates over the outer
// station range [u0.Lo, u1.Hi], the lower end over the inner [u0.Hi, u1.Lo].
// The refusal text names no face: the caller adds it.
func BandArea(ctx context.Context, s Surface, from, to Curve, u0, u1 intervaljet.Interval) (float64, float64, error) {
	return bandArea(ctx, s, from, to, u0, u1, areaBand)
}

// BandAreaUpper is BandArea's upper end on D4.5's own split, q × 2q sub-cells per cell: the same patch, λ slices,
// sign test and refusal, with a sixteenth of the sub-cells at q = 1 and at least one station cell where BandArea
// reads at least 16. It bounds a window band's exact area from above (D6.4's trueHi), which only scales a volume
// charge, so its wider enclosure costs little.
func BandAreaUpper(ctx context.Context, s Surface, from, to Curve, u0, u1 intervaljet.Interval) (float64, error) {
	_, hi, err := bandArea(ctx, s, from, to, u0, u1, upperBand)
	return hi, err
}

func bandArea(ctx context.Context, s Surface, from, to Curve, u0, u1 intervaljet.Interval, sp bandSplit) (float64,
	float64, error) {
	if !s.ok || !u0.FiniteOrdered() || !u1.FiniteOrdered() || !(u0.Hi < u1.Lo) {
		return 0, 0, refuseBand()
	}
	a, b := u0.Lo, u1.Hi
	nf := max(float64(sp.minStations), math.Ceil((b-a)*bandStationsPerUnit))
	if !(nf <= maxStations) {
		return 0, 0, refuseBand()
	}
	n := int(nf)
	type cellOut struct {
		sign   int
		lo, hi float64
	}
	cells := make([]cellOut, n*bandSlices)
	workers := orderedwork.EachWorkers(n, 64)
	if _, err := orderedwork.Each(n, workers, 8, ctx.Err, func(k int) error {
		ca, cb := splitPoint(a, b, k, n), splitPoint(a, b, k+1, n)
		// The lower end over the cell clipped to the inner station range
		// [u0.Hi, u1.Lo]: an end enclosure may reach past the first or last
		// cell.
		ia, ib := max(ca, u0.Hi), min(cb, u1.Lo)
		outer, inner := newCellCurves(from, to, ca, cb), newCellCurves(from, to, ia, ib)
		for j := range bandSlices {
			l0, l1 := splitPoint(0, 1, j, bandSlices), splitPoint(0, 1, j+1, bandSlices)
			sign, lo, hi, ok := bandCell(s, outer, l0, l1, sp)
			if !ok {
				return refuseBand()
			}
			switch {
			case ia == ca && ib == cb:
			case ib > ia:
				innerSign, innerLo, _, ok := bandCell(s, inner, l0, l1, sp)
				if !ok || innerSign != sign {
					return refuseBand()
				}
				lo = innerLo
			default:
				lo = 0
			}
			cells[k*bandSlices+j] = cellOut{sign: sign, lo: lo, hi: hi}
		}
		return nil
	}); err != nil {
		return 0, 0, err
	}
	if err := ctx.Err(); err != nil {
		return 0, 0, err
	}
	lo, hi := 0.0, 0.0
	for _, c := range cells {
		if c.sign != cells[0].sign {
			return 0, 0, refuseBand()
		}
		lo, hi = intervaljet.Down(lo+c.lo), intervaljet.Up(hi+c.hi)
	}
	return lo, hi, nil
}
