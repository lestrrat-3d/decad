// Package spherepipe computes and proves the pipes of a concave fillet chain
// on a retained sphere (agent-docs/modify-design.md Part E, route R8). A
// chain's members share the base sphere; each member's other face, its wall,
// is a plane, a sphere or a cylinder. The ball of radius r rolls outside both,
// so its centre lies on the base offset by r and on the wall offset by r. The
// member's pipe is
//
//	F(θ, t) = c(θ) + r·ŵ(θ, t),  ŵ = w/|w|,
//
// with c the ball's centre, w the normalised blend from the base contact
// direction a1 to the wall contact direction a2 through their bisector, row
// t = 0 the base contact T1 and row t = 1 the wall contact T2. A plane or
// sphere wall centred on an axis through the base centre gives a circular
// spine and a torus (a ring member). A cylinder wall gives a canal surface
// about a quartic spine (a canal member).
//
// The station angle θ turns about the member's axis â, carried as the
// rational half-angle u = tan(θ/2), so no trigonometric enclosure is needed.
// Every enclosure is an intervaljet interval computed from the tags; held
// geometry only selects the frame and falsifies.
package spherepipe

import (
	"fmt"
	"math"
	"strconv"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/r3"
)

// Base is a chain's common sphere. Its material lies inside it.
type Base struct {
	Centre r3.Vec
	Radius float64
}

// WallKind is the kind of a member's other face.
type WallKind int

const (
	PlaneWall WallKind = iota + 1
	SphereWall
	CylinderWall
)

// Wall is a member's other face; its material lies inside it (a plane: on the side opposite Dir).
// Point is the plane origin, the sphere centre, or a point on the cylinder axis. Dir is the plane's
// outward normal or the cylinder axis (any length); a sphere ignores it. Radius is the sphere's or
// cylinder's; a plane ignores it.
type Wall struct {
	Kind   WallKind
	Point  r3.Vec
	Dir    r3.Vec
	Radius float64
}

// ulp is the unit roundoff of float64 relative to a coordinate scale.
const ulp = 0x1p-52

// axisRoundoff is how many ulps of the tags' coordinate scale the distance of a
// cylinder's axis from the base centre must exceed for the member to be a canal.
const axisRoundoff = 64

// ivec is a point or vector of interval coordinates.
type ivec [3]intervaljet.Interval

func ipt(v r3.Vec) ivec {
	return ivec{intervaljet.Point(v.X), intervaljet.Point(v.Y), intervaljet.Point(v.Z)}
}

func (a ivec) add(b ivec) ivec { return ivec{a[0].Add(b[0]), a[1].Add(b[1]), a[2].Add(b[2])} }
func (a ivec) sub(b ivec) ivec { return ivec{a[0].Sub(b[0]), a[1].Sub(b[1]), a[2].Sub(b[2])} }
func (a ivec) neg() ivec       { return ivec{a[0].Neg(), a[1].Neg(), a[2].Neg()} }

func (a ivec) scale(k intervaljet.Interval) ivec {
	return ivec{a[0].Mul(k), a[1].Mul(k), a[2].Mul(k)}
}

func (a ivec) dot(b ivec) intervaljet.Interval {
	return a[0].Mul(b[0]).Add(a[1].Mul(b[1])).Add(a[2].Mul(b[2]))
}

func (a ivec) cross(b ivec) ivec {
	return ivec{
		a[1].Mul(b[2]).Sub(a[2].Mul(b[1])),
		a[2].Mul(b[0]).Sub(a[0].Mul(b[2])),
		a[0].Mul(b[1]).Sub(a[1].Mul(b[0])),
	}
}

// unit encloses a/|a|; ok is false when |a| may be zero.
func (a ivec) unit() (ivec, bool) {
	n, ok := a.dot(a).Sqrt()
	if !ok || !(n.Lo > 0) {
		return ivec{}, false
	}
	var u ivec
	for i := range 3 {
		if u[i], ok = a[i].Div(n); !ok {
			return ivec{}, false
		}
	}
	return u, true
}

// widen grows every coordinate by d on both sides.
func (a ivec) widen(d float64) ivec {
	w := intervaljet.Interval{Lo: -d, Hi: d}
	return ivec{a[0].Add(w), a[1].Add(w), a[2].Add(w)}
}

// mid is the float image of a: each coordinate's midpoint.
func (a ivec) mid() r3.Vec { return r3.Vec{X: midpoint(a[0]), Y: midpoint(a[1]), Z: midpoint(a[2])} }

func midpoint(x intervaljet.Interval) float64 { return x.Lo + (x.Hi-x.Lo)/2 }

// renderVec formats a point as the retained-blend refusal texts do.
func renderVec(v r3.Vec) string {
	c := func(x float64) string {
		if x == 0 {
			return "0"
		}
		return strconv.FormatFloat(x, 'g', -1, 64)
	}
	return c(v.X) + "," + c(v.Y) + "," + c(v.Z)
}

// Member is one pipe of a chain: base, wall, ball radius, and the exact axis frame its stations turn about.
type Member struct {
	kind  WallKind
	index int
	rho   float64
	base  Base
	wall  Wall

	// Interval enclosures of the exact frame: the unit axis â, the frame
	// (e1, e2) normal to it with e2 = ŝ × e1, and the axis point O the
	// station angle is measured about (S for a ring, F0 for a canal).
	axis, e1, e2, origin ivec
	centre               ivec                 // S
	r, rho1, rho1Sq      intervaljet.Interval // r, R1′ = R_s + r, R1′²
	invRho1              intervaljet.Interval // 1/R1′

	// Ring members: the spine circle's height h_c along â and radius ρc.
	hc, rhoC intervaljet.Interval
	// Canal members: R_c′ = R_c + r, F0 − S and σ_h.
	rcp    intervaljet.Interval
	foot   ivec
	sigmaH float64
	// Sphere-wall members: the wall sphere's centre C2, R2′ = R2 + r, 1/R2′ and D = |C2 − S|. The spine circle
	// above is about â = (C2 − S)/D.
	wallCentre    ivec
	rho2, invRho2 intervaljet.Interval
	dist          intervaljet.Interval

	// Float images for Point.
	axisF, e1F, e2F, originF, centreF r3.Vec
	hcF, rhoCF, rcpF, rho1F           float64
	rho2F, distF                      float64
	footF                             r3.Vec
}

func refuseHalfTurn() error {
	return fmt.Errorf("%w: a sphere chain member that spans half a turn or more about its axis is not built",
		decaderr.ErrUnsupported)
}

func refuseNoBall(rho float64, index int) error {
	return fmt.Errorf("%w: no ball of radius %g touches the sphere and the wall of member %d",
		decaderr.ErrDegenerate, rho, index)
}

func finiteVec(v r3.Vec) bool {
	return !math.IsNaN(v.X+v.Y+v.Z) && !math.IsInf(v.X+v.Y+v.Z, 0)
}

// NewMember reads one member (D1.1, D1.3). first, mid and last are the held first, midpoint and last vertices of the
// member's edge in chain order: first and last set e1 and κ, mid picks the minor arc and fixes σ_h. index is the
// member's position in its chain, used in error texts. It refuses D7 rows 8, 9, 10 and 11.
//
// A sphere wall (a corner sphere) turns the member about the line of centres from S to the wall's centre, whose
// spine is the circle of the balls touching both spheres; it refuses a wall concentric with the base.
//
// slack is the held midpoint vertex's bound plus the route's slack: σ_h must clear it.
func NewMember(b Base, w Wall, rho float64, first, mid, last r3.Vec, index int, slack float64) (Member, error) {
	switch w.Kind {
	case PlaneWall, SphereWall, CylinderWall:
	default:
		return Member{}, fmt.Errorf("%w: a sphere chain wall whose material lies outside it, "+
			"or that is not a plane, sphere or cylinder, is not built", decaderr.ErrUnsupported)
	}
	for _, x := range []float64{rho, b.Radius, w.Radius, slack} {
		if math.IsNaN(x) || math.IsInf(x, 0) {
			return Member{}, refuseNoBall(rho, index)
		}
	}
	if !(rho > 0) || !(b.Radius > 0) || (w.Kind != PlaneWall && !(w.Radius > 0)) ||
		!finiteVec(b.Centre) || !finiteVec(w.Point) || !finiteVec(w.Dir) {
		return Member{}, refuseNoBall(rho, index)
	}
	m := Member{kind: w.Kind, index: index, rho: rho, base: b, wall: w}
	m.centre = ipt(b.Centre)
	m.r = intervaljet.Point(rho)
	m.rho1 = intervaljet.Point(b.Radius).Add(m.r)
	m.rho1Sq = m.rho1.Sq()
	var ok bool
	if m.invRho1, ok = intervaljet.Point(1).Div(m.rho1); !ok {
		return Member{}, refuseNoBall(rho, index)
	}
	switch w.Kind {
	case SphereWall:
		if err := m.readSphereWall(); err != nil {
			return Member{}, err
		}
	case PlaneWall:
		if m.axis, ok = ipt(w.Dir).unit(); !ok {
			return Member{}, refuseNoBall(rho, index)
		}
		// h_c = n̂·(o − S) + r; the spine circle needs h_c² < R1′².
		m.hc = m.axis.dot(ipt(w.Point).sub(m.centre)).Add(m.r)
		rad := m.rho1Sq.Sub(m.hc.Sq())
		if !(rad.Lo > 0) {
			return Member{}, refuseNoBall(rho, index)
		}
		m.rhoC, _ = rad.Sqrt()
		m.origin = m.centre
	default:
		if m.axis, ok = ipt(w.Dir).unit(); !ok {
			return Member{}, refuseNoBall(rho, index)
		}
		pa := ipt(w.Point)
		m.origin = pa.add(m.axis.scale(m.centre.sub(pa).dot(m.axis)))
		m.foot = m.origin.sub(m.centre)
		d0, ok := m.foot.dot(m.foot).Sqrt()
		scale := max(1, b.Radius, w.Radius, math.Abs(b.Centre.X), math.Abs(b.Centre.Y), math.Abs(b.Centre.Z),
			math.Abs(w.Point.X), math.Abs(w.Point.Y), math.Abs(w.Point.Z))
		if !ok || !(d0.Lo > axisRoundoff*ulp*scale) {
			return Member{}, fmt.Errorf("%w: a sphere chain's cylinder whose axis passes through the sphere's centre "+
				"is not built", decaderr.ErrUnsupported)
		}
		m.rcp = intervaljet.Point(w.Radius).Add(m.r)
		side := m.axis.dot(ipt(mid).sub(m.origin))
		switch {
		case side.Lo > slack:
			m.sigmaH = 1
		case side.Hi < -slack:
			m.sigmaH = -1
		default:
			return Member{}, fmt.Errorf("%w: the sphere chain cannot decide which side of the cylinder's axis foot "+
				"member %d lies on", decaderr.ErrUnsupported, index)
		}
	}
	if err := m.readFrame(first, mid, last); err != nil {
		return Member{}, err
	}
	m.axisF, m.e1F, m.e2F, m.originF, m.centreF = m.axis.mid(), m.e1.mid(), m.e2.mid(), m.origin.mid(), b.Centre
	m.hcF, m.rhoCF, m.rcpF, m.rho1F = midpoint(m.hc), midpoint(m.rhoC), midpoint(m.rcp), midpoint(m.rho1)
	m.footF = m.foot.mid()
	m.rho2F, m.distF = midpoint(m.rho2), midpoint(m.dist)
	return m, nil
}

// readSphereWall sets a sphere-wall member's spine: the ball touches the base (centre S, radius R_s) and the wall
// sphere (centre C2, radius R2) from outside, so its centre lies on |c − S| = R1′ and |c − C2| = R2′ = R2 + r. That
// is a circle about the axis â = (C2 − S)/D, at height h_c = (R1′² − R2′² + D²)/(2D) from S and radius
// ρc = √(R1′² − h_c²). The wall's own Dir is ignored; the axis is the line of centres.
func (m *Member) readSphereWall() error {
	w := m.wall
	m.wallCentre = ipt(w.Point)
	dv := m.wallCentre.sub(m.centre)
	d, ok := dv.dot(dv).Sqrt()
	scale := max(1, m.base.Radius, w.Radius, math.Abs(m.base.Centre.X), math.Abs(m.base.Centre.Y),
		math.Abs(m.base.Centre.Z), math.Abs(w.Point.X), math.Abs(w.Point.Y), math.Abs(w.Point.Z))
	if !ok || !(d.Lo > axisRoundoff*ulp*scale) {
		return fmt.Errorf("%w: a sphere chain's corner sphere concentric with its base sphere is not built",
			decaderr.ErrUnsupported)
	}
	m.dist = d
	if m.axis, ok = dv.unit(); !ok {
		return refuseNoBall(m.rho, m.index)
	}
	m.rho2 = intervaljet.Point(w.Radius).Add(m.r)
	if m.invRho2, ok = intervaljet.Point(1).Div(m.rho2); !ok {
		return refuseNoBall(m.rho, m.index)
	}
	two := intervaljet.Point(2).Mul(d)
	num := m.rho1Sq.Sub(m.rho2.Sq()).Add(d.Sq())
	if m.hc, ok = num.Div(two); !ok {
		return refuseNoBall(m.rho, m.index)
	}
	rad := m.rho1Sq.Sub(m.hc.Sq())
	if !(rad.Lo > 0) {
		return refuseNoBall(m.rho, m.index)
	}
	m.rhoC, _ = rad.Sqrt()
	m.origin = m.centre
	return nil
}

// project encloses the part of p − O normal to the axis.
func (m Member) project(p ivec) ivec {
	d := p.sub(m.origin)
	return d.sub(m.axis.scale(d.dot(m.axis)))
}

// readFrame sets e1 to the unit bisector of the end vertices' projections and
// e2 = ŝ × e1 with ŝ = κ·â, κ chosen so that θ runs from first to last (D1.3).
func (m *Member) readFrame(first, mid, last r3.Vec) error {
	pf, ok1 := m.project(ipt(first)).unit()
	pl, ok2 := m.project(ipt(last)).unit()
	if !ok1 || !ok2 {
		return refuseHalfTurn()
	}
	e1, ok := pf.add(pl).unit()
	if !ok {
		return refuseHalfTurn()
	}
	// The midpoint vertex must lie on the bisector's side: else the edge
	// takes the major arc.
	if !(m.project(ipt(mid)).dot(e1).Lo > 0) {
		return refuseHalfTurn()
	}
	e2 := m.axis.cross(e1)
	turn := pl.dot(e2)
	switch {
	case turn.Lo > 0:
	case turn.Hi < 0:
		e2 = e2.neg()
	default:
		return refuseHalfTurn()
	}
	m.e1, m.e2 = e1, e2
	return nil
}

// Ring reports whether the member's spine is a circle (plane or sphere wall), whose blend is a Torus.
func (m Member) Ring() bool { return m.kind != CylinderWall }

// TorusTag returns a ring member's torus: centre S + h_c·â, axis â (float), major ρc, minor r.
func (m Member) TorusTag() (r3.Vec, r3.Vec, float64, float64, bool) {
	if !m.Ring() {
		return r3.Vec{}, r3.Vec{}, 0, 0, false
	}
	return m.centre.add(m.axis.scale(m.hc)).mid(), m.axisF, m.rhoCF, m.rho, true
}

// Param encloses the station parameter u = tan(θ/2) of the point p's angle about the member's axis.
// A point whose angle may reach ±π has no finite parameter: the result is [−Inf, +Inf].
func (m Member) Param(p r3.Vec) intervaljet.Interval { return m.param(ipt(p)) }

func (m Member) param(p ivec) intervaljet.Interval {
	d := p.sub(m.origin)
	x, y := d.dot(m.e1), d.dot(m.e2)
	rad, ok := x.Sq().Add(y.Sq()).Sqrt()
	if !ok {
		return intervaljet.Interval{Lo: math.Inf(-1), Hi: math.Inf(1)}
	}
	// tan(θ/2) = y/(|(x, y)| + x).
	u, ok := y.Div(rad.Add(x))
	if !ok {
		return intervaljet.Interval{Lo: math.Inf(-1), Hi: math.Inf(1)}
	}
	return u
}

// spine returns the float ball centre c(θ) and contact directions a1, a2 at station u.
func (m Member) spine(u float64) (r3.Vec, r3.Vec, r3.Vec) {
	den := 1 + u*u
	co, si := (1-u*u)/den, 2*u/den
	v := m.e1F.Scale(co).Add(m.e2F.Scale(si))
	if m.kind == CylinderWall {
		q := m.footF.Add(v.Scale(m.rcpF))
		h := math.Sqrt(max(0, m.rho1F*m.rho1F-q.Dot(q)))
		toC := q.Add(m.axisF.Scale(m.sigmaH * h))
		return m.centreF.Add(toC), toC.Scale(-1 / m.rho1F), v.Scale(-1)
	}
	toC := m.axisF.Scale(m.hcF).Add(v.Scale(m.rhoCF))
	if m.kind == SphereWall {
		return m.centreF.Add(toC), toC.Scale(-1 / m.rho1F), m.axisF.Scale(m.distF).Sub(toC).Scale(1 / m.rho2F)
	}
	return m.centreF.Add(toC), toC.Scale(-1 / m.rho1F), m.axisF.Scale(-1)
}

// Point is F at the float station u and row t, in world coordinates.
func (m Member) Point(u, t float64) r3.Vec {
	c, a1, a2 := m.spine(u)
	return blendPoint(c, a1, a2, m.rho, t)
}

// blendPoint is c + r·w/|w| for the blend w of a1 and a2 at row t
// (saddlecanal.Canal.Point's rule).
func blendPoint(c, a1, a2 r3.Vec, rho, t float64) r3.Vec {
	b := a1.Add(a2)
	b = b.Scale(1 / b.Len())
	var w r3.Vec
	if t <= 0.5 {
		w = a1.Scale(1 - 2*t).Add(b.Scale(2 * t))
	} else {
		w = b.Scale(2 - 2*t).Add(a2.Scale(2*t - 1))
	}
	return c.Add(w.Scale(rho / w.Len()))
}

// pipeBase holds the jets of the part of F that depends on u but not t: the
// ball centre, the two contact directions and their bisector.
type pipeBase struct {
	centre, a1, a2, bisector intervaljet.JVec
}

func jconst(x intervaljet.Interval) intervaljet.Jet { return intervaljet.JetConst(x) }

// uJet is the station parameter u ∈ U as a jet in (u, t): ∂u u = 1.
func uJet(U intervaljet.Interval) intervaljet.Jet {
	zero := intervaljet.Point(0)
	return intervaljet.Jet{V: U, A: intervaljet.Point(1), B: zero, AA: zero, AB: zero, BB: zero}
}

// radial encloses the unit radial direction v(θ) = cos θ·e1 + sin θ·e2 at
// the station u, given as a jet, through the rational half-angle formulas
// cos θ = (1 − u²)/(1 + u²) and sin θ = 2u/(1 + u²).
func (m Member) radial(u intervaljet.Jet) (intervaljet.JVec, bool) {
	u2 := u.Mul(u)
	one := jconst(intervaljet.Point(1))
	// Both quotients share 1/(1 + u²), read once: each is Jet.Div bit for bit.
	r, ok := one.Add(u2).Recip()
	if !ok {
		return intervaljet.JVec{}, false
	}
	co, si := one.Sub(u2).Mul(r), u.Scale(intervaljet.Point(2)).Mul(r)
	var v intervaljet.JVec
	for i := range 3 {
		v[i] = co.Scale(m.e1[i]).Add(si.Scale(m.e2[i]))
	}
	return v, true
}

// makeBase encloses the u-only part of F over u ∈ U, with partial
// derivatives to second order.
func (m Member) makeBase(U intervaljet.Interval) (pipeBase, bool) { return m.makeBaseJet(uJet(U)) }

// makeBaseJet is makeBase at a station given as a jet, so that a curve
// reparametrised over the station parameter reuses it.
func (m Member) makeBaseJet(u intervaljet.Jet) (pipeBase, bool) {
	v, ok := m.radial(u)
	if !ok {
		return pipeBase{}, false
	}
	var b pipeBase
	var toC intervaljet.JVec // c − S
	if m.kind == CylinderWall {
		var q intervaljet.JVec
		for i := range 3 {
			q[i] = jconst(m.foot[i]).Add(v[i].Scale(m.rcp))
		}
		h, ok := jconst(m.rho1Sq).Sub(q.Dot(q)).Sqrt()
		if !ok {
			return pipeBase{}, false
		}
		for i := range 3 {
			toC[i] = q[i].Add(h.Scale(m.axis[i].Mul(intervaljet.Point(m.sigmaH))))
			b.a2[i] = v[i].Neg()
		}
	} else {
		for i := range 3 {
			toC[i] = jconst(m.axis[i].Mul(m.hc)).Add(v[i].Scale(m.rhoC))
			if m.kind == SphereWall {
				// a2 = (C2 − c)/R2′ = (D·â − (c − S))/R2′.
				b.a2[i] = jconst(m.axis[i].Mul(m.dist)).Sub(toC[i]).Scale(m.invRho2)
				continue
			}
			b.a2[i] = jconst(m.axis[i].Neg())
		}
	}
	for i := range 3 {
		b.centre[i] = jconst(m.centre[i]).Add(toC[i])
		b.a1[i] = toC[i].Neg().Scale(m.invRho1)
	}
	mid := b.a1.Add(b.a2)
	mn, ok := mid.Dot(mid).Sqrt()
	if !ok {
		return pipeBase{}, false
	}
	if b.bisector, ok = mid.Div(mn); !ok {
		return pipeBase{}, false
	}
	return b, true
}

// cosPhi encloses a1·a2 over u ∈ U by the natural extension of makeBase.
func (m Member) cosPhi(U intervaljet.Interval) (intervaljet.Interval, bool) {
	b, ok := m.makeBase(U)
	if !ok {
		return intervaljet.Interval{}, false
	}
	return b.a1.Dot(b.a2).V, true
}
