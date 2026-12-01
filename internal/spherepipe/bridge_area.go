package spherepipe

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/r3"
)

// acosSteps is the number of ulps acosEnclose widens math.Acos' result by on each side (D4.4).
const acosSteps = 4

// piEnclosure holds π: math.Pi is the float just below it, and the next float up is above it.
var piEnclosure = intervaljet.Interval{Lo: math.Pi, Hi: math.Nextafter(math.Pi, math.Inf(1))}

// acosEnclose encloses acos over x by monotonicity, [Down(acos(x.Hi)), Up(acos(x.Lo))] widened by four ulps. x is
// the cosine of an angle, so it is read inside [−1, 1]; ok is false when x is not finite and ordered or lies wholly
// outside that range.
func acosEnclose(x intervaljet.Interval) (intervaljet.Interval, bool) {
	if !x.FiniteOrdered() || x.Hi < -1 || x.Lo > 1 {
		return intervaljet.Interval{}, false
	}
	lo, hi := intervaljet.Down(math.Acos(min(x.Hi, 1))), intervaljet.Up(math.Acos(max(x.Lo, -1)))
	for range acosSteps {
		lo, hi = intervaljet.Down(lo), intervaljet.Up(hi)
	}
	return intervaljet.Interval{Lo: max(lo, 0), Hi: min(hi, piEnclosure.Hi)}, true
}

// frameMember is a member that holds only an axis frame: Param and radial read nothing else, so it measures the
// station angle of a circle that belongs to no member.
func frameMember(origin, e1, e2 ivec) Member { return Member{origin: origin, e1: e1, e2: e2} }

type smallCircleCurve struct {
	frame          Member // its origin O, e1 and e2: the circle's own half-angle frame
	rho            intervaljet.Interval
	eu0, eu1       intervaljet.Interval
	su0, su1       intervaljet.Interval
	centre, normal ivec // O and the unit axis ĝ
}

// SmallCircle is the circle on the base where it meets the sphere (centre, radius), from p0 to p1 the short way,
// reparametrized linearly onto [su0, su1]. p0 and p1 are float points widened by widen. ok is false when the circle
// is degenerate or the arc's ends are undecided.
//
// The circle is {p : |p − S| = R_s, |p − centre| = radius}: centre S + h_E·ĝ with ĝ = (centre − S)/|centre − S|,
// h_E = (R_s² + |centre − S|² − radius²)/(2·|centre − S|), and radius √(R_s² − h_E²). Its angle is the rational
// half-angle about ĝ from the bisector of p0 and p1, as E2 D1.3 reads a ring member's.
func (b Base) SmallCircle(centre r3.Vec, radius float64, p0, p1 r3.Vec, widen float64,
	su0, su1 intervaljet.Interval) (Curve, bool) {
	if !finiteVec(centre) || !finiteVec(b.Centre) || !finiteVec(p0) || !finiteVec(p1) || !(b.Radius > 0) ||
		!(radius > 0) || math.IsInf(radius+b.Radius, 0) || !(widen >= 0) || math.IsInf(widen, 0) ||
		!su0.FiniteOrdered() || !su1.FiniteOrdered() {
		return nil, false
	}
	s := ipt(b.Centre)
	d := ipt(centre).sub(s)
	dist, ok := d.dot(d).Sqrt()
	if !ok || !(dist.Lo > 0) {
		return nil, false
	}
	g, ok := d.unit()
	if !ok {
		return nil, false
	}
	rs2, r2 := intervaljet.Point(b.Radius).Sq(), intervaljet.Point(radius).Sq()
	h, ok := rs2.Add(dist.Sq()).Sub(r2).Div(dist.Mul(intervaljet.Point(2)))
	if !ok {
		return nil, false
	}
	rho, ok := rs2.Sub(h.Sq()).Sqrt()
	if !ok || !(rho.Lo > 0) {
		return nil, false
	}
	origin := s.add(g.scale(h))
	// e1 bisects the ends' projections; e2 = ĝ × e1 is signed so that the angle grows from p0 to p1.
	ends := [2]ivec{ipt(p0).widen(widen), ipt(p1).widen(widen)}
	var unit [2]ivec
	for i, e := range ends {
		pr := e.sub(origin)
		pr = pr.sub(g.scale(pr.dot(g)))
		if unit[i], ok = pr.unit(); !ok {
			return nil, false
		}
	}
	e1, ok := unit[0].add(unit[1]).unit()
	if !ok {
		return nil, false
	}
	e2 := g.cross(e1)
	switch turn := unit[1].dot(e2); {
	case turn.Lo > 0:
	case turn.Hi < 0:
		e2 = e2.neg()
	default:
		return nil, false
	}
	frame := frameMember(origin, e1, e2)
	eu0, eu1 := frame.param(ends[0]), frame.param(ends[1])
	for _, u := range []intervaljet.Interval{eu0, eu1} {
		if !u.FiniteOrdered() || !(u.Lo > -1) || !(u.Hi < 1) {
			return nil, false
		}
	}
	if !(eu0.Hi < eu1.Lo) {
		return nil, false
	}
	return smallCircleCurve{frame: frame, rho: rho, eu0: eu0, eu1: eu1, su0: su0, su1: su1, centre: origin,
		normal: g}, true
}

func (c smallCircleCurve) at(u intervaljet.Jet) (intervaljet.JVec, bool) {
	e, ok := linearMap(u, c.eu0, c.eu1, c.su0, c.su1)
	if !ok {
		return intervaljet.JVec{}, false
	}
	v, ok := c.frame.radial(e)
	if !ok {
		return intervaljet.JVec{}, false
	}
	var p intervaljet.JVec
	for i := range 3 {
		p[i] = jconst(c.centre[i]).Add(v[i].Scale(c.rho))
	}
	return p, true
}

type wallCircleCurve struct {
	m   Member
	at0 ivec // the circle's centre on the cylinder's axis
	ok  bool
}

// WallCircle is the circle on the member's cylinder wall in the plane through centre normal to the axis, at the
// member's own station parameter (a seam arc, D4.2): at station u it is the point of the wall on the generator
// through the member's edge point at u. It is meaningful for a canal member only; for any other member its curve has
// no enclosure.
func (m Member) WallCircle(centre r3.Vec) Curve {
	c := wallCircleCurve{m: m, ok: m.kind == CylinderWall && finiteVec(centre)}
	if !c.ok {
		return c
	}
	h := ipt(centre).sub(m.origin).dot(m.axis)
	c.at0 = m.origin.add(m.axis.scale(h))
	return c
}

func (c wallCircleCurve) at(u intervaljet.Jet) (intervaljet.JVec, bool) {
	if !c.ok {
		return intervaljet.JVec{}, false
	}
	v, ok := c.m.radial(u)
	if !ok {
		return intervaljet.JVec{}, false
	}
	rc := intervaljet.Point(c.m.wall.Radius)
	var p intervaljet.JVec
	for i := range 3 {
		p[i] = jconst(c.at0[i]).Add(v[i].Scale(rc))
	}
	return p, true
}

// CapArea encloses the cap's area by Gauss-Bonnet (D4.6). va and vb are the cap's base vertices on seams a and b,
// float points widened by widen.
//
// The cap is bounded by two great-circle arcs of the corner sphere, the seams from the pole P to V_a and V_b, and the
// small circle where the sphere meets the base from V_a to V_b. It lies outside the small circle's disk about the
// direction ā toward the base's centre, so
//
//	A = R2²·(α_P + α_a + α_b − π + Δ·cos ψ),
//
// α_P the angle at P between the seam tangents û_a and û_b, α_a the angle at V_a between the great circle toward P
// and the small circle toward V_b (likewise α_b), ψ the small circle's angular radius about ā
// (cos ψ = (|C2 − S|² + R2² − R_s²)/(2·|C2 − S|·R2)) and Δ the small arc's angle about ā. ok is false when an angle or
// the sign of a tangent is undecided.
func (c Corner) CapArea(b Base, va, vb r3.Vec, widen float64) (float64, float64, bool) {
	if !finiteVec(va) || !finiteVec(vb) || !(widen >= 0) || math.IsInf(widen, 0) || !(b.Radius > 0) ||
		!(c.Radius > 0) {
		return 0, 0, false
	}
	f, ok := c.capFrame(b)
	if !ok {
		return 0, 0, false
	}
	_, n, _ := c.poleInterval()
	c2, s := ipt(c.Centre), ipt(b.Centre)
	toS := s.sub(c2)
	axis, ok := toS.unit() // ā
	if !ok {
		return 0, 0, false
	}
	// Directions from C2 to the vertices.
	da, ok1 := ipt(va).widen(widen).sub(c2).unit()
	db, ok2 := ipt(vb).widen(widen).sub(c2).unit()
	if !ok1 || !ok2 {
		return 0, 0, false
	}
	alphaP, ok1 := acosEnclose(f.uab)
	if !ok1 {
		return 0, 0, false
	}
	alphaA, ok1 := capVertexAngle(n, axis, da, db)
	alphaB, ok2 := capVertexAngle(n, axis, db, da)
	if !ok1 || !ok2 {
		return 0, 0, false
	}
	// Δ: the angle about ā between the vertices' projections.
	pa, ok1 := da.sub(axis.scale(da.dot(axis))).unit()
	pb, ok2 := db.sub(axis.scale(db.dot(axis))).unit()
	if !ok1 || !ok2 {
		return 0, 0, false
	}
	delta, ok := acosEnclose(pa.dot(pb))
	if !ok {
		return 0, 0, false
	}
	dist, ok := toS.dot(toS).Sqrt()
	if !ok || !(dist.Lo > 0) {
		return 0, 0, false
	}
	r2, rs := intervaljet.Point(c.Radius), intervaljet.Point(b.Radius)
	cosPsi, ok := dist.Sq().Add(r2.Sq()).Sub(rs.Sq()).Div(dist.Mul(r2).Mul(intervaljet.Point(2)))
	if !ok {
		return 0, 0, false
	}
	sum := alphaP.Add(alphaA).Add(alphaB).Sub(piEnclosure).Add(delta.Mul(cosPsi))
	area := r2.Sq().Mul(sum)
	if !area.FiniteOrdered() || area.Hi < 0 {
		return 0, 0, false
	}
	return max(area.Lo, 0), area.Hi, true
}

// capVertexAngle is the interior angle of the cap at the vertex with direction d from C2: between the great circle
// toward the pole direction n (tangent n − (n·d)·d) and the small circle about axis ā toward the other vertex's
// direction e (tangent ā × d, signed toward e).
func capVertexAngle(n, axis, d, e ivec) (intervaljet.Interval, bool) {
	great, ok := n.sub(d.scale(n.dot(d))).unit()
	if !ok {
		return intervaljet.Interval{}, false
	}
	small, ok := axis.cross(d).unit()
	if !ok {
		return intervaljet.Interval{}, false
	}
	switch toward := small.dot(e.sub(d)); {
	case toward.Lo > 0:
	case toward.Hi < 0:
		small = small.neg()
	default:
		return intervaljet.Interval{}, false
	}
	return acosEnclose(great.dot(small))
}

// FlatCorner encloses the area of the plane member's flat corner (D4.6): the polygon pole, wa, the T2 arc of the
// member about its axis, wb. wa and wb are the junctions' W_J, widened by widen, and so is pole. It is meaningful for
// a plane member.
//
// The area is the triangle (pole, wa, wb) plus or minus the circular segment between the chord wa wb and the arc,
// (ρ_T²/2)·(β_T − sin β_T) with ρ_T the T2 arc's radius about the member's axis and β_T its central angle: plus when
// the pole and the arc's centre lie on the same side of the chord, as the arc then bulges away from the pole.
func (m Member) FlatCorner(pole, wa, wb r3.Vec, widen float64) (float64, float64, bool) {
	if m.kind != PlaneWall || !finiteVec(pole) || !finiteVec(wa) || !finiteVec(wb) || !(widen >= 0) ||
		math.IsInf(widen, 0) {
		return 0, 0, false
	}
	p, a, bb := ipt(pole).widen(widen), ipt(wa).widen(widen), ipt(wb).widen(widen)
	// The T2 circle lies in the wall plane about the point of the axis at height h_c − r from S.
	ctr := m.centre.add(m.axis.scale(m.hc.Sub(m.r)))
	cross := a.sub(p).cross(bb.sub(p))
	area2, ok := cross.dot(cross).Sqrt()
	if !ok {
		return 0, 0, false
	}
	tri := area2.Mul(intervaljet.Point(0.5))
	rho2 := m.rhoC.Sq()
	cosB, ok := a.sub(ctr).dot(bb.sub(ctr)).Div(rho2)
	if !ok {
		return 0, 0, false
	}
	beta, ok := acosEnclose(cosB)
	if !ok {
		return 0, 0, false
	}
	cosB = intervaljet.Interval{Lo: max(cosB.Lo, -1), Hi: min(cosB.Hi, 1)}
	sinB, ok := intervaljet.Point(1).Sub(cosB.Sq()).Sqrt()
	if !ok {
		return 0, 0, false
	}
	seg := rho2.Mul(intervaljet.Point(0.5)).Mul(beta.Sub(sinB))
	seg.Lo = max(seg.Lo, 0)
	chord := bb.sub(a)
	sideP, sideC := chord.cross(p.sub(a)).dot(m.axis), chord.cross(ctr.sub(a)).dot(m.axis)
	var area intervaljet.Interval
	switch {
	case (sideP.Lo > 0 && sideC.Lo > 0) || (sideP.Hi < 0 && sideC.Hi < 0):
		area = tri.Add(seg)
	case (sideP.Lo > 0 && sideC.Hi < 0) || (sideP.Hi < 0 && sideC.Lo > 0):
		area = tri.Sub(seg)
	default:
		return 0, 0, false
	}
	if !area.FiniteOrdered() || area.Hi < 0 {
		return 0, 0, false
	}
	return max(area.Lo, 0), area.Hi, true
}
