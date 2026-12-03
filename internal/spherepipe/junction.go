package spherepipe

import (
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// Junction is the shared characteristic circle of two members (D1.4).
type Junction struct {
	Centre, A1, A2 r3.Vec                  // c_J, a1_J, a2_J (float images)
	Base, Wall     r3.Vec                  // T1_J and W_J
	Corner         r3.Vec                  // Q_J, the window corner on the seam
	U              [2]intervaljet.Interval // the station parameter on the member before and after
	Gap            float64                 // the identity's round-off gap, charged to the junction's vertices
}

// seamRoundoff is how many ulps of the tags' coordinate scale the caller's
// float seam point g0 may lie from the seam point the tags give.
const seamRoundoff = 64

func refuseUndecidedBall(edge r3.Vec) error {
	return fmt.Errorf("%w: the sphere chain's junction at %s has no decided ball", decaderr.ErrUnsupported,
		renderVec(edge))
}

// LineJunction is the junction of a plane-wall member and a cylinder-wall member (either order) whose walls
// are tangent along the line through g0 along the cylinder axis. edge is the held edge vertex E_J.
//
// The seam point is computed from the walls' tags in intervals,
// g = p_a − (n·(p_a − o))·n/(n·n), the foot of the cylinder's axis point on
// the plane, and widened by gap: the walls' tangency gap as a length, which
// the caller charges to the junction's vertices. The caller's float g0 only
// falsifies: one farther than gap plus seamRoundoff ulps of the tags' scale
// from g refuses row 12. The ball centre is c_J = g + r·n̂ + s·â on the
// offset seam, with s the root of |c_J − S| = R1′ on E_J's side of the
// roots' midpoint (D1.4). It refuses D7 row 10 when no ball fits and row 12
// when the root choice or the corner's side is undecided.
func LineJunction(prev, next Member, g0 r3.Vec, gap, margin float64, edge r3.Vec) (Junction, error) {
	j, _, err := lineJunction(prev, next, g0, gap, margin, edge, 0)
	return j, err
}

// lineJunction is LineJunction's body, shared with BridgeJunction. anchor is the point the root choice and the
// refusal texts read: LineJunction's held edge vertex, or a bridged corner's pole. Q_J lies beyond W_J on the seam
// away from anchor when away is 0, and at W_J + away·margin·â (away is 1 or −1) otherwise. It also returns the
// interval enclosure of W_J.
func lineJunction(prev, next Member, g0 r3.Vec, gap, margin float64, anchor r3.Vec, away float64) (Junction, ivec,
	error) {
	plane, cyl := prev, next
	if prev.kind == CylinderWall {
		plane, cyl = next, prev
	}
	if plane.kind != PlaneWall || cyl.kind != CylinderWall {
		return Junction{}, ivec{}, fmt.Errorf("%w: a sphere chain's line junction joins a plane-wall member and a "+
			"cylinder-wall member", decaderr.ErrUnsupported)
	}
	if !finiteVec(g0) || !finiteVec(anchor) || math.IsNaN(gap) || math.IsInf(gap, 0) || gap < 0 ||
		math.IsNaN(margin) || math.IsInf(margin, 0) || margin < 0 {
		return Junction{}, ivec{}, refuseUndecidedBall(anchor)
	}
	nHat, axis := plane.axis, cyl.axis
	n, o, pa := ipt(plane.wall.Dir), ipt(plane.wall.Point), ipt(cyl.wall.Point)
	k, ok := n.dot(pa.sub(o)).Div(n.dot(n))
	if !ok {
		return Junction{}, ivec{}, refuseUndecidedBall(anchor)
	}
	g := pa.sub(n.scale(k)).widen(gap)
	scale := max(1, math.Abs(cyl.wall.Point.X), math.Abs(cyl.wall.Point.Y), math.Abs(cyl.wall.Point.Z),
		math.Abs(plane.wall.Point.X), math.Abs(plane.wall.Point.Y), math.Abs(plane.wall.Point.Z), cyl.wall.Radius)
	slack := intervaljet.Up(gap + seamRoundoff*ulp*scale)
	for i, x := range [3]float64{g0.X, g0.Y, g0.Z} {
		if !(x >= g[i].Lo-slack && x <= g[i].Hi+slack) {
			return Junction{}, ivec{}, refuseUndecidedBall(anchor)
		}
	}
	// L0 = g0 + r·n̂ is on the offset seam; q = L0 − S.
	q := g.add(nHat.scale(plane.r)).sub(plane.centre)
	qa := q.dot(axis)
	perp := q.sub(axis.scale(qa))
	disc := plane.rho1Sq.Sub(perp.dot(perp))
	if !(disc.Lo > 0) {
		return Junction{}, ivec{}, refuseNoBall(plane.rho, cyl.index)
	}
	root, _ := disc.Sqrt()
	plus, minus := qa.Neg().Add(root), qa.Neg().Sub(root)
	if !(plus.Lo > minus.Hi) {
		return Junction{}, ivec{}, refuseUndecidedBall(anchor)
	}
	// s_E − s_mid with s_E = (E_J − g0)·â and s_mid = −q·â.
	side := ipt(anchor).sub(g).dot(axis).Add(qa)
	var s intervaljet.Interval
	switch {
	case side.Lo > 0:
		s = plus
	case side.Hi < 0:
		s = minus
	default:
		return Junction{}, ivec{}, refuseUndecidedBall(anchor)
	}
	c := q.add(axis.scale(s)).add(plane.centre)
	a1 := plane.centre.sub(c).scale(plane.invRho1)
	a2 := nHat.neg()
	wall := c.add(a2.scale(plane.r))
	base := c.add(a1.scale(plane.r))
	// Q_J lies on the seam beyond W_J, away from E_J, or along the caller's signed axis when away is set.
	sign := away
	if sign == 0 {
		along := wall.sub(ipt(anchor)).dot(axis)
		switch {
		case along.Lo > 0:
			sign = 1
		case along.Hi < 0:
			sign = -1
		default:
			return Junction{}, ivec{}, refuseUndecidedBall(anchor)
		}
	}
	wallF := wall.mid()
	j := Junction{
		Centre: c.mid(), A1: a1.mid(), A2: a2.mid(),
		Base: base.mid(), Wall: wallF,
		Corner: wallF.Add(cyl.axisF.Scale(sign * margin)),
		U:      [2]intervaljet.Interval{prev.param(c), next.param(c)},
		Gap:    gap,
	}
	return j, wall, nil
}

// refuseForeignCylinder refuses a cylinder that is not the sphere's own: one whose radius differs from R2 by more
// than gap, or whose axis passes farther than gap from C2. The check only falsifies. It refuses when the enclosure
// of the difference lies wholly beyond gap, or is not a number, and admits nothing else on its own.
func refuseForeignCylinder(sph, cyl Member, gap float64) error {
	dr := intervaljet.Point(cyl.wall.Radius).Sub(intervaljet.Point(sph.wall.Radius))
	if !(dr.Lo <= gap && dr.Hi >= -gap) {
		return fmt.Errorf("%w: a sphere chain's circle junction joins a cylinder of radius %g to a sphere of radius %g",
			decaderr.ErrUnsupported, cyl.wall.Radius, sph.wall.Radius)
	}
	rel := sph.wallCentre.sub(ipt(cyl.wall.Point))
	perp := rel.sub(cyl.axis.scale(rel.dot(cyl.axis)))
	dSq := perp[0].Sq().Add(perp[1].Sq()).Add(perp[2].Sq())
	if !(dSq.Lo <= intervaljet.Point(gap).Sq().Hi) {
		return fmt.Errorf("%w: a sphere chain's circle junction joins a cylinder whose axis does not pass through "+
			"the sphere's centre %s", decaderr.ErrUnsupported, renderVec(sph.wall.Point))
	}
	return nil
}

// CircleJunction is the junction of a sphere-wall member and a cylinder-wall member (either order) whose walls are
// tangent along the circle about the cylinder axis through the sphere's centre (D1.4, circle seam). gap is the
// identity's round-off gap; the sphere's centre is widened by it. edge is the held edge vertex E_J; the root on its
// side of the line C2 + s·ê is taken, and Q_J lies margin of arc beyond W_J on the seam, away from E_J.
//
// A ball that touches the sphere wall (centre C2, radius R2) and the cylinder (axis through C2, radius R2) from
// outside has |c − C2| = R2′ and a distance R2′ from the axis, so its centre lies in the plane Π through C2 normal
// to the axis â_Y. It also touches the base: |c − S| = R1′ puts c on the circle about S_Π, the foot of S on Π, of
// radius ρS = √(R1′² − h²), h = â_Y·(S − C2). The two circles of Π meet at c±, and E_J's side picks one. It refuses
// D7 row 10 when no ball fits and row 12 when the root choice or the corner's side is undecided. It also refuses a
// cylinder that is not the sphere's own, one whose radius differs from R2 by more than gap or whose axis passes
// farther than gap from C2.
func CircleJunction(prev, next Member, gap, margin float64, edge r3.Vec) (Junction, error) {
	sph, cyl := prev, next
	if prev.kind == CylinderWall {
		sph, cyl = next, prev
	}
	if sph.kind != SphereWall || cyl.kind != CylinderWall {
		return Junction{}, fmt.Errorf("%w: a sphere chain's circle junction joins a sphere-wall member and a "+
			"cylinder-wall member", decaderr.ErrUnsupported)
	}
	if !finiteVec(edge) || math.IsNaN(gap) || math.IsInf(gap, 0) || gap < 0 || math.IsNaN(margin) ||
		math.IsInf(margin, 0) || margin < 0 {
		return Junction{}, refuseUndecidedBall(edge)
	}
	if err := refuseForeignCylinder(sph, cyl, gap); err != nil {
		return Junction{}, err
	}
	axis := cyl.axis
	c2 := sph.wallCentre.widen(gap)
	h := axis.dot(sph.centre.sub(c2))
	sPi := sph.centre.sub(axis.scale(h))
	rhoSq := sph.rho1Sq.Sub(h.Sq())
	e := sPi.sub(c2)
	// A circle of Π that has no meeting with the other ends in one of three refusals with the same text: ρS² ≤ 0
	// (x ≥ R2′ then, so y² ≤ 0), D_Π that may be zero (unit and the quotient refuse it), and y² ≤ 0.
	dPi, ok := e.dot(e).Sqrt()
	if !ok {
		return Junction{}, refuseNoBall(sph.rho, cyl.index)
	}
	eHat, ok := e.unit()
	if !ok {
		return Junction{}, refuseNoBall(sph.rho, cyl.index)
	}
	fHat := axis.cross(eHat)
	// x = (D_Π² + R2′² − ρS²)/(2D_Π), y = √(R2′² − x²).
	x, ok := dPi.Sq().Add(sph.rho2.Sq()).Sub(rhoSq).Div(dPi.Mul(intervaljet.Point(2)))
	if !ok {
		return Junction{}, refuseNoBall(sph.rho, cyl.index)
	}
	yy := sph.rho2.Sq().Sub(x.Sq())
	if !(yy.Lo > 0) {
		return Junction{}, refuseNoBall(sph.rho, cyl.index)
	}
	y, _ := yy.Sqrt()
	side := fHat.dot(ipt(edge).sub(c2))
	var c ivec
	base := c2.add(eHat.scale(x))
	switch {
	case side.Lo > 0:
		c = base.add(fHat.scale(y))
	case side.Hi < 0:
		c = base.sub(fHat.scale(y))
	default:
		return Junction{}, refuseUndecidedBall(edge)
	}
	a1 := sph.centre.sub(c).scale(sph.invRho1)
	a2 := c2.sub(c).scale(sph.invRho2)
	baseT, wall := c.add(a1.scale(sph.r)), c.add(a2.scale(sph.r))
	// W_J is the wall contact on the sphere itself: the contact of the ball with the cylinder is on the same
	// circle, so Q_J turns W_J about the axis, away from E_J, by margin of arc on the radius R2.
	w := wall.sub(c2)
	turn := w.cross(ipt(edge).sub(c2)).dot(axis)
	var sigma float64
	switch {
	case turn.Lo > 0:
		sigma = -1
	case turn.Hi < 0:
		sigma = 1
	default:
		return Junction{}, refuseUndecidedBall(edge)
	}
	wallF, c2F := wall.mid(), c2.mid()
	rot, err := r3.RotationAround(c2F, cyl.axisF, units.Radians(sigma*margin/sph.wall.Radius))
	if err != nil {
		return Junction{}, refuseUndecidedBall(edge)
	}
	return Junction{
		Centre: c.mid(), A1: a1.mid(), A2: a2.mid(),
		Base: baseT.mid(), Wall: wallF,
		Corner: rot.Apply(wallF),
		U:      [2]intervaljet.Interval{prev.param(c), next.param(c)},
		Gap:    gap,
	}, nil
}
