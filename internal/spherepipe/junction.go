package spherepipe

import (
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/r3"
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

// CircleJunction is the junction of a sphere-wall member and a cylinder-wall member whose walls are tangent along
// the circle about the cylinder axis through the sphere's centre. Sphere-wall members are not built yet, so it
// refuses with D7 row 7's text.
func CircleJunction(_, _ Member, _, _ float64, _ r3.Vec) (Junction, error) {
	return Junction{}, fmt.Errorf("%w: a sphere-sphere member of a sphere chain is not built", decaderr.ErrUnsupported)
}
