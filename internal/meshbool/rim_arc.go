package meshbool

import (
	"math"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/surfacegeom"
)

// arcStretch is stretch for an arc all three pieces share: where a plane square to the axis of a cylinder cuts it, and a
// cone about the same axis passes through that circle. It returns half the length of an arc in b, or 0.
//
// The argument of sharedLine holds for a point x of the arc too. It lies within rounding of the three exact surfaces, so in
// their slabs at any center, and inside the held slabs. No face ends the arc. The exact slabs are much thinner
// than a pinned ball, and b is much smaller than the circle, so the search can divide every ball that holds x until it is
// pinned.
func (c *sharedLine) arcStretch(pieces [3]pieceSlab, ends []creaseEnd, b meetBall) float64 {
	var (
		cylinder *SlabCylinder
		cone     *surfacegeom.Screw
		plane    slab
		planes   int
	)
	for _, piece := range pieces {
		switch {
		case piece.surface.Plane != nil:
			s, ok := piece.exact(b.center, b.radius)
			if !ok {
				return 0
			}
			plane, planes = s, planes+1
		case piece.surface.Cylinder != nil:
			cylinder = piece.surface.Cylinder
		case piece.surface.Screw != nil && piece.surface.Screw.Pitch == 0:
			cone = piece.surface.Screw
		}
	}
	if len(ends) != 0 || planes != 1 || cylinder == nil || cone == nil || !(b.radius <= cylinder.Radius/8) {
		return 0
	}
	axis, ok := cylinder.Axis.Normalize()
	if !ok || !(plane.normal.Cross(axis).Len() <= cornerSlack) || !(cone.Axis.Cross(axis).Len() <= cornerSlack) {
		return 0
	}
	origin := cylinder.Origin.Sub(c.at).Sub(b.center)
	center := origin.Add(axis.Scale((plane.height - plane.normal.Dot(origin)) / plane.normal.Dot(axis)))
	out := center.Scale(-1)
	out = out.Sub(axis.Scale(out.Dot(axis)))
	out, ok = out.Normalize()
	if !ok {
		return 0
	}
	around := axis.Cross(out)
	radius := cylinder.Radius
	at := func(angle float64) r3.Vec {
		sin, cos := math.Sincos(angle)
		return center.Add(out.Scale(radius * cos)).Add(around.Scale(radius * sin))
	}
	nearest := at(0)
	// The chord from nearest to a point of the arc is at most the arc between them.
	// A little more than the step limit needs is enough, and a short arc stays near the held facets, which are flat.
	half := min((b.radius-nearest.Len())*(1-0x1p-20), (maxMeetSteps+8)*c.pinned)
	if !(half > 0) {
		return 0
	}
	angle := half / radius
	points := [3]r3.Vec{at(-angle), nearest, at(angle)}
	// How far a plane's height over the arc leaves the larger of its heights at two of these points: its second derivative
	// over the angle is at most the radius.
	sag := radius * angle * angle / 8
	// The cone about an axis of its own, so near the cylinder's that it changes F by no more than rounding does.
	world := c.at.Add(b.center).Add(nearest)
	from := world.Sub(cone.Origin)
	size := largestCoordinate(world) + largestCoordinate(cone.Origin) + from.Len() + math.Abs(cone.Rho1) + math.Abs(cone.Z1)
	offset := cylinder.Origin.Sub(cone.Origin)
	offset = offset.Sub(axis.Scale(offset.Dot(axis)))
	dr, dz := cone.Rho2-cone.Rho1, cone.Z2-cone.Z1
	length := math.Hypot(dr, dz)
	height := from.Dot(cone.Axis)
	rho := from.Sub(cone.Axis.Scale(height)).Len()
	f := (dr*(height-cone.Z1) - dz*(rho-cone.Rho1)) / length
	if !(offset.Len() <= cornerSlack*size) || !(math.Abs(f) <= 4*cornerSlack*size) {
		return 0
	}
	for _, piece := range pieces {
		held := piece.held(b.center)
		exact, ok := piece.exact(b.center, c.pinned)
		if !ok || !(exact.half <= c.pinned/16) || !piece.steady(b) {
			return 0
		}
		for _, x := range points {
			// An arc of a round face reaches nearly the whole bound of its flat facet. The bound holds far more than the
			// rounding here, so a point this far inside it stays inside.
			if !(math.Abs(held.normal.Dot(x)-held.height)+sag <= piece.half*(1-0x1p-20)) {
				return 0
			}
			// The plane leans off the axis by at most cornerSlack, so its height over the arc moves by that much of sag.
			if piece.surface.Plane != nil && !(math.Abs(plane.normal.Dot(x)-plane.height)+sag*cornerSlack <= c.slack) {
				return 0
			}
		}
	}
	return half
}
