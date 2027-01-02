package conedprism

import (
	"math"

	"github.com/lestrrat-3d/units"

	"github.com/lestrrat-3d/decad/internal/conesection"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
)

// roundSlack is the share of the lengths that enter a distance read in floats by which that reading is raised.
const roundSlack = 0x1p-46

// meetingBound bounds how far the true curve e, where a side meets a cone, lies from the hyperbola where the two surfaces the
// faces hold meet (agent-docs/coned-prism-design.md §7). A point within p of the held plane and, measured across the axis, within c
// of the held cone moves p onto the plane, and then (p+c)/tan of the half angle along the axis onto the cone. ok is false where
// the held surfaces give no hyperbola.
func (b *builder) meetingBound(e Edge) (float64, bool) {
	s, c := &b.Sides[e.Side], &b.Cones[e.Cone]
	plane, isPlane := b.hosts[e.Side].Surface.(surfacegeom.Plane)
	cone := b.payload.Tools[c.Tool].cone.surface
	h, ok := conesection.Of(plane, cone)
	radius, errRadius := cone.Radius.In(units.Millimeter)
	angle, errAngle := cone.HalfAngle.In(units.Radian)
	if !isPlane || !ok || errRadius != nil || errAngle != nil {
		return 0, false
	}
	slope := math.Tan(angle)
	x := s.Spans[e.End][e.Span].X
	rho := s.Radius(x[0].Hull(x[1]))
	depth := c.Depth(rho)
	levels := [2]iv{b.level(e.End, pt(depth.Lo)), b.level(e.End, pt(depth.Hi))}

	// The true curve lies in the rectangle between its ends and its two levels, and the distance from a plane is greatest at a
	// corner of it.
	var offPlane, far float64
	for _, at := range x {
		p := s.Point(at)
		for _, z := range levels {
			held, off := b.Frame.World([3]iv{p[0], p[1], z})
			d := held.Sub(plane.Frame.Origin())
			offPlane = max(offPlane, math.Abs(d.Dot(plane.Frame.N()))+off)
			far = max(far, d.Len(), held.Sub(cone.Origin).Len())
		}
	}
	// The distance between the two axes, and the difference between the two cones' radii at one level, are greatest at an end.
	var offCone float64
	for i, z := range levels {
		held, off := b.Frame.World([3]iv{{}, {}, z})
		d := held.Sub(cone.Origin)
		up := d.Dot(cone.Axis)
		run, ok := pt([2]float64{depth.Lo, depth.Hi}[i]).Div(c.Rise)
		if !ok {
			return 0, false
		}
		at := c.At.Add(run)
		apart := max(math.Abs(radius+up*slope-at.Lo), math.Abs(radius+up*slope-at.Hi))
		offCone = max(offCone, d.Sub(cone.Axis.Scale(up)).Len()+off+apart+off*slope)
		far = max(far, d.Len())
	}
	// A direction across the true axis can lean against the held one.
	lean := math.Hypot(b.Frame.Axis(0).Dot(cone.Axis), b.Frame.Axis(1).Dot(cone.Axis))
	offCone += lean * (1 + slope) * rho.Hi
	gap := offPlane + (offPlane+offCone)/slope + conesection.Lean(plane, cone)*far*(1+1/slope)
	gap += roundSlack * (far + radius + rho.Hi) * h.Stretch()
	return intervaljet.Up(gap), !math.IsNaN(gap) && !math.IsInf(gap, 0)
}
