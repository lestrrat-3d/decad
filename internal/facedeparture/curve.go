package facedeparture

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/conesection"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// roundSlack is the share of the lengths that enter a distance read in floats by which that reading is raised: each
// takes fewer than 64 operations on differences of coordinates, and a difference of two floats rounds once.
const roundSlack = 0x1p-46

// meridian reads how far a point at height z along a surface's axis and at distance rho from it lies off that surface.
// Every surface here is one of revolution, so this is the distance of any point, and it grows no faster than the point moves.
type meridian struct {
	origin, axis r3.Vec
	off          func(z, rho float64) float64
	reach        float64 // the surface's own radii
}

// meridianOf reads s. ok is false for a surface that is none of revolution or states a length that is no number.
func meridianOf(s surfacegeom.Surface) (meridian, bool) {
	switch s := s.(type) {
	case surfacegeom.Plane:
		return meridian{origin: s.Frame.Origin(), axis: s.Frame.N(), off: func(z, _ float64) float64 { return math.Abs(z) }}, true
	case surfacegeom.Cylinder:
		radius, ok := millimetres(s.Radius)
		return meridian{origin: s.Origin, axis: s.Axis, reach: radius,
			off: func(_, rho float64) float64 { return math.Abs(rho - radius) }}, ok
	case surfacegeom.Cone:
		radius, ok := millimetres(s.Radius)
		angle, err := s.HalfAngle.In(units.Radian)
		slope := math.Tan(angle)
		return meridian{origin: s.Origin, axis: s.Axis, reach: radius,
			off: func(z, rho float64) float64 { return math.Abs(rho - (radius + z*slope)) }}, ok && err == nil && slope > 0
	case surfacegeom.Sphere:
		radius, ok := millimetres(s.Radius)
		return meridian{origin: s.Center, axis: r3.NewVec(0, 0, 1), reach: radius,
			off: func(z, rho float64) float64 { return math.Abs(math.Hypot(z, rho) - radius) }}, ok
	case surfacegeom.Torus:
		major, okMajor := millimetres(s.Major)
		minor, okMinor := millimetres(s.Minor)
		return meridian{origin: s.Center, axis: s.Axis, reach: major + minor,
			off: func(z, rho float64) float64 { return math.Abs(math.Hypot(rho-major, z) - minor) }}, okMajor && okMinor
	}
	return meridian{}, false
}

func millimetres(v units.Value) (float64, bool) {
	mm, err := v.In(units.Millimeter)
	return mm, err == nil && !math.IsNaN(mm) && !math.IsInf(mm, 0)
}

// split is p's height along the axis, its distance from it, and its part across it.
func (m meridian) split(p r3.Vec) (z, rho float64, across r3.Vec) {
	v := p.Sub(m.origin)
	z = v.Dot(m.axis)
	across = v.Sub(m.axis.Scale(z))
	return z, across.Len(), across
}

// curveGap bounds, in millimetres, how far the curve e holds, with its two vertices, lies off the surface s. ok is false
// for a pair of curve and surface no file states: it only refuses.
func curveGap(e *topo.Edge, s surfacegeom.Surface) (float64, bool) {
	m, ok := meridianOf(s)
	if !ok || e.Start == nil || e.End == nil {
		return 0, false
	}
	a, b := e.Start.Position, e.End.Position
	var gap, size float64
	switch c := e.Curve.(type) {
	case surfacegeom.Line3:
		gap, ok = m.line(s, a, b)
		size = a.Sub(m.origin).Len() + b.Sub(m.origin).Len()
	case surfacegeom.Circle3:
		gap, size, ok = m.circle(s, c.Center, c.Axis, c.Radius, a, b)
	case surfacegeom.Arc3:
		gap, size, ok = m.circle(s, c.Center, c.Axis, c.Radius, a, b)
	case surfacegeom.Ellipse3:
		gap, size, ok = m.ellipse(s, c, a, b)
	case surfacegeom.NURBSCurve:
		gap, size, ok = meetingGap(e, s)
	default:
		return 0, false
	}
	gap += roundSlack * (size + m.reach)
	return gap, ok && gap >= 0 && !math.IsInf(gap, 0)
}

// line bounds a segment on a plane, or along a generator of a cylinder or cone. The distance from the axis is convex
// along the segment and the surface's radius linear, so it leaves outwards by no more than its ends do; inwards it
// also sinks by the sag of the chord between the two azimuths, rho·(1 − cos(d/2)) ≤ rho·sin²(d)/2 for a turn d of at
// most a right angle, and never by more than twice the smaller distance from the axis.
func (m meridian) line(s surfacegeom.Surface, a, b r3.Vec) (float64, bool) {
	za, ra, ua := m.split(a)
	zb, rb, ub := m.split(b)
	gap := max(m.off(za, ra), m.off(zb, rb))
	switch s.(type) {
	case surfacegeom.Plane:
		return gap, true
	case surfacegeom.Cylinder, surfacegeom.Cone:
	default:
		return 0, false
	}
	sag := 2 * min(ra, rb)
	if ra > 0 && rb > 0 && ua.Dot(ub) >= 0 {
		sine := ua.Cross(ub).Len() / (ra * rb)
		sag = min(sag, max(ra, rb)*sine*sine/2)
	}
	return gap + sag, true
}

// circle bounds a circle: one about the surface's axis, one round the tube of a torus, or any on a sphere, whose axis may
// be taken along the circle's. A point of the circle lies within the centre's distance from the axis, plus the radius
// times the chord between the two axes, of a point of the circle about the axis at the centre's height.
func (m meridian) circle(s surfacegeom.Surface, centre, axis r3.Vec, radius units.Value, a, b r3.Vec) (gap, size float64, ok bool) {
	r, ok := millimetres(radius)
	if !ok {
		return 0, 0, false
	}
	if _, sphere := s.(surfacegeom.Sphere); sphere {
		m.axis = axis
	}
	z, off, across := m.split(centre)
	size = centre.Sub(m.origin).Len() + r
	if torus, isTorus := s.(surfacegeom.Torus); isTorus && math.Abs(axis.Dot(m.axis)) < 0.5 {
		major, okMajor := millimetres(torus.Major)
		minor, okMinor := millimetres(torus.Minor)
		if !okMajor || !okMinor || !(off > 0) {
			return 0, 0, false
		}
		turn := math.Abs(axis.Dot(m.axis)) + math.Abs(axis.Dot(across))/off
		gap = math.Abs(off-major) + math.Abs(z) + math.Abs(r-minor) + turn*r
	} else {
		chord := min(axis.Sub(m.axis).Len(), axis.Add(m.axis).Len())
		gap = off + chord*r + m.off(z, r)
		if _, plane := s.(surfacegeom.Plane); plane {
			// Every point of a plane is a centre on it.
			gap = chord*r + math.Abs(z)
		}
	}
	return gap + max(offCircle(a, centre, axis, r), offCircle(b, centre, axis, r)), size, true
}

// meetingGap bounds the hyperbola that stands for an edge between a plane and a cone (conesection.Meeting) against s, the
// plane or the cone it was read from or one placed elsewhere on it.
func meetingGap(e *topo.Edge, s surfacegeom.Surface) (gap, size float64, ok bool) {
	if len(e.Faces) != 2 {
		return 0, 0, false
	}
	h, cone, ok := conesection.Meeting(e.Faces[0].Surface, e.Faces[1].Surface)
	if !ok {
		return 0, 0, false
	}
	a, b := e.Start.Position, e.End.Position
	reach := h.Reach(a, b)
	switch s := s.(type) {
	case surfacegeom.Plane:
		normal := h.Across.Cross(h.Along)
		n := s.Frame.N()
		chord := min(n.Sub(normal).Len(), n.Add(normal).Len())
		gap = math.Abs(h.Center.Sub(s.Frame.Origin()).Dot(n)) + chord*reach
		size = h.Center.Sub(s.Frame.Origin()).Len()
	case surfacegeom.Cone:
		if s.Axis != cone.Axis || s.HalfAngle != cone.HalfAngle {
			return 0, 0, false
		}
		written, okWritten := meridianOf(s)
		radius, okRadius := millimetres(s.Radius)
		held, okHeld := meridianOf(cone)
		if !okWritten || !okRadius || !okHeld {
			return 0, 0, false
		}
		// The written cone is the held one moved by how far its origin's circle lies off it.
		z, off, _ := held.split(s.Origin)
		gap = off + held.off(z, radius)
		size = h.Center.Sub(s.Origin).Len() + s.Origin.Sub(cone.Origin).Len() + written.reach + held.reach
	default:
		return 0, 0, false
	}
	return gap + max(h.Off(a), h.Off(b)), (size + reach) * h.Stretch(), true
}

// offCircle bounds the distance of p from a circle.
func offCircle(p, centre, axis r3.Vec, r float64) float64 {
	_, rho, _ := meridian{origin: centre, axis: axis}.split(p)
	return math.Abs(p.Sub(centre).Dot(axis)) + math.Abs(rho-r)
}

// ellipse bounds an ellipse on a plane or round a cylinder. Seen along the cylinder's axis its two half axes must be two
// radii at right angles; what they lack of that is how far its points leave the cylinder.
func (m meridian) ellipse(s surfacegeom.Surface, e surfacegeom.Ellipse3, a, b r3.Vec) (gap, size float64, ok bool) {
	major, okMajor := millimetres(e.SemiMajor)
	minor, okMinor := millimetres(e.SemiMinor)
	if !okMajor || !okMinor || !(major > 0) || !(minor > 0) {
		return 0, 0, false
	}
	z, off, _ := m.split(e.Center)
	half := e.Axis.Cross(e.Major)
	size = e.Center.Sub(m.origin).Len() + major + minor
	switch s := s.(type) {
	case surfacegeom.Plane:
		gap = math.Abs(z) + major*math.Abs(e.Major.Dot(m.axis)) + minor*math.Abs(half.Dot(m.axis))
	case surfacegeom.Cylinder:
		radius, okRadius := millimetres(s.Radius)
		if !okRadius || !(radius > 0) {
			return 0, 0, false
		}
		u := e.Major.Sub(m.axis.Scale(e.Major.Dot(m.axis))).Scale(major)
		v := half.Sub(m.axis.Scale(half.Dot(m.axis))).Scale(minor)
		gap = off + math.Abs(u.Len()-radius) + math.Abs(v.Len()-radius) + math.Abs(u.Dot(v))/radius
	default:
		return 0, 0, false
	}
	worst := 0.0
	for _, p := range [...]r3.Vec{a, b} {
		v := p.Sub(e.Center)
		x, y := v.Dot(e.Major)/major, v.Dot(half)/minor
		length := math.Hypot(x, y)
		if !(length > 0) {
			return 0, 0, false
		}
		on := e.Major.Scale(major * x / length).Add(half.Scale(minor * y / length))
		worst = max(worst, v.Sub(on).Len())
	}
	return gap + worst, size, true
}
