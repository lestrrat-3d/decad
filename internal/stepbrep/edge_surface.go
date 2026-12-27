package stepbrep

import (
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/stepread"
	"github.com/lestrrat-3d/r3"
)

// This file answers one question for a face on a round surface: does the whole of each of its edges lie on the surface
// the face states. Such a face is read from its edges' vertex points and circles, so a file whose edges leave its surface
// would be read as another solid. Every reader of a round face asks it: before it reads a cone wall that ends in its tip,
// which is read from those edges alone, and once it has read any other face, so that a face it refuses for another reason
// keeps that refusal.

// roundSurface is a cylinder, cone, sphere or torus as a face states it. radius is the cylinder's or the sphere's, a
// cone's at origin, or a torus's major one; minor is a torus's tube; sin and cos are a cone's semi-angle.
type roundSurface struct {
	id           int
	name         string
	origin, axis r3.Vec
	radius       float64
	minor        float64
	sin, cos     float64
}

// about splits p into its distance from the axis and its height along it.
func (s roundSurface) about(p r3.Vec) (float64, float64) {
	d := p.Sub(s.origin)
	h := d.Dot(s.axis)
	return d.Sub(s.axis.Scale(h)).Len(), h
}

// off is the signed distance of p from the surface, positive outside it. A cone is the apex side of
// radius + h·tan(semi-angle) about the axis, h the height above origin.
func (s roundSurface) off(p r3.Vec) float64 {
	rho, h := s.about(p)
	switch s.name {
	case "CYLINDRICAL_SURFACE":
		return rho - s.radius
	case "CONICAL_SURFACE":
		return (rho-s.radius)*s.cos - h*s.sin
	case "SPHERICAL_SURFACE":
		return p.Sub(s.origin).Len() - s.radius
	}
	return math.Hypot(rho-s.radius, h) - s.minor
}

// slack is the largest distance from a surface or curve placed at origin that a point p is taken to lie on it: 1e-6 mm,
// and the rounding of the two places subtracted, which alone grows with the distance from the model's origin.
func slack(origin, p r3.Vec) float64 {
	return 1e-6 + 0x1p-48*(origin.Len()+p.Len())
}

// roundSurface reads the surface entity s. A record that states no surface of its kind wraps decaderr.ErrUnsupported. ok
// is false for a cone in a file that assigns no one plane angle unit, so that its semi-angle cannot be read.
func (r *reader) roundSurface(s stepread.Entity) (roundSurface, bool, error) {
	refuse := func() (roundSurface, bool, error) {
		return roundSurface{}, false, fmt.Errorf("%w: #%d does not state a %s", decaderr.ErrUnsupported, s.ID, s.Name)
	}
	if len(s.Params) < 3 {
		return refuse()
	}
	f, err := r.placement(s.Params[1])
	if err != nil {
		return roundSurface{}, false, err
	}
	first, ok := s.Params[2].(stepread.Number)
	if !ok || !(first >= 0) {
		return refuse()
	}
	out := roundSurface{id: s.ID, name: s.Name, origin: f.o, axis: f.z, radius: float64(first) * r.scale}
	if s.Name != "CONICAL_SURFACE" && s.Name != "TOROIDAL_SURFACE" {
		return out, true, nil
	}
	if len(s.Params) < 4 {
		return refuse()
	}
	second, ok := s.Params[3].(stepread.Number)
	if !ok {
		return refuse()
	}
	if s.Name == "TOROIDAL_SURFACE" {
		if !(second > 0) {
			return refuse()
		}
		out.minor = float64(second) * r.scale
		return out, true, nil
	}
	if r.angleUnit == 0 {
		unit, err := planeAngleUnit(r.m)
		if err != nil {
			return roundSurface{}, false, nil //nolint:nilerr // The caller decides whether a cone needs its angle.
		}
		r.angleUnit = unit
	}
	half := float64(second) * r.angleUnit
	if !(half > 0 && half < math.Pi/2) {
		return refuse()
	}
	out.sin, out.cos = math.Sincos(half)
	return out, true, nil
}

// holds refuses the first of points that does not lie on s.
func (s roundSurface) holds(points ...r3.Vec) error {
	for _, p := range points {
		if off := math.Abs(s.off(p)); !(off <= slack(s.origin, p)) {
			return s.refuse(off)
		}
	}
	return nil
}

func (s roundSurface) refuse(off float64) error {
	return fmt.Errorf("%w: a boundary lies up to %g mm off #%d", decaderr.ErrUnsupported, off, s.id)
}

// segment refuses a straight segment that is not shown to lie on s all along. Off a cylinder, cone or sphere, off is
// convex along a segment, so it is nowhere above its larger end value, and nowhere below twice its middle value less that
// end value. Off a torus it changes no faster than the point moves.
func (s roundSurface) segment(a, b r3.Vec) error {
	middle := a.Add(b.Sub(a).Scale(0.5))
	high := max(s.off(a), s.off(b))
	low := min(s.off(middle), 2*s.off(middle)-high)
	reach := max(high, -low)
	if s.name == "TOROIDAL_SURFACE" {
		reach = max(math.Abs(s.off(a)), math.Abs(s.off(b))) + b.Sub(a).Len()/2
	}
	if !(reach <= slack(s.origin, middle)) {
		return s.refuse(reach)
	}
	return s.holds(a, b)
}

// circle refuses a circle that is not shown to lie on s all the way round.
//
// A sphere is met exactly: the circle's points are between hypot(radius − p, q) and hypot(radius + p, q) from the
// sphere's centre, q and p the parts of the circle's centre along its own normal and across it. For the others, the
// circle's points differ from a ring square to the axis and centred on it, at the circle's centre's height, by at most
// that centre's distance from the axis and radius·(1 − cos tilt) across the axis, and by radius·sin tilt along it. A
// torus also holds the circles of its tube, so a circle is held to the nearest of those too: by its centre's distance
// from the tube's centre ring, the two radii's difference, and the turn between the two planes.
func (s roundSurface) circle(c circleGeom) error {
	away, h := s.about(c.f.o)
	sinTilt, cosTilt := c.f.z.Cross(s.axis).Len(), math.Abs(c.f.z.Dot(s.axis))
	across := away + c.radius*sinTilt*sinTilt/(1+cosTilt)
	var reach float64
	switch s.name {
	case "CYLINDRICAL_SURFACE":
		reach = math.Abs(c.radius-s.radius) + across
	case "CONICAL_SURFACE":
		reach = (math.Abs(c.radius-s.radius-h*s.sin/s.cos)+across)*s.cos + c.radius*sinTilt*s.sin
	case "SPHERICAL_SURFACE":
		d := c.f.o.Sub(s.origin)
		q := d.Dot(c.f.z)
		p := d.Sub(c.f.z.Scale(q)).Len()
		reach = max(math.Abs(math.Hypot(c.radius+p, q)-s.radius), math.Abs(math.Hypot(c.radius-p, q)-s.radius))
	default:
		reach = math.Abs(math.Hypot(c.radius-s.radius, h)-s.minor) + math.Hypot(across, c.radius*sinTilt)
		radial := c.f.o.Sub(s.origin).Sub(s.axis.Scale(h))
		if tangent, ok := s.axis.Cross(radial).Normalize(); ok {
			sin, cos := c.f.z.Cross(tangent).Len(), math.Abs(c.f.z.Dot(tangent))
			tube := math.Hypot(away-s.radius, h) + math.Abs(c.radius-s.minor) + c.radius*sin*math.Sqrt(2/(1+cos))
			reach = min(reach, tube)
		}
	}
	if !(reach <= slack(s.origin, c.f.o)+0x1p-48*c.radius) {
		return s.refuse(reach)
	}
	return nil
}

// edgeOnSurface refuses an EDGE_CURVE unless both its vertices lie on the LINE or CIRCLE it names and that curve's part
// between them lies on s: the segment for a line, and the whole circle for a circle.
func (r *reader) edgeOnSurface(s roundSurface, edge stepread.Entity) error {
	walked, err := r.edgeEnds(edge)
	if err != nil {
		return err
	}
	a, b := walked.points[0], walked.points[1]
	if err := s.holds(a, b); err != nil {
		return err
	}
	var origin r3.Vec
	var away func(r3.Vec) float64
	if c := walked.circle; c != nil {
		if err := s.circle(*c); err != nil {
			return err
		}
		origin = c.f.o
		away = func(p r3.Vec) float64 {
			d := p.Sub(c.f.o)
			h := d.Dot(c.f.z)
			return math.Hypot(d.Sub(c.f.z.Scale(h)).Len()-c.radius, h)
		}
	} else {
		if err := s.segment(a, b); err != nil {
			return err
		}
		curve, err := edgeCurve(r.m, edge.Params[3])
		if err != nil {
			return err
		}
		var along r3.Vec
		if origin, along, err = r.line(curve); err != nil {
			return err
		}
		away = func(p r3.Vec) float64 {
			d := p.Sub(origin)
			return d.Sub(along.Scale(d.Dot(along))).Len()
		}
	}
	for _, p := range []r3.Vec{a, b} {
		if off := away(p); !(off <= slack(origin, p)) {
			return fmt.Errorf("%w: a vertex of edge #%d lies %g mm off its curve", decaderr.ErrUnsupported, edge.ID, off)
		}
	}
	return nil
}

// line reads a LINE's point, in millimetres, and unit direction.
func (r *reader) line(curve stepread.Entity) (r3.Vec, r3.Vec, error) {
	refuse := fmt.Errorf("%w: #%d does not state a line", decaderr.ErrUnsupported, curve.ID)
	if len(curve.Params) < 3 {
		return r3.Vec{}, r3.Vec{}, refuse
	}
	p, err := r.point(curve.Params[1])
	if err != nil {
		return r3.Vec{}, r3.Vec{}, err
	}
	vector, err := r.entity(curve.Params[2], "vector")
	if err != nil {
		return r3.Vec{}, r3.Vec{}, err
	}
	if vector.Name != "VECTOR" || len(vector.Params) < 2 {
		return r3.Vec{}, r3.Vec{}, refuse
	}
	direction, err := r.entity(vector.Params[1], "direction")
	if err != nil {
		return r3.Vec{}, r3.Vec{}, err
	}
	if direction.Name != "DIRECTION" || len(direction.Params) < 2 {
		return r3.Vec{}, r3.Vec{}, refuse
	}
	d, err := r.coords(direction.Params[1], direction.ID, 1)
	if err != nil {
		return r3.Vec{}, r3.Vec{}, err
	}
	along, ok := d.Normalize()
	if !ok {
		return r3.Vec{}, r3.Vec{}, refuse
	}
	return p, along, nil
}

// boundsOnSurface asks edgeOnSurface of every edge of the face f, whose surface is surface, and holds the points of a
// POLY_LOOP or VERTEX_LOOP to the surface. fan says that f is a cone wall read from its boundary alone: the segments of a
// POLY_LOOP are then held to the surface too, and the cone's semi-angle must be read. Where it cannot be read, another
// face keeps the reading it has.
func (r *reader) boundsOnSurface(f, surface stepread.Entity, fan bool) error {
	s, ok, err := r.roundSurface(surface)
	if err != nil {
		return err
	}
	if !ok {
		if !fan {
			return nil
		}
		_, err := planeAngleUnit(r.m)
		return err
	}
	bounds, _ := f.Params[1].(stepread.List)
	for _, bv := range bounds {
		loop, err := r.boundLoop(bv)
		if err != nil {
			return err
		}
		switch loop.Name {
		case entityVertexLoop:
			p, err := r.vertexLoopPoint(loop)
			if err != nil {
				return err
			}
			if err := s.holds(p); err != nil {
				return err
			}
		case entityPolyLoop:
			refs, _ := loop.Params[1].(stepread.List)
			points := make([]r3.Vec, len(refs))
			for i, pv := range refs {
				if points[i], err = r.point(pv); err != nil {
					return err
				}
			}
			if !fan {
				if err := s.holds(points...); err != nil {
					return err
				}
				continue
			}
			for i, p := range points {
				if err := s.segment(p, points[(i+1)%len(points)]); err != nil {
					return err
				}
			}
		default:
			if len(loop.Params) < 2 {
				return fmt.Errorf("%w: #%d has no edges", ErrMalformed, loop.ID)
			}
			refs, _ := loop.Params[1].(stepread.List)
			for _, ev := range refs {
				oe, err := r.entity(ev, "oriented edge")
				if err != nil {
					return err
				}
				if len(oe.Params) < 5 {
					return fmt.Errorf("%w: #%d is not an ORIENTED_EDGE", ErrMalformed, oe.ID)
				}
				edge, err := r.entity(oe.Params[3], "edge")
				if err != nil {
					return err
				}
				if err := r.edgeOnSurface(s, edge); err != nil {
					return err
				}
			}
		}
	}
	return nil
}
