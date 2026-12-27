package stepbrep

import (
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/stepread"
	"github.com/lestrrat-3d/r3"
)

// This file answers one question for a cone wall that ends in its tip: does the whole of each of its edges lie on the
// cone the face states. Such a wall is read from its edges' vertex points and circle alone, so a file whose edges leave
// its surface would be read as another solid.

// statedCone is a cone as a face states it: the apex side of base + h·tan(half) about the axis, h the height above
// origin.
type statedCone struct {
	id           int
	origin, axis r3.Vec
	base         float64
	sin, cos     float64
}

// about splits p into its distance from the axis and its height along it.
func (s statedCone) about(p r3.Vec) (float64, float64) {
	d := p.Sub(s.origin)
	h := d.Dot(s.axis)
	return d.Sub(s.axis.Scale(h)).Len(), h
}

// off is the signed distance of p from the cone, positive outside it.
func (s statedCone) off(p r3.Vec) float64 {
	rho, h := s.about(p)
	return (rho-s.base)*s.cos - h*s.sin
}

// slack is the largest distance from a surface or curve placed at origin that a point p is taken to lie on it: 1e-6 mm,
// and the rounding of the two places subtracted, which alone grows with the distance from the model's origin.
func slack(origin, p r3.Vec) float64 {
	return 1e-6 + 0x1p-48*(origin.Len()+p.Len())
}

// statedCone reads the CONICAL_SURFACE entity s: its radius at the placement's origin and its semi-angle. A record that
// states no cone wraps decaderr.ErrUnsupported.
func (r *reader) statedCone(s stepread.Entity) (statedCone, error) {
	refuse := fmt.Errorf("%w: #%d does not state a cone", decaderr.ErrUnsupported, s.ID)
	if len(s.Params) < 4 {
		return statedCone{}, refuse
	}
	f, err := r.placement(s.Params[1])
	if err != nil {
		return statedCone{}, err
	}
	radius, okRadius := s.Params[2].(stepread.Number)
	angle, okAngle := s.Params[3].(stepread.Number)
	if r.angleUnit == 0 {
		if r.angleUnit, err = planeAngleUnit(r.m); err != nil {
			return statedCone{}, err
		}
	}
	half := float64(angle) * r.angleUnit
	if !okRadius || !okAngle || !(radius >= 0) || !(half > 0 && half < math.Pi/2) {
		return statedCone{}, refuse
	}
	sin, cos := math.Sincos(half)
	return statedCone{id: s.ID, origin: f.o, axis: f.z, base: float64(radius) * r.scale, sin: sin, cos: cos}, nil
}

// holds refuses the first of points that does not lie on s.
func (s statedCone) holds(points ...r3.Vec) error {
	for _, p := range points {
		if off := math.Abs(s.off(p)); !(off <= slack(s.origin, p)) {
			return s.refuse(off)
		}
	}
	return nil
}

func (s statedCone) refuse(off float64) error {
	return fmt.Errorf("%w: a boundary lies up to %g mm off #%d", decaderr.ErrUnsupported, off, s.id)
}

// segment refuses a straight segment that is not shown to lie on s all along. off is convex along a segment, so it is
// nowhere above its larger end value, and nowhere below twice its middle value less that end value.
func (s statedCone) segment(a, b r3.Vec) error {
	middle := a.Add(b.Sub(a).Scale(0.5))
	high := max(s.off(a), s.off(b))
	low := min(s.off(middle), 2*s.off(middle)-high)
	if reach := max(high, -low); !(reach <= slack(s.origin, middle)) {
		return s.refuse(reach)
	}
	return s.holds(a, b)
}

// circle refuses a circle that is not shown to lie on s all the way round. About the circle's centre, its points differ
// from a ring square to the cone's axis and centred on it by at most the centre's distance from the axis and
// radius·(1 − cos tilt) across it, and by radius·sin tilt along it.
func (s statedCone) circle(c circleGeom) error {
	away, h := s.about(c.f.o)
	sinTilt, cosTilt := c.f.z.Cross(s.axis).Len(), math.Abs(c.f.z.Dot(s.axis))
	across := away + c.radius*sinTilt*sinTilt/(1+cosTilt)
	reach := (math.Abs(c.radius-s.base-h*s.sin/s.cos)+across)*s.cos + c.radius*sinTilt*s.sin
	if !(reach <= slack(s.origin, c.f.o)+0x1p-48*c.radius) {
		return s.refuse(reach)
	}
	return nil
}

// edgeOnSurface refuses an EDGE_CURVE unless both its vertices lie on the LINE or CIRCLE it names and that curve's part
// between them lies on s: the segment for a line, and the whole circle for a circle.
func (r *reader) edgeOnSurface(s statedCone, edge stepread.Entity) error {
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

// boundsOnSurface asks edgeOnSurface of every edge of the cone face f, whose surface is surface. The points of a
// POLY_LOOP and the segments between them are held to the same.
func (r *reader) boundsOnSurface(f, surface stepread.Entity) error {
	s, err := r.statedCone(surface)
	if err != nil {
		return err
	}
	bounds, _ := f.Params[1].(stepread.List)
	for _, bv := range bounds {
		loop, err := r.boundLoop(bv)
		if err != nil {
			return err
		}
		switch loop.Name {
		case entityPolyLoop:
			refs, _ := loop.Params[1].(stepread.List)
			points := make([]r3.Vec, len(refs))
			for i, pv := range refs {
				if points[i], err = r.point(pv); err != nil {
					return err
				}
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
