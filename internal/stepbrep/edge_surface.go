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

// statedCone is a cone as a face states it: away is the distance of a point from it.
type statedCone struct {
	id     int
	origin r3.Vec
	away   func(r3.Vec) float64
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
	base, slope, lean := float64(radius)*r.scale, math.Tan(half), math.Cos(half)
	return statedCone{id: s.ID, origin: f.o, away: func(p r3.Vec) float64 {
		d := p.Sub(f.o)
		h := d.Dot(f.z)
		return math.Abs(d.Sub(f.z.Scale(h)).Len()-base-h*slope) * lean
	}}, nil
}

// holds refuses the first of points that does not lie on s.
func (s statedCone) holds(points ...r3.Vec) error {
	for _, p := range points {
		if off := s.away(p); !(off <= slack(s.origin, p)) {
			return fmt.Errorf("%w: a boundary point lies %g mm off #%d", decaderr.ErrUnsupported, off, s.id)
		}
	}
	return nil
}

// segment refuses a straight segment that does not lie on s. A line meets a cone in two points unless it lies on it, so
// three points decide.
func (s statedCone) segment(a, b r3.Vec) error {
	return s.holds(a, a.Add(b.Sub(a).Scale(0.5)), b)
}

// edgeOnSurface refuses an EDGE_CURVE unless both its vertices lie on the LINE or CIRCLE it names and that curve's part
// between them lies on s: the segment for a line, and the whole circle for a circle. Eight points of a circle decide,
// as a circle meets a cone in four points at most unless it lies on it.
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
		for k := range 8 {
			sin, cos := math.Sincos(float64(k) * math.Pi / 4)
			if err := s.holds(c.f.o.Add(c.f.x.Scale(c.radius * cos)).Add(c.f.y.Scale(c.radius * sin))); err != nil {
				return err
			}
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
