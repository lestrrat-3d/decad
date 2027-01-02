package stepbrep

import (
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/conesection"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/stepread"
	"github.com/lestrrat-3d/r3"
)

// This file answers one question for a face on a cylinder, cone, sphere or torus: does the whole of each of its edges
// lie on the surface the face states. The areas and triangles of such a face are read from its edges' vertex points and
// circles, so a file whose edges leave its surface would be read as another solid. Each reader asks it once per face,
// after its own checks accept the face, and before it keeps what it read.

// statedSurface is a surface as a face states it. A cylinder or cone is the apex side of base + h·tan(half) about the
// axis, h the height above origin, a cylinder having sin 0 and cos 1. A sphere has radius base about origin. A torus
// has major radius base and tube radius minor about the axis.
type statedSurface struct {
	id           int
	name         string
	origin, axis r3.Vec
	base, minor  float64
	sin, cos     float64
}

// about splits p into its distance from the axis and its height along it.
func (s statedSurface) about(p r3.Vec) (float64, float64) {
	d := p.Sub(s.origin)
	h := d.Dot(s.axis)
	return d.Sub(s.axis.Scale(h)).Len(), h
}

// off is the signed distance of p from the surface, positive outside it.
func (s statedSurface) off(p r3.Vec) float64 {
	switch s.name {
	case entitySphericalSurface:
		return p.Sub(s.origin).Len() - s.base
	case entityToroidalSurface:
		rho, h := s.about(p)
		return math.Hypot(rho-s.base, h) - s.minor
	}
	rho, h := s.about(p)
	return (rho-s.base)*s.cos - h*s.sin
}

// near reports whether a distance from p, computed as off with an error of at most err, is certainly within 1e-6 mm and
// the rounding of p's own coordinates. The reference point the distance was taken from, which a file may place anywhere
// along a line or an axis, only adds to err and so never widens what is accepted.
func near(off, err float64, p r3.Vec) bool {
	// The allowance is never under 1e-6 mm, so p's length is taken only past that.
	return off+err <= 1e-6 || off+err <= 1e-6+0x1p-48*p.Len()
}

// rounding bounds the error of a distance computed from coordinate differences and lengths that together reach size.
func rounding(size float64) float64 { return 0x1p-49 * size }

// reach is a cheap upper bound of v's length.
func reach(v r3.Vec) float64 { return math.Abs(v.X) + math.Abs(v.Y) + math.Abs(v.Z) }

// statedSurface reads the surface entity e. A record that states no surface of its kind wraps decaderr.ErrUnsupported,
// as does a cone in a file whose contexts assign no plane angle unit.
func (r *reader) statedSurface(e stepread.Entity) (statedSurface, error) {
	refuse := func() error {
		return fmt.Errorf("%w: #%d does not state a %s", decaderr.ErrUnsupported, e.ID, e.Name)
	}
	want := 3
	if e.Name == entityConicalSurface || e.Name == entityToroidalSurface {
		want = 4
	}
	if len(e.Params) < want {
		return statedSurface{}, refuse()
	}
	f, err := r.placement(e.Params[1])
	if err != nil {
		return statedSurface{}, err
	}
	radius, ok := e.Params[2].(stepread.Number)
	if !ok || !(radius >= 0) {
		return statedSurface{}, refuse()
	}
	s := statedSurface{id: e.ID, name: e.Name, origin: f.o, axis: f.z, base: float64(radius) * r.scale, cos: 1}
	switch e.Name {
	case entityCylindricalSurface, entitySphericalSurface:
		return s, nil
	case entityConicalSurface:
		angle, ok := e.Params[3].(stepread.Number)
		if r.angleUnit == 0 {
			if r.angleUnit, err = planeAngleUnit(r.m); err != nil {
				return statedSurface{}, err
			}
		}
		half := float64(angle) * r.angleUnit
		if !ok || !(half > 0 && half < math.Pi/2) {
			return statedSurface{}, refuse()
		}
		s.sin, s.cos = math.Sincos(half)
		return s, nil
	case entityToroidalSurface:
		minor, ok := e.Params[3].(stepread.Number)
		if !ok || !(minor > 0) {
			return statedSurface{}, refuse()
		}
		s.minor = float64(minor) * r.scale
		return s, nil
	}
	return statedSurface{}, refuse()
}

// rounding bounds the error of off at p.
func (s statedSurface) rounding(p r3.Vec) float64 {
	return rounding(reach(p.Sub(s.origin)) + s.base + s.minor)
}

// holds refuses the first of points that is not shown to lie on s. A point is itself in error by at most err.
func (s statedSurface) holds(err float64, points ...r3.Vec) error {
	for _, p := range points {
		off, slip := math.Abs(s.off(p)), err+s.rounding(p)
		if !near(off, slip, p) {
			return s.refuse(off + slip)
		}
	}
	return nil
}

func (s statedSurface) refuse(off float64) error {
	return fmt.Errorf("%w: a boundary lies up to %g mm off #%d", decaderr.ErrUnsupported, off, s.id)
}

// segment refuses a straight segment that is not shown to lie on s all along. A torus holds none. For the other
// surfaces off is convex along a segment, so it is nowhere above its larger end value, and nowhere below twice its
// middle value less that end value. The ends are themselves in error by at most err.
func (s statedSurface) segment(a, b r3.Vec, err float64) error {
	if s.name == entityToroidalSurface {
		return fmt.Errorf("%w: a straight boundary does not lie on torus #%d", decaderr.ErrUnsupported, s.id)
	}
	middle := a.Add(b.Sub(a).Scale(0.5))
	high := max(s.off(a), s.off(b))
	low := min(s.off(middle), 2*s.off(middle)-high)
	// low takes three readings of off, so its error is three times one reading's.
	worst, slip := max(high, -low), 3*(err+max(s.rounding(a), s.rounding(b)))
	if !near(worst, slip, middle) {
		return s.refuse(worst + slip)
	}
	return s.holds(err, a, b)
}

// circle refuses a circle that is not shown to lie on s all the way round. A circle that lies on a torus and is neither
// a parallel nor a meridian of it is refused too.
func (s statedSurface) circle(c circleGeom) error {
	var off float64
	switch s.name {
	case entitySphericalSurface:
		// The squared distance from the sphere's centre swings 2·radius·in either way about q, in the length of the
		// centres' offset within the circle's plane.
		d := c.f.o.Sub(s.origin)
		in := d.Sub(c.f.z.Scale(d.Dot(c.f.z))).Len()
		q := d.Dot(d) + c.radius*c.radius
		off = max(math.Sqrt(q+2*c.radius*in)-s.base, s.base-math.Sqrt(max(q-2*c.radius*in, 0)))
	case entityToroidalSurface:
		off = min(s.parallelReach(c), s.meridianReach(c))
	default:
		// About the circle's centre, its points differ from a ring square to the axis and centred on it by at most the
		// centre's distance from the axis and radius·(1 − cos tilt) across it, and by radius·sin tilt along it.
		away, h := s.about(c.f.o)
		sinTilt, cosTilt := c.f.z.Cross(s.axis).Len(), math.Abs(c.f.z.Dot(s.axis))
		across := away + c.radius*sinTilt*sinTilt/(1+cosTilt)
		off = (math.Abs(c.radius-s.base-h*s.sin/s.cos)+across)*s.cos + c.radius*sinTilt*s.sin
	}
	// The circle's points have the size of its centre and its radius together.
	err := rounding(reach(c.f.o.Sub(s.origin)) + c.radius + s.base + s.minor)
	if !(off+err <= 1e-6 || off+err <= 1e-6+0x1p-48*(c.f.o.Len()+c.radius)) {
		return s.refuse(off + err)
	}
	return nil
}

// parallelReach bounds how far c lies from the torus s when it is read as a parallel. The distance from a torus
// changes no faster than the distance from the axis and the height do.
func (s statedSurface) parallelReach(c circleGeom) float64 {
	away, h := s.about(c.f.o)
	sinTilt, cosTilt := c.f.z.Cross(s.axis).Len(), math.Abs(c.f.z.Dot(s.axis))
	across := away + c.radius*sinTilt*sinTilt/(1+cosTilt)
	return math.Abs(math.Hypot(c.radius-s.base, h)-s.minor) + math.Hypot(across, c.radius*sinTilt)
}

// meridianReach bounds how far c lies from the meridian of the torus s on the side of c's centre: the centres' distance,
// the radii's difference, and the radius times the difference of the unit normals. A centre on the axis names no
// meridian.
func (s statedSurface) meridianReach(c circleGeom) float64 {
	d := c.f.o.Sub(s.origin)
	radial, ok := d.Sub(s.axis.Scale(d.Dot(s.axis))).Normalize()
	if !ok {
		return math.Inf(1)
	}
	normal := radial.Cross(s.axis)
	tilt := min(c.f.z.Sub(normal).Len(), c.f.z.Add(normal).Len())
	return d.Sub(radial.Scale(s.base)).Len() + math.Abs(c.radius-s.minor) + c.radius*tilt
}

// edgeOnSurface refuses an EDGE_CURVE unless both its vertices lie on the LINE, CIRCLE or HYPERBOLA it names and that curve's part
// between them lies on s: the segment for a line, and the whole circle for a circle.
func (r *reader) edgeOnSurface(s statedSurface, edge stepread.Entity) error {
	a, b, circle, hyperbola, err := r.edgeShape(edge)
	if err != nil {
		return err
	}
	if err := s.holds(0, a, b); err != nil {
		return err
	}
	var origin r3.Vec
	var radius float64
	var away func(r3.Vec) float64
	if h := hyperbola; h != nil {
		if err := s.hyperbola(*h, a, b); err != nil {
			return err
		}
		origin, radius = h.Center, h.Semi*h.Stretch()
		away = h.Off
	} else if c := circle; c != nil {
		if err := s.circle(*c); err != nil {
			return err
		}
		origin, radius = c.f.o, c.radius
		away = func(p r3.Vec) float64 {
			d := p.Sub(c.f.o)
			h := d.Dot(c.f.z)
			return math.Hypot(d.Sub(c.f.z.Scale(h)).Len()-c.radius, h)
		}
	} else {
		if err := s.segment(a, b, 0); err != nil {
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
		// across is p's offset from the line, at right angles to it.
		across := func(p r3.Vec) r3.Vec {
			d := p.Sub(origin)
			return d.Sub(along.Scale(d.Dot(along)))
		}
		// The named LINE is held to s between the vertices itself: a vertex's distance from s and from the line would
		// otherwise add up.
		onA, onB := a.Sub(across(a)), b.Sub(across(b))
		if err := s.segment(onA, onB, rounding(max(reach(a.Sub(origin)), reach(b.Sub(origin))))); err != nil {
			return err
		}
		away = func(p r3.Vec) float64 { return across(p).Len() }
	}
	for _, p := range []r3.Vec{a, b} {
		off, slip := away(p), rounding(reach(p.Sub(origin))+radius)
		if !near(off, slip, p) {
			return fmt.Errorf("%w: a vertex of edge #%d lies up to %g mm off its curve", decaderr.ErrUnsupported, edge.ID, off+slip)
		}
	}
	return nil
}

// edgeShape is an EDGE_CURVE's vertex points and, on a circle or a hyperbola, that curve. It takes them from the face's reader where
// that has read the edge, and reads them otherwise.
func (r *reader) edgeShape(edge stepread.Entity) (r3.Vec, r3.Vec, *circleGeom, *conesection.Hyperbola, error) {
	if s, ok := r.samples[edge.ID]; ok {
		return s.points[0], s.points[len(s.points)-1], s.circle, s.hyperbola, nil
	}
	walked, err := r.edgeEnds(edge)
	if err != nil {
		return r3.Vec{}, r3.Vec{}, nil, nil, err
	}
	return walked.points[0], walked.points[1], walked.circle, walked.hyperbola, nil
}

// line reads a LINE's point, in millimetres, and unit direction.
func (r *reader) line(curve stepread.Entity) (r3.Vec, r3.Vec, error) {
	refuse := func() error {
		return fmt.Errorf("%w: #%d does not state a line", decaderr.ErrUnsupported, curve.ID)
	}
	if len(curve.Params) < 3 {
		return r3.Vec{}, r3.Vec{}, refuse()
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
		return r3.Vec{}, r3.Vec{}, refuse()
	}
	direction, err := r.entity(vector.Params[1], "direction")
	if err != nil {
		return r3.Vec{}, r3.Vec{}, err
	}
	if direction.Name != entityDirection || len(direction.Params) < 2 {
		return r3.Vec{}, r3.Vec{}, refuse()
	}
	d, err := r.coords(direction.Params[1], direction.ID, 1)
	if err != nil {
		return r3.Vec{}, r3.Vec{}, err
	}
	along, ok := d.Normalize()
	if !ok {
		return r3.Vec{}, r3.Vec{}, refuse()
	}
	return p, along, nil
}

// boundsOnSurface asks edgeOnSurface of every edge of the face f, whose surface is surface. The points of a POLY_LOOP
// and the segments between them, and the point of a VERTEX_LOOP, are held to the same.
func (r *reader) boundsOnSurface(f, surface stepread.Entity) error {
	s, err := r.statedSurface(surface)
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
		case entityVertexLoop:
			p, err := r.vertexLoopPoint(loop)
			if err != nil {
				return err
			}
			if err := s.holds(0, p); err != nil {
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
			for i, p := range points {
				if err := s.segment(p, points[(i+1)%len(points)], 0); err != nil {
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
