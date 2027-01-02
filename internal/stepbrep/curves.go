package stepbrep

import (
	"fmt"
	"math"
	"slices"
	"strings"

	"github.com/lestrrat-3d/decad/internal/conesection"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/stepread"
	"github.com/lestrrat-3d/r3"
)

// DefaultChord is how far, in millimetres, a circular edge may lie from the
// polygon that stands for it when the caller names no chord. An arc of radius R
// is cut into steps of at most 2·acos(1 − chord/R) radians, a function of the
// radius alone, so two edges of one radius and sweep take the same number of
// steps.
const DefaultChord = 0.01

// frame is a right-handed frame of a placement: origin and the unit axes.
type frame struct {
	o, x, y, z r3.Vec
}

// placement reads an AXIS2_PLACEMENT_3D into a frame, the origin in millimetres.
func (r *reader) placement(v stepread.Value) (frame, error) {
	e, err := r.entity(v, "placement")
	if err != nil {
		return frame{}, err
	}
	if e.Name != "AXIS2_PLACEMENT_3D" || len(e.Params) < 4 {
		return frame{}, fmt.Errorf("%w: #%d is not an AXIS2_PLACEMENT_3D", ErrMalformed, e.ID)
	}
	o, err := r.point(e.Params[1])
	if err != nil {
		return frame{}, err
	}
	direction := func(v stepread.Value, fallback r3.Vec) (r3.Vec, error) {
		if _, none := v.(stepread.Null); none {
			return fallback, nil
		}
		d, err := r.entity(v, "direction")
		if err != nil {
			return r3.Vec{}, err
		}
		if d.Name != entityDirection || len(d.Params) < 2 {
			return r3.Vec{}, fmt.Errorf("%w: #%d is not a DIRECTION", ErrMalformed, d.ID)
		}
		return r.coords(d.Params[1], d.ID, 1)
	}
	axis, err := direction(e.Params[2], r3.Vec{Z: 1})
	if err != nil {
		return frame{}, err
	}
	z, ok := axis.Normalize()
	if !ok {
		return frame{}, fmt.Errorf("%w: a placement has a zero axis", ErrMalformed)
	}
	seed, err := direction(e.Params[3], r3.Vec{})
	if err != nil {
		return frame{}, err
	}
	// The reference direction is made square to the axis, and falls back to a
	// perpendicular of it when it is missing or parallel.
	x, ok := seed.Sub(z.Scale(seed.Dot(z))).Normalize()
	if !ok {
		if x, ok = perpendicular(z); !ok {
			return frame{}, fmt.Errorf("%w: a placement has no reference direction", ErrMalformed)
		}
	}
	return frame{o: o, x: x, y: z.Cross(x), z: z}, nil
}

// angle is the angle of p about the frame's axis, from its x axis.
func (f frame) angle(p r3.Vec) float64 {
	d := p.Sub(f.o)
	return math.Atan2(d.Dot(f.y), d.Dot(f.x))
}

// angularStep is the widest angle, in radians, a chord of at most chord mm may
// span on a circle of the given radius: 2·acos(1 − chord/radius), and a half turn
// when the chord reaches the radius.
func angularStep(chord, radius float64) float64 {
	if chord >= radius {
		return math.Pi
	}
	return 2 * math.Acos(1-chord/radius)
}

// circleGeom is the circle an edge runs along: its frame and radius in mm.
type circleGeom struct {
	f      frame
	radius float64
}

// edgeCurve is the 3D curve an EDGE_CURVE's edge_geometry names. A SURFACE_CURVE or SEAM_CURVE stands for its curve_3d;
// its structure and references are checked, but the pcurves' 2D geometry is not read.
func edgeCurve(m *stepread.Model, v stepread.Value) (stepread.Entity, error) {
	curve, err := definedEntity(m, v, "curve")
	if err != nil || (curve.Name != "SURFACE_CURVE" && curve.Name != "SEAM_CURVE") {
		return curve, err
	}
	malformed := func() error {
		return fmt.Errorf("%w: #%d is not a %s", ErrMalformed, curve.ID, curve.Name)
	}
	if len(curve.Params) != 4 {
		return stepread.Entity{}, malformed()
	}
	switch master, _ := curve.Params[3].(stepread.Enum); master {
	case "CURVE_3D", "PCURVE_S1", "PCURVE_S2":
	default:
		return stepread.Entity{}, malformed()
	}
	seam := curve.Name == "SEAM_CURVE"
	geometry, ok := curve.Params[2].(stepread.List)
	if !ok || len(geometry) < 1 || len(geometry) > 2 || (seam && len(geometry) != 2) {
		return stepread.Entity{}, malformed()
	}
	for _, v := range geometry {
		e, err := definedEntity(m, v, "associated geometry")
		if err != nil {
			return stepread.Entity{}, err
		}
		switch {
		case e.Name == "PCURVE":
			if err := checkPcurve(m, e); err != nil {
				return stepread.Entity{}, err
			}
		case seam || !isSurface(e):
			return stepread.Entity{}, malformed()
		}
	}
	return definedEntity(m, curve.Params[1], "curve")
}

// checkPcurve checks that a PCURVE names a surface and a DEFINITIONAL_REPRESENTATION with its items and context.
func checkPcurve(m *stepread.Model, pcurve stepread.Entity) error {
	malformed := func() error {
		return fmt.Errorf("%w: #%d is not a PCURVE", ErrMalformed, pcurve.ID)
	}
	if len(pcurve.Params) != 3 {
		return malformed()
	}
	surface, err := definedEntity(m, pcurve.Params[1], "surface")
	if err != nil {
		return err
	}
	representation, err := definedEntity(m, pcurve.Params[2], "representation")
	if err != nil {
		return err
	}
	if !isSurface(surface) || representation.Name != "DEFINITIONAL_REPRESENTATION" || len(representation.Params) != 3 {
		return malformed()
	}
	items, ok := representation.Params[1].(stepread.List)
	if !ok || len(items) == 0 {
		return malformed()
	}
	for _, v := range items {
		if _, err := definedEntity(m, v, "representation item"); err != nil {
			return err
		}
	}
	_, err = definedEntity(m, representation.Params[2], "representation context")
	return err
}

// isSurface reports whether an instance's name, or a part's name of a complex instance, is a surface's.
func isSurface(e stepread.Entity) bool {
	surface := func(name string) bool {
		return name == "PLANE" || strings.HasSuffix(name, "_SURFACE") || strings.HasPrefix(name, "SURFACE_OF_")
	}
	return surface(e.Name) || slices.ContainsFunc(e.Parts, func(p stepread.Part) bool { return surface(p.Name) })
}

func definedEntity(m *stepread.Model, v stepread.Value, role string) (stepread.Entity, error) {
	ref, ok := v.(stepread.Ref)
	if !ok {
		return stepread.Entity{}, fmt.Errorf("%w: a %s is not a reference", ErrMalformed, role)
	}
	e, ok := m.Entities[int(ref)]
	if !ok {
		return stepread.Entity{}, fmt.Errorf("%w: %s #%d is not defined", ErrMalformed, role, ref)
	}
	return e, nil
}

// edgeSampling is an EDGE_CURVE's points from its start vertex to its end vertex,
// both included. A circular edge carries its circle and its signed sweep about
// circle.f.z from start to end, and a hyperbola its branch; a line has neither.
type edgeSampling struct {
	points    []r3.Vec
	circle    *circleGeom
	sweep     float64
	hyperbola *conesection.Hyperbola
}

// edgeSamples returns the points of an EDGE_CURVE from its start vertex to its
// end vertex: two for a line, and for a circle or a hyperbola the start, the samples between
// and the end.
func (r *reader) edgeSamples(edge stepread.Entity) ([]r3.Vec, error) {
	s, err := r.edgeSampling(edge)
	return s.points, err
}

// edgeSampling is edgeSamples with the edge's circle and sweep, cached per edge.
func (r *reader) edgeSampling(edge stepread.Entity) (edgeSampling, error) {
	if s, ok := r.samples[edge.ID]; ok {
		return s, nil
	}
	if edge.Name != "EDGE_CURVE" || len(edge.Params) < 5 {
		return edgeSampling{}, fmt.Errorf("%w: #%d is not an EDGE_CURVE", ErrMalformed, edge.ID)
	}
	vertexPoint := func(v stepread.Value) (r3.Vec, error) {
		e, err := r.entity(v, "vertex")
		if err != nil {
			return r3.Vec{}, err
		}
		if e.Name != "VERTEX_POINT" || len(e.Params) < 2 {
			return r3.Vec{}, fmt.Errorf("%w: #%d is not a VERTEX_POINT", ErrMalformed, e.ID)
		}
		return r.point(e.Params[1])
	}
	start, err := vertexPoint(edge.Params[1])
	if err != nil {
		return edgeSampling{}, err
	}
	end, err := vertexPoint(edge.Params[2])
	if err != nil {
		return edgeSampling{}, err
	}
	curve, err := edgeCurve(r.m, edge.Params[3])
	if err != nil {
		return edgeSampling{}, err
	}
	var s edgeSampling
	switch curve.Name {
	case entityLine:
		s.points = []r3.Vec{start, end}
	case "CIRCLE":
		sameSense, _ := edge.Params[4].(stepread.Enum)
		geom, err := r.circleGeometry(curve)
		if err != nil {
			return edgeSampling{}, err
		}
		if s.points, s.sweep, err = r.circleSamples(geom, start, end, sameSense != "F"); err != nil {
			return edgeSampling{}, err
		}
		s.circle = &geom
	case entityHyperbola:
		if s.hyperbola, err = r.hyperbolaEdge(edge, curve, start, end); err != nil {
			return edgeSampling{}, err
		}
		if s.points, err = r.hyperbolaSamples(*s.hyperbola, start, end); err != nil {
			return edgeSampling{}, err
		}
	default:
		return edgeSampling{}, fmt.Errorf("%w: an edge is a %s, and only lines, circles and hyperbolas are read", decaderr.ErrUnsupported, nameOf(curve))
	}
	r.samples[edge.ID] = s
	return s, nil
}

// circleGeometry reads a CIRCLE's frame and its radius in millimetres.
func (r *reader) circleGeometry(circle stepread.Entity) (circleGeom, error) {
	if len(circle.Params) < 3 {
		return circleGeom{}, fmt.Errorf("%w: #%d is not a CIRCLE", ErrMalformed, circle.ID)
	}
	f, err := r.placement(circle.Params[1])
	if err != nil {
		return circleGeom{}, err
	}
	radius, ok := circle.Params[2].(stepread.Number)
	if !ok || !(float64(radius) > 0) {
		return circleGeom{}, fmt.Errorf("%w: a circle has no positive radius", ErrMalformed)
	}
	return circleGeom{f: f, radius: float64(radius) * r.scale}, nil
}

// circleSamples cuts the arc of a circle from start to end into chords and returns
// the points and the signed sweep about the circle's axis. The arc runs
// counter-clockwise about the axis when sameSense is set and clockwise when not,
// and is a full turn when its ends coincide.
func (r *reader) circleSamples(c circleGeom, start, end r3.Vec, sameSense bool) ([]r3.Vec, float64, error) {
	f, rad := c.f, c.radius
	theta0, theta1 := f.angle(start), f.angle(end)
	ccw := math.Mod(theta1-theta0+4*math.Pi, 2*math.Pi)
	var sweep float64
	switch {
	case end.Sub(start).Len() < 1e-9*math.Max(1, rad):
		sweep = 2 * math.Pi
		if !sameSense {
			sweep = -2 * math.Pi
		}
	case sameSense:
		sweep = ccw
	default:
		sweep = -(2*math.Pi - ccw)
	}
	steps := math.Ceil(math.Abs(sweep) / angularStep(r.chord, rad))
	if math.IsNaN(steps) || math.IsInf(steps, 0) || steps > float64(r.limit) || steps >= float64(int(^uint(0)>>1)) {
		return nil, 0, fmt.Errorf("%w: circular edge exceeds sample limit", ErrTooLarge)
	}
	// An arc takes at least 2 chords and a whole turn at least 3, so a coarse
	// chord still leaves a ring of 3 points (format-io-design.md I10).
	n := max(int(steps), 2)
	if math.Abs(sweep) == 2*math.Pi {
		n = max(n, 3)
	}
	// The face that walks the edge places n of its points in its ring, so an
	// edge whose points cannot fit the face's room is refused before the
	// samples are allocated (charge).
	if n > r.room()-r.facePoints {
		return nil, 0, fmt.Errorf("%w: a circular edge places more points than %d triangles can hold", ErrTooLarge, r.limit)
	}
	samples := make([]r3.Vec, n+1)
	samples[0], samples[n] = start, end
	for k := 1; k < n; k++ {
		t := theta0 + sweep*float64(k)/float64(n)
		samples[k] = f.o.Add(f.x.Scale(rad * math.Cos(t))).Add(f.y.Scale(rad * math.Sin(t)))
	}
	return samples, sweep, nil
}
