package stepbrep

import (
	"context"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/stepread"
	"github.com/lestrrat-3d/r3"
)

// sphereFace triangulates an ADVANCED_FACE on a SPHERICAL_SURFACE bounded by one
// loop. A VERTEX_LOOP is the whole sphere (wholeSphere). A loop of two or more
// great-circle arcs that surround a pole is a patch (spherePatch). Any other loop
// is a cap: the part of the sphere on one side of a circle, bounded by a loop whose
// points all lie on a circle of the sphere, once a seam walked out and back is left
// out (cutSeam). The cap is cut into rings of latitude between its boundary and its
// pole, each carrying the boundary's own azimuths, so the boundary's points are the
// outermost ring's and the cap meets its neighbours along the same chords. A sphere
// face with any other bound, such as a zone between two circles, is refused.
func (r *reader) sphereFace(ctx context.Context, f, surface stepread.Entity, flipped bool) error {
	frame, radius, err := r.sphereOf(surface)
	if err != nil {
		return err
	}
	bounds, _ := f.Params[1].(stepread.List)
	if len(bounds) != 1 {
		return fmt.Errorf("%w: face #%d is a sphere face with %d bounds, and only a cap with one circular bound is read",
			decaderr.ErrUnsupported, f.ID, len(bounds))
	}
	outward := 1.0
	if sense, _ := f.Params[3].(stepread.Enum); sense == "F" {
		outward = -1
	}
	loop, err := r.boundLoop(bounds[0])
	if err != nil {
		return err
	}
	if loop.Name == "VERTEX_LOOP" {
		vertex, err := r.vertexLoopPoint(loop)
		if err != nil {
			return err
		}
		return r.wholeSphere(frame.o, radius, vertex, outward, flipped)
	}
	ring, _, err := r.ring(bounds[0])
	if err != nil {
		return err
	}
	var edges []walkedEdge
	if loop.Name == "EDGE_LOOP" {
		// loopEdges walks the bound ring has just walked and charges the same
		// points again, so the face's boundary counts once.
		r.facePoints -= len(ring)
		if edges, err = r.loopEdges(bounds[0]); err != nil {
			return err
		}
	}
	if len(ring) < 3 {
		if len(edges) >= 2 {
			return fmt.Errorf("%w: the loop of face #%d retraces its own edges, and only a cap is read", decaderr.ErrUnsupported, f.ID)
		}
		return fmt.Errorf("%w: a bound of face #%d has %d points", ErrMalformed, f.ID, len(ring))
	}
	eps := 1e-7 * math.Max(1, radius)
	for _, p := range ring {
		if math.Abs(p.Sub(frame.o).Len()-radius) > eps {
			return fmt.Errorf("%w: a boundary point of face #%d lies off its sphere", ErrMalformed, f.ID)
		}
	}
	var patchErr error
	if greatCircleLoop(edges, frame.o, radius) {
		patchErr = r.spherePatch(ctx, f, frame.o, radius, edges, ring, outward, flipped)
		if !readsAsCap(patchErr) {
			return patchErr
		}
	}
	// The ring's own centre and the normal of its plane, by Newell's method, which is
	// the right-hand axis of the walk. A ring walked counter-clockwise about its axis
	// seen from outside the sphere has the cap round that axis on its left.
	var centre r3.Vec
	for _, p := range ring {
		centre = centre.Add(p)
	}
	centre = centre.Scale(1 / float64(len(ring)))
	var sum r3.Vec
	scale := 0.0
	for i := range ring {
		term := ring[i].Sub(centre).Cross(ring[(i+1)%len(ring)].Sub(centre))
		sum = sum.Add(term)
		scale += term.Len()
	}
	axis, ok := sum.Normalize()
	// A loop that walks an edge and walks it back sums to rounding noise, whose
	// direction means nothing.
	if !ok || sum.Len() <= 1e-9*scale {
		if len(edges) >= 2 {
			return fmt.Errorf("%w: the loop of face #%d retraces its own edges, and only a cap is read", decaderr.ErrUnsupported, f.ID)
		}
		return fmt.Errorf("%w: the boundary of face #%d encloses no area", ErrMalformed, f.ID)
	}
	if outward < 0 {
		// The face's normal points into the sphere, and the walk is counter-clockwise about
		// that normal, so the cap lies round the opposite end of the axis.
		axis = axis.Scale(-1)
	}
	height, level := latitude(ring, frame.o, axis, eps)
	if !level {
		if rim, ok := r.seamlessRing(surface, edges, axis); ok {
			ring = rim
			height, level = latitude(ring, frame.o, axis, eps)
		}
	}
	if !level {
		if patchErr != nil {
			return patchErr
		}
		return fmt.Errorf("%w: the boundary of face #%d is not a circle of latitude of its sphere, and only a cap is read",
			decaderr.ErrUnsupported, f.ID)
	}
	theta := math.Acos(math.Max(-1, math.Min(1, height/radius)))
	if !(theta > 1e-9 && theta < math.Pi-1e-9) {
		return fmt.Errorf("%w: the boundary of face #%d is a point of its sphere", ErrMalformed, f.ID)
	}
	e1, ok := perpendicular(axis)
	if !ok {
		return fmt.Errorf("%w: a sphere face has a zero axis", ErrMalformed)
	}
	e2 := axis.Cross(e1)
	azimuth := make([]float64, len(ring))
	for i, p := range ring {
		d := p.Sub(frame.o)
		azimuth[i] = math.Atan2(d.Dot(e2), d.Dot(e1))
	}
	// The meridian step matches the boundary's own angular step round the axis.
	levels := max(1, int(math.Ceil(theta*float64(len(ring))/(2*math.Pi))))
	if 2*float64(levels)*float64(len(ring)) > float64(r.limit-len(r.tris)) {
		return fmt.Errorf("%w: more than %d triangles", ErrTooLarge, r.limit)
	}
	if err := r.charge((levels - 1) * len(ring)); err != nil {
		return err
	}
	// rings[k] is the ring at polar angle theta·(levels−k)/levels, rings[0] the boundary.
	rings := make([][]r3.Vec, levels)
	rings[0] = ring
	for k := 1; k < levels; k++ {
		psi := theta * float64(levels-k) / float64(levels)
		rings[k] = make([]r3.Vec, len(ring))
		for i := range ring {
			dir := e1.Scale(math.Cos(azimuth[i])).Add(e2.Scale(math.Sin(azimuth[i])))
			rings[k][i] = frame.o.Add(axis.Scale(radius * math.Cos(psi))).Add(dir.Scale(radius * math.Sin(psi)))
		}
	}
	pole := frame.o.Add(axis.Scale(radius))
	var triangles [][3]r3.Vec
	for k := range levels {
		for i := range ring {
			j := (i + 1) % len(ring)
			if k+1 < levels {
				a, b, c, d := rings[k][i], rings[k][j], rings[k+1][j], rings[k+1][i]
				triangles = append(triangles, [3]r3.Vec{a, b, c}, [3]r3.Vec{a, c, d})
			} else {
				triangles = append(triangles, [3]r3.Vec{rings[k][i], rings[k][j], pole})
			}
		}
	}
	return r.addSphereTriangles(frame.o, triangles, outward, flipped)
}

// latitude is the mean height of ring over centre along axis, and whether every point of ring has that height.
func latitude(ring []r3.Vec, centre, axis r3.Vec, eps float64) (float64, bool) {
	height := 0.0
	for _, p := range ring {
		height += p.Sub(centre).Dot(axis)
	}
	height /= float64(len(ring))
	for _, p := range ring {
		if math.Abs(p.Sub(centre).Dot(axis)-height) > eps {
			return height, false
		}
	}
	return height, true
}

// sphereOf is the placement and the radius in millimetres of a SPHERICAL_SURFACE.
func (r *reader) sphereOf(surface stepread.Entity) (frame, float64, error) {
	if len(surface.Params) < 3 {
		return frame{}, 0, fmt.Errorf("%w: #%d is not a %s", ErrMalformed, surface.ID, surface.Name)
	}
	f, err := r.placement(surface.Params[1])
	if err != nil {
		return frame{}, 0, err
	}
	rad, ok := surface.Params[2].(stepread.Number)
	radius := float64(rad) * r.scale
	if !ok || !(radius > 0) || math.IsInf(radius, 0) {
		return frame{}, 0, fmt.Errorf("%w: #%d has no positive radius", ErrMalformed, surface.ID)
	}
	return f, radius, nil
}

// boundLoop reads the loop entity of a FACE_OUTER_BOUND or FACE_BOUND.
func (r *reader) boundLoop(boundValue stepread.Value) (stepread.Entity, error) {
	bound, err := r.entity(boundValue, "bound")
	if err != nil {
		return stepread.Entity{}, err
	}
	if (bound.Name != faceOuterBound && bound.Name != "FACE_BOUND") || len(bound.Params) < 3 {
		return stepread.Entity{}, fmt.Errorf("%w: #%d is not a face bound", ErrMalformed, bound.ID)
	}
	return r.entity(bound.Params[1], "loop")
}

// vertexLoopPoint is the position of the vertex a VERTEX_LOOP names.
func (r *reader) vertexLoopPoint(loop stepread.Entity) (r3.Vec, error) {
	if len(loop.Params) < 2 {
		return r3.Vec{}, fmt.Errorf("%w: #%d has no vertex", ErrMalformed, loop.ID)
	}
	v, err := r.entity(loop.Params[1], "vertex")
	if err != nil {
		return r3.Vec{}, err
	}
	if v.Name != "VERTEX_POINT" || len(v.Params) < 2 {
		return r3.Vec{}, fmt.Errorf("%w: #%d is not a VERTEX_POINT", ErrMalformed, v.ID)
	}
	return r.point(v.Params[1])
}

// wholeSphere triangulates a SPHERICAL_SURFACE face whose bound is a VERTEX_LOOP:
// the entire sphere, with the loop's vertex as its north pole. The sphere is cut
// into rings of latitude about the axis through that vertex, each ring cut into
// the chord steps of a circle of the sphere's radius.
func (r *reader) wholeSphere(centre r3.Vec, radius float64, vertex r3.Vec, outward float64, flipped bool) error {
	eps := 1e-7 * math.Max(1, radius)
	if math.Abs(vertex.Sub(centre).Len()-radius) > eps {
		return fmt.Errorf("%w: the vertex of a whole sphere lies off its sphere", ErrMalformed)
	}
	a, ok := vertex.Sub(centre).Normalize()
	if !ok {
		return fmt.Errorf("%w: the vertex of a whole sphere is its centre", ErrMalformed)
	}
	e1, ok := perpendicular(a)
	if !ok {
		return fmt.Errorf("%w: a sphere face has a zero axis", ErrMalformed)
	}
	e2 := a.Cross(e1)
	step := angularStep(r.chord, radius)
	m := max(2, math.Ceil(math.Pi/step))
	n := max(3, math.Ceil(2*math.Pi/step))
	if 2*m*n > float64(r.limit-len(r.tris)) {
		return fmt.Errorf("%w: more than %d triangles", ErrTooLarge, r.limit)
	}
	rows, cols := int(m), int(n)
	if err := r.charge((rows - 1) * cols); err != nil {
		return err
	}
	rings := make([][]r3.Vec, rows-1)
	for k := 1; k < rows; k++ {
		psi := float64(k) * math.Pi / float64(rows)
		axial := centre.Add(a.Scale(radius * math.Cos(psi)))
		ring := make([]r3.Vec, cols)
		for i := range ring {
			phi := 2 * math.Pi * float64(i) / float64(cols)
			dir := e1.Scale(math.Cos(phi)).Add(e2.Scale(math.Sin(phi)))
			ring[i] = axial.Add(dir.Scale(radius * math.Sin(psi)))
		}
		rings[k-1] = ring
	}
	north, south := vertex, centre.Sub(a.Scale(radius))
	triangles := make([][3]r3.Vec, 0, 2*rows*cols)
	for i := range cols {
		j := (i + 1) % cols
		triangles = append(triangles, [3]r3.Vec{rings[0][i], rings[0][j], north})
	}
	for k := 0; k+1 < len(rings); k++ {
		for i := range cols {
			j := (i + 1) % cols
			p, q, s, t := rings[k][i], rings[k][j], rings[k+1][j], rings[k+1][i]
			triangles = append(triangles, [3]r3.Vec{p, q, s}, [3]r3.Vec{p, s, t})
		}
	}
	last := rings[len(rings)-1]
	for i := range cols {
		j := (i + 1) % cols
		triangles = append(triangles, [3]r3.Vec{last[j], last[i], south})
	}
	return r.addSphereTriangles(centre, triangles, outward, flipped)
}

// addSphereTriangles welds triangles of a sphere face about centre into the mesh.
// Each faces the way the surface does: along the radius, or against it when outward
// is -1, and the other way again when the shell is flipped.
func (r *reader) addSphereTriangles(centre r3.Vec, triangles [][3]r3.Vec, outward float64, flipped bool) error {
	for _, t := range triangles {
		if len(r.tris) >= r.limit {
			return fmt.Errorf("%w: more than %d triangles", ErrTooLarge, r.limit)
		}
		centroid := t[0].Add(t[1]).Add(t[2]).Scale(1.0 / 3)
		normal := t[1].Sub(t[0]).Cross(t[2].Sub(t[0]))
		a, b, c := r.weld(t[0]), r.weld(t[1]), r.weld(t[2])
		if normal.Dot(centroid.Sub(centre))*outward < 0 {
			b, c = c, b
		}
		if flipped {
			b, c = c, b
		}
		r.tris = append(r.tris, [3]int{a, b, c})
	}
	return nil
}
