package stepbrep

import (
	"errors"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/stepread"
	"github.com/lestrrat-3d/r3"
)

// errNotPatch marks a loop that is not a sphere patch the reader admits. It wraps
// decaderr.ErrUnsupported, and sphereFace reads the loop as a cap when it sees it.
var errNotPatch = fmt.Errorf("%w: not a sphere patch", decaderr.ErrUnsupported)

// greatCircleLoop reports whether a loop is of two or more edges that are all
// great circles of the sphere: circles about the sphere's own centre of its own
// radius.
func greatCircleLoop(edges []walkedEdge, centre r3.Vec, radius float64) bool {
	if len(edges) < 2 {
		return false
	}
	eps := 1e-7 * math.Max(1, radius)
	for _, e := range edges {
		if e.circle == nil || e.circle.f.o.Sub(centre).Len() > eps || math.Abs(e.circle.radius-radius) > eps {
			return false
		}
	}
	return true
}

// spherePatch triangulates a SPHERICAL_SURFACE face bounded by great-circle arcs
// that surround one pole, such as the corner ball of a filleted box: the patch is
// cut into rings of geodesic distance between the boundary and the pole, each ring
// a point per boundary point. Admission reads the edges and their vertices only, so
// it does not depend on the chord. ring is the bound's points, and a loop that is
// not star-shaped about its pole is errNotPatch.
func (r *reader) spherePatch(f stepread.Entity, centre r3.Vec, radius float64, edges []walkedEdge, ring []r3.Vec, outward float64, flipped bool) error {
	var sum r3.Vec
	starts := make([]r3.Vec, len(edges))
	for i, e := range edges {
		v, ok := e.points[0].Sub(centre).Normalize()
		if !ok {
			return fmt.Errorf("%w: an edge of face #%d begins at the sphere's centre", ErrMalformed, f.ID)
		}
		starts[i] = v
		sum = sum.Add(v)
	}
	pole, ok := sum.Normalize()
	if !ok {
		return fmt.Errorf("%w: face #%d has no pole its edges surround", errNotPatch, f.ID)
	}
	for i, e := range edges {
		if math.Abs(e.sweep) >= math.Pi || starts[i].Dot(pole) <= 1e-9 {
			return fmt.Errorf("%w: an edge of face #%d reaches a quarter turn from its pole", errNotPatch, f.ID)
		}
	}
	e1, ok := perpendicular(pole)
	if !ok {
		return fmt.Errorf("%w: a sphere face has a zero axis", ErrMalformed)
	}
	e2 := pole.Cross(e1)
	azimuth := func(p r3.Vec) float64 {
		d := p.Sub(centre)
		return math.Atan2(d.Dot(e2), d.Dot(e1))
	}
	total := 0.0
	for _, e := range edges {
		d := azimuth(e.points[len(e.points)-1]) - azimuth(e.points[0])
		d = math.Remainder(d, 2*math.Pi)
		if d <= -math.Pi {
			d += 2 * math.Pi
		}
		d *= outward
		if !(d > 0) {
			return fmt.Errorf("%w: the loop of face #%d is not star-shaped about its pole", errNotPatch, f.ID)
		}
		total += d
	}
	if math.Abs(total-2*math.Pi) > 1e-6 {
		return fmt.Errorf("%w: the loop of face #%d is not star-shaped about its pole", errNotPatch, f.ID)
	}
	// A sanity check on the samples, which cannot fail for great arcs admitted above.
	unitDirs := make([]r3.Vec, len(ring))
	reach := make([]float64, len(ring))
	widest := 0.0
	for i, p := range ring {
		u, ok := p.Sub(centre).Normalize()
		if !ok || u.Dot(pole) <= 0 {
			return fmt.Errorf("%w: a boundary point of face #%d lies behind its pole", ErrMalformed, f.ID)
		}
		unitDirs[i] = u
		reach[i] = math.Acos(math.Max(-1, math.Min(1, u.Dot(pole))))
		widest = math.Max(widest, reach[i])
	}
	levels := math.Max(1, math.Ceil(widest/angularStep(r.chord, radius)))
	if 2*levels*float64(len(ring)) > float64(r.limit-len(r.tris)) {
		return fmt.Errorf("%w: more than %d triangles", ErrTooLarge, r.limit)
	}
	rows := int(levels)
	if err := r.charge((rows - 1) * len(ring)); err != nil {
		return err
	}
	rings := make([][]r3.Vec, rows)
	rings[0] = ring
	for k := 1; k < rows; k++ {
		t := float64(rows-k) / float64(rows)
		rings[k] = make([]r3.Vec, len(ring))
		for i, u := range unitDirs {
			w, _ := u.Sub(pole.Scale(u.Dot(pole))).Normalize()
			psi := t * reach[i]
			dir := pole.Scale(math.Cos(psi)).Add(w.Scale(math.Sin(psi)))
			rings[k][i] = centre.Add(dir.Scale(radius))
		}
	}
	apex := centre.Add(pole.Scale(radius))
	triangles := make([][3]r3.Vec, 0, 2*rows*len(ring))
	for k := range rows {
		for i := range ring {
			j := (i + 1) % len(ring)
			if k+1 < rows {
				a, b, c, d := rings[k][i], rings[k][j], rings[k+1][j], rings[k+1][i]
				triangles = append(triangles, [3]r3.Vec{a, b, c}, [3]r3.Vec{a, c, d})
			} else {
				triangles = append(triangles, [3]r3.Vec{rings[k][i], rings[k][j], apex})
			}
		}
	}
	return r.addSphereTriangles(centre, triangles, outward, flipped)
}

// readsAsCap reports whether err is the refusal of a loop that is not a patch.
func readsAsCap(err error) bool { return errors.Is(err, errNotPatch) }
