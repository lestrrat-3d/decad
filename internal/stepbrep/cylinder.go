package stepbrep

import (
	"fmt"
	"math"
	"slices"
	"sort"
	"strings"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/stepread"
	"github.com/lestrrat-3d/r3"
)

// cylinderFace triangulates an ADVANCED_FACE on a CYLINDRICAL_SURFACE or a
// CONICAL_SURFACE, a wall of revolution whose bounds are circles about one axis at
// two heights and lines between them. Its boundary has been cut into chords
// already (edgeSamples). A wall with one bound
// of arcs at two heights and lines along the axis is a ladder of triangles
// between its two arcs, a cylinder wall of level arcs and lines at more heights is
// cut ear by ear (stepped), and a wall that goes all the way round, with a circular
// loop at each end and no seam, is a strip between the two rings. A cone wall of one
// bound that touches the axis once, at its tip, is a fan (tipFan). Any other wall is
// refused.
func (r *reader) cylinderFace(f, surface stepread.Entity, flipped bool) error {
	if len(surface.Params) < 3 {
		return fmt.Errorf("%w: #%d is not a %s", ErrMalformed, surface.ID, surface.Name)
	}
	frame, err := r.placement(surface.Params[1])
	if err != nil {
		return err
	}
	// The radius is the points' own: the frame and the rings carry it. A cone's circle
	// at its apex has none, and its angle about the axis is undefined.
	if rad, ok := surface.Params[2].(stepread.Number); !ok || float64(rad) < 0 {
		return fmt.Errorf("%w: #%d has no radius", ErrMalformed, surface.ID)
	}
	bounds, _ := f.Params[1].(stepread.List)
	if len(bounds) == 0 {
		return fmt.Errorf("%w: face #%d has no bound", ErrMalformed, f.ID)
	}
	var rings [][]r3.Vec
	tip := -1
	for _, bv := range bounds {
		ring, _, err := r.ring(bv)
		if err != nil {
			return err
		}
		if len(ring) < 3 {
			return fmt.Errorf("%w: a bound of face #%d has %d points", ErrMalformed, f.ID, len(ring))
		}
		for i, p := range ring {
			if d := p.Sub(frame.o); d.Sub(frame.z.Scale(d.Dot(frame.z))).Len() < 1e-9 {
				if surface.Name != "CONICAL_SURFACE" || len(bounds) != 1 || tip >= 0 {
					return fmt.Errorf("%w: face #%d reaches the axis other than once, at the tip of a cone with one bound", decaderr.ErrUnsupported, f.ID)
				}
				tip = i
			}
		}
		rings = append(rings, ring)
	}
	outward := 1.0
	if sense, _ := f.Params[3].(stepread.Enum); sense == "F" {
		outward = -1
	}
	if tip >= 0 {
		if err := r.onStatedCone(surface, frame, rings[0]); err != nil {
			return fmt.Errorf("%w: face #%d: %w", decaderr.ErrUnsupported, f.ID, err)
		}
		triangles, err := tipFan(frame, rings[0], tip)
		if err != nil {
			return fmt.Errorf("%w: face #%d: %s", decaderr.ErrUnsupported, f.ID, err)
		}
		return r.addWall(frame, triangles, outward, flipped)
	}
	// The unwrapped angle of each ring's points, and how many turns the ring makes.
	angles := make([][]float64, len(rings))
	windings := make([]int, len(rings))
	for i, ring := range rings {
		angles[i], windings[i] = unwrap(frame, ring)
	}
	var triangles [][3]r3.Vec
	if turns(windings) > 0 {
		if len(rings) != 2 || windings[0] == 0 || windings[1] == 0 {
			return fmt.Errorf("%w: face #%d goes round its cylinder with a boundary other than two circular rings", ErrMalformed, f.ID)
		}
		triangles = strip(frame, rings[0], rings[1])
	} else {
		if len(rings) != 1 {
			return fmt.Errorf("%w: face #%d is a cylinder wall with %d bounds, and only a wall with one bound or two circular rings is read",
				decaderr.ErrUnsupported, f.ID, len(rings))
		}
		triangles, err = band(frame, rings[0], angles[0])
		if err != nil && surface.Name == "CYLINDRICAL_SURFACE" {
			triangles, err = stepped(frame, rings[0], angles[0])
		}
		if err != nil {
			return fmt.Errorf("%w: face #%d: %s", decaderr.ErrUnsupported, f.ID, err)
		}
	}
	return r.addWall(frame, triangles, outward, flipped)
}

// addWall adds the triangles of a wall about f's axis, each turned to face along the
// radius, or against it where outward is -1.
func (r *reader) addWall(frame frame, triangles [][3]r3.Vec, outward float64, flipped bool) error {
	for _, t := range triangles {
		if len(r.tris) >= r.limit {
			return fmt.Errorf("%w: more than %d triangles", ErrTooLarge, r.limit)
		}
		// The triangle faces the way the surface does: along the radius, or against
		// it when the face's sense is reversed.
		centre := t[0].Add(t[1]).Add(t[2]).Scale(1.0 / 3)
		radial := centre.Sub(frame.o)
		radial = radial.Sub(frame.z.Scale(radial.Dot(frame.z)))
		normal := t[1].Sub(t[0]).Cross(t[2].Sub(t[0]))
		a, b, c := r.weld(t[0]), r.weld(t[1]), r.weld(t[2])
		if normal.Dot(radial)*outward < 0 {
			b, c = c, b
		}
		if flipped {
			b, c = c, b
		}
		r.tris = append(r.tris, [3]int{a, b, c})
	}
	return nil
}

// onStatedCone refuses points that do not lie on the CONICAL_SURFACE surface states about f: its radius at the
// placement's origin and its semi-angle. A cone wall that ends in its tip is read from its points alone, so a file
// whose surface differs would be read as another solid. A straight edge of such a wall joins the tip to a point of the
// rim, so it is a generator where both ends lie on the cone.
func (r *reader) onStatedCone(surface stepread.Entity, f frame, points []r3.Vec) error {
	if len(surface.Params) < 4 {
		return fmt.Errorf("#%d states no semi-angle", surface.ID)
	}
	radius, okRadius := surface.Params[2].(stepread.Number)
	angle, okAngle := surface.Params[3].(stepread.Number)
	unit, err := planeAngleUnit(r.m)
	if err != nil {
		return err
	}
	half := float64(angle) * unit
	if !okRadius || !okAngle || !(half > 0 && half < math.Pi/2) {
		return fmt.Errorf("#%d states no cone", surface.ID)
	}
	slope, lean := math.Tan(half), math.Cos(half)
	for _, p := range points {
		d := p.Sub(f.o)
		h := d.Dot(f.z)
		off := (d.Sub(f.z.Scale(h)).Len() - float64(radius)*r.scale - h*slope) * lean
		// 1e-6 mm, and the rounding of the two places subtracted, which alone grows with the distance from the origin.
		if !(math.Abs(off) <= 1e-6+0x1p-48*(f.o.Len()+p.Len())) {
			return fmt.Errorf("a boundary point lies %g mm off #%d", off, surface.ID)
		}
	}
	return nil
}

// planeAngleUnit is the size in radians of the plane angle unit that the file's representation contexts assign. Every
// unit a GLOBAL_UNIT_ASSIGNED_CONTEXT lists with a PLANE_ANGLE_UNIT part must be the plain SI radian, or a degree whose
// factor is π/180 of it, and they must all be the same size. Anything else, or none, wraps decaderr.ErrUnsupported.
func planeAngleUnit(m *stepread.Model) (float64, error) {
	size := 0.0
	for _, id := range sortedIDs(m) {
		for _, unit := range contextUnits(m.Entities[id]) {
			e := m.Entities[unit]
			if !slices.ContainsFunc(e.Parts, func(p stepread.Part) bool { return p.Name == "PLANE_ANGLE_UNIT" }) {
				continue
			}
			found, ok := angleSize(m, e)
			if !ok || size != 0 && found != size {
				return 0, fmt.Errorf("%w: unit #%d is not the one plane angle unit, a radian or a degree", decaderr.ErrUnsupported, unit)
			}
			size = found
		}
	}
	if size == 0 {
		return 0, fmt.Errorf("%w: no representation context assigns a plane angle unit", decaderr.ErrUnsupported)
	}
	return size, nil
}

// angleSize is the size in radians of the plane angle unit e: 1 for the plain SI radian, and for a DEGREE the factor of
// it that the file states, a PLANE_ANGLE_MEASURE within 1e-9 of π/180.
func angleSize(m *stepread.Model, e stepread.Entity) (float64, bool) {
	if isRadian(e) {
		return 1, true
	}
	for _, p := range e.Parts {
		if p.Name != "CONVERSION_BASED_UNIT" || len(p.Params) < 2 {
			continue
		}
		name, okName := p.Params[0].(stepread.String)
		ref, okRef := p.Params[1].(stepread.Ref)
		if !okName || !okRef || !strings.EqualFold(string(name), "DEGREE") {
			return 0, false
		}
		params := m.Entities[int(ref)].Params
		for _, part := range m.Entities[int(ref)].Parts {
			if part.Name == "MEASURE_WITH_UNIT" {
				params = part.Params
			}
		}
		if len(params) < 2 {
			return 0, false
		}
		measure, okMeasure := params[0].(stepread.Typed)
		base, okBase := params[1].(stepread.Ref)
		if !okMeasure || !okBase || measure.Name != "PLANE_ANGLE_MEASURE" || len(measure.Values) != 1 ||
			!isRadian(m.Entities[int(base)]) {
			return 0, false
		}
		factor, ok := measure.Values[0].(stepread.Number)
		return float64(factor), ok && math.Abs(float64(factor)-math.Pi/180) <= 1e-9
	}
	return 0, false
}

// isRadian reports whether e is the SI radian with no prefix.
func isRadian(e stepread.Entity) bool {
	radian := false
	for _, p := range e.Parts {
		switch p.Name {
		case "CONVERSION_BASED_UNIT":
			return false
		case "SI_UNIT":
			if len(p.Params) >= 2 {
				_, unprefixed := p.Params[0].(stepread.Null)
				name, ok := p.Params[1].(stepread.Enum)
				radian = unprefixed && ok && name == "RADIAN"
			}
		}
	}
	return radian
}

// tipFan cuts a cone wall whose ring touches the axis at ring[tip] alone into
// triangles from that tip to neighbouring points of the one arc the rest of the ring
// is: a whole circle with a seam to the tip walked both ways, or an arc between two
// lines through it. The arc's points must lie at one height and run one way round, at
// most once.
func tipFan(f frame, ring []r3.Vec, tip int) ([][3]r3.Vec, error) {
	arc := append(append([]r3.Vec(nil), ring[tip+1:]...), ring[:tip]...)
	height := func(p r3.Vec) float64 { return p.Sub(f.o).Dot(f.z) }
	rise := math.Abs(height(arc[0]) - height(ring[tip]))
	if !(rise > 1e-9) {
		return nil, fmt.Errorf("the cone has no height")
	}
	eps := 1e-7 * math.Max(1, rise)
	out := make([][3]r3.Vec, 0, len(arc)-1)
	swept, last := 0.0, f.angle(arc[0])
	for i := 1; i < len(arc); i++ {
		if math.Abs(height(arc[i])-height(arc[0])) > eps {
			return nil, fmt.Errorf("the cone's wall is not bounded by one arc and lines through its tip")
		}
		angle := f.angle(arc[i])
		step := math.Mod(angle-last+3*math.Pi, 2*math.Pi) - math.Pi
		if step == 0 || step*swept < 0 {
			return nil, fmt.Errorf("the cone's arc does not run one way round")
		}
		swept, last = swept+step, angle
		out = append(out, [3]r3.Vec{arc[i-1], arc[i], ring[tip]})
	}
	if math.Abs(swept) > 2*math.Pi+1e-6 {
		return nil, fmt.Errorf("the cone's arc goes round more than once")
	}
	return out, nil
}

func turns(windings []int) int {
	n := 0
	for _, w := range windings {
		if w != 0 {
			n++
		}
	}
	return n
}

// unwrap returns the angle of each ring point about the axis, continuous along
// the ring from the first, and how many full turns the ring makes closing back
// on the first.
func unwrap(f frame, ring []r3.Vec) ([]float64, int) {
	out := make([]float64, len(ring))
	out[0] = f.angle(ring[0])
	step := func(from, to float64) float64 {
		d := math.Mod(to-from+3*math.Pi, 2*math.Pi) - math.Pi
		return d
	}
	for i := 1; i < len(ring); i++ {
		out[i] = out[i-1] + step(out[i-1], f.angle(ring[i]))
	}
	closing := step(out[len(out)-1], f.angle(ring[0]))
	total := out[len(out)-1] + closing - out[0]
	return out, int(math.Round(total / (2 * math.Pi)))
}

// band cuts a wall bounded by arcs at two heights and lines along the axis into
// a ladder of triangles between the two arcs. Every ring point lies at the lower
// height or the upper one, which an arc of constant height and the ends of the
// lines do, and the two lists of points, each in order of angle, are merged: a
// triangle spans only neighbouring points, so it lies on the cylinder to within
// the chord tolerance. A boundary that leaves those two heights, as a wall cut by
// a slanted plane does, is refused.
func band(f frame, ring []r3.Vec, angles []float64) ([][3]r3.Vec, error) {
	type item struct {
		angle float64
		p     r3.Vec
	}
	lo, hi := math.Inf(1), math.Inf(-1)
	heights := make([]float64, len(ring))
	for i, p := range ring {
		heights[i] = p.Sub(f.o).Dot(f.z)
		lo, hi = math.Min(lo, heights[i]), math.Max(hi, heights[i])
	}
	if !(hi-lo > 1e-9) {
		return nil, fmt.Errorf("the wall has no height")
	}
	eps := 1e-7 * math.Max(1, hi-lo)
	var bottom, top []item
	for i, p := range ring {
		switch {
		case math.Abs(heights[i]-lo) <= eps:
			bottom = append(bottom, item{angles[i], p})
		case math.Abs(heights[i]-hi) <= eps:
			top = append(top, item{angles[i], p})
		default:
			return nil, fmt.Errorf("a boundary point lies between the wall's two end heights, so the wall is not bounded by arcs and lines along its axis")
		}
	}
	if len(bottom) < 2 || len(top) < 2 {
		return nil, fmt.Errorf("the wall has fewer than two points at an end")
	}
	byAngle := func(v []item) { sort.SliceStable(v, func(a, b int) bool { return v[a].angle < v[b].angle }) }
	byAngle(bottom)
	byAngle(top)
	rows := func(v []item) []rowPoint {
		out := make([]rowPoint, len(v))
		for i, it := range v {
			out[i] = rowPoint{p: it.p, u: it.angle}
		}
		return out
	}
	return ladder(rows(bottom), rows(top)), nil
}

// strip joins two circular rings around one axis into a band of triangles: the
// ladder between the two rings, each cut open at its first point and closed with
// that point again a full turn on. b is cut at its point at or just before a's
// first. The ladder takes every step of each ring once, so the band closes
// whatever the rounding of the angles.
func strip(f frame, a, b []r3.Vec) [][3]r3.Vec {
	order := func(ring []r3.Vec) []rowPoint {
		out := make([]rowPoint, len(ring), len(ring)+1)
		for i, p := range ring {
			out[i] = rowPoint{p: p, u: math.Mod(f.angle(p)+2*math.Pi, 2*math.Pi)}
		}
		sort.SliceStable(out, func(x, y int) bool { return out[x].u < out[y].u })
		return out
	}
	turned := func(p rowPoint, by float64) rowPoint {
		p.u += by
		return p
	}
	lower, upper := order(a), order(b)
	first := sort.Search(len(upper), func(k int) bool { return upper[k].u > lower[0].u }) - 1
	open := make([]rowPoint, 0, len(upper)+1)
	if first < 0 {
		// Every point of b is ahead of a's first, so the one before it is b's last.
		first = len(upper) - 1
		open = append(open, turned(upper[first], -2*math.Pi))
		open = append(open, upper...)
	} else {
		open = append(open, upper[first:]...)
		for _, p := range upper[:first+1] {
			open = append(open, turned(p, 2*math.Pi))
		}
	}
	return ladder(append(lower, turned(lower[0], 2*math.Pi)), open)
}
