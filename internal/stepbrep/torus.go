package stepbrep

import (
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/stepread"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// torusGeom is a TOROIDAL_SURFACE: its frame, the major radius from the centre to
// the tube's centre circle, and the minor radius of the tube, both in mm.
type torusGeom struct {
	f            frame
	major, minor float64
}

// axisDistance is the distance of p from the torus's axis.
func (t torusGeom) axisDistance(p r3.Vec) float64 {
	d := p.Sub(t.f.o)
	return d.Sub(t.f.z.Scale(d.Dot(t.f.z))).Len()
}

// offset is how far p lies from the torus.
func (t torusGeom) offset(p r3.Vec) float64 {
	h := p.Sub(t.f.o).Dot(t.f.z)
	return math.Abs(math.Hypot(t.axisDistance(p)-t.major, h) - t.minor)
}

// outward is the direction from the tube's centre circle to p, which is the
// torus's outward normal at p. It is false when p is on the axis, where the tube's
// centre circle has no nearest point.
func (t torusGeom) outward(p r3.Vec) (r3.Vec, bool) {
	d := p.Sub(t.f.o)
	radial, ok := d.Sub(t.f.z.Scale(d.Dot(t.f.z))).Normalize()
	if !ok {
		return r3.Vec{}, false
	}
	return p.Sub(t.f.o.Add(radial.Scale(t.major))), true
}

// rowPoint is a point of a row of the torus grid and its fraction along the row.
type rowPoint struct {
	p r3.Vec
	u float64
}

// ladder joins two rows into triangles, merging their points by fraction along
// the row as band merges a wall's by angle. A row of one point, a horn's apex,
// fans.
func ladder(lower, upper []rowPoint) [][3]r3.Vec {
	var out [][3]r3.Vec
	if len(lower) > 0 && len(upper) > 0 && len(lower)+len(upper) > 2 {
		out = make([][3]r3.Vec, 0, len(lower)+len(upper)-2)
	}
	i, j := 0, 0
	for i+1 < len(lower) || j+1 < len(upper) {
		switch {
		case i+1 >= len(lower):
			out = append(out, [3]r3.Vec{lower[i].p, upper[j+1].p, upper[j].p})
			j++
		case j+1 >= len(upper):
			out = append(out, [3]r3.Vec{lower[i].p, lower[i+1].p, upper[j].p})
			i++
		case lower[i+1].u <= upper[j+1].u:
			out = append(out, [3]r3.Vec{lower[i].p, lower[i+1].p, upper[j].p})
			i++
		default:
			out = append(out, [3]r3.Vec{lower[i].p, upper[j+1].p, upper[j].p})
			j++
		}
	}
	return out
}

// edgeKind is what a torus face's edge is: a circle about the torus's axis, or a
// circle of the tube.
type edgeKind int

const (
	parallelEdge edgeKind = iota
	meridianEdge
)

// torusFace triangulates an ADVANCED_FACE on a TOROIDAL_SURFACE bounded by one loop
// of parallels and meridians (agent-docs/format-io-design.md I17): a ring, a band,
// a patch, a horn patch or a pipe bend. Its rows run between the matching points of the two
// meridian sides, and an interior row is its left end turned about the torus's
// axis, so every point lies on the torus.
func (r *reader) torusFace(f, surface stepread.Entity, flipped bool) error {
	bounds, _ := f.Params[1].(stepread.List)
	if len(bounds) != 1 {
		return fmt.Errorf("%w: face #%d lies on a TOROIDAL_SURFACE with %d bounds, and only a face with one bound is read",
			decaderr.ErrUnsupported, f.ID, len(bounds))
	}
	if len(surface.Params) < 4 {
		return fmt.Errorf("%w: #%d is not a %s", ErrMalformed, surface.ID, surface.Name)
	}
	frame, err := r.placement(surface.Params[1])
	if err != nil {
		return err
	}
	major, ok1 := surface.Params[2].(stepread.Number)
	minor, ok2 := surface.Params[3].(stepread.Number)
	t := torusGeom{f: frame, major: float64(major) * r.scale, minor: float64(minor) * r.scale}
	if !ok1 || !ok2 || !(t.major > 0) || !(t.minor > 0) || math.IsInf(t.major, 0) || math.IsInf(t.minor, 0) {
		return fmt.Errorf("%w: #%d has no positive radii", ErrMalformed, surface.ID)
	}
	eps := 1e-7 * math.Max(1, t.major+t.minor)
	edges, err := r.loopEdges(bounds[0])
	if err != nil {
		return err
	}
	kinds, err := t.classify(f, edges, eps)
	if err != nil {
		return err
	}
	outward := 1.0
	if sense, _ := f.Params[3].(stepread.Enum); sense == "F" {
		outward = -1
	}
	grid, orient, err := r.torusRows(f, t, edges, kinds, eps)
	if err != nil {
		return err
	}
	for k := 0; k+1 < len(grid); k++ {
		for _, tri := range ladder(grid[k], grid[k+1]) {
			if len(r.tris) >= r.limit {
				return fmt.Errorf("%w: more than %d triangles", ErrTooLarge, r.limit)
			}
			a, b, c := r.weld(tri[0]), r.weld(tri[1]), r.weld(tri[2])
			if orient*outward < 0 {
				b, c = c, b
			}
			if flipped {
				b, c = c, b
			}
			r.tris = append(r.tris, [3]int{a, b, c})
		}
	}
	return nil
}

// classify says whether each edge is a parallel or a meridian of the torus, and
// refuses a point off the torus.
func (t torusGeom) classify(f stepread.Entity, edges []walkedEdge, eps float64) ([]edgeKind, error) {
	kinds := make([]edgeKind, len(edges))
	for i, e := range edges {
		if e.circle == nil {
			return nil, fmt.Errorf("%w: face #%d on a torus has a straight edge, and only circles are read", decaderr.ErrUnsupported, f.ID)
		}
		for _, p := range e.points {
			if t.offset(p) > eps {
				return nil, fmt.Errorf("%w: a boundary point of face #%d lies off its torus", ErrMalformed, f.ID)
			}
		}
		c := e.circle
		switch {
		case c.f.z.Cross(t.f.z).Len() <= 1e-9 && t.axisDistance(c.f.o) <= eps:
			kinds[i] = parallelEdge
		case math.Abs(c.f.z.Dot(t.f.z)) <= 1e-9 && math.Abs(c.f.o.Sub(t.f.o).Dot(t.f.z)) <= eps &&
			math.Abs(t.axisDistance(c.f.o)-t.major) <= eps && math.Abs(c.radius-t.minor) <= eps:
			kinds[i] = meridianEdge
		default:
			return nil, fmt.Errorf("%w: an edge of face #%d is neither a parallel nor a meridian of its torus", decaderr.ErrUnsupported, f.ID)
		}
	}
	return kinds, nil
}

// whole reports whether the edge is a full turn.
func whole(e walkedEdge, eps float64) bool {
	return e.points[0].Sub(e.points[len(e.points)-1]).Len() <= eps && math.Abs(e.sweep) > math.Pi
}

// aboutTube is the edge's sweep about the direction that turns the tube from the outward radial direction toward the
// torus's axis.
func (t torusGeom) aboutTube(e walkedEdge) float64 {
	return e.sweep * math.Copysign(1, e.circle.f.z.Dot(e.circle.f.o.Sub(t.f.o).Cross(t.f.z)))
}

// pipeBend reports whether the loop is a pipe bend's: two whole tube circles, m1 and m2, walked in opposite directions
// about the tube, and one parallel seam between them walked once each way. The tube must clear the torus's axis, or the
// bend crosses itself, and the plane of each circle must hold that axis.
func (t torusGeom) pipeBend(a, b []walkedEdge, m1, m2 walkedEdge, eps float64) bool {
	return t.major > t.minor && len(a) == 1 && len(b) == 1 && a[0].id == b[0].id && !whole(a[0], eps) && m1.id != m2.id &&
		whole(m1, eps) && whole(m2, eps) && t.acrossTube(m1, eps) && t.acrossTube(m2, eps) && t.aboutTube(m1)*t.aboutTube(m2) < 0
}

// acrossTube reports whether the plane of a tube circle holds the torus's axis: turned into that plane, no point of the
// circle moves further than eps.
func (t torusGeom) acrossTube(e walkedEdge, eps float64) bool {
	along, ok := e.circle.f.o.Sub(t.f.o).Cross(t.f.z).Normalize()
	return ok && along.Cross(e.circle.f.z).Len()*t.minor <= eps
}

// aboutAxis is the sum of the edges' sweeps about the torus's axis.
func (t torusGeom) aboutAxis(run []walkedEdge) float64 {
	sum := 0.0
	for _, e := range run {
		sum += e.sweep * math.Copysign(1, e.circle.f.z.Dot(t.f.z))
	}
	return sum
}

// run is a stretch of consecutive edges of one kind.
type run struct {
	kind  edgeKind
	edges []walkedEdge
}

// torusRows reads the loop's shape and builds the rows of its grid, from the first
// parallel run to the last row. It also returns the grid's orientation: +1 when a
// ladder of its rows (ladder) winds counter-clockwise about the torus's outward
// normal, -1 when it winds clockwise.
func (r *reader) torusRows(f stepread.Entity, t torusGeom, edges []walkedEdge, kinds []edgeKind, eps float64) ([][]rowPoint, float64, error) {
	start := -1
	for i := range edges {
		if kinds[i] == parallelEdge && kinds[(i+len(edges)-1)%len(edges)] == meridianEdge {
			start = i
			break
		}
	}
	if start < 0 {
		return nil, 0, fmt.Errorf("%w: the loop of face #%d on a torus has no parallel and meridian side by side", decaderr.ErrUnsupported, f.ID)
	}
	var runs []run
	for k := range edges {
		i := (start + k) % len(edges)
		if n := len(runs); n > 0 && runs[n-1].kind == kinds[i] {
			runs[n-1].edges = append(runs[n-1].edges, edges[i])
			continue
		}
		runs = append(runs, run{kind: kinds[i], edges: []walkedEdge{edges[i]}})
	}
	refuse := func() ([][]rowPoint, float64, error) {
		return nil, 0, fmt.Errorf("%w: the loop of face #%d is not a ring, band, patch, horn patch or pipe bend of its torus", decaderr.ErrUnsupported, f.ID)
	}
	var a, b []walkedEdge
	var m1, m2 walkedEdge
	horn := false
	switch {
	case len(runs) == 4 && len(runs[1].edges) == 1 && len(runs[3].edges) == 1:
		a, b, m1, m2 = runs[0].edges, runs[2].edges, runs[1].edges[0], runs[3].edges[0]
		wholeA := len(a) == 1 && whole(a[0], eps)
		wholeB := len(b) == 1 && whole(b[0], eps)
		anyWhole := slices.ContainsFunc(slices.Concat(a, b, []walkedEdge{m1, m2}), func(e walkedEdge) bool { return whole(e, eps) })
		switch {
		case !anyWhole:
		case wholeA && wholeB && a[0].id != b[0].id && m1.id == m2.id:
		case wholeA && wholeB && a[0].id == b[0].id && whole(m1, eps) && m1.id == m2.id:
		case t.pipeBend(a, b, m1, m2, eps):
		default:
			return refuse()
		}
	case len(runs) == 2 && len(runs[0].edges) == 1 && len(runs[1].edges) == 2:
		a, m1, m2 = runs[0].edges, runs[1].edges[0], runs[1].edges[1]
		apex := m1.points[len(m1.points)-1]
		if whole(a[0], eps) || math.Abs(t.major-t.minor) > eps || t.axisDistance(apex) > eps {
			return refuse()
		}
		horn = true
	default:
		return refuse()
	}
	deltaA := t.aboutAxis(a)
	if horn {
		if deltaA == 0 {
			return refuse()
		}
	} else if deltaB := t.aboutAxis(b); deltaA == 0 || math.Abs(deltaA+deltaB) > 1e-9*math.Max(1, math.Abs(deltaA)) {
		return refuse()
	}
	left := slices.Clone(m2.points)
	slices.Reverse(left)
	right := m1.points
	if len(left) != len(right) {
		return nil, 0, fmt.Errorf("%w: the two meridians of face #%d are sampled to different counts at this chord", decaderr.ErrUnsupported, f.ID)
	}
	m := len(left) - 1
	if m < 1 {
		return nil, 0, fmt.Errorf("%w: a meridian of face #%d has no length", ErrMalformed, f.ID)
	}
	// Every ladder triangle turns counter-clockwise in the rows' own parameters:
	// along a row, which turns about the axis by deltaA, and from row to row along
	// the meridians. Whether that faces along the outward normal is read once, at
	// the first point of the right meridian, from the surface's tangents there, so
	// a coarse grid whose triangles cut deep into the tube still faces one way.
	p := right[0]
	along := t.f.z.Cross(p.Sub(t.f.o)).Scale(math.Copysign(1, deltaA))
	across := m1.circle.f.z.Cross(p.Sub(m1.circle.f.o)).Scale(math.Copysign(1, m1.sweep))
	n, ok := t.outward(p)
	side := along.Cross(across).Dot(n)
	if !ok || side == 0 || math.IsNaN(side) {
		return nil, 0, fmt.Errorf("%w: face #%d has no orientation at its corner", ErrMalformed, f.ID)
	}
	orient := math.Copysign(1, side)
	// The size check comes before any row is built.
	steps := make([]int, m+1)
	total := 0.0
	prev := float64(countPoints(a))
	for k := 1; k <= m; k++ {
		var length float64
		switch {
		case k == m && horn:
			length = 1
		case k == m:
			length = float64(countPoints(b))
		default:
			s := math.Max(1, math.Ceil(math.Abs(deltaA)/angularStep(r.chord, t.axisDistance(left[k]))))
			// A row that goes once round the axis takes at least 3 steps, so it is
			// a polygon and not two points folded back on themselves.
			if math.Abs(deltaA) == 2*math.Pi {
				s = math.Max(s, 3)
			}
			if !(s <= float64(r.limit)) {
				return nil, 0, fmt.Errorf("%w: more than %d triangles", ErrTooLarge, r.limit)
			}
			steps[k] = int(s)
			length = s + 1
		}
		total += prev + length - 2
		prev = length
	}
	if total > float64(r.limit-len(r.tris)) {
		return nil, 0, fmt.Errorf("%w: more than %d triangles", ErrTooLarge, r.limit)
	}
	// Rows 0 and m copy the boundary points loopEdges charged, and so do the two
	// ends of each row between, which are meridian points. Only those rows'
	// inner points are new.
	interior := 0
	for k := 1; k < m; k++ {
		interior += steps[k] - 1
	}
	if err := r.charge(interior); err != nil {
		return nil, 0, err
	}
	rows := make([][]rowPoint, m+1)
	rows[0] = edgeRow(a, deltaA)
	switch {
	case horn:
		rows[m] = []rowPoint{{p: m1.points[len(m1.points)-1]}}
	default:
		row := edgeRow(b, t.aboutAxis(b))
		slices.Reverse(row)
		for i := range row {
			row[i].u = 1 - row[i].u
		}
		rows[m] = row
	}
	if rows[0][0].p.Sub(left[0]).Len() > eps || rows[0][len(rows[0])-1].p.Sub(right[0]).Len() > eps ||
		rows[m][0].p.Sub(left[m]).Len() > eps || rows[m][len(rows[m])-1].p.Sub(right[m]).Len() > eps {
		return nil, 0, fmt.Errorf("%w: the parallels of face #%d do not end on its meridians", ErrMalformed, f.ID)
	}
	for k := 1; k < m; k++ {
		row := make([]rowPoint, 0, steps[k]+1)
		row = append(row, rowPoint{p: left[k]})
		for i := 1; i < steps[k]; i++ {
			turn, err := r3.RotationAround(t.f.o, t.f.z, units.Radians(deltaA*float64(i)/float64(steps[k])))
			if err != nil {
				return nil, 0, fmt.Errorf("%w: face #%d has a torus with no axis", ErrMalformed, f.ID)
			}
			row = append(row, rowPoint{p: turn.Apply(left[k]), u: float64(i) / float64(steps[k])})
		}
		rows[k] = append(row, rowPoint{p: right[k], u: 1})
	}
	return rows, orient, nil
}

// countPoints is how many points a run's row holds: its first point and each
// edge's points after the first.
func countPoints(run []walkedEdge) int {
	n := 1
	for _, e := range run {
		n += len(e.points) - 1
	}
	return n
}

// edgeRow is a run of edges as a row, each point's fraction the angle swept to it
// over the run's whole sweep.
func edgeRow(run []walkedEdge, sweep float64) []rowPoint {
	row := make([]rowPoint, 0, countPoints(run))
	row = append(row, rowPoint{p: run[0].points[0]})
	done := 0.0
	for _, e := range run {
		segments := len(e.points) - 1
		for j := 1; j <= segments; j++ {
			row = append(row, rowPoint{p: e.points[j], u: (done + math.Abs(e.sweep)*float64(j)/float64(segments)) / math.Abs(sweep)})
		}
		done += math.Abs(e.sweep)
	}
	row[len(row)-1].u = 1
	return row
}
