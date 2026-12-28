// Package drawing projects a triangle mesh's feature edges onto a plane and
// splits them into visible and hidden runs (agent-docs/dxf-export-design.md).
// It works on plain millimetre data and touches no body or document.
package drawing

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/orderedwork"
	"github.com/lestrrat-3d/decad/internal/raster"
	"github.com/lestrrat-3d/r3"
)

// CreaseCosine is the cosine of the dihedral turn above which an edge shared
// by two triangles is a feature: a turn of more than 30 degrees.
var CreaseCosine = math.Cos(30 * math.Pi / 180)

// visibilityPixels is the side, in pixels, of the depth buffer that decides
// which part of an edge is hidden.
const visibilityPixels = 2048

// Segment is a straight piece of an edge in the drawing plane, in
// millimetres. X runs to the right of the view and Y up it, measured from the
// world origin's projection.
type Segment struct {
	A, B [2]float64
}

// Circle is a whole circle in the drawing plane, in millimetres, as Segment's
// axes measure it.
type Circle struct {
	Centre [2]float64
	Radius float64
}

// Arc is a circular arc in the drawing plane, in millimetres, counter-clockwise
// seen in the drawing from Start to End, both angles in radians from the X axis.
// End is Start plus the sweep, so it may pass 2π.
type Arc struct {
	Centre     [2]float64
	Radius     float64
	Start, End float64
}

// Ends returns the arc's two end points.
func (a Arc) Ends() (start, end [2]float64) {
	at := func(angle float64) [2]float64 {
		return [2]float64{a.Centre[0] + a.Radius*math.Cos(angle), a.Centre[1] + a.Radius*math.Sin(angle)}
	}
	return at(a.Start), at(a.End)
}

// Bounds returns the box of the arc: its end points and each axis extreme of the
// circle the arc passes through.
func (a Arc) Bounds() (minX, maxX, minY, maxY float64) {
	s, e := a.Ends()
	minX, maxX = math.Min(s[0], e[0]), math.Max(s[0], e[0])
	minY, maxY = math.Min(s[1], e[1]), math.Max(s[1], e[1])
	for k := range 4 {
		angle := float64(k) * math.Pi / 2
		// The extreme at angle is on the arc when it lies past Start within the sweep.
		if math.Mod(angle-a.Start+4*math.Pi, 2*math.Pi) <= a.End-a.Start {
			x, y := a.Centre[0]+a.Radius*math.Cos(angle), a.Centre[1]+a.Radius*math.Sin(angle)
			minX, maxX = math.Min(minX, x), math.Max(maxX, x)
			minY, maxY = math.Min(minY, y), math.Max(maxY, y)
		}
	}
	return minX, maxX, minY, maxY
}

// Lines are the feature edges split by visibility. VisibleCircles, HiddenCircles,
// VisibleArcs and HiddenArcs are circles and arcs that Circulate and
// CirculateArcs took out of Visible and Hidden.
type Lines struct {
	Visible, Hidden               []Segment
	VisibleCircles, HiddenCircles []Circle
	VisibleArcs, HiddenArcs       []Arc
}

// circleOnTolerance is how far, relative to a circle's radius (at least 1 mm), a
// segment end may lie from the circle and still be one of its chords.
const circleOnTolerance = 1e-7

// Circulate replaces the segments that make up each candidate circle with the
// circle itself. A circle is taken when the visible segments lying on it, both
// ends on the circle, together go all the way round it, so that every one of its
// chords is a whole visible segment; then those segments are removed and the
// circle joins VisibleCircles. Otherwise the same test is made against the hidden
// segments. A circle some of whose chords are cut by a surface, or whose chords
// are not all there, is left as the segments it is. A segment lying on a taken
// circle is removed from its list only; a candidate that coincides with another
// circle's segments takes its own.
//
// Visible and Hidden are changed in place: the segments that stay move down over
// the removed ones in the list's own array, in their order. So the two must not
// overlap in memory, or closing up one changes the other. Both arrays belong to
// the call: a slice of one taken before it holds segments moved or left behind,
// and only l's own lists are valid afterwards.
func (l *Lines) Circulate(candidates []Circle) {
	var chords []int // of the candidate at hand
	var covered bool
	for _, c := range candidates {
		if chords, covered = coverCircle(l.Visible, c, chords[:0]); covered {
			l.Visible = without(l.Visible, chords)
			l.VisibleCircles = append(l.VisibleCircles, c)
		}
		if chords, covered = coverCircle(l.Hidden, c, chords[:0]); covered {
			l.Hidden = without(l.Hidden, chords)
			l.HiddenCircles = append(l.HiddenCircles, c)
		}
	}
}

// CirculateArcs is Circulate for arcs: an arc is taken when the visible segments
// with both ends on its circle and inside its sweep together run all the way along
// it, each a whole chord, and then those segments are removed and the arc joins
// VisibleArcs; otherwise the hidden segments are tried for HiddenArcs. It changes
// the lists in place, as Circulate does: Visible and Hidden must not overlap in
// memory, and a slice of either taken before the call is not valid after it.
func (l *Lines) CirculateArcs(candidates []Arc) {
	var chords []int // of the candidate at hand
	var covered bool
	for _, a := range candidates {
		if chords, covered = coverArc(l.Visible, a, chords[:0]); covered {
			l.Visible = without(l.Visible, chords)
			l.VisibleArcs = append(l.VisibleArcs, a)
		}
		if chords, covered = coverArc(l.Hidden, a, chords[:0]); covered {
			l.Hidden = without(l.Hidden, chords)
			l.HiddenArcs = append(l.HiddenArcs, a)
		}
	}
}

// without removes the segments at the rising positions gone by moving the others
// down in the same array, and returns them, nil when none is left. An append to
// the result does not write into that array.
func without(segments []Segment, gone []int) []Segment {
	to, from := 0, 0
	for _, at := range gone {
		to += copy(segments[to:], segments[from:at])
		from = at + 1
	}
	to += copy(segments[to:], segments[from:])
	if to == 0 {
		return nil
	}
	return segments[:to:to]
}

// beyondCircle reports that a point at (dx, dy) from a circle's centre lies more
// than eps outside the circle because one of the two alone is that long. Most
// points of a drawing are far from a given circle, so this saves them the root:
// math.Hypot is the longer of the two times a root of at least 1, so after
// rounding too it is no shorter, and a point named here fails the test against
// Hypot as well. Any other point needs that test.
func beyondCircle(dx, dy, radius, eps float64) bool {
	return math.Abs(dx)-radius > eps || math.Abs(dy)-radius > eps
}

// coverArc appends the positions of the chords of arc a in segments to chords, and
// reports whether these chords run the whole sweep.
func coverArc(segments []Segment, a Arc, chords []int) (_ []int, covered bool) {
	eps := circleOnTolerance * math.Max(1, a.Radius)
	sweep := a.End - a.Start
	// into is how far past Start, counter-clockwise, the point lies on the circle, or false
	// when the point is off the circle or outside the sweep. A point just before Start
	// counts as zero.
	into := func(p [2]float64) (float64, bool) {
		dx, dy := p[0]-a.Centre[0], p[1]-a.Centre[1]
		if beyondCircle(dx, dy, a.Radius, eps) || math.Abs(math.Hypot(dx, dy)-a.Radius) > eps {
			return 0, false
		}
		d := math.Mod(math.Atan2(dy, dx)-a.Start+4*math.Pi, 2*math.Pi)
		if d > 2*math.Pi-1e-9 {
			d = 0
		}
		return d, d <= sweep+1e-9
	}
	span := 0.0
	for i, s := range segments {
		da, okA := into(s.A)
		db, okB := into(s.B)
		if !okA || !okB {
			continue
		}
		chords = append(chords, i)
		span += math.Abs(db - da)
	}
	return chords, !(span < sweep-1e-6)
}

// coverCircle appends the positions of the segments on circle c to chords, and
// reports whether these segments go all the way round it.
func coverCircle(segments []Segment, c Circle, chords []int) (_ []int, covered bool) {
	eps := circleOnTolerance * math.Max(1, c.Radius)
	on := func(p [2]float64) bool {
		dx, dy := p[0]-c.Centre[0], p[1]-c.Centre[1]
		return !beyondCircle(dx, dy, c.Radius, eps) && math.Abs(math.Hypot(dx, dy)-c.Radius) <= eps
	}
	span := 0.0
	for i, s := range segments {
		if !on(s.A) || !on(s.B) {
			continue
		}
		chords = append(chords, i)
		a := math.Atan2(s.A[1]-c.Centre[1], s.A[0]-c.Centre[0])
		b := math.Atan2(s.B[1]-c.Centre[1], s.B[0]-c.Centre[0])
		d := math.Mod(b-a+3*math.Pi, 2*math.Pi) - math.Pi
		span += math.Abs(d)
	}
	return chords, !(span < 2*math.Pi-1e-6)
}

type edgeKey [2]int

// Project finds the feature edges of the mesh and projects them under cam. An
// edge is a feature when exactly one triangle uses it or three or more do, when
// its two triangles turn by more than CreaseCosine, or when one of them looks
// toward the camera and the other away from it (a silhouette). Every other
// edge, such as the diagonal of a flat face, is left out.
//
// An edge is cut into runs by sampling it about once per pixel of a 2048-pixel
// depth buffer: a sample is hidden when a triangle in front of it covers its
// pixel or a neighbouring one. A sample of an edge that is only a silhouette of
// a smooth surface is hidden only when all of those nine pixels are also nearer
// than it, or a triangle in front of it covers the sample itself. The result is exact to a pixel of that buffer, so
// an edge that passes behind a surface by less than two pixels of its size plus
// twice the surface's depth change per pixel reads as visible. The segments are
// ordered by edge, lower vertex first, then along the edge.
//
// The edges are found first, and unless their samples are many the buffer holds
// depths only at the pixels these read (depthsAlong). The context is first asked
// when the triangles are drawn, after the search for the edges.
func Project(ctx context.Context, verts []r3.Vec, tris [][3]int, cam raster.Camera) (Lines, error) {
	return ProjectKeeping(ctx, verts, tris, cam, nil)
}

// ProjectKeeping is [Project] with its depth buffer in the memory of kept, for a
// caller that draws several views one after the other. The lines do not refer to
// that memory.
func ProjectKeeping(ctx context.Context, verts []r3.Vec, tris [][3]int, cam raster.Camera, kept *raster.KeptDepths) (Lines, error) {
	proj, err := raster.NewProjection(verts, cam, visibilityPixels, visibilityPixels)
	if err != nil {
		return Lines{}, err
	}
	if err := raster.CheckMesh(verts, tris); err != nil {
		return Lines{}, err
	}
	normals := make([]r3.Vec, len(tris))
	for i, t := range tris {
		n, _ := verts[t[1]].Sub(verts[t[0]]).Cross(verts[t[2]].Sub(verts[t[0]])).Normalize()
		normals[i] = n // the zero vector for a triangle of no area
	}
	edges, outline := featureEdges(verts, tris, normals, proj)
	depths, err := depthsAlong(ctx, verts, tris, edges, proj, kept)
	if err != nil {
		return Lines{}, err
	}
	if len(edges) >= minParallelEdges {
		workers := min(orderedwork.Workers(ctx, orderedwork.EachWorkers(len(edges), minParallelEdges)), orderedwork.MaxEachWorkers)
		if workers > 1 {
			return splitEdgesParallel(ctx, verts, edges, outline, newCoverage(verts, tris, proj), proj, depths, workers)
		}
	}
	cover := newCoverage(verts, tris, proj)
	var lines Lines
	for i, e := range edges {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return Lines{}, err
			}
		}
		splitEdge(verts[e[0]], verts[e[1]], cover.of(outline[i]), proj, depths, &lines)
	}
	return lines, nil
}

// splitEdge cuts the edge from p to q into visible and hidden runs and appends
// them to lines. cover is nil unless the edge is only a silhouette
// (featureEdges).
func splitEdge(p, q r3.Vec, cover *coverage, proj raster.Projection, depths []float64, lines *Lines) {
	at := samplesOf(p, q, proj)
	samples := at.count
	var front []int // the triangles cover can find in front of this edge
	searched := false
	visibleAt := func(k int) bool {
		x, y, depth := at.project(k, &proj)
		near, slope := nearest(depths, &proj, x, y)
		if depth <= near+proj.DepthTolerance(depth)+2*slope {
			return true
		}
		// A curved surface's depth changes fastest right at its silhouette, faster
		// than slope, measured a pixel inward, says: the surface then reads as in
		// front of its own outline. Such an outline has bare background or a farther
		// surface beside it. So can an edge just inside the outline of a surface in
		// front, which only the triangles themselves tell apart.
		limit := depth - proj.DepthTolerance(depth)
		if cover == nil || !anyNotNearer(depths, &proj, x, y, limit) {
			return false
		}
		if !searched {
			front, searched = cover.along(p, q), true
		}
		return !cover.covers(front, x, y, limit)
	}
	runs := []run{{first: 0, visible: visibleAt(0)}}
	for k := 1; k < samples; k++ {
		v := visibleAt(k)
		if v == runs[len(runs)-1].visible {
			continue
		}
		runs[len(runs)-1].end = k
		runs = append(runs, run{first: k, visible: v})
	}
	runs[len(runs)-1].end = samples
	runs = absorbShortRuns(runs)
	for _, r := range runs {
		t0, t1 := float64(r.first)/float64(samples), float64(r.end)/float64(samples)
		seg := Segment{A: plane(p.Add(q.Sub(p).Scale(t0)), proj), B: plane(p.Add(q.Sub(p).Scale(t1)), proj)}
		if r.visible {
			lines.Visible = append(lines.Visible, seg)
		} else {
			lines.Hidden = append(lines.Hidden, seg)
		}
	}
}

// run is the samples [first, end) of an edge that share one visibility.
type run struct {
	first, end int
	visible    bool
}

// shortRun is the number of samples below which a run of one visibility between
// two of the other, or at an end beside one, is the buffer's pixel noise at a
// corner and not a real change.
const shortRun = 3

// absorbShortRuns merges each run shorter than shortRun into its neighbour, the
// longer one where it has two, and joins the neighbours that then agree. A lone
// run stays as it is.
func absorbShortRuns(runs []run) []run {
	for len(runs) > 1 {
		shortest := -1
		for i, r := range runs {
			if r.end-r.first < shortRun && (shortest < 0 || r.end-r.first < runs[shortest].end-runs[shortest].first) {
				shortest = i
			}
		}
		if shortest < 0 {
			break
		}
		r := runs[shortest]
		target := shortest - 1
		if shortest == 0 || (shortest+1 < len(runs) && runs[shortest+1].end-runs[shortest+1].first > runs[target].end-runs[target].first) {
			target = shortest + 1
		}
		runs[target].first = min(runs[target].first, r.first)
		runs[target].end = max(runs[target].end, r.end)
		runs = slices.Delete(runs, shortest, shortest+1)
		// Neighbours of one visibility join.
		for i := 1; i < len(runs); i++ {
			if runs[i].visible == runs[i-1].visible {
				runs[i-1].end = runs[i].end
				runs = slices.Delete(runs, i, i+1)
				i--
			}
		}
	}
	return runs
}

// anyNotNearer reports that one of the 3 x 3 pixels around (x, y) is bare
// background, lies outside the buffer or holds a depth of at least limit.
func anyNotNearer(depths []float64, proj *raster.Projection, x, y, limit float64) bool {
	cx, cy := int(math.Floor(x)), int(math.Floor(y))
	for iy := cy - 1; iy <= cy+1; iy++ {
		for ix := cx - 1; ix <= cx+1; ix++ {
			if ix < 0 || iy < 0 || ix >= proj.Width || iy >= proj.Height || depths[iy*proj.Width+ix] >= limit {
				return true
			}
		}
	}
	return false
}

// nearest is the smallest depth in the 3 x 3 pixels around (x, y), and how
// much the depth changes between that pixel and the covered pixels around it,
// which is how far a point on that surface can lie from the buffer's value at
// its own pixel. Both are +Inf and 0 outside the buffer or over bare background.
// It reads no pixel more than nearestReach rows or columns from that of (x, y).
func nearest(depths []float64, proj *raster.Projection, x, y float64) (depth, slope float64) {
	cx, cy := int(math.Floor(x)), int(math.Floor(y))
	if cx >= nearestReach && cx < proj.Width-nearestReach && cy >= nearestReach && cy < proj.Height-nearestReach {
		if depth, slope = nearestInside(depths, proj.Width, cx, cy); !math.IsNaN(slope) {
			return depth, slope
		}
	}
	return nearestAnywhere(depths, proj, cx, cy)
}

// nearestInside is nearestAnywhere for a pixel at least nearestReach rows and
// columns from the first and the last ones, where every pixel read lies in the
// buffer. It reads the pixels in the same order, so that of equal depths the same
// one counts. A slope of NaN is no answer: max keeps a NaN where math.Max can give
// +Inf instead.
func nearestInside(depths []float64, width, cx, cy int) (depth, slope float64) {
	depth = math.Inf(1)
	at := cy*width + cx
	best := at
	for row := at - 1 - width; row < at+width; row += width {
		for i, d := range depths[row : row+3] {
			if d < depth {
				depth, best = d, row+i
			}
		}
	}
	for row := best - 1 - width; row < best+width; row += width {
		for _, d := range depths[row : row+3] {
			if !math.IsInf(d, 1) {
				slope = max(slope, math.Abs(d-depth))
			}
		}
	}
	return depth, slope
}

// nearestAnywhere is nearest for the pixel in column cx and row cy, which can
// lie at the buffer's border or outside.
func nearestAnywhere(depths []float64, proj *raster.Projection, cx, cy int) (depth, slope float64) {
	at := func(ix, iy int) float64 {
		if ix < 0 || iy < 0 || ix >= proj.Width || iy >= proj.Height {
			return math.Inf(1)
		}
		return depths[iy*proj.Width+ix]
	}
	depth = math.Inf(1)
	bx, by := cx, cy
	for dy := -1; dy <= 1; dy++ {
		for dx := -1; dx <= 1; dx++ {
			if d := at(cx+dx, cy+dy); d < depth {
				depth, bx, by = d, cx+dx, cy+dy
			}
		}
	}
	for dy := -1; dy <= 1; dy++ {
		for dx := -1; dx <= 1; dx++ {
			if d := at(bx+dx, by+dy); !math.IsInf(d, 1) {
				slope = math.Max(slope, math.Abs(d-depth))
			}
		}
	}
	return depth, slope
}

// plane returns the drawing-plane coordinates of v under proj: along the view's
// right and up axes, or over the distance from the eye for a perspective one.
func plane(v r3.Vec, proj raster.Projection) [2]float64 {
	x, y := proj.PlanePoint(v)
	return [2]float64{x, y}
}
