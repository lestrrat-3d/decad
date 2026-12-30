package brepmodify

import (
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"

	"github.com/lestrrat-3d/decad/internal/capplane"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// MeshRims names, for the triangles of a MeshSolid mesh, the plane-and-circle record each came from
// (agent-docs/faceted-source-retention-design.md §3.6). Cell[i] indexes Records for triangle i, or is negative for a
// triangle that states none. A plane group of the solid carries a record only when every triangle in it has the same
// non-negative index. The zero value states none.
type MeshRims struct {
	Cell    []int
	Records []topo.PlaneRim
	// Part[i], where set, numbers the true face triangle i is a part of, or is negative. Rounding leaves the triangles of
	// one true face on several planes; the solid's faces of one part carry one topo.SplitFace.
	Part []int
	// Flat[i], where set, states that triangle i stands for a part of a plane face and lies within Place of that plane.
	Flat []bool
	// Place is the part of the mesh's bound that is not of its chords and layers: how far a corner may lie from where
	// those put it, by the rounding of its coordinates and by the tangent junctions of the section
	// (chamferLoop.placeBound).
	Place float64
	// Surfaces names the exact surface of a part, for the Cut that uses the solid at once.
	Surfaces map[int]meshbool.TrueSurface
	// Planes gives the plane of each part that Surfaces names as one, for the body the solid is cut from.
	Planes map[int]bevelFrame
}

// bevelFrame is a plane that a flat bevel lies within delta of, in millimetres.
type bevelFrame struct {
	frame r3.Frame
	delta float64
}

// part marks the triangles from the last marked one to upTo as parts of true face face.
func (r *MeshRims) part(face, upTo int) {
	for len(r.Part) < upTo {
		r.Part = append(r.Part, face)
	}
}

// flat marks the triangles from the last marked one to upTo as lying in their true face's plane, or not.
func (r *MeshRims) flat(flat bool, upTo int) {
	for len(r.Flat) < upTo {
		r.Flat = append(r.Flat, flat)
	}
}

// Bent reports whether a triangle stands for a part of a curved face, so the mesh is no true solid of its own. A mesh that
// marks no triangle counts as bent.
func (r MeshRims) Bent() bool {
	return len(r.Flat) == 0 || slices.Contains(r.Flat, false)
}

// surface states the exact surface of part face, unless ok is false.
func (r *MeshRims) surface(face int, s meshbool.TrueSurface, ok bool) {
	if !ok {
		return
	}
	if r.Surfaces == nil {
		r.Surfaces = map[int]meshbool.TrueSurface{}
	}
	r.Surfaces[face] = s
}

// addSplitSurfaces adds to known the exact surfaces of the split faces of the solid built from rims. It must read the
// solid before another body with parts of its own is cut from it.
func addSplitSurfaces(known meshbool.SplitSurfaces, solid *topo.Body, rims MeshRims) {
	for _, f := range topobuild.Faces(solid) {
		split := f.Split()
		if split == nil {
			continue
		}
		if s, ok := rims.Surfaces[split.Part]; ok {
			known[split] = s
		}
	}
}

// bevelOf is the exact surface the chamfer's bevel of setback d lies on along segment i of the loop. At height h over the
// face it passes the segment moved by d + h into the material, so it is a plane along a line and a cone along an arc. It
// reports false for an edge that does not bound how far its true curve lies from the held one.
func (l *chamferLoop) bevelOf(i int, d float64) (meshbool.TrueSurface, bool) {
	if len(l.edges) != len(l.segs) || l.segs[i].held {
		return meshbool.TrueSurface{}, false
	}
	s, e := l.segs[i], l.edges[i]
	if s.wall.width > 0 {
		bound, ok := l.lineBound(i)
		if !ok {
			return meshbool.TrueSurface{}, false
		}
		b, ok := l.slantedBevel(s, bound, d)
		if !ok {
			return meshbool.TrueSurface{}, false
		}
		plane, ok := meshbool.SourcePlaneOfFrame(b.frame, b.delta)
		return meshbool.TrueSurface{Plane: &plane}, ok
	}
	if !e.CurveBounded || !(e.CurveBound >= 0) || math.IsInf(e.CurveBound, 0) {
		return meshbool.TrueSurface{}, false
	}
	if !s.arc {
		return l.bevelPlane(s.p0, s.p1.sub(s.p0).unit(), l.materialNormal(s, s.p0), d, 2*e.CurveBound)
	}
	moved := s.r + d
	if l.toward(s) {
		moved = s.r - d
	}
	if !(moved > 0) {
		return meshbool.TrueSurface{}, false
	}
	origin := l.to3(s.c, 0)
	return meshbool.TrueSurface{Screw: &surfacegeom.Screw{Origin: origin, Axis: l.n, Radial: l.u, Turn: l.v,
		Rho1: moved, Rho2: s.r, Z2: -d, Delta: 2*e.CurveBound + surfaceRound(origin, s.r+d)}}, true
}

// bevelPlane is the plane of a bevel of setback d that runs from p along t, for into the direction into the material.
func (l *chamferLoop) bevelPlane(p, t, into pt2, d, bound float64) (meshbool.TrueSurface, bool) {
	at := l.to3(p, 0)
	return l.planeAt(p.add(into.scale(d)), l.u.Scale(t.x).Add(l.v.Scale(t.y)), l.u.Scale(into.x).Add(l.v.Scale(into.y)).Add(l.n),
		bound+surfaceRound(at, d))
}

// planeAt is the plane through the point p of the face that holds the directions u and v.
func (l *chamferLoop) planeAt(p pt2, u, v r3.Vec, delta float64) (meshbool.TrueSurface, bool) {
	frame, err := r3.NewFrame(l.to3(p, 0), u, v)
	if err != nil {
		return meshbool.TrueSurface{}, false
	}
	plane, ok := meshbool.SourcePlaneOfFrame(frame, delta)
	return meshbool.TrueSurface{Plane: &plane}, ok
}

// surfaceRound allows for the rounding of a surface placed at a point and read within reach of it.
func surfaceRound(at r3.Vec, reach float64) float64 {
	return 0x1p-44 * (math.Abs(at.X) + math.Abs(at.Y) + math.Abs(at.Z) + reach + 1)
}

// placeBound is how far the corners verts of a cutter of the loop may lie from where its chords and layers put them:
// loose, for its tangent junctions, and the rounding. A corner on a moved arc is placed from the arc's centre, which can
// lie far from the corner, so the largest centre and radius join the reach.
func (l *chamferLoop) placeBound(verts []r3.Vec, loose float64) float64 {
	far := 0.0
	for _, s := range l.segs {
		if s.arc {
			far = max(far, math.Abs(s.c.x)+math.Abs(s.c.y)+s.r)
		}
	}
	return placeRound(verts, l.origin, far, loose)
}

// placeRound is loose and the largest rounding of verts, each placed from origin by steps of up to far.
func placeRound(verts []r3.Vec, origin r3.Vec, far, loose float64) float64 {
	reach := math.Abs(origin.X) + math.Abs(origin.Y) + math.Abs(origin.Z) + far
	round := 0.0
	for _, v := range verts {
		round = max(round, surfaceRound(v, reach))
	}
	return proofbound.AbsSumUpper(loose, round)
}

// cellRound is the allowance, in millimetres, every cell test adds for the float rounding of the plane-local
// reading of the cutter (to2 and to3) and of the tests' own arithmetic. Every distance is read down by it and every
// box grown by it.
const cellRound = 1e-9

// cellSource is what the cutter's cell certificates read from the receiver (agent-docs/modify-design.md Part R
// §8.3.2): the exact cap plane and the walls beside the run's arcs. A nil cellSource certifies nothing.
type cellSource struct {
	rim  topo.PlaneRim // O and N of the cap plane, Side zero until the Cut names the receiver's side
	side int8          // the receiver's side of the cap plane
	// unit is set when the plane's N is exactly a unit vector, so a depth from the plane can be stated (Claim C).
	unit bool
	// arcs[j] describes the run's j-th segment when it is a certifiable arc.
	arcs []cellArc
}

// cellArc is a run arc whose wall states its circle exactly.
type cellArc struct {
	ok     bool
	centre r3.Vec  // the wall's axis crossing with the cap plane, a float held exactly in the plane
	rho    float64 // the moved radius R_w -/+ d rounded to a float
	bound  float64 // how far the true arc lies from the held one, doubled and rounded up: the record's Bound
	slope  float64 // -1 when the bevel moves away from the centre as it goes down, +1 toward it
}

// capSide reads the cap face f of a loop as the record's plane: its exact plane and the side of it that holds the
// body (the same reading as capblend's band record). It reports false when the face states no exact plane.
func capSide(f *topo.Face) (rim topo.PlaneRim, side int8, unit, ok bool) {
	plane, ok := capplane.OfFace(f)
	if !ok {
		return topo.PlaneRim{}, 0, false, false
	}
	tag, isPlane := f.Surface.(surfacegeom.Plane)
	if !isPlane || !plane.HoldsFrame(tag.Frame) {
		return topo.PlaneRim{}, 0, false, false
	}
	side = -1
	if f.Reversed {
		side = 1
	}
	normal, okN := massmoment.ExactVec(tag.Frame.N())
	unit = okN && capplane.Dot(normal, normal).Cmp(big.NewRat(1, 1)) == 0
	return topo.PlaneRim{O: tag.Frame.Origin(), N: tag.Frame.N()}, side, unit, true
}

// receiverSide returns the side of the cap plane that holds the receiver when the receiver is an analytic prism at the
// identity placement and r's loop is the boundary of its cap face, whose plane is exact: the cap plane then bounds the
// prism from one side, so every group of the Cut's result lies in the closed half-space (Claim S).
func (r chamferRun) receiverSide(body *topo.Body) (int8, bool) {
	pp, isPrism := body.Payload.(prismrecord.Payload)
	if !isPrism || pp.Transform() != r3.Identity() || !r.loop.exact || r.loop.face == nil {
		return 0, false
	}
	_, side, _, ok := capSide(r.loop.face)
	return side, ok
}

// newCellSource reads the cap and the walls of run r on the receiver body for its cutter's cells. It reports nil for
// a receiver that is not an analytic prism at the identity placement, or whose cap is not one exact plane with one
// outer loop. An arc that fails a condition of §8.3.2 is simply not ok.
func (r chamferRun) newCellSource(body *topo.Body, d float64) *cellSource {
	l := r.loop
	if _, ok := r.receiverSide(body); !ok || !l.outer || len(l.face.Loops) != 1 || len(l.edges) != len(l.segs) {
		return nil
	}
	rim, side, unit, _ := capSide(l.face)
	cs := &cellSource{rim: rim, side: side, unit: unit, arcs: make([]cellArc, r.count)}
	plane, _ := capplane.OfFace(l.face)
	normal, _ := massmoment.ExactVec(rim.N)
	for j := range r.count {
		seg := r.seg(j)
		if !seg.arc {
			continue
		}
		cs.arcs[j] = r.cellArcOf(plane, normal, seg, l.edges[(r.first+j)%len(l.segs)], d)
	}
	return cs
}

// cellArcOf reads the source of one arc's cone: the wall beside the arc must be a built Cylinder with a zero normal
// bound whose axis is exactly normal to the cap plane and through the arc's centre, whose radius is the arc's, and
// the record's Bound covers the rounding of the moved radius.
func (r chamferRun) cellArcOf(plane capplane.Plane, normal [3]*big.Rat, seg loopSeg, e *topo.Edge, d float64) cellArc {
	l := r.loop
	arc, isArc := e.Curve.(surfacegeom.Arc3)
	// The cap arc and the wall share one held radius, while the denoted one is published in the edge's curve bound:
	// the true arc lies within it of the held arc. An edge with no finite bound states no circle.
	if !isArc || len(e.Faces) != 2 || !e.CurveBounded || math.IsNaN(e.CurveBound) || math.IsInf(e.CurveBound, 0) ||
		e.CurveBound < 0 {
		return cellArc{}
	}
	wall := e.Faces[0]
	if wall == l.face {
		wall = e.Faces[1]
	}
	cyl, isCyl := wall.Surface.(surfacegeom.Cylinder)
	if !isCyl || wall.NormalBound != 0 || !plane.Holds(arc.Center) {
		return cellArc{}
	}
	radius, errW := cyl.Radius.In(units.Millimeter)
	arcRadius, errA := arc.Radius.In(units.Millimeter)
	axis, okA := massmoment.ExactVec(cyl.Axis)
	origin, okO := massmoment.ExactVec(cyl.Origin)
	centre, okC := massmoment.ExactVec(arc.Center)
	if errW != nil || errA != nil || !okA || !okO || !okC || radius != seg.r || arcRadius != seg.r ||
		!capplane.Parallel(normal, axis) {
		return cellArc{}
	}
	var offset [3]*big.Rat
	for i := range offset {
		offset[i] = new(big.Rat).Sub(centre[i], origin[i])
	}
	if cross := capplane.Cross(offset, axis); cross[0].Sign() != 0 || cross[1].Sign() != 0 || cross[2].Sign() != 0 {
		return cellArc{}
	}
	rho, slope := seg.r+d, -1.0
	exact := new(big.Rat).Add(proofarith.FloatRat(seg.r), proofarith.FloatRat(d))
	if l.toward(seg) {
		rho, slope = seg.r-d, 1
		exact = new(big.Rat).Sub(proofarith.FloatRat(seg.r), proofarith.FloatRat(d))
	}
	if !(rho > 0) {
		return cellArc{}
	}
	// The moved radius may not be a float: the record states its rounding, rounded up, in the Bound.
	// Doubling a float is exact, so the doubled bound needs no further rounding up.
	bound := 2 * e.CurveBound
	if gap, _ := new(big.Rat).Abs(new(big.Rat).Sub(proofarith.FloatRat(rho), exact)).Float64(); gap != 0 {
		bound = math.Nextafter(bound+math.Nextafter(gap, math.Inf(1)), math.Inf(1))
	}
	return cellArc{ok: true, centre: arc.Center, rho: rho, slope: slope, bound: bound}
}

// stateCutSide gives Claim S to the records of body that no side names yet. The records of the cutter's certified
// cells carry a zero side, and the Cut's result group lies in the receiver's closure, in the closed half-space side of
// the cap plane. A record that already names a side belongs to an earlier cut or the receiver and is not touched.
func stateCutSide(body *topo.Body, side int8) {
	fp, ok := body.Payload.(facetedrecord.Payload)
	if !ok {
		return
	}
	stated := map[*topo.PlaneRim]*topo.PlaneRim{}
	named := func(p *topo.PlaneRim) *topo.PlaneRim {
		if p == nil || p.Side != 0 {
			return p
		}
		if q, done := stated[p]; done {
			return q
		}
		q := *p
		q.Side = side
		stated[p] = &q
		return &q
	}
	for i := range fp.Groups {
		fp.Groups[i].PlaneRim = named(fp.Groups[i].PlaneRim)
	}
	for _, f := range topobuild.Faces(body) {
		f.PlaneRim = named(f.PlaneRim)
	}
}

// box2 is an axis-aligned box of the cap plane's coordinates.
type box2 struct{ lo, hi pt2 }

func (b box2) grow(g float64) box2 {
	return box2{pt2{b.lo.x - g, b.lo.y - g}, pt2{b.hi.x + g, b.hi.y + g}}
}

func (b box2) corners() [4]pt2 {
	return [4]pt2{b.lo, {b.hi.x, b.lo.y}, b.hi, {b.lo.x, b.hi.y}}
}

// distToPoint is the distance from p to the box, zero inside.
func (b box2) distToPoint(p pt2) float64 {
	return math.Hypot(max(b.lo.x-p.x, 0, p.x-b.hi.x), max(b.lo.y-p.y, 0, p.y-b.hi.y))
}

func distPointSegment(p, a, b pt2) float64 {
	ab := b.sub(a)
	t := 0.0
	if l2 := ab.dot(ab); l2 > 0 {
		t = min(max(p.sub(a).dot(ab)/l2, 0), 1)
	}
	return p.dist(a.add(ab.scale(t)))
}

// segmentMeetsBox reports whether the segment ab meets the box (Liang-Barsky).
func segmentMeetsBox(a, b pt2, box box2) bool {
	t0, t1 := 0.0, 1.0
	dx, dy := b.x-a.x, b.y-a.y
	for _, c := range [4][2]float64{{-dx, a.x - box.lo.x}, {dx, box.hi.x - a.x}, {-dy, a.y - box.lo.y}, {dy, box.hi.y - a.y}} {
		p, q := c[0], c[1]
		switch {
		case p == 0:
			if q < 0 {
				return false
			}
		case p < 0:
			t0 = max(t0, q/p)
		default:
			t1 = min(t1, q/p)
		}
	}
	return t0 <= t1
}

// distToSegment is a lower bound of the distance between the box and the segment ab.
func (b box2) distToSegment(from, to pt2) float64 {
	if segmentMeetsBox(from, to, b) {
		return 0
	}
	best := min(b.distToPoint(from), b.distToPoint(to))
	for _, c := range b.corners() {
		best = min(best, distPointSegment(c, from, to))
	}
	return best
}

// distToCircle is a lower bound of the distance between the box and the circle about c of radius r, hence of its
// distance to any arc of the circle.
func (b box2) distToCircle(c pt2, r float64) float64 {
	far := 0.0
	for _, p := range b.corners() {
		far = max(far, p.dist(c))
	}
	return max(0, b.distToPoint(c)-r, r-far)
}

// chainPiece is one piece of a run's chain definition other than the arc a cell stands on: a line, or the circle
// of an arc.
type chainPiece struct {
	a, b pt2
	arc  bool
	c    pt2
	r    float64
}

func (p chainPiece) dist(b box2) float64 {
	if p.arc {
		return b.distToCircle(p.c, p.r)
	}
	return b.distToSegment(p.a, p.b)
}

// cellRegion is what the tests of one run's arc segment read: the wedge of the arc, widened over its run-outs, and
// the pieces of the chain beside it.
type cellRegion struct {
	seg    loopSeg
	lo, hi float64 // the wedge's angular range about the arc's centre, relative to its counter-clockwise start
	base   float64 // the angle of that start
	others []chainPiece
}

// wrapAngle reduces a to (-pi, pi].
func wrapAngle(a float64) float64 {
	a = math.Mod(a, 2*math.Pi)
	switch {
	case a > math.Pi:
		a -= 2 * math.Pi
	case a <= -math.Pi:
		a += 2 * math.Pi
	}
	return a
}

// regionOf reads the wedge of run segment j and the chain's other pieces. The wedge is the arc's own span, extended
// through the run-out of an end that follows the arc's own circle (arcRunOut). An end extension or run-out on another
// circle is another piece of the chain. It reports false for a wedge of half a turn or more.
func (r chamferRun) regionOf(cr cutterRings, j int) (cellRegion, bool) {
	seg := r.seg(j)
	start, sweep := math.Atan2(seg.p0.y-seg.c.y, seg.p0.x-seg.c.x), seg.sweep()
	if !seg.ccw {
		start = math.Atan2(seg.p1.y-seg.c.y, seg.p1.x-seg.c.x)
	}
	reg := cellRegion{seg: seg, lo: 0, hi: sweep, base: start}
	rel := func(p pt2) float64 { return wrapAngle(math.Atan2(p.y-seg.c.y, p.x-seg.c.x) - start) }
	ends := [2]struct {
		seg  loopSeg
		from pt2
		tan  pt2
		ext  float64
		idx  int
		last bool
	}{
		{r.seg(0), r.seg(0).p0, tangent(r.seg(0), r.seg(0).p0).scale(-1), cr.extS, 0, false},
		{r.seg(r.count - 1), r.seg(r.count - 1).p1, tangent(r.seg(r.count-1), r.seg(r.count-1).p1), cr.extE, r.count - 1, true},
	}
	for i, e := range ends {
		switch {
		case cr.runOut.cells[i] > 0 && e.idx == j:
			// The run-out follows s's own circle.
			angle := rel(e.from) + cr.runOut.alpha[i]
			reg.lo, reg.hi = min(reg.lo, angle), max(reg.hi, angle)
		case cr.runOut.cells[i] > 0:
			reg.others = append(reg.others, chainPiece{arc: true, c: e.seg.c, r: e.seg.r})
		default:
			reg.others = append(reg.others, chainPiece{a: e.from, b: e.from.add(e.tan.scale(e.ext))})
		}
	}
	for i := range r.count {
		if i == j {
			continue
		}
		other := r.seg(i)
		if other.arc {
			reg.others = append(reg.others, chainPiece{arc: true, c: other.c, r: other.r})
		} else {
			reg.others = append(reg.others, chainPiece{a: other.p0, b: other.p1})
		}
	}
	return reg, reg.hi-reg.lo < math.Pi-1e-6
}

// inWedge reports whether every corner of the box lies strictly inside the arc's wedge, and the box misses the
// wedge's apex: a box inside a wedge of less than a half turn lies in it whole.
func (g cellRegion) inWedge(b box2) bool {
	const margin = 1e-9
	if b.distToPoint(g.seg.c) <= cellRound {
		return false
	}
	for _, p := range b.corners() {
		a := wrapAngle(math.Atan2(p.y-g.seg.c.y, p.x-g.seg.c.x) - g.base)
		if !(a > g.lo+margin && a < g.hi-margin) {
			return false
		}
	}
	return true
}

// cellGeom is one cell's held triangles in the cap plane's coordinates and heights above the cap.
type cellGeom struct {
	tris [][3][3]float64
}

// slab is the box, in the cap plane, of the cell clipped to the heights hLo <= h <= hHi. It reports false when
// no piece of the cell lies in the slab.
func (c cellGeom) slab(hLo, hHi float64) (box2, bool) {
	out := box2{pt2{math.Inf(1), math.Inf(1)}, pt2{math.Inf(-1), math.Inf(-1)}}
	found := false
	for _, t := range c.tris {
		poly := t[:]
		for _, bound := range [2]struct {
			at   float64
			keep func(h float64) bool
		}{{hLo, func(h float64) bool { return h >= hLo }}, {hHi, func(h float64) bool { return h <= hHi }}} {
			poly = clipPolygon(poly, bound.at, bound.keep)
		}
		for _, p := range poly {
			found = true
			out.lo = pt2{min(out.lo.x, p[0]), min(out.lo.y, p[1])}
			out.hi = pt2{max(out.hi.x, p[0]), max(out.hi.y, p[1])}
		}
	}
	return out, found
}

// clipPolygon keeps the part of poly whose height (the third coordinate) satisfies keep, a half-space bounded by the
// height at.
func clipPolygon(poly [][3]float64, at float64, keep func(float64) bool) [][3]float64 {
	var out [][3]float64
	for i, a := range poly {
		b := poly[(i+1)%len(poly)]
		inA, inB := keep(a[2]), keep(b[2])
		if inA {
			out = append(out, a)
		}
		if inA != inB {
			f := (at - a[2]) / (b[2] - a[2])
			out = append(out, [3]float64{a[0] + f*(b[0]-a[0]), a[1] + f*(b[1]-a[1]), at})
		}
	}
	return out
}

// edgeClearance is how far a box must lie from every outline edge of the cap: the width of an exact edge, the
// rounding allowance, and twice the sagitta of the chords the parity test reads the outline by.
const edgeClearance = 2*fineSagitta + cellRound

// certifier holds one run's cell tests.
type certifier struct {
	run     chamferRun
	d, over float64
	ends    [2]runEnd
	poly    []pt2
	bound   float64
}

// capDomain reports whether the whole box lies inside the cap face's true region: it keeps clear of every outline
// edge, and one corner lies inside the held outline.
func (c certifier) capDomain(b box2) bool {
	for _, s := range c.run.loop.segs {
		var dist float64
		if s.arc {
			dist = b.distToCircle(s.c, s.r)
		} else {
			dist = b.distToSegment(s.p0, s.p1)
		}
		if !(dist > edgeClearance) {
			return false
		}
	}
	return contains(c.poly, b.lo) == c.run.loop.outer
}

// clearOfClips reports whether the box lies outside the discs the end clips and their relief polygons reach.
func (c certifier) clearOfClips(b box2) bool {
	for _, e := range c.ends {
		if !e.concave {
			continue
		}
		reach := max(e.clipRadius(c.d, c.over), c.run.loop.relief)
		if !(b.distToPoint(e.v) > reach+cellRound) {
			return false
		}
	}
	return true
}

// clearOfOthers reports whether every other piece of the chain lies farther than within from the box.
func (g cellRegion) clearOfOthers(b box2, within float64) bool {
	for _, p := range g.others {
		if !(p.dist(b) > within+cellRound) {
			return false
		}
	}
	return true
}

// passes runs the tests of one slice: the box e grown by eta must lie in the cap, inside the wedge, clear of the
// clips, and farther than within + eta from every other piece.
func (c certifier) passes(g cellRegion, e box2, eta, within float64) bool {
	plus := e.grow(eta)
	return c.capDomain(plus) && g.inWedge(plus) && c.clearOfClips(plus) && g.clearOfOthers(plus, within+eta)
}

// certify decides one cell: it returns the record the cell's triangles carry, or false for none. The cell stands on
// arc a of the run segment region g. Claim P holds when the tests pass on the slab of the cell about the cap plane.
// Claim C holds to the deepest ring depth to which every depth slice passes.
func (c certifier) certify(src *cellSource, a cellArc, g cellRegion, cell cellGeom, heights []float64) (topo.PlaneRim, bool) {
	// Every test reads the cell through the arc's own bound as well: the true circle lies within it of the held one.
	b := c.bound + cellRound + a.bound
	e, ok := cell.slab(-b, b)
	if !ok || !c.passes(g, e.grow(b), b, c.d) {
		return topo.PlaneRim{}, false
	}
	rim := src.rim
	rim.C, rim.R, rim.Bound = a.centre, a.rho, a.bound
	if !src.unit {
		return rim, true
	}
	// Each slice runs between two ring depths, at most d deep: the bevel exists between the cap and the wall.
	depth := 0.0
	for k := 0; k+1 < len(heights); k++ {
		lo, hi := max(-heights[k], 0), min(-heights[k+1], c.d)
		if hi <= lo {
			continue
		}
		e, ok := cell.slab(-hi-b, -lo+b)
		if !ok || !c.passes(g, e.grow(b), b, c.d-lo) {
			break
		}
		depth = hi
	}
	if depth > 0 {
		rim.K, rim.H = a.slope, depth
	}
	return rim, true
}

// arcColumns returns, for each segment of the run, the column of the inner ring that holds its first interior sample,
// or -1 for a line: the layout polyline builds (the start, the samples of each arc, the corner after each segment).
func (r chamferRun) arcColumns(cr cutterRings) []int {
	out := make([]int, r.count)
	at := 1
	if cr.runOut.cells[0] > 0 {
		at = cr.runOut.cells[0] + 1
	} else if r.seg(0).arc {
		at = 2
	}
	last := r.seg(r.count - 1)
	for j := range r.count {
		out[j] = -1
		if r.seg(j).arc {
			out[j] = at
			at += cr.cells[j] - 1
		}
		if j < r.count-1 || last.arc {
			at++
		}
	}
	return out
}

// trueFaces numbers, for each ring edge j to j+1 of the cutter, the true face its cells are parts of: a segment's bevel
// or the straight extension past an end. An edge on the margin side is negative. It follows polyline's layout.
func (r chamferRun) trueFaces(cr cutterRings) []int {
	var faces []int
	add := func(face, edges int) {
		for range edges {
			faces = append(faces, face)
		}
	}
	first, last := r.seg(0), r.seg(r.count-1)
	switch {
	case cr.runOut.cells[0] > 0:
		// The run-out follows the segment's own circle, so it is part of the same cone.
		add(0, cr.runOut.cells[0])
	case first.arc:
		add(r.count, 1)
	}
	for j := range r.count {
		add(j, cr.cells[j])
	}
	switch {
	case cr.runOut.cells[1] > 0:
		add(r.count-1, cr.runOut.cells[1])
	case last.arc:
		add(r.count+1, 1)
	}
	out := make([]int, len(cr.rings[0]))
	for j := range out {
		from := j
		if cr.flipped {
			from = len(out) - 2 - j
		}
		out[j] = -1
		if from >= 0 && from < len(faces) {
			out[j] = faces[from]
		}
	}
	return out
}

// markCells certifies the interior cells of the run's arcs and names, in m.rims, the record of each certified cell's
// triangles (agent-docs/modify-design.md Part R §8.3.2). cellEnd[j] is where the triangles of the cell between rings
// columns j and j+1 end. A cell is a candidate only when both of its columns are interior samples of one arc: a cell
// at a tangent junction, a mitre corner, a run-out, an end extension or the margin states none.
func (r chamferRun) markCells(m *cutterMesh, cr cutterRings, src *cellSource, cellEnd []int, d, over float64) {
	l := r.loop
	ends, _ := r.ends()
	cert := certifier{run: r, d: d, over: over, ends: ends, poly: l.fineBoundary(), bound: m.bound}
	n := len(cr.rings[0])
	columns := r.arcColumns(cr)
	for js := range r.count {
		if columns[js] < 0 || !src.arcs[js].ok {
			continue
		}
		region, ok := r.regionOf(cr, js)
		if !ok {
			continue
		}
		for k := 1; k <= cr.cells[js]-2; k++ {
			j := columns[js] + k - 1
			if cr.flipped {
				j = n - 2 - j
			}
			from := 0
			if j > 0 {
				from = cellEnd[j-1]
			}
			var cell cellGeom
			for _, t := range m.tris[from:cellEnd[j]] {
				var tri [3][3]float64
				for i, v := range t {
					p := l.to2(m.verts[v])
					tri[i] = [3]float64{p.x, p.y, m.verts[v].Sub(l.origin).Dot(l.n)}
				}
				cell.tris = append(cell.tris, tri)
			}
			rim, ok := cert.certify(src, src.arcs[js], region, cell, cr.heights)
			if !ok {
				continue
			}
			if m.rims.Cell == nil {
				m.rims.Cell = make([]int, len(m.tris))
				for i := range m.rims.Cell {
					m.rims.Cell[i] = -1
				}
			}
			for t := from; t < cellEnd[j]; t++ {
				m.rims.Cell[t] = len(m.rims.Records)
			}
			m.rims.Records = append(m.rims.Records, rim)
		}
	}
}
