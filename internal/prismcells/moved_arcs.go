package prismcells

import (
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/sketch"
)

// WallShift is what MovedWalls is told of one wall. By bounds how far the wall lies from the one it denotes
// (ArcRadiusShift). Axis marks a wall that lies exactly on the line both operands are turned about.
// Blend marks the wall a junction blend added: a fillet's arc or a chamfer's line, which in the denoted loop meets the
// carrier of a wall beside it only at their shared point.
type WallShift struct {
	By    float64
	Axis  bool
	Blend bool
}

// MovedWalls bounds how far the arrangement of a and b, the two operands' outer loops, moves where shiftsA and shiftsB
// say how far each of their walls lies from the one it denotes. The returned distance is at least every shift. ok is false, and the caller misses, where the cells read from the held walls are not proven to be
// those of the denoted ones up to that distance.
//
// sameWalls reports that the result's walls are also the denoted result's. It is false where a shifted wall meets at a
// vertex where walls on three or more carriers end: the denoted ones need not pass through one point there, and a face
// no recorded wall stands for can lie between them, within the distance.
//
// Both loops lie on one side of the axis, so no point beyond a wall on it belongs to either operand, and such a wall
// bounds nothing there. What the other operand does beside it is the other operand's own corner, which its shift already
// bounds. Of the remaining walls it reads every pair, one of each operand, of which at least one is shifted. Let d be the sum of their shifts.
// The denoted walls can only meet at a point within d of both held walls, so each pair must be one of these:
//
//   - apart: the held walls stay more than d apart, so the denoted ones do not meet;
//   - met at a vertex of the arrangement, whether it cut a wall there or both walls end there. meetingOf bounds how far
//     every such point near the vertex lies from it, and otherCrossing proves that there is none elsewhere;
//   - an arc and a line of the other operand that touches it where the arc's own record does (tangentMeet). Where the
//     result's boundary leaves the vertex along that line only, no vertex of it moves and the contact is charged d.
//     Elsewhere it is charged the length the contact can slide along the line;
//   - one carrier with a shared span, which is charged its gap and d;
//   - a blend wall and a wall of the other operand on the carrier of an unshifted wall beside it (footMeet).
//
// slid reports that the arrangement holds a tangent contact. The result's straight walls can then lie off the denoted
// ones by moved, with no arc of it left to say so, so a caller marks its lines as shifted.
//
// A vertex and a span must also lie on the boundary of the selected cells. A cell that appears or vanishes there then
// lies within the charge of the result's boundary. Away from it nothing would state such a cell, as where an empty
// result has a touch.
func (d SceneDelta) MovedWalls(budget *proofbound.WorkBudget, tags map[sketch.Entity]Origin, profiles, selected []*sketch.Profile,
	a, b momentinput.LoopRecord, shiftsA, shiftsB []WallShift) (moved float64, sameWalls, slid, ok bool, err error) {
	shift := func(o Origin) WallShift {
		shifts := shiftsA
		if o.IsB {
			shifts = shiftsB
		}
		if o.Hole >= 0 || o.Segment >= len(shifts) {
			return WallShift{}
		}
		return shifts[o.Segment]
	}
	for _, shifts := range [2][]WallShift{shiftsA, shiftsB} {
		for _, s := range shifts {
			moved = max(moved, s.By)
		}
	}
	if moved == 0 {
		return 0, true, false, true, nil
	}
	// displaced is the two walls' displacements, both zero for a pair that needs no reading. A wall that only its walk
	// displaced is charged by ChargeCrossings. Beside a shifted one it adds to the sum.
	displaced := func(x, y Origin) (float64, float64) {
		dx, dy := shift(x), shift(y)
		if dx.Axis || dy.Axis || dx.By == 0 && dy.By == 0 {
			return 0, 0
		}
		walk := func(o Origin) float64 {
			if o.IsB {
				return d.B
			}
			return d.A
		}
		return plus(dx.By, walk(x)), plus(dy.By, walk(y))
	}
	loops := map[bool]momentinput.LoopRecord{false: a, true: b}
	touch := func(x, y Origin) bool {
		if x.IsB == y.IsB {
			return false
		}
		if shift(y).Blend {
			x, y = y, x
		}
		dx, dy := displaced(x, y)
		return shift(x).Blend && shift(y).By == 0 && x.Hole < 0 && y.Hole < 0 &&
			footMeet(loops[x.IsB], x.Segment, loops[y.IsB], y.Segment, plus(dx, dy),
				func(i int) bool { return shift(Origin{IsB: x.IsB, Hole: -1, Segment: i}).By == 0 })
	}
	coincident, ok, err := crossOperandEdges(budget, tags, profiles)
	if err != nil || !ok {
		return 0, false, false, false, err
	}
	pairOf := func(x, y Origin) [2]int {
		if x.IsB {
			x, y = y, x
		}
		return [2]int{x.Segment, y.Segment}
	}
	spans := coincident.where(func(named, losing sketch.Entity) bool {
		dx, dy := displaced(tags[named], tags[losing])
		return dx != 0 || dy != 0
	})
	joined := map[[2]int]bool{}
	for _, span := range spans.Spans {
		x, y := tags[span.Named], tags[span.Losing]
		dx, dy := displaced(x, y)
		moved = max(moved, plus(spans.Gap(), plus(dx, dy)))
		joined[pairOf(x, y)] = true
	}
	if ok, err := spans.OnBoundary(budget, selected); err != nil || !ok {
		return 0, false, false, false, err
	}

	vertices, ok, err := arrangedVertices(budget, profiles)
	if err != nil || !ok {
		return 0, false, false, false, err
	}
	walked, err := boundaryEdges(budget, selected)
	if err != nil {
		return 0, false, false, false, err
	}
	boundary := boundaryVertices(walked)
	met := map[[2]int][]meeting{}
	slivers := false
	// read is the pairs tangentMeet read. Its one meeting holds every point the two walls can share.
	read := map[[2]int]bool{}
	for at, ends := range vertices {
		for i := range ends {
			for j := i + 1; j < len(ends); j++ {
				if err := budget.Step(); err != nil {
					return 0, false, false, false, err
				}
				p, q := ends[i], ends[j]
				if p.edge.Entity == q.edge.Entity || coincident.JoinedAt(p.edge.Entity, q.edge.Entity, at) || recordedCorner(tags, p, q) {
					continue
				}
				x, okX := tags[p.edge.Entity]
				y, okY := tags[q.edge.Entity]
				if !okX || !okY {
					return 0, false, false, false, nil
				}
				dx, dy := displaced(x, y)
				if dx == 0 && dy == 0 || touch(x, y) {
					continue
				}
				m, ok := meetingOf(p, q, dx, dy)
				tangent := false
				if !ok {
					line := q.seg
					m, ok = tangentMeet(loops, shift, at, x, y, dx, dy)
					if !ok {
						line = p.seg
						m, ok = tangentMeet(loops, shift, at, y, x, dy, dx)
					}
					tangent = ok
					// Only one of dx and dy is not zero here: the arc's.
					if ok && onlyAlong(walked, ends, line) {
						m.charge = max(dx, dy)
					}
				}
				if !ok || !boundary[at] {
					return 0, false, false, false, nil
				}
				moved = max(moved, m.charge)
				if x.IsB != y.IsB {
					met[pairOf(x, y)] = append(met[pairOf(x, y)], m)
					read[pairOf(x, y)] = read[pairOf(x, y)] || tangent
				}
				if tangent {
					slivers = true
				}
			}
		}
	}

	for i, wallA := range a.Segments {
		for j, wallB := range b.Segments {
			if err := budget.Step(); err != nil {
				return 0, false, false, false, err
			}
			dx, dy := displaced(Origin{Hole: -1, Segment: i}, Origin{IsB: true, Hole: -1, Segment: j})
			if dx == 0 && dy == 0 || touch(Origin{Hole: -1, Segment: i}, Origin{IsB: true, Hole: -1, Segment: j}) {
				continue
			}
			sum := plus(dx, dy)
			pair := [2]int{i, j}
			apart := false
			switch {
			case read[pair]:
				apart = !joined[pair]
			case joined[pair]:
				apart = len(met[pair]) == 0 && endsApart(wallA, wallB, sum)
			case len(met[pair]) > 0:
				apart = otherCrossing(wallA, wallB, met[pair], sum)
			default:
				apart = wallsApart(wallA, wallB, sum)
			}
			if !apart {
				return 0, false, false, false, nil
			}
		}
	}
	// A tangent contact that the shift opens into two crossings leaves a sliver no recorded wall stands for.
	return moved, !slivers && !crowdedVertex(vertices, tags, shift), slivers, true, nil
}

// footMeet reports that wall j of other meets the blend wall i of loop only where i meets its own neighbor, an exact
// wall on j's carrier. The denoted blend wall reaches that carrier there and nowhere else, and it meets j as it meets the
// neighbor, so the meeting moves only along the carrier, as far as the foot does. Both ends of j must lie more than
// reach from that point: the point itself is only that close to the held one.
func footMeet(loop momentinput.LoopRecord, i int, other momentinput.LoopRecord, j int, reach float64,
	exact func(int) bool) bool {
	n := len(loop.Segments)
	if i >= n || j >= len(other.Segments) {
		return false
	}
	var from, to momentinput.Point2
	switch added := loop.Segments[i].(type) {
	case ArcSeg:
		from, to = added.Start, added.End
	case LineSeg:
		from, to = added.Start, added.End
	default:
		return false
	}
	wall := other.Segments[j]
	ends, ok := clearPartOf(wall)
	r, okR := floatRats(reach)
	if !ok || !okR || ends.low != nil {
		return false
	}
	r2 := r[0].Mul(r[0], r[0])
	for _, k := range [2]int{(i + n - 1) % n, (i + 1) % n} {
		line, ok := loop.Segments[k].(LineSeg)
		if !ok || !exact(k) || !SameCarrier(line, wall) {
			continue
		}
		for _, p := range [2]momentinput.Point2{from, to} {
			if p != line.Start && p != line.End {
				continue
			}
			at, ok := floatRats(p.U, p.V)
			if ok && squaredGap(at, ends.a).Cmp(r2) > 0 && squaredGap(at, ends.b).Cmp(r2) > 0 {
				return true
			}
		}
	}
	return false
}

// tangentMeet is the meeting at the vertex at of the arc c and the line l of the other operand, where the record of c's
// own loop makes them tangent there: at is an end of c, the wall of c's loop beside it is an unshifted line on l's
// carrier, and that line is exactly square to c's radius. c lies within dc of the arc it denotes and l on its own, so dl
// must be zero. A point of the denoted arc on l's line lies within dc of the held circle, of radius r, so it lies within
// sqrt(2*r*dc + dc^2) of at. That length is the meeting's reach and charge: the walls' ends move by dc only across the
// line, but where they cross slides along it. Both ends of l must lie farther than that from at.
func tangentMeet(loops map[bool]momentinput.LoopRecord, shift func(Origin) WallShift, at [2]float64, c, l Origin,
	dc, dl float64) (meeting, bool) {
	if c.IsB == l.IsB || c.Hole >= 0 || l.Hole >= 0 || dc == 0 || dl != 0 {
		return meeting{}, false
	}
	own, other := loops[c.IsB], loops[l.IsB]
	n := len(own.Segments)
	if c.Segment >= n || l.Segment >= len(other.Segments) {
		return meeting{}, false
	}
	arc, isArc := own.Segments[c.Segment].(ArcSeg)
	wall, isLine := other.Segments[l.Segment].(LineSeg)
	if !isArc || !isLine || !WholeSegmentRange(arc.TStart, arc.TEnd) {
		return meeting{}, false
	}
	p := momentinput.Point2{U: at[0], V: at[1]}
	start, end := radiusSquares(arc)
	radius := start
	switch p {
	case arc.Start:
	case arc.End:
		radius = end
	default:
		return meeting{}, false
	}
	v, ok := floatRats(p.U, p.V, arc.Center.U, arc.Center.V)
	r, okR := floatRats(dc)
	if !ok || !okR || start == nil || radius == nil || radius.Cmp(start) != 0 {
		return meeting{}, false
	}
	au, av := new(big.Rat).Sub(v[0], v[2]), new(big.Rat).Sub(v[1], v[3])
	for _, k := range [2]int{(c.Segment + n - 1) % n, (c.Segment + 1) % n} {
		line, ok := own.Segments[k].(LineSeg)
		if !ok || p != line.Start && p != line.End || shift(Origin{IsB: c.IsB, Hole: -1, Segment: k}).By != 0 ||
			!SameCarrier(line, wall) {
			continue
		}
		dir, ok := floatRats(line.Start.U, line.Start.V, line.End.U, line.End.V)
		if !ok || ratDot([2]*big.Rat{au, av}, [2]*big.Rat{
			new(big.Rat).Sub(dir[2], dir[0]), new(big.Rat).Sub(dir[3], dir[1])}).Sign() != 0 {
			continue
		}
		rUp := proofarith.FloatRat(proofbound.RatSqrtUp(start))
		ends, okEnds := floatRats(wall.Start.U, wall.Start.V, wall.End.U, wall.End.V)
		if rUp == nil || !okEnds {
			return meeting{}, false
		}
		// 2*r*dc + dc^2
		square := new(big.Rat).Mul(new(big.Rat).Add(new(big.Rat).Add(rUp, rUp), r[0]), r[0])
		slide := proofbound.RatSqrtUp(square)
		s := proofarith.FloatRat(slide)
		if s == nil {
			return meeting{}, false
		}
		reach2 := new(big.Rat).Mul(s, s)
		if squaredGap(v[:2], ends[:2]).Cmp(reach2) <= 0 || squaredGap(v[:2], ends[2:]).Cmp(reach2) <= 0 {
			return meeting{}, false
		}
		return meeting{at: [2]*big.Rat{v[0], v[1]}, reach: slide, charge: slide}, true
	}
	return meeting{}, false
}

// crowdedVertex reports a vertex with a shifted wall where walls on three or more carriers end. A wall on the axis
// bounds nothing here.
func crowdedVertex(vertices map[[2]float64][]vertexEnd, tags map[sketch.Entity]Origin, shift func(Origin) WallShift) bool {
	for _, ends := range vertices {
		shifted := false
		var walls []momentinput.CurveSegment
		for _, e := range ends {
			wall := shift(tags[e.edge.Entity])
			if wall.Axis {
				continue
			}
			shifted = shifted || wall.By != 0
			if !slices.ContainsFunc(walls, func(w momentinput.CurveSegment) bool { return SameCarrier(w, e.seg) }) {
				walls = append(walls, e.seg)
			}
		}
		if shifted && len(walls) >= 3 {
			return true
		}
	}
	return false
}

// SameCarrier reports that a and b lie on one line or one circle, read exactly. A segment with no carrier matches none.
func SameCarrier(a, b momentinput.CurveSegment) bool {
	x, errX := carrierOf(a)
	y, errY := carrierOf(b)
	if errX != nil || errY != nil || x.line != y.line {
		return false
	}
	if !x.line {
		return x.cu.Cmp(y.cu) == 0 && x.cv.Cmp(y.cv) == 0 && x.r2.Cmp(y.r2) == 0
	}
	first, okA := a.(LineSeg)
	second, okB := b.(LineSeg)
	if !okA || !okB || ratCross([2]*big.Rat{x.du, x.dv}, [2]*big.Rat{y.du, y.dv}).Sign() != 0 {
		return false
	}
	at, ok := floatRats(first.Start.U, first.Start.V, second.Start.U, second.Start.V)
	return ok && ratCross([2]*big.Rat{x.du, x.dv},
		[2]*big.Rat{new(big.Rat).Sub(at[2], at[0]), new(big.Rat).Sub(at[3], at[1])}).Sign() == 0
}

// plus is the sum of two displacements, rounded up, and exactly the other where one is zero.
func plus(a, b float64) float64 {
	if a == 0 || b == 0 {
		return a + b
	}
	return proofbound.AbsSumUpper(a, b)
}

// where is the part of r whose spans' two entities, named first, keep holds.
func (r CoincidentReading) where(keep func(named, losing sketch.Entity) bool) CoincidentReading {
	out := CoincidentReading{Edges: map[edgeSpan]Coincidence{}}
	for _, span := range r.Spans {
		if keep(span.Named, span.Losing) {
			out.Spans = append(out.Spans, span)
		}
	}
	for key, edge := range r.Edges {
		if keep(key.entity, edge.Partner) {
			out.Edges[key] = edge
		}
	}
	return out
}

// boundaryEdges is how many of the selected cells walk each edge.
func boundaryEdges(budget *proofbound.WorkBudget, selected []*sketch.Profile) (map[edgeSpan]walkedEdge, error) {
	walked := map[edgeSpan]walkedEdge{}
	for _, p := range selected {
		for _, loop := range append([][]sketch.BoundaryEdge{p.Outer}, p.Holes...) {
			for _, e := range loop {
				if err := budget.Step(); err != nil {
					return nil, err
				}
				k := edgeSpan{entity: e.Entity, t0: e.TStart, t1: e.TEnd}
				w := walked[k]
				w.cells++
				if n := len(e.Polyline); n > 0 {
					w.ends = [2][2]float64{e.Polyline[0], e.Polyline[n-1]}
					w.placed = true
				}
				walked[k] = w
			}
		}
	}
	return walked, nil
}

// walkedEdge is one edge of the selected cells. It lies on the result's boundary where one cell walks it.
type walkedEdge struct {
	cells  int
	ends   [2][2]float64
	placed bool
}

// boundaryVertices is the vertices at the ends of the edges on the result's boundary.
func boundaryVertices(walked map[edgeSpan]walkedEdge) map[[2]float64]bool {
	out := map[[2]float64]bool{}
	for _, w := range walked {
		if w.cells == 1 && w.placed {
			out[w.ends[0]], out[w.ends[1]] = true, true
		}
	}
	return out
}

// onlyAlong reports that every edge of the result's boundary among ends lies on line's carrier.
func onlyAlong(walked map[edgeSpan]walkedEdge, ends []vertexEnd, line momentinput.CurveSegment) bool {
	for _, e := range ends {
		k := edgeSpan{entity: e.edge.Entity, t0: e.edge.TStart, t1: e.edge.TEnd}
		if walked[k].cells == 1 && !SameCarrier(e.seg, line) {
			return false
		}
	}
	return true
}

// meeting is a vertex where two walls meet: every point near it that lies within the walls' displacements of both
// carriers is within reach of at. charge is what the result is charged for it.
type meeting struct {
	at            [2]*big.Rat
	reach, charge float64
}

// meetingOf is junctionChargeDeltas for walls within d1 and d2 of the ones they denote, at a vertex the arrangement need
// not have computed. Where a wall ends there by itself, its recorded corner can lie off the other carrier, since sketch
// joins points that agree to round-off, so the corner's distance from each carrier adds to that carrier's displacement.
func meetingOf(a, b vertexEnd, d1, d2 float64) (meeting, bool) {
	at, pointErr, err := junctionPoint(a, b)
	if err != nil {
		return meeting{}, false
	}
	if !cutAt(a.edge, a.seg, a.t) || !cutAt(b.edge, b.seg, b.t) {
		g1, ok1 := carrierGap(at, a.seg)
		g2, ok2 := carrierGap(at, b.seg)
		if !ok1 || !ok2 {
			return meeting{}, false
		}
		d1, d2 = plus(d1, g1), plus(d2, g2)
	}
	charge, ok := junctionChargeAt(a.seg, b.seg, at, pointErr, d1, d2)
	return meeting{at: at, reach: plus(charge, pointErr), charge: charge}, ok
}

// carrierGap bounds the distance from p to seg's carrier.
func carrierGap(p [2]*big.Rat, seg CurveSegment) (float64, bool) {
	c, err := carrierOf(seg)
	if err != nil {
		return 0, false
	}
	if c.line {
		line, ok := seg.(LineSeg)
		if !ok {
			return 0, false
		}
		start, ok := floatRats(line.Start.U, line.Start.V)
		length := dot(c.du, c.dv, c.du, c.dv)
		if !ok || length.Sign() == 0 {
			return 0, false
		}
		off := cross(c.du, c.dv, new(big.Rat).Sub(p[0], start[0]), new(big.Rat).Sub(p[1], start[1]))
		return proofbound.RatSqrtUp(off.Quo(off.Mul(off, off), length)), true
	}
	from := squaredGap(p[:], []*big.Rat{c.cu, c.cv})
	// | |p-C| - R | = | |p-C|^2 - R^2 | / (|p-C| + R), with each length of the sum taken down.
	sum := new(big.Rat).Add(proofarith.FloatRat(proofbound.RatSqrtDown(from)), proofarith.FloatRat(proofbound.RatSqrtDown(c.r2)))
	if sum.Sign() <= 0 {
		return 0, false
	}
	off := from.Sub(from, c.r2)
	return proofbound.RatFloatUp(off.Quo(off.Abs(off), sum)), true
}

// otherCrossing reports that two walls a and b, which meet at the given vertices, come within displaced, the sum of
// their displacements, of each other nowhere else.
//
// Two lines cross once. A line and a circle, and two circles, are symmetric about the line through a centre square to
// the line, or through both centres. Along either carrier, half of it on each side of that line, the distance to the
// other carrier's centre only grows or only falls. So the points near both carriers form one piece about each of their
// two crossings, each the other's mirror image, and a meeting's reach holds the whole piece it is in. The second piece
// is either that of another vertex, or its image of the first vertex must lie clear of one of the two walls.
func otherCrossing(a, b momentinput.CurveSegment, met []meeting, displaced float64) bool {
	for i, m := range met {
		for _, other := range met[:i] {
			apart, ok := floatRats(plus(m.reach, other.reach))
			if ok && squaredGap(m.at[:], other.at[:]).Cmp(apart[0].Mul(apart[0], apart[0])) > 0 {
				return true
			}
		}
	}
	x, errX := carrierOf(a)
	y, errY := carrierOf(b)
	if errX != nil || errY != nil {
		return false
	}
	if x.line && y.line {
		return true
	}
	if y.line {
		x, y = y, x
	}
	// The axis of symmetry runs through y's centre, square to (nu, nv).
	nu, nv := x.du, x.dv
	if !x.line {
		nu, nv = new(big.Rat).Sub(x.cv, y.cv), new(big.Rat).Sub(y.cu, x.cu)
	}
	length := dot(nu, nv, nu, nv)
	if length.Sign() == 0 {
		return false
	}
	at := met[0].at
	twice := dot(new(big.Rat).Sub(at[0], y.cu), new(big.Rat).Sub(at[1], y.cv), nu, nv)
	twice.Quo(twice.Add(twice, twice), length)
	image := []*big.Rat{
		new(big.Rat).Sub(at[0], new(big.Rat).Mul(twice, nu)),
		new(big.Rat).Sub(at[1], new(big.Rat).Mul(twice, nv)),
	}
	reach := plus(met[0].reach, displaced)
	return offWall(image, a, reach) || offWall(image, b, reach)
}

// offWall reports that p lies more than reach from every point of the wall. A whole circle, and a piece of one that no
// ArcSeg records, answer false.
func offWall(p []*big.Rat, wall momentinput.CurveSegment, reach float64) bool {
	part, ok := clearPartOf(wall)
	r, okR := floatRats(reach)
	if !ok || !okR {
		return false
	}
	if part.low == nil {
		return segmentGap(p, part.a, part.b).Cmp(r[0].Mul(r[0], r[0])) > 0
	}
	arc, ok := wall.(ArcSeg)
	if !ok {
		return false
	}
	ends, ok := floatRats(arc.Start.U, arc.Start.V, arc.End.U, arc.End.V)
	if !ok {
		return false
	}
	from := func(q []*big.Rat) [2]*big.Rat {
		return [2]*big.Rat{new(big.Rat).Sub(q[0], part.a[0]), new(big.Rat).Sub(q[1], part.a[1])}
	}
	if onCCWArc(from(p), from(ends[:2]), from(ends[2:])) || ratCross(from(ends[:2]), from(ends[2:])).Sign() == 0 && ratDot(from(ends[:2]), from(ends[2:])).Sign() > 0 {
		return false
	}
	// Outside the angles the arc turns through, its nearest point is an end, which its two radii place.
	r[0].Add(r[0], new(big.Rat).Sub(part.high, part.low))
	r[0].Mul(r[0], r[0])
	return squaredGap(p, ends[:2]).Cmp(r[0]) > 0 && squaredGap(p, ends[2:]).Cmp(r[0]) > 0
}

// endsApart reports that two walls that share a span come within displaced of each other only along their spans: two
// arcs of one circle can also come near each other end to end. An end that lies on the other wall is in a span.
func endsApart(a, b momentinput.CurveSegment, displaced float64) bool {
	x, okX := a.(ArcSeg)
	y, okY := b.(ArcSeg)
	if !okX || !okY {
		return true // two lines, or an arc and a whole circle
	}
	apart := func(p momentinput.Point2, wall ArcSeg) bool {
		r, ok := floatRats(p.U, p.V, wall.Center.U, wall.Center.V, wall.Start.U, wall.Start.V, wall.End.U, wall.End.V)
		if !ok {
			return false
		}
		from := func(q []*big.Rat) [2]*big.Rat {
			return [2]*big.Rat{new(big.Rat).Sub(q[0], r[2]), new(big.Rat).Sub(q[1], r[3])}
		}
		return onCCWArc(from(r[:2]), from(r[4:6]), from(r[6:])) || offWall(r[:2], wall, displaced)
	}
	return apart(x.Start, y) && apart(x.End, y) && apart(y.Start, x) && apart(y.End, x)
}

// wallsApart reports that two walls stay more than displaced apart. A wide arc is read as its whole circle, so the boxes
// the walls sweep are tried first.
func wallsApart(a, b momentinput.CurveSegment, displaced float64) bool {
	if sweptApart(a, b, displaced) {
		return true
	}
	x, okX := clearPartOf(a)
	y, okY := clearPartOf(b)
	g, okG := floatRats(displaced)
	return okX && okY && okG && partsClear(x, y, g[0])
}

// sweptApart reports whether the boxes of the two segments, an arc's over the angles it turns through, stay more than
// displaced plus farHoleGap of their size apart. false says nothing.
func sweptApart(a, b momentinput.CurveSegment, displaced float64) bool {
	x, xok := sweptBox(a)
	y, yok := sweptBox(b)
	return xok && yok && boxesApart(x, y, displaced)
}

// sweptBox encloses a line, or the whole of an arc counter-clockwise from Start to End. Any other segment answers false.
func sweptBox(segment momentinput.CurveSegment) (planeBox, bool) {
	box := emptyBox()
	switch s := segment.(type) {
	case momentinput.LineSeg:
		box.add(s.Start.U, s.Start.V, 0)
		box.add(s.End.U, s.End.V, 0)
	case ArcSeg:
		pu, pv := s.Start.U-s.Center.U, s.Start.V-s.Center.V
		qu, qv := s.End.U-s.Center.U, s.End.V-s.Center.V
		r := max(math.Hypot(pu, pv), math.Hypot(qu, qv))
		slack := farHoleGap * r * r
		wide := pu*qv-pv*qu <= slack
		box.add(s.Start.U, s.Start.V, 0)
		box.add(s.End.U, s.End.V, 0)
		for _, d := range [4][2]float64{{r, 0}, {0, r}, {-r, 0}, {0, -r}} {
			after, before := pu*d[1]-pv*d[0] >= -slack, d[0]*qv-d[1]*qu >= -slack
			// Past half a turn one side is enough. Including an extreme the arc misses only widens the box.
			if after && before || wide && (after || before) {
				box.add(s.Center.U+d[0], s.Center.V+d[1], 0)
			}
		}
	default:
		return box, false
	}
	return box, true
}
