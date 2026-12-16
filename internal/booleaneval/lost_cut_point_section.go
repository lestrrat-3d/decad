package booleaneval

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/capplane"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// prismMap is the exact affine image of a prism's plane coordinates: x·U + y·V + z·N + origin, each column carried through
// the held placement (agent-docs/evaluator-design.md §5.1).
type prismMap struct {
	columns [3][3]*big.Rat
	origin  [3]*big.Rat
}

func prismMapOf(pp prismrecord.Payload) (prismMap, bool) {
	f, t := pp.Frame, pp.Xform
	b := t.Basis()
	for _, v := range []r3.Vec{f.Origin(), f.U(), f.V(), f.N(), b.EX, b.EY, b.EZ, t.Translation()} {
		if !proofbound.FiniteVec(v) {
			return prismMap{}, false
		}
	}
	ratVec := func(v proof.DyV3) [3]*big.Rat { return [3]*big.Rat{v[0].Rat(), v[1].Rat(), v[2].Rat()} }
	translation := proof.DyVec(t.Translation())
	out := prismMap{origin: ratVec(proof.DvTransform(t, proof.DyVec(f.Origin())))}
	for i, v := range [3]r3.Vec{f.U(), f.V(), f.N()} {
		out.columns[i] = ratVec(proof.DvSub(proof.DvTransform(t, proof.DyVec(v)), translation))
	}
	return out, true
}

// functional is the world vector w and the sign that make sign·w·(L·q) = |det L|·(m·q) for the map's linear part L: the
// exact inverse transpose, scaled. It is false for a map that is not invertible.
func (m prismMap) functional(along [3]*big.Rat) ([3]*big.Rat, bool) {
	c := m.columns
	crosses := [3][3]*big.Rat{capplane.Cross(c[1], c[2]), capplane.Cross(c[2], c[0]), capplane.Cross(c[0], c[1])}
	turn := capplane.Dot(c[0], crosses[0]).Sign()
	if turn == 0 {
		return [3]*big.Rat{}, false
	}
	var out [3]*big.Rat
	for i := range out {
		out[i] = new(big.Rat)
		for k := range crosses {
			out[i].Add(out[i], proofbound.RatMul(along[k], crosses[k][i]))
		}
		if turn < 0 {
			out[i].Neg(out[i])
		}
	}
	return out, true
}

// place is the exact image of the plane coordinates q.
func (m prismMap) place(q [3]*big.Rat) [3]*big.Rat {
	var out [3]*big.Rat
	for i := range out {
		out[i] = new(big.Rat).Set(m.origin[i])
		for k := range q {
			out[i].Add(out[i], proofbound.RatMul(q[k], m.columns[k][i]))
		}
	}
	return out
}

// flatWall is the half-space a straight wall of a prism bounds: n points out of the wall, o lies on it. support is the same
// line in the section, positive inside.
type flatWall struct {
	o, n    [3]*big.Rat
	support wallSupport
	segment int
}

// flatWalls reads the half-planes of a section's outer lines.
type flatWalls struct {
	segments []sectionrecord.CurveSegment
	image    prismMap
	ok       bool
}

func (p flatPrism) walls() flatWalls {
	image, ok := prismMapOf(p.prism)
	return flatWalls{segments: p.profile.Outer.Segments, image: image, ok: ok}
}

// side reads segment i, whose outward side is the right one of its walk: an outer loop runs counter-clockwise. It claims
// nothing of the rest of the section.
func (w flatWalls) side(i int) (flatWall, bool) {
	line, ok := w.segments[i].(sectionrecord.LineSeg)
	if !w.ok || !ok {
		return flatWall{}, false
	}
	a, b, whole := wholeLineEnds(line)
	along := wallRadial(a, b)
	if !whole || a == b || along[0] == nil {
		return flatWall{}, false
	}
	x, y := along[1], new(big.Rat).Neg(along[0])
	n, ok := w.image.functional([3]*big.Rat{x, y, new(big.Rat)})
	if !ok {
		return flatWall{}, false
	}
	u, v := proof.FloatRat(a.U), proof.FloatRat(a.V)
	level := proofbound.RatAdd(proofbound.RatMul(x, u), proofbound.RatMul(y, v))
	return flatWall{o: w.image.place([3]*big.Rat{u, v, new(big.Rat)}), n: n, segment: i,
		support: wallSupport{u: new(big.Rat).Neg(x), v: new(big.Rat).Neg(y), d: level}}, true
}

// owns proves that the whole section lies on the inner side of wall, and that wall is the one the prism was built with.
func (p flatPrism) owns(wall flatWall, budget *proofbound.WorkBudget) (bool, error) {
	on, err := supportedSection(p.profile, wall.support, budget, false)
	if err != nil {
		return false, err
	}
	held := false
	for _, i := range on {
		if err := budget.Step(); err != nil {
			return false, err
		}
		held = held || i == wall.segment
	}
	if !held {
		return false, nil
	}
	faces, err := chargedFaces(p.body, budget)
	if err != nil {
		return false, err
	}
	for _, face := range faces {
		if err := budget.Step(); err != nil {
			return false, err
		}
		if token, ok := face.PrismConstruction(); ok &&
			token.Matches(face, p.body, p.body.Origin.Producer, topo.PrismFaceWall, 0, wall.segment) {
			return true, nil
		}
	}
	return false, nil
}

// roundPrism is a straight prism with round walls whose record states its section and both of its levels exactly.
type roundPrism struct {
	prism  prismrecord.Payload
	image  prismMap
	z0, z1 *big.Rat
	arcs   []roundArc
}

// loop is the outer loop for 0 and hole l-1 after it.
func (r *roundPrism) loop(l int) sectionrecord.LoopRecord {
	if l == 0 {
		return r.prism.Profile.Outer
	}
	return r.prism.Profile.Holes[l-1]
}

func (r *roundPrism) loops() int { return 1 + len(r.prism.Profile.Holes) }

// roundArc is one whole arc or circle of the section. start and end are its end rays, nil for a circle.
type roundArc struct {
	loop, segment int
	center        sectionrecord.Point2
	start, end    [2]*big.Rat
	square        *big.Rat // the denoted radius, squared
	reach         float64  // about the radius
}

func readRoundPrism(body *topo.Body, budget *proofbound.WorkBudget) (roundPrism, bool, error) {
	pp, ok := body.Payload.(prismrecord.Payload)
	if !ok || pp.SurfaceResult || pp.SectionDelta != 0 {
		return roundPrism{}, false, nil
	}
	out := roundPrism{prism: pp}
	for l := range out.loops() {
		if err := budget.Step(); err != nil {
			return roundPrism{}, false, err
		}
		for i, seg := range out.loop(l).Segments {
			if err := budget.Step(); err != nil {
				return roundPrism{}, false, err
			}
			switch s := seg.(type) {
			case sectionrecord.LineSeg:
				if _, _, whole := wholeLineEnds(s); !whole {
					return roundPrism{}, false, nil
				}
			case sectionrecord.ArcSeg:
				arc, ok := arcOf(s)
				if !ok {
					return roundPrism{}, false, nil
				}
				arc.loop, arc.segment = l, i
				out.arcs = append(out.arcs, arc)
			case sectionrecord.CircleSeg:
				square, ok := circleSquare(s)
				if !ok {
					return roundPrism{}, false, nil
				}
				out.arcs = append(out.arcs, roundArc{loop: l, segment: i, center: s.Center, square: square, reach: s.Radius.Base()})
			default:
				return roundPrism{}, false, nil
			}
		}
	}
	if len(out.arcs) == 0 {
		return roundPrism{}, false, nil
	}
	out.z0, out.z1 = pp.DenotedZ0(), pp.DenotedZ1()
	if out.z0 == nil || out.z1 == nil || out.z0.Cmp(out.z1) >= 0 {
		return roundPrism{}, false, nil
	}
	out.image, ok = prismMapOf(pp)
	return out, ok, nil
}

// arcOf reads a whole arc. It runs counter-clockwise from Start to End at the radius of Start, whichever end the walk
// enters by.
func arcOf(s sectionrecord.ArcSeg) (roundArc, bool) {
	start, end := wallRadial(s.Center, s.Start), wallRadial(s.Center, s.End)
	if !wholeRange(s.TStart, s.TEnd) || start[0] == nil || end[0] == nil {
		return roundArc{}, false
	}
	square := wallDot(start, start)
	if square.Sign() == 0 || wallDot(end, end).Sign() == 0 {
		return roundArc{}, false
	}
	reach, _ := square.Float64()
	return roundArc{center: s.Center, start: start, end: end, square: square, reach: math.Sqrt(reach)}, true
}

func circleSquare(s sectionrecord.CircleSeg) (*big.Rat, bool) {
	radius := proof.FloatRat(s.Radius.Base())
	if !wholeRange(s.TStart, s.TEnd) || s.Radius != units.Millimeters(s.Radius.Base()) || radius == nil || radius.Sign() <= 0 {
		return nil, false
	}
	return radius.Mul(radius, radius), true
}

// tip encloses the arc's farthest point in the direction (u, v) of the support. It is false when that point is not proven
// to lie between the arc's ends.
func (a *roundArc) tip(support wallSupport) ([2]proofbound.RatInterval, bool) {
	none := [2]proofbound.RatInterval{}
	ray := [2]*big.Rat{support.u, support.v}
	if a.start[0] != nil && !strictlyInArc(a.start, a.end, ray) {
		return none, false
	}
	x, y := proof.FloatRat(a.center.U), proof.FloatRat(a.center.V)
	if x == nil || y == nil {
		return none, false
	}
	times, ok := proofbound.IntervalSqrt(proofbound.PointInterval(new(big.Rat).Quo(a.square, wallDot(ray, ray))))
	if !ok || times.Lo.Sign() <= 0 {
		return none, false
	}
	return [2]proofbound.RatInterval{
		proofbound.IntervalAdd(proofbound.PointInterval(x), proofbound.IntervalScale(times, ray[0])),
		proofbound.IntervalAdd(proofbound.PointInterval(y), proofbound.IntervalScale(times, ray[1])),
	}, true
}

// strictlyInArc proves that ray points into the open counter-clockwise span from a to b. insideArcSpan answers true for
// end rays that coincide, where the span is not known.
func strictlyInArc(a, b, ray [2]*big.Rat) bool {
	return !sameRay(a, b) && insideArcSpan(a, b, ray)
}

func sameRay(a, b [2]*big.Rat) bool { return wallCross(a, b) == 0 && wallDot(a, b).Sign() > 0 }

// lift encloses the world place of p at quarter/4 of the way between the denoted levels.
func (r *roundPrism) lift(p [2]proofbound.RatInterval, quarter int64) proofbound.IvVec3 {
	height := proof.SubRat(new(big.Rat), r.z1, r.z0)
	height = proofbound.RatAdd(r.z0, proofbound.RatMul(height, big.NewRat(quarter, 4)))
	var out proofbound.IvVec3
	for i := range out {
		flat := proofbound.RatAdd(r.image.origin[i], proofbound.RatMul(height, r.image.columns[2][i]))
		out[i] = proofbound.IntervalAdd(proofbound.PointInterval(flat), proofbound.IntervalAdd(
			proofbound.IntervalScale(p[0], r.image.columns[0][i]), proofbound.IntervalScale(p[1], r.image.columns[1][i])))
	}
	return out
}

// alone proves that no other segment of the section passes through p. With missesJunctions, the section's boundary near p is
// then arc's wall alone, with material on one side of it.
func (r *roundPrism) alone(arc *roundArc, p [2]proofbound.RatInterval, budget *proofbound.WorkBudget) (bool, error) {
	for l := range r.loops() {
		if err := budget.Step(); err != nil {
			return false, err
		}
		for i, seg := range r.loop(l).Segments {
			if err := budget.Step(); err != nil {
				return false, err
			}
			if l == arc.loop && i == arc.segment {
				continue
			}
			var apart bool
			switch s := seg.(type) {
			case sectionrecord.LineSeg:
				apart = offLine(s, p)
			case sectionrecord.ArcSeg:
				other, ok := arcOf(s)
				apart = ok && other.off(p)
			case sectionrecord.CircleSeg:
				square, ok := circleSquare(s)
				other := roundArc{center: s.Center, square: square}
				apart = ok && other.off(p)
			}
			if !apart {
				return false, nil
			}
		}
	}
	return true, nil
}

// offLine proves that no point of p lies on the line segment s.
func offLine(s sectionrecord.LineSeg, p [2]proofbound.RatInterval) bool {
	along := wallRadial(s.Start, s.End)
	from, ok := radialTo(s.Start, p)
	if !ok || along[0] == nil {
		return false
	}
	across := proofbound.IntervalSub(proofbound.IntervalScale(from[1], along[0]), proofbound.IntervalScale(from[0], along[1]))
	if across.Lo.Sign() > 0 || across.Hi.Sign() < 0 {
		return true
	}
	reach := proofbound.IntervalAdd(proofbound.IntervalScale(from[0], along[0]), proofbound.IntervalScale(from[1], along[1]))
	return reach.Hi.Sign() < 0 || proof.CmpRat(reach.Lo, wallDot(along, along)) > 0
}

// walkEnds reads the recorded ends of a whole segment in walk order. Each comes with an upper bound of its distance from the
// end the record denotes: an arc runs at the radius of Start, so its denoted End lies on the ray of the recorded one.
func walkEnds(seg sectionrecord.CurveSegment) (ends [2]sectionrecord.Point2, off [2]*big.Rat, ok bool) {
	off = [2]*big.Rat{new(big.Rat), new(big.Rat)}
	switch s := seg.(type) {
	case sectionrecord.LineSeg:
		ends[0], ends[1], ok = wholeLineEnds(s)
	case sectionrecord.ArcSeg:
		var arc roundArc
		if arc, ok = arcOf(s); !ok {
			return ends, off, false
		}
		// |R - r| = |R² - r²| / (R + r), so |R² - r²| / r bounds it. The square keeps it rational.
		miss := proof.SubRat(new(big.Rat), wallDot(arc.end, arc.end), arc.square)
		ends, off[1] = [2]sectionrecord.Point2{s.Start, s.End}, proofbound.RatMul(miss, miss, new(big.Rat).Inv(arc.square))
		if s.TStart == 1 {
			ends[0], ends[1], off[0], off[1] = ends[1], ends[0], off[1], off[0]
		}
	}
	return ends, off, ok
}

// missesJunctions proves that p is on no path that closes a junction of the section. Consecutive segments must share one
// recorded point; the path then is the chord between the two denoted ends there, and lies no farther from the recorded point
// than the farther one of them (momentinput's chargeLoopJunctions).
func (r *roundPrism) missesJunctions(p [2]proofbound.RatInterval, budget *proofbound.WorkBudget) (bool, error) {
	for l := range r.loops() {
		if err := budget.Step(); err != nil {
			return false, err
		}
		loop := r.loop(l)
		if len(loop.Segments) == 1 {
			if _, whole := loop.Segments[0].(sectionrecord.CircleSeg); whole {
				continue
			}
			return false, nil
		}
		for i, seg := range loop.Segments {
			if err := budget.Step(); err != nil {
				return false, err
			}
			here, off, ok := walkEnds(seg)
			next, nextOff, nextOK := walkEnds(loop.Segments[(i+1)%len(loop.Segments)])
			if !ok || !nextOK || here[1] != next[0] {
				return false, nil
			}
			square := off[1]
			if proof.CmpRat(nextOff[0], square) > 0 {
				square = nextOff[0]
			}
			if square.Sign() == 0 {
				continue // Both walks end in the recorded point, and p is off both.
			}
			from, ok := radialTo(here[1], p)
			if !ok || proof.CmpRat(squareOf(from).Lo, square) <= 0 {
				return false, nil
			}
		}
	}
	return true, nil
}

func squareOf(v [2]proofbound.RatInterval) proofbound.RatInterval {
	return proofbound.IntervalAdd(proofbound.IntervalMul(v[0], v[0]), proofbound.IntervalMul(v[1], v[1]))
}

// off proves that no point of p lies on the denoted arc or circle a: it is off the circle, or p's ray misses the span.
func (a *roundArc) off(p [2]proofbound.RatInterval) bool {
	from, ok := radialTo(a.center, p)
	if !ok {
		return false
	}
	square := squareOf(from)
	if proof.CmpRat(square.Hi, a.square) < 0 || proof.CmpRat(square.Lo, a.square) > 0 {
		return true
	}
	if a.start[0] == nil || sameRay(a.start, a.end) {
		return false
	}
	// Every corner of the box must miss the closed span, and the box must not hold the center. The rays of a box that does
	// not hold the center fill less than a half turn, so both end rays must miss the box as well.
	for _, end := range [2][2]*big.Rat{a.start, a.end} {
		across := proofbound.IntervalSub(proofbound.IntervalScale(from[1], end[0]), proofbound.IntervalScale(from[0], end[1]))
		reach := proofbound.IntervalAdd(proofbound.IntervalScale(from[0], end[0]), proofbound.IntervalScale(from[1], end[1]))
		if across.Lo.Sign() <= 0 && across.Hi.Sign() >= 0 && reach.Hi.Sign() >= 0 {
			return false
		}
	}
	corner := [2]*big.Rat{from[0].Lo, from[1].Lo}
	return wallDot(corner, corner).Sign() > 0 && square.Lo.Sign() > 0 && !insideArcSpan(a.start, a.end, corner)
}

func radialTo(center sectionrecord.Point2, p [2]proofbound.RatInterval) ([2]proofbound.RatInterval, bool) {
	x, y := proof.FloatRat(center.U), proof.FloatRat(center.V)
	if x == nil || y == nil {
		return [2]proofbound.RatInterval{}, false
	}
	return [2]proofbound.RatInterval{proofbound.IntervalSub(p[0], proofbound.PointInterval(x)),
		proofbound.IntervalSub(p[1], proofbound.PointInterval(y))}, true
}
