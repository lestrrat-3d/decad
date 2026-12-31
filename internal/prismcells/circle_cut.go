package prismcells

import (
	"math/big"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/sketch"
	"github.com/lestrrat-3d/units"
)

// ExactLineCircleLoop restates a loop of line and circle pieces at exact points: whole lines, and each circle piece as
// an arc (agent-docs/coplanar-contact-design.md §29.5, "A ring about the axis"), so no rounded parameter is left. A
// whole arc stays as it is. Where a line meets a circle or a whole arc the point is lineCircleNode's; two pieces of one
// circle meet at its seam; two lines, or two whole arcs, meet at the end both state. ok is false where any junction is not proven so; the caller keeps the fragments and their cut charge.
// tags must hold every entity of the scene.
func ExactLineCircleLoop(budget *proofbound.WorkBudget, tags map[sketch.Entity]Origin, chain []sketch.BoundaryEdge,
	segments []sectionrecord.CurveSegment) (exact []sectionrecord.CurveSegment, ok bool, err error) {
	n := len(chain)
	if n < 2 || len(segments) != n {
		return nil, false, nil
	}
	// nodes[i] is the point where segment i ends and the next begins.
	nodes := make([]sectionrecord.Point2, n)
	circles := false
	for i := range n {
		if err := budget.Step(); err != nil {
			return nil, false, err
		}
		j := (i + 1) % n
		a, aLine := segments[i].(sectionrecord.LineSeg)
		b, bLine := segments[j].(sectionrecord.LineSeg)
		var found bool
		switch {
		case aLine && bLine:
			var next sectionrecord.Point2
			var okNext bool
			nodes[i], found = exactLineEnd(a, a.TEnd, sectionrecord.Point2{}, false)
			next, okNext = exactLineEnd(b, b.TStart, sectionrecord.Point2{}, false)
			found = found && okNext && nodes[i] == next
		case aLine:
			nodes[i], found, err = lineCircleNode(budget, tags, chain, segments, i, j, true)
		case bLine:
			nodes[i], found, err = lineCircleNode(budget, tags, chain, segments, j, i, false)
		default:
			if nodes[i], found = circleSeam(chain[i], chain[j], segments[i]); !found {
				nodes[i], found = arcsMeet(segments[i], segments[j])
			}
		}
		if err != nil || !found {
			return nil, false, err
		}
	}
	exact = make([]sectionrecord.CurveSegment, n)
	for i := range n {
		from, to := nodes[(i+n-1)%n], nodes[i]
		switch s := segments[i].(type) {
		case sectionrecord.LineSeg:
			t0, ok0 := sourceLineParameter(s, from)
			t1, ok1 := sourceLineParameter(s, to)
			// The restated line walks the way its piece did.
			if !ok0 || !ok1 || t0.Cmp(t1) == 0 || (t0.Cmp(t1) < 0) != (s.TStart < s.TEnd) {
				return nil, false, nil
			}
			exact[i] = sectionrecord.LineSeg{Start: from, End: to, TStart: 0, TEnd: 1}
		case sectionrecord.CircleSeg:
			if !s.CCW || from == to {
				return nil, false, nil
			}
			// An arc runs counter-clockwise from Start to End, so a walk down the circle's parameter records it backwards.
			arc := sectionrecord.ArcSeg{Center: s.Center, Start: from, End: to, TStart: 0, TEnd: 1}
			if s.TStart > s.TEnd {
				arc.Start, arc.End, arc.TStart, arc.TEnd = to, from, 1, 0
			}
			exact[i], circles = arc, true
		case sectionrecord.ArcSeg:
			start, end, whole := wholeArcWalk(s)
			if !whole || from != start || to != end {
				return nil, false, nil
			}
			exact[i], circles = s, true
		default:
			return nil, false, nil
		}
	}
	return exact, circles, nil
}

// circleSeam is the point at parameter zero of the one circle that two consecutive pieces both walk across it.
func circleSeam(a, b sketch.BoundaryEdge, segment sectionrecord.CurveSegment) (sectionrecord.Point2, bool) {
	s, ok := segment.(sectionrecord.CircleSeg)
	if !ok || a.Entity != b.Entity || s.TEnd != 0 && s.TEnd != 1 {
		return sectionrecord.Point2{}, false
	}
	radius, err := s.Radius.In(units.Millimeter)
	p := sectionrecord.Point2{U: s.Center.U + radius, V: s.Center.V}
	return p, err == nil && onCircle(p, s.Center, radius)
}

// wholeArcWalk is the points a whole arc's walk starts and ends at. whole is false for any other segment.
func wholeArcWalk(segment sectionrecord.CurveSegment) (start, end sectionrecord.Point2, whole bool) {
	s, ok := segment.(sectionrecord.ArcSeg)
	switch {
	case ok && s.TStart == 0 && s.TEnd == 1:
		return s.Start, s.End, true
	case ok && s.TStart == 1 && s.TEnd == 0:
		return s.End, s.Start, true
	}
	return start, end, false
}

// arcsMeet is the stated point where one whole arc ends and the next begins.
func arcsMeet(a, b sectionrecord.CurveSegment) (sectionrecord.Point2, bool) {
	_, end, okA := wholeArcWalk(a)
	start, _, okB := wholeArcWalk(b)
	return end, okA && okB && end == start
}

// lineCircleNode is the exact point where the line piece and the circle piece of the loop meet. lineFirst says that
// the loop walks the line into the point. The vertex Sketch holds there is that point only where it lies exactly on the
// line and on the circle (on a whole arc: it is the end the arc states there), the line crosses the circle there with its other crossing farther than weldReach, and no
// other entity of the scene comes within that reach. Sketch's own certificate (CertifyLineCircleJunction) misses a
// point on the circle's axis directions, which is where a whole-millimetre section puts it.
func lineCircleNode(budget *proofbound.WorkBudget, tags map[sketch.Entity]Origin, chain []sketch.BoundaryEdge,
	segments []sectionrecord.CurveSegment, line, circle int, lineFirst bool) (sectionrecord.Point2, bool, error) {
	ls, okLine := segments[line].(sectionrecord.LineSeg)
	if !okLine || len(chain[line].Polyline) == 0 {
		return sectionrecord.Point2{}, false, nil
	}
	vertex := chain[line].Polyline[0]
	if lineFirst {
		vertex = chain[line].Polyline[len(chain[line].Polyline)-1]
	}
	p := sectionrecord.Point2{U: vertex[0], V: vertex[1]}
	var center sectionrecord.Point2
	switch cs := segments[circle].(type) {
	case sectionrecord.CircleSeg:
		radius, err := cs.Radius.In(units.Millimeter)
		if err != nil {
			return sectionrecord.Point2{}, false, err
		}
		if !onCircle(p, cs.Center, radius) {
			return sectionrecord.Point2{}, false, nil
		}
		center = cs.Center
	case sectionrecord.ArcSeg:
		start, end, whole := wholeArcWalk(cs)
		at := end
		if lineFirst {
			at = start
		}
		if !whole || p != at {
			return sectionrecord.Point2{}, false, nil
		}
		center = cs.Center
	default:
		return sectionrecord.Point2{}, false, nil
	}
	if _, on := sourceLineParameter(ls, p); !on {
		return sectionrecord.Point2{}, false, nil
	}
	reach, ok := weldReach(tags)
	at, okAt := floatRats(p.U, p.V, ls.Start.U, ls.Start.V, ls.End.U, ls.End.V, center.U, center.V)
	if !ok || !okAt {
		return sectionrecord.Point2{}, false, nil
	}
	// The other crossing lies 2|d·(p−c)|/|d| along the line from p, d the line's direction.
	du, dv := new(big.Rat).Sub(at[4], at[2]), new(big.Rat).Sub(at[5], at[3])
	dot := new(big.Rat).Mul(du, new(big.Rat).Sub(at[0], at[6]))
	dot.Add(dot, new(big.Rat).Mul(dv, new(big.Rat).Sub(at[1], at[7])))
	chord := dot.Mul(dot, dot)
	chord.Mul(chord, big.NewRat(4, 1))
	length := new(big.Rat).Add(new(big.Rat).Mul(du, du), new(big.Rat).Mul(dv, dv))
	if chord.Cmp(length.Mul(length, new(big.Rat).Mul(reach, reach))) <= 0 {
		return sectionrecord.Point2{}, false, nil
	}
	if _, err := budget.StepN(uint64(len(tags))); err != nil {
		return sectionrecord.Point2{}, false, err
	}
	reachUp := proofbound.RatFloatUp(reach)
	for ent := range tags {
		if ent != chain[circle].Entity && !clearOfCorner(ent, [2]float64{p.U, p.V}, at[:2], reach, reachUp) {
			return sectionrecord.Point2{}, false, nil
		}
	}
	return p, true, nil
}

// onCircle reports that p lies exactly radius from center.
func onCircle(p, center sectionrecord.Point2, radius float64) bool {
	pu, pv := proofarith.FloatRat(p.U), proofarith.FloatRat(p.V)
	cu, cv, r := proofarith.FloatRat(center.U), proofarith.FloatRat(center.V), proofarith.FloatRat(radius)
	if pu == nil || pv == nil || cu == nil || cv == nil || r == nil {
		return false
	}
	du, dv := pu.Sub(pu, cu), pv.Sub(pv, cv)
	sum := du.Mul(du, du)
	return sum.Add(sum, dv.Mul(dv, dv)).Cmp(r.Mul(r, r)) == 0
}
