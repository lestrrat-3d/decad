package prismcells

import (
	"context"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/units"
)

// touchReach is the share of a scene's size within which Sketch may take two boundaries for touching. It accepts a touch
// at 1e-9 of the size and joins corners at 1e-7, and reports a near miss as unresolved up to 1e-6.
const touchReach = 1e-6

// touchPoint is a point or a direction of a section's plane, in exact numbers.
type touchPoint [2]*big.Rat

func (p touchPoint) sub(q touchPoint) touchPoint {
	return touchPoint{new(big.Rat).Sub(p[0], q[0]), new(big.Rat).Sub(p[1], q[1])}
}

func (p touchPoint) along(d touchPoint, t *big.Rat) touchPoint {
	return touchPoint{new(big.Rat).Add(p[0], new(big.Rat).Mul(d[0], t)), new(big.Rat).Add(p[1], new(big.Rat).Mul(d[1], t))}
}

func (p touchPoint) is(q touchPoint) bool { return p[0].Cmp(q[0]) == 0 && p[1].Cmp(q[1]) == 0 }

func (p touchPoint) reversed() touchPoint {
	return touchPoint{new(big.Rat).Neg(p[0]), new(big.Rat).Neg(p[1])}
}

func (p touchPoint) dot(q touchPoint) *big.Rat   { return dot(p[0], p[1], q[0], q[1]) }
func (p touchPoint) cross(q touchPoint) *big.Rat { return cross(p[0], p[1], q[0], q[1]) }

// touchEdge is one straight or circular edge as its loop walks it, the material on its left.
type touchEdge struct {
	line       bool
	start, end touchPoint
	center     touchPoint
	r2         *big.Rat
	whole, ccw bool
	joined     bool // the loop's next edge starts exactly where this one ends
	open       bool // the loop has free-form edges, which are not read

	// Another region of the section goes on past the edge: where it starts, where it ends, or all along it (markSeams).
	seamStart, seamEnd, seam bool
	box                      [4]float64 // least and greatest u and v, not rounded outward
}

// touchRegions are the edges of a section's regions, each loop's in its order.
type touchRegions [][][]touchEdge

// readTouch reads the straight and circular edges of regions. A free-form edge is left out, and its loop's edges then have
// no corner there. ok is false for a coordinate that is not finite.
func readTouch(regions []momentinput.Profile) (touchRegions, bool) {
	var out touchRegions
	for _, region := range regions {
		var loops [][]touchEdge
		for _, loop := range append([]sectionrecord.LoopRecord{region.Outer}, region.Holes...) {
			var edges []touchEdge
			open := false
			for _, seg := range loop.Segments {
				e, known, ok := readTouchEdge(seg)
				if !ok {
					return nil, false
				}
				if known {
					edges = append(edges, e)
				}
				open = open || !known
			}
			for i := range edges {
				edges[i].open, edges[i].joined = open, edges[i].end.is(edges[(i+1)%len(edges)].start)
			}
			loops = append(loops, edges)
		}
		out = append(out, loops)
	}
	return out, true
}

// unread reports whether a region has a free-form edge, so that sideOf cannot tell its inside far from the edges it has.
func unread(loops [][]touchEdge) bool {
	return slices.ContainsFunc(loops, func(edges []touchEdge) bool { return len(edges) == 0 || edges[0].open })
}

func readTouchEdge(seg sectionrecord.CurveSegment) (touchEdge, bool, bool) {
	at := func(u, v float64) (touchPoint, bool) {
		p, ok := floatRats(u, v)
		if !ok {
			return touchPoint{}, false
		}
		return touchPoint{p[0], p[1]}, true
	}
	switch s := seg.(type) {
	case LineSeg:
		a, okA := at(s.Start.U, s.Start.V)
		b, okB := at(s.End.U, s.End.V)
		t0, t1 := proofarith.FloatRat(s.TStart), proofarith.FloatRat(s.TEnd)
		if !okA || !okB || t0 == nil || t1 == nil {
			return touchEdge{}, false, false
		}
		d := b.sub(a)
		e := touchEdge{line: true, start: a.along(d, t0), end: a.along(d, t1)}
		e.box = boxOfPoints(e.start, e.end)
		return e, true, true
	case CircleSeg, ArcSeg:
		w, err := boundarywalk.WalkOf(seg, nil)
		if err != nil {
			return touchEdge{}, false, false
		}
		e := touchEdge{whole: w.Closed}
		var ok bool
		var r float64
		if c, circle := s.(CircleSeg); circle {
			if r, err = c.Radius.In(units.Millimeter); err != nil {
				return touchEdge{}, false, false
			}
			if e.center, ok = at(c.Center.U, c.Center.V); !ok || proofbound.IsNonFinite(r) {
				return touchEdge{}, false, false
			}
			e.r2, e.ccw = new(big.Rat).Mul(proofarith.FloatRat(r), proofarith.FloatRat(r)), c.TStart < c.TEnd
			e.start = e.center.along(touchPoint{big.NewRat(1, 1), new(big.Rat)}, proofarith.FloatRat(r))
			e.end = e.start
		} else {
			a := seg.(ArcSeg) //nolint:forcetypeassert // the case names two kinds
			first, okFirst := at(a.Start.U, a.Start.V)
			if e.center, ok = at(a.Center.U, a.Center.V); !ok || !okFirst {
				return touchEdge{}, false, false
			}
			d := first.sub(e.center)
			e.r2, e.ccw = d.dot(d), a.TStart < a.TEnd
			r = math.Hypot(a.Start.U-a.Center.U, a.Start.V-a.Center.V)
		}
		if !e.whole {
			var okA, okB bool
			if e.start, okA = at(w.StartU, w.StartV); !okA {
				return touchEdge{}, false, false
			}
			if e.end, okB = at(w.EndU, w.EndV); !okB {
				return touchEdge{}, false, false
			}
		}
		u, _ := e.center[0].Float64()
		v, _ := e.center[1].Float64()
		e.box = [4]float64{u - r, u + r, v - r, v + r}
		return e, true, true
	}
	return touchEdge{}, false, true
}

func boxOfPoints(p, q touchPoint) [4]float64 {
	pu, _ := p[0].Float64()
	pv, _ := p[1].Float64()
	qu, _ := q[0].Float64()
	qv, _ := q[1].Float64()
	return [4]float64{min(pu, qu), max(pu, qu), min(pv, qv), max(pv, qv)}
}

// near reports whether two edges' boxes come within reach of each other, or a point's box and an edge's.
func near(a, b [4]float64, reach float64) bool {
	return a[0]-b[1] <= reach && b[0]-a[1] <= reach && a[2]-b[3] <= reach && b[2]-a[3] <= reach
}

// holds reports whether the direction d from the centre of a circular edge points strictly between its ends.
func (e touchEdge) holds(d touchPoint) bool {
	if e.whole {
		return true
	}
	p, q := e.start.sub(e.center), e.end.sub(e.center)
	if !e.ccw {
		p, q = q, p
	}
	past, before := p.cross(d).Sign(), d.cross(q).Sign()
	switch turn := p.cross(q).Sign(); {
	case turn > 0:
		return past > 0 && before > 0
	case turn < 0:
		return past > 0 || before > 0
	}
	return p.dot(q).Sign() < 0 && past > 0
}

// side is the side of the edge's whole line or circle that p lies on, positive on the material's, and its distance.
func (e touchEdge) side(p touchPoint) (int, float64) {
	if e.line {
		d := e.end.sub(e.start)
		c := d.cross(p.sub(e.start))
		return c.Sign(), math.Abs(ratFloat(c)) / math.Sqrt(ratFloat(d.dot(d)))
	}
	d := p.sub(e.center)
	gap := new(big.Rat).Sub(e.r2, d.dot(d))
	sign := gap.Sign()
	if !e.ccw {
		sign = -sign
	}
	return sign, math.Abs(ratFloat(gap)) / (math.Sqrt(ratFloat(e.r2)) + math.Sqrt(ratFloat(d.dot(d))))
}

// faces reports whether the nearest point to p of the edge's line or circle lies strictly between the edge's ends.
func (e touchEdge) faces(p touchPoint) bool {
	if !e.line {
		return e.holds(p.sub(e.center))
	}
	d := e.end.sub(e.start)
	u := d.dot(p.sub(e.start))
	return u.Sign() > 0 && u.Cmp(d.dot(d)) < 0
}

// tangent is the direction the walk takes at p, a corner of the edge.
func (e touchEdge) tangent(p touchPoint) touchPoint {
	if e.line {
		return e.end.sub(e.start)
	}
	d := p.sub(e.center)
	if e.ccw {
		return touchPoint{new(big.Rat).Neg(d[1]), d[0]}
	}
	return touchPoint{d[1], new(big.Rat).Neg(d[0])}
}

func ratFloat(r *big.Rat) float64 {
	f, _ := r.Float64()
	return f
}

// sideOf is the side of a region's boundary that p lies on, positive inside, and whether p comes within reach of that
// boundary. It is zero on the boundary.
func sideOf(p touchPoint, loops [][]touchEdge, reach float64) (int, bool) {
	at := boxOfPoints(p, p)
	best, side, found := math.Inf(1), 0, false
	for _, edges := range loops {
		for i, e := range edges {
			if !near(at, e.box, reach) {
				continue
			}
			if e.faces(p) {
				if s, gap := e.side(p); s == 0 {
					return 0, true
				} else if gap <= reach && gap < best {
					best, side, found = gap, s, true
				}
			}
			next := edges[(i+1)%len(edges)]
			if e.whole || next.whole || !near(boxOfPoints(e.end, e.end), boxOfPoints(next.start, next.start), reach) {
				continue // a free-form edge follows, or none
			}
			d := p.sub(e.end)
			gap := math.Sqrt(ratFloat(d.dot(d)))
			if p.is(e.end) {
				return 0, true
			}
			if gap > reach || gap >= best {
				continue
			}
			a, _ := e.side(p)
			b, _ := next.side(p)
			switch turn := e.tangent(e.end).cross(next.tangent(next.start)).Sign(); {
			case turn > 0:
				if a = min(a, b); a == 0 {
					a = -1 // on one edge's line past its end
				}
			case turn < 0:
				a = max(a, b)
			}
			best, side, found = gap, a, true
		}
	}
	return side, found
}

// turnsInto is the side of a region that the direction d takes from p, a point on its boundary: positive into the region,
// negative out of it, and zero along it.
func turnsInto(p, d touchPoint, loops [][]touchEdge) int {
	for _, edges := range loops {
		for i, e := range edges {
			before, after := e, e
			next := edges[(i+1)%len(edges)]
			if !e.whole && !next.whole && p.is(e.end) && p.is(next.start) {
				after = next
			} else if s, _ := e.side(p); s != 0 || !e.faces(p) {
				continue
			}
			t, u := before.tangent(p), after.tangent(p)
			a, b := t.cross(d).Sign(), u.cross(d).Sign()
			switch turn := t.cross(u).Sign(); {
			case turn > 0:
				return min(a, b)
			case turn < 0:
				return max(a, b)
			case a == b:
				return a
			}
			return 0 // the walk turns back on itself
		}
	}
	return 0
}

// scan charges budget for times readings of every edge of a region.
func scan(budget *proofbound.WorkBudget, loops [][]touchEdge, times int) error {
	n := 1
	for _, edges := range loops {
		n += len(edges) * times
	}
	_, err := budget.StepN(uint64(n)) //nolint:gosec // a count of edges is not negative
	return err
}

// markSeams marks where the edges of a section's regions are no boundary of the regions together: where an edge starts or
// ends inside another region, goes into it, or runs back along an edge of it with that region's material on its other side.
func markSeams(budget *proofbound.WorkBudget, regions touchRegions) (touchRegions, error) {
	out := make(touchRegions, len(regions))
	for i, loops := range regions {
		for _, edges := range loops {
			edges = slices.Clone(edges)
			for k := range edges {
				e := &edges[k]
				for j, other := range regions {
					if i == j {
						continue
					}
					if err := scan(budget, other, 5); err != nil {
						return nil, err
					}
					e.markSeam(other)
					e.seamStart = e.seamStart || goesInto(e.start, e.tangent(e.start), other)
					e.seamEnd = e.seamEnd || goesInto(e.end, e.tangent(e.end).reversed(), other)
				}
			}
			out[i] = append(out[i], edges)
		}
	}
	return out, nil
}

// goesInto reports whether p lies inside a region, or on its boundary where the direction d enters it.
func goesInto(p, d touchPoint, loops [][]touchEdge) bool {
	side, found := sideOf(p, loops, math.Inf(1))
	return found && (side > 0 && !unread(loops) || side == 0 && turnsInto(p, d, loops) > 0)
}

func (e *touchEdge) markSeam(other [][]touchEdge) {
	for _, edges := range other {
		for _, o := range edges {
			if e.line != o.line {
				continue
			}
			if e.line {
				d, f := e.end.sub(e.start), o.end.sub(o.start)
				if d.cross(f).Sign() != 0 || d.dot(f).Sign() >= 0 || d.cross(o.start.sub(e.start)).Sign() != 0 {
					continue
				}
			} else if e.ccw == o.ccw || !e.center.is(o.center) || e.r2.Cmp(o.r2) != 0 {
				continue
			}
			first, last := e.start.is(o.end), e.end.is(o.start)
			e.seamStart = e.seamStart || first || o.faces(e.start)
			e.seamEnd = e.seamEnd || last || o.faces(e.end)
			e.seam = e.seam || o.whole || !e.whole && first && last
		}
	}
}

// tip is, to rounding, the point of the edge a that pokes finds furthest past b. ok is false where float64 cannot compute it.
func tip(a, b touchEdge, want int) (touchPoint, bool) {
	var d touchPoint
	switch {
	case a.line:
		d = a.end.sub(a.start)
		return a.start.along(d, new(big.Rat).Quo(d.dot(b.center.sub(a.start)), d.dot(d))), true
	case b.line:
		t := b.end.sub(b.start)
		d = touchPoint{new(big.Rat).Neg(t[1]), t[0]}
		if want < 0 {
			d = d.reversed()
		}
	default:
		if d = a.center.sub(b.center); d.dot(d).Sign() == 0 {
			return a.start, true
		}
		if (want > 0) == b.ccw {
			d = d.reversed()
		}
	}
	t := proofarith.FloatRat(math.Sqrt(ratFloat(new(big.Rat).Quo(a.r2, d.dot(d)))))
	if t == nil || t.Sign() == 0 {
		return touchPoint{}, false
	}
	return a.center.along(d, t), true
}

// covered reports whether a region of regions other than those numbered but holds p, clear of its own boundary.
func covered(budget *proofbound.WorkBudget, p touchPoint, regions touchRegions, reach float64, but ...int) (bool, error) {
	for j, other := range regions {
		if slices.Contains(but, j) || unread(other) {
			continue
		}
		if err := scan(budget, other, 2); err != nil {
			return false, err
		}
		if _, near := sideOf(p, other, reach); near {
			continue
		}
		if side, _ := sideOf(p, other, math.Inf(1)); side > 0 {
			return true, nil
		}
	}
	return false, nil
}

// crossings are the points where the whole lines or circles of two edges cross, exact but for one square root. ok is false
// where they cross and float64 cannot compute them.
func crossings(e, o touchEdge) ([]touchPoint, bool) {
	if o.line {
		e, o = o, e
	}
	var foot, d touchPoint // the crossings lie at foot, or as far from it on both sides along d
	var h2 *big.Rat
	if e.line {
		if d = e.end.sub(e.start); d.dot(d).Sign() == 0 {
			return nil, true // an edge without length is a corner only
		}
		if o.line {
			f := o.end.sub(o.start)
			if n := d.cross(f); n.Sign() != 0 {
				return []touchPoint{e.start.along(d, new(big.Rat).Quo(o.start.sub(e.start).cross(f), n))}, true
			}
			return nil, true
		}
		foot = e.start.along(d, new(big.Rat).Quo(d.dot(o.center.sub(e.start)), d.dot(d)))
		h2 = new(big.Rat).Sub(o.r2, foot.sub(o.center).dot(foot.sub(o.center)))
	} else {
		c := o.center.sub(e.center)
		c2 := c.dot(c)
		if c2.Sign() == 0 {
			return nil, true
		}
		k := new(big.Rat).Sub(new(big.Rat).Add(c2, e.r2), o.r2)
		foot = e.center.along(c, k.Quo(k, new(big.Rat).Add(c2, c2)))
		h2 = new(big.Rat).Sub(e.r2, foot.sub(e.center).dot(foot.sub(e.center)))
		d = touchPoint{new(big.Rat).Neg(c[1]), c[0]}
	}
	if h2.Sign() <= 0 {
		return nil, true // apart, or a touch
	}
	t := proofarith.FloatRat(math.Sqrt(ratFloat(h2.Quo(h2, d.dot(d)))))
	if t == nil || t.Sign() == 0 {
		return nil, false
	}
	return []touchPoint{foot.along(d, t), foot.along(d, new(big.Rat).Neg(t))}, true
}

// crossesNear are the points where edges e and o cross between their ends, or within reach of an end. A crossing is left
// out only where that is proven: past the ends by more than reach, on a border that another region shares and clear of its
// ends, or at an end that lies exactly on both lines or circles and that hiddenPoke reads as a corner. The end of an arc
// may be stored off its own circle; then it stands for no crossing. ok is false where crossings cannot tell.
func crossesNear(e, o touchEdge, reach float64) ([]touchPoint, bool) {
	at, ok := crossings(e, o)
	if !ok {
		return nil, false
	}
	parted := func(p, q touchPoint) bool { d := p.sub(q); return math.Sqrt(ratFloat(d.dot(d))) > reach }
	var corners []touchPoint
	for _, pair := range [][2]touchEdge{{e, o}, {o, e}} {
		if pair[0].whole {
			continue
		}
		for i, end := range []touchPoint{pair[0].start, pair[0].end} {
			own, _ := pair[0].side(end)
			side, _ := pair[1].side(end)
			if own != 0 || side != 0 || i == 1 && !pair[0].joined || slices.ContainsFunc(corners, end.is) || len(at) == 0 {
				continue
			}
			corners = append(corners, end)
			a, b := at[0].sub(end), at[len(at)-1].sub(end)
			if a.dot(a).Cmp(b.dot(b)) > 0 {
				at = at[:1]
			} else {
				at = at[1:]
			}
		}
	}
	return slices.DeleteFunc(at, func(x touchPoint) bool {
		for _, f := range []touchEdge{e, o} {
			if (f.seam || !f.faces(x)) && (f.whole || parted(x, f.start) && parted(x, f.end)) {
				return true
			}
		}
		return false
	}), true
}

// openCrossing reports whether the boundaries of two of regions cross at a point of a, or within reach of a, that no third
// one covers clearly. A gap between regions that has no corner of theirs has such a point.
func openCrossing(budget *proofbound.WorkBudget, regions, a touchRegions, reach float64) (bool, error) {
	for i, left := range regions {
		for j, right := range regions[:i] {
			for _, e := range slices.Concat(left...) {
				for _, o := range slices.Concat(right...) {
					if err := budget.Step(); err != nil {
						return false, err
					}
					if !near(e.box, o.box, reach) {
						continue
					}
					points, ok := crossesNear(e, o, reach)
					if !ok {
						return true, nil
					}
					for _, x := range points {
						if held, err := covered(budget, x, regions, reach, i, j); err != nil {
							return false, err
						} else if held {
							continue
						}
						for _, region := range a {
							if err := scan(budget, region, 2); err != nil {
								return false, err
							}
							_, near := sideOf(x, region, reach)
							if side, _ := sideOf(x, region, math.Inf(1)); near || side > 0 || unread(region) {
								return true, nil
							}
						}
					}
				}
			}
		}
	}
	return false, nil
}

// cornerPokes reports whether the corner p of a section lies on the side want of b, or lies on b's boundary with an edge
// that leaves it to that side in one of the directions ways.
func cornerPokes(budget *proofbound.WorkBudget, p touchPoint, ways []touchPoint, b touchRegions, want int, reach float64) (bool, error) {
	past, held := false, make([]bool, len(ways))
	for _, region := range b {
		if err := scan(budget, region, 1+len(ways)); err != nil {
			return false, err
		}
		side, found := sideOf(p, region, reach)
		if !found {
			continue
		}
		for i, d := range ways {
			s := side
			if s == 0 {
				s = turnsInto(p, d, region)
			}
			if s == want && want > 0 {
				return true, nil
			}
			held[i] = held[i] || s != want // no other region may hold what sticks out
		}
		past = true
	}
	return want < 0 && past && slices.Contains(held, false), nil
}

// pokes reports whether the edge a passes, between its ends, to the side want of b by no more than reach: at the point of a
// that lies furthest on that side, which faces b between its ends.
func pokes(a, b touchEdge, want int, reach float64) bool {
	if b.line {
		if a.line {
			return false
		}
		d := b.end.sub(b.start)
		n := touchPoint{new(big.Rat).Neg(d[1]), d[0]}
		if want < 0 {
			n = touchPoint{d[1], new(big.Rat).Neg(d[0])}
		}
		if !a.holds(n) || !b.faces(a.center) {
			return false
		}
		// The point lies k/|d| + r on that side.
		k, d2 := n.dot(a.center.sub(b.start)), d.dot(d)
		if k.Sign() < 0 && new(big.Rat).Mul(k, k).Cmp(new(big.Rat).Mul(a.r2, d2)) >= 0 {
			return false
		}
		return ratFloat(k)/math.Sqrt(ratFloat(d2))+math.Sqrt(ratFloat(a.r2)) <= reach
	}
	inward := (want > 0) == b.ccw
	if a.line {
		d := a.end.sub(a.start)
		d2 := d.dot(d)
		if !inward || d2.Sign() == 0 || !a.faces(b.center) {
			return false
		}
		foot := a.start.along(d, new(big.Rat).Quo(d.dot(b.center.sub(a.start)), d2)).sub(b.center)
		f2 := foot.dot(foot)
		return f2.Cmp(b.r2) < 0 && b.holds(foot) && math.Sqrt(ratFloat(b.r2))-math.Sqrt(ratFloat(f2)) <= reach
	}
	d := a.center.sub(b.center)
	d2 := d.dot(d)
	ra, rb, gap := math.Sqrt(ratFloat(a.r2)), math.Sqrt(ratFloat(b.r2)), math.Sqrt(ratFloat(d2))
	back := d.reversed()
	if d2.Sign() == 0 {
		depth, past := rb-ra, a.r2.Cmp(b.r2) < 0
		if !inward {
			depth, past = ra-rb, a.r2.Cmp(b.r2) > 0
		}
		return past && depth <= reach && (a.whole || b.whole || b.holds(a.start.sub(a.center)) ||
			b.holds(a.end.sub(a.center)) || a.holds(b.start.sub(b.center)))
	}
	if !inward {
		return gap+ra-rb <= reach && rootAgainstSum(b.r2, d2, a.r2) < 0 && a.holds(d) && b.holds(d)
	}
	if !a.holds(back) {
		return false
	}
	if d2.Cmp(a.r2) >= 0 {
		return rb+ra-gap <= reach && rootAgainstSum(d2, a.r2, b.r2) < 0 && b.holds(d)
	}
	return rb-ra+gap <= reach && rootAgainstSum(a.r2, d2, b.r2) < 0 && b.holds(back)
}

// rootAgainstSum is the sign of √x − √y − √z, for squares that are not negative.
func rootAgainstSum(x, y, z *big.Rat) int {
	rest := new(big.Rat).Sub(x, y)
	rest.Sub(rest, z)
	if rest.Sign() < 0 {
		return -1
	}
	product := new(big.Rat).Mul(y, z)
	return rest.Mul(rest, rest).Cmp(product.Mul(product, big.NewRat(4, 1)))
}

// hiddenPoke reports whether the boundary of a passes to the side want of b's by no more than Sketch's own tolerance: a
// corner of a, an edge that leaves such a corner from b's boundary, or the point of an edge furthest past an edge of b. want is 1 for the inside of any region of b,
// and -1 for the outside of all of them.
//
// With union, a's regions may share borders and overlap, markSeams has read them, and only the boundary of them all
// counts. A corner of it then counts anywhere in b: a gap between two regions can be too thin for Sketch at any place.
func hiddenPoke(budget *proofbound.WorkBudget, a, b touchRegions, want int, reach float64, union bool) (bool, error) {
	corner := reach
	if union {
		corner = math.Inf(1)
	}
	for k, loops := range a {
		for _, edges := range loops {
			for i, e := range edges {
				if !e.whole || union {
					var ways []touchPoint
					if !e.seamStart {
						ways = append(ways, e.tangent(e.start))
					}
					if last := edges[(i+len(edges)-1)%len(edges)]; last.whole == e.whole && !last.seamEnd && last.end.is(e.start) {
						ways = append(ways, last.tangent(last.end).reversed())
					}
					if past, err := cornerPokes(budget, e.start, ways, b, want, corner); err != nil || past {
						return past, err
					}
				}
				if !e.whole && !e.joined {
					var ways []touchPoint
					if !e.seamEnd {
						ways = append(ways, e.tangent(e.end).reversed())
					}
					if past, err := cornerPokes(budget, e.end, ways, b, want, corner); err != nil || past {
						return past, err
					}
				}
				if e.seam {
					continue
				}
				for _, region := range b {
					for _, others := range region {
						for _, o := range others {
							if err := budget.Step(); err != nil {
								return false, err
							}
							if !near(e.box, o.box, reach) || !pokes(e, o, want, reach) {
								continue
							}
							if !union {
								return true, nil
							}
							point, ok := tip(e, o, want)
							if !ok {
								return true, nil
							}
							if held, err := covered(budget, point, a, reach, k); err != nil || !held {
								return err == nil, err
							}
						}
					}
				}
			}
		}
	}
	return false, nil
}

// onlyTouching falsifies Sketch's answer that a and b share nothing, or with within that a lies in b. Sketch takes two
// boundaries that pass each other by less than its tolerance for touching, and then no cell shows the overlap. An overlap
// that thin has a corner of one section, or the furthest point of a circular edge, strictly past the other's boundary,
// and exact numbers find it. Edges that touch exactly pass. Free-form edges are not read.
func onlyTouching(budget *proofbound.WorkBudget, a, b []momentinput.Profile, within bool) (bool, error) {
	ea, okA := readTouch(a)
	eb, okB := readTouch(b)
	if !okA || !okB {
		return false, nil
	}
	reach := reachOf(ea, eb)
	want := 1
	if within {
		want = -1
	}
	if past, err := hiddenPoke(budget, ea, eb, want, reach, false); err != nil || past {
		return false, err
	}
	union := within && len(eb) > 1
	if union {
		var err error
		if eb, err = markSeams(budget, eb); err != nil {
			return false, err
		}
		if open, err := openCrossing(budget, eb, ea, reach); err != nil || open {
			return false, err
		}
	}
	past, err := hiddenPoke(budget, eb, ea, 1, reach, union)
	return err == nil && !past, err
}

// reachOf is how far past a boundary the check looks: touchReach of the drawing that holds both sections.
func reachOf(sections ...touchRegions) float64 {
	lo, hi := [2]float64{math.Inf(1), math.Inf(1)}, [2]float64{math.Inf(-1), math.Inf(-1)}
	for _, side := range sections {
		for _, loops := range side {
			for _, edges := range loops {
				for _, e := range edges {
					lo = [2]float64{min(lo[0], e.box[0]), min(lo[1], e.box[2])}
					hi = [2]float64{max(hi[0], e.box[1]), max(hi[1], e.box[3])}
				}
			}
		}
	}
	return touchReach * max(hi[0]-lo[0], hi[1]-lo[1], 0)
}

// ThinOverlap reports whether Sketch takes sections a and b for touching while their stored numbers pass each other, and
// the distance, in millimetres, that parts them clear of Sketch's tolerance.
func ThinOverlap(ctx context.Context, budget *proofbound.WorkBudget, a, b []momentinput.Profile) (float64, bool, error) {
	ea, okA := readTouch(a)
	eb, okB := readTouch(b)
	if !okA || !okB {
		return 0, false, nil
	}
	if touching, err := onlyTouching(budget, a, b, false); err != nil || touching {
		return 0, false, err
	}
	touch, err := sectionCells(ctx, budget, a, b, true, func(inA, inB bool) bool { return !inA || !inB })
	return reachOf(ea, eb), touch, err
}
