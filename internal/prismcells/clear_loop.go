package prismcells

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// LoopsClear reports whether loop keeps clear of every one of others by more
// than displaced plus farHoleGap of their size, so that no wall the
// displacement allows moves one loop across another
// (agent-docs/prism-boolean-design.md Part S §7). It reads lines, circles and
// arcs; an arc counts as its whole circle unless it turns at most half way and
// the other curve lies beyond its chord. Any other curve answers false.
// true is proven, compared in exact fractions. false may be a near miss.
func LoopsClear(budget *proofbound.WorkBudget, loop momentinput.LoopRecord, others []momentinput.LoopRecord,
	displaced float64) (bool, error) {
	box, ok, err := loopBox(budget, loop)
	if err != nil || !ok {
		return false, err
	}
	for _, other := range others {
		otherBox, ok, err := loopBox(budget, other)
		if err != nil || !ok {
			return false, err
		}
		if boxesApart(otherBox, box, displaced) {
			continue
		}
		g, ok := floatRats(proofbound.AbsSumUpper(displaced, farHoleGap*max(1, box.reach(), otherBox.reach())))
		if !ok {
			return false, nil
		}
		for _, segment := range loop.Segments {
			a, ok := clearPartOf(segment)
			if !ok {
				return false, nil
			}
			for _, against := range other.Segments {
				if err := budget.Step(); err != nil {
					return false, err
				}
				b, ok := clearPartOf(against)
				if !ok || !partsClear(a, b, g[0]) {
					return false, nil
				}
			}
		}
	}
	return true, nil
}

// ProvenApart reports whether the walls a and b record never meet: they stay
// more than nothing apart, compared in exact fractions. It reads lines, circles
// and arcs; an arc counts as its whole circle unless it turns at most half way
// and the other wall lies beyond its chord. true is proven. false says nothing.
func ProvenApart(a, b momentinput.CurveSegment) bool {
	p, okP := clearPartOf(a)
	q, okQ := clearPartOf(b)
	return okP && okQ && partsClear(p, q, new(big.Rat))
}

// NearMissClear reports whether every wall of tool stays off every wall of
// target, the other operand's, by more than displaced, unless the two touch or
// cross on the held sections. A pair counts as touching where its recorded
// numbers touch exactly, or where met says the arrangement cut or joined those
// two walls, which it charges as its cuts
// (agent-docs/prism-boolean-design.md Part G §3 A6). Nothing is read as touching
// by a tolerance. met takes the segment's index in its target loop and in tool.
func NearMissClear(budget *proofbound.WorkBudget, target []momentinput.LoopRecord, tool momentinput.LoopRecord,
	displaced float64, met func(loop, segment, toolSegment int) bool) (bool, error) {
	if displaced == 0 {
		return true, nil
	}
	gaps, ok := floatRats(0, displaced)
	if !ok {
		return false, nil
	}
	// Each tool wall is read once, not once for each target wall.
	walls := make([]clearPart, len(tool.Segments))
	read := make([]bool, len(tool.Segments))
	for j, segment := range tool.Segments {
		walls[j], read[j] = clearPartOf(segment)
	}
	for l, loop := range target {
		for i, against := range loop.Segments {
			b, ok := clearPartOf(against)
			if !ok {
				return false, nil
			}
			for j, segment := range tool.Segments {
				if err := budget.Step(); err != nil {
					return false, err
				}
				if !read[j] {
					return false, nil
				}
				a := walls[j]
				// met is a lookup, so a joined pair costs no exact arithmetic.
				if met(l, i, j) || partsClear(a, b, gaps[1]) {
					continue
				}
				// A part of a circle is read too widely to prove a touch.
				if partial(segment) || partial(against) || partsClear(a, b, gaps[0]) {
					return false, nil
				}
			}
		}
	}
	return true, nil
}

// partial reports whether segment is less than the whole curve clearPartOf reads.
func partial(segment momentinput.CurveSegment) bool {
	switch s := segment.(type) {
	case momentinput.ArcSeg:
		return true
	case momentinput.CircleSeg:
		return math.Abs(s.TEnd-s.TStart) != 1
	}
	return false
}

// clearPart is a line segment from a to b, or, with low set, a circle round a
// whose radius lies in [low, high]. from and to are set on an arc of at most
// half a turn, which lies on or right of the line through from and then to.
type clearPart struct {
	a, b      []*big.Rat
	low, high *big.Rat
	from, to  []*big.Rat
}

func clearPartOf(segment momentinput.CurveSegment) (clearPart, bool) {
	switch s := segment.(type) {
	case momentinput.LineSeg:
		v, ok := floatRats(s.Start.U, s.Start.V, s.End.U, s.End.V, s.TStart, s.TEnd)
		if !ok {
			return clearPart{}, false
		}
		// The wall is the recorded range, not the carrier it is cut from.
		at := func(t *big.Rat) []*big.Rat {
			p := make([]*big.Rat, 2)
			for i := range p {
				p[i] = new(big.Rat).Sub(v[2+i], v[i])
				p[i].Add(p[i].Mul(p[i], t), v[i])
			}
			return p
		}
		return clearPart{a: at(v[4]), b: at(v[5])}, true
	case momentinput.CircleSeg:
		v, ok := floatRats(s.Center.U, s.Center.V, s.Radius.Base())
		if !ok {
			return clearPart{}, false
		}
		r := v[2].Abs(v[2])
		part := clearPart{a: v[:2], low: r, high: r}
		if math.Abs(s.TEnd-s.TStart) <= 0.5 {
			// The ends are rounded, by far less than the gap asked for.
			walk, err := boundarywalk.WalkOf(s, nil)
			if err != nil {
				return part, true
			}
			ends, ok := floatRats(walk.StartU, walk.StartV, walk.EndU, walk.EndV)
			if !ok {
				return part, true
			}
			part.from, part.to = ends[:2], ends[2:]
			if s.TEnd < s.TStart {
				part.from, part.to = part.to, part.from
			}
		}
		return part, true
	case momentinput.ArcSeg:
		v, ok := floatRats(s.Center.U, s.Center.V, s.Start.U, s.Start.V, s.End.U, s.End.V)
		if !ok {
			return clearPart{}, false
		}
		p, q := squaredGap(v[2:4], v[:2]), squaredGap(v[4:], v[:2])
		radii, ok := floatRats(proofbound.RatSqrtDown(proofbound.RatMin(p, q)), proofbound.RatSqrtUp(proofbound.RatMax(p, q)))
		if !ok {
			return clearPart{}, false
		}
		part := clearPart{a: v[:2], low: radii[0], high: radii[1]}
		// The arc runs counter-clockwise from Start to End about the centre.
		turn := leftOf(v[:2], v[2:4], v[4:])
		if turn.Sign() > 0 || turn.Sign() == 0 && squaredGap(v[2:4], v[4:]).Cmp(p) > 0 {
			part.from, part.to = v[2:4], v[4:]
		}
		return part, true
	}
	return clearPart{}, false
}

// partsClear reports whether the two parts stay more than g apart.
func partsClear(a, b clearPart, g *big.Rat) bool {
	if beyondChord(a, b, g) || beyondChord(b, a, g) {
		return true
	}
	switch {
	case a.low != nil && b.low != nil:
		// circlesClear takes one exact radius, so the other range widens g.
		width := new(big.Rat).Sub(a.high, a.low)
		return circlesClear(squaredGap(a.a, b.a), a.low, b.low, b.high, width.Add(width, g))
	case a.low != nil:
		return circleLineClear(a, b, g)
	case b.low != nil:
		return circleLineClear(b, a, g)
	}
	if linesApart(a, b, g) {
		return true
	}
	if crosses(a.a, a.b, b.a, b.b) {
		return false
	}
	gap := new(big.Rat).Mul(g, g)
	return segmentGap(a.a, b.a, b.b).Cmp(gap) > 0 && segmentGap(a.b, b.a, b.b).Cmp(gap) > 0 &&
		segmentGap(b.a, a.a, a.b).Cmp(gap) > 0 && segmentGap(b.b, a.a, a.b).Cmp(gap) > 0
}

// linesApart reports whether along u or along v the two line segments lie more
// than g apart, which puts every point of one more than g from the other. false
// says nothing.
func linesApart(a, b clearPart, g *big.Rat) bool {
	gap := new(big.Rat)
	beyond := func(p, q clearPart, i int) bool {
		low, high := p.a[i], q.a[i]
		if p.b[i].Cmp(low) < 0 {
			low = p.b[i]
		}
		if q.b[i].Cmp(high) > 0 {
			high = q.b[i]
		}
		return low.Cmp(high) > 0 && gap.Sub(low, high).Cmp(g) > 0
	}
	for i := range 2 {
		if beyond(a, b, i) || beyond(b, a, i) {
			return true
		}
	}
	return false
}

// circleLineClear reports whether line lies wholly outside circle's band, or
// wholly inside it, by more than g.
func circleLineClear(circle, line clearPart, g *big.Rat) bool {
	reach := new(big.Rat).Add(circle.high, g)
	if segmentGap(circle.a, line.a, line.b).Cmp(reach.Mul(reach, reach)) > 0 {
		return true
	}
	within := new(big.Rat).Sub(circle.low, g)
	if within.Sign() <= 0 {
		return false
	}
	within.Mul(within, within)
	return squaredGap(line.a, circle.a).Cmp(within) < 0 && squaredGap(line.b, circle.a).Cmp(within) < 0
}

// beyondChord reports whether other lies wholly left of arc's chord, by more
// than g, so that the arc cannot reach it.
func beyondChord(arc, other clearPart, g *big.Rat) bool {
	if arc.from == nil {
		return false
	}
	length := squaredGap(arc.from, arc.to)
	left := func(p []*big.Rat, reach *big.Rat) bool {
		side := leftOf(arc.from, arc.to, p)
		limit := new(big.Rat).Mul(reach, reach)
		return side.Sign() > 0 && side.Mul(side, side).Cmp(limit.Mul(limit, length)) > 0
	}
	if other.low != nil {
		return left(other.a, new(big.Rat).Add(other.high, g))
	}
	return left(other.a, g) && left(other.b, g)
}

// leftOf is positive where r lies left of the line from p to q.
func leftOf(p, q, r []*big.Rat) *big.Rat {
	left := new(big.Rat).Mul(new(big.Rat).Sub(q[0], p[0]), new(big.Rat).Sub(r[1], p[1]))
	right := new(big.Rat).Mul(new(big.Rat).Sub(q[1], p[1]), new(big.Rat).Sub(r[0], p[0]))
	return left.Sub(left, right)
}

// crosses reports whether the segments ab and cd cross at a point inside both.
func crosses(a, b, c, d []*big.Rat) bool {
	return leftOf(a, b, c).Sign()*leftOf(a, b, d).Sign() < 0 && leftOf(c, d, a).Sign()*leftOf(c, d, b).Sign() < 0
}
