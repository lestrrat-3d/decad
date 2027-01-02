package capband

import (
	"fmt"
	"math/big"
	"strings"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// This file decides whether agent-docs/tessellation-reach-design.md §7's slice-wise
// occupied-volume proof covers a cap-blend payload. The proof holds where every
// band section of the ideal polyhedron B1 is the chord polygon of the true
// offset section at the same azimuths: a whole turn, a line-line miter, and a
// join whose two walks meet exactly tangent (G1). A draft or cap-loop chamfer
// band also admits a near-tangent line–arc or arc–arc join, whose sliver its
// mesh charges (near_tangent.go, agent-docs/modify-design.md Part D §9.1.1), and a
// chamfer band restates an off-radius arc (restate.go, §7.1). A prism cap-loop
// chamfer band also admits a reflex corner, whose apex fan its mesh charges
// (§7, "Reflex connector"). Every test here is exact
// rational arithmetic over the record's own floats. None is a tolerance or a
// residual, so the predicate classifies the denoted geometry and never admits
// a band because its float readings happen to sit close together.
//
// Two consumers read it and must agree: booloperand.RequireVolumeProof
// (internal/booloperand/volume_proof.go) before any mesh is built, and
// tessellateCapBlend when it decides whether to publish the proof.

// OccupiedVolumeAdmission decides whether agent-docs/tessellation-reach-design.md §7's
// slice-wise occupied-volume proof covers every band of these loops. refusal is the
// staging ErrUnsupported naming the body (noun: "cap-loop chamfer", or
// "tapered extrude" for a draft body's wall band), the loop and the corner it
// fails on (nil when admitted); err is an infrastructure error (budget,
// record) and never a refusal.
//
// Every loop's walks are checked, because every loop's side wall is chorded and
// enters the proof's trimmed term through the same chord-polygon argument; the
// corner joins are checked only on a loop chamfered on at least one cap, since
// only a band has an offset foot whose locus the proof must follow.
//
// sharp is the band's per-walk amounts: a draft band's sharp rule, or a cap-loop
// chamfer's one setback on every walk; nil for a band whose mesh charges no
// near-tangent corner. With it, a corner JoinIsG1 rejects is admitted when
// NearTangentCorner reads it as a near-tangent join
// (agent-docs/modify-design.md Part D §9.1.1), and refused with that function's reason
// otherwise; every wall with such a join at an end must then pass
// NearTangentWallRefusal.
//
// restate marks a plain body's cap-loop chamfer. It admits a loop no band
// touches whatever ranges its segments run over, as long as every arc's End
// lies on the circle its Start states: the wall is the receiver's own, whose
// junction samples reach the points both neighbours denote.
//
// restate also admits a whole arc whose recorded end is off the circle its start
// states, read about its restatedCentre (agent-docs/tessellation-reach-design.md
// §7.1), when that arc is its walk's only recorded segment (every arc is
// today: only exactly collinear lines coalesce) and OffRadiusShift bounds it;
// every corner and wall of the loop is then read about the restated centres. Only a cap-loop chamfer's mesh charges what the
// restatement moves, so only it passes restate.
//
// reflex admits a reflex corner (a join the resolver reports as an arc: the
// cap-loop chamfer's apex fan about a convex corner of a hole, or a notch of
// an outer loop). It is true only for a band whose mesh charges the connector
// (agent-docs/tessellation-reach-design.md §7, "Reflex connector"): a prism
// cap-loop chamfer. A band that does not charge it (route L brep bands, draft,
// fillet, loft) passes false and keeps the refusal.
//
// miter admits a genuine miter between a straight wall and a circular one
// (LineArcMiter). It is true only for a band whose mesh charges it
// (agent-docs/tessellation-reach-design.md §7.2): a prism cap-loop chamfer.
func OccupiedVolumeAdmission(
	budget *proofbound.WorkBudget,
	noun string,
	loops []sectionrecord.LoopRecord,
	startLoops, endLoops map[int]bool,
	resolve func(int, sectionrecord.LoopRecord) ([]survey2d.SideWalk, func() ([]bool, error), error),
	sharp SharpAmounts,
	restate bool,
	reflex bool,
	miter bool,
) (error, error) {
	for li, loop := range loops {
		walks, joinArcs, err := resolve(li, loop)
		if err != nil {
			return nil, err
		}
		n := len(walks)
		for _, w := range walks {
			if !w.IsLine() && !w.IsCircular() {
				// Unreachable today: Chamfer refuses a free-form wall before a
				// payload exists. The arm keeps the predicate's own contract
				// true for any payload that reaches it.
				return admissionRefusal(noun, li, wallAt(w), `a wall that is neither straight nor circular`), nil
			}
		}
		if n == 1 && walks[0].Closed {
			// The whole turn: one closed circle, no corner, and a band whose two
			// directrices sweep the same exact window.
			continue
		}
		banded := startLoops[li] || endLoops[li]
		if restate && !banded {
			// The wall of a loop no band touches is the plain prism's own, so its
			// trimmed junctions are charged as that prism's mesh charges them.
			plain, err := arcsHoldTheirEnds(budget, loop)
			if err != nil {
				return nil, err
			}
			if plain {
				continue
			}
		}
		for _, w := range walks {
			for _, si := range w.Segs {
				if err := budget.Step(); err != nil {
					return nil, err
				}
				seg, err := sectionrecord.NormalizeSegment(loop.Segments[si])
				if err != nil {
					return nil, err
				}
				why := SegmentRefusal(seg)
				if why == "" {
					continue
				}
				if arc, isArc := seg.(sectionrecord.ArcSeg); restate && isArc && offRadius(arc) {
					if _, ok := OffRadiusShift(arc, 0); ok && len(w.Segs) == 1 {
						continue
					}
					why = restateRefusal
				}
				return admissionRefusal(noun, li, fmt.Sprintf(`recorded segment %d`, si), why), nil
			}
		}
		if !banded {
			continue
		}
		arcs, err := joinArcs()
		if err != nil {
			return nil, err
		}
		var amounts []float64
		var amountDelta float64
		var charges []*NearTangentCharge // corner i's near-tangent charge, nil where exact
		for i := range n {
			if err := budget.Step(); err != nil {
				return nil, err
			}
			prev, cur := walks[(i+n-1)%n], walks[i]
			if arcs[i] {
				if reflex {
					continue
				}
				return admissionRefusal(noun, li, cornerAt(prev, cur), `a reflex corner, whose apex fan's stations no recorded window states`), nil
			}
			if prev.IsLine() && cur.IsLine() {
				// A line-line miter: the foot is the intersection of two offset
				// lines, affine in the offset amount.
				continue
			}
			prevSeg, err := sectionrecord.NormalizeSegment(loop.Segments[prev.Segs[len(prev.Segs)-1]])
			if err != nil {
				return nil, err
			}
			curSeg, err := sectionrecord.NormalizeSegment(loop.Segments[cur.Segs[0]])
			if err != nil {
				return nil, err
			}
			prevC, okP := readCorner(prevSeg, restate)
			curC, okC := readCorner(curSeg, restate)
			if !okP || !okC {
				return admissionRefusal(noun, li, cornerAt(prev, cur), restateRefusal), nil
			}
			if joinIsG1(prevC, curC) {
				continue
			}
			if sharp != nil && amounts == nil {
				amounts, amountDelta = sharp(li, walks)
				if len(amounts) != n {
					return nil, fmt.Errorf(`%w: %d offset amounts for the %d walks of loop %d`, decaderr.ErrDegenerate, len(amounts), n, li)
				}
			}
			if sharp != nil && standingCorner(prevC, curC, amounts[(i+n-1)%n], amounts[i]) {
				continue
			}
			if miter && LineArcMiter(prevSeg, curSeg) {
				continue
			}
			// A join the build's held-tangent rule read as tangent lands here
			// too when the recorded floats do not make it exactly tangent: the
			// true corner then turns by a sliver and its foot locus is a conic.
			// A band passed no amounts has no term for the volume between that
			// locus and the ruled cells; a draft or cap-loop chamfer band charges
			// it for a near-tangent line–arc or arc–arc join
			// (agent-docs/modify-design.md Part D §9.1.1).
			if sharp == nil {
				return admissionRefusal(noun, li, cornerAt(prev, cur), notTangentWhy, notTangentHint), nil
			}
			charge, why, hint := nearTangentCorner(prevC, curC, amounts[(i+n-1)%n], amounts[i], amountDelta)
			if why != "" {
				return admissionRefusal(noun, li, cornerAt(prev, cur), why, hint), nil
			}
			if charges == nil {
				charges = make([]*NearTangentCharge, n)
			}
			charges[i] = &charge
		}
		// Lemma 2 of agent-docs/modify-design.md Part D §9.1.1 assumes every wall
		// at a near-tangent join survives at every level.
		for i, w := range walks {
			if charges == nil {
				break
			}
			start, end := charges[i], charges[(i+1)%n]
			if start == nil && end == nil {
				continue
			}
			if err := budget.Step(); err != nil {
				return nil, err
			}
			var rhoStart, rhoEnd float64
			if start != nil {
				rhoStart = start.Rho
			}
			if end != nil {
				rhoEnd = end.Rho
			}
			if why := NearTangentWallRefusal(loop, walks, i, amounts, amountDelta, rhoStart, rhoEnd, restate); why != "" {
				return admissionRefusal(noun, li, wallAt(w), why), nil
			}
		}
	}
	return nil, nil //nolint:nilnil // both answers absent is the admission: no refusal and no infrastructure error
}

// standingCorner reports a corner neither of whose walls moves and whose two
// recorded segments meet at one point: a draft's kept walls
// (agent-docs/modify-design.md Part D §10.2). The corner stands on that point at
// every level, whatever angle the walls meet at, so it adds no volume between
// the true locus and the ruled cells.
func standingCorner(prev, cur cornerSegment, prevAmount, curAmount float64) bool {
	if prevAmount != 0 || curAmount != 0 {
		return false
	}
	p, okP := joinEnds(prev)
	c, okC := joinEnds(cur)
	return okP && okC && p.end[0].Cmp(c.start[0]) == 0 && p.end[1].Cmp(c.start[1]) == 0
}

// admissionRefusal is the staging ErrUnsupported a band the proof does
// not cover surfaces, naming the loop and where in it the proof fails: a
// recorded segment, or a corner by its plane-local point and the two
// recorded segments meeting there. Its text carries "no proof of the
// volume", the phrase Verify's diagnostic and every caller matching on the
// cause read.
// hint, when given, follows the refusal and says what the record would need
// to be admitted.
func admissionRefusal(noun string, li int, where, why string, hint ...string) error {
	return fmt.Errorf(`%w: loop %d of this %s has %s at %s, so its mesh carries no proof of the volume it and the body it stands for differ by, and no boolean may compose it%s`, decaderr.ErrUnsupported, li, noun, why, where, strings.Join(hint, ""))
}

// cornerAt names the corner where prev arrives at cur: its plane-local point
// and the recorded segments that meet there.
func cornerAt(prev, cur survey2d.SideWalk) string {
	return fmt.Sprintf(`the corner (%g, %g) between recorded segments %d and %d`, cur.StartU, cur.StartV, prev.Segs[len(prev.Segs)-1], cur.Segs[0])
}

// wallAt names a walk by the recorded segments it covers.
func wallAt(w survey2d.SideWalk) string {
	return fmt.Sprintf(`the wall over recorded segments %v`, w.Segs)
}

// SegmentRefusal states why one recorded segment of a cornered loop
// gives the proof no exact junction to pair, or "" when it gives one.
//
// A walk's junction vertex is the recorded coordinate only for a LineSeg or an
// ArcSeg over its natural parameter range; a trimmed range or a CircleSeg
// inside a multi-walk loop puts the junction at a computed angle instead. An
// ArcSeg denotes the circle through Start about Center
// (circularEndpointInterval), while the walk pins its end to the recorded End
// (pinArcWalkEnds); only exact equality of the two squared radii puts that
// pinned junction ON the denoted curve (arcWalkEnd's doc comment).
func SegmentRefusal(seg sectionrecord.CurveSegment) string {
	switch s := seg.(type) {
	case sectionrecord.LineSeg:
		if !naturalRange(s.TStart, s.TEnd) {
			return `a trimmed or circular-segment junction that has no recorded coordinate the proof can pair`
		}
		return ""
	case sectionrecord.ArcSeg:
		if !naturalRange(s.TStart, s.TEnd) {
			return `a trimmed or circular-segment junction that has no recorded coordinate the proof can pair`
		}
		start := squaredRadius(s.Start, s.Center)
		end := squaredRadius(s.End, s.Center)
		if start == nil || end == nil || start.Cmp(end) != 0 {
			return `an arc whose recorded end is not on the circle its start states`
		}
		return ""
	default:
		return `a trimmed or circular-segment junction that has no recorded coordinate the proof can pair`
	}
}

// arcsHoldTheirEnds reports whether every ArcSeg of loop, trimmed or whole,
// has its recorded End exactly on the circle its Start states. The charge for
// an arc that does not (OffRadiusLoop) reads loops of whole arcs and lines only.
func arcsHoldTheirEnds(budget *proofbound.WorkBudget, loop sectionrecord.LoopRecord) (bool, error) {
	for _, raw := range loop.Segments {
		if err := budget.Step(); err != nil {
			return false, err
		}
		seg, err := sectionrecord.NormalizeSegment(raw)
		if err != nil {
			return false, err
		}
		arc, ok := seg.(sectionrecord.ArcSeg)
		if !ok {
			continue
		}
		start, end := squaredRadius(arc.Start, arc.Center), squaredRadius(arc.End, arc.Center)
		if start == nil || end == nil || start.Cmp(end) != 0 {
			return false, nil
		}
	}
	return true, nil
}

// naturalRange reports whether a segment runs over its whole natural
// parameter range, in either sense.
func naturalRange(tStart, tEnd float64) bool {
	return (tStart == 0 && tEnd == 1) || (tStart == 1 && tEnd == 0)
}

// squaredRadius is |p − c|² over the rationals, or nil for a
// coordinate that denotes no rational.
func squaredRadius(p, c sectionrecord.Point2) *big.Rat {
	du, dv := ratSub(p.U, c.U), ratSub(p.V, c.V)
	if du == nil || dv == nil {
		return nil
	}
	return new(big.Rat).Add(new(big.Rat).Mul(du, du), new(big.Rat).Mul(dv, dv))
}

// ratSub is a − b over the rationals, or nil for a non-finite operand.
func ratSub(a, b float64) *big.Rat {
	ra, rb := proofarith.FloatRat(a), proofarith.FloatRat(b)
	if ra == nil || rb == nil {
		return nil
	}
	return new(big.Rat).Sub(ra, rb)
}

// JoinIsG1 reports whether prev's walk end and cur's walk start are the same recorded
// point and the two exact tangent directions there are parallel with the same sense —
// exact rational arithmetic over the record's floats, never a tolerance.
//
// A LineSeg walks from Start to End, or End to Start when TStart == 1, with
// direction end − start at both ends. An ArcSeg walks counter-clockwise from
// Start to End, or clockwise from End to Start when TStart == 1, and its
// tangent at a point P is that sense times rot90(P − Center), rot90(x, y) =
// (−y, x). Any other kind, or a coordinate that denotes no rational, is not a
// join this test can prove.
func JoinIsG1(prev, cur sectionrecord.CurveSegment) bool {
	pc, okP := recordedCorner(prev)
	cc, okC := recordedCorner(cur)
	return okP && okC && joinIsG1(pc, cc)
}

// joinIsG1 is JoinIsG1 over two segments read about the centres they carry.
func joinIsG1(prev, cur cornerSegment) bool {
	p, ok := joinEnds(prev)
	if !ok {
		return false
	}
	c, ok := joinEnds(cur)
	if !ok {
		return false
	}
	prevEnd, prevTan := p.end, p.tanEnd
	curStart, curTan := c.start, c.tanStart
	if prevEnd[0].Cmp(curStart[0]) != 0 || prevEnd[1].Cmp(curStart[1]) != 0 {
		return false
	}
	cross := new(big.Rat).Sub(new(big.Rat).Mul(prevTan[0], curTan[1]), new(big.Rat).Mul(prevTan[1], curTan[0]))
	if cross.Sign() != 0 {
		return false
	}
	dot := new(big.Rat).Add(new(big.Rat).Mul(prevTan[0], curTan[0]), new(big.Rat).Mul(prevTan[1], curTan[1]))
	return dot.Sign() > 0
}

// joinEnd is one segment's walk start and end and its exact tangent
// direction at each, as JoinIsG1 states them.
type joinEnd struct {
	start, end       [2]*big.Rat
	tanStart, tanEnd [2]*big.Rat
}

// joinEnds reads one segment's joinEnd, an arc's tangents about the centre
// cs carries, ok == false for a kind JoinIsG1 does not pair or a coordinate
// that denotes no rational.
func joinEnds(cs cornerSegment) (joinEnd, bool) {
	ratPoint := func(p sectionrecord.Point2) ([2]*big.Rat, bool) {
		u, v := proofarith.FloatRat(p.U), proofarith.FloatRat(p.V)
		return [2]*big.Rat{u, v}, u != nil && v != nil
	}
	switch s := cs.seg.(type) {
	case sectionrecord.LineSeg:
		a, b := s.Start, s.End
		if s.TStart == 1 {
			a, b = b, a
		}
		ra, okA := ratPoint(a)
		rb, okB := ratPoint(b)
		if !okA || !okB {
			return joinEnd{}, false
		}
		dir := [2]*big.Rat{new(big.Rat).Sub(rb[0], ra[0]), new(big.Rat).Sub(rb[1], ra[1])}
		return joinEnd{start: ra, end: rb, tanStart: dir, tanEnd: dir}, true
	case sectionrecord.ArcSeg:
		a, b := s.Start, s.End
		sense := big.NewRat(1, 1)
		if s.TStart == 1 {
			a, b = b, a
			sense = big.NewRat(-1, 1)
		}
		ra, okA := ratPoint(a)
		rb, okB := ratPoint(b)
		rc := cs.center
		okC := rc[0] != nil && rc[1] != nil
		if !okA || !okB || !okC {
			return joinEnd{}, false
		}
		tangent := func(p [2]*big.Rat) [2]*big.Rat {
			du := new(big.Rat).Sub(p[0], rc[0])
			dv := new(big.Rat).Sub(p[1], rc[1])
			return [2]*big.Rat{new(big.Rat).Mul(sense, new(big.Rat).Neg(dv)), new(big.Rat).Mul(sense, du)}
		}
		return joinEnd{start: ra, end: rb, tanStart: tangent(ra), tanEnd: tangent(rb)}, true
	default:
		return joinEnd{}, false
	}
}
