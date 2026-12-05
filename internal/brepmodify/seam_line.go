package brepmodify

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// seamLine is a directed, exactly rational segment.
type seamLine struct{ start, end seamPoint }

type seamCurve struct {
	arc  *seamArc
	line *seamLine
}

func seamCurveOf(seg sectionrecord.CurveSegment) (seamCurve, bool) {
	switch s := seg.(type) {
	case sectionrecord.ArcSeg:
		a, ok := seamArcOf(s, nil)
		return seamCurve{arc: &a}, ok
	case sectionrecord.LineSeg:
		l, ok := seamLineOf(s)
		return seamCurve{line: &l}, ok
	default:
		return seamCurve{}, false
	}
}

func seamCurvesClear(budget *proofbound.WorkBudget, a, b seamCurve) (bool, error) {
	switch {
	case a.arc != nil && b.arc != nil:
		return seamAdjacentClear(budget, *a.arc, *b.arc)
	case a.line != nil && b.line != nil:
		return seamLinesClear(budget, *a.line, *b.line)
	case a.line != nil && b.arc != nil:
		return seamLineArcClear(budget, *a.line, *b.arc, true)
	case a.arc != nil && b.line != nil:
		return seamLineArcClear(budget, *b.line, *a.arc, false)
	default:
		return false, nil
	}
}

func seamLineOf(s sectionrecord.LineSeg) (seamLine, bool) {
	a, oka := seamPointOf(s.Start)
	b, okb := seamPointOf(s.End)
	if !oka || !okb || !((s.TStart == 0 && s.TEnd == 1) || (s.TStart == 1 && s.TEnd == 0)) {
		return seamLine{}, false
	}
	if s.TStart == 1 {
		a, b = b, a
	}
	if a.x.Cmp(b.x) == 0 && a.y.Cmp(b.y) == 0 {
		return seamLine{}, false
	}
	return seamLine{a, b}, true
}

func seamRatCross(a, b seamPoint) *big.Rat {
	return new(big.Rat).Sub(new(big.Rat).Mul(a.x, b.y), new(big.Rat).Mul(a.y, b.x))
}

func seamPointEqual(a, b seamPoint) bool { return a.x.Cmp(b.x) == 0 && a.y.Cmp(b.y) == 0 }

func seamUnitInterval(t *big.Rat) bool { return t.Sign() >= 0 && t.Cmp(big.NewRat(1, 1)) <= 0 }

// seamLinesClear checks both segments and both possible evaluator closures:
// the chord and the two legs through the intersection of their supports.
// A support intersection behind either adjacent end would make a corner leg
// retrace that segment, so decline even when the evaluator would use a chord.
func seamLinesClear(budget *proofbound.WorkBudget, a, b seamLine) (bool, error) {
	if err := budget.Step(); err != nil {
		return false, err
	}
	da, db := seamPointSub(a.end, a.start), seamPointSub(b.end, b.start)
	den := seamRatCross(da, db)
	if den.Sign() == 0 {
		return false, nil
	}
	if seamPointEqual(a.end, b.start) {
		return true, nil
	}
	delta := seamPointSub(b.start, a.start)
	ta := new(big.Rat).Quo(seamRatCross(delta, db), den)
	tb := new(big.Rat).Quo(seamRatCross(delta, da), den)
	if ta.Cmp(big.NewRat(1, 1)) < 0 || tb.Sign() > 0 {
		return false, nil
	}
	if seamUnitInterval(ta) && seamUnitInterval(tb) {
		return false, nil
	}
	chord := seamPointSub(b.start, a.end)
	return seamRatCross(da, chord).Sign() != 0 && seamRatCross(db, chord).Sign() != 0, nil
}

// seamLineArcClear checks a line, a circular arc and their closing chord. A
// shared rational endpoint is removed algebraically before testing the other
// root, so near-tangency does not rely on a float residual.
func seamLineArcClear(budget *proofbound.WorkBudget, line seamLine, arc seamArc, lineFirst bool) (bool, error) {
	if err := budget.Step(); err != nil {
		return false, err
	}
	lineEnd := line.start
	if lineFirst {
		lineEnd = line.end
	}
	var ap seamBox
	var ar *seamPoint
	var ok bool
	if lineFirst {
		ap, ar, ok = arc.endpoint(!arc.reverse)
	} else {
		ap, ar, ok = arc.endpoint(arc.reverse)
	}
	if !ok {
		return false, nil
	}
	d := seamPointSub(line.end, line.start)
	f := seamPointSub(line.start, arc.c)
	aa := seamPointDot(d, d)
	bb := new(big.Rat).Mul(big.NewRat(2, 1), seamPointDot(f, d))
	cc := new(big.Rat).Sub(seamPointDot(f, f), arc.r2)
	disc := new(big.Rat).Sub(new(big.Rat).Mul(bb, bb), new(big.Rat).Mul(big.NewRat(4, 1), new(big.Rat).Mul(aa, cc)))
	shared := ar != nil && seamPointEqual(lineEnd, *ar)
	if shared && disc.Sign() < 0 {
		return false, nil
	}
	var candidates []ivl
	if disc.Sign() >= 0 {
		den := new(big.Rat).Mul(big.NewRat(2, 1), aa)
		if shared {
			t := new(big.Rat)
			if lineFirst {
				t.SetInt64(1)
			}
			other := new(big.Rat).Sub(new(big.Rat).Quo(new(big.Rat).Neg(bb), aa), t)
			if disc.Sign() != 0 {
				candidates = append(candidates, ivPoint(other))
			}
		} else {
			root, yes := seamSqrt(ivPoint(disc))
			if !yes {
				return false, nil
			}
			base := ivPoint(new(big.Rat).Neg(bb))
			lo, yes1 := base.sub(root).quo(ivPoint(den))
			hi, yes2 := base.add(root).quo(ivPoint(den))
			if !yes1 || !yes2 {
				return false, nil
			}
			candidates = append(candidates, lo)
			if disc.Sign() != 0 {
				candidates = append(candidates, hi)
			}
		}
	}
	for _, t := range candidates {
		if t.hi.Sign() < 0 || t.lo.Cmp(big.NewRat(1, 1)) > 0 {
			continue
		}
		if t.lo.Sign() <= 0 || t.hi.Cmp(big.NewRat(1, 1)) >= 0 {
			return false, nil
		}
		p := seamBoxAdd(seamBoxPoint(line.start), seamBoxMul(seamBoxPoint(d), t))
		inside, decided := arc.contains(p)
		if !decided || inside {
			return false, nil
		}
	}
	if shared {
		return true, nil
	}
	lp := seamBoxPoint(lineEnd)
	chord := seamBoxSub(ap, lp)
	if sign, yes := seamSign(seamBoxCross(seamBoxPoint(d), chord)); !yes || sign == 0 {
		return false, nil
	}
	return seamChordClear(ap, lp, arc), nil
}

// seamProjection projects a float foot onto an exact rational source line.
func seamProjection(p sectionrecord.Point2, src sectionrecord.LineSeg) (seamPoint, bool) {
	q, okq := seamPointOf(p)
	a, oka := seamPointOf(src.Start)
	b, okb := seamPointOf(src.End)
	if !okq || !oka || !okb {
		return seamPoint{}, false
	}
	d := seamPointSub(b, a)
	d2 := seamPointDot(d, d)
	if d2.Sign() == 0 {
		return seamPoint{}, false
	}
	k := new(big.Rat).Quo(seamPointDot(seamPointSub(q, a), d), d2)
	return seamPointAdd(a, seamPointMul(d, k)), true
}
