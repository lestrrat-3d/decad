package boundarywalk

import (
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// LineCornerHolds reports whether the straight walls of prev and next, two
// adjacent recorded line segments, run on to one point that JunctionVertex's
// reach from its held corner covers, so the two walls share one denoted corner.
// It reads decad's own record and can only withdraw an admission.
//
// Where the two segments record one natural end, that point is the corner.
// Where they lie on one line, every point of it serves. Otherwise the corner is
// the exact crossing of the two recorded lines, which must lie within the reach
// of the held point. Any other kind of segment reports false.
func LineCornerHolds(prevSeg, nextSeg CurveSegment) bool {
	a, okA := valueSegment(prevSeg).(LineSeg)
	b, okB := valueSegment(nextSeg).(LineSeg)
	if !okA || !okB || a.Start == a.End || b.Start == b.End {
		return false
	}
	p, okP := naturalEnd(a, a.TEnd)
	q, okQ := naturalEnd(b, b.TStart)
	if okP && okQ && p == q {
		return true
	}
	for _, f := range [...]float64{a.Start.U, a.Start.V, a.End.U, a.End.V, b.Start.U, b.Start.V, b.End.U, b.End.V} {
		if proofbound.IsNonFinite(f) {
			return false
		}
	}
	dy := proofarith.DyOfFinite
	sub := proofarith.DySubScalar
	cross := func(u, v, x, y proofarith.Dyadic) proofarith.Dyadic {
		return sub(proofarith.DyMul(u, y), proofarith.DyMul(v, x))
	}
	au, av := sub(dy(a.End.U), dy(a.Start.U)), sub(dy(a.End.V), dy(a.Start.V))
	bu, bv := sub(dy(b.End.U), dy(b.Start.U)), sub(dy(b.End.V), dy(b.Start.V))
	ou, ov := sub(dy(b.Start.U), dy(a.Start.U)), sub(dy(b.Start.V), dy(a.Start.V))
	den := cross(au, av, bu, bv)
	if den.Sign() == 0 {
		return cross(ou, ov, au, av).Sign() == 0
	}
	prev, errPrev := walkOf(a, nil)
	next, errNext := walkOf(b, nil)
	if errPrev != nil || errNext != nil {
		return false
	}
	u, v, bound := JunctionVertex(a, prev, b, next)
	reach := proofbound.WalkEndBoundAllow(bound)
	if proofbound.IsNonFinite(reach) || proofbound.IsNonFinite(u) || proofbound.IsNonFinite(v) {
		return false
	}
	// The crossing is a's start plus num/den of a's direction. Its offset from
	// the held point, times den, is compared with the reach times den.
	num := cross(ou, ov, bu, bv)
	eu := proofarith.DyAdd(proofarith.DyMul(sub(dy(a.Start.U), dy(u)), den), proofarith.DyMul(au, num))
	ev := proofarith.DyAdd(proofarith.DyMul(sub(dy(a.Start.V), dy(v)), den), proofarith.DyMul(av, num))
	far := proofarith.DyAdd(proofarith.DyMul(eu, eu), proofarith.DyMul(ev, ev))
	limit := proofarith.DyMul(dy(reach), den)
	return proofarith.DyCmp(far, proofarith.DyMul(limit, limit)) <= 0
}

// naturalEnd is the recorded point of s at t where t is one of its two ends.
func naturalEnd(s LineSeg, t float64) (Point2, bool) {
	switch t {
	case 0:
		return s.Start, true
	case 1:
		return s.End, true
	}
	return Point2{}, false
}
