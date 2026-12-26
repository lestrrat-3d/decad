package revolveplan

import (
	"github.com/lestrrat-3d/decad/internal/prismcells"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
	"github.com/lestrrat-3d/decad/internal/revolveproof"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// joinAxisPieces is p with each run of whole lines on its axis stated as one line, and for each segment of the result the
// segment of p it is or starts with. Two lines join only where both lie exactly on the recorded axis, one ends in the
// point the next one starts in and both run in one direction. A segment on the axis sweeps no face, so no name is lost.
// joined is false where p has nothing to join. It reads each segment once, for one budget step.
func joinAxisPieces(budget *proofbound.WorkBudget, p Payload) (_ Payload, owner []int, joined bool, _ error) {
	from := p.Profile.Outer.Segments
	segs := make([]sectionrecord.CurveSegment, 0, len(from))
	owner = make([]int, 0, len(from))
	for i, seg := range from {
		if err := budget.Step(); err != nil {
			return Payload{}, nil, false, err
		}
		if last := len(segs) - 1; last >= 0 {
			if both, ok := oneAxisLine(p.Ax, segs[last], seg); ok {
				segs[last], joined = both, true
				continue
			}
		}
		segs, owner = append(segs, seg), append(owner, i)
	}
	// The outline can start within a run.
	if last := len(segs) - 1; last > 0 {
		if both, ok := oneAxisLine(p.Ax, segs[last], segs[0]); ok {
			segs[last], joined = both, true
			segs, owner = segs[1:], owner[1:]
		}
	}
	p.Profile.Outer.Segments = segs
	return p, owner, joined, nil
}

// oneAxisLine is the line that a and then b walk along the axis, as joinAxisPieces joins them.
func oneAxisLine(ax revolveaxis.Frame, a, b sectionrecord.CurveSegment) (sectionrecord.LineSeg, bool) {
	from, meet, okA := wholeLine(a)
	start, to, okB := wholeLine(b)
	if !okA || !okB || meet != start || !onAxisLine(ax, from) || !onAxisLine(ax, meet) || !onAxisLine(ax, to) ||
		!revolveproof.RevolveForwardCollinear(from, meet, to) {
		return sectionrecord.LineSeg{}, false
	}
	return sectionrecord.LineSeg{Start: from, End: to, TEnd: 1}, true
}

// wholeLine is the two ends of seg in the order it is walked, for a whole line.
func wholeLine(seg sectionrecord.CurveSegment) (from, to sectionrecord.Point2, ok bool) {
	line, ok := seg.(sectionrecord.LineSeg)
	if !ok || !prismcells.WholeSegmentRange(line.TStart, line.TEnd) || line.TStart == line.TEnd {
		return from, to, false
	}
	if line.TStart == 1 {
		return line.End, line.Start, true
	}
	return line.Start, line.End, true
}

// onAxisLine proves q exactly on the recorded axis. Frame.IsAxis does not: it takes a line within SnapTol of it.
func onAxisLine(ax revolveaxis.Frame, q sectionrecord.Point2) bool {
	u, v := proofarith.FloatRat(q.U), proofarith.FloatRat(q.V)
	au, av, du, dv := proofarith.FloatRat(ax.AU), proofarith.FloatRat(ax.AV), proofarith.FloatRat(ax.DU), proofarith.FloatRat(ax.DV)
	if u == nil || v == nil || au == nil || av == nil || du == nil || dv == nil {
		return false
	}
	u.Sub(u, au).Mul(u, dv)
	v.Sub(v, av).Mul(v, du)
	return u.Cmp(v) == 0
}
