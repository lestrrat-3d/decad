package revolveplan

import (
	"slices"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// cutAtTangentCorners cuts each whole arc of p's outer loop in two at a corner of other's where a line of other ends on
// the arc and is tangent to it there: the rim of a bar at the widest circle of a ball of its own radius. Sketch gives no
// valid cell beside such a corner inside an arc, and does where two arcs end at it
// (agent-docs/prism-boolean-design.md Part G §3 "A corner tangent to an arc"). The corner must be exactly as far from
// the arc's centre as both its ends and the line exactly square to the radius, so both parts keep the arc's circle.
// owner names, for each segment of the result, the segment of p it is or was cut from.
func cutAtTangentCorners(budget *proofbound.WorkBudget, p, other momentinput.Profile) (momentinput.Profile, []int, error) {
	segs := slices.Clone(p.Outer.Segments)
	owner := make([]int, len(segs))
	for i := range owner {
		owner[i] = i
	}
	for i := 0; i < len(segs); i++ {
		arc, ok := segs[i].(sectionrecord.ArcSeg)
		if !ok || !prismcells.WholeSegmentRange(arc.TStart, arc.TEnd) {
			continue
		}
		for _, seg := range other.Outer.Segments {
			if err := budget.Step(); err != nil {
				return momentinput.Profile{}, nil, err
			}
			line, ok := seg.(sectionrecord.LineSeg)
			if !ok || !prismcells.WholeSegmentRange(line.TStart, line.TEnd) {
				continue
			}
			at, ok := prismcells.TangentCorner(arc, line)
			if !ok {
				continue
			}
			first, second := arc, arc
			first.End, second.Start = at, at
			if arc.TStart > arc.TEnd {
				first, second = second, first
			}
			segs = slices.Replace(segs, i, i+1, sectionrecord.CurveSegment(first), sectionrecord.CurveSegment(second))
			owner = slices.Insert(owner, i, owner[i])
			// The first part is read again: another corner may lie on it. The second is read in its turn.
			i--
			break
		}
	}
	p.Outer.Segments = segs
	return p, owner, nil
}

// joinCutArcs joins neighbouring arcs of loop that cutAtTangentCorners cut from one segment, so that the result has one
// face there. sources and from, the segment that each segment of loop comes from, run beside the segments. The joined
// face keeps the names of both parts: the other operand can share a wall with only one of them.
func joinCutArcs(budget *proofbound.WorkBudget, loop sectionrecord.LoopRecord, sources [][]provenance.Ref,
	from []prismcells.Origin) (sectionrecord.LoopRecord, [][]provenance.Ref, error) {
	if len(loop.Segments) != len(from) || len(sources) != len(from) {
		return loop, sources, nil
	}
	segs, names := slices.Clone(loop.Segments), slices.Clone(sources)
	for i := 0; i < len(segs) && len(segs) > 1; {
		next := (i + 1) % len(segs)
		joined, ok := joinArcs(segs[i], segs[next])
		if !ok || from[i].IsB != from[next].IsB || from[i].Region != from[next].Region ||
			from[i].Hole != from[next].Hole || from[i].Segment != from[next].Segment {
			i++
			continue
		}
		refs, err := unionSources(budget, names, i, next)
		if err != nil {
			return sectionrecord.LoopRecord{}, nil, err
		}
		segs[i], names[i] = joined, refs
		segs, from, names = slices.Delete(segs, next, next+1), slices.Delete(from, next, next+1), slices.Delete(names, next, next+1)
		if next < i {
			i--
		}
	}
	loop.Segments = segs
	return loop, names, nil
}

// joinArcs is the one arc that a and then b, walked in this order, make up, where they are whole and meet on one circle.
func joinArcs(a, b sectionrecord.CurveSegment) (sectionrecord.CurveSegment, bool) {
	first, okA := a.(sectionrecord.ArcSeg)
	second, okB := b.(sectionrecord.ArcSeg)
	if !okA || !okB || first.Center != second.Center || first.TStart != second.TStart || first.TEnd != second.TEnd ||
		!prismcells.WholeSegmentRange(first.TStart, first.TEnd) {
		return nil, false
	}
	if first.TStart > first.TEnd {
		first, second = second, first
	}
	if first.End != second.Start || first.Start == second.End {
		return nil, false
	}
	first.End = second.End
	return first, true
}
