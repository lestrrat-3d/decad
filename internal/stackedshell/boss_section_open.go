package stackedshell

import (
	"cmp"
	"slices"

	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// bossSectionOpenTop cancels the coincident boundary at each open rim and
// walks the remaining directed edges. Two rims sharing a cavity, or one cavity
// with two rims on one edge, can split the section into several outer loops.
// The outline holds lines only; a cavity may hold arcs below its rim.
func bossSectionOpenTop(out sectionrecord.LoopRecord, cavities []sectionrecord.LoopRecord,
	top float64) ([]momentinput.Profile, bool) {
	type step struct {
		segment sectionrecord.CurveSegment
		to      sectionrecord.Point2
	}
	next := make(map[sectionrecord.Point2]step)
	line := func(from, to sectionrecord.Point2) {
		next[from] = step{lineTo(from, to), to}
	}
	openings := make(map[int][]sectionrecord.LineSeg)
	var holes []sectionrecord.LoopRecord
	for _, cavity := range cavities {
		opened := false
		for _, segment := range cavity.Segments {
			rim, ok := sectionWalkLine(segment)
			if !ok || rim.Start.V != top || rim.End.V != top {
				continue
			}
			i := slices.IndexFunc(out.Segments, func(edge sectionrecord.CurveSegment) bool {
				outer, ok := sectionWalkLine(edge)
				return ok && outer.Start.V == top && outer.End.V == top &&
					outer.Start.U > rim.Start.U && rim.Start.U > rim.End.U && rim.End.U > outer.End.U
			})
			if i < 0 {
				return nil, false
			}
			openings[i], opened = append(openings[i], rim), true
		}
		if !opened {
			holes = append(holes, reverseSectionLoop(cavity))
			continue
		}
		for _, segment := range cavity.Segments {
			from, to, ok := sectionWalkEnds(segment)
			if !ok {
				return nil, false
			}
			if from.V != top || to.V != top {
				next[to] = step{brepgeom.ReverseSegment(segment), from}
			}
		}
	}
	var starts []sectionrecord.Point2
	for i, segment := range out.Segments {
		edge, ok := sectionWalkLine(segment)
		if !ok {
			return nil, false
		}
		// The outline walks its top from high u to low u.
		slices.SortFunc(openings[i], func(a, b sectionrecord.LineSeg) int { return cmp.Compare(b.Start.U, a.Start.U) })
		at := edge.Start
		for _, rim := range openings[i] {
			starts = append(starts, at)
			line(at, rim.Start)
			at = rim.End
		}
		starts = append(starts, at)
		line(at, edge.End)
	}
	var regions []momentinput.Profile
	for _, start := range starts {
		if _, ok := next[start]; !ok {
			continue
		}
		var loop sectionrecord.LoopRecord
		for at := start; ; {
			s, ok := next[at]
			if !ok {
				return nil, false
			}
			delete(next, at)
			loop.Segments = append(loop.Segments, s.segment)
			at = s.to
			if at == start {
				break
			}
		}
		regions = append(regions, momentinput.Profile{Outer: loop})
	}
	if len(next) != 0 || len(regions) == 0 {
		return nil, false
	}
	// Distinct cavity intervals along the plate belong to one connected
	// region at floor level, even when the boss tops split the profile above.
	regions[0].Holes = holes
	return regions, true
}

func sectionWalkLine(segment sectionrecord.CurveSegment) (sectionrecord.LineSeg, bool) {
	line, ok := segment.(sectionrecord.LineSeg)
	if ok && line.TStart > line.TEnd {
		line.Start, line.End = line.End, line.Start
	}
	return line, ok
}

// sectionWalkEnds is where a line or arc segment's walk starts and ends.
func sectionWalkEnds(segment sectionrecord.CurveSegment) (from, to sectionrecord.Point2, ok bool) {
	switch s := segment.(type) {
	case sectionrecord.LineSeg:
		line, _ := sectionWalkLine(s)
		return line.Start, line.End, true
	case sectionrecord.ArcSeg:
		if s.TStart > s.TEnd {
			return s.End, s.Start, true
		}
		return s.Start, s.End, true
	default:
		return from, to, false
	}
}
