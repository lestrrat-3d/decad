package stackedshell

import (
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// bossSectionOpenTop cancels the coincident boundary at each open rim and
// walks the remaining directed edges. Two rims sharing a cavity can split
// the section into several outer loops.
func bossSectionOpenTop(out sectionrecord.LoopRecord, cavities []sectionrecord.LoopRecord,
	top float64) ([]momentinput.Profile, bool) {
	next := make(map[sectionrecord.Point2]sectionrecord.Point2)
	openings := make(map[int]sectionrecord.LineSeg)
	var holes []sectionrecord.LoopRecord
	for _, cavity := range cavities {
		opened := false
		for _, segment := range cavity.Segments {
			line, ok := sectionWalkLine(segment)
			if !ok {
				return nil, false
			}
			if line.Start.V == top && line.End.V == top {
				found := false
				for i, edge := range out.Segments {
					rim, ok := sectionWalkLine(edge)
					if ok && rim.Start.V == top && rim.End.V == top &&
						rim.Start.U > line.Start.U && line.Start.U > line.End.U && line.End.U > rim.End.U {
						if _, exists := openings[i]; exists {
							return nil, false
						}
						openings[i], found, opened = line, true, true
						break
					}
				}
				if !found {
					return nil, false
				}
			}
		}
		if !opened {
			holes = append(holes, reverseSectionLoop(cavity))
			continue
		}
		for _, segment := range cavity.Segments {
			line, ok := sectionWalkLine(segment)
			if !ok {
				return nil, false
			}
			if line.Start.V != top || line.End.V != top {
				next[line.End] = line.Start
			}
		}
	}
	var starts []sectionrecord.Point2
	for i, segment := range out.Segments {
		line, ok := sectionWalkLine(segment)
		if !ok {
			return nil, false
		}
		starts = append(starts, line.Start)
		if opening, ok := openings[i]; ok {
			next[line.Start], next[opening.End] = opening.Start, line.End
		} else {
			next[line.Start] = line.End
		}
	}
	var regions []momentinput.Profile
	for _, start := range starts {
		if _, ok := next[start]; !ok {
			continue
		}
		var loop sectionrecord.LoopRecord
		for at := start; ; {
			end, ok := next[at]
			if !ok {
				return nil, false
			}
			delete(next, at)
			loop.Segments = append(loop.Segments, lineTo(at, end))
			at = end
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
