package prismcells

import (
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// RegionsWithinSegmentCap counts the densified segments over every region a
// private scene will hold, and reports whether the count stays within limit.
// A prism group's lumps are separate regions. RegionsWithinWorkCap is this
// count under MaxArrangementSegments.
func RegionsWithinSegmentCap(budget *proofbound.WorkBudget, limit int, profiles ...momentinput.Profile) (int, bool, error) {
	segments := 0
	for _, profile := range profiles {
		for _, loop := range append([]momentinput.LoopRecord{profile.Outer}, profile.Holes...) {
			for _, seg := range loop.Segments {
				if err := budget.Step(); err != nil {
					return segments, false, err
				}
				n, ok := arrangedSegments(seg)
				if !ok {
					return segments, false, nil // G4 already excluded this case.
				}
				segments += n
				if segments > limit {
					return segments, false, nil
				}
			}
		}
	}
	return segments, true, nil
}

// ProfileSegments is profile's part of RegionsWithinSegmentCap's count. It stops
// at the first segment past limit and allocates nothing. ok is false where it
// meets another curve than a line, a circle or an arc.
func ProfileSegments(profile *momentinput.Profile, limit int) (segments int, ok bool) {
	for i := -1; i < len(profile.Holes); i++ {
		loop := profile.Outer
		if i >= 0 {
			loop = profile.Holes[i]
		}
		for _, seg := range loop.Segments {
			n, ok := arrangedSegments(seg)
			if !ok {
				return segments, false
			}
			if segments += n; segments > limit {
				return segments, true
			}
		}
	}
	return segments, true
}

func arrangedSegments(seg momentinput.CurveSegment) (int, bool) {
	switch seg.(type) {
	case momentinput.LineSeg:
		return 1, true
	case momentinput.CircleSeg, momentinput.ArcSeg:
		return CircularSegmentCount(seg), true
	default:
		return 0, false
	}
}
