package prismcells

import "github.com/lestrrat-3d/decad/internal/momentinput"

// ScaleSourceProfile reports whether every segment is a line, an arc or a circle, and whether one is curved. trimmed
// admits a trimmed segment, such as the rest of a circle a chord cuts: the caller's section displacement bounds its cut ends. Without that, only complete edges pass.
func ScaleSourceProfile(profile momentinput.Profile, trimmed bool) (curved, eligible bool) {
	loops := append([]LoopRecord{profile.Outer}, profile.Holes...)
	for _, loop := range loops {
		if len(loop.Segments) == 0 {
			return false, false
		}
		for _, segment := range loop.Segments {
			var start, end float64
			switch s := segment.(type) {
			case LineSeg:
				start, end = s.TStart, s.TEnd
			case CircleSeg:
				if len(loop.Segments) != 1 && !trimmed {
					return false, false
				}
				start, end, curved = s.TStart, s.TEnd, true
			case ArcSeg:
				start, end, curved = s.TStart, s.TEnd, true
			default:
				return false, false
			}
			if !trimmed && !((start == 0 && end == 1) || (start == 1 && end == 0)) {
				return false, false
			}
		}
	}
	return curved, true
}
