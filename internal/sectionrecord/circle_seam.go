package sectionrecord

import "math"

// JoinCircleSeam is the one arc that two pieces of one circle make where a
// ends and b starts at the circle's parameter zero, stated as one range
// (agent-docs/prism-boolean-design.md §4.2, "One arc across parameter zero").
// The later piece, [lo, 1], and the earlier one, [0, hi], become [lo - 1, hi]
// where lo is at least 1/2 and [lo, 1 + hi] otherwise, so the arc's angles
// stay among those an ArcSeg reaches. The first shift is exact. shift is how
// far the second moved its end, zero for the first. ok is false for any other
// pair and for two pieces that make a whole circle.
func JoinCircleSeam(a, b CurveSegment) (joined CircleSeg, shift float64, ok bool) {
	ca, okA := a.(CircleSeg)
	cb, okB := b.(CircleSeg)
	if !okA || !okB || ca.Center != cb.Center || ca.Radius != cb.Radius || ca.CCW != cb.CCW {
		return CircleSeg{}, 0, false
	}
	lo, hi := ca.TStart, cb.TEnd
	at := ca.TEnd == 1 && cb.TStart == 0
	if !ca.CCW {
		lo, hi = cb.TEnd, ca.TStart
		at = ca.TEnd == 0 && cb.TStart == 1
	}
	if !at || !(0 < hi && hi < lo && lo < 1) {
		return CircleSeg{}, 0, false
	}
	if lo >= 0.5 {
		lo--
	} else {
		turned := 1 + hi
		shift = math.Abs(hi - (turned - 1))
		hi = turned
	}
	joined = ca
	joined.TStart, joined.TEnd = lo, hi
	if !ca.CCW {
		joined.TStart, joined.TEnd = hi, lo
	}
	return joined, shift, true
}

// CrossesSeam reports whether seg is an arc in the form JoinCircleSeam states.
func (seg CircleSeg) CrossesSeam() bool {
	lo, hi := min(seg.TStart, seg.TEnd), max(seg.TStart, seg.TEnd)
	return hi-lo < 1 && (lo >= -0.5 && lo < 0 && hi > 0 || lo > 0 && lo < 0.5 && hi > 1)
}

// JoinLoopSeams is loop with every pair JoinCircleSeam admits joined. last[i]
// is the index in loop of the last segment that segment i of the result holds,
// and shift[i] is JoinCircleSeam's for it. A pair across the loop's array end
// becomes the first segment.
func JoinLoopSeams(loop LoopRecord) (out LoopRecord, last []int, shift []float64) {
	segs := loop.Segments
	n := len(segs)
	start := 0
	if n > 1 {
		if joined, moved, ok := JoinCircleSeam(segs[n-1], segs[0]); ok {
			out.Segments, last, shift = append(out.Segments, joined), append(last, 0), append(shift, moved)
			start, n = 1, n-1
		}
	}
	for i := start; i < n; i++ {
		if i+1 < n {
			if joined, moved, ok := JoinCircleSeam(segs[i], segs[i+1]); ok {
				i++
				out.Segments, last, shift = append(out.Segments, joined), append(last, i), append(shift, moved)
				continue
			}
		}
		out.Segments, last, shift = append(out.Segments, segs[i]), append(last, i), append(shift, 0)
	}
	return out, last, shift
}
