package brepmodify

import (
	"slices"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// heldSegments lists the segments of the rewritten meridian that the blend's rounding did not move
// (revolveplan.Payload.BlendHeld). The rewrite emits one segment for each walk of rp's meridian, in order, with the
// connectors between them. A segment is listed where each segment of its walk was itself unmoved and the new one is
// that segment, or is a line whose two ends lie exactly on that segment's line.
func heldSegments(rp revolveplan.Payload, loops []survey2d.CornerLoop, profile momentinput.Profile,
	connectors []map[int]struct{}) []sectionrecord.CurveSegment {
	var held []sectionrecord.CurveSegment
	before := append([]sectionrecord.LoopRecord{rp.Profile.Outer}, rp.Profile.Holes...)
	for li, loop := range append([]sectionrecord.LoopRecord{profile.Outer}, profile.Holes...) {
		walk := 0
		for i, seg := range loop.Segments {
			if _, connector := connectors[li][i]; connector {
				continue
			}
			// A loop with no blend is copied as recorded, segment for segment.
			sources := []int{walk}
			if len(connectors[li]) != 0 {
				sources = loops[li].Walks[walk].Segs
			}
			walk++
			if !slices.ContainsFunc(sources, func(k int) bool {
				old := before[li].Segments[k]
				return rp.BlendDelta != 0 && !slices.ContainsFunc(rp.BlendHeld, func(h sectionrecord.CurveSegment) bool {
					return sameSegment(h, old)
				}) || !sameSegment(old, seg) && !onRecordedLine(old, seg)
			}) {
				held = append(held, seg)
			}
		}
	}
	return held
}

// sameSegment compares two lines, arcs or circles. Any other segment is not compared.
func sameSegment(a, b sectionrecord.CurveSegment) bool {
	switch a.(type) {
	case sectionrecord.LineSeg, sectionrecord.ArcSeg, sectionrecord.CircleSeg:
		return a == b
	}
	return false
}

// onRecordedLine reports that both are whole lines and that b's ends lie exactly on a's line.
func onRecordedLine(a, b sectionrecord.CurveSegment) bool {
	x, okA := a.(sectionrecord.LineSeg)
	y, okB := b.(sectionrecord.LineSeg)
	if !okA || !okB || x.TStart != 0 || x.TEnd != 1 || x.Start == x.End {
		return false
	}
	off := func(p sectionrecord.Point2) int {
		u, v := proof.FloatRat(x.Start.U), proof.FloatRat(x.Start.V)
		du, dv := proof.FloatRat(x.End.U), proof.FloatRat(x.End.V)
		pu, pv := proof.FloatRat(p.U), proof.FloatRat(p.V)
		du.Sub(du, u)
		dv.Sub(dv, v)
		pu.Sub(pu, u)
		pv.Sub(pv, v)
		return du.Mul(du, pv).Cmp(dv.Mul(dv, pu))
	}
	return off(y.Start) == 0 && off(y.End) == 0
}
