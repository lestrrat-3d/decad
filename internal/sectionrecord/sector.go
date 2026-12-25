package sectionrecord

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/proof"
)

// Sector is the region between two circles about Center, from the ray First
// counter-clockwise to the ray Last. The rays are unit coordinate directions,
// so an outline whose corners are floats exactly is the sector exactly. Inner
// is 0 for a sector that reaches the center.
type Sector struct {
	Center, First, Last Point2
	Inner, Outer        float64
}

// Loop is the sector's outline: the outer arc, the line inwards, the inner arc
// back and the line outwards. A half turn that reaches the center has one line
// through it. ok=false where a corner is no float exactly.
func (s Sector) Loop() (LoopRecord, bool) {
	exact := true
	at := func(ray Point2, radius float64) Point2 {
		u, okU := exactOffset(s.Center.U, ray.U*radius)
		v, okV := exactOffset(s.Center.V, ray.V*radius)
		exact = exact && okU && okV
		return Point2{U: u, V: v}
	}
	line := func(from, to Point2) CurveSegment {
		return LineSeg{Start: from, End: to, TStart: 0, TEnd: 1}
	}
	a, b := at(s.First, s.Outer), at(s.Last, s.Outer)
	segs := []CurveSegment{ArcSeg{Center: s.Center, Start: a, End: b, TStart: 0, TEnd: 1}}
	switch {
	case s.Inner != 0:
		c, d := at(s.Last, s.Inner), at(s.First, s.Inner)
		segs = append(segs, line(b, c), ArcSeg{Center: s.Center, Start: d, End: c, TStart: 1, TEnd: 0}, line(d, a))
	case s.First.U == -s.Last.U && s.First.V == -s.Last.V:
		segs = append(segs, line(b, a))
	default:
		segs = append(segs, line(b, s.Center), line(s.Center, a))
	}
	return LoopRecord{Segments: segs}, exact
}

// SectorOf reads back a loop that Loop states. ok=false for any other loop.
func SectorOf(loop LoopRecord) (Sector, bool) {
	segs := loop.Segments
	if len(segs) < 2 {
		return Sector{}, false
	}
	arc, ok := segs[0].(ArcSeg)
	if !ok {
		return Sector{}, false
	}
	// The outline built from what these three points say must be the loop
	// itself, with every corner exact.
	s := Sector{Center: arc.Center}
	s.First, s.Outer = rayTo(arc.Center, arc.Start)
	s.Last, _ = rayTo(arc.Center, arc.End)
	if len(segs) == 4 {
		if back, ok := segs[2].(ArcSeg); ok {
			_, s.Inner = rayTo(arc.Center, back.Start)
		}
	}
	if !(s.Inner < s.Outer) || math.IsInf(s.Outer, 0) || s.First == s.Last {
		return Sector{}, false
	}
	want, exact := s.Loop()
	return s, exact && slices.Equal(want.Segments, segs)
}

// rayTo is the coordinate direction from center towards p, and p's distance
// along it.
func rayTo(center, p Point2) (Point2, float64) {
	du, dv := p.U-center.U, p.V-center.V
	if math.Abs(du) >= math.Abs(dv) {
		return Point2{U: math.Copysign(1, du)}, math.Abs(du)
	}
	return Point2{V: math.Copysign(1, dv)}, math.Abs(dv)
}

// exactOffset is at + by, and whether that float is the sum exactly.
func exactOffset(at, by float64) (float64, bool) {
	sum := at + by
	a, okA := proof.DyOf(at)
	b, okB := proof.DyOf(by)
	return sum, okA && okB && proof.DyRoundedFloatError(proof.DyAdd(a, b), sum) == 0
}
