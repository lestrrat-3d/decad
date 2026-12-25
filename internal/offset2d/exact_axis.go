package offset2d

import (
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/units"
)

// ExactAxisOffset reports whether offset is exactly profile moved inward by t,
// with no rounding. It reads only profiles of whole lines along the axes, whole
// circles, and whole arcs whose ends lie on the axes through their centre, and
// answers false for any other. Each line must have moved by exactly t toward the
// material on its left, each circular segment must keep its centre and change its
// radius by exactly t, and each loop must stay closed. A shared end of two moved
// lines then lies on both carriers, so it is their exact miter.
func ExactAxisOffset(profile, offset momentinput.Profile, t float64) bool {
	if len(profile.Holes) != len(offset.Holes) || !exactAxisLoop(profile.Outer, offset.Outer, t) {
		return false
	}
	for i, hole := range profile.Holes {
		if !exactAxisLoop(hole, offset.Holes[i], t) {
			return false
		}
	}
	return true
}

func exactAxisLoop(from, to sectionrecord.LoopRecord, t float64) bool {
	n := len(from.Segments)
	if n == 0 || len(to.Segments) != n {
		return false
	}
	if n == 1 {
		return exactCircleOffset(from.Segments[0], to.Segments[0], t)
	}
	var starts, ends []sectionrecord.Point2
	for i, seg := range from.Segments {
		var start, end sectionrecord.Point2
		var ok bool
		switch a := seg.(type) {
		case sectionrecord.LineSeg:
			b, same := to.Segments[i].(sectionrecord.LineSeg)
			start, end, ok = b.Start, b.End, same && exactLineOffset(a, b, t)
		case sectionrecord.ArcSeg:
			b, same := to.Segments[i].(sectionrecord.ArcSeg)
			start, end, ok = b.Start, b.End, same && exactArcOffset(a, b, t)
			if b.TStart > b.TEnd {
				start, end = end, start
			}
		}
		if !ok {
			return false
		}
		starts, ends = append(starts, start), append(ends, end)
	}
	for i, end := range ends {
		if end != starts[(i+1)%n] {
			return false
		}
	}
	return true
}

// moved reports whether to is exactly from plus by.
func moved(from, to, by float64) bool { return proofbound.ExactSumRound(to, from, by) == 0 }

func exactLineOffset(a, b sectionrecord.LineSeg, t float64) bool {
	if a.TStart != 0 || a.TEnd != 1 || b.TStart != 0 || b.TEnd != 1 {
		return false
	}
	switch {
	case a.Start.V == a.End.V && a.Start.U != a.End.U:
		// The left of a line toward +U is +V.
		if a.End.U < a.Start.U {
			t = -t
		}
		return moved(a.Start.V, b.Start.V, t) && b.End.V == b.Start.V &&
			b.End.U != b.Start.U && (b.End.U > b.Start.U) == (a.End.U > a.Start.U)
	case a.Start.U == a.End.U && a.Start.V != a.End.V:
		// The left of a line toward +V is −U.
		if a.End.V > a.Start.V {
			t = -t
		}
		return moved(a.Start.U, b.Start.U, t) && b.End.U == b.Start.U &&
			b.End.V != b.Start.V && (b.End.V > b.Start.V) == (a.End.V > a.Start.V)
	}
	return false
}

// exactArcOffset reads an arc that runs counter-clockwise from Start to End, and
// is walked backward where TStart is 1. Walked forward its material lies on the
// centre's side, so the radius shrinks by t; walked backward it grows.
func exactArcOffset(a, b sectionrecord.ArcSeg, t float64) bool {
	if a.Center != b.Center || a.TStart != b.TStart || a.TEnd != b.TEnd {
		return false
	}
	switch {
	case a.TStart == 0 && a.TEnd == 1:
		t = -t
	case a.TStart != 1 || a.TEnd != 0:
		return false
	}
	return exactRadial(a.Center, a.Start, b.Start, t) && exactRadial(a.Center, a.End, b.End, t)
}

// exactRadial reports whether from lies on an axis through c and to is from moved
// by exactly t away from c, staying on its own side of c.
func exactRadial(c, from, to sectionrecord.Point2, t float64) bool {
	along := func(c, from, to float64) bool {
		if from < c {
			return moved(from, to, -t) && to < c
		}
		return from > c && moved(from, to, t) && to > c
	}
	switch {
	case from.V == c.V && to.V == c.V:
		return along(c.U, from.U, to.U)
	case from.U == c.U && to.U == c.U:
		return along(c.V, from.V, to.V)
	}
	return false
}

func exactCircleOffset(from, to sectionrecord.CurveSegment, t float64) bool {
	a, okA := from.(sectionrecord.CircleSeg)
	b, okB := to.(sectionrecord.CircleSeg)
	if !okA || !okB || a.Center != b.Center || a.CCW != b.CCW || a.TStart != b.TStart || a.TEnd != b.TEnd ||
		a.Radius.Unit() != units.Millimeter || b.Radius.Unit() != units.Millimeter {
		return false
	}
	ra, rb := a.Radius.Mag(), b.Radius.Mag()
	if a.CCW {
		t = -t
	}
	return rb > 0 && moved(ra, rb, t)
}
