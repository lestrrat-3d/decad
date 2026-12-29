package stackedshell

import (
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismshell"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
)

// SectionAt reads a side-pocket shell on a cardinal plane. The section of
// the grown cut has radius sqrt(t² − d²), where d is the distance from the
// plane to the cut interval normal to the plane. Delta bounds the radial
// displacement used to make every arc endpoint exactly representable.
func SectionAt(bp breprecord.Payload, plane r3.Frame) (profiles []momentinput.Profile, delta float64, ok bool) {
	s := bp.SidePocket
	b := bp.BossShell
	var frame r3.Frame
	switch {
	case s != nil:
		frame = s.Frame
	case b != nil && len(b.Rects) != 0:
		frame = b.Frame
	default:
		return nil, 0, false
	}
	origin := proofarith.DvTransform(bp.Xform, proofarith.DyVec(frame.Origin()))
	displacement := proofarith.DvSub(proofarith.DyVec(plane.Origin()), origin)
	var axisOf [3]int
	var signs [3]float64
	var offset [3]proofarith.Dyadic
	for i, a := range [3]r3.Vec{frame.U(), frame.V(), frame.N()} {
		placed := proofarith.DvSub(proofarith.DvTransform(bp.Xform, proofarith.DvAdd(proofarith.DyVec(frame.Origin()),
			proofarith.DyVec(a))), origin)
		found := false
		for j, dir := range [3]r3.Vec{plane.U(), plane.V(), plane.N()} {
			for _, sign := range [...]float64{1, -1} {
				if proofarith.DvEqual(placed, proofarith.DyVec(dir.Scale(sign))) {
					axisOf[j], signs[j] = i, sign
					offset[i] = proofarith.DvDot(displacement, placed)
					if proofarith.DyCmp(proofarith.DvDot(placed, placed), proofarith.DyOfFinite(1)) != 0 {
						return nil, 0, false
					}
					found = true
				}
			}
		}
		if !found {
			return nil, 0, false
		}
	}
	axis := axisOf[2]
	base := [3]int{0, 1, 2}
	if axis < 2 {
		base = [3]int{1 - axis, 2, axis}
	}
	level := offset[axis].Rat()
	if s == nil {
		profiles, delta, ok = bossSectionAt(b, axis, level)
	} else if axis == 2 {
		var profile momentinput.Profile
		profile, delta, ok = horizontalSideSection(s, level)
		profiles = []momentinput.Profile{profile}
	} else {
		profiles, delta, ok = verticalSideSection(s, axis, level)
	}
	if !ok {
		return nil, 0, false
	}
	place := brepgeom.Embed{Sign: signs}
	for i, a := range axisOf {
		place.Axis[i] = slices.Index(base[:], a)
	}
	identity := brepgeom.Embed{Axis: [3]int{0, 1, 2}, Sign: [3]float64{1, 1, 1}}
	mapping := brepgeom.NewPrismMap(identity, place)
	for i := range profiles {
		// Exact coordinate shifts and signed axes preserve the slice bound.
		if !shiftSideSection(&profiles[i], offset[base[0]], offset[base[1]]) {
			return nil, 0, false
		}
		profiles[i], ok = mapping.Region(profiles[i])
		if !ok {
			return nil, 0, false
		}
	}
	return profiles, delta, true
}

func verticalSideSection(s *breprecord.SidePocketSection, axis int,
	level *big.Rat) (profiles []momentinput.Profile, delta float64, ok bool) {
	bounds := func(r prismshell.BossRect, axis int) (float64, float64) {
		if axis == 0 {
			return r.U0, r.U1
		}
		return r.V0, r.V1
	}
	inside := func(r prismshell.BossRect) bool {
		lo, hi := bounds(r, axis)
		return level.Cmp(proofarith.FloatRat(lo)) > 0 && level.Cmp(proofarith.FloatRat(hi)) < 0
	}
	if !inside(s.Outer) {
		return nil, 0, false
	}
	outerLo, outerHi := bounds(s.Outer, 1-axis)
	outer := prismshell.BossRect{U0: outerLo, U1: outerHi, V0: s.Base, V1: s.Top}
	cutLo, cutHi := bounds(s.Cut, 1-axis)
	cut := breprecord.SidePocketSection{Cut: prismshell.BossRect{U0: cutLo, U1: cutHi, V0: s.Floor, V1: s.Top}}
	cut.Open[sideULo] = cutLo == outerLo
	cut.Open[sideUHi] = cutHi == outerHi
	cut.Open[sideVHi] = true
	cut.First, cut.Sides, _ = openRun(cut.Open)
	profile := outer.Profile()
	if inside(s.Cut) {
		profile.Outer = sideSectionOutline(&cut, outer, 0)
	}
	inner := s.Inner
	if !inside(inner) {
		return []momentinput.Profile{profile}, 0, true
	}
	innerLo, innerHi := bounds(inner, 1-axis)
	box := prismshell.BossRect{U0: innerLo, U1: innerHi, V0: s.CavityBottom, V1: s.CavityTop}
	cavity := box.Profile().Outer
	lo, hi := bounds(s.Cut, axis)
	distance := new(big.Rat)
	if level.Cmp(proofarith.FloatRat(lo)) < 0 {
		distance.Sub(proofarith.FloatRat(lo), level)
	} else if level.Cmp(proofarith.FloatRat(hi)) > 0 {
		distance.Sub(level, proofarith.FloatRat(hi))
	}
	if distance.Cmp(proofarith.FloatRat(s.Thickness)) <= 0 {
		radius := s.Thickness
		if distance.Sign() != 0 {
			radius, delta, ok = sideSectionRadius(outer, cut.Cut, s.Thickness, distance)
			if !ok {
				return nil, 0, false
			}
		} else if !prismshell.BossRectArithmeticExact(cut.Cut, radius) {
			return nil, 0, false
		}
		cavity = sideSectionOutline(&cut, box, radius)
	}
	if s.CavityTop == s.Top {
		// A plane within t of the cut but clear of it also leaves the material
		// under the cut's wall as a region of its own.
		profiles, ok = bossSectionOpenTop(profile.Outer, []sectionrecord.LoopRecord{cavity}, s.Top)
		return profiles, delta, ok
	}
	if s.CavityBottom == s.Base {
		profile.Outer, ok = sideSectionOpenBottom(profile.Outer, cavity, s.Base)
		return []momentinput.Profile{profile}, delta, ok
	}
	return []momentinput.Profile{cutCavity(profile, cavity)}, delta, true
}

func reverseSectionLoop(cavity sectionrecord.LoopRecord) sectionrecord.LoopRecord {
	hole := make([]sectionrecord.CurveSegment, 0, len(cavity.Segments))
	for _, segment := range slices.Backward(cavity.Segments) {
		hole = append(hole, brepgeom.ReverseSegment(segment))
	}
	return sectionrecord.LoopRecord{Segments: hole}
}

// sideSectionOpenBottom connects the cavity and outside walks at their
// respective bottom edges, leaving one material outline.
func sideSectionOpenBottom(outer, cavity sectionrecord.LoopRecord, bottom float64) (sectionrecord.LoopRecord, bool) {
	bottomLine := func(seg sectionrecord.CurveSegment) bool {
		line, ok := seg.(sectionrecord.LineSeg)
		return ok && line.Start.V == bottom && line.End.V == bottom &&
			line.TStart == 0 && line.TEnd == 1 && line.Start.U < line.End.U
	}
	i, j := slices.IndexFunc(outer.Segments, bottomLine), slices.IndexFunc(cavity.Segments, bottomLine)
	if i < 0 || j < 0 {
		return outer, false
	}
	a, okA := outer.Segments[i].(sectionrecord.LineSeg)
	b, okB := cavity.Segments[j].(sectionrecord.LineSeg)
	if !okA || !okB {
		return outer, false
	}
	walk := append(slices.Clone(outer.Segments[:i]), lineTo(a.Start, b.Start))
	n := len(cavity.Segments)
	for k := 1; k < n; k++ {
		walk = append(walk, brepgeom.ReverseSegment(cavity.Segments[(j+n-k)%n]))
	}
	walk = append(walk, lineTo(b.End, a.End))
	return sectionrecord.LoopRecord{Segments: append(walk, outer.Segments[i+1:]...)}, true
}

func shiftSideSection(profile *momentinput.Profile, u, v proofarith.Dyadic) bool {
	exact := true
	shift := func(p sectionrecord.Point2) sectionrecord.Point2 {
		x, xOK := proofarith.DySubScalar(proofarith.DyOfFinite(p.U), u).Float64()
		y, yOK := proofarith.DySubScalar(proofarith.DyOfFinite(p.V), v).Float64()
		exact = exact && xOK && yOK
		return sectionrecord.Point2{U: x, V: y}
	}
	shiftLoop := func(loop sectionrecord.LoopRecord) sectionrecord.LoopRecord {
		loop = sectionrecord.CloneLoopRecord(loop)
		for i, segment := range loop.Segments {
			switch seg := segment.(type) {
			case sectionrecord.LineSeg:
				seg.Start, seg.End = shift(seg.Start), shift(seg.End)
				loop.Segments[i] = seg
			case sectionrecord.ArcSeg:
				seg.Start, seg.End, seg.Center = shift(seg.Start), shift(seg.End), shift(seg.Center)
				loop.Segments[i] = seg
			}
		}
		return loop
	}
	profile.Outer = shiftLoop(profile.Outer)
	profile.Holes = slices.Clone(profile.Holes)
	for i, hole := range profile.Holes {
		profile.Holes[i] = shiftLoop(hole)
	}
	return exact
}

func horizontalSideSection(s *breprecord.SidePocketSection, z *big.Rat) (profile momentinput.Profile, delta float64, ok bool) {
	if z.Cmp(proofarith.FloatRat(s.Base)) <= 0 || z.Cmp(proofarith.FloatRat(s.Top)) >= 0 {
		return profile, 0, false
	}
	floor := proofarith.FloatRat(s.Floor)
	profile = s.Outer.Profile()
	if z.Cmp(floor) > 0 {
		profile.Outer = sideSectionOutline(s, s.Outer, 0)
	}
	if z.Cmp(proofarith.FloatRat(s.CavityBottom)) <= 0 || z.Cmp(proofarith.FloatRat(s.CavityTop)) >= 0 {
		return profile, 0, true
	}
	inner := s.Inner
	cavity := inner.Profile().Outer
	if z.Cmp(proofarith.FloatRat(s.Floor-s.Thickness)) >= 0 {
		radius := s.Thickness
		if z.Cmp(floor) < 0 {
			radius, delta, ok = sideSectionRadius(s.Outer, s.Cut, s.Thickness, new(big.Rat).Sub(floor, z))
			if !ok {
				return profile, 0, false
			}
		}
		cavity = sideSectionOutline(s, inner, radius)
	}
	return cutCavity(profile, cavity), delta, true
}

func sideSectionOutline(s *breprecord.SidePocketSection, box prismshell.BossRect, radius float64) sectionrecord.LoopRecord {
	cut := s.Cut.Inset(-radius)
	if s.Open[sideULo] {
		cut.U0 = box.U0
	}
	if s.Open[sideUHi] {
		cut.U1 = box.U1
	}
	if s.Open[sideVLo] {
		cut.V0 = box.V0
	}
	if s.Open[sideVHi] {
		cut.V1 = box.V1
	}
	corners := rectCorners(cut)
	return besideCut(box, cutChain(cut, s.First, s.Sides, radius),
		corners[s.First], corners[(s.First+s.Sides)%4], s.First, s.Sides)
}

func sideSectionRadius(outer, cut prismshell.BossRect, thickness float64, distance *big.Rat) (radius, delta float64, ok bool) {
	point := func(q *big.Rat) proofbound.RatInterval { return proofbound.PointInterval(q) }
	t := point(proofarith.FloatRat(thickness))
	h := point(distance)
	want, ok := proofbound.IntervalSqrt(proofbound.IntervalSub(proofbound.IntervalSquare(t), proofbound.IntervalSquare(h)))
	if !ok {
		return 0, 0, false
	}
	// Use one radius on the coordinate lattice of the largest endpoint.
	// Shifting a center must stay exact on both axes for a whole Sketch arc.
	scale := proofbound.AbsSumUpper(thickness, max(math.Abs(outer.U0), math.Abs(outer.U1),
		math.Abs(outer.V0), math.Abs(outer.V1)))
	step := math.Nextafter(scale, math.Inf(1)) - scale
	lower, _ := want.Lo.Float64()
	radius = math.Floor(lower/step) * step
	if !(radius >= 0 && radius <= thickness) || !prismshell.BossRectArithmeticExact(cut, radius) {
		return 0, 0, false
	}
	return radius, proofbound.IntervalFloatError(want, radius), true
}
