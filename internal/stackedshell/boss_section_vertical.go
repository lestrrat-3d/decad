package stackedshell

import (
	"cmp"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismshell"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

type bossSectionSpan struct{ lo, hi float64 }

// bossSectionEnds reports which ends of a rise stand on a flush wall.
type bossSectionEnds struct{ lo, hi bool }

type bossSectionRise struct {
	bossSectionSpan
	path []sectionrecord.CurveSegment // from the right foot to the left foot
}

func verticalBossSection(b *prismshell.BossShellBand, stock, cavity momentinput.Profile, axis int,
	level *big.Rat) ([]momentinput.Profile, float64, bool) {
	outside, _, ok := bossSectionSpans(stock, axis, level)
	if !ok || len(outside) == 0 {
		return nil, 0, false
	}
	inside, delta, ok := bossSectionSpans(cavity, axis, level)
	if !ok {
		return nil, 0, false
	}
	var outerRises, innerRises []bossSectionRise
	for _, site := range b.Rects {
		cross, run := bossSectionRect(site.Boss, axis)
		left := new(big.Rat).Sub(level, proofarith.FloatRat(cross.lo))
		right := new(big.Rat).Sub(proofarith.FloatRat(cross.hi), level)
		room := left
		if right.Cmp(room) < 0 {
			room = right
		}
		var ends bossSectionEnds
		rootRun, rootRoom := run, room
		if f := site.Flush; f != nil {
			// A flush side has no rounding: across the plane it leaves the void as wide as its wall, and along
			// the plane the rise runs straight up that wall.
			rootCross, along := bossSectionRect(f.Root, axis)
			loSide, hiSide, loEnd, hiEnd := sideULo, sideUHi, sideVLo, sideVHi
			if axis == 1 {
				loSide, hiSide, loEnd, hiEnd = sideVLo, sideVHi, sideULo, sideUHi
			}
			rootRun, ends = along, bossSectionEnds{!f.Selected[loEnd], !f.Selected[hiEnd]}
			from := new(big.Rat).Sub(level, proofarith.FloatRat(rootCross.lo))
			to := new(big.Rat).Sub(proofarith.FloatRat(rootCross.hi), level)
			wide := new(big.Rat).Add(proofarith.FloatRat(b.T), big.NewRat(1, 1))
			if !f.Selected[loSide] {
				if from.Sign() <= 0 {
					rootRoom = big.NewRat(0, 1)
				}
				left = wide
			}
			if !f.Selected[hiSide] {
				if to.Sign() <= 0 {
					rootRoom = big.NewRat(0, 1)
				}
				right = wide
			}
			if rootRoom.Sign() != 0 {
				rootRoom = left
				if right.Cmp(rootRoom) < 0 {
					rootRoom = right
				}
			}
		}
		if room.Sign() < 0 {
			continue
		}
		bottom := func(u float64) sectionrecord.Point2 { return sectionrecord.Point2{U: u, V: b.InterfaceZ} }
		top := func(u float64) sectionrecord.Point2 { return sectionrecord.Point2{U: u, V: b.TopZ} }
		outerRises = append(outerRises, bossSectionRise{run, []sectionrecord.CurveSegment{
			lineTo(bottom(run.hi), top(run.hi)), lineTo(top(run.hi), top(run.lo)), lineTo(top(run.lo), bottom(run.lo)),
		}})
		if rootRoom.Sign() <= 0 {
			continue
		}
		rise, charge, ok := bossRootSection(b, rootRun, ends, rootRoom)
		if !ok {
			return nil, 0, false
		}
		innerRises = append(innerRises, rise)
		delta = max(delta, charge)
	}
	sortRises := func(rises []bossSectionRise) {
		slices.SortFunc(rises, func(a, b bossSectionRise) int {
			switch {
			case a.lo > b.lo:
				return 1
			case a.lo < b.lo:
				return -1
			default:
				return 0
			}
		})
	}
	sortRises(outerRises)
	sortRises(innerRises)
	regions := make([]momentinput.Profile, 0, len(outside))
	matched := 0
	for _, span := range outside {
		out := bossSectionWalk(span, b.Z0, b.InterfaceZ, outerRises)
		var holes []sectionrecord.LoopRecord
		for _, inner := range inside {
			if inner.lo-span.lo > delta && span.hi-inner.hi > delta {
				holes = append(holes, bossSectionWalk(inner, b.CavityBottomZ, b.LowerZ, innerRises))
				matched++
			}
		}
		if b.Z0 == b.CavityBottomZ {
			for _, hole := range slices.Backward(holes) {
				out, ok = sideSectionOpenBottom(out, hole, b.Z0)
				if !ok {
					return nil, 0, false
				}
			}
			holes = nil
		}
		if b.CavityTopZ == b.TopZ {
			opened, ok := bossSectionOpenTop(out, holes, b.TopZ)
			if !ok {
				return nil, 0, false
			}
			regions = append(regions, opened...)
			continue
		}
		for i := range holes {
			holes[i] = reverseSectionLoop(holes[i])
		}
		regions = append(regions, momentinput.Profile{Outer: out, Holes: holes})
	}
	return regions, delta, matched == len(inside)
}

func bossSectionRect(r prismshell.BossRect, axis int) (cross, run bossSectionSpan) {
	u, v := bossSectionSpan{r.U0, r.U1}, bossSectionSpan{r.V0, r.V1}
	if axis == 0 {
		return u, v
	}
	return v, u
}

func sectionUV(p sectionrecord.Point2, axis int) (cross, run float64) {
	if axis == 0 {
		return p.U, p.V
	}
	return p.V, p.U
}

// bossSectionSpans cuts the plate profile by a line. Every curved edge of the
// inset is a quarter turn, so each selected arc has one intersection.
func bossSectionSpans(p momentinput.Profile, axis int, level *big.Rat) ([]bossSectionSpan, float64, bool) {
	type crossing struct{ u, delta float64 }
	var crossings []crossing
	for _, loop := range append([]sectionrecord.LoopRecord{p.Outer}, p.Holes...) {
		for _, seg := range loop.Segments {
			var start, end, center sectionrecord.Point2
			switch v := seg.(type) {
			case sectionrecord.LineSeg:
				start, end = v.Start, v.End
			case sectionrecord.ArcSeg:
				start, end, center = v.Start, v.End, v.Center
			default:
				return nil, 0, false
			}
			x, u := sectionUV(start, axis)
			y, v := sectionUV(end, axis)
			if x == y && level.Cmp(proofarith.FloatRat(x)) == 0 {
				return nil, 0, false
			}
			if level.Cmp(proofarith.FloatRat(min(x, y))) < 0 || level.Cmp(proofarith.FloatRat(max(x, y))) >= 0 {
				continue
			}
			if _, arc := seg.(sectionrecord.ArcSeg); !arc {
				crossings = append(crossings, crossing{u: u})
				continue
			}
			cx, cu := sectionUV(center, axis)
			radial := new(big.Rat).Sub(proofarith.FloatRat(u), proofarith.FloatRat(cu))
			if radial.Sign() == 0 {
				radial.Sub(proofarith.FloatRat(v), proofarith.FloatRat(cu))
			}
			d := new(big.Rat).Sub(level, proofarith.FloatRat(cx))
			r, ok := bossSectionSqrt(radial, d)
			if !ok {
				return nil, 0, false
			}
			offset := proofbound.PointInterval(proofarith.FloatRat(cu))
			if radial.Sign() < 0 {
				r = proofbound.IntervalSub(offset, r)
			} else {
				r = proofbound.IntervalAdd(offset, r)
			}
			held, _ := r.Lo.Float64()
			crossings = append(crossings, crossing{held, proofbound.IntervalFloatError(r, held)})
		}
	}
	if len(crossings)%2 != 0 {
		return nil, 0, false
	}
	slices.SortFunc(crossings, func(a, b crossing) int {
		return cmp.Compare(a.u, b.u)
	})
	var spans []bossSectionSpan
	delta := 0.0
	for i, x := range crossings {
		delta = max(delta, x.delta)
		if i > 0 && x.u-crossings[i-1].u <= proofbound.AbsSumUpper(x.delta, crossings[i-1].delta) {
			return nil, 0, false
		}
		if i%2 != 0 {
			spans = append(spans, bossSectionSpan{crossings[i-1].u, x.u})
		}
	}
	return spans, delta, true
}

func bossSectionSqrt(radius, setback *big.Rat) (proofbound.RatInterval, bool) {
	square := func(x *big.Rat) *big.Rat { return new(big.Rat).Mul(x, x) }
	return proofbound.IntervalSqrt(proofbound.PointInterval(new(big.Rat).Sub(square(radius), square(setback))))
}

// bossRootSection chords the two circular sides of the root at equal
// setback increments. For a radius t and increment h, the longest chord
// occurs at the end of the quarter circle and has squared length 2th.
// Its sagitta is at most h/2. The station allowance adds rounding.
func bossRootSection(b *prismshell.BossShellBand, run bossSectionSpan, ends bossSectionEnds,
	room *big.Rat) (bossSectionRise, float64, bool) {
	const stations = 32
	t := proofarith.FloatRat(b.T)
	extent := room
	if room.Cmp(t) > 0 {
		extent = t
	}
	var left, right []sectionrecord.Point2
	delta := 0.0
	for i := range stations + 1 {
		a := new(big.Rat).Mul(extent, big.NewRat(int64(i), stations))
		height, ok := bossSectionSqrt(t, a)
		if !ok {
			return bossSectionRise{}, 0, false
		}
		z := proofbound.IntervalSub(proofbound.PointInterval(proofarith.FloatRat(b.InterfaceZ)), height)
		zHeld, _ := z.Lo.Float64()
		l, r := proofarith.FloatRat(run.lo), proofarith.FloatRat(run.hi)
		if !ends.lo {
			l.Add(l, a)
		}
		if !ends.hi {
			r.Sub(r, a)
		}
		lHeld, _ := l.Float64()
		rHeld, _ := r.Float64()
		delta = max(delta, proofbound.AbsSumUpper(proofbound.IntervalFloatError(z, zHeld),
			max(proofarith.RationalFloatError(l, lHeld), proofarith.RationalFloatError(r, rHeld))))
		// A straight end on a wall needs its foot only.
		if !ends.lo || i == 0 {
			left = append(left, sectionrecord.Point2{U: lHeld, V: zHeld})
		}
		if !ends.hi || i == 0 {
			right = append(right, sectionrecord.Point2{U: rHeld, V: zHeld})
		}
	}
	lo, hi := run.lo+b.T, run.hi-b.T
	if ends.lo {
		lo = run.lo
	}
	if ends.hi {
		hi = run.hi
	}
	if room.Cmp(t) > 0 {
		left = append(left, sectionrecord.Point2{U: lo, V: b.CavityTopZ})
		right = append(right, sectionrecord.Point2{U: hi, V: b.CavityTopZ})
	} else {
		// The plane grazes the rounding: a wall's end reaches the height the rounded end reaches.
		top := right[len(right)-1].V
		if len(left) > 1 {
			top = left[len(left)-1].V
		}
		if ends.lo {
			left = append(left, sectionrecord.Point2{U: lo, V: top})
		}
		if ends.hi {
			top = right[len(right)-1].V
			if len(left) > 0 {
				top = left[len(left)-1].V
			}
			right = append(right, sectionrecord.Point2{U: hi, V: top})
		}
	}
	slices.Reverse(left)
	points := append(right, left...)
	var path []sectionrecord.CurveSegment
	for i, p := range points[:len(points)-1] {
		if p != points[i+1] {
			path = append(path, lineTo(p, points[i+1]))
		}
	}
	return bossSectionRise{run, path}, proofbound.AbsSumUpper(delta, proofbound.ProductUpper(b.T, 1.0/(2*stations))), true
}

func bossSectionWalk(span bossSectionSpan, bottom, top float64, rises []bossSectionRise) sectionrecord.LoopRecord {
	lo := sectionrecord.Point2{U: span.lo, V: bottom}
	hi := sectionrecord.Point2{U: span.hi, V: bottom}
	at := sectionrecord.Point2{U: span.hi, V: top}
	loop := sectionrecord.LoopRecord{Segments: []sectionrecord.CurveSegment{lineTo(lo, hi), lineTo(hi, at)}}
	for _, rise := range slices.Backward(rises) {
		// A rise on a flush side stands on the span's own end.
		if rise.lo < span.lo || rise.hi > span.hi || rise.lo >= span.hi || rise.hi <= span.lo {
			continue
		}
		next := sectionrecord.Point2{U: rise.hi, V: top}
		if next != at {
			loop.Segments = append(loop.Segments, lineTo(at, next))
		}
		loop.Segments = append(loop.Segments, rise.path...)
		at.U = rise.lo
	}
	end := sectionrecord.Point2{U: span.lo, V: top}
	if at != end {
		loop.Segments = append(loop.Segments, lineTo(at, end))
	}
	loop.Segments = append(loop.Segments, lineTo(end, lo))
	return loop
}
