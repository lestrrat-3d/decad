// Package diskrect reads a disk against an axis-aligned rectangle in one plane:
// the gap between them, and the area they share, each as a proven enclosure.
// The disk's centre is itself an enclosure, carried through planar turns from
// a joint chain (agent-docs/linkage-check-design.md §5.10).
//
// Every bound is outward-rounded float interval arithmetic
// (internal/intervaljet). The one transcendental, the angle of a circular
// sector, is internal/proofbound's certified arctangent. No branch decides a
// tangency: a comparison an enclosure leaves open widens the answer instead.
package diskrect

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

type interval = intervaljet.Interval

// Point is an enclosed point of the plane.
type Point [2]interval

// Rect is an axis-aligned rectangle: per axis, the enclosures of its low and
// high side.
type Rect struct{ Lo, Hi Point }

// Turn is one planar rotation about Pivot by an angle whose sine and cosine
// are enclosed.
type Turn struct {
	Pivot    Point
	Sin, Cos interval
}

// Apply is Pivot + R·(p − Pivot).
func (t Turn) Apply(p Point) Point {
	x, y := p[0].Sub(t.Pivot[0]), p[1].Sub(t.Pivot[1])
	return Point{
		t.Pivot[0].Add(t.Cos.Mul(x).Sub(t.Sin.Mul(y))),
		t.Pivot[1].Add(t.Sin.Mul(x).Add(t.Cos.Mul(y))),
	}
}

// OfRat is the float enclosure of a rational interval.
func OfRat(lo, hi *big.Rat) interval {
	return interval{Lo: proofbound.RatFloatDown(lo), Hi: proofbound.RatFloatUp(hi)}
}

// Gap encloses the distance between two right prisms on one axis, one over
// the disk and one over the rectangle, whose axial intervals lie axial apart;
// axial is the zero interval when they meet or overlap. ok is false when the
// enclosure holds zero, since the two solids may then touch or overlap, and
// when the plane distance has no finite enclosure: axial alone is not the gap.
func Gap(centre Point, radius float64, rect Rect, axial interval) (interval, bool) {
	distance, ok := centreDistance(centre, rect)
	planar := distance.Sub(intervaljet.Point(radius))
	if !ok || !planar.FiniteOrdered() || !axial.FiniteOrdered() {
		return interval{}, false
	}
	gap := interval{Lo: math.Max(planar.Lo, 0), Hi: math.Max(planar.Hi, 0)}
	switch {
	case axial.Hi <= 0:
	case gap.Hi == 0:
		gap = axial
	default:
		if gap, ok = gap.Sq().Add(axial.Sq()).Sqrt(); !ok {
			return interval{}, false
		}
	}
	return gap, gap.FiniteOrdered() && gap.Lo > 0
}

// centreDistance encloses the distance from the disk's centre to the closed
// rectangle: zero inside it. ok is false when no finite enclosure forms.
func centreDistance(centre Point, rect Rect) (interval, bool) {
	var off Point
	for k := range off {
		below, above := rect.Lo[k].Sub(centre[k]), centre[k].Sub(rect.Hi[k])
		if !below.FiniteOrdered() || !above.FiniteOrdered() {
			return interval{}, false
		}
		off[k] = interval{Lo: max(0, below.Lo, above.Lo), Hi: max(0, below.Hi, above.Hi)}
	}
	switch {
	case off[0].Hi == 0:
		return off[1], true
	case off[1].Hi == 0:
		return off[0], true
	}
	d, ok := off[0].Sq().Add(off[1].Sq()).Sqrt()
	return d, ok && d.FiniteOrdered()
}

// Area encloses the area the disk shares with the rectangle. ok is false when
// no finite enclosure forms or an uncertain side leaves the rectangle's sides
// out of order.
//
// The area is evaluated for four sides held at floats about the centre, and
// what that moves is charged: along the straight path between two positions
// of its sides, the area changes at the length of the chord on the moving
// side, at most the diameter and at most the rectangle's extent along it. The
// charge covers the centre's enclosure and the rounding of each difference.
func Area(centre Point, radius float64, rect Rect) (interval, bool) {
	// A finite squared diameter keeps every product of the section finite, so
	// each of its roots exists.
	diameter := 2 * radius
	if !(radius > 0) || !intervaljet.Point(diameter).Sq().FiniteOrdered() {
		return interval{}, false
	}
	var lo, hi, shift, extent [2]float64
	for k := range lo {
		low, high := rect.Lo[k].Sub(centre[k]), rect.Hi[k].Sub(centre[k])
		if !low.FiniteOrdered() || !high.FiniteOrdered() {
			return interval{}, false
		}
		var moveLo, moveHi float64
		lo[k], moveLo = holdSide(low, radius)
		hi[k], moveHi = holdSide(high, radius)
		if lo[k] > hi[k] {
			return interval{}, false
		}
		shift[k] = intervaljet.Up(moveLo + moveHi)
		extent[k] = min(diameter, intervaljet.Up(high.Hi-low.Lo))
	}
	section := newSection(radius, lo[0], hi[0])
	area := section.under(hi[1]).Sub(section.under(lo[1]))
	charge := intervaljet.Up(intervaljet.Up(shift[0]*extent[1]) + intervaljet.Up(shift[1]*extent[0]))
	area = area.Add(interval{Lo: -charge, Hi: charge})
	return area, area.FiniteOrdered()
}

// holdSide holds a side at a float within the disk's own extent and bounds
// how far the side, clamped to that extent, lies from it. A side proven
// beyond the disk clamps exactly.
func holdSide(side interval, radius float64) (float64, float64) {
	switch {
	case side.Lo >= radius:
		return radius, 0
	case side.Hi <= -radius:
		return -radius, 0
	}
	held := max(-radius, min(radius, side.Lo+(side.Hi-side.Lo)/2))
	return held, max(0, intervaljet.Up(side.Hi-held), intervaljet.Up(held-side.Lo))
}

// section is the disk about the origin between two vertical lines, with the
// circle terms of both lines read once.
type section struct {
	radius   float64
	lo, hi   float64
	loTerm   interval
	hiTerm   interval
	loTermed bool
	hiTermed bool
}

func newSection(radius, lo, hi float64) *section { return &section{radius: radius, lo: lo, hi: hi} }

// under is ∫ clamp(y, −h, h) dx between the lines, h(x) = √(r² − x²): the
// signed area between the axis and the line at height y, within the disk. The
// disk's part between two heights is the difference of their readings. y lies
// in [−r, r].
func (s *section) under(y float64) interval {
	if y == 0 || s.lo == s.hi {
		return intervaljet.Point(0)
	}
	height := math.Abs(y)
	reach := s.halfChord(height)
	var turn interval
	turned := false
	corner := func() interval {
		if !turned {
			turn, turned = s.radiusSquared().Mul(angle(reach, intervaljet.Point(height))), true
		}
		return turn
	}
	area := s.from(s.hi, height, reach, &s.hiTerm, &s.hiTermed, corner).
		Sub(s.from(s.lo, height, reach, &s.loTerm, &s.loTermed, corner))
	if y < 0 {
		return area.Neg()
	}
	return area
}

// from is ∫₀ˣ min(y, h) for y > 0, odd in x. reach encloses w = √(r² − y²),
// where the line at height y leaves the disk: up to w the integrand is y, and
// past it h, which gives ½·(y·w + x·h(x) + r²·(asin(x/r) − asin(w/r))). An x
// that reach leaves undecided takes the first form, less the most the second
// can fall short of it: the integrand is within y over at most reach's width.
func (s *section) from(x, y float64, reach interval, term *interval, termed *bool, corner func() interval) interval {
	at := math.Abs(x)
	flat := intervaljet.Point(y).Mul(intervaljet.Point(at))
	var out interval
	switch {
	case at <= reach.Lo:
		out = flat
	case at < reach.Hi:
		short := intervaljet.Point(y).Mul(interval{Lo: 0, Hi: reach.Width()})
		out = flat.Sub(short)
	default:
		if !*termed {
			h := s.halfChord(at)
			*term = intervaljet.Point(at).Mul(h).Add(s.radiusSquared().Mul(angle(intervaljet.Point(at), h)))
			*termed = true
		}
		out = intervaljet.Point(y).Mul(reach).Add(*term).Sub(corner()).Mul(intervaljet.Point(0.5))
	}
	if x < 0 {
		return out.Neg()
	}
	return out
}

func (s *section) radiusSquared() interval { return intervaljet.Point(s.radius).Sq() }

// halfChord encloses √(r² − d²) for 0 ≤ d ≤ r. The factored form keeps the
// root's relative width at rounding scale as d nears r.
func (s *section) halfChord(d float64) interval {
	r, at := intervaljet.Point(s.radius), intervaljet.Point(d)
	h, _ := r.Sub(at).Mul(r.Add(at)).Sqrt()
	return h
}

// angle encloses atan2(rise, run) for two non-negative enclosures that are not
// both zero. It is certified at their low ends; between any two directions of
// the enclosure the angle changes by at most the distance between them over
// their least distance from the origin.
func angle(rise, run interval) interval {
	near, ok := intervaljet.Point(rise.Lo).Sq().Add(intervaljet.Point(run.Lo).Sq()).Sqrt()
	if !ok || !(near.Lo > 0) {
		return interval{Lo: 0, Hi: halfPi.Hi}
	}
	at := directionAngle(rise.Lo, run.Lo)
	move := intervaljet.Up(rise.Width() + run.Width())
	spread := intervaljet.Up(move / near.Lo)
	return at.Add(interval{Lo: -spread, Hi: spread})
}

// halfPi encloses π/2.
var halfPi = OfRat(proofbound.HalfPiInterval().Lo, proofbound.HalfPiInterval().Hi)

// directionAngle encloses atan2(rise, run) for two non-negative floats, not
// both zero. The arctangent is certified at the rounded quotient of the
// smaller by the larger, and the quotient's own rounding is charged: the
// arctangent is 1-Lipschitz.
func directionAngle(rise, run float64) interval {
	small, large := min(rise, run), max(rise, run)
	ratio, _ := intervaljet.Point(small).Div(intervaljet.Point(large))
	held := math.Max(ratio.Lo, 0)
	iv := proofbound.AtanPositiveInterval(new(big.Rat).SetFloat64(held))
	slack := ratio.Width()
	at := OfRat(iv.Lo, iv.Hi).Add(interval{Lo: 0, Hi: slack})
	if rise > run {
		return halfPi.Sub(at)
	}
	return at
}
