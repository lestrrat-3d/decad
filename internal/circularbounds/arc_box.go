package circularbounds

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/units"
)

// CircleBox encloses the walked part of a circle, including reversed ranges.
// The endpoint trigonometric values have certified rational bounds. Sine and
// cosine can reach an interior extreme only at a quarter turn.
func CircleBox(seg CircleSeg) (proofbound.RatInterval, proofbound.RatInterval, bool) {
	radius, err := seg.Radius.In(units.Millimeter)
	if err != nil || math.IsNaN(radius) || math.IsInf(radius, 0) || radius <= 0 {
		return proofbound.RatInterval{}, proofbound.RatInterval{}, false
	}
	cu, cv := new(big.Rat).SetFloat64(seg.Center.U), new(big.Rat).SetFloat64(seg.Center.V)
	r := new(big.Rat).SetFloat64(radius)
	t0, t1 := new(big.Rat).SetFloat64(seg.TStart), new(big.Rat).SetFloat64(seg.TEnd)
	if cu == nil || cv == nil || r == nil || t0 == nil || t1 == nil || t0.Cmp(t1) == 0 {
		return proofbound.RatInterval{}, proofbound.RatInterval{}, false
	}
	if t0.Cmp(t1) > 0 {
		t0, t1 = t1, t0
	}
	if t0.Sign() < 0 || t1.Cmp(big.NewRat(1, 1)) > 0 {
		return proofbound.RatInterval{}, proofbound.RatInterval{}, false
	}
	s0, c0 := proofbound.TurnSinCosInterval(t0)
	s1, c1 := proofbound.TurnSinCosInterval(t1)
	sin := proofbound.Interval(proofbound.RatMin(s0.Lo, s1.Lo), proofbound.RatMax(s0.Hi, s1.Hi))
	cos := proofbound.Interval(proofbound.RatMin(c0.Lo, c1.Lo), proofbound.RatMax(c0.Hi, c1.Hi))
	for quarter := range 5 {
		t := big.NewRat(int64(quarter), 4)
		if t.Cmp(t0) < 0 || t.Cmp(t1) > 0 {
			continue
		}
		var s, c int64
		switch quarter {
		case 0, 4:
			c = 1
		case 1:
			s = 1
		case 2:
			c = -1
		case 3:
			s = -1
		}
		sv, cv := big.NewRat(s, 1), big.NewRat(c, 1)
		sin = proofbound.Interval(proofbound.RatMin(sin.Lo, sv), proofbound.RatMax(sin.Hi, sv))
		cos = proofbound.Interval(proofbound.RatMin(cos.Lo, cv), proofbound.RatMax(cos.Hi, cv))
	}
	u := proofbound.IntervalAdd(proofbound.PointInterval(cu), proofbound.IntervalScale(cos, r))
	v := proofbound.IntervalAdd(proofbound.PointInterval(cv), proofbound.IntervalScale(sin, r))
	return u, v, true
}

// ArcBox encloses every point of a recorded arc's walked range. The angle
// interval comes from the recorded endpoint rays; sine and cosine are bounded
// over the entire range before they are scaled by the exact radius interval.
func ArcBox(seg ArcSeg) (proofbound.RatInterval, proofbound.RatInterval, bool) {
	d, ok := arcDeltasOf(seg)
	if !ok {
		return proofbound.RatInterval{}, proofbound.RatInterval{}, false
	}
	a0, sweep := arcAngleSweep(d.dx0, d.dy0, d.dx1, d.dy1,
		seg.Start.U-seg.Center.U, seg.Start.V-seg.Center.V,
		seg.End.U-seg.Center.U, seg.End.V-seg.Center.V)
	t0, t1 := new(big.Rat).SetFloat64(seg.TStart), new(big.Rat).SetFloat64(seg.TEnd)
	if t0 == nil || t1 == nil {
		return proofbound.RatInterval{}, proofbound.RatInterval{}, false
	}
	if t0.Cmp(t1) > 0 {
		t0, t1 = t1, t0
	}
	angles := proofbound.IntervalAdd(a0, proofbound.IntervalMul(sweep, proofbound.Interval(t0, t1)))
	sin, cos, ok := arcSinCosRange(angles)
	if !ok {
		return proofbound.RatInterval{}, proofbound.RatInterval{}, false
	}
	rlo, rhi := proofbound.RatSqrtDown(d.r2), proofbound.RatSqrtUp(d.r2)
	if math.IsInf(rlo, 0) || math.IsInf(rhi, 0) || math.IsNaN(rlo) || math.IsNaN(rhi) {
		return proofbound.RatInterval{}, proofbound.RatInterval{}, false
	}
	r := proofbound.Interval(new(big.Rat).SetFloat64(rlo), new(big.Rat).SetFloat64(rhi))
	u := proofbound.IntervalAdd(proofbound.PointInterval(new(big.Rat).SetFloat64(seg.Center.U)),
		proofbound.IntervalMul(r, cos))
	v := proofbound.IntervalAdd(proofbound.PointInterval(new(big.Rat).SetFloat64(seg.Center.V)),
		proofbound.IntervalMul(r, sin))
	return u, v, true
}

// arcBoxPieces is the number of equal pieces an arc's angle range is read in.
const arcBoxPieces = 64

// arcBoxMinStep and arcBoxMaxAngle, in radians, limit the ranges arcBoxSkips
// proves anything about.
var (
	arcBoxMinStep  = big.NewRat(1, 1<<40)
	arcBoxMaxAngle = big.NewRat(64, 1)
)

// arcSinCosRange encloses sine and cosine over an angle range.
// RadSinCosSpan widens by the width of its whole input. Split a short
// fillet arc into bounded pieces so that the resulting box stays useful
// when a nearby spline's control hull is only a small gap away.
// The pieces arcBoxSkips names cannot change the result and are not read.
func arcSinCosRange(angles proofbound.RatInterval) (proofbound.RatInterval, proofbound.RatInterval, bool) {
	width := new(big.Rat).Sub(angles.Hi, angles.Lo)
	skip := arcBoxSkips(angles, width)
	var sin, cos proofbound.RatInterval
	for i := range arcBoxPieces {
		if skip[i] {
			continue
		}
		lo := new(big.Rat).Add(angles.Lo, new(big.Rat).Mul(width, big.NewRat(int64(i), arcBoxPieces)))
		hi := new(big.Rat).Add(angles.Lo, new(big.Rat).Mul(width, big.NewRat(int64(i+1), arcBoxPieces)))
		s, c, ok := proofbound.RadSinCosSpan(proofbound.Interval(lo, hi))
		if !ok {
			return proofbound.RatInterval{}, proofbound.RatInterval{}, false
		}
		if i == 0 {
			sin, cos = s, c
			continue
		}
		sin.Lo, sin.Hi = proofbound.RatMin(sin.Lo, s.Lo), proofbound.RatMax(sin.Hi, s.Hi)
		cos.Lo, cos.Hi = proofbound.RatMin(cos.Lo, c.Lo), proofbound.RatMax(cos.Hi, c.Hi)
	}
	return sin, cos, true
}

// arcBoxSkips names the pieces of an angle range whose reading cannot hold an
// end of arcSinCosRange's answer, so leaving them out changes no bit of it.
//
// RadSinCosSpan reads a piece at its lower end and widens by the piece's
// width. All pieces have the same exact width, so the reading at the lower end
// decides. For an angle within 64 radians that reading is less than 2^-92 from
// the true value at either end: the series and its charges take under 2^-188,
// and rounding the turn down to the 2^-TurnGridShift grid, then widening for
// it, takes under 13 * 2^-96.
//
// Sine and cosine are monotone between quarter turns. The first and last
// pieces and both neighbours of every quarter turn are kept, so walking from a
// skipped piece towards an extreme reaches a kept one at least one step away.
// The true value changes by at least 1-cos(step) > 0.2 * step^2 on the way,
// which is above 2^-83 for a step of 2^-40 or more. The kept piece therefore
// wins strictly. Shorter steps and larger angles skip nothing.
//
// RadSinCosInterval answers for every rational angle, so a skipped piece
// cannot hide a refusal either.
//
// A change of TurnGridShift, TrigFixedBits, TrigSeriesTerms or the digits of
// PiLower and PiUpper must check these two numbers again.
func arcBoxSkips(angles proofbound.RatInterval, width *big.Rat) [arcBoxPieces]bool {
	var skip [arcBoxPieces]bool
	step := new(big.Rat).Mul(width, big.NewRat(1, arcBoxPieces))
	if step.Cmp(arcBoxMinStep) < 0 || angles.Hi.Cmp(arcBoxMaxAngle) > 0 ||
		new(big.Rat).Neg(angles.Lo).Cmp(arcBoxMaxAngle) > 0 {
		return skip
	}
	quarters, ok := proofbound.IntervalQuo(angles, proofbound.HalfPiIv)
	if !ok {
		return skip
	}
	for i := range skip {
		skip[i] = i != 0 && i != arcBoxPieces-1
	}
	// The limits above keep every index below 2^47. A quarter turn's place is
	// enclosed with the exact bounds on pi, and every piece from the floor to
	// the ceiling of that enclosure is kept, so both neighbours are kept even
	// where the side of a piece boundary is undecided.
	last := ratCeilInt(quarters.Hi)
	for k := ratFloorInt(quarters.Lo); k <= last; k++ {
		at := proofbound.IntervalScale(proofbound.HalfPiIv, big.NewRat(k, 1))
		from := new(big.Rat).Sub(at.Lo, angles.Lo)
		to := new(big.Rat).Sub(at.Hi, angles.Lo)
		first := max(ratFloorInt(from.Quo(from, step)), 0)
		final := min(ratCeilInt(to.Quo(to, step)), arcBoxPieces-1)
		for i := first; i <= final; i++ {
			skip[i] = false
		}
	}
	return skip
}

// ratFloorInt and ratCeilInt round a rational whose magnitude is far below
// 2^63 to an integer.
func ratFloorInt(x *big.Rat) int64 {
	return new(big.Int).Div(x.Num(), x.Denom()).Int64()
}

func ratCeilInt(x *big.Rat) int64 { return -ratFloorInt(new(big.Rat).Neg(x)) }
