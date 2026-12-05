package brepmodify

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// seamSweep encloses the magnitude of an arc's sweep. A reversed walk travels
// the same natural arc clockwise, so its magnitude uses the same field order.
// Coincident bearings are refused because the turn is ambiguous.
func seamSweep(a seamArc) (ivl, bool) {
	s, e := seamPointSub(a.start, a.c), seamPointSub(a.end, a.c)
	y, x := seamRatCross(s, e), seamPointDot(s, e)
	if (s.x.Sign() == 0 && s.y.Sign() == 0) || (e.x.Sign() == 0 && e.y.Sign() == 0) ||
		(y.Sign() == 0 && x.Sign() >= 0) {
		return ivl{}, false
	}
	angle := proofbound.Atan2Interval(y, x, false)
	out := ivl{angle.Lo, angle.Hi}
	if y.Sign() < 0 {
		tp := proofbound.TwoPiInterval()
		out = out.add(ivl{tp.Lo, tp.Hi})
	}
	return out, true
}

func seamAngleDistance(a, b seamPoint) (*big.Rat, bool) {
	if (a.x.Sign() == 0 && a.y.Sign() == 0) || (b.x.Sign() == 0 && b.y.Sign() == 0) {
		return nil, false
	}
	y, x := seamRatCross(a, b), seamPointDot(a, b)
	if y.Sign() == 0 && x.Sign() < 0 {
		return nil, false
	}
	iv := proofbound.Atan2Interval(y, x, false)
	lo, hi := new(big.Rat).Abs(iv.Lo), new(big.Rat).Abs(iv.Hi)
	if lo.Cmp(hi) > 0 {
		return lo, true
	}
	return hi, true
}

// seamArcCR1 proves the actual endpoint slides and sweep correspondence before
// Lemma H is used. extraStart and extraEnd enclose unknown angular slides of
// the denoted endpoints around their supplied reference bearings.
func seamArcCR1(rec, den seamArc, eps, delta, extraStart, extraEnd float64) bool {
	if rec.reverse != den.reverse || !seamPointEqual(rec.c, den.c) ||
		proofbound.IsNonFinite(eps) || proofbound.IsNonFinite(delta) ||
		proofbound.IsNonFinite(extraStart) || proofbound.IsNonFinite(extraEnd) ||
		eps < 0 || delta < 0 || extraStart < 0 || extraEnd < 0 {
		return false
	}
	if eps == 0 && delta == 0 && extraStart == 0 && extraEnd == 0 && rec.r2.Cmp(den.r2) == 0 &&
		seamPointEqual(rec.start, den.start) && seamPointEqual(rec.end, den.end) {
		sweep, ok := seamSweep(rec)
		return ok && sweep.lo.Sign() > 0 && sweep.hi.Cmp(proofbound.TwoPiInterval().Lo) < 0
	}
	r := proofbound.RatSqrtDown(rec.r2)
	denom := math.Nextafter(r-eps, math.Inf(-1))
	if !(denom > 0) {
		return false
	}
	slide := proofbound.AbsSumUpper(eps, delta)
	if slide > proofbound.ProductUpper(2, denom) {
		return false
	}
	alpha := proofbound.DivUpper(proofbound.ProductUpper(2, slide), denom)
	alphaRat, ok := proofbound.RatOf(alpha)
	if !ok {
		return false
	}
	rs, re, ds, de := rec.start, rec.end, den.start, den.end
	if rec.reverse {
		rs, re, ds, de = re, rs, de, ds
	}
	for _, ends := range []struct {
		r, d  seamPoint
		extra float64
	}{{rs, ds, extraStart}, {re, de, extraEnd}} {
		diff, yes := seamAngleDistance(seamPointSub(ends.r, rec.c), seamPointSub(ends.d, den.c))
		extra, finite := proofbound.RatOf(ends.extra)
		if !yes || !finite || new(big.Rat).Add(diff, extra).Cmp(alphaRat) > 0 {
			return false
		}
	}
	rsw, rok := seamSweep(rec)
	dsw, dok := seamSweep(den)
	if !rok || !dok {
		return false
	}
	tp := proofbound.TwoPiInterval()
	twiceAlpha := new(big.Rat).Mul(big.NewRat(2, 1), alphaRat)
	if twiceAlpha.Cmp(rsw.lo) >= 0 || twiceAlpha.Cmp(new(big.Rat).Sub(tp.Lo, rsw.hi)) >= 0 {
		return false
	}
	// The two short end slides must describe this sweep, not the arc reached
	// after adding or removing a full turn.
	lo := new(big.Rat).Sub(dsw.lo, rsw.hi)
	hi := new(big.Rat).Sub(dsw.hi, rsw.lo)
	extra, finite := proofbound.RatOf(proofbound.AbsSumUpper(extraStart, extraEnd))
	if !finite {
		return false
	}
	lo.Sub(lo, extra)
	hi.Add(hi, extra)
	return new(big.Rat).Abs(lo).Cmp(twiceAlpha) <= 0 && new(big.Rat).Abs(hi).Cmp(twiceAlpha) <= 0
}
