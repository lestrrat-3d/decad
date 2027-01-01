package proofbound

import (
	"math"

	"github.com/lestrrat-3d/r3"
)

// This file reads CellTwistAreaProjectedAllow's float64 in double-double
// arithmetic where that arithmetic proves which float it is. The exact route
// returns the smallest float64 at or above wLen·S/(2·|W|²·c), where
// S = |W×A|² + |W×B|² is its numW (Lagrange's identity) and wLen is the
// smallest float64 at or above |W|. Every sign and both roundings are decided
// here by a strict test on a value with a proven error bound; any test that
// does not decide hands the cell to the exact route. Nothing here is a second
// bound: an answer is that route's own float.

// dd is the exact value hi + lo give or take err. hi is hi + lo rounded, so
// |lo| <= 2^-53·|hi|.
type dd struct{ hi, lo, err float64 }

const (
	ddUnit = 0x1p-53
	// ddFloor covers every rounding that underflows in one operation.
	ddFloor = 0x1p-1000
	// ddSlack covers the rounding of the error sum itself.
	ddSlack = 1 + 0x1p-40
)

// ddTwoSum is the exact sum a + b as a rounded head and its tail.
func ddTwoSum(a, b float64) (float64, float64) {
	sum := float64(a + b)
	virtual := float64(sum - a)
	return sum, float64(float64(a-float64(sum-virtual)) + float64(b-virtual))
}

// ddDiff is a − b, exact while it does not overflow.
func ddDiff(a, b float64) dd {
	hi, lo := ddTwoSum(a, -b)
	return dd{hi: hi, lo: lo}
}

func ddAdd(x, y dd) dd {
	s, e := ddTwoSum(x.hi, y.hi)
	t := float64(x.lo + y.lo)
	tail := float64(e + t)
	hi, lo := ddTwoSum(s, tail)
	return dd{hi, lo, float64(x.err+y.err+float64(ddUnit*(math.Abs(t)+math.Abs(tail)))) * ddSlack}
}

func ddNeg(x dd) dd { return dd{-x.hi, -x.lo, x.err} }

func ddSub(x, y dd) dd { return ddAdd(x, ddNeg(y)) }

func ddMul(x, y dd) dd {
	p := float64(x.hi * y.hi)
	pe := math.FMA(x.hi, y.hi, -p)
	c1 := float64(x.hi * y.lo)
	c2 := float64(x.lo * y.hi)
	c := float64(c1 + c2)
	e := float64(pe + c)
	hi, lo := ddTwoSum(p, e)
	err := float64(ddUnit*(math.Abs(c1)+math.Abs(c2)+math.Abs(c)+math.Abs(e))) +
		math.Abs(float64(x.lo*y.lo)) +
		float64(x.err*(math.Abs(y.hi)+math.Abs(y.lo)+y.err)) +
		float64(y.err*(math.Abs(x.hi)+math.Abs(x.lo))) +
		ddFloor
	return dd{hi, lo, float64(err * ddSlack)}
}

// positive proves the value above zero: it is at least hi·(1 − 2^-53) − err.
// A NaN or an infinite err answers false.
func (x dd) positive() bool { return x.hi > float64(2*x.err) }

// magnitude is |x̃| under x's own error, since |·| moves no two values apart.
func (x dd) magnitude() dd {
	if x.hi < 0 {
		return ddNeg(x)
	}
	return x
}

type dd3 [3]dd

func ddCross(a, b dd3) dd3 {
	return dd3{
		ddSub(ddMul(a[1], b[2]), ddMul(a[2], b[1])),
		ddSub(ddMul(a[2], b[0]), ddMul(a[0], b[2])),
		ddSub(ddMul(a[0], b[1]), ddMul(a[1], b[0])),
	}
}

func ddDot(a, b dd3) dd {
	return ddAdd(ddAdd(ddMul(a[0], b[0]), ddMul(a[1], b[1])), ddMul(a[2], b[2]))
}

func ddDelta(a, b r3.Vec) dd3 {
	return dd3{ddDiff(a.X, b.X), ddDiff(a.Y, b.Y), ddDiff(a.Z, b.Z)}
}

// ddSqrtUp is the smallest float64 at or above sqrt(x), where x proves it. It
// also demands the answer stand clear of the root by a relative 2^-63, which
// keeps DySqrtUp's seed, within one ulp of the root, from standing above it.
func ddSqrtUp(x dd) (float64, bool) {
	s := math.Sqrt(x.hi)
	for _, f := range [...]float64{s, math.Nextafter(s, math.Inf(1))} {
		over := ddSub(ddMul(dd{hi: f}, dd{hi: f}), x)
		below := math.Nextafter(f, 0)
		under := ddSub(x, ddMul(dd{hi: below}, dd{hi: below}))
		if over.hi > float64(2*over.err)+float64(float64(f*f)*0x1p-62) && under.positive() {
			return f, true
		}
	}
	return 0, false
}

// ddQuoUp is the smallest float64 at or above n/d for a d proven positive,
// where n and d prove it. It divides nothing exactly: a candidate f stands
// when f·d − n and n − prev(f)·d are both proven positive.
func ddQuoUp(n, d dd) (float64, bool) {
	// n.hi/d.hi lands within a few ulps of the quotient, so the walk starts
	// two below it.
	f := math.Nextafter(math.Nextafter(n.hi/d.hi, 0), 0)
	for range 5 {
		if f > 0 && !math.IsInf(f, 0) && ddSub(ddMul(dd{hi: f}, d), n).positive() {
			// The first candidate proven above the quotient is the only
			// one its predecessor can be proven below.
			return f, ddSub(n, ddMul(dd{hi: math.Nextafter(f, 0)}, d)).positive()
		}
		f = math.Nextafter(f, math.Inf(1))
	}
	return 0, false
}

// cellTwistAreaProjectedFast is CellTwistAreaProjectedAllow over finite
// corners where double-double decides it; ok false decides nothing.
func cellTwistAreaProjectedFast(vLo, vHi, wLo, wHi r3.Vec) (float64, bool) {
	da := ddDelta(vHi, vLo)
	g := ddDelta(wLo, vLo)
	rung, far := ddDelta(vLo, vHi), ddDelta(wLo, wHi)
	twist := dd3{ddSub(rung[0], far[0]), ddSub(rung[1], far[1]), ddSub(rung[2], far[2])}
	a := ddCross(da, twist)
	b := ddCross(twist, g)
	w := ddCross(da, g)
	for i := range w {
		twice := dd{float64(2 * w[i].hi), float64(2 * w[i].lo), float64(2 * w[i].err)}
		w[i] = ddAdd(ddAdd(twice, a[i]), b[i])
	}
	ww := ddDot(w, w)
	if !ww.positive() {
		return 0, false
	}
	c := ddSub(ddSub(ww, ddDot(w, a).magnitude()), ddDot(w, b).magnitude())
	if !c.positive() {
		return 0, false
	}
	wLen, ok := ddSqrtUp(ww)
	if !ok {
		return 0, false
	}
	pa, pb := ddCross(w, a), ddCross(w, b)
	num := ddMul(ddAdd(ddDot(pa, pa), ddDot(pb, pb)), dd{hi: wLen})
	den := ddMul(ww, dd{float64(2 * c.hi), float64(2 * c.lo), float64(2 * c.err)})
	if !den.positive() {
		return 0, false
	}
	return ddQuoUp(num, den)
}
