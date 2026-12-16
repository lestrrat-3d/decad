package meshbool

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// This file holds the interval arithmetic of the cone charts (agent-docs/flush-contact-design.md §4.4.1, "The band
// certificate"). Every operation's result has the tightest float ends that enclose the exact rational result:
// proofbound.RatFloatDown of its lower end and RatFloatUp of its upper one. Float operands get those ends from the
// hardware's nearest result and the exact sign of its error. Any other operand, and any result whose error the
// hardware may not hold exactly, takes the rational path, which returns the same ends.

// rival is an interval of the charts. Its ends are the floats lo and hi, never -0, unless exact is set: an interval
// with an end that is no float keeps both ends there, and lo and hi are then not read. rspan, rneg, rhalf and rhull may
// set exact. radd, rsub, rmul, rquo, rsqrt, ratan2 and rsincos never do, so only their results' ends are read directly.
type rival struct {
	lo, hi float64
	exact  *proofbound.RatInterval
}

// rspan is the interval from lo to hi.
func rspan(lo, hi *big.Rat) rival {
	l, ok1 := proof.RatFloat64(lo)
	h, ok2 := proof.RatFloat64(hi)
	if ok1 && ok2 {
		return rival{lo: l, hi: h}
	}
	iv := proofbound.Interval(lo, hi)
	return rival{exact: &iv}
}

func rpt(r *big.Rat) rival { return rspan(r, r) }

func rfloat(f float64) rival { return rival{lo: f, hi: f} }

func rint(n int32) rival { return rfloat(float64(n)) }

// iv is the interval with rational ends, which the caller must not change.
func (a rival) iv() proofbound.RatInterval {
	if a.exact != nil {
		return *a.exact
	}
	return proofbound.IntervalOwned(proof.FloatRat(a.lo), proof.FloatRat(a.hi))
}

// rround widens an interval outward to float ends.
func rround(a proofbound.RatInterval) rival {
	return rspan(floatRat(proofbound.RatFloatDown(a.Lo)), floatRat(proofbound.RatFloatUp(a.Hi)))
}

// errorHeld reports whether v lies where the error of a product, quotient or root near v is a float: far enough from
// the subnormal range that the error's last bit is representable, and far enough from overflow to step.
func errorHeld(v float64) bool { return math.Abs(v) > 0x1p-900 && math.Abs(v) < 0x1p900 }

// roundEnds returns the largest float at or below and the smallest at or above an exact value, from the float v
// nearest to it and a number with the sign of the exact value less v.
func roundEnds(v, err float64) (float64, float64) {
	switch {
	case err > 0:
		return v, proof.NextUp(v)
	case err < 0:
		return proof.NextDown(v), v
	}
	return v, v
}

// sumEnds, mulEnds, quoEnds and sqrtEnds are roundEnds of x + y, x·y, x/y and √x, and false where the error is not
// known to be exact. The sum's error is Knuth's two-sum, and the others' are residuals of one math.FMA. The float64
// conversions keep the compiler from fusing a product into another operation, so every platform takes the same steps.
func sumEnds(x, y float64) (float64, float64, bool) {
	if !(math.Abs(x) < 0x1p900 && math.Abs(y) < 0x1p900) {
		return 0, 0, false
	}
	s := x + y
	if s == 0 {
		return 0, 0, true
	}
	t := s - x
	lo, hi := roundEnds(s, (x-(s-t))+(y-t))
	return lo, hi, true
}

func mulEnds(x, y float64) (float64, float64, bool) {
	if x == 0 || y == 0 {
		return 0, 0, true
	}
	p := float64(x * y)
	lo, hi := roundEnds(p, math.FMA(x, y, -p))
	return lo, hi, errorHeld(p)
}

func quoEnds(x, y float64) (float64, float64, bool) {
	if x == 0 {
		return 0, 0, true
	}
	q := float64(x / y)
	rest := math.FMA(-q, y, x)
	if y < 0 {
		rest = -rest
	}
	lo, hi := roundEnds(q, rest)
	return lo, hi, errorHeld(x) && errorHeld(y) && errorHeld(q)
}

func sqrtEnds(x float64) (float64, float64, bool) {
	if x == 0 {
		return 0, 0, true
	}
	s := math.Sqrt(x)
	lo, hi := roundEnds(s, math.FMA(-s, s, x))
	return lo, hi, errorHeld(x)
}

// corners is the hull of ends over the four pairs of ends of a and b. A product takes its extremes there, and so does
// a quotient whose divisor does not reach zero.
func corners(a, b rival, ends func(x, y float64) (float64, float64, bool)) (rival, bool) {
	if a.exact != nil || b.exact != nil {
		return rival{}, false
	}
	out := rival{lo: math.Inf(1), hi: math.Inf(-1)}
	for _, x := range [2]float64{a.lo, a.hi} {
		for _, y := range [2]float64{b.lo, b.hi} {
			lo, hi, ok := ends(x, y)
			if !ok {
				return rival{}, false
			}
			out.lo, out.hi = min(out.lo, lo), max(out.hi, hi)
		}
	}
	return out, true
}

func rmul(a, b rival) rival {
	if out, ok := corners(a, b, mulEnds); ok {
		return out
	}
	return rround(proofbound.IntervalMul(a.iv(), b.iv()))
}

func radd(a, b rival) rival {
	if a.exact == nil && b.exact == nil {
		lo, _, ok1 := sumEnds(a.lo, b.lo)
		_, hi, ok2 := sumEnds(a.hi, b.hi)
		if ok1 && ok2 {
			return rival{lo: lo, hi: hi}
		}
	}
	return rround(proofbound.IntervalAdd(a.iv(), b.iv()))
}

func rsub(a, b rival) rival { return radd(a, rneg(b)) }

func rquo(a, b rival) (rival, bool) {
	if b.exact == nil && (b.lo > 0 || b.hi < 0) {
		if out, ok := corners(a, b, quoEnds); ok {
			return out, true
		}
	}
	q, ok := proofbound.IntervalQuo(a.iv(), b.iv())
	return rround(q), ok
}

func rsqrt(a rival) (rival, bool) {
	if a.exact == nil && a.lo >= 0 {
		lo, _, ok1 := sqrtEnds(a.lo)
		_, hi, ok2 := sqrtEnds(a.hi)
		if ok1 && ok2 {
			return rival{lo: lo, hi: hi}, true
		}
	}
	iv := a.iv()
	if iv.Lo.Sign() < 0 {
		return rival{}, false
	}
	q, ok := proofbound.IntervalSqrt(iv)
	return rround(q), ok
}

// rneg, rhalf and rhull are exact. Subtracting from 0 keeps a zero end from turning into -0.
func rneg(a rival) rival {
	if a.exact != nil {
		iv := proofbound.IntervalNeg(*a.exact)
		return rival{exact: &iv}
	}
	return rival{lo: 0 - a.hi, hi: 0 - a.lo}
}

func rhalf(a rival) rival {
	if h := (rival{lo: a.lo / 2, hi: a.hi / 2}); a.exact == nil && h.lo*2 == a.lo && h.hi*2 == a.hi {
		return h
	}
	iv := proofbound.IntervalScale(a.iv(), big.NewRat(1, 2))
	return rspan(iv.Lo, iv.Hi)
}

func rhull(a, b rival) rival {
	if a.exact == nil && b.exact == nil {
		return rival{lo: min(a.lo, b.lo), hi: max(a.hi, b.hi)}
	}
	x, y := a.iv(), b.iv()
	return rspan(proofbound.RatMin(x.Lo, y.Lo), proofbound.RatMax(x.Hi, y.Hi))
}

// ratan2 encloses atan2(y, x) over a box with x > 0, where the angle is continuous: its extremes lie at the corners.
func ratan2(y, x rival) (rival, bool) {
	yy, xx := y.iv(), x.iv()
	if xx.Lo.Sign() <= 0 {
		return rival{}, false
	}
	out := rround(proofbound.Atan2Interval(yy.Lo, xx.Lo, false))
	out = rhull(out, rround(proofbound.Atan2Interval(yy.Lo, xx.Hi, false)))
	out = rhull(out, rround(proofbound.Atan2Interval(yy.Hi, xx.Lo, false)))
	return rhull(out, rround(proofbound.Atan2Interval(yy.Hi, xx.Hi, false))), true
}

// sinCosMemo holds rsincos readings by float interval for one certificate, whose tests read the same windows again. A
// certificate runs on one goroutine and drops its cones when it returns, so the memo needs no lock and no limit of its
// own.
type sinCosMemo map[[2]float64]sinCos

type sinCos struct {
	sin, cos rival
	ok       bool
}

// rsincos encloses sin and cos over an interval.
func (m sinCosMemo) rsincos(a rival) (rival, rival, bool) {
	key := [2]float64{a.lo, a.hi}
	if got, hit := m[key]; hit && a.exact == nil {
		return got.sin, got.cos, got.ok
	}
	s, c, ok := proofbound.RadSinCosSpan(a.iv())
	got := sinCos{rround(s), rround(c), ok}
	if a.exact == nil {
		m[key] = got
	}
	return got.sin, got.cos, ok
}

func rup(a rival) float64 { return proofbound.RatFloatUp(a.iv().Hi) }

// rabsUp bounds |a| from above.
func rabsUp(a rival) float64 { return proofbound.RatFloatUp(proofbound.IntervalAbsUpper(a.iv())) }
