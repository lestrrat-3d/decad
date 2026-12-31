package capcontour

import (
	"math/big"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// SeamChordGapUpper bounds how far the miter foot of corner between prev and
// cur, at any offset in [t0, t1], lies from the chord joining the feet at t0 and
// t1, taken at the same fraction of that range
// (agent-docs/tessellation-reach-design.md §7, "Trimmed wall strips").
//
// A function whose second derivative is at most M lies within (t1-t0)²·M/8 of
// its linear interpolation. The foot's second derivative is that of one square
// root y = sqrt(q), q a quadratic in the offset t, so |y”| = |2qq”-q'²| /
// (4q^{3/2}), whose numerator does not depend on t:
//
//   - a line and a circle: in the line's frame the foot sits v(t) = v0 - t off
//     the circle's centre along the normal, which is linear, and x(t) along the
//     line with x² = (R-σt)² - (v0-t)², where the t² terms cancel;
//   - two circles: along the line of centres the foot sits at x(t), linear
//     since the t² terms of r1² - r2² cancel, and y² = r1(t)² - x(t)².
//
// It answers false for two lines' corner (their feet are affine; no caller
// needs one), a circle it cannot enclose, or a q it cannot prove positive over
// the whole range.
func SeamChordGapUpper(prev, cur survey2d.SideWalk, t0, t1 float64) (float64, bool) {
	lo, hi := proofarith.FloatRat(t0), proofarith.FloatRat(t1)
	if lo == nil || hi == nil || hi.Cmp(lo) < 0 {
		return 0, false
	}
	var q0, dq, ddq proofbound.RatInterval // q(t) = q0 + dq·t + ddq·t²/2
	switch {
	case prev.IsCircular() && cur.IsCircular():
		a, okA := seamCircle(prev)
		b, okB := seamCircle(cur)
		if !okA || !okB {
			return 0, false
		}
		du, dv := proofbound.IntervalSub(b.c.U, a.c.U), proofbound.IntervalSub(b.c.V, a.c.V)
		d, ok := proofbound.IntervalSqrt(proofbound.IntervalAdd(proofbound.IntervalSquare(du), proofbound.IntervalSquare(dv)))
		if !ok || d.Lo.Sign() <= 0 {
			return 0, false
		}
		// x(t) = (r1² - r2² + D²)/(2D), r_i = R_i - σ_i t.
		x0, ok0 := proofbound.IntervalQuo(proofbound.IntervalAdd(
			proofbound.IntervalSub(proofbound.IntervalSquare(a.r), proofbound.IntervalSquare(b.r)),
			proofbound.IntervalSquare(d)), proofbound.IntervalScale(d, big.NewRat(2, 1)))
		x1, ok1 := proofbound.IntervalQuo(proofbound.IntervalSub(
			proofbound.IntervalScale(b.r, b.sigma), proofbound.IntervalScale(a.r, a.sigma)), d)
		if !ok0 || !ok1 {
			return 0, false
		}
		q0 = proofbound.IntervalSub(proofbound.IntervalSquare(a.r), proofbound.IntervalSquare(x0))
		dq = proofbound.IntervalScale(proofbound.IntervalAdd(
			proofbound.IntervalScale(a.r, a.sigma), proofbound.IntervalMul(x0, x1)), big.NewRat(-2, 1))
		ddq = proofbound.IntervalScale(proofbound.IntervalSub(
			proofbound.PointInterval(big.NewRat(1, 1)), proofbound.IntervalSquare(x1)), big.NewRat(2, 1))
	case prev.IsCircular() || cur.IsCircular():
		line, circle := prev, cur
		if prev.IsCircular() {
			line, circle = cur, prev
		}
		c, ok := seamCircle(circle)
		start, okS := WalkPointEnclosure(line.StartU, line.StartV, line.StartBound)
		dir, okD := walkTangentEnclosure(line, false)
		if !ok || !okS || !okD || !line.IsLine() {
			return 0, false
		}
		v0 := proofbound.IntervalAdd(
			proofbound.IntervalMul(proofbound.IntervalSub(c.c.V, start.V), dir.U),
			proofbound.IntervalMul(proofbound.IntervalSub(start.U, c.c.U), dir.V))
		q0 = proofbound.IntervalSub(proofbound.IntervalSquare(c.r), proofbound.IntervalSquare(v0))
		dq = proofbound.IntervalScale(proofbound.IntervalSub(v0, proofbound.IntervalScale(c.r, c.sigma)), big.NewRat(2, 1))
		ddq = proofbound.PointInterval(new(big.Rat))
	default:
		return 0, false
	}
	at := func(t *big.Rat) proofbound.RatInterval {
		tt := new(big.Rat).Mul(t, t)
		return proofbound.IntervalAdd(q0, proofbound.IntervalAdd(
			proofbound.IntervalScale(dq, t), proofbound.IntervalScale(ddq, tt.Quo(tt, big.NewRat(2, 1)))))
	}
	width := new(big.Rat).Sub(hi, lo)
	w2 := new(big.Rat).Mul(width, width)
	qa, qb := at(lo), at(hi)
	qLo := qa.Lo
	if qb.Lo.Cmp(qLo) < 0 {
		qLo = qb.Lo
	}
	// q lies within |q''|·width²/8 of its own chord over the range.
	curve := ddq.Hi
	if neg := new(big.Rat).Neg(ddq.Lo); neg.Cmp(curve) > 0 {
		curve = neg
	}
	dip := new(big.Rat).Mul(curve, w2)
	qLo = new(big.Rat).Sub(qLo, dip.Quo(dip, big.NewRat(8, 1)))
	if qLo.Sign() <= 0 {
		return 0, false
	}
	root, ok := proofbound.IntervalSqrt(proofbound.PointInterval(qLo))
	if !ok || root.Lo.Sign() <= 0 {
		return 0, false
	}
	num := proofbound.IntervalSub(proofbound.IntervalScale(proofbound.IntervalMul(q0, ddq), big.NewRat(2, 1)), proofbound.IntervalSquare(dq))
	top := new(big.Rat).Abs(num.Lo)
	if h := new(big.Rat).Abs(num.Hi); h.Cmp(top) > 0 {
		top = h
	}
	den := new(big.Rat).Mul(qLo, root.Lo)
	den.Mul(den, big.NewRat(32, 1)) // 4 of |y''| and 8 of the interpolation error
	gap := new(big.Rat).Mul(top, w2)
	gap.Quo(gap, den)
	out := proofbound.RatFloatUp(gap)
	return out, !proofbound.IsNonFinite(out)
}

type seamCarrier struct {
	c     Point
	r     proofbound.RatInterval
	sigma *big.Rat
}

// seamCircle reads a circular walk as centre, radius and the sign its offset
// takes off that radius (OffsetCircleRadius).
func seamCircle(w survey2d.SideWalk) (seamCarrier, bool) {
	c, okC := ExactPoint(w.CU, w.CV)
	r, okR := OffsetCircleRadius(w, proofbound.PointInterval(new(big.Rat)))
	sigma := big.NewRat(1, 1)
	if w.Th1 < w.Th0 {
		sigma.SetInt64(-1)
	}
	return seamCarrier{c: c, r: r, sigma: sigma}, okC && okR
}
