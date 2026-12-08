package meshbool

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// This file holds the plane geometry of the corner certificate (agent-docs/flush-contact-design.md §4.4.1, "The
// corner certificate"): the two circles of a crossing in the exact carrier plane, the arcs of a circle a true point may
// lie on, and the orientation tests K1 runs on them. A point that is not exact is an interval box of rationals, every
// interval rounded outward, so each test answers true only when it holds for every point of its boxes.

// cornerFrame is one crossing's exact plane and circles: the plane's normal n (not unit) and |n| rounded up, the
// coordinate the kernel search drops, each circle's centre, radius and Bound, the held crossing xh, the box of the true
// crossing p with the two ends of the segment that encloses it, |xh − p| rounded up, and the radius of the disc W.
type cornerFrame struct {
	z     *zoneCharge
	n     [3]*big.Rat
	nIv   proofbound.IvVec3
	nLen  float64
	axis  int
	c     [2][3]*big.Rat
	cIv   [2]proofbound.IvVec3
	r     [2]*big.Rat
	rf    [2]float64
	bound [2]float64
	xh    [3]*big.Rat
	p     proofbound.IvVec3
	pEnds [2][3]*big.Rat
	pDist float64
	// pMove bounds how far the true circles' meeting point lies from p: they lie within their Bounds of the nominal
	// circles.
	pMove float64
	rW    float64
}

func pointIv(v [3]*big.Rat) proofbound.IvVec3 {
	return proofbound.IvVec3{proofbound.PointInterval(v[0]), proofbound.PointInterval(v[1]),
		proofbound.PointInterval(v[2])}
}

// segIv is the box of the segment from a to b.
func segIv(a, b [3]*big.Rat) proofbound.IvVec3 {
	var out proofbound.IvVec3
	for i := range out {
		lo, hi := a[i], b[i]
		if lo.Cmp(hi) > 0 {
			lo, hi = hi, lo
		}
		out[i] = proofbound.Interval(lo, hi)
	}
	return out
}

func floatRat(f float64) *big.Rat { return new(big.Rat).SetFloat64(f) }

func ratScale(v [3]*big.Rat, s *big.Rat) [3]*big.Rat {
	return [3]*big.Rat{new(big.Rat).Mul(v[0], s), new(big.Rat).Mul(v[1], s), new(big.Rat).Mul(v[2], s)}
}

func ratAdd(a, b [3]*big.Rat) [3]*big.Rat {
	return [3]*big.Rat{new(big.Rat).Add(a[0], b[0]), new(big.Rat).Add(a[1], b[1]), new(big.Rat).Add(a[2], b[2])}
}

// sqrtUp and sqrtDown bound the square root of a non-negative rational.
func sqrtUp(q *big.Rat) float64 { return proofbound.RatSqrtUp(q) }

func sqrtDown(q *big.Rat) float64 {
	if q.Sign() <= 0 {
		return 0
	}
	return proofbound.RatSqrtDown(q)
}

// lenUp bounds |v| from above over a box.
func lenUp(v proofbound.IvVec3) float64 { return sqrtUp(proofbound.IvVec3NormSq(v).Hi) }

// turnIv encloses n·((a − o) × (b − o)): positive when b lies after a about o, turning positively about n.
func (fr *cornerFrame) turnIv(o, a, b proofbound.IvVec3) proofbound.RatInterval {
	return proofbound.IvVec3Dot(fr.nIv, proofbound.IvVec3Cross(proofbound.IvVec3Sub(a, o), proofbound.IvVec3Sub(b, o)))
}

// turn is turnIv for exact points.
func (fr *cornerFrame) turn(o, a, b [3]*big.Rat) int {
	return ratDot(fr.n, ratCross(ratSub(a, o), ratSub(b, o))).Sign()
}

func ratLess(x *big.Rat, f float64) bool { return x.Cmp(floatRat(f)) < 0 }

func ratMore(x *big.Rat, f float64) bool { return x.Cmp(floatRat(f)) > 0 }

// meet encloses the two points where circle f meets the circle in the plane about o of radius r, each by the segment
// mid ± s·perp over the rational bounds of s, the one before the other about circle f's centre first. It answers false
// unless the circles meet in two points on o's side of the centre.
func (fr *cornerFrame) meet(f int, o [3]*big.Rat, r *big.Rat) ([2][2][3]*big.Rat, bool) {
	d := ratSub(o, fr.c[f])
	d2 := ratDot(d, d)
	if d2.Sign() == 0 {
		return [2][2][3]*big.Rat{}, false
	}
	bigR2 := new(big.Rat).Mul(fr.r[f], fr.r[f])
	k := new(big.Rat).Add(new(big.Rat).Sub(bigR2, new(big.Rat).Mul(r, r)), d2)
	k.Quo(k, new(big.Rat).Mul(big.NewRat(2, 1), d2))
	h2 := new(big.Rat).Sub(bigR2, new(big.Rat).Mul(new(big.Rat).Mul(k, k), d2))
	if k.Sign() <= 0 || h2.Sign() <= 0 {
		return [2][2][3]*big.Rat{}, false
	}
	// perp lies in the plane and turns positively from d, so mid + s·perp comes after mid − s·perp about the centre
	// when k is positive: (k·d − s·perp) × (k·d + s·perp) = 2ks·(d × perp).
	perp := ratCross(fr.n, d)
	q := new(big.Rat).Quo(h2, ratDot(perp, perp))
	lo, hi := floatRat(sqrtDown(q)), floatRat(sqrtUp(q))
	mid := ratAdd(fr.c[f], ratScale(d, k))
	neg := func(x *big.Rat) *big.Rat { return new(big.Rat).Neg(x) }
	return [2][2][3]*big.Rat{
		{ratAdd(mid, ratScale(perp, neg(hi))), ratAdd(mid, ratScale(perp, neg(lo)))},
		{ratAdd(mid, ratScale(perp, lo)), ratAdd(mid, ratScale(perp, hi))},
	}, true
}

// segDist2 is the exact squared distance from v to the segment (a, b).
func segDist2(v, a, b [3]*big.Rat) *big.Rat {
	ab, av := ratSub(b, a), ratSub(v, a)
	l2 := ratDot(ab, ab)
	t := new(big.Rat)
	if l2.Sign() > 0 {
		t.Quo(ratDot(av, ab), l2)
		if t.Sign() < 0 {
			t.SetInt64(0)
		} else if t.Cmp(big.NewRat(1, 1)) > 0 {
			t.SetInt64(1)
		}
	}
	w := ratSub(av, ratScale(ab, t))
	return ratDot(w, w)
}

// arcSag bounds, from above, how far an arc of a circle of radius r lies from its chord of length at most l:
// R − √(R² − l²/4), rounded up. A chord of 2R or more answers false.
func arcSag(l, r float64) (float64, bool) {
	if !(l >= 0) || !(r > 0) || math.IsInf(l, 0) || !(l < 2*r) {
		return 0, false
	}
	quarter := proofbound.ProductUpper(l, l) / 4
	rad := down(down(r*r) - up(quarter))
	if !(rad > 0) {
		return 0, false
	}
	return proofbound.DivUpper(quarter, down(r+down(math.Sqrt(rad)))), true
}

// arcCap bounds how far an arc of circle f within a disc of radius rho lies from its chord: the chord is at most 2ρ,
// and R − √(R² − ρ²) ≤ ρ²/R.
func (fr *cornerFrame) arcCap(f int, rho float64) float64 {
	return proofbound.DivUpper(proofbound.ProductUpper(rho, rho), fr.rf[f])
}

// orientIv encloses n·((a − q) × (b − q)), positive when (q, a, b) turns positively about n.
func (fr *cornerFrame) orientIv(q, a, b proofbound.IvVec3) proofbound.RatInterval {
	return fr.turnIv(q, a, b)
}

// fixedHolds is K1 for two fixed points: one interval orientation.
func (fr *cornerFrame) fixedHolds(q, a, b proofbound.IvVec3) bool {
	return fr.orientIv(q, a, b).Lo.Sign() > 0
}

// arcHolds is K1 for an arc of circle f, from ends[0] to ends[1], against the fixed box x: orient(q, P, x), or
// orient(q, x, P) when second is set, for every P on the arc. The orientation is linear in P, so on the chord it is
// least at an end; every point of the arc lies within the arc's cap of the chord, and the gradient is at most
// |n|·|x − q|.
func (fr *cornerFrame) arcHolds(q proofbound.IvVec3, f int, ends [2]proofbound.IvVec3, rho float64,
	x proofbound.IvVec3, second bool) bool {
	var low *big.Rat
	for _, e := range ends {
		o := fr.orientIv(q, e, x)
		if second {
			o = fr.orientIv(q, x, e)
		}
		if low == nil || o.Lo.Cmp(low) < 0 {
			low = o.Lo
		}
	}
	grad := proofbound.ProductUpper(fr.nLen, lenUp(proofbound.IvVec3Sub(x, q)))
	return ratMore(low, proofbound.ProductUpper(grad, fr.arcCap(f, rho)))
}

// discHolds is K1 by the disc bound: a true point within ra of every point of a and within rb of every point of b
// changes orient(q, a, b) by at most |n|·(ra·|b − q| + rb·|a − q| + ra·rb).
func (fr *cornerFrame) discHolds(q, a proofbound.IvVec3, ra float64, b proofbound.IvVec3, rb float64) bool {
	slack := proofbound.ProductUpper(fr.nLen, proofbound.AbsSumUpper(
		proofbound.ProductUpper(ra, lenUp(proofbound.IvVec3Sub(b, q))),
		proofbound.ProductUpper(rb, lenUp(proofbound.IvVec3Sub(a, q))),
		proofbound.ProductUpper(ra, rb)))
	return ratMore(fr.orientIv(q, a, b).Lo, slack)
}

// secantHolds is K1 for two arcs of one circle, a's from aw[0] to aw[1] and b's from bw[0] to bw[1], whose true points
// keep the held order: after is set when b's true point comes after a's about the centre. With Δ the angle from a's
// point to b's and θm their mean angle, orient(q, P_a, P_b) = |n|·2R·sin(Δ/2)·(R·cos(Δ/2) − (q − C)·n(θm)), n(θ) the
// unit radial.
//
// When b comes after, 0 ≤ Δ ≤ Δmax, the angle from aw[0] to bw[1], so it suffices that (q − C)·u < R·cos(Δmax/2) for
// every unit u between the mean directions of the arcs' first ends and of their last ends, D0 = aw[0] + bw[0] − 2C and
// D1 = aw[1] + bw[1] − 2C. R·cos(Δmax/2) is the distance from C to the middle of the chord (aw[0], bw[1]). The largest
// (q − C)·u is |q − C| when q's direction lies between D0 and D1, and otherwise at D0 or D1.
//
// When b comes before, Δ < 0, and it suffices that (q − C)·u > R for every such u: q lies beyond the tangent of the
// circle at every mean direction. Both ends then read positive, so the least value is at an end.
func (fr *cornerFrame) secantHolds(q [3]*big.Rat, f int, aw, bw [2]proofbound.IvVec3, after bool) bool {
	c := fr.cIv[f]
	w := pointIv(ratSub(q, fr.c[f]))
	two := proofbound.PointInterval(big.NewRat(2, 1))
	dir := func(x, y proofbound.IvVec3) proofbound.IvVec3 {
		return proofbound.IvVec3Sub(proofbound.IvVec3Add(x, y), proofbound.IvVec3Mul(c, two))
	}
	d := [2]proofbound.IvVec3{dir(aw[0], bw[0]), dir(aw[1], bw[1])}
	zero := pointIv([3]*big.Rat{new(big.Rat), new(big.Rat), new(big.Rat)})
	if !after {
		// b before a: the arc from bw[0] to aw[1] is less than a quarter turn.
		first, last := proofbound.IvVec3Sub(bw[0], c), proofbound.IvVec3Sub(aw[1], c)
		if fr.turnIv(zero, first, last).Lo.Sign() <= 0 || proofbound.IvVec3Dot(first, last).Lo.Sign() <= 0 ||
			proofbound.IvVec3Dot(d[0], d[1]).Lo.Sign() <= 0 {
			return false
		}
		r2 := new(big.Rat).Mul(fr.r[f], fr.r[f])
		for _, di := range d {
			t := proofbound.IvVec3Dot(w, di).Lo
			if t.Sign() <= 0 {
				return false
			}
			if new(big.Rat).Mul(t, t).Cmp(new(big.Rat).Mul(r2, proofbound.IvVec3NormSq(di).Hi)) <= 0 {
				return false
			}
		}
		return true
	}
	first, last := proofbound.IvVec3Sub(aw[0], c), proofbound.IvVec3Sub(bw[1], c)
	if fr.turnIv(zero, first, last).Lo.Sign() <= 0 || proofbound.IvVec3Dot(first, last).Lo.Sign() <= 0 {
		return false
	}
	half := proofbound.PointInterval(big.NewRat(1, 2))
	s2 := proofbound.IvVec3NormSq(proofbound.IvVec3Mul(proofbound.IvVec3Add(first, last), half)).Lo
	between := fr.turnIv(zero, d[0], w).Hi.Sign() >= 0 && fr.turnIv(zero, w, d[1]).Hi.Sign() >= 0
	if between {
		return proofbound.IvVec3NormSq(w).Hi.Cmp(s2) < 0
	}
	for _, di := range d {
		t := proofbound.IvVec3Dot(w, di).Hi
		if t.Sign() <= 0 {
			continue
		}
		if new(big.Rat).Mul(t, t).Cmp(new(big.Rat).Mul(s2, proofbound.IvVec3NormSq(di).Lo)) >= 0 {
			return false
		}
	}
	return true
}
