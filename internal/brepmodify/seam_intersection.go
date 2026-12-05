package brepmodify

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// seamPoint and seamBox hold exact rational points and rational enclosures of
// algebraic points. The seam junction check refuses an undecided comparison.
type seamPoint struct{ x, y *big.Rat }
type seamBox struct{ x, y ivl }

type seamArc struct {
	c, start, end seamPoint
	r2            *big.Rat
	reverse       bool
}

func seamRat(f float64) (*big.Rat, bool) { return proofbound.RatOf(f) }

func seamPointOf(p sectionrecord.Point2) (seamPoint, bool) {
	x, a := seamRat(p.U)
	y, b := seamRat(p.V)
	return seamPoint{x, y}, a && b
}

func seamPointSub(a, b seamPoint) seamPoint {
	return seamPoint{new(big.Rat).Sub(a.x, b.x), new(big.Rat).Sub(a.y, b.y)}
}

func seamPointAdd(a, b seamPoint) seamPoint {
	return seamPoint{new(big.Rat).Add(a.x, b.x), new(big.Rat).Add(a.y, b.y)}
}

func seamPointMul(a seamPoint, k *big.Rat) seamPoint {
	return seamPoint{new(big.Rat).Mul(a.x, k), new(big.Rat).Mul(a.y, k)}
}

func seamPointDot(a, b seamPoint) *big.Rat {
	return new(big.Rat).Add(new(big.Rat).Mul(a.x, b.x), new(big.Rat).Mul(a.y, b.y))
}

func seamBoxPoint(p seamPoint) seamBox    { return seamBox{ivPoint(p.x), ivPoint(p.y)} }
func seamBoxAdd(a, b seamBox) seamBox     { return seamBox{a.x.add(b.x), a.y.add(b.y)} }
func seamBoxSub(a, b seamBox) seamBox     { return seamBox{a.x.sub(b.x), a.y.sub(b.y)} }
func seamBoxMul(a seamBox, k ivl) seamBox { return seamBox{a.x.mul(k), a.y.mul(k)} }
func seamBoxDot(a, b seamBox) ivl         { return a.x.mul(b.x).add(a.y.mul(b.y)) }
func seamBoxCross(a, b seamBox) ivl       { return a.x.mul(b.y).sub(a.y.mul(b.x)) }

func seamSign(a ivl) (int, bool) {
	if a.lo.Sign() > 0 {
		return 1, true
	}
	if a.hi.Sign() < 0 {
		return -1, true
	}
	if a.lo.Sign() == 0 && a.hi.Sign() == 0 {
		return 0, true
	}
	return 0, false
}

// seamSqrt encloses a square root at a fixed 256-bit dyadic scale. Unlike a
// float-width enclosure this distinguishes the near-tangent carrier roots.
func seamSqrt(a ivl) (ivl, bool) {
	if a.lo.Sign() < 0 {
		return ivl{}, false
	}
	bound := func(q *big.Rat, upper bool) *big.Rat {
		n := new(big.Int).Lsh(new(big.Int).Set(q.Num()), 512)
		n.Quo(n, q.Denom())
		k := new(big.Int).Sqrt(n)
		d := new(big.Int).Lsh(big.NewInt(1), 256)
		r := new(big.Rat).SetFrac(k, d)
		if upper && new(big.Rat).Mul(r, r).Cmp(q) != 0 {
			k = new(big.Int).Add(k, big.NewInt(1))
			r = new(big.Rat).SetFrac(k, d)
		}
		return r
	}
	return ivl{bound(a.lo, false), bound(a.hi, true)}, true
}

// seamArcOf admits only whole arcs. radius2, when non-nil, is the exact
// denoted source carrier's squared radius; nil uses the emitted arc's radius.
func seamArcOf(a sectionrecord.ArcSeg, radius2 *big.Rat) (seamArc, bool) {
	c, okc := seamPointOf(a.Center)
	s, oks := seamPointOf(a.Start)
	e, oke := seamPointOf(a.End)
	if !okc || !oks || !oke || !((a.TStart == 0 && a.TEnd == 1) || (a.TStart == 1 && a.TEnd == 0)) {
		return seamArc{}, false
	}
	if radius2 == nil {
		v := seamPointSub(s, c)
		radius2 = seamPointDot(v, v)
	}
	if radius2.Sign() <= 0 {
		return seamArc{}, false
	}
	return seamArc{c: c, start: s, end: e, r2: radius2, reverse: a.TStart == 1}, true
}

// endpoint returns the exact point when it is rational; otherwise the
// returned box encloses the circle point on the recorded field's bearing.
func (a seamArc) endpoint(start bool) (seamBox, *seamPoint, bool) {
	p := a.end
	if start {
		p = a.start
	}
	v := seamPointSub(p, a.c)
	v2 := seamPointDot(v, v)
	if v2.Sign() <= 0 {
		return seamBox{}, nil, false
	}
	if v2.Cmp(a.r2) == 0 {
		return seamBoxPoint(p), &p, true
	}
	scale, ok := seamSqrt(ivPoint(new(big.Rat).Quo(a.r2, v2)))
	if !ok {
		return seamBox{}, nil, false
	}
	return seamBoxAdd(seamBoxPoint(a.c), seamBoxMul(seamBoxPoint(v), scale)), nil, true
}

// contains reports whether p's bearing is strictly inside the arc's natural
// CCW sweep. A root on or indistinguishable from an endpoint is undecided.
func (a seamArc) contains(p seamBox) (bool, bool) {
	s := seamBoxPoint(seamPointSub(a.start, a.c))
	e := seamBoxPoint(seamPointSub(a.end, a.c))
	v := seamBoxSub(p, seamBoxPoint(a.c))
	half := func(w seamBox) (int, bool) {
		sign, ok := seamSign(seamBoxCross(s, w))
		if !ok {
			return 0, false
		}
		if sign == 0 {
			along, ok := seamSign(seamBoxDot(s, w))
			if !ok || along == 0 {
				return 0, false
			}
			if along > 0 {
				return 0, true
			}
			return 1, true
		}
		if sign > 0 {
			return 0, true
		}
		return 1, true
	}
	hv, okv := half(v)
	he, oke := half(e)
	if !okv || !oke {
		return false, false
	}
	if cross, ok := seamSign(seamBoxCross(s, v)); !ok {
		return false, false
	} else if cross == 0 {
		along, known := seamSign(seamBoxDot(s, v))
		if !known || along >= 0 {
			return false, false
		}
	}
	if hv != he {
		return hv < he, true
	}
	sign, ok := seamSign(seamBoxCross(v, e))
	return sign > 0, ok && sign != 0
}

// seamRoots isolates the intersections of two rational circle carriers.
func seamRoots(a, b seamArc) ([]seamBox, bool) {
	d := seamPointSub(b.c, a.c)
	d2 := seamPointDot(d, d)
	if d2.Sign() == 0 {
		return nil, false
	}
	x := new(big.Rat).Sub(new(big.Rat).Add(d2, a.r2), b.r2)
	disc := new(big.Rat).Sub(new(big.Rat).Mul(big.NewRat(4, 1), new(big.Rat).Mul(d2, a.r2)), new(big.Rat).Mul(x, x))
	if disc.Sign() < 0 {
		return nil, true
	}
	den := new(big.Rat).Mul(big.NewRat(2, 1), d2)
	base := seamBoxAdd(seamBoxPoint(a.c), seamBoxMul(seamBoxPoint(d), ivPoint(new(big.Rat).Quo(x, den))))
	if disc.Sign() == 0 {
		return []seamBox{base}, true
	}
	h, ok := seamSqrt(ivPoint(disc))
	if !ok {
		return nil, false
	}
	h, ok = h.quo(ivPoint(den))
	if !ok {
		return nil, false
	}
	perp := seamBox{ivPoint(new(big.Rat).Neg(d.y)), ivPoint(d.x)}
	delta := seamBoxMul(perp, h)
	return []seamBox{seamBoxAdd(base, delta), seamBoxSub(base, delta)}, true
}

// seamChordClear solves for the other intersection of a closing chord with
// the circle at its anchored end, and checks the directed arc range.
func seamChordClear(anchor, end seamBox, circle seamArc) bool {
	d := seamBoxSub(end, anchor)
	d2 := seamBoxDot(d, d)
	if s, ok := seamSign(d2); !ok || s <= 0 {
		return false
	}
	t := seamBoxDot(seamBoxSub(anchor, seamBoxPoint(circle.c)), d).mul(ivPoint(big.NewRat(-2, 1)))
	t, ok := t.quo(d2)
	if !ok {
		return false
	}
	if t.hi.Sign() < 0 || t.lo.Cmp(big.NewRat(1, 1)) > 0 {
		return true
	}
	if t.lo.Sign() <= 0 || t.hi.Cmp(big.NewRat(1, 1)) >= 0 {
		return false
	}
	p := seamBoxAdd(anchor, seamBoxMul(d, t))
	inside, decided := circle.contains(p)
	return decided && !inside
}

// seamAdjacentClear admits a pair only when the arcs and their closing chord
// have no extra contact. The caller supplies the actual recorded or denoted
// circular carriers and invokes it on every changed junction.
func seamAdjacentClear(budget *proofbound.WorkBudget, a, b seamArc) (bool, error) {
	if err := budget.Step(); err != nil {
		return false, err
	}
	p, pr, okp := a.endpoint(a.reverse)
	q, qr, okq := b.endpoint(!b.reverse)
	if !okp || !okq {
		return false, nil
	}
	shared := pr != nil && qr != nil && pr.x.Cmp(qr.x) == 0 && pr.y.Cmp(qr.y) == 0
	axis := seamPointSub(b.c, a.c)
	roots, ok := seamRoots(a, b)
	if !ok {
		return false, nil
	}
	if shared {
		if len(roots) == 0 {
			return false, nil
		}
		if len(roots) == 1 {
			return true, nil
		}
		v := seamPointSub(*pr, a.c)
		k := new(big.Rat).Quo(new(big.Rat).Mul(big.NewRat(2, 1), seamPointDot(v, axis)), seamPointDot(axis, axis))
		other := seamPointAdd(a.c, seamPointSub(seamPointMul(axis, k), v))
		insideA, decidedA := a.contains(seamBoxPoint(other))
		insideB, decidedB := b.contains(seamBoxPoint(other))
		return (decidedA && !insideA) || (decidedB && !insideB), nil
	}
	for _, root := range roots {
		insideA, decidedA := a.contains(root)
		insideB, decidedB := b.contains(root)
		if (decidedA && !insideA) || (decidedB && !insideB) {
			continue
		}
		if !decidedA || !decidedB || (insideA && insideB) {
			return false, nil
		}
	}
	return seamChordClear(p, q, a) && seamChordClear(q, p, b), nil
}
