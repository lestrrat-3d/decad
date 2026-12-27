package brepgeom

import (
	"math"
	"math/big"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/units"
)

// exactCarrier is a segment's carrier over exact rationals: a line
// n·x = c through the recorded endpoints, or a circle about its recorded
// centre with the squared radius it denotes.
type exactCarrier struct {
	line       bool
	nu, nv, c  *big.Rat
	cu, cv, r2 *big.Rat
}

// carrierOf states seg's carrier exactly: a line's support through its
// recorded Start and End, a circle's recorded radius squared, an arc's
// squared distance from its centre to its Start (the radius it denotes). It
// reports false for any other kind, a line whose endpoints coincide, or a
// field that is not finite.
func carrierOf(seg sectionrecord.CurveSegment) (exactCarrier, bool) {
	switch s := seg.(type) {
	case sectionrecord.LineSeg:
		su, sv, eu, ev := rat(s.Start.U), rat(s.Start.V), rat(s.End.U), rat(s.End.V)
		if su == nil || sv == nil || eu == nil || ev == nil {
			return exactCarrier{}, false
		}
		du, dv := new(big.Rat).Sub(eu, su), new(big.Rat).Sub(ev, sv)
		if du.Sign() == 0 && dv.Sign() == 0 {
			return exactCarrier{}, false
		}
		nu, nv := new(big.Rat).Neg(dv), du
		c := new(big.Rat).Add(new(big.Rat).Mul(nu, su), new(big.Rat).Mul(nv, sv))
		return exactCarrier{line: true, nu: nu, nv: nv, c: c}, true
	case sectionrecord.CircleSeg:
		r, err := s.Radius.In(units.Millimeter)
		if err != nil {
			return exactCarrier{}, false
		}
		cu, cv, rr := rat(s.Center.U), rat(s.Center.V), rat(r)
		if cu == nil || cv == nil || rr == nil {
			return exactCarrier{}, false
		}
		return exactCarrier{cu: cu, cv: cv, r2: rr.Mul(rr, rr)}, true
	case sectionrecord.ArcSeg:
		cu, cv, su, sv := rat(s.Center.U), rat(s.Center.V), rat(s.Start.U), rat(s.Start.V)
		if cu == nil || cv == nil || su == nil || sv == nil {
			return exactCarrier{}, false
		}
		du, dv := su.Sub(su, cu), sv.Sub(sv, cv)
		return exactCarrier{cu: cu, cv: cv, r2: du.Add(du.Mul(du, du), dv.Mul(dv, dv))}, true
	}
	return exactCarrier{}, false
}

func rat(x float64) *big.Rat { return proofarith.FloatRat(x) }

// SameCarrier reports whether a and b lie on one carrier, stated exactly: two
// lines on one support, or two circular segments about one centre with one
// squared radius. Such a junction names no crossing.
func SameCarrier(a, b sectionrecord.CurveSegment) bool {
	ca, okA := carrierOf(a)
	cb, okB := carrierOf(b)
	if !okA || !okB || ca.line != cb.line {
		return false
	}
	if ca.line {
		// n_a ∥ n_b and the supports share a point: n_a × n_b = 0 and
		// c_a·n_b = c_b·n_a componentwise.
		cross := new(big.Rat).Sub(new(big.Rat).Mul(ca.nu, cb.nv), new(big.Rat).Mul(ca.nv, cb.nu))
		if cross.Sign() != 0 {
			return false
		}
		return new(big.Rat).Mul(ca.c, cb.nu).Cmp(new(big.Rat).Mul(cb.c, ca.nu)) == 0 &&
			new(big.Rat).Mul(ca.c, cb.nv).Cmp(new(big.Rat).Mul(cb.c, ca.nv)) == 0
	}
	return ca.cu.Cmp(cb.cu) == 0 && ca.cv.Cmp(cb.cv) == 0 && ca.r2.Cmp(cb.r2) == 0
}

// CrossingOffsetUpper is a proven upper bound on the distance from p to the
// crossing of a's and b's carriers that p names (agent-docs/prism-boolean-design.md Part G
// §5): the point where two fragments of a boolean's arrangement meet is that
// crossing, and a walked or keyed float placed there sits off it by the cut
// parameter's own error, which far from the plane origin is about the
// coordinates' rounding rather than the cut allowance δ_cut. Every quantity is
// an exact rational over the recorded floats, and only square roots are
// rounded, each in the direction that enlarges the bound.
//
// Two lines cross at one exact rational point, and the bound is p's distance
// from it. A line crosses a circle where the line's points lie at
// a = ±√b along it from the centre's foot, b = R² − h² with h the centre's
// distance from the line. p's own foot on the line lies at a, so p is
//
//	|e|/|n|  +  |a² − b| / (a + √b)
//
// from the crossing on its side, e = n·p − c its offset from the line n·x = c.
// Two circles cross on their radical line,
// 2(C₂ − C₁)·x = R₁² − R₂² + |C₂|² − |C₁|², which is exact, so they take the
// line arm against the first circle. Where p's foot lies within twice that
// bound of the centre's foot, the side it names is not decided, and the bound
// covers the far crossing too: a + √b.
//
// A pair with no crossing to measure against — two parallel lines, one circle
// twice, two concentric circles, a line that misses its circle (b < 0) — and a
// bound that cannot be stated answer +Inf, which the caller refuses on. A p
// exactly at the crossing answers 0.
func CrossingOffsetUpper(a, b sectionrecord.CurveSegment, p sectionrecord.Point2) float64 {
	ca, okA := carrierOf(a)
	cb, okB := carrierOf(b)
	pu, pv := rat(p.U), rat(p.V)
	if !okA || !okB || pu == nil || pv == nil {
		return math.Inf(1)
	}
	switch {
	case ca.line && cb.line:
		return lineLineOffset(ca, cb, pu, pv)
	case ca.line:
		return lineCircleOffset(ca, cb, pu, pv)
	case cb.line:
		return lineCircleOffset(cb, ca, pu, pv)
	}
	radical, ok := radicalLine(ca, cb)
	if !ok {
		return math.Inf(1)
	}
	return lineCircleOffset(radical, ca, pu, pv)
}

// RadialOffsetUpper bounds p's distance from the circle a segment denotes, |d² − R²| / (d + R) ≤ |d² − R²| / R. It is zero
// where p lies on that circle exactly, and for a line. +Inf where the segment states no carrier.
func RadialOffsetUpper(seg sectionrecord.CurveSegment, p sectionrecord.Point2) float64 {
	c, ok := carrierOf(seg)
	pu, pv := rat(p.U), rat(p.V)
	if !ok || pu == nil || pv == nil {
		return math.Inf(1)
	}
	if c.line {
		return 0
	}
	du, dv := pu.Sub(pu, c.cu), pv.Sub(pv, c.cv)
	gap := du.Add(du.Mul(du, du), dv.Mul(dv, dv))
	gap.Sub(gap, c.r2)
	if gap.Sign() == 0 {
		return 0
	}
	r := proofarith.FloatRat(proofbound.RatSqrtDown(c.r2))
	if r == nil || r.Sign() <= 0 {
		return math.Inf(1)
	}
	return proofbound.RatFloatUp(gap.Quo(gap.Abs(gap), r))
}

// ExactCrossing is the crossing of a's and b's carriers on the side p names, where one of them is a circle and that
// crossing is a pair of floats exactly (agent-docs/prism-boolean-design.md Part G §5 "Exact crossings"). The two crossings
// lie at ±√b from the foot of the circle's centre on the line, or on the radical line of two circles, so they are
// rational only where √b over the line's length is. ok is false for every other crossing, for a tangency, and for a p
// level with the foot. It decides nothing about p: the caller has proven which side the crossing p stands for is on.
func ExactCrossing(a, b sectionrecord.CurveSegment, p sectionrecord.Point2) (at sectionrecord.Point2, apart float64, ok bool) {
	l, okA := carrierOf(a)
	k, okB := carrierOf(b)
	pu, pv := rat(p.U), rat(p.V)
	if !okA || !okB || pu == nil || pv == nil || l.line && k.line {
		return sectionrecord.Point2{}, 0, false
	}
	switch {
	case k.line:
		l, k = k, l
	case !l.line:
		radical, ok := radicalLine(l, k)
		if !ok {
			return sectionrecord.Point2{}, 0, false
		}
		l, k = radical, l
	}
	n2 := new(big.Rat).Add(new(big.Rat).Mul(l.nu, l.nu), new(big.Rat).Mul(l.nv, l.nv))
	if n2.Sign() == 0 {
		return sectionrecord.Point2{}, 0, false
	}
	// h = (n·C − c)/|n|², so the foot is C − h·n and the crossings are the foot ± w·(−n_v, n_u) with w² = R²/|n|² − h².
	h := new(big.Rat).Add(new(big.Rat).Mul(l.nu, k.cu), new(big.Rat).Mul(l.nv, k.cv))
	h.Quo(h.Sub(h, l.c), n2)
	w2 := new(big.Rat).Quo(k.r2, n2)
	w, ok := proofarith.RatSqrtExact(w2.Sub(w2, new(big.Rat).Mul(h, h)))
	if !ok || w.Sign() == 0 {
		return sectionrecord.Point2{}, 0, false
	}
	// The chord between the two crossings is 2w·|n|.
	apart = 2 * proofbound.RatSqrtDown(new(big.Rat).Mul(n2, new(big.Rat).Mul(w, w)))
	side := new(big.Rat).Sub(
		new(big.Rat).Mul(l.nu, new(big.Rat).Sub(pv, k.cv)),
		new(big.Rat).Mul(l.nv, new(big.Rat).Sub(pu, k.cu)),
	)
	switch side.Sign() {
	case 0:
		return sectionrecord.Point2{}, 0, false
	case -1:
		w.Neg(w)
	}
	u := new(big.Rat).Sub(k.cu, new(big.Rat).Mul(h, l.nu))
	v := new(big.Rat).Sub(k.cv, new(big.Rat).Mul(h, l.nv))
	u.Sub(u, new(big.Rat).Mul(w, l.nv))
	v.Add(v, new(big.Rat).Mul(w, l.nu))
	fu, exactU := u.Float64()
	fv, exactV := v.Float64()
	return sectionrecord.Point2{U: fu, V: fv}, apart, exactU && exactV
}

// radicalLine is the line through the crossings of two circles: n = 2(C₂ − C₁), c = R₁² − R₂² + |C₂|² − |C₁|². It is
// false for one centre.
func radicalLine(a, b exactCarrier) (exactCarrier, bool) {
	nu, nv := new(big.Rat).Sub(b.cu, a.cu), new(big.Rat).Sub(b.cv, a.cv)
	if nu.Sign() == 0 && nv.Sign() == 0 {
		return exactCarrier{}, false
	}
	two := big.NewRat(2, 1)
	nu.Mul(nu, two)
	nv.Mul(nv, two)
	c := new(big.Rat).Sub(a.r2, b.r2)
	c.Add(c, new(big.Rat).Add(new(big.Rat).Mul(b.cu, b.cu), new(big.Rat).Mul(b.cv, b.cv)))
	c.Sub(c, new(big.Rat).Add(new(big.Rat).Mul(a.cu, a.cu), new(big.Rat).Mul(a.cv, a.cv)))
	return exactCarrier{line: true, nu: nu, nv: nv, c: c}, true
}

// lineLineOffset is p's distance from the crossing of two lines, rounded up.
func lineLineOffset(a, b exactCarrier, pu, pv *big.Rat) float64 {
	det := new(big.Rat).Sub(new(big.Rat).Mul(a.nu, b.nv), new(big.Rat).Mul(a.nv, b.nu))
	if det.Sign() == 0 {
		return math.Inf(1)
	}
	// Cramer's rule on n_a·x = c_a, n_b·x = c_b.
	xu := new(big.Rat).Sub(new(big.Rat).Mul(a.c, b.nv), new(big.Rat).Mul(b.c, a.nv))
	xu.Quo(xu, det)
	xv := new(big.Rat).Sub(new(big.Rat).Mul(a.nu, b.c), new(big.Rat).Mul(b.nu, a.c))
	xv.Quo(xv, det)
	du, dv := xu.Sub(xu, pu), xv.Sub(xv, pv)
	return finiteOrInf(proofbound.RatSqrtUp(du.Add(du.Mul(du, du), dv.Mul(dv, dv))))
}

// lineCircleOffset is p's distance from the crossing of line l with circle k
// on the side of k's centre that p names, rounded up (CrossingOffsetUpper).
func lineCircleOffset(l, k exactCarrier, pu, pv *big.Rat) float64 {
	n2 := new(big.Rat).Add(new(big.Rat).Mul(l.nu, l.nu), new(big.Rat).Mul(l.nv, l.nv))
	if n2.Sign() == 0 {
		return math.Inf(1)
	}
	dot := func(u, v *big.Rat) *big.Rat {
		return new(big.Rat).Add(new(big.Rat).Mul(l.nu, u), new(big.Rat).Mul(l.nv, v))
	}
	// e = n·p − c, p's offset from the line, times |n|.
	e := new(big.Rat).Sub(dot(pu, pv), l.c)
	across := proofbound.RatSqrtUp(new(big.Rat).Quo(new(big.Rat).Mul(e, e), n2))
	// h·|n| = n·C − c; b = R² − h².
	h := new(big.Rat).Sub(dot(k.cu, k.cv), l.c)
	b := new(big.Rat).Sub(k.r2, new(big.Rat).Quo(new(big.Rat).Mul(h, h), n2))
	if b.Sign() < 0 {
		return math.Inf(1)
	}
	// a·|n| = t·(p − C) along the line's direction t = (−n_v, n_u).
	s := new(big.Rat).Sub(
		new(big.Rat).Mul(l.nu, new(big.Rat).Sub(pv, k.cv)),
		new(big.Rat).Mul(l.nv, new(big.Rat).Sub(pu, k.cu)),
	)
	a2 := new(big.Rat).Quo(new(big.Rat).Mul(s, s), n2)
	num := new(big.Rat).Sub(a2, b)
	num.Abs(num)
	along := 0.0
	if num.Sign() != 0 {
		aDown, bDown := rat(proofbound.RatSqrtDown(a2)), rat(proofbound.RatSqrtDown(b))
		if aDown == nil || bDown == nil {
			return math.Inf(1)
		}
		den := new(big.Rat).Add(aDown, bDown)
		if den.Sign() <= 0 {
			return math.Inf(1)
		}
		along = proofbound.RatFloatUp(num.Quo(num, den))
		if proofbound.IsNonFinite(along) {
			return math.Inf(1)
		}
		if twice := rat(along); aDown.Cmp(twice.Add(twice, twice)) <= 0 {
			// Too close to the centre's foot to name a side: cover both.
			along = proofbound.AbsSumUpper(proofbound.RatSqrtUp(a2), proofbound.RatSqrtUp(b))
		}
	}
	return finiteOrInf(proofbound.AbsSumUpper(across, along))
}

func finiteOrInf(x float64) float64 {
	if proofbound.IsNonFinite(x) {
		return math.Inf(1)
	}
	return x
}
