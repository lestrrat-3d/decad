package turnedoutline

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// maxLensPairs caps the rectangle pairs one volume reading of parts on two parallel lines sums.
const maxLensPairs = 64

// sq is v².
func sq(v *big.Rat) *big.Rat { return new(big.Rat).Mul(v, v) }

// radii are the sum and the difference of two radii.
func radii(a, b float64) (*big.Rat, *big.Rat) {
	ra, rb := proof.FloatRat(a), proof.FloatRat(b)
	return new(big.Rat).Add(ra, rb), new(big.Rat).Sub(ra, rb)
}

// planar encloses the distance, across the axes, between the annulus p0..p1 and the annulus q0..q1 whose centres lie the
// square root of d2 apart. It answers zero exactly where the two closures meet, and false where the enclosure of a
// distance above zero does not stay above it.
func planar(p, q rect, d2 *big.Rat) (proofbound.RatInterval, bool) {
	root, ok := proofbound.SqrtFixed(d2)
	if !ok {
		return proofbound.RatInterval{}, false
	}
	var gap proofbound.RatInterval
	outer, _ := radii(p.r1, q.r1)
	_, inQ := radii(p.r0, q.r1) // p's bore less q's outer disc
	_, inP := radii(q.r0, p.r1)
	switch {
	case d2.Cmp(sq(outer)) > 0:
		gap = proofbound.IntervalSub(root, proofbound.PointInterval(outer))
	case inQ.Sign() > 0 && d2.Cmp(sq(inQ)) < 0:
		gap = proofbound.IntervalSub(proofbound.PointInterval(inQ), root)
	case inP.Sign() > 0 && d2.Cmp(sq(inP)) < 0:
		gap = proofbound.IntervalSub(proofbound.PointInterval(inP), root)
	default:
		return proofbound.PointInterval(new(big.Rat)), true
	}
	return gap, gap.Lo.Sign() > 0
}

// shares reports that the two annuli share area.
func shares(p, q rect, d2 *big.Rat) bool {
	outer, _ := radii(p.r1, q.r1)
	_, inQ := radii(p.r0, q.r1)
	_, inP := radii(q.r0, p.r1)
	return d2.Cmp(sq(outer)) < 0 && !(inQ.Sign() >= 0 && d2.Cmp(sq(inQ)) <= 0) &&
		!(inP.Sign() >= 0 && d2.Cmp(sq(inP)) <= 0)
}

// lens encloses the area two discs of radius r and s share, their centres the square root of d2 apart. The half angle
// each disc's chord subtends is the angle of (d2 + r² − s², √K), with K = ((r+s)² − d2)(d2 − (r−s)²), and the area is
// r²α + s²β − √K/2.
func lens(r, s float64, d2 *big.Rat) (proofbound.RatInterval, bool) {
	none := proofbound.PointInterval(new(big.Rat))
	outer, inner := radii(r, s)
	if r == 0 || s == 0 || d2.Cmp(sq(outer)) >= 0 {
		return none, true
	}
	r2, s2 := sq(proof.FloatRat(r)), sq(proof.FloatRat(s))
	if d2.Cmp(sq(inner)) <= 0 {
		least := r2
		if s2.Cmp(r2) < 0 {
			least = s2
		}
		return proofbound.IntervalScale(proofbound.Interval(proofbound.PiLower, proofbound.PiUpper), least), true
	}
	k := new(big.Rat).Mul(new(big.Rat).Sub(sq(outer), d2), new(big.Rat).Sub(d2, sq(inner)))
	root, ok := proofbound.SqrtFixed(k)
	if !ok {
		return none, false
	}
	// angle encloses atan2(y, x) over y in root, which moves one way in y for a fixed x.
	angle := func(x *big.Rat) proofbound.RatInterval {
		a, b := proofbound.Atan2Interval(root.Lo, x, false), proofbound.Atan2Interval(root.Hi, x, false)
		lo, hi := a.Lo, a.Hi
		if b.Lo.Cmp(lo) < 0 {
			lo = b.Lo
		}
		if b.Hi.Cmp(hi) > 0 {
			hi = b.Hi
		}
		return proofbound.Interval(lo, hi)
	}
	alpha := angle(new(big.Rat).Sub(new(big.Rat).Add(d2, r2), s2))
	beta := angle(new(big.Rat).Sub(new(big.Rat).Add(d2, s2), r2))
	area := proofbound.IntervalAdd(proofbound.IntervalScale(alpha, r2), proofbound.IntervalScale(beta, s2))
	return proofbound.IntervalSub(area, proofbound.IntervalScale(root, big.NewRat(1, 2))), true
}

// lensVolume encloses the volume two parts on parallel lines share, in their records' coordinates: over every rectangle
// pair, the area the two annuli share times the height the two spans share.
func lensVolume(budget *proofbound.WorkBudget, x, y []rect, d2 *big.Rat) (proofbound.RatInterval, bool, error) {
	total := proofbound.PointInterval(new(big.Rat))
	for _, p := range x {
		for _, q := range y {
			h := new(big.Rat).Sub(proof.FloatRat(min(p.z1, q.z1)), proof.FloatRat(max(p.z0, q.z0)))
			if h.Sign() <= 0 || !shares(p, q, d2) {
				continue
			}
			area := proofbound.PointInterval(new(big.Rat))
			for _, term := range [4]struct {
				r, s float64
				sign int64
			}{{p.r1, q.r1, 1}, {p.r0, q.r1, -1}, {p.r1, q.r0, -1}, {p.r0, q.r0, 1}} {
				if err := budget.Step(); err != nil {
					return total, false, err
				}
				a, ok := lens(term.r, term.s, d2)
				if !ok {
					return total, false, nil
				}
				area = proofbound.IntervalAdd(area, proofbound.IntervalScale(a, big.NewRat(term.sign, 1)))
			}
			total = proofbound.IntervalAdd(total, proofbound.IntervalScale(area, h))
		}
	}
	return total, true, nil
}
