package proofbound

import (
	"encoding/binary"
	"math/big"
	"math/bits"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
)

// This file encloses sin(2*pi*t) and cos(2*pi*t) for an exact rational turn t.
// The bounds support circular moments, sweep endpoints, and radial geometry.
//
// The construction works entirely in TURN space rather than angle space, in
// four steps, each its own proof obligation:
//
//  1. Period reduction, exact: f = t - floor(t) over rationals, f in [0, 1).
//     sin/cos of 2*pi*t are unchanged by this reduction.
//  2. Octant reduction, exact: k = floor(8f) (an integer division of
//     rationals), residual s = f - k/8 in [0, 1/8], complement
//     sc = 1/8 - s in [0, 1/8]. The reduction never touches pi — octant
//     boundaries are the rational turns k/8 — so no transcendental
//     comparison and no tolerance enters here.
//  3. First-octant evaluation: for a residual turn u in [0, 1/8] the angle
//     x = 2*pi*u lies in [0, pi/4]. x is enclosed on the fixed-point grid
//     2^-fixedBits by rounding 2*PiLower*u down and 2*PiUpper*u up
//     (FixedFloor/FixedCeil), and TrigFixedSeries evaluates the alternating
//     Maclaurin series at each endpoint with an explicit truncation budget.
//     sin is increasing and cos is decreasing on [0, pi/4], so the interval's
//     own endpoints decide the enclosure.
//  4. Octant symmetry, exact: the first-octant pair is mapped back through
//     the eight sign/swap cases (TurnSinCosInterval's own switch), using s
//     for even k and the complement sc for odd k — odd octants are measured
//     down from the next multiple of pi/2, so they are again a first-octant
//     evaluation.
//
// Arithmetic is fixed-point big.Int, not big.Rat: a big.Rat pays a GCD
// normalization per operation, which is what makes a naive rational series
// far slower at the 2000-bit numerators this scale needs. The fixed-point
// series is the same proof — every step is still an exact integer operation
// with an explicit, charged truncation (TrigFixedSeries's own comment) — at a
// large constant-factor speedup, and TestRdefe02a8c4ab2fa7
// is this file's own measurement of the resulting enclosure, rather than a
// number asserted here. A caller that evaluates many stations in one call reads
// the primitive through TurnTrigMemo, which runs each distinct first-octant
// residual once.

// TrigFixedBits is the fixed-point scale exponent P: the package's shared
// fixed-point grid, every value on it an integer count of 2^-TrigFixedBits.
// This file's TrigFixedSeries and internal/momentregion's AtanSmallInterval both
// evaluate their series on it.
const TrigFixedBits = 200

// TrigSeriesTerms is the number of alternating Maclaurin terms evaluated per
// endpoint. On [0, pi/4] the terms strictly decrease (x^2 <= (pi/4)^2 < 2
// bounds the ratio of consecutive terms below 1 from the first term on), so
// the first OMITTED term is a rigorous remainder bound (the standard
// alternating-series tail bound). TrigFixedSeries computes that held-back
// term itself rather than trusting a hand-derived estimate of its size — see
// its own comment — but the term count still has to be large enough that the
// held-back term is actually small: at x = pi/4, x^(2n+1)/(2n+1)! first
// drops below 2^-TrigFixedBits (~6.22e-61) between n=21 and n=22 (that
// crossing checked independently in Python at 53-bit float precision, ample
// for confirming an order of magnitude). 24 terms — first omitted degree
// 2*24+1 = 49 — clears it with several more orders of margin
// ((pi/4)^49/49! ~ 1.2e-68).
const TrigSeriesTerms = 24

// TrigFixedOne is 1 in fixed-point representation, i.e. 2^TrigFixedBits.
var TrigFixedOne = new(big.Int).Lsh(big.NewInt(1), TrigFixedBits)

// FixedFloor returns floor(q * 2^TrigFixedBits) as a big.Int. big.Int's
// QuoRem truncates toward zero, so a negative remainder (num and den have the
// same sign convention: den is always positive for a big.Rat, so the
// remainder's sign matches q's) means the truncated quotient overshot the
// true floor by one and is corrected down.
func FixedFloor(q *big.Rat) *big.Int {
	num := new(big.Int).Mul(q.Num(), TrigFixedOne)
	quo, rem := new(big.Int), new(big.Int)
	quo.QuoRem(num, q.Denom(), rem)
	if rem.Sign() < 0 {
		quo.Sub(quo, big.NewInt(1))
	}
	return quo
}

// FixedCeil is FixedFloor's outward-rounding mirror.
func FixedCeil(q *big.Rat) *big.Int {
	num := new(big.Int).Mul(q.Num(), TrigFixedOne)
	quo, rem := new(big.Int), new(big.Int)
	quo.QuoRem(num, q.Denom(), rem)
	if rem.Sign() > 0 {
		quo.Add(quo, big.NewInt(1))
	}
	return quo
}

// FixedToRat converts a fixed-point integer back to an exact big.Rat in lowest
// terms; the power-of-two denominator reduces by a shift, not a GCD.
func FixedToRat(v *big.Int) *big.Rat {
	return storeIntDenominator(proofarith.RatFrac(new(big.Rat), v, TrigFixedOne), 1)
}

// TrigFixedSeries evaluates fixed-point sin(x), cos(x) for X representing
// x*2^TrigFixedBits with x in [0, pi/4], returning both together with an
// error budget in units of 2^-TrigFixedBits that bounds |returned-true| from
// ABOVE for both results.
//
// The budget is not a hand-derived estimate of the series remainder — it is
// computed FROM the remainder itself. trigSeries returns, alongside its partial
// sum, the magnitude of the first OMITTED term: one further step of the same
// recurrence, carried out but never folded into the sum. Because term
// magnitudes strictly decrease on [0, pi/4] (TrigSeriesTerms's own comment),
// the alternating-series remainder theorem bounds the true infinite tail of
// EITHER series by that one held-back term — a fact about THIS computation's
// own inputs, not an assumption about how small it is.
//
// The held-back term is itself only approximate — it passed through the same
// truncating steps as every summed term — so it needs its own margin, and so
// does the partial sum. Both are bounded by the SAME per-step accounting.
// Every integer operation is exact except: x2's one Rsh (a fixed <1-unit
// error shared by every step, since x2 is computed once and reused) and,
// per step, one right shift (the product's fixed-point rescale) and one
// divide by the exact-integer divisor — two more <1-unit truncations. Tracking e_k, the
// worst-case error (in units of 2^-TrigFixedBits) in term index k: e_0 = 0
// (term 0 is the untruncated input, x or 1), and since every value in this
// series — x, x2, and every term — has magnitude <=1, multiplying a
// <=1-magnitude quantity with error e by another with its own error adds at
// most that error (not a multiple of it): e_(k+1) <= e_k*1 (x2's <=1
// magnitude carries term_k's error through) + 1*e_x2 (term_k's <=1 magnitude
// carries x2's fixed error through, e_x2<=1) + 1 (the shift's own new
// truncation) + 1 (the divide's own new truncation) = e_k + 3. So e_k <= 3k.
//
// The partial sum folds in terms 0..TrigSeriesTerms-1 through exact
// Add/Sub, so its own error is at most their sum: sum_(k=0)^(n-1) 3k =
// 3n(n-1)/2. The held-back term (index n = TrigSeriesTerms) carries error
// e_n <= 3n on top of its own computed magnitude. Both figures are folded
// into one margin, 3n(n-1)/2 + 3n = 3n(n+1)/2, added to the held-back term's
// own value — the single quantity that actually dominates this budget, being
// many orders above the margin (TrigSeriesTerms's own comment).
func TrigFixedSeries(x *big.Int) (sin, cos, errUnits *big.Int) {
	x2 := new(big.Int).Mul(x, x)
	x2.Rsh(x2, TrigFixedBits) // one truncation, one unit low

	sin, sinRem := trigSeries(x, x2, 2)
	cos, cosRem := trigSeries(TrigFixedOne, x2, 1)

	rem := sinRem
	if cosRem.CmpAbs(rem) > 0 {
		rem = cosRem
	}
	const n = TrigSeriesTerms
	margin := big.NewInt(3 * n * (n + 1) / 2)
	errUnits = new(big.Int).Add(new(big.Int).Abs(rem), margin)
	return sin, cos, errUnits
}

// trigWords is the width of trigSeries' word form. A value of at most one, in
// units of 2^-TrigFixedBits, fits it with room for the partial sum.
const trigWords = 4

// trigSeries evaluates the alternating Maclaurin sum starting at first (x for
// sin, 1 for cos) with successive terms divided by k*(k+1) — (2)(3), (4)(5),
// … for sin; (1)(2), (3)(4), … for cos — which is the fixed-point form of
// dividing by the next two factorial steps. Every iteration updates term to
// the NEXT term after folding the current one into the sum, so once the loop
// exits (TrigSeriesTerms terms summed, indices 0..TrigSeriesTerms-1) term
// already holds term index TrigSeriesTerms — the first OMITTED one — which is
// returned alongside the sum as the series' own remainder proof.
//
// first and x2 lie in [0, 1] in fixed point, TrigFixedSeries's domain: every
// term then fits trigWords words, the terms decrease, and the partial sum
// stays between zero and two, so fixed-width unsigned arithmetic gives the
// integers big.Int would, without allocating.
func trigSeries(first, x2 *big.Int, k uint64) (sum, remainder *big.Int) {
	var term, square, total [trigWords]uint64
	trigLoad(&term, first)
	trigLoad(&square, x2)
	for n := range TrigSeriesTerms {
		var carry uint64
		if n%2 == 0 {
			for i := range total {
				total[i], carry = bits.Add64(total[i], term[i], carry)
			}
		} else {
			for i := range total {
				total[i], carry = bits.Sub64(total[i], term[i], carry)
			}
		}
		var product [2 * trigWords]uint64
		for i := range term {
			var high uint64
			for j := range square {
				hi, lo := bits.Mul64(term[i], square[j])
				lo, c := bits.Add64(lo, product[i+j], 0)
				hi += c
				lo, c = bits.Add64(lo, high, 0)
				product[i+j], high = lo, hi+c
			}
			product[i+trigWords] = high
		}
		divisor, rem := k*(k+1), uint64(0)
		for i := trigWords - 1; i >= 0; i-- {
			const word, shift = TrigFixedBits / 64, TrigFixedBits % 64
			v := product[i+word]>>shift | product[i+word+1]<<(64-shift)
			term[i], rem = bits.Div64(rem, v, divisor)
		}
		k += 2
	}
	return trigStore(&total), trigStore(&term)
}

// trigLoad writes the non-negative v, below 2^(64*trigWords), into dst.
func trigLoad(dst *[trigWords]uint64, v *big.Int) {
	var buf [8 * trigWords]byte
	v.FillBytes(buf[:])
	for i := range dst {
		dst[i] = binary.BigEndian.Uint64(buf[8*(trigWords-1-i):])
	}
}

// trigStore is v as a freshly allocated big.Int.
func trigStore(v *[trigWords]uint64) *big.Int {
	var buf [8 * trigWords]byte
	for i := range v {
		binary.BigEndian.PutUint64(buf[8*(trigWords-1-i):], v[i])
	}
	return new(big.Int).SetBytes(buf[:])
}

// fixedAngle is FixedFloor, or FixedCeil with up, of 2*pi*u for one of pi's
// bounds. The rounding reads only the product's value, so the product is never
// reduced to lowest terms and costs no GCD.
func fixedAngle(pi, u *big.Rat, up bool) *big.Int {
	num := new(big.Int).Mul(pi.Num(), u.Num())
	num.Lsh(num, TrigFixedBits+1)
	den := new(big.Int).Mul(pi.Denom(), u.Denom())
	quo, rem := num.QuoRem(num, den, new(big.Int))
	switch {
	case up && rem.Sign() > 0:
		quo.Add(quo, big.NewInt(1))
	case !up && rem.Sign() < 0:
		quo.Sub(quo, big.NewInt(1))
	}
	return quo
}

// TurnFirstOctantSinCos brackets sin(2*pi*u), cos(2*pi*u) for a rational turn
// u in [0, 1/8] (angle in [0, pi/4]), by evaluating TrigFixedSeries at each
// outward-rounded endpoint of the enclosed angle and taking the monotone
// endpoints: sin increasing, cos decreasing on [0, pi/4].
func TurnFirstOctantSinCos(u *big.Rat) (RatInterval, RatInterval) {
	lo := fixedAngle(PiLower, u, false)
	hi := fixedAngle(PiUpper, u, true)
	if lo.Sign() < 0 {
		lo = new(big.Int)
	}
	sLo, cLo, eLo := TrigFixedSeries(lo)
	sHi, cHi, eHi := TrigFixedSeries(hi)
	e := eLo
	if eHi.Cmp(e) > 0 {
		e = eHi
	}
	sinIv := Interval(FixedToRat(new(big.Int).Sub(sLo, e)), FixedToRat(new(big.Int).Add(sHi, e)))
	cosIv := Interval(FixedToRat(new(big.Int).Sub(cHi, e)), FixedToRat(new(big.Int).Add(cLo, e)))
	return sinIv, cosIv
}

// TurnSinCosInterval returns proven enclosures of sin(2*pi*t) and
// cos(2*pi*t) for an exact rational turn t: period reduction into [0, 1),
// exact octant reduction (step 2 of the file comment), a first-octant
// evaluation of the residual and its complement, and the octant symmetry
// table below. Interval arithmetic is inclusion-monotonic throughout, so the
// returned intervals enclose the true values whatever the platform's own
// libm does — nothing here depends on Go's Sin/Cos.
func TurnSinCosInterval(t *big.Rat) (RatInterval, RatInterval) {
	return turnSinCosInterval(t, TurnFirstOctantSinCos)
}

// TurnTrigMemo answers TurnSinCosInterval for many turns inside one call,
// evaluating TurnFirstOctantSinCos once per distinct first-octant residual.
// That evaluation is a pure function of the residual, and the period and
// octant reductions are exact, so every answer equals TurnSinCosInterval's
// for the same turn. A memo lives inside the call that made it and is never
// stored past it, and it is not safe for concurrent use. Every answer
// carries freshly allocated endpoints; the memo never hands out the values it
// holds. The memo assumes PiLower, PiUpper and TrigFixedOne do not change
// during its lifetime, so the equality with TurnSinCosInterval holds under
// that assumption; nothing in the tree writes them after initialization.
type TurnTrigMemo struct {
	octant map[string][2]RatInterval
	limit  int
}

// NewTurnTrigMemo returns an empty memo.
func NewTurnTrigMemo() *TurnTrigMemo {
	return &TurnTrigMemo{octant: map[string][2]RatInterval{}}
}

// NewBoundedTurnTrigMemo keeps up to limit distinct first-octant readings.
// Further misses use the same series without storing the result.
func NewBoundedTurnTrigMemo(limit int) *TurnTrigMemo {
	return &TurnTrigMemo{octant: map[string][2]RatInterval{}, limit: limit}
}

// SinCos is TurnSinCosInterval(t), read through the memo.
func (m *TurnTrigMemo) SinCos(t *big.Rat) (RatInterval, RatInterval) {
	return turnSinCosInterval(t, func(u *big.Rat) (RatInterval, RatInterval) {
		key := radSinCosKey(u)
		e, ok := m.octant[key]
		if !ok {
			s, c := TurnFirstOctantSinCos(u)
			e = [2]RatInterval{s, c}
			if m.limit == 0 || len(m.octant) < m.limit {
				m.octant[key] = e
			}
		}
		return copyInterval(e[0]), copyInterval(e[1])
	})
}

func copyInterval(x RatInterval) RatInterval {
	return IntervalOwned(new(big.Rat).Set(x.Lo), new(big.Rat).Set(x.Hi))
}

// turnSinCosInterval is TurnSinCosInterval with the first-octant evaluation
// supplied by the caller.
func turnSinCosInterval(t *big.Rat, firstOctant func(*big.Rat) (RatInterval, RatInterval)) (RatInterval, RatInterval) {
	f := new(big.Rat).Set(t)
	fl := new(big.Int).Quo(f.Num(), f.Denom())
	if proofarith.CmpRat(new(big.Rat).SetInt(fl), f) > 0 {
		fl.Sub(fl, big.NewInt(1))
	}
	proofarith.SubRat(f, f, new(big.Rat).SetInt(fl))

	eight := new(big.Rat).SetInt64(8)
	scaled := proofarith.MulRat(new(big.Rat), f, eight)
	kBig := new(big.Int).Quo(scaled.Num(), scaled.Denom())
	k := kBig.Int64()
	s := proofarith.SubRat(new(big.Rat), f, new(big.Rat).SetFrac64(k, 8))
	sc := proofarith.SubRat(new(big.Rat), big.NewRat(1, 8), s)

	// Even octants read the residual's own pair, odd octants the complement's;
	// only the pair the switch below returns is evaluated.
	var sn, cs, snC, csC RatInterval
	if k%2 == 0 {
		sn, cs = firstOctant(s)
	} else {
		snC, csC = firstOctant(sc)
	}
	// Octant symmetry: within octant k the true angle is k*pi/4 + x for even
	// k (x = 2*pi*s) or (k+1)*pi/4 - x' for odd k (x' = 2*pi*sc), so odd
	// octants read off the COMPLEMENT pair with sin/cos swapped.
	switch k {
	case 0:
		return sn, cs
	case 1:
		return csC, snC
	case 2:
		return cs, IntervalNeg(sn)
	case 3:
		return snC, IntervalNeg(csC)
	case 4:
		return IntervalNeg(sn), IntervalNeg(cs)
	case 5:
		return IntervalNeg(csC), IntervalNeg(snC)
	case 6:
		return IntervalNeg(cs), sn
	default: // 7
		return IntervalNeg(snC), csC
	}
}
