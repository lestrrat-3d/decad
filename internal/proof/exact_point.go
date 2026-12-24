package proof

import (
	"math"
	"math/big"
	"math/bits"

	"github.com/lestrrat-3d/r3"
)

// Xpt is an exact 3D point in homogeneous integer form. It has the same
// representation as Xhp, so conversions between them require no arithmetic.
// The zero value is unusable; construct through XptOf or the arithmetic
// helpers, which strip common powers of two before returning. A point has
// multiple homogeneous spellings, so Key compares canonical coordinates.
type Xpt struct{ X, Y, Z, W *big.Int }

// XptOf lifts a finite float vertex into exact homogeneous coordinates. A
// float64 is an exact rational, so no information is lost.
func XptOf(v r3.Vec) Xpt { return Xpt(XhpStripTwosOwned(XhpOf(v))) }

// XptOfLift is XptOf of the vector whose exact lift (DyVec) is v.
func XptOfLift(v DyV3) Xpt { return Xpt(XhpStripTwosOwned(XhpOfDyadics(v[0], v[1], v[2]))) }

// Vec rounds the exact point to the nearest float64 coordinates.
func (p Xpt) Vec() r3.Vec { return XhpVec(Xhp(p)) }

// Xsub is a − b, exact, with the common power of two stripped on return (the
// growth control every construction pays — see XhpStripTwosOwned).
//
// Two power-of-two weights are aligned by a shift (xhpSubAligned); the
// strip then leaves the same four integers XhpSub's product form leaves,
// because a point with a power-of-two weight has exactly one stripped spelling.
func Xsub(a, b Xpt) Xpt {
	if d, ok := xhpSubAligned(Xhp(a), Xhp(b)); ok {
		return Xpt(XhpStripTwosOwned(d))
	}
	return Xpt(XhpStripTwosOwned(XhpSub(Xhp(a), Xhp(b))))
}

// XdotNum is the raw numerator of a·b over the positive denominator a.w·b.w —
// the value a sign-only consumer reads directly, and the value a
// cross-multiplied comparison reads without ever dividing.
func XdotNum(a, b Xpt) *big.Int { return XhpDotNum(Xhp(a), Xhp(b)) }

// XdotNumScratch computes XdotNum into scratch and returns it. Scratch must
// be nonnil, must not alias any input field, and must belong to one running
// calculation.
func XdotNumScratch(scratch *big.Int, a, b Xpt) *big.Int {
	return XhpDotNumScratch(scratch, Xhp(a), Xhp(b))
}

// XdotRat materialises a·b as a big.Rat — the one place this dot product pays
// a normalisation, and only when a caller genuinely needs the rational VALUE
// rather than a sign.
func XdotRat(a, b Xpt) *big.Rat {
	den := new(big.Int).Mul(a.W, b.W)
	return RatFrac(new(big.Rat), XdotNum(a, b), den)
}

// Xcross is a × b, exact, stripped the same way as Xsub.
func Xcross(a, b Xpt) Xpt {
	return Xpt(XhpStripTwosOwned(XhpCross(Xhp(a), Xhp(b))))
}

// XdotSign is the sign of a·b, decided as a plain integer sign: the shared
// denominator a.w·b.w is always positive, so the numerator's sign IS the
// dot product's sign.
func XdotSign(a, b Xpt) int { return XdotNum(a, b).Sign() }

// XdotDiffSign is the sign of n·(p−q). All weights are positive, so the
// subtraction can stay in integer numerators without constructing a point.
func XdotDiffSign(n, p, q Xpt) int {
	var scratch [3]big.Int
	return XdotDiffSignScratch(&scratch, n, p, q)
}

// XdotDiffSignScratch is XdotDiffSign with reusable temporary integers.
// scratch must be nonnil, must not alias any input and must belong to one
// running calculation. The inputs are read-only, and no temporary is returned.
func XdotDiffSignScratch(scratch *[3]big.Int, n, p, q Xpt) int {
	if p.W.Cmp(q.W) == 0 {
		diff, sum, term := &scratch[0], &scratch[1], &scratch[2]
		diff.Sub(p.X, q.X)
		sum.Mul(n.X, diff)
		diff.Sub(p.Y, q.Y)
		term.Mul(n.Y, diff)
		sum.Add(sum, term)
		diff.Sub(p.Z, q.Z)
		term.Mul(n.Z, diff)
		return sum.Add(sum, term).Sign()
	}
	pNum, qNum, term := &scratch[0], &scratch[1], &scratch[2]
	dot := func(out *big.Int, v Xpt) {
		out.Mul(n.X, v.X)
		term.Mul(n.Y, v.Y)
		out.Add(out, term)
		term.Mul(n.Z, v.Z)
		out.Add(out, term)
	}
	dot(pNum, p)
	dot(qNum, q)
	// Float lifts carry power-of-two weights. Shift their numerators instead
	// of using general multiplication; other exact points retain that path.
	qShift := q.W.TrailingZeroBits()
	if q.W.BitLen() == int(qShift)+1 {
		pNum.Lsh(pNum, qShift)
	} else {
		pNum.Mul(pNum, q.W)
	}
	pShift := p.W.TrailingZeroBits()
	if p.W.BitLen() == int(pShift)+1 {
		qNum.Lsh(qNum, pShift)
	} else {
		qNum.Mul(qNum, p.W)
	}
	return pNum.Sub(pNum, qNum).Sign()
}

// XdotDiffSignOffset is XdotDiffSignScratch(scratch, n, p, q) for a caller
// that already holds nq = XdotNum(n, q), the numerator of n·q over n.w·q.w.
// It computes the same two cross-multiplied integers XdotDiffSignScratch
// compares, reading q's from nq instead of recomputing it, so it returns the
// same sign. With equal weights, Σ n_i·(p_i − q_i) = n·p − n·q as integers.
// scratch follows XdotDiffSignScratch's rules, and nq is never written.
func XdotDiffSignOffset(scratch *[3]big.Int, n, p, q Xpt, nq *big.Int) int {
	pNum, qNum, term := &scratch[0], &scratch[1], &scratch[2]
	pNum.Mul(n.X, p.X)
	term.Mul(n.Y, p.Y)
	pNum.Add(pNum, term)
	term.Mul(n.Z, p.Z)
	pNum.Add(pNum, term)
	if p.W.Cmp(q.W) == 0 {
		return pNum.Cmp(nq)
	}
	qShift := q.W.TrailingZeroBits()
	if q.W.BitLen() == int(qShift)+1 {
		pNum.Lsh(pNum, qShift)
	} else {
		pNum.Mul(pNum, q.W)
	}
	pShift := p.W.TrailingZeroBits()
	if p.W.BitLen() == int(pShift)+1 {
		qNum.Lsh(nq, pShift)
	} else {
		qNum.Mul(nq, p.W)
	}
	return pNum.Cmp(qNum)
}

// Xlerp is a + t·(b − a) for t = tn/td, exact, with the common power of two
// stripped on return — the growth control that keeps a chain of lerps from
// growing its denominator multiplicatively at every link (measured: 14113
// bits unreduced at lerp depth 6, 462 bits stripped after every step).
func Xlerp(a, b Xpt, tn, td *big.Int) Xpt {
	return Xpt(XhpStripTwosOwned(XhpLerp(Xhp(a), Xhp(b), tn, td)))
}

// Xhp is an exact 3D point in homogeneous integer form: (x, y, z) is an
// integer numerator triple over one shared positive denominator w — the point
// it denotes is (x/w, y/w, z/w). big.Int carries no normalisation step of its
// own, unlike big.Rat, which runs a full Lehmer GCD on every construction
// whose denominator is not exactly 1 (rat.go's norm) — dyadic denominators
// included, since norm skips the GCD only when the denominator is 1. Every
// predicate built from these four integers is therefore a plain integer sign
// test.
//
// The invariant w > 0 is load-bearing: every helper below reduces a
// division's sign to the sign of a product of denominators, which only holds
// when every denominator involved is positive. XhpSub and XhpCross each
// combine two operands whose own w is positive into a result whose w is their
// PRODUCT — again positive by construction, with no branch needed — so the
// invariant propagates through every point/vector this file builds except
// one: XhpLerp's lerp-parameter denominator can arrive negative, and it
// renormalises explicitly before folding it in.
//
// A homogeneous point has many spellings — (x, y, z, w) and (2x, 2y, 2z, 2w)
// denote the same coordinate — so exact identity (welding) never compares raw
// fields; it goes through the canonical form (XhpCanon).
type Xhp struct{ X, Y, Z, W *big.Int }

// XhpOf lifts a finite float vertex into homogeneous integer coordinates. A
// float64 is an exact dyadic rational. Aligning its three binary exponents
// directly gives one shared power-of-two denominator without constructing
// three big.Rat values or multiplying their denominators.
func XhpOf(v r3.Vec) Xhp {
	return XhpOfDyadics(MustDyOf(v.X), MustDyOf(v.Y), MustDyOf(v.Z))
}

// xhpStorage returns four zero integers in one allocation and one word array of
// segments·words words. Integer i starts empty on segment i, so arithmetic that
// needs at most that many words writes in place. A longer value moves to its own
// array as usual, because each segment's capacity ends where the next begins.
// Segments past the fourth are for the caller's temporaries.
func xhpStorage(words, segments int) (Xhp, []big.Word) {
	ints := new([4]big.Int)
	array := make([]big.Word, words*segments)
	for i := range ints {
		ints[i].SetBits(array[i*words : i*words : (i+1)*words])
	}
	return Xhp{X: &ints[0], Y: &ints[1], Z: &ints[2], W: &ints[3]}, array
}

// numeratorWords is the length of the longest of p's three numerators.
func (p Xhp) numeratorWords() int {
	return max(len(p.X.Bits()), len(p.Y.Bits()), len(p.Z.Bits()))
}

// XhpSub is p − q, exact: a homogeneous vector over the positive denominator
// p.w·q.w, or over their shared denominator when the weights match.
func XhpSub(p, q Xhp) Xhp {
	pw, qw := len(p.W.Bits()), len(q.W.Bits())
	if p.W.Cmp(q.W) == 0 {
		out, _ := xhpStorage(max(p.numeratorWords()+1, q.numeratorWords()+1, pw), 4)
		out.X.Sub(p.X, q.X)
		out.Y.Sub(p.Y, q.Y)
		out.Z.Sub(p.Z, q.Z)
		out.W.Set(p.W)
		return out
	}
	// W holds each product being subtracted until W itself is formed last.
	out, _ := xhpStorage(max(p.numeratorWords()+qw, q.numeratorWords()+pw, pw+qw)+1, 4)
	axis := func(dst, pn, qn *big.Int) {
		dst.Mul(pn, q.W)
		dst.Sub(dst, out.W.Mul(qn, p.W))
	}
	axis(out.X, p.X, q.X)
	axis(out.Y, p.Y, q.Y)
	axis(out.Z, p.Z, q.Z)
	out.W.Mul(p.W, q.W)
	return out
}

// XhpDotNum is the NUMERATOR of a·b over the positive denominator a.w·b.w.
// The denominator is never formed: every consumer either reads only this
// numerator's sign, or divides it back out at the one point a value is
// actually published (XhpRat).
func XhpDotNum(a, b Xhp) *big.Int {
	return XhpDotNumScratch(new(big.Int), a, b)
}

// XhpDotNumScratch computes XhpDotNum into scratch and returns it. Scratch
// must be nonnil, must not alias any input field, and must belong to one
// running calculation.
func XhpDotNumScratch(scratch *big.Int, a, b Xhp) *big.Int {
	var term big.Int
	words := a.numeratorWords() + b.numeratorWords() + 1
	if cap(scratch.Bits()) < words {
		array := make([]big.Word, 2*words)
		scratch.SetBits(array[:0:words])
		term.SetBits(array[words:words])
	}
	scratch.Mul(a.X, b.X)
	scratch.Add(scratch, term.Mul(a.Y, b.Y))
	scratch.Add(scratch, term.Mul(a.Z, b.Z))
	return scratch
}

// XhpVec rounds p to the nearest float64 coordinates.
func XhpVec(p Xhp) r3.Vec {
	return r3.Vec{
		X: xhpFractionFloat64(p.X, p.W),
		Y: xhpFractionFloat64(p.Y, p.W),
		Z: xhpFractionFloat64(p.Z, p.W),
	}
}

// xhpFractionFloat64 rounds an integer quotient directly, avoiding the full
// GCD that big.Rat.SetFrac performs before its Float64 conversion.
func xhpFractionFloat64(num, den *big.Int) float64 {
	f, _ := quotientFloat64(num, den)
	return f
}

// quotientFloat64 is big.Rat.Float64 of num/den without forming the Rat: the
// nearest float64 (ties to even) and big.Rat.Float64's exactness flag, for a
// den that need not be in lowest terms. A positive power-of-two den takes the
// shift path of powerOfTwoQuotient; any other den takes leadingQuotient, and the
// integer division where the leading bits do not decide.
func quotientFloat64(num, den *big.Int) (float64, bool) {
	if num.Sign() == 0 {
		return 0, true
	}
	if isPositivePowerOfTwo(den) {
		return roundScaled(num, 1-den.BitLen())
	}
	exp := num.BitLen() - den.BitLen()
	if mantissa, ok := leadingQuotient(num, den); ok {
		return roundQuotient(num.Sign() < 0, exp, mantissa, true)
	}
	// Only the operand that needs scaling is copied. QuoRem truncates, so
	// |quotient| and the zero-remainder test do not depend on the operand
	// signs. quotient.Abs keeps the mantissa read within Uint64's contract,
	// which leaves negative values undefined.
	var scaledNum, scaledDen, quotient, remainder big.Int
	a, b := num, den
	if shift := 54 - exp; shift > 0 {
		a = scaledNum.Lsh(num, uint(shift))
	} else if shift < 0 {
		b = scaledDen.Lsh(den, uint(-shift))
	}
	quotient.QuoRem(a, b, &remainder)
	quotient.Abs(&quotient)
	return roundQuotient(num.Sign() < 0, exp, quotient.Uint64(), remainder.Sign() != 0)
}

// roundScaled is quotientFloat64 of num·2^shift for a nonzero num.
func roundScaled(num *big.Int, shift int) (float64, bool) {
	mantissa, haveRem := powerOfTwoQuotient(num)
	return roundQuotient(num.Sign() < 0, num.BitLen()+shift-1, mantissa, haveRem)
}

// VecScaled rounds p·2^shift to the nearest float64 coordinates.
func (p Xpt) VecScaled(shift int) r3.Vec {
	if !isPositivePowerOfTwo(p.W) {
		if shift >= 0 {
			k := uint(shift)
			return Xpt{X: new(big.Int).Lsh(p.X, k), Y: new(big.Int).Lsh(p.Y, k), Z: new(big.Int).Lsh(p.Z, k), W: p.W}.Vec()
		}
		return Xpt{X: p.X, Y: p.Y, Z: p.Z, W: new(big.Int).Lsh(p.W, uint(-shift))}.Vec()
	}
	// The weight is a power of two, so scaling moves the exponent alone.
	shift += 1 - p.W.BitLen()
	coord := func(c *big.Int) float64 {
		if c.Sign() == 0 {
			return 0
		}
		f, _ := roundScaled(c, shift)
		return f
	}
	return r3.Vec{X: coord(p.X), Y: coord(p.Y), Z: coord(p.Z)}
}

// leadingQuotient returns the mantissa quotientFloat64's integer division
// produces for nonzero num and den, or false when their leading bits leave it
// open. It answers only where that division leaves a remainder.
//
// Write |num| = (n+a)·2^i and |den| = (d+b)·2^j, where n and d are the leading
// 64 bits and a, b lie in [0, 1). The division scales |num|/|den| so that the
// quotient is 2^54·(n+a)/(d+b), which lies in [2^54·n/(d+1), 2^54·(n+1)/d].
// When both ends have the same integer part and the lower end is no integer,
// every value between them has that integer part and a nonzero remainder.
func leadingQuotient(num, den *big.Int) (uint64, bool) {
	if den.Sign() == 0 {
		return 0, false // The division reports a zero den.
	}
	n, d := leadingWord(num), leadingWord(den)
	if n == math.MaxUint64 || d == math.MaxUint64 {
		return 0, false
	}
	// n and d are at least 2^63, so each high word is below its divisor.
	low, rem := bits.Div64(n>>10, n<<54, d+1)
	high, _ := bits.Div64((n+1)>>10, (n+1)<<54, d)
	return low, low == high && rem != 0
}

// leadingWord returns the 64 leading bits of a nonzero |x|, padded with zeros
// below when |x| is shorter.
func leadingWord(x *big.Int) uint64 {
	length := x.BitLen()
	if length <= 64 {
		return absShiftedLow64(x.Bits(), 0) << uint(64-length)
	}
	return absShiftedLow64(x.Bits(), uint(length-64))
}

// isPositivePowerOfTwo reports whether x is 2^k for some k >= 0.
func isPositivePowerOfTwo(x *big.Int) bool {
	return x.Sign() > 0 && x.TrailingZeroBits() == uint(x.BitLen()-1)
}

// powerOfTwoQuotient returns the mantissa and remainder flag the integer
// division of quotientFloat64 produces when den = 2^k and num is nonzero. The
// division scales |num|/den by 2^(54-exp), exp = BitLen(num) - (k+1), which is
// |num| · 2^(55-BitLen(num)) whatever k is. That is the top 55 bits of |num|,
// zero-padded below when |num| is shorter, and it leaves a remainder exactly
// when a nonzero bit of |num| lies below those 55.
func powerOfTwoQuotient(num *big.Int) (uint64, bool) {
	alen := num.BitLen()
	words := num.Bits()
	if alen <= 55 {
		return absShiftedLow64(words, 0) << uint(55-alen), false
	}
	shift := uint(alen - 55)
	return absShiftedLow64(words, shift), num.TrailingZeroBits() < shift
}

// absShiftedLow64 returns the low 64 bits of |x| >> shift for the little-endian
// words of |x|. The bits above 64 are dropped.
func absShiftedLow64(words []big.Word, shift uint) uint64 {
	const wordBits = bits.UintSize
	idx, off := int(shift/wordBits), shift%wordBits
	var out uint64
	for i := 0; idx+i < len(words) && uint(i)*wordBits < 64+off; i++ {
		chunk := uint64(words[idx+i])
		if i == 0 {
			out = chunk >> off
			continue
		}
		out |= chunk << (uint(i)*wordBits - off)
	}
	return out
}

// roundQuotient finishes big.Rat.Float64's rounding from the scaled quotient:
// mantissa holds 54 or 55 bits, exp is BitLen(num) - BitLen(den) and haveRem
// records a nonzero division remainder. It returns the float and Float64's
// exactness flag, which stays true for a positive subnormal quotient that
// flushes to zero and turns false on overflow to infinity.
func roundQuotient(negative bool, exp int, mantissa uint64, haveRem bool) (float64, bool) {
	if mantissa>>54 == 1 {
		if mantissa&1 != 0 {
			haveRem = true
		}
		mantissa >>= 1
		exp++
	}
	if -1074 <= exp && exp <= -1022 {
		shift := uint(-1022 - (exp - 1))
		haveRem = haveRem || mantissa&(1<<shift-1) != 0
		mantissa >>= shift
		exp = -1021
	}
	exact := !haveRem
	if mantissa&1 != 0 {
		exact = false
		if haveRem || mantissa&2 != 0 {
			mantissa++
			if mantissa >= 1<<54 {
				mantissa >>= 1
				exp++
			}
		}
	}
	mantissa >>= 1
	value := math.Ldexp(float64(mantissa), exp-53)
	if math.IsInf(value, 0) {
		exact = false
	}
	if negative {
		return -value, exact
	}
	return value, exact
}

// XhpStripTwosOwned takes ownership of p and divides all four integers by
// their largest common power of two — the growth control. It costs no GCD
// (TrailingZeroBits and Rsh only), which is what makes it cheap enough to run
// on every fresh construction; the full GCD XhpCanon runs is not (its own doc
// comment). Callers must pass only a freshly constructed xhp whose limbs do
// not belong to another point.
func XhpStripTwosOwned(p Xhp) Xhp {
	tz := p.W.TrailingZeroBits()
	for _, v := range [3]*big.Int{p.X, p.Y, p.Z} {
		if v.Sign() == 0 {
			continue
		}
		if t := v.TrailingZeroBits(); t < tz {
			tz = t
		}
	}
	if tz == 0 {
		return p
	}
	p.X.Rsh(p.X, tz)
	p.Y.Rsh(p.Y, tz)
	p.Z.Rsh(p.Z, tz)
	p.W.Rsh(p.W, tz)
	return p
}

// XhpCanon reduces p to its unique canonical spelling: every one of the four
// integers divided by gcd(|x|, |y|, |z|, w). This is the FULL GCD the
// representation otherwise exists to avoid, so it is reserved for the one
// place a homogeneous point's many spellings must collapse to one —
// vertex-emission identity (key, welding) — and must NEVER be called per
// arithmetic operation: measured, a depth-3 XhpLerp chain drops from
// big.Rat's 31.4us to 9.6us with xhpStripTwos alone, but only to 23.4us with
// a full XhpCanon on every construction — nearly the whole win, given back.
//
// A power-of-two W makes the divisor 2^min(tz(W), tz(x), tz(y), tz(z)) over the
// nonzero coordinates, so that case is four right shifts and no GCD.
func XhpCanon(p Xhp) Xhp {
	return xhpCanon(p, true)
}

// xhpCanon may reuse p's integers when own is false and p is already
// canonical. The key encoder only reads them; XhpCanon requests owned outputs.
func xhpCanon(p Xhp, own bool) Xhp {
	if k, ok := pow2Exp(p.W); ok {
		for _, v := range [3]*big.Int{p.X, p.Y, p.Z} {
			if v.Sign() == 0 {
				continue
			}
			if t := v.TrailingZeroBits(); t < k {
				k = t
			}
		}
		if k == 0 && !own {
			return p
		}
		out, _ := xhpStorage(max(p.numeratorWords(), len(p.W.Bits())), 4)
		out.X.Rsh(p.X, k)
		out.Y.Rsh(p.Y, k)
		out.Z.Rsh(p.Z, k)
		out.W.Rsh(p.W, k)
		return out
	}
	g := new(big.Int).Set(p.W)
	for _, v := range [3]*big.Int{p.X, p.Y, p.Z} {
		if isOne(g) {
			break
		}
		if v.Sign() == 0 {
			continue
		}
		ratGCD(g, g, v)
	}
	if isOne(g) && !own {
		return p
	}
	return Xhp{
		X: new(big.Int).Quo(p.X, g),
		Y: new(big.Int).Quo(p.Y, g),
		Z: new(big.Int).Quo(p.Z, g),
		W: new(big.Int).Quo(p.W, g),
	}
}

// XhpCross is a × b, exact: its numerators over the positive denominator
// a.w·b.w, which two power-of-two weights 2^i and 2^j form as 2^(i+j) by
// setting one bit.
func XhpCross(a, b Xhp) Xhp {
	// W holds each product being subtracted until W itself is formed last.
	out, _ := xhpStorage(max(a.numeratorWords()+b.numeratorWords(), len(a.W.Bits())+len(b.W.Bits()))+1, 4)
	axis := func(dst, a0, b0, a1, b1 *big.Int) {
		dst.Mul(a0, b0)
		dst.Sub(dst, out.W.Mul(a1, b1))
	}
	axis(out.X, a.Y, b.Z, a.Z, b.Y)
	axis(out.Y, a.Z, b.X, a.X, b.Z)
	axis(out.Z, a.X, b.Y, a.Y, b.X)
	i, aok := pow2Exp(a.W)
	j, bok := pow2Exp(b.W)
	if aok && bok {
		setShiftedOne(out.W, i+j)
	} else {
		out.W.Mul(a.W, b.W)
	}
	return out
}

// XhpLerp is a + t·(b − a) for t = tn/td, exact. td may arrive negative; a.w
// and b.w are already positive by invariant, so the result's own w — their
// product with td — is renormalised by flipping td's (and tn's) sign first,
// which leaves the value t = tn/td unchanged.
func XhpLerp(a, b Xhp, tn, td *big.Int) Xhp {
	n, d := tn, td
	if d.Sign() < 0 {
		n = new(big.Int).Neg(n)
		d = new(big.Int).Neg(d)
	}
	// a + t·(b−a) = a·(d−n)/d + b·n/d = [a·(d−n)·b.w + b·n·a.w] / (a.w·b.w·d).
	// The three segments past the result hold d−n and the partial products.
	dn := max(len(d.Bits()), len(n.Bits())) + 1
	words := max(a.numeratorWords()+len(b.W.Bits()), b.numeratorWords()+len(a.W.Bits()), len(a.W.Bits())+len(b.W.Bits())) + dn + 1
	out, array := xhpStorage(words, 7)
	var diff, part, other big.Int
	diff.SetBits(array[4*words : 4*words : 5*words])
	part.SetBits(array[5*words : 5*words : 6*words])
	other.SetBits(array[6*words : 6*words])
	diff.Sub(d, n)
	axis := func(dst, av, bv *big.Int) {
		dst.Mul(part.Mul(av, &diff), b.W)
		dst.Add(dst, other.Mul(part.Mul(bv, n), a.W))
	}
	axis(out.X, a.X, b.X)
	axis(out.Y, a.Y, b.Y)
	axis(out.Z, a.Z, b.Z)
	out.W.Mul(part.Mul(a.W, b.W), d)
	return out
}

// XplaneCrossing is the point where the line from a to b crosses a plane.
// an/a.W and bn/b.W must be proportional to the two signed plane values,
// with the same nonzero factor. The caller has proved opposite signs.
// Cancelling the endpoint weights from the interpolation gives
// (an*b - bn*a)/(an*b.W - bn*a.W) directly in homogeneous coordinates.
// Every result integer is owned, and its weight is positive.
// All point fields, an and bn must be nonnil.
func XplaneCrossing(a, b Xpt, an, bn *big.Int) Xpt {
	words := max(len(an.Bits())+max(Xhp(b).numeratorWords(), len(b.W.Bits())),
		len(bn.Bits())+max(Xhp(a).numeratorWords(), len(a.W.Bits()))) + 1
	p, array := xhpStorage(words, 5)
	var term big.Int
	term.SetBits(array[4*words : 4*words])
	axis := func(dst, av, bv *big.Int) {
		dst.Mul(an, bv)
		dst.Sub(dst, term.Mul(bn, av))
	}
	axis(p.X, a.X, b.X)
	axis(p.Y, a.Y, b.Y)
	axis(p.Z, a.Z, b.Z)
	axis(p.W, a.W, b.W)
	if p.W.Sign() < 0 {
		p.X.Neg(p.X)
		p.Y.Neg(p.Y)
		p.Z.Neg(p.Z)
		p.W.Neg(p.W)
	}
	return Xpt(XhpStripTwosOwned(p))
}

// XhpOrientSign is the exact sign of det[b−a, c−a, d−a], decided as a plain
// integer sign with no big.Rat and no normalisation anywhere in the chain:
// every intermediate xhp carries a positive denominator by construction, so
// the final numerator's sign IS the determinant's sign.
func XhpOrientSign(a, b, c, d Xhp) int {
	ba, ca, da := xhpSubSign(b, a), xhpSubSign(c, a), xhpSubSign(d, a)
	return XhpDotNum(XhpCross(ba, ca), da).Sign()
}

// xhpSubSign is p − q up to a positive factor of the weight: the aligned form
// when both weights are powers of two, XhpSub otherwise. The factor is
// positive, so a sign read off the numerators is unchanged.
func xhpSubSign(p, q Xhp) Xhp {
	if d, ok := xhpSubAligned(p, q); ok {
		return d
	}
	return XhpSub(p, q)
}

// xhpSubAligned is p − q for weights 2^i and 2^j, over the larger of the two
// weights: the numerators of the operand with the smaller weight are shifted
// left by |i−j|, and the difference over that weight is XhpSub's result divided
// by 2^min(i, j). It reports false, and builds nothing, when either weight is
// not a positive power of two. Every integer of the result is freshly
// allocated, W included, because XhpStripTwosOwned shifts them in place.
func xhpSubAligned(p, q Xhp) (Xhp, bool) {
	i, ok := pow2Exp(p.W)
	if !ok {
		return Xhp{}, false
	}
	j, ok := pow2Exp(q.W)
	if !ok {
		return Xhp{}, false
	}
	w := p.W
	if j > i {
		w = q.W
	}
	// A shift by s bits needs up to s/wordsize+1 more words, and a difference one
	// more than its longer operand. W holds the shifted q until W is formed last.
	pWords, qWords := p.numeratorWords(), q.numeratorWords()
	if i < j {
		pWords += int((j-i)/bits.UintSize) + 1
	} else if i > j {
		qWords += int((i-j)/bits.UintSize) + 1
	}
	out, _ := xhpStorage(max(pWords+1, qWords+1, len(w.Bits())), 4)
	axis := func(dst, pn, qn *big.Int) {
		switch {
		case i < j:
			dst.Lsh(pn, j-i)
			dst.Sub(dst, qn)
		case i > j:
			dst.Sub(pn, out.W.Lsh(qn, i-j))
		default:
			dst.Sub(pn, qn)
		}
	}
	axis(out.X, p.X, q.X)
	axis(out.Y, p.Y, q.Y)
	axis(out.Z, p.Z, q.Z)
	out.W.Set(w)
	return out, true
}

// pow2Exp reports k when w is exactly 2^k.
func pow2Exp(w *big.Int) (uint, bool) {
	if w.Sign() <= 0 {
		return 0, false
	}
	k := w.TrailingZeroBits()
	return k, w.BitLen() == int(k)+1
}

// XhpRat materialises p's three coordinates as big.Rat — the one place a
// homogeneous point pays a normalisation, and only when a caller genuinely
// needs a rational VALUE rather than a sign. Each coordinate is in lowest
// terms, as SetFrac returns it; a power-of-two W reduces by a shift.
func XhpRat(p Xhp) (x, y, z *big.Rat) {
	return xhpCoordRat(p.X, p.W), xhpCoordRat(p.Y, p.W), xhpCoordRat(p.Z, p.W)
}

// xhpCoordRat is n/w in lowest terms through RatFrac. An integer value, zero
// included, gets a stored denominator of 1, as SetFrac leaves it: RatFrac may
// leave a zero denominator unstored, and Denom would then return a fresh
// detached 1 on every call.
func xhpCoordRat(n, w *big.Int) *big.Rat {
	r := RatFrac(new(big.Rat), n, w)
	if r.IsInt() {
		r.SetInt(r.Num())
	}
	return r
}

// XptFromRats places three rational coordinates over their least common denominator.
func XptFromRats(x, y, z *big.Rat) Xpt {
	w := new(big.Int).Set(x.Denom())
	for _, r := range []*big.Rat{y, z} {
		g := new(big.Int).GCD(nil, nil, w, r.Denom())
		w.Mul(w, new(big.Int).Quo(r.Denom(), g))
	}
	num := func(r *big.Rat) *big.Int {
		return new(big.Int).Mul(r.Num(), new(big.Int).Quo(w, r.Denom()))
	}
	return Xpt(XhpStripTwosOwned(Xhp{X: num(x), Y: num(y), Z: num(z), W: w}))
}
