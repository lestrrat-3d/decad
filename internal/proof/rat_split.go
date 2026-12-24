package proof

import (
	"cmp"
	"math/big"
	"math/bits"
	"slices"
)

// ratSplitAdd sets z = a+b (a-b with sub) in lowest terms with Knuth's
// split GCD (TAOCP 4.5.1): d1 = gcd(q1, q2) and d2 = gcd(t, d1) replace the
// one GCD of the full cross-multiplied numerator and denominator.
func ratSplitAdd(z, a, b *big.Rat, sub bool) *big.Rat {
	p1, q1 := a.Num(), a.Denom()
	p2, q2 := b.Num(), b.Denom()
	d1 := commonFactor(q1, q2)
	if d1 == nil {
		n := new(big.Int).Mul(p1, q2)
		m := new(big.Int).Mul(p2, q1)
		if sub {
			n.Sub(n, m)
		} else {
			n.Add(n, m)
		}
		if n.Sign() == 0 {
			return z.SetInt64(0)
		}
		return setOwnedFrac(z, n, m.Mul(q1, q2))
	}
	q1d := new(big.Int).Quo(q1, d1)
	q2d := new(big.Int).Quo(q2, d1)
	t := new(big.Int).Mul(p1, q2d)
	u := new(big.Int).Mul(p2, q1d)
	if sub {
		t.Sub(t, u)
	} else {
		t.Add(t, u)
	}
	if t.Sign() == 0 {
		return z.SetInt64(0)
	}
	if d2 := commonFactor(t, d1); d2 != nil {
		t.Quo(t, d2)
		q2d.Quo(q2, d2)
	} else {
		q2d.Set(q2)
	}
	return setOwnedFrac(z, t, q1d.Mul(q1d, q2d))
}

// ratSplitMul sets z = a·b in lowest terms: g1 = gcd(p1, q2) and
// g2 = gcd(p2, q1) cancel before the products are formed.
func ratSplitMul(z, a, b *big.Rat) *big.Rat {
	p1, q1 := a.Num(), a.Denom()
	p2, q2 := b.Num(), b.Denom()
	if p1.Sign() == 0 || p2.Sign() == 0 {
		return z.SetInt64(0)
	}
	n1, d2 := p1, q2
	if g := commonFactor(p1, q2); g != nil {
		n1 = new(big.Int).Quo(p1, g)
		d2 = new(big.Int).Quo(q2, g)
	}
	n2, d1 := p2, q1
	if g := commonFactor(p2, q1); g != nil {
		n2 = new(big.Int).Quo(p2, g)
		d1 = new(big.Int).Quo(q1, g)
	}
	// Finish reading the denominators before z may overwrite either operand.
	d := new(big.Int).Mul(d1, d2)
	return setOwnedFrac(z, z.Num().Mul(n1, n2), d)
}

// QuoRat sets z = a/b in lowest terms: g1 = gcd(p1, p2) and
// g2 = gcd(q1, q2) cancel first. b must be nonzero.
//
// Operands must be in lowest terms, as for AddRat: a non-reduced operand gives
// the exact quotient, but not always in lowest terms, and an identity read
// from the quotient's text (RatTextEqual, as AddVert in internal/meshbool
// reads it) would then name one value two ways.
func QuoRat(z, a, b *big.Rat) *big.Rat {
	p1, q1 := a.Num(), a.Denom()
	p2, q2 := b.Num(), b.Denom()
	if p2.Sign() == 0 {
		return z.Quo(a, b)
	}
	if p1.Sign() == 0 {
		return z.SetInt64(0)
	}
	n1, n2 := p1, p2
	if g := commonFactor(p1, p2); g != nil {
		n1 = new(big.Int).Quo(p1, g)
		n2 = new(big.Int).Quo(p2, g)
	}
	m1, m2 := q2, q1
	if g := commonFactor(q1, q2); g != nil {
		m1 = new(big.Int).Quo(q2, g)
		m2 = new(big.Int).Quo(q1, g)
	}
	n := new(big.Int).Mul(n1, m1)
	d := new(big.Int).Mul(m2, n2)
	if d.Sign() < 0 {
		n.Neg(n)
		d.Neg(d)
	}
	return setOwnedFrac(z, n, d)
}

// CmpRat compares a and b and returns -1, 0 or +1 as a is less than, equal to
// or greater than b, the result big.Rat.Cmp returns. It reads a and b and
// writes neither: it never stores into a Rat's numerator or denominator, and
// it asks Denom for a fraction only, so a Rat whose integer denominator is
// unstored (Denom would return a fresh detached 1) allocates nothing.
//
// Signs decide first. Two integers, and two fractions with equal denominators,
// compare their numerators. Two power-of-two denominators 2^i and 2^j with
// i == j compare their numerators without a shift. With i != j both
// numerators sit over 2^max(i, j) in effect, so their bit lengths there are
// BitLen(an)+max(i, j)-i and BitLen(bn)+max(i, j)-j. Unequal bit lengths
// decide the order without forming a shifted numerator: the operand with more
// bits has the larger magnitude, so it is the larger of two positive operands
// and the smaller of two negative ones. Equal bit lengths shift the numerator
// with the smaller exponent left by |i-j| and compare those. Any other pair
// compares the two cross products a.Num·b.Denom and b.Num·a.Denom, whose sign
// equals the sign of the difference because both denominators are positive.
// The integers the shifts and products need are stack-declared big.Int
// values, and no branch reaches math/big's pooled scratch stack below the
// Karatsuba size.
func CmpRat(a, b *big.Rat) int {
	sa, sb := a.Sign(), b.Sign()
	if sa != sb {
		return cmp.Compare(sa, sb)
	} else if sa == 0 {
		return 0
	}
	an, bn := a.Num(), b.Num()
	aInt, bInt := a.IsInt(), b.IsInt()
	if aInt && bInt {
		return an.Cmp(bn)
	}
	i, okA := denomExp(a)
	j, okB := denomExp(b)
	if okA && okB {
		if i == j {
			return an.Cmp(bn)
		}
		m := max(i, j)
		if la, lb := an.BitLen()+int(m-i), bn.BitLen()+int(m-j); la != lb {
			if (la > lb) == (sa > 0) {
				return 1
			}
			return -1
		}
		var shifted big.Int
		if i < j {
			return shifted.Lsh(an, j-i).Cmp(bn)
		}
		return an.Cmp(shifted.Lsh(bn, i-j))
	}
	if !aInt && !bInt && a.Denom().Cmp(b.Denom()) == 0 {
		return an.Cmp(bn)
	}
	if result, ok := cmpRatFixed256(an, bn, a, b, aInt, bInt, sa); ok {
		return result
	}
	var x, y big.Int
	return mulDenom(&x, an, b).Cmp(mulDenom(&y, bn, a))
}

// mulDenom sets z to n times r's denominator and returns it. An integer r has
// denominator 1, so z is n without a call to Denom.
func mulDenom(z, n *big.Int, r *big.Rat) *big.Int {
	if r.IsInt() {
		return z.Set(n)
	}
	return z.Mul(n, r.Denom())
}

// isOne reports whether x is 1.
func isOne(x *big.Int) bool { return x.IsInt64() && x.Int64() == 1 }

// ratGCD is GCD(nil, nil, a, b). When either magnitude is a power of two,
// their greatest common divisor is 2^min(tz(a), tz(b)). Count those bits instead
// of running the Euclidean algorithm. Other operands skip complete low zero
// words before GCD; their original common binary factor is restored afterwards.
// An operand whose odd part fits one word leaves a one-word GCD.
// z owns its result and may alias either input, as with big.Int.GCD.
func ratGCD(z, a, b *big.Int) *big.Int {
	if a.Sign() == 0 || b.Sign() == 0 {
		return z.GCD(nil, nil, a, b)
	}
	if odd, twos, ok := wordGCD(a, b); ok {
		return z.Lsh(z.SetUint64(odd), twos)
	}
	at, bt := a.TrailingZeroBits(), b.TrailingZeroBits()
	if a.BitLen() == int(at)+1 || b.BitLen() == int(bt)+1 {
		return z.Lsh(z.SetInt64(1), min(at, bt))
	}
	if at >= bits.UintSize || bt >= bits.UintSize {
		// Discard complete zero words without copying the immutable operand
		// limbs. GCD writes a separate result before z changes, so the views
		// stay read-only even when z aliases a or b. No view is returned.
		var av, bv big.Int
		aa, bb := a, b
		if at >= bits.UintSize {
			aa = av.SetBits(a.Bits()[at/bits.UintSize:])
		}
		if bt >= bits.UintSize {
			bb = bv.SetBits(b.Bits()[bt/bits.UintSize:])
		}
		var reduced big.Int
		reduced.GCD(nil, nil, aa, bb)
		// The odd parts determine the odd gcd. Remove any residual binary
		// factor from the word-aligned views and restore the original one.
		reduced.Rsh(&reduced, reduced.TrailingZeroBits())
		reduced.Lsh(&reduced, min(at, bt))
		return z.Set(&reduced)
	}
	return z.GCD(nil, nil, a, b)
}

// commonFactor is the greatest common divisor of a and b in a new integer, or
// nil when it is 1.
func commonFactor(a, b *big.Int) *big.Int {
	if odd, twos, ok := wordGCD(a, b); ok {
		if odd == 1 && twos == 0 {
			return nil
		}
		g := new(big.Int).SetUint64(odd)
		return g.Lsh(g, twos)
	}
	if g := ratGCD(new(big.Int), a, b); !isOne(g) {
		return g
	}
	return nil
}

// wordGCD returns the greatest common divisor of a and b as odd·2^twos. ok is
// false when either is zero or the odd part of neither fits one 64-bit word.
func wordGCD(a, b *big.Int) (odd uint64, twos uint, ok bool) {
	if a.Sign() == 0 || b.Sign() == 0 {
		return 0, 0, false
	}
	at, bt := a.TrailingZeroBits(), b.TrailingZeroBits()
	w, other := oddWord(a, at), b
	if w == 0 {
		w, other = oddWord(b, bt), a
	}
	if w == 0 {
		return 0, 0, false
	}
	return gcdOddWord(w, wordsMod(other.Bits(), w)), min(at, bt), true
}

// oddWord is |x|/2^tz for a nonzero x with tz trailing zero bits, or 0 when
// that odd number is wider than one 64-bit word.
func oddWord(x *big.Int, tz uint) uint64 {
	if bits.UintSize != 64 || x.BitLen()-int(tz) > 64 {
		return 0
	}
	words, i, s := x.Bits(), tz/64, tz%64
	w := uint64(words[i]) >> s
	if s > 0 && int(i)+1 < len(words) {
		w |= uint64(words[i+1]) << (64 - s)
	}
	return w
}

// wordsMod is the integer words, least significant word first, modulo m > 0.
func wordsMod(words []big.Word, m uint64) uint64 {
	var rem uint64
	for _, w := range slices.Backward(words) {
		_, rem = bits.Div64(rem, uint64(w), m)
	}
	return rem
}

// gcdOddWord is the greatest common divisor of an odd w and any x. A factor 2
// of x divides no odd number, so each step may drop it.
func gcdOddWord(w, x uint64) uint64 {
	for x != 0 {
		x >>= bits.TrailingZeros64(x)
		if x < w {
			w, x = x, w
		}
		x -= w
	}
	return w
}

// ratOne is an initialised Rat. A copy of it has a stored denominator, which
// Denom returns by reference; a zero Rat's Denom is detached. Never written.
var ratOne = new(big.Rat).SetInt64(1)

// setOwnedFrac sets z to n/d without copying either integer, and returns z.
// d is positive and n/d is in lowest terms. z takes over the storage of n and
// d, so the caller may not use them again. n may be z's own numerator.
func setOwnedFrac(z *big.Rat, n, d *big.Int) *big.Rat {
	num, den := *n, *d
	*z = *ratOne
	*z.Num(), *z.Denom() = num, den
	return z
}

// ratWords is a Rat stored together with the words of a small numerator and
// denominator, so that all three take one allocation.
type ratWords struct {
	r        big.Rat
	num, den [2]big.Word
}

// rat returns s's Rat over the first n numerator and d denominator words. A
// value that outgrows its two words moves to its own array.
func (s *ratWords) rat(n, d int, neg bool) *big.Rat {
	var num, den big.Int
	num.SetBits(s.num[:n])
	if neg {
		num.Neg(&num)
	}
	return setOwnedFrac(&s.r, &num, den.SetBits(s.den[:d]))
}

// copyRat is new(big.Rat).Set(x) in one allocation when x is small.
func copyRat(x *big.Rat) *big.Rat {
	if x.IsInt() {
		if n := x.Num().Bits(); len(n) <= len(ratWords{}.num) {
			s := new(ratWords)
			s.den[0] = 1
			return s.rat(copy(s.num[:], n), 1, x.Sign() < 0)
		}
		return new(big.Rat).Set(x)
	}
	n, d := x.Num().Bits(), x.Denom().Bits()
	if len(n) > len(ratWords{}.num) || len(d) > len(ratWords{}.den) {
		return new(big.Rat).Set(x)
	}
	s := new(ratWords)
	return s.rat(copy(s.num[:], n), copy(s.den[:], d), x.Sign() < 0)
}
