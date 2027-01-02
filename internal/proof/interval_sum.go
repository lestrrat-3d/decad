package proof

import "math/big"

// IntervalSum adds interval terms without reducing between them. Every endpoint
// is exact: Interval returns the rationals that AddInterval, ScaleInterval and
// MulInterval chains over the same terms return, and pays one GCD per endpoint
// instead of one or more per term. The zero value is an empty sum.
type IntervalSum struct {
	lo, hi fracSum
}

// AddScaled adds a·scale, as ScaleInterval encloses it.
func (s *IntervalSum) AddScaled(a RatInterval, scale *big.Rat) {
	if scale.Sign() < 0 {
		s.lo.add(a.Hi, scale)
		s.hi.add(a.Lo, scale)
		return
	}
	s.lo.add(a.Lo, scale)
	s.hi.add(a.Hi, scale)
}

// AddProduct adds a·b, as MulInterval encloses it.
func (s *IntervalSum) AddProduct(a, b RatInterval) {
	var loA, loB, hiA, hiB *big.Rat
	switch {
	case a.Lo.Sign() >= 0:
		switch {
		case b.Lo.Sign() >= 0:
			loA, loB, hiA, hiB = a.Lo, b.Lo, a.Hi, b.Hi
		case b.Hi.Sign() <= 0:
			loA, loB, hiA, hiB = a.Hi, b.Lo, a.Lo, b.Hi
		default:
			loA, loB, hiA, hiB = a.Hi, b.Lo, a.Hi, b.Hi
		}
	case a.Hi.Sign() <= 0:
		switch {
		case b.Lo.Sign() >= 0:
			loA, loB, hiA, hiB = a.Lo, b.Hi, a.Hi, b.Lo
		case b.Hi.Sign() <= 0:
			loA, loB, hiA, hiB = a.Hi, b.Hi, a.Lo, b.Lo
		default:
			loA, loB, hiA, hiB = a.Lo, b.Hi, a.Lo, b.Lo
		}
	case b.Lo.Sign() >= 0:
		loA, loB, hiA, hiB = a.Lo, b.Hi, a.Hi, b.Hi
	case b.Hi.Sign() <= 0:
		loA, loB, hiA, hiB = a.Hi, b.Lo, a.Lo, b.Lo
	default:
		// Both cross zero: MulInterval compares the products.
		p := MulInterval(a, b)
		s.lo.add(p.Lo, nil)
		s.hi.add(p.Hi, nil)
		return
	}
	s.lo.add(loA, loB)
	s.hi.add(hiA, hiB)
}

// Interval is the sum in lowest terms, with freshly allocated endpoints.
func (s *IntervalSum) Interval() RatInterval {
	return OwnedInterval(s.lo.rat(), s.hi.rat())
}

// fracSum is num / (odd·2^exp). An odd of zero marks an empty sum. The power of
// two is kept apart so dyadic terms align by shifting alone.
type fracSum struct {
	num, odd big.Int
	exp      uint
}

// add adds x·y, or x when y is nil.
func (f *fracSum) add(x, y *big.Rat) {
	if x.Sign() == 0 || y != nil && y.Sign() == 0 {
		return
	}
	num := new(big.Int).Set(x.Num())
	var odd big.Int
	var exp uint
	odd.SetInt64(1)
	split := func(r *big.Rat) {
		if r.IsInt() {
			return
		}
		den := r.Denom()
		k := den.TrailingZeroBits()
		exp += k
		if uint(den.BitLen()) != k+1 {
			odd.Mul(&odd, new(big.Int).Rsh(den, k))
		}
	}
	split(x)
	if y != nil {
		num.Mul(num, y.Num())
		split(y)
	}
	if f.odd.Sign() == 0 {
		f.num.Set(num)
		f.odd.Set(&odd)
		f.exp = exp
		return
	}
	if f.odd.Cmp(&odd) != 0 {
		quo, rem := new(big.Int).QuoRem(&f.odd, &odd, new(big.Int))
		if rem.Sign() == 0 {
			num.Mul(num, quo)
		} else {
			num.Mul(num, &f.odd)
			f.num.Mul(&f.num, &odd)
			f.odd.Mul(&f.odd, &odd)
		}
	}
	if exp > f.exp {
		f.num.Lsh(&f.num, exp-f.exp)
		f.exp = exp
	} else {
		num.Lsh(num, f.exp-exp)
	}
	f.num.Add(&f.num, num)
}

func (f *fracSum) rat() *big.Rat {
	if f.odd.Sign() == 0 {
		return new(big.Rat)
	}
	return new(big.Rat).SetFrac(&f.num, new(big.Int).Lsh(&f.odd, f.exp))
}
