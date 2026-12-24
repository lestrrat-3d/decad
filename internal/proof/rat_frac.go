package proof

import "math/big"

// RatFrac sets z = n/d in lowest terms, as z.SetFrac(n, d) does, and returns
// z. A positive power-of-two d cancels against n by a shift of n's trailing
// zero bits instead of a GCD: gcd(n, 2^k) = 2^min(tz(n), k), so the shifted
// pair is big.Rat's lowest terms. For another positive d, a shared factor of
// at least 2^64 is removed first, and ratGCD finds the rest.
// z must not alias n or d; n and d are not modified.
func RatFrac(z *big.Rat, n, d *big.Int) *big.Rat {
	if d.Sign() > 0 {
		k := d.TrailingZeroBits()
		if uint(d.BitLen()) == k+1 {
			z.Num().Set(n)
			return setPowerOfTwoFrac(z, k)
		}
		// Only pay for temporary integers when a full 64-bit factor is removed.
		if k >= 64 && n.Sign() != 0 {
			shift := min(k, n.TrailingZeroBits())
			if shift >= 64 {
				n, d = new(big.Int).Rsh(n, shift), new(big.Int).Rsh(d, shift)
			}
		}
		if n.Sign() != 0 {
			g := commonFactor(n, d)
			if g == nil {
				return setOwnedFrac(z, new(big.Int).Set(n), new(big.Int).Set(d))
			}
			return setOwnedFrac(z, new(big.Int).Quo(n, g), new(big.Int).Quo(d, g))
		}
	}
	return z.SetFrac(n, d)
}

// RatFloorGrid rounds x down to a multiple of 2 raised to the negative shift.
func RatFloorGrid(x *big.Rat, shift uint) *big.Rat {
	z := new(big.Rat)
	num := z.Num()
	num.Lsh(x.Num(), shift)
	num.Div(num, x.Denom())
	return setPowerOfTwoFrac(z, shift)
}
