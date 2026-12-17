package proof

import (
	"math/big"
	"math/bits"
	"slices"
)

// cmpRatFixed256 compares the two cross-products when each operand fits four
// 64-bit words. Other inputs keep the general big.Int path.
func cmpRatFixed256(an, bn *big.Int, a, b *big.Rat, ai, bi bool, sign int) (int, bool) {
	if bits.UintSize != 64 {
		return 0, false
	}
	aw, bw := an.Bits(), bn.Bits()
	if len(aw) > 4 || len(bw) > 4 {
		return 0, false
	}
	var ad, bd []big.Word
	if !ai {
		ad = a.Denom().Bits()
		if len(ad) > 4 {
			return 0, false
		}
	} else {
		ad = []big.Word{1}
	}
	if !bi {
		bd = b.Denom().Bits()
		if len(bd) > 4 {
			return 0, false
		}
	} else {
		bd = []big.Word{1}
	}
	x, y := fixed256Product(aw, bd), fixed256Product(bw, ad)
	for i, word := range slices.Backward(x[:]) {
		if word > y[i] {
			return sign, true
		}
		if word < y[i] {
			return -sign, true
		}
	}
	return 0, true
}

// fixed256Product accumulates four-word products into eight words. Each
// partial sum is at most the full product, so no carry can escape the array.
func fixed256Product(a, b []big.Word) (out [8]uint64) {
	for i, av := range a {
		for j, bv := range b {
			hi, lo := bits.Mul64(uint64(av), uint64(bv))
			k := i + j
			var carry uint64
			out[k], carry = bits.Add64(out[k], lo, 0)
			out[k+1], carry = bits.Add64(out[k+1], hi, carry)
			for n := k + 2; carry != 0 && n < len(out); n++ {
				out[n], carry = bits.Add64(out[n], 0, carry)
			}
		}
	}
	return out
}
