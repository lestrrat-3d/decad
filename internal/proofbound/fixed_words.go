package proofbound

import (
	"encoding/binary"
	"math/big"
	"math/bits"
)

// fixedWords is an integer of the 2^-TrigFixedBits grid held in four 64-bit words, least significant first. The
// series' accumulators read it as two's complement; every other value is non-negative. It lets the series below take
// the same floor and ceiling at each step as the big.Int operations, without an allocation per step.
type fixedWords [4]uint64

// The grid's shift as whole words and remaining bits.
const (
	fixedShiftWords = TrigFixedBits / 64
	fixedShiftBits  = TrigFixedBits % 64
)

// fixedWordsOf reads a non-negative x of at most 256 bits.
func fixedWordsOf(x *big.Int) fixedWords {
	var buf [32]byte
	x.FillBytes(buf[:])
	var w fixedWords
	for i := range w {
		w[i] = binary.BigEndian.Uint64(buf[24-8*i:])
	}
	return w
}

// bigInt returns w, read as two's complement, as a fresh big.Int.
func (w fixedWords) bigInt() *big.Int {
	negative := w[3]>>63 != 0
	if negative {
		w = fixedWords{}.sub(w)
	}
	var buf [32]byte
	for i := range w {
		binary.BigEndian.PutUint64(buf[24-8*i:], w[i])
	}
	out := new(big.Int).SetBytes(buf[:])
	if negative {
		out.Neg(out)
	}
	return out
}

func (w fixedWords) add(v fixedWords) fixedWords {
	var carry uint64
	for i := range w {
		w[i], carry = bits.Add64(w[i], v[i], carry)
	}
	return w
}

func (w fixedWords) sub(v fixedWords) fixedWords {
	var borrow uint64
	for i := range w {
		w[i], borrow = bits.Sub64(w[i], v[i], borrow)
	}
	return w
}

// mulShift returns w*v shifted right by TrigFixedBits, and whether the shift dropped a set bit. Both are non-negative
// and their product is below 2^(256+TrigFixedBits).
func (w fixedWords) mulShift(v fixedWords) (fixedWords, bool) {
	var p [8]uint64
	for i := range w {
		var carry uint64
		for j := range v {
			hi, lo := bits.Mul64(w[i], v[j])
			lo, c := bits.Add64(lo, p[i+j], 0)
			hi += c
			lo, c = bits.Add64(lo, carry, 0)
			hi += c
			p[i+j], carry = lo, hi
		}
		p[i+4] = carry
	}
	var out fixedWords
	for k := range out {
		out[k] = p[k+fixedShiftWords]>>fixedShiftBits | p[k+fixedShiftWords+1]<<(64-fixedShiftBits)
	}
	dropped := p[fixedShiftWords] & (1<<fixedShiftBits - 1)
	for i := range fixedShiftWords {
		dropped |= p[i]
	}
	return out, dropped != 0
}

// mulDown is FixedMulDown.
func (w fixedWords) mulDown(v fixedWords) fixedWords {
	out, _ := w.mulShift(v)
	return out
}

// mulUp is FixedMulUp.
func (w fixedWords) mulUp(v fixedWords) fixedWords {
	out, dropped := w.mulShift(v)
	if dropped {
		out = out.add(fixedWords{1})
	}
	return out
}

// divDown is FixedDivDown: the floor of a non-negative w over a positive d.
func (w fixedWords) divDown(d uint64) fixedWords {
	var rem uint64
	for i := len(w) - 1; i >= 0; i-- {
		w[i], rem = bits.Div64(rem, w[i], d)
	}
	return w
}

// divUp is FixedDivUp.
func (w fixedWords) divUp(d uint64) fixedWords { return w.add(fixedWords{d - 1}).divDown(d) }

// atanWordSums is atanBigSums on fixed words, the same rounded integer at every step, for
// 0 <= xLo <= xHi < 2^TrigFixedBits.
//
// Range: x2Hi = ceil(xHi^2 / 2^P) <= xHi < 2^P, so powerHi_(n+1) = ceil(powerHi_n * x2Hi / 2^P) <= powerHi_n and every
// power stays at or below xHi; a product is below 2^400 (8 words) and divUp's numerator below 2^201. lo and hi sum 64
// terms of at most 2^P each, so |lo|, |hi| <= 2^206, which two's complement holds. lo does go negative: at one grid
// unit x2Lo is 0 and x2Hi is 1, and lo ends at -31.
func atanWordSums(xLo, xHi fixedWords) (lo, hi fixedWords) {
	x2Lo := xLo.mulDown(xLo)
	x2Hi := xHi.mulUp(xHi)
	powerLo, powerHi := xLo, xHi
	for n := range 64 {
		d := uint64(2*n + 1)
		tLo := powerLo.divDown(d)
		tHi := powerHi.divUp(d)
		if n%2 == 0 {
			lo = lo.add(tLo)
			hi = hi.add(tHi)
		} else {
			lo = lo.sub(tHi)
			hi = hi.sub(tLo)
		}
		powerLo = powerLo.mulDown(x2Lo)
		powerHi = powerHi.mulUp(x2Hi)
	}
	return lo, hi.add(powerHi.divUp(129))
}
