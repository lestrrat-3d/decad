package meshbool

import (
	"math"
	"math/big"
	"math/bits"

	"github.com/lestrrat-3d/decad/internal/proof"
)

// planeSideEps bounds the relative error of planeSideFloat's determinant.
// Each rounded quotient and integer conversion is within 2^-50, and the
// determinant adds fewer than sixteen further roundings.
const planeSideEps = 1e-13

// The determinant of planeSideFloat is trusted only while its error bound stays
// inside this range, where no term that decides it has underflowed or overflowed.
const (
	planeSideMinErr = 0x1p-600
	planeSideMaxErr = 0x1p+900
)

// planeSideFloat decides PlaneSide in floating point when the sign is certain.
// Its false answer says nothing: the caller then takes the exact path.
func planeSideFloat(a, b, p, n proof.Xpt) (int, bool) {
	av, ok := approxPoint(a)
	if !ok {
		return 0, false
	}
	bv, ok := approxPoint(b)
	if !ok {
		return 0, false
	}
	pv, ok := approxPoint(p)
	if !ok {
		return 0, false
	}
	var nv, ux, vx, uAbs, vAbs [3]float64
	for i, c := range [3]*big.Int{n.X, n.Y, n.Z} {
		nv[i] = approxInt(c)
	}
	for i := range 3 {
		ux[i], vx[i] = bv[i]-av[i], pv[i]-av[i]
		uAbs[i], vAbs[i] = math.Abs(bv[i])+math.Abs(av[i]), math.Abs(pv[i])+math.Abs(av[i])
	}
	var det, scale float64
	for i := range 3 {
		j, k := (i+1)%3, (i+2)%3
		det += (ux[j]*vx[k] - ux[k]*vx[j]) * nv[i]
		scale += (uAbs[j]*vAbs[k] + uAbs[k]*vAbs[j]) * math.Abs(nv[i])
	}
	err := planeSideEps * scale
	// A NaN or an infinity fails both comparisons.
	if !(err >= planeSideMinErr && err <= planeSideMaxErr) {
		return 0, false
	}
	switch {
	case det > err:
		return 1, true
	case det < -err:
		return -1, true
	}
	return 0, false
}

// approxPoint is the point's coordinates in floating point, each within a
// relative 2^-50, or false when one leaves the range that keeps that error.
func approxPoint(p proof.Xpt) ([3]float64, bool) {
	var out [3]float64
	w := approxInt(p.W)
	if !(w > 0 && w <= math.MaxFloat64) {
		return out, false
	}
	for i, c := range [3]*big.Int{p.X, p.Y, p.Z} {
		q := approxInt(c) / w
		if c.Sign() != 0 && !(math.Abs(q) >= 0x1p-300 && math.Abs(q) <= 0x1p+300) {
			return out, false
		}
		out[i] = q
	}
	return out, true
}

// approxInt is v truncated to its leading bits, within a relative 2^-51, or an
// infinity when v is out of floating-point range. It reads v's words and does
// not allocate, unlike big.Int.Float64 on a long integer.
func approxInt(v *big.Int) float64 {
	words := v.Bits()
	var f float64
	top := len(words) - 1
	switch {
	case top < 0:
		return 0
	case top == 0:
		f = float64(words[0])
	default:
		// The two top words hold at least bits.UintSize+1 bits of v, and the
		// words below them are under one part in 2^bits.UintSize of it. With
		// 32-bit words a third one keeps the error inside the bound.
		f = math.Ldexp(float64(words[top]), bits.UintSize) + float64(words[top-1])
		low := top - 1
		if bits.UintSize == 32 && low > 0 {
			f = math.Ldexp(f, bits.UintSize) + float64(words[low-1])
			low--
		}
		f = math.Ldexp(f, low*bits.UintSize)
	}
	if v.Sign() < 0 {
		return -f
	}
	return f
}
