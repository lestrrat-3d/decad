//go:build race

package proof

import "math"

// NextUp is math.Nextafter(x, +Inf), bit for bit, for every float64 x.
//
// For |x| in [2^-969, MaxFloat64) the neighbour is formed by float arithmetic
// rather than by bit manipulation: with x = m·2^E (m in [1, 2)) the product
// x·2^-53 is exact and normal, and x + x·2^-53 lies between half an ulp and a
// whole ulp above x, so round-to-nearest lands on x + ulp — except at m = 1,
// where the sum is the exact tie and rounds back to the even x; x + x·2^-52 is
// then x + ulp exactly. Below zero the step toward zero is x − x·2^-53, which
// is never a tie. Either zero steps to the smallest subnormal. Smaller nonzero
// values step through their encodings; range ends, infinities and NaN use
// math.Nextafter. The float64() conversions forbid fusing the product
// into the sum.
//
// The first step is small enough to inline: a call costs a race build more
// than the arithmetic does. It needs no upper limit: MaxFloat64's sum rounds to
// +Inf, and +Inf equals its own. The named result keeps it within the inliner's
// budget. nextUpRest takes every other value.
//
// Lean proofs depend on this function; see _proofs/trace.json.
func NextUp(x float64) (y float64) {
	y = x + float64(x*0x1p-53)
	if x >= 0x1p-969 && y != x {
		return y
	}
	return nextUpRest(x)
}

// nextUpRest is NextUp for the values its first step leaves.
//
// Lean proofs depend on this function; see _proofs/trace.json.
func nextUpRest(x float64) float64 {
	if x >= 0x1p-969 && x < math.MaxFloat64 {
		return x + float64(x*0x1p-52)
	}
	if x <= -0x1p-969 && x >= -math.MaxFloat64 {
		return x - float64(x*0x1p-53)
	}
	if x == 0 {
		return 0x1p-1074
	}
	if x > 0 && x < 0x1p-969 {
		return math.Float64frombits(math.Float64bits(x) + 1)
	}
	if x < 0 && x > -0x1p-969 {
		return math.Float64frombits(math.Float64bits(x) - 1)
	}
	return math.Nextafter(x, math.Inf(1))
}

// NextDown is math.Nextafter(x, -Inf), bit for bit; NextUp's mirror.
func NextDown(x float64) float64 {
	if x >= 0x1p-969 && x <= math.MaxFloat64 {
		return x - float64(x*0x1p-53)
	}
	return nextDownRest(x)
}

// nextDownRest is NextDown for every value but the common positive ones.
func nextDownRest(x float64) float64 {
	if x <= -0x1p-969 && x > -math.MaxFloat64 {
		y := x + float64(x*0x1p-53)
		if y == x {
			y = x + float64(x*0x1p-52)
		}
		return y
	}
	if x == 0 {
		return -0x1p-1074
	}
	if x > 0 && x < 0x1p-969 {
		return math.Float64frombits(math.Float64bits(x) - 1)
	}
	if x < 0 && x > -0x1p-969 {
		return math.Float64frombits(math.Float64bits(x) + 1)
	}
	return math.Nextafter(x, math.Inf(-1))
}

// StepUp returns NextUp(x) and true when |x| lies in [2^-969, MaxFloat64),
// the range NextUp steps by float arithmetic; otherwise it returns false and
// the caller calls NextUp. It is NextUp's arithmetic branches, small enough to
// inline: under -race every call that is not inlined pays a race-detector
// entry and exit, which costs more than the step itself.
func StepUp(x float64) (float64, bool) {
	if x >= 0x1p-969 && x < math.MaxFloat64 {
		y := x + float64(x*0x1p-53)
		if y == x {
			y = x + float64(x*0x1p-52)
		}
		return y, true
	}
	if x <= -0x1p-969 && x >= -math.MaxFloat64 {
		return x - float64(x*0x1p-53), true
	}
	return 0, false
}

// StepDown is NextDown's StepUp: NextDown(x) and true on the same range.
func StepDown(x float64) (float64, bool) {
	if x <= -0x1p-969 && x > -math.MaxFloat64 {
		y := x + float64(x*0x1p-53)
		if y == x {
			y = x + float64(x*0x1p-52)
		}
		return y, true
	}
	if x >= 0x1p-969 && x <= math.MaxFloat64 {
		return x - float64(x*0x1p-53), true
	}
	return 0, false
}

// Abs is math.Abs, bit for bit, by comparison instead of a bit cast.
// Under -race, the build CI tests with, math.Abs's bit cast is checked and
// race-instrumented on every call and runs several times slower than Abs.
// The plain build favours math.Abs, so measure both builds before switching.
//
// Lean proofs depend on this function; see _proofs/trace.json.
func Abs(x float64) float64 {
	if x < 0 {
		return -x
	}
	if x > 0 {
		return x
	}
	if x == 0 {
		return 0
	}
	return math.Abs(x)
}
