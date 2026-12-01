package retainedblend

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// bracketSteps is the trapezoid step count per monotone piece.
const bracketSteps = 1 << 16

// bracketIntegral integrates the sum of terms over [a, b] by the trapezoid rule on the float nodes
// x_j = a + j·(b − a)/n (x_0 = a, x_n = b, increasing). It returns the value and a charge such that the exact
// integral lies within charge of the value, provided each term is monotone on [a, b].
//
// For any increasing partition, a monotone term's left and right sums bracket its integral. The trapezoid on
// the partition the float nodes form therefore errs by at most hMax·Σ_k |f_k(b) − f_k(a)|/2, with hMax the
// largest computed step plus one ulp. The sum is per term, never read from the summed function, whose terms may
// cancel. The rounding charge is (n + 72)·ulp·((b − a) + |a| + |b|)·Σ_k max(|f_k(a)|, |f_k(b)|). It covers n + 8
// units for the sequential sum of n + 1 weighted nodes (as heldArea charges a sum by its count, route.go), 64
// for evaluating each f_k, and the rounding of each computed step h_j = x_{j+1} − x_j against the true one,
// at most ulp·(|a| + |b|) per step. Every product and sum of the charge is rounded up with
// proofbound.AbsSumUpper and proofbound.ProductUpper.
//
// Each term's computed value must lie within 64·ulp·max(|f_k(a)|, |f_k(b)|) of its exact value on [a, b]; the
// rounding charge and the truncation term both rest on it, so a caller whose terms can be less accurate (an
// acos near its end) charges the difference itself. The truncation term reads each term's difference from its
// computed end values, so it adds the 64 units the evaluation of each end value may be off by, and one more for
// the difference.
//
// A zero-width interval gives 0 with no charge. A term that is not finite, a reversed interval, a count below 1
// or nodes that do not increase give a NaN value and an infinite charge: nothing is bracketed. The sum runs in one fixed order, so the value does not depend on the
// caller's scheduling. The charge holds with or without a fused multiply-add.
func bracketIntegral(terms []func(float64) float64, a, b float64, n int) (float64, float64) {
	if a == b {
		return 0, 0
	}
	if n < 1 || !(a < b) || math.IsInf(a, 0) || math.IsInf(b, 0) {
		return math.NaN(), math.Inf(1)
	}
	nodes := make([]float64, n+1)
	step := (b - a) / float64(n)
	nodes[0], nodes[n] = a, b
	for j := 1; j < n; j++ {
		nodes[j] = a + float64(j)*step
	}
	hMax := 0.0
	for j := range n {
		h := nodes[j+1] - nodes[j]
		if !(h > 0) || math.IsInf(h, 0) {
			return math.NaN(), math.Inf(1)
		}
		hMax = max(hMax, h)
	}
	hMax = proofbound.ProductUpper(hMax, 1+ulp)

	// The weight of node j is half the sum of the two steps beside it.
	value := 0.0
	for j, x := range nodes {
		var w float64
		switch j {
		case 0:
			w = (nodes[1] - nodes[0]) / 2
		case n:
			w = (nodes[n] - nodes[n-1]) / 2
		default:
			w = ((nodes[j] - nodes[j-1]) + (nodes[j+1] - nodes[j])) / 2
		}
		f := 0.0
		for _, term := range terms {
			f += term(x)
		}
		value += w * f
	}

	// The end values of each term bound its variation (truncation) and its size (rounding).
	rise, size := 0.0, 0.0
	for _, term := range terms {
		fa, fb := term(a), term(b)
		if math.IsNaN(fa) || math.IsNaN(fb) || math.IsInf(fa, 0) || math.IsInf(fb, 0) {
			return math.NaN(), math.Inf(1)
		}
		spread := proofbound.AbsSumUpper(fb-fa, proofbound.ProductUpper(66*ulp, proofbound.AbsSumUpper(fa, fb)))
		rise = proofbound.AbsSumUpper(rise, spread)
		size = proofbound.AbsSumUpper(size, math.Max(math.Abs(fa), math.Abs(fb)))
	}
	if math.IsNaN(value) || math.IsInf(value, 0) {
		return math.NaN(), math.Inf(1)
	}
	truncation := proofbound.DivUpper(proofbound.ProductUpper(hMax, rise), 2)
	reach := proofbound.AbsSumUpper(math.Nextafter(b-a, math.Inf(1)), a, b)
	rounding := proofbound.ProductUpper(proofbound.ProductUpper((float64(n)+72)*ulp, reach), size)
	return value, proofbound.AbsSumUpper(truncation, rounding)
}
