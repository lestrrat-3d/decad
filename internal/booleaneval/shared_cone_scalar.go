package booleaneval

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// The functions below are proofbound's BoundedMul, BoundedAdd, BoundedSub and BoundedEnds for the ordinary range of floats, and
// return the same value and bound bit for bit. Out of that range they call them. coneRangeOf reads tens of thousands of
// facets with them, and the general functions' nested calls would take most of a join's time in the race build.

const (
	// scalarFloor is far enough above the least normal float that a product at or above it keeps its whole rounding
	// error in one float, which math.FMA returns.
	scalarFloor = 0x1p-900
	scalarCeil  = 0x1p1000
)

// sizeOf is |x| for a finite x, by comparison: the race build instruments math.Abs.
func sizeOf(x float64) float64 {
	if x < 0 {
		return -x
	}
	return x
}

func exactZero(a proofbound.BoundedScalar) bool { return a.Value == 0 && a.Bound == 0 }

// stepUp is proofbound.UpRound for x at or above zero.
func stepUp(x float64) float64 {
	if x == 0 {
		return 0
	}
	if x >= scalarFloor && x <= scalarCeil {
		if y := x + float64(x*0x1p-53); y != x {
			return y
		}
		return x + float64(x*0x1p-52)
	}
	return proofbound.UpRound(x)
}

// productUp is proofbound.ProductUpper for a and b at or above zero.
func productUp(a, b float64) float64 {
	if p := float64(a * b); p >= scalarFloor && p <= scalarCeil {
		return stepUp(p)
	}
	return proofbound.ProductUpper(a, b)
}

func boundedMul(a, b proofbound.BoundedScalar) proofbound.BoundedScalar {
	value := float64(a.Value * b.Value)
	size := sizeOf(value)
	if value == 0 && (exactZero(a) && b.Bound <= scalarCeil || exactZero(b) && a.Bound <= scalarCeil) {
		return proofbound.ExactScalar(value)
	}
	if !(size >= scalarFloor && size <= scalarCeil) {
		return proofbound.BoundedMul(a, b)
	}
	err := sizeOf(math.FMA(a.Value, b.Value, -value))
	if a.Bound == 0 && b.Bound == 0 {
		return proofbound.BoundedScalar{Value: value, Bound: stepUp(err)}
	}
	bound := stepUp(productUp(sizeOf(a.Value), b.Bound))
	bound = stepUp(bound + productUp(sizeOf(b.Value), a.Bound))
	bound = stepUp(bound + productUp(a.Bound, b.Bound))
	return proofbound.BoundedScalar{Value: value, Bound: stepUp(bound + err)}
}

func boundedAdd(a, b proofbound.BoundedScalar) proofbound.BoundedScalar {
	value := a.Value + b.Value
	if !(sizeOf(value) <= scalarCeil && sizeOf(a.Value) <= scalarCeil) {
		return proofbound.BoundedAdd(a, b)
	}
	// TwoSum gives the exact error of a sum of finite floats.
	bPart := value - a.Value
	aPart := value - bPart
	err := sizeOf((a.Value - aPart) + (b.Value - bPart))
	bound := stepUp(stepUp(a.Bound) + b.Bound)
	return proofbound.BoundedScalar{Value: value, Bound: stepUp(bound + err)}
}

func boundedSub(a, b proofbound.BoundedScalar) proofbound.BoundedScalar {
	return boundedAdd(a, proofbound.BoundedScalar{Value: -b.Value, Bound: b.Bound})
}

func boundedEnds(q proofbound.BoundedScalar) (float64, float64) {
	lo, hi := q.Value-q.Bound, q.Value+q.Bound
	low, high := sizeOf(lo), sizeOf(hi)
	if !(q.Bound > 0 && low >= scalarFloor && low <= scalarCeil && high >= scalarFloor && high <= scalarCeil) {
		return proofbound.BoundedEnds(q)
	}
	return proof.NextDown(lo), proof.NextUp(hi)
}
