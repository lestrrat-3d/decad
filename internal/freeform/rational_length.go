package freeform

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// The reading has no tolerance of its own. A fixed depth bounds the work;
// the measured chord and control-polygon sums give the actual gap.
const rationalLengthDepth = 4

// LengthBounds encloses the recorded span's arc length by summing the chord
// lower bounds and control-polygon upper bounds of exact dyadic restrictions.
func (s RationalSpan) LengthBounds(ctx context.Context, work *FreeformWork) (proofbound.RatInterval, error) {
	if err := s.charge(ctx, work, 36); err != nil {
		return proofbound.RatInterval{}, err
	}
	var sum rationalLengthSum
	if err := sum.visit(ctx, work, s, rationalLengthDepth); err != nil {
		return proofbound.RatInterval{}, err
	}
	upper := sum.upper.Rat()
	if proofbound.IsNonFinite(proofbound.RatFloatUp(upper)) {
		return proofbound.RatInterval{}, rationalLengthRangeError()
	}
	return proofbound.RatInterval{Lo: sum.lower.Rat(), Hi: upper}, nil
}

type rationalLengthSum struct {
	lower, upper proof.DyAcc
}

func (s *rationalLengthSum) visit(ctx context.Context, work *FreeformWork, span RationalSpan, depth int) error {
	if depth == 0 || len(span.controls) == 2 {
		return s.addLeaf(ctx, work, span)
	}
	left, right, err := span.split(ctx, work)
	if err != nil {
		return err
	}
	if err := s.visit(ctx, work, left, depth-1); err != nil {
		return err
	}
	return s.visit(ctx, work, right, depth-1)
}

func (s *rationalLengthSum) addLeaf(ctx context.Context, work *FreeformWork, span RationalSpan) error {
	if err := ctx.Err(); err != nil {
		return err
	}
	points := span.controls
	last := len(points) - 1
	// Allow one squared distance per polygon leg plus the chord. The largest
	// integer is the sum of three squares of differences of products. Pay for
	// that work, rational normalization, and accumulation ahead of the leaf.
	if err := work.Step(CostMul(uint64(24*len(points)), WidthUnits(4*span.bits+4))); err != nil {
		return err
	}
	chordSq := rationalDistanceSquared(&points[0], &points[last])
	lower, err := ChargedRatSqrtDown(work, chordSq)
	if err != nil {
		return err
	}
	s.lower.Add(proof.MustDyOf(lower))
	for i := range last {
		legSq := chordSq
		if last > 1 {
			legSq = rationalDistanceSquared(&points[i], &points[i+1])
		}
		upper, err := ChargedRatSqrtUp(work, legSq)
		if err != nil {
			return err
		}
		if proofbound.IsNonFinite(upper) {
			return rationalLengthRangeError()
		}
		s.upper.Add(proof.MustDyOf(upper))
	}
	return nil
}

// rationalDistanceSquared measures the exact Cartesian separation without
// rounding either end of the chord or polygon leg.
func rationalDistanceSquared(a, b *integerControl) *big.Rat {
	var squared, delta, term, denominator big.Int
	for axis := range 3 {
		delta.Mul(&b[axis], &a[3])
		term.Mul(&a[axis], &b[3])
		delta.Sub(&delta, &term)
		squared.Add(&squared, delta.Mul(&delta, &delta))
	}
	denominator.Mul(&a[3], &b[3])
	return new(big.Rat).SetFrac(&squared, denominator.Mul(&denominator, &denominator))
}

func rationalLengthRangeError() error {
	return fmt.Errorf("%w: rational span length exceeds the measurement range", decaderr.ErrUnsupported)
}
