package freeform

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/polynomial"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// MaxRationalSpanDegree is the compact STEP degree ceiling. Native span proofs
// use the same ceiling so a single untrusted record cannot hide a larger net.
const MaxRationalSpanDegree = 25

// A size ceiling bounds the integers materialized when clearing denominators.
// Subsequent dyadic subdivision growth is charged before allocating each cell.
const maxRationalSpanInputBits = 4096

// HomogeneousControl is (w*x, w*y, w*z, w), with w strictly positive.
type HomogeneousControl [4]*big.Rat

type integerControl [4]big.Int

// RationalSpan holds a positive-weight Bernstein control net on [0,1]. All
// control coordinates are scaled by one common integer. The net is immutable.
// Its operations charge the caller's shared FreeformWork before exact work.
type RationalSpan struct {
	controls []integerControl
	bits     int
}

// NewRationalSpan validates and copies a native homogeneous control net.
func NewRationalSpan(ctx context.Context, work *FreeformWork, controls []HomogeneousControl) (RationalSpan, error) {
	if err := ctx.Err(); err != nil {
		return RationalSpan{}, err
	}
	n := len(controls)
	if n < 2 {
		return RationalSpan{}, fmt.Errorf("%w: a rational span needs two controls", decaderr.ErrDegenerate)
	}
	if n-1 > MaxRationalSpanDegree {
		return RationalSpan{}, fmt.Errorf("%w: rational span degree %d exceeds %d", decaderr.ErrUnsupported, n-1, MaxRationalSpanDegree)
	}
	integer, bits, err := liftHomogeneousControls(ctx, work, controls)
	if err != nil {
		return RationalSpan{}, err
	}
	return RationalSpan{controls: integer, bits: bits}, nil
}

// liftHomogeneousControls makes a common integer scale for a span or patch.
// Each coefficient is checked before computing the common denominator.
func liftHomogeneousControls(
	ctx context.Context,
	work *FreeformWork,
	controls []HomogeneousControl,
) ([]integerControl, int, error) {
	n := len(controls)
	if err := work.Step(uint64(4 * n)); err != nil {
		return nil, 0, err
	}
	width := 0
	for _, point := range controls {
		for _, coordinate := range point {
			if coordinate == nil {
				return nil, 0, fmt.Errorf("%w: missing rational control coordinate", decaderr.ErrDegenerate)
			}
			width = max(width, RatBitWidth(coordinate))
		}
		if point[3].Sign() <= 0 {
			return nil, 0, fmt.Errorf("%w: rational span needs positive weights", decaderr.ErrDegenerate)
		}
	}
	if width > maxRationalSpanInputBits {
		return nil, 0, fmt.Errorf("%w: rational control coefficient is too wide", decaderr.ErrUnsupported)
	}

	denominator := big.NewInt(1)
	for _, point := range controls {
		for _, coordinate := range point {
			if err := work.Step(CostMul(4, WidthUnits(max(denominator.BitLen(), width)))); err != nil {
				return nil, 0, err
			}
			var divisor big.Int
			divisor.GCD(nil, nil, denominator, coordinate.Denom())
			denominator.Quo(denominator, &divisor)
			denominator.Mul(denominator, coordinate.Denom())
			if denominator.BitLen() > maxRationalSpanInputBits {
				return nil, 0, fmt.Errorf("%w: rational span common denominator is too wide", decaderr.ErrUnsupported)
			}
		}
	}
	if err := ctx.Err(); err != nil {
		return nil, 0, err
	}
	if err := work.Step(CostMul(uint64(8*n), WidthUnits(width+denominator.BitLen()))); err != nil {
		return nil, 0, err
	}
	out := make([]integerControl, n)
	bits := 0
	for i, point := range controls {
		for j, coordinate := range point {
			out[i][j].Quo(denominator, coordinate.Denom())
			out[i][j].Mul(&out[i][j], coordinate.Num())
			bits = max(bits, out[i][j].BitLen())
		}
	}
	return out, bits, nil
}

func (s RationalSpan) charge(ctx context.Context, work *FreeformWork, count uint64) error {
	if err := ctx.Err(); err != nil {
		return err
	}
	return work.Step(CostMul(count, WidthUnits(s.bits)))
}

// At returns the exact point at t on [0,1]. Integer de Casteljau omits the
// common parameter denominator, which cancels when dividing by the weight.
func (s RationalSpan) At(ctx context.Context, work *FreeformWork, t *big.Rat) ([3]*big.Rat, error) {
	if t == nil || t.Sign() < 0 || t.Cmp(big.NewRat(1, 1)) > 0 {
		return [3]*big.Rat{}, fmt.Errorf("%w: rational parameter must lie in [0,1]", decaderr.ErrDegenerate)
	}
	n := len(s.controls)
	width := RatBitWidth(t)
	if width > maxRationalSpanInputBits {
		return [3]*big.Rat{}, fmt.Errorf("%w: rational parameter is too wide", decaderr.ErrUnsupported)
	}
	if err := ctx.Err(); err != nil {
		return [3]*big.Rat{}, err
	}
	if err := work.Step(CostMul(uint64(6*n*n), WidthUnits(s.bits+n*width))); err != nil {
		return [3]*big.Rat{}, err
	}
	upper := new(big.Int).Set(t.Num())
	lower := new(big.Int).Sub(t.Denom(), upper)
	level := s.copyControls()
	var term big.Int
	for last := n - 1; last > 0; last-- {
		for i := range last {
			for axis := range 4 {
				term.Mul(&level[i+1][axis], upper)
				level[i][axis].Mul(&level[i][axis], lower)
				level[i][axis].Add(&level[i][axis], &term)
			}
		}
	}
	return coordinates(&level[0]), nil
}

func (s RationalSpan) copyControls() []integerControl {
	controls := make([]integerControl, len(s.controls))
	for i := range controls {
		for axis := range 4 {
			controls[i][axis].Set(&s.controls[i][axis])
		}
	}
	return controls
}

func coordinates(point *integerControl) [3]*big.Rat {
	var out [3]*big.Rat
	for i := range out {
		out[i] = new(big.Rat).SetFrac(&point[i], &point[3])
	}
	return out
}

func rationalHull(row []*big.Rat) proofbound.RatInterval {
	lo, hi := row[0], row[0]
	for _, value := range row[1:] {
		if value.Cmp(lo) < 0 {
			lo = value
		}
		if value.Cmp(hi) > 0 {
			hi = value
		}
	}
	return proofbound.Interval(lo, hi)
}

// DerivativeBounds encloses each Cartesian component of the derivative with
// respect to this span's parameter. Positive weights bound the denominator
// away from zero throughout the span.
func (s RationalSpan) DerivativeBounds(ctx context.Context, work *FreeformWork) ([3]proofbound.RatInterval, error) {
	n := len(s.controls)
	if err := ctx.Err(); err != nil {
		return [3]proofbound.RatInterval{}, err
	}
	if err := work.Step(CostMul(uint64(12*n*n), WidthUnits(2*s.bits+3*n))); err != nil {
		return [3]proofbound.RatInterval{}, err
	}
	var rows [4][]*big.Rat
	for axis := range rows {
		rows[axis] = make([]*big.Rat, n)
		for i := range n {
			rows[axis][i] = new(big.Rat).SetInt(&s.controls[i][axis])
		}
	}
	weight := rows[3]
	weightDerivative := polynomial.BernsteinDeriv(weight)
	denominator := proofbound.IntervalSquare(rationalHull(weight))
	var bounds [3]proofbound.RatInterval
	for axis := range bounds {
		if err := ctx.Err(); err != nil {
			return [3]proofbound.RatInterval{}, err
		}
		position := rows[axis]
		numerator := polynomial.BernsteinSub(
			polynomial.BernsteinMul(polynomial.BernsteinDeriv(position), weight),
			polynomial.BernsteinMul(position, weightDerivative),
		)
		bounds[axis], _ = proofbound.IntervalQuo(rationalHull(numerator), denominator)
	}
	return bounds, nil
}

// LengthBounds brackets the span's length by its endpoint distance and the
// maximum speed over the unit interval. The ends are rounded outward.
func (s RationalSpan) LengthBounds(ctx context.Context, work *FreeformWork) (proofbound.RatInterval, error) {
	if err := s.charge(ctx, work, 36); err != nil {
		return proofbound.RatInterval{}, err
	}
	derivative, err := s.DerivativeBounds(ctx, work)
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	first := coordinates(&s.controls[0])
	last := coordinates(&s.controls[len(s.controls)-1])
	var chordSquared, speedSquared big.Rat
	for axis, interval := range derivative {
		delta := new(big.Rat).Sub(last[axis], first[axis])
		chordSquared.Add(&chordSquared, delta.Mul(delta, delta))
		speedSquared.Add(&speedSquared, proofbound.IntervalSquare(interval).Hi)
	}
	length, ok := proofbound.IntervalSqrt(proofbound.Interval(&chordSquared, &speedSquared))
	if !ok {
		return proofbound.RatInterval{}, fmt.Errorf("%w: rational span length exceeds the measurement range", decaderr.ErrUnsupported)
	}
	return length, nil
}
