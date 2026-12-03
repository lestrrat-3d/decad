package freeform

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// RationalPatch is a positive-weight tensor Bernstein net on [0,1]².
// The controls are immutable and share one homogeneous integer scale.
type RationalPatch struct {
	controls []integerControl
	rows     int
	columns  int
	bits     int
}

// NewRationalPatch copies controls in row order. A row fixes u and varies v.
func NewRationalPatch(
	ctx context.Context,
	work *FreeformWork,
	uDegree, vDegree int,
	controls []HomogeneousControl,
) (RationalPatch, error) {
	if err := ctx.Err(); err != nil {
		return RationalPatch{}, err
	}
	if uDegree < 1 || vDegree < 1 {
		return RationalPatch{}, fmt.Errorf("%w: a rational patch needs two controls in each direction", decaderr.ErrDegenerate)
	}
	if uDegree > MaxRationalSpanDegree || vDegree > MaxRationalSpanDegree {
		return RationalPatch{}, fmt.Errorf("%w: a rational patch exceeds degree %d", decaderr.ErrUnsupported, MaxRationalSpanDegree)
	}
	rows, columns := uDegree+1, vDegree+1
	if len(controls) != rows*columns {
		return RationalPatch{}, fmt.Errorf("%w: patch dimensions use %d controls", decaderr.ErrDegenerate, rows*columns)
	}
	integer, bits, err := liftHomogeneousControls(ctx, work, controls)
	if err != nil {
		return RationalPatch{}, err
	}
	return RationalPatch{controls: integer, rows: rows, columns: columns, bits: bits}, nil
}

func (p RationalPatch) control(i, j int) *integerControl {
	return &p.controls[i*p.columns+j]
}

func (p RationalPatch) charge(ctx context.Context, work *FreeformWork, count uint64, width int) error {
	if err := ctx.Err(); err != nil {
		return err
	}
	return work.Step(CostMul(count, WidthUnits(width)))
}

// At returns the exact point for the given parameters.
func (p RationalPatch) At(ctx context.Context, work *FreeformWork, u, v *big.Rat) ([3]*big.Rat, error) {
	if len(p.controls) == 0 {
		return [3]*big.Rat{}, decaderr.ErrDegenerate
	}
	if !unitParameter(u) || !unitParameter(v) {
		return [3]*big.Rat{}, fmt.Errorf("%w: rational patch parameters must lie in [0,1]", decaderr.ErrDegenerate)
	}
	width := RatBitWidth(u, v)
	if width > maxRationalSpanInputBits {
		return [3]*big.Rat{}, fmt.Errorf("%w: rational patch parameter is too wide", decaderr.ErrUnsupported)
	}
	count := 12*len(p.controls) + 16*(p.rows+p.columns)
	if err := p.charge(ctx, work, uint64(count), p.bits+(p.rows+p.columns)*width); err != nil {
		return [3]*big.Rat{}, err
	}
	uWeights := integerBernsteinWeights(p.rows-1, u)
	vWeights := integerBernsteinWeights(p.columns-1, v)
	var h integerControl
	var weight, term big.Int
	for i := range uWeights {
		for j := range vWeights {
			weight.Mul(&uWeights[i], &vWeights[j])
			point := p.control(i, j)
			for axis := range h {
				h[axis].Add(&h[axis], term.Mul(&point[axis], &weight))
			}
		}
	}
	return coordinates(&h), nil
}

// integerBernsteinWeights omits the common parameter denominator to the
// given degree. It cancels when dehomogenizing the evaluated point.
func integerBernsteinWeights(degree int, parameter *big.Rat) []big.Int {
	low := new(big.Int).Sub(parameter.Denom(), parameter.Num())
	lower, upper := make([]big.Int, degree+1), make([]big.Int, degree+1)
	lower[0].SetInt64(1)
	upper[0].SetInt64(1)
	for i := 1; i <= degree; i++ {
		lower[i].Mul(&lower[i-1], low)
		upper[i].Mul(&upper[i-1], parameter.Num())
	}
	var binomial big.Int
	for i := range upper {
		binomial.Binomial(int64(degree), int64(i))
		upper[i].Mul(&upper[i], &lower[degree-i])
		upper[i].Mul(&upper[i], &binomial)
	}
	return upper
}

func unitParameter(t *big.Rat) bool {
	return t != nil && t.Sign() >= 0 && t.Num().Cmp(t.Denom()) <= 0
}

// Bounds encloses each Cartesian coordinate of the patch in the hull of the
// homogeneous control coordinate divided by its positive weight.
func (p RationalPatch) Bounds(ctx context.Context, work *FreeformWork) ([3]proofbound.RatInterval, error) {
	if len(p.controls) == 0 {
		return [3]proofbound.RatInterval{}, decaderr.ErrDegenerate
	}
	if err := p.charge(ctx, work, uint64(12*len(p.controls)), p.bits); err != nil {
		return [3]proofbound.RatInterval{}, err
	}
	var out [3]proofbound.RatInterval
	for axis := range out {
		row := make([]*big.Rat, len(p.controls))
		for i := range row {
			row[i] = new(big.Rat).SetFrac(&p.controls[i][axis], &p.controls[i][3])
		}
		out[axis] = rationalHull(row)
	}
	return out, nil
}

// DerivativeBounds encloses the two Cartesian partial derivatives. Each
// homogeneous partial is a tensor Bernstein net of exact control differences.
func (p RationalPatch) DerivativeBounds(ctx context.Context, work *FreeformWork) ([2][3]proofbound.RatInterval, error) {
	var out [2][3]proofbound.RatInterval
	if len(p.controls) == 0 {
		return out, decaderr.ErrDegenerate
	}
	if err := p.charge(ctx, work, uint64(32*len(p.controls)), 2*p.bits+12); err != nil {
		return out, err
	}
	h := p.homogeneousHull(0, 0, 1)
	denominator := proofbound.IntervalSquare(h[3])
	for direction, degree := range [2]int{p.rows - 1, p.columns - 1} {
		du, dv := 1-direction, direction
		d := p.homogeneousHull(du, dv, degree)
		for axis := range out[direction] {
			numerator := proofbound.IntervalSub(
				proofbound.IntervalMul(d[axis], h[3]),
				proofbound.IntervalMul(h[axis], d[3]),
			)
			out[direction][axis], _ = proofbound.IntervalQuo(numerator, denominator)
		}
	}
	return out, nil
}

func (p RationalPatch) homogeneousHull(du, dv, multiplier int) [4]proofbound.RatInterval {
	var hull [4]proofbound.RatInterval
	factor := big.NewInt(int64(multiplier))
	for axis := range hull {
		lo, hi := new(big.Int), new(big.Int)
		for i := range p.rows - du {
			for j := range p.columns - dv {
				value := &p.control(i+du, j+dv)[axis]
				if du+dv != 0 {
					var delta big.Int
					delta.Sub(value, &p.control(i, j)[axis])
					value = delta.Mul(&delta, factor)
				}
				if (i == 0 && j == 0) || value.Cmp(lo) < 0 {
					lo.Set(value)
				}
				if (i == 0 && j == 0) || value.Cmp(hi) > 0 {
					hi.Set(value)
				}
			}
		}
		hull[axis] = proofbound.Interval(new(big.Rat).SetInt(lo), new(big.Rat).SetInt(hi))
	}
	return hull
}
