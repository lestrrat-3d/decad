package freeform

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/polynomial"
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
	if !unitParameter(u) || !unitParameter(v) {
		return [3]*big.Rat{}, fmt.Errorf("%w: rational patch parameters must lie in [0,1]", decaderr.ErrDegenerate)
	}
	width := RatBitWidth(u, v)
	if width > maxRationalSpanInputBits {
		return [3]*big.Rat{}, fmt.Errorf("%w: rational patch parameter is too wide", decaderr.ErrUnsupported)
	}
	count := 8 * p.rows * (p.columns*p.columns + p.rows)
	if err := p.charge(ctx, work, uint64(count), p.bits+(p.rows+p.columns)*width); err != nil {
		return [3]*big.Rat{}, err
	}
	var h [4]*big.Rat
	for axis := range h {
		column := make([]*big.Rat, p.rows)
		row := make([]*big.Rat, p.columns)
		for i := range column {
			for j := range row {
				row[j] = new(big.Rat).SetInt(&p.control(i, j)[axis])
			}
			column[i] = polynomial.BernsteinValue(row, v)
		}
		h[axis] = polynomial.BernsteinValue(column, u)
	}
	var point [3]*big.Rat
	for axis := range point {
		point[axis] = h[axis].Quo(h[axis], h[3])
	}
	return point, nil
}

func unitParameter(t *big.Rat) bool {
	return t != nil && t.Sign() >= 0 && t.Num().Cmp(t.Denom()) <= 0
}

// Bounds encloses each Cartesian coordinate of the patch in the hull of the
// homogeneous control coordinate divided by its positive weight.
func (p RationalPatch) Bounds(ctx context.Context, work *FreeformWork) ([3]proofbound.RatInterval, error) {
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

// splitHalf restricts the patch on either side of the middle parameter.
func (p RationalPatch) splitHalf(
	ctx context.Context,
	work *FreeformWork,
	alongU bool,
) (RationalPatch, RationalPatch, error) {
	length, lines, stride := p.columns, p.rows, 1
	if alongU {
		length, lines, stride = p.rows, p.columns, p.columns
	}
	ops := uint64(lines * (2*length*length + 18*length))
	if err := p.charge(ctx, work, ops, p.bits+length-1); err != nil {
		return RationalPatch{}, RationalPatch{}, err
	}
	left, right := p, p
	left.controls = make([]integerControl, len(p.controls))
	right.controls = make([]integerControl, len(p.controls))
	left.bits, right.bits = 0, 0
	level := make([]integerControl, length)
	for line := range lines {
		start := line * p.columns
		if alongU {
			start = line
		}
		for i := range level {
			for axis := range 4 {
				level[i][axis].Set(&p.controls[start+i*stride][axis])
			}
		}
		for last := length - 1; last >= 0; last-- {
			first := start + (length-1-last)*stride
			end := start + last*stride
			for axis := range 4 {
				l := &left.controls[first][axis]
				r := &right.controls[end][axis]
				l.Lsh(&level[0][axis], uint(last))
				r.Lsh(&level[last][axis], uint(last))
				left.bits = max(left.bits, l.BitLen())
				right.bits = max(right.bits, r.BitLen())
			}
			for i := range last {
				for axis := range 4 {
					level[i][axis].Add(&level[i][axis], &level[i+1][axis])
				}
			}
		}
	}
	return left, right, nil
}
