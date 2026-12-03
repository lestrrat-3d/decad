package freeform

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/polynomial"
)

// checkPolarPatches authenticates the four cap charts and their ruled walls.
// Each chart's angular parameter runs counter-clockwise from one seam to the next.
func checkPolarPatches(ctx context.Context, work *FreeformWork, caps, walls [4]RationalPatch) error {
	for i, capPatch := range caps {
		wall := walls[i]
		if len(capPatch.controls) == 0 || len(wall.controls) == 0 ||
			capPatch.rows != wall.rows || capPatch.columns != caps[0].columns || wall.columns != 2 {
			return fmt.Errorf("%w: incompatible polar chart degrees", decaderr.ErrUnsupported)
		}
	}
	reference := polarReference{
		pole: caps[0].control(0, 0), bottom: walls[0].control(0, 0), width: max(caps[0].bits, walls[0].bits),
	}
	for i, capPatch := range caps {
		wall := walls[i]
		if err := checkPolarChart(ctx, work, capPatch, wall, reference); err != nil {
			return fmt.Errorf("polar chart %d: %w", i, err)
		}
		next := caps[(i+1)%len(caps)]
		width := capPatch.bits + next.bits
		if err := capPatch.charge(ctx, work, uint64(12*capPatch.columns), width); err != nil {
			return err
		}
		endWeight, startWeight := &capPatch.control(capPatch.rows-1, 0)[3], &next.control(0, 0)[3]
		for j := range capPatch.columns {
			if !sameControls(capPatch.control(capPatch.rows-1, j), next.control(0, j), endWeight, startWeight) {
				return fmt.Errorf("%w: polar charts %d and %d differ along their seam",
					decaderr.ErrUnsupported, i, (i+1)%len(caps))
			}
		}
	}
	return nil
}

type polarReference struct {
	pole, bottom *integerControl
	width        int
}

func checkPolarChart(ctx context.Context, work *FreeformWork, capPatch, wall RationalPatch, reference polarReference) error {
	pole, bottom := reference.pole, reference.bottom
	width := 2*max(capPatch.bits, wall.bits, reference.width) + 1
	if err := capPatch.charge(ctx, work, uint64(12*len(capPatch.controls)+32*capPatch.rows), width); err != nil {
		return err
	}
	last := capPatch.columns - 1
	rim := make([][2]big.Int, capPatch.rows)
	capWeight, wallWeight := &capPatch.control(0, last)[3], &wall.control(0, 1)[3]
	for i := range capPatch.rows {
		center, outer := capPatch.control(i, 0), capPatch.control(i, last)
		if !sameControls(center, pole, &center[3], &pole[3]) {
			return fmt.Errorf("%w: cap row does not collapse to the shared pole", decaderr.ErrUnsupported)
		}
		if !radialCapRow(capPatch, i, bottom) {
			return fmt.Errorf("%w: cap row lacks affine radial projection or positive height", decaderr.ErrUnsupported)
		}
		lower, upper := wall.control(i, 0), wall.control(i, 1)
		if !sameControls(outer, upper, capWeight, wallWeight) || !verticalWall(lower, upper, bottom) {
			return fmt.Errorf("%w: ruled wall does not meet the rim and shared bottom", decaderr.ErrUnsupported)
		}
		var term big.Int
		for axis := range rim[i] {
			rim[i][axis].Mul(&outer[axis], &pole[3])
			rim[i][axis].Sub(&rim[i][axis], term.Mul(&pole[axis], &outer[3]))
		}
	}
	return checkPolarRim(ctx, work, rim, width)
}

// sameControls compares two homogeneous controls at the scale fixed by the
// first pair of weights on their shared row.
func sameControls(a, b *integerControl, aWeight, bWeight *big.Int) bool {
	var left, right big.Int
	for axis := range a {
		if left.Mul(&a[axis], bWeight).Cmp(right.Mul(&b[axis], aWeight)) != 0 {
			return false
		}
	}
	return true
}

func radialCapRow(patch RationalPatch, row int, bottom *integerControl) bool {
	degree := patch.columns - 1
	start, end := patch.control(row, 0), patch.control(row, degree)
	var base, height, actual, expected, term, a, b big.Int
	base.Mul(&bottom[2], &start[3])
	d := big.NewInt(int64(degree))
	for j := range patch.columns {
		control := patch.control(row, j)
		if control[3].Cmp(&start[3]) != 0 || height.Mul(&control[2], &bottom[3]).Cmp(&base) <= 0 {
			return false
		}
		a.SetInt64(int64(degree - j))
		b.SetInt64(int64(j))
		for axis := range 2 {
			expected.Mul(&start[axis], &a)
			expected.Add(&expected, term.Mul(&end[axis], &b))
			if actual.Mul(&control[axis], d).Cmp(&expected) != 0 {
				return false
			}
		}
	}
	return true
}

func verticalWall(lower, upper, bottom *integerControl) bool {
	var left, right big.Int
	return lower[3].Cmp(&upper[3]) == 0 && lower[0].Cmp(&upper[0]) == 0 &&
		lower[1].Cmp(&upper[1]) == 0 &&
		left.Mul(&lower[2], &bottom[3]).Cmp(right.Mul(&bottom[2], &lower[3])) == 0
}

func checkPolarRim(ctx context.Context, work *FreeformWork, rim [][2]big.Int, width int) error {
	if err := ctx.Err(); err != nil {
		return err
	}
	n := len(rim)
	if err := work.Step(CostMul(uint64(4*n*n+16*n), WidthUnits(2*width+3*n))); err != nil {
		return err
	}
	start, end := &rim[0], &rim[n-1]
	if determinantSign(start, end) <= 0 {
		return fmt.Errorf("%w: polar chart needs a positive angular sector below a half turn", decaderr.ErrUnsupported)
	}
	x, y := make([]*big.Rat, n), make([]*big.Rat, n)
	for i := range rim {
		if determinantSign(start, &rim[i]) < 0 || determinantSign(&rim[i], end) < 0 {
			return fmt.Errorf("%w: rim control leaves its angular sector", decaderr.ErrUnsupported)
		}
		x[i], y[i] = new(big.Rat).SetInt(&rim[i][0]), new(big.Rat).SetInt(&rim[i][1])
	}
	// The weight derivative drops out of det(A/W, (A/W)').
	determinant := polynomial.BernsteinSub(
		polynomial.BernsteinMul(x, polynomial.BernsteinDeriv(y)),
		polynomial.BernsteinMul(y, polynomial.BernsteinDeriv(x)),
	)
	for _, coefficient := range determinant {
		if coefficient.Sign() <= 0 {
			return fmt.Errorf("%w: rim angular derivative is not proved positive", decaderr.ErrUnsupported)
		}
	}
	return nil
}

func determinantSign(a, b *[2]big.Int) int {
	var left, right big.Int
	return left.Mul(&a[0], &b[1]).Cmp(right.Mul(&a[1], &b[0]))
}
