package freeform

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/r3"
)

// A cell uses the two triangles through the diagonal from (0,0) to (1,1).
// Corner numbers are u + 2*v. Dyadic scaling preserves their binary rounding
// in the exact comparison of the Bernstein residual with the chord target.
type patchChord struct {
	corners [4]r3.Vec
	integer [4][3]big.Int
	target  big.Int
	shift   uint
}

func (p RationalPatch) cellChord(target *big.Rat) (patchChord, error) {
	var chord patchChord
	var endpoints [4][3]*big.Rat
	places := target.Denom().BitLen() - 1
	for i := range chord.corners {
		control := p.control((i%2)*(p.rows-1), (i/2)*(p.columns-1))
		point, err := roundedControl(control)
		if err != nil {
			return patchChord{}, err
		}
		chord.corners[i] = point
		for axis, coordinate := range [3]float64{point.X, point.Y, point.Z} {
			scalar := new(big.Rat).SetFloat64(coordinate)
			endpoints[i][axis] = scalar
			places = max(places, scalar.Denom().BitLen()-1)
		}
	}
	// Two extra bits preserve the quarter factor of the mixed difference.
	places += 2
	chord.shift = uint(places)
	chord.target.Lsh(target.Num(), uint(places-target.Denom().BitLen()+1))
	for i := range chord.integer {
		for axis := range 3 {
			scalar := endpoints[i][axis]
			chord.integer[i][axis].Lsh(scalar.Num(), uint(places-scalar.Denom().BitLen()+1))
		}
	}
	var difference big.Int
	for axis := range 3 {
		difference.Sub(&chord.integer[0][axis], &chord.integer[1][axis])
		difference.Sub(&difference, &chord.integer[2][axis])
		difference.Add(&difference, &chord.integer[3][axis])
		difference.Abs(&difference).Rsh(&difference, 2)
		chord.target.Sub(&chord.target, &difference)
	}
	return chord, nil
}

// certifyCell compares P-W*B against the elevated positive W, with B the
// bilinear interpolant of the rounded corners. cellChord deducts the maximum
// distance from B to the affine triangle maps from the target separately.
func (p RationalPatch) certifyCell(ctx context.Context, work *FreeformWork, chord *patchChord) (bool, error) {
	if chord.target.Sign() <= 0 {
		return false, nil
	}
	// Each elevated control combines at most four original controls.
	// Reserve the cost before doing the coefficient comparisons.
	ops := uint64(48 * (p.rows + 1) * (p.columns + 1))
	if err := p.charge(ctx, work, ops, p.bits+int(chord.shift)+12); err != nil {
		return false, err
	}
	var position, bilinear [3]big.Int
	var weight, limit, residual, difference, scalar, term big.Int
	for i := 0; i <= p.rows; i++ {
		for j := 0; j <= p.columns; j++ {
			weight.SetInt64(0)
			for axis := range 3 {
				position[axis].SetInt64(0)
				bilinear[axis].SetInt64(0)
			}
			for a := max(0, i+1-p.rows); a <= min(i, 1); a++ {
				for b := max(0, j+1-p.columns); b <= min(j, 1); b++ {
					factorU := [2]int{p.rows - i, i}[a]
					factorV := [2]int{p.columns - j, j}[b]
					scalar.SetInt64(int64(factorU * factorV))
					control := p.control(i-a, j-b)
					term.Mul(&control[3], &scalar)
					weight.Add(&weight, &term)
					corner := a + 2*b
					for axis := range 3 {
						difference.Mul(&control[axis], &scalar)
						position[axis].Add(&position[axis], &difference)
						difference.Mul(&term, &chord.integer[corner][axis])
						bilinear[axis].Add(&bilinear[axis], &difference)
					}
				}
			}
			residual.SetInt64(0)
			for axis := range 3 {
				difference.Lsh(&position[axis], chord.shift)
				difference.Sub(&difference, &bilinear[axis]).Abs(&difference)
				residual.Add(&residual, &difference)
			}
			limit.Mul(&weight, &chord.target)
			if residual.Cmp(&limit) > 0 {
				return false, nil
			}
		}
	}
	return true, nil
}

// patchCells certifies a uniform dyadic grid in parameter order.
func (p RationalPatch) patchCells(
	ctx context.Context,
	work *FreeformWork,
	uDepth, vDepth int,
	target *big.Rat,
	counts *int,
) (bool, error) {
	if uDepth > 0 || vDepth > 0 {
		left, right, err := p.splitHalf(ctx, work, uDepth >= vDepth)
		if err != nil {
			return false, err
		}
		if uDepth >= vDepth {
			uDepth--
		} else {
			vDepth--
		}
		ok, err := left.patchCells(ctx, work, uDepth, vDepth, target, counts)
		if err != nil || !ok {
			return ok, err
		}
		return right.patchCells(ctx, work, uDepth, vDepth, target, counts)
	}
	chord, err := p.cellChord(target)
	if err != nil {
		return false, err
	}
	ok, err := p.certifyCell(ctx, work, &chord)
	if ok {
		*counts += 1
	}
	return ok, err
}

func (p RationalPatch) checkGrid(
	ctx context.Context,
	work *FreeformWork,
	uDepth, vDepth int,
	target float64,
) (int, error) {
	tolerance := new(big.Rat).SetFloat64(target)
	if tolerance == nil || tolerance.Sign() <= 0 {
		return 0, fmt.Errorf("%w: invalid rational patch chord", decaderr.ErrDegenerate)
	}
	var cells int
	ok, err := p.patchCells(ctx, work, uDepth, vDepth, tolerance, &cells)
	if err != nil {
		return cells, err
	}
	if !ok {
		return cells, fmt.Errorf("%w: rational patch grid misses chord", decaderr.ErrUnsupported)
	}
	return cells, nil
}
