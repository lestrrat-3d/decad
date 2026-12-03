package spherecylcut

import (
	"context"
	"fmt"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/polynomial"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// The Chebyshev–Lobatto nodes are rounded to the nearest multiple of 2^-20
// on [0,1]. The first and last nodes are the common interval endpoints.
var fitNodes = [...][]int64{
	{0, 153560, 524288, 895016, 1048576},
	{0, 39909, 153560, 323652, 524288, 724924, 895016, 1008667, 1048576},
	{0, 17865, 70241, 153560, 262144, 388592, 524288, 659984, 786432, 895016, 978335, 1030711, 1048576},
}

type rootFit struct {
	control polynomial.RatPoly // q in the normalized interval parameter
	bound   float64
}

func fitRoot(ctx context.Context, work *freeform.FreeformWork, s source, witnessBound float64) (rootFit, error) {
	if proofbound.IsNonFinite(witnessBound) || witnessBound <= 0 {
		return rootFit{}, fmt.Errorf("%w: sphere cut needs a positive comparison mesh bound", decaderr.ErrUnsupported)
	}
	target := minRat(big.NewRat(1, 10000), new(big.Rat).Quo(polynomial.MustRatOf(witnessBound), big.NewRat(4, 1)))
	rangeWidth := new(big.Rat).Sub(s.radicalMax, s.radicalMin)
	radical := polynomial.RatPoly{s.radicalMin, rangeWidth}
	maxRoot := new(big.Rat).Sub(s.center[2], s.bottom)
	minRoot := new(big.Rat).Abs(new(big.Rat).Sub(s.top, s.center[2]))
	width := freeform.RatBitWidth(s.radicalMin, rangeWidth, maxRoot, minRoot)
	for _, nodes := range fitNodes {
		degree := len(nodes) - 1
		// The sample roots and Newton interpolation have fixed node widths.
		if err := fitCharge(ctx, work, uint64(8*len(nodes)*len(nodes)), width+40*degree); err != nil {
			return rootFit{}, err
		}
		q := interpolateRoot(radical, nodes)
		basis := powerBasis(degree)
		qBernstein := basis.convert(q)
		minHeightRoot := minRat(qBernstein...)
		if minHeightRoot.Cmp(minRoot) <= 0 || maxRat(qBernstein...).Cmp(maxRoot) >= 0 {
			continue
		}
		coefficientWidth := freeform.RatBitWidth(q...)
		if err := fitCharge(ctx, work, uint64(12*len(nodes)*len(nodes)), 2*coefficientWidth+12*degree); err != nil {
			return rootFit{}, err
		}
		squaredResidual := polynomial.RpSub(polynomial.RpMul(q, q), radical)
		residual := new(big.Rat)
		for _, c := range powerBasis(2 * degree).convert(squaredResidual) {
			residual.Set(maxRat(residual, new(big.Rat).Abs(c)))
		}
		rootFloor := gridRoot(s.radicalMin, false)
		divisor := new(big.Rat).Add(minHeightRoot, rootFloor)
		bound := proofbound.RatFloatUp(residual.Quo(residual, divisor))
		if !proofbound.IsNonFinite(bound) && polynomial.MustRatOf(bound).Cmp(target) <= 0 {
			return rootFit{control: q, bound: bound}, nil
		}
	}
	return rootFit{}, fmt.Errorf("%w: could not certify the spherical graph at degree 12", decaderr.ErrUnsupported)
}

func fitCharge(ctx context.Context, work *freeform.FreeformWork, count uint64, coefficientBits int) error {
	if err := ctx.Err(); err != nil {
		return err
	}
	return work.Step(freeform.CostMul(count, freeform.WidthUnits(coefficientBits)))
}

func interpolateRoot(radical polynomial.RatPoly, nodes []int64) polynomial.RatPoly {
	x, values := make([]*big.Rat, len(nodes)), make([]*big.Rat, len(nodes))
	for i, node := range nodes {
		x[i] = big.NewRat(node, 1<<20)
		values[i] = gridRoot(polynomial.RpEval(radical, x[i]), true)
	}
	// Newton's divided differences need one pass per order. The final
	// Horner pass expands to the power basis used for the homogeneous fit.
	for order := 1; order < len(nodes); order++ {
		for i := len(nodes) - 1; i >= order; i-- {
			values[i].Sub(values[i], values[i-1]).
				Quo(values[i], new(big.Rat).Sub(x[i], x[i-order]))
		}
	}
	p := polynomial.RatPoly{values[len(nodes)-1]}
	for i := len(nodes) - 2; i >= 0; i-- {
		factor := polynomial.RatPoly{new(big.Rat).Neg(x[i]), big.NewRat(1, 1)}
		p = polynomial.RpAdd(polynomial.RpMul(p, factor), polynomial.RatPoly{values[i]})
	}
	return p
}

// gridRoot returns the lower or nearest exact grid point on the 2^-40 grid.
// Integer square root certifies the lower point. Comparing the squared
// midpoint decides nearest, with a tie resolved by the grid index parity.
func gridRoot(q *big.Rat, nearest bool) *big.Rat {
	var numer, lower, midpoint, rhs big.Int
	numer.Lsh(q.Num(), 80)
	lower.Quo(&numer, q.Denom()).Sqrt(&lower)
	if nearest {
		midpoint.Lsh(&lower, 1).Add(&midpoint, big.NewInt(1))
		rhs.Mul(&midpoint, &midpoint).Mul(&rhs, q.Denom())
		cmp := numer.Lsh(&numer, 2).Cmp(&rhs)
		if cmp > 0 || cmp == 0 && lower.Bit(0) == 1 {
			lower.Add(&lower, big.NewInt(1))
		}
	}
	return new(big.Rat).SetFrac(&lower, big.NewInt(1<<40))
}

type bernsteinBasis [][]big.Rat

func powerBasis(degree int) bernsteinBasis {
	weights := make(bernsteinBasis, degree+1)
	choose := make([]big.Int, degree+1)
	for j := range choose {
		choose[j].Binomial(int64(degree), int64(j))
	}
	for i := range weights {
		weights[i] = make([]big.Rat, i+1)
		var a big.Int
		for j := range weights[i] {
			a.Binomial(int64(i), int64(j))
			weights[i][j].SetFrac(&a, &choose[j])
		}
	}
	return weights
}

func (basis bernsteinBasis) convert(p polynomial.RatPoly) []*big.Rat {
	out := make([]*big.Rat, len(basis))
	var term big.Rat
	for i, factors := range basis {
		out[i] = new(big.Rat)
		for j := range min(len(factors), len(p)) {
			out[i].Add(out[i], term.Mul(p[j], &factors[j]))
		}
	}
	return out
}

func minRat(values ...*big.Rat) *big.Rat {
	return slices.MinFunc(values, (*big.Rat).Cmp)
}

func maxRat(values ...*big.Rat) *big.Rat {
	return slices.MaxFunc(values, (*big.Rat).Cmp)
}

func square(a *big.Rat) *big.Rat { return new(big.Rat).Mul(a, a) }
