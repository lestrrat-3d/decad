package spherecylcut

import (
	"context"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/polynomial"
	"github.com/lestrrat-3d/decad/internal/proof"
)

type charts struct {
	caps, walls [4]freeform.RationalPatch
	rims        [4]freeform.RationalSpan
}

func buildCharts(ctx context.Context, work *freeform.FreeformWork, s source, q rootFit) (charts, error) {
	n := len(q.control) - 1
	d, _ := polynomial.RatPolyOf(1, 0, 1)
	x, _ := polynomial.RatPolyOf(1, 0, -1)
	y, _ := polynomial.RatPolyOf(0, 2)
	x, y = polynomial.RpScale(x, s.radius), polynomial.RpScale(y, s.radius)
	powers := make([]polynomial.RatPoly, n+1)
	powers[0] = polynomial.RatPoly{big.NewRat(1, 1)}
	for i := range n {
		powers[i+1] = polynomial.RpMul(powers[i], d)
	}
	basis := powerBasis(2 * n)
	var out charts
	for i := range out.caps {
		rows := capRows{
			u: basis, d: d, powers: powers, x: x, y: y,
			source: s, fit: q.control,
		}
		capControls, err := rows.controls(ctx, work)
		if err != nil {
			return charts{}, err
		}
		if err := out.addQuarter(ctx, work, i, 2*n, capControls, s.bottom); err != nil {
			return charts{}, err
		}
		x, y = polynomial.RpNeg(y), x
	}
	return out, nil
}

func (c *charts) addQuarter(ctx context.Context, work *freeform.FreeformWork,
	quarter, degree int, capControls []freeform.HomogeneousControl, bottom *big.Rat,
) error {
	capPatch, err := freeform.NewRationalPatch(ctx, work, degree, degree, capControls)
	if err != nil {
		return err
	}
	wall := make([]freeform.HomogeneousControl, 0, 2*(degree+1))
	rim := make([]freeform.HomogeneousControl, degree+1)
	for i := range rim {
		rim[i] = capControls[(i+1)*(degree+1)-1]
		floor := rim[i]
		floor[2] = new(big.Rat).Mul(bottom, floor[3])
		wall = append(wall, floor, rim[i])
	}
	wallPatch, err := freeform.NewRationalPatch(ctx, work, degree, 1, wall)
	if err != nil {
		return err
	}
	rimSpan, err := freeform.NewRationalSpan(ctx, work, rim)
	if err != nil {
		return err
	}
	c.caps[quarter], c.walls[quarter], c.rims[quarter] = capPatch, wallPatch, rimSpan
	return nil
}

type capRows struct {
	u       bernsteinBasis
	d, x, y polynomial.RatPoly
	powers  []polynomial.RatPoly
	source  source
	fit     polynomial.RatPoly
}

func (r capRows) controls(ctx context.Context, work *freeform.FreeformWork) ([]freeform.HomogeneousControl, error) {
	n := len(r.fit) - 1
	height, err := r.heightPower(ctx, work)
	if err != nil {
		return nil, err
	}
	degree := 2 * n
	dim := degree + 1
	heightControls, err := tensorBernstein(ctx, work, r.u, height)
	if err != nil {
		return nil, err
	}
	x := r.u.convert(polynomial.RpMul(r.x, r.powers[n-1]))
	y := r.u.convert(polynomial.RpMul(r.y, r.powers[n-1]))
	weights := r.u.convert(r.powers[n])
	out := make([]freeform.HomogeneousControl, 0, dim*dim)
	for i, weight := range weights {
		for j := range dim {
			rho := big.NewRat(int64(j), int64(degree))
			out = append(out, freeform.HomogeneousControl{
				new(big.Rat).Mul(x[i], rho), new(big.Rat).Mul(y[i], rho), heightControls[i][j], weight,
			})
		}
	}
	return out, nil
}

// Each row fixes a radial power and lists its angular power coefficients.
// Horner lifts the normalized radical and q over D^degree without division
// at evaluation time. The denominator is the same for the wall and rim.
func (r capRows) heightPower(ctx context.Context, work *freeform.FreeformWork) ([]polynomial.RatPoly, error) {
	s := r.source
	base := new(big.Rat).Sub(s.radicalMax, s.radicalMin)
	base.Sub(base, square(s.center[0])).Sub(base, square(s.center[1]))
	offset := polynomial.RpAdd(polynomial.RpScale(r.x, s.center[0]), polynomial.RpScale(r.y, s.center[1]))
	rangeReciprocal := new(big.Rat).Inv(new(big.Rat).Sub(s.radicalMax, s.radicalMin))
	factor := [3]polynomial.RatPoly{
		polynomial.RpScale(r.d, new(big.Rat).Mul(base, rangeReciprocal)),
		polynomial.RpScale(offset, new(big.Rat).Mul(big.NewRat(2, 1), rangeReciprocal)),
		polynomial.RpScale(r.d, new(big.Rat).Neg(new(big.Rat).Mul(square(s.radius), rangeReciprocal))),
	}
	n := len(r.fit) - 1
	z := []polynomial.RatPoly{{r.fit[n]}}
	factorWidth := max(freeform.RatBitWidth(factor[0]...), freeform.RatBitWidth(factor[1]...), freeform.RatBitWidth(factor[2]...))
	for k := n - 1; k >= 0; k-- {
		width := factorWidth
		for _, row := range z {
			width = max(width, freeform.RatBitWidth(row...))
		}
		if err := fitCharge(ctx, work, uint64(16*(len(z)+2)*(len(z)+2)), width+3*factorWidth); err != nil {
			return nil, err
		}
		next := make([]polynomial.RatPoly, len(z)+2)
		for j, row := range z {
			for i, f := range factor {
				next[j+i] = polynomial.RpAdd(next[j+i], polynomial.RpMul(row, f))
			}
		}
		next[0] = polynomial.RpAdd(next[0], polynomial.RpScale(r.powers[n-k], r.fit[k]))
		z = next
	}
	for i, row := range z {
		z[i] = polynomial.RpNeg(row)
	}
	z[0] = polynomial.RpAdd(z[0], polynomial.RpScale(r.powers[n], s.center[2]))
	return z, nil
}

// tensorBernstein clears each denominator once. The two triangular sums
// share a scale, so their intermediate values need no rational reduction.
func tensorBernstein(ctx context.Context, work *freeform.FreeformWork,
	basis bernsteinBasis, coeffs []polynomial.RatPoly,
) ([][]*big.Rat, error) {
	dim := len(basis)
	coefficientDen, basisDen := big.NewInt(1), big.NewInt(1)
	var gcd, scale, term big.Int
	width := 0
	for i, row := range coeffs {
		rowWidth := freeform.RatBitWidth(row...)
		width = max(width, rowWidth)
		if err := fitCharge(ctx, work, 4*uint64(len(row)+len(basis[i])),
			coefficientDen.BitLen()+rowWidth+2*dim); err != nil {
			return nil, err
		}
		for _, c := range row {
			gcd.GCD(nil, nil, coefficientDen, c.Denom())
			coefficientDen.Quo(coefficientDen, &gcd).Mul(coefficientDen, c.Denom())
		}
		for _, f := range basis[i] {
			gcd.GCD(nil, nil, basisDen, f.Denom())
			basisDen.Quo(basisDen, &gcd).Mul(basisDen, f.Denom())
		}
	}
	// Two triangular matrix products, plus the canonical output fractions.
	// Allow for the shared denominator, both basis conversions and the sums.
	bits := width + coefficientDen.BitLen() + 2*basisDen.BitLen() + 2*dim
	rowWork := uint64(4 * dim * dim)
	magnitude := make([][]big.Int, dim)
	matrix := make([][]big.Int, dim)
	for i, row := range coeffs {
		if err := fitCharge(ctx, work, rowWork, bits); err != nil {
			return nil, err
		}
		magnitude[i] = make([]big.Int, len(row))
		for j, c := range row {
			scale.Quo(coefficientDen, c.Denom())
			magnitude[i][j].Mul(c.Num(), &scale)
		}
		matrix[i] = make([]big.Int, len(basis[i]))
		for j := range basis[i] {
			f := &basis[i][j]
			scale.Quo(basisDen, f.Denom())
			matrix[i][j].Mul(f.Num(), &scale)
		}
	}
	angular := make([][]big.Int, dim)
	for i, row := range magnitude {
		angular[i] = make([]big.Int, dim)
		for j, factors := range matrix {
			for k := range min(len(factors), len(row)) {
				term.Mul(&factors[k], &row[k])
				angular[i][j].Add(&angular[i][j], &term)
			}
		}
	}
	den := new(big.Int).Mul(basisDen, basisDen)
	den.Mul(den, coefficientDen)
	out := make([][]*big.Rat, dim)
	var sum big.Int
	for i := range out {
		out[i] = make([]*big.Rat, dim)
		for j, factors := range matrix {
			sum.SetInt64(0)
			for k := range factors {
				term.Mul(&factors[k], &angular[k][i])
				sum.Add(&sum, &term)
			}
			out[i][j] = proof.RatFrac(new(big.Rat), &sum, den)
		}
	}
	return out, nil
}
