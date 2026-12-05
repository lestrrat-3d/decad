// Package printfacet measures stored mesh facets using exact rational predicates.
package printfacet

import (
	"context"
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// Interval holds the endpoints in units of 2^-128.
type Interval struct{ Lo, Hi *big.Int }

// Result holds the two areas and the maximum downward ratio.
type Result struct{ Bed, Steep, Max Interval }

func zero() Interval             { return Interval{new(big.Int), new(big.Int)} }
func rat(x float64) *big.Rat     { return new(big.Rat).SetFloat64(x) }
func add(a, b *big.Rat) *big.Rat { return new(big.Rat).Add(a, b) }
func sub(a, b *big.Rat) *big.Rat { return new(big.Rat).Sub(a, b) }
func mul(a, b *big.Rat) *big.Rat { return new(big.Rat).Mul(a, b) }
func square(a *big.Rat) *big.Rat { return mul(a, a) }

func root(q *big.Rat) Interval {
	scaled := new(big.Int).Lsh(new(big.Int).Set(q.Num()), 256)
	quotient, rem := new(big.Int), new(big.Int)
	quotient.QuoRem(scaled, q.Denom(), rem)
	low := new(big.Int).Sqrt(quotient)
	high := new(big.Int).Set(low)
	if rem.Sign() != 0 || new(big.Int).Mul(low, low).Cmp(quotient) != 0 {
		high.Add(high, big.NewInt(1))
	}
	return Interval{low, high}
}

// Read evaluates finite, indexed facets. The caller enforces the facet limit.
func Read(ctx context.Context, vertices []r3.Vec, triangles [][3]int, band, threshold float64) (Result, error) {
	result := Result{zero(), zero(), zero()}
	if err := ctx.Err(); err != nil {
		return Result{}, err
	}
	if len(triangles) == 0 {
		return Result{}, fmt.Errorf("%w: no facets", decaderr.ErrDegenerate)
	}
	minimum := math.Inf(1)
	for i, triangle := range triangles {
		if i%64 == 0 {
			if err := ctx.Err(); err != nil {
				return Result{}, err
			}
		}
		for _, idx := range triangle {
			if idx < 0 || idx >= len(vertices) {
				return Result{}, fmt.Errorf("%w: invalid facet index", decaderr.ErrDegenerate)
			}
			v := vertices[idx]
			if math.IsNaN(v.X) || math.IsInf(v.X, 0) || math.IsNaN(v.Y) || math.IsInf(v.Y, 0) || math.IsNaN(v.Z) || math.IsInf(v.Z, 0) {
				return Result{}, fmt.Errorf("%w: nonfinite vertex", decaderr.ErrDegenerate)
			}
			minimum = math.Min(minimum, v.Z)
		}
	}
	limit := add(rat(minimum), rat(band))
	q := rat(threshold)
	for i, triangle := range triangles {
		if i%64 == 0 {
			if err := ctx.Err(); err != nil {
				return Result{}, err
			}
		}
		a, b, c := vertices[triangle[0]], vertices[triangle[1]], vertices[triangle[2]]
		ax, ay, az := rat(a.X), rat(a.Y), rat(a.Z)
		bx, by, bz := sub(rat(b.X), ax), sub(rat(b.Y), ay), sub(rat(b.Z), az)
		cx, cy, cz := sub(rat(c.X), ax), sub(rat(c.Y), ay), sub(rat(c.Z), az)
		nx, ny, nz := sub(mul(by, cz), mul(bz, cy)), sub(mul(bz, cx), mul(bx, cz)), sub(mul(bx, cy), mul(by, cx))
		norm := add(add(square(nx), square(ny)), square(nz))
		if norm.Sign() == 0 {
			return Result{}, fmt.Errorf("%w: zero-area facet", decaderr.ErrDegenerate)
		}
		area := root(new(big.Rat).Quo(norm, big.NewRat(4, 1)))
		if az.Cmp(limit) <= 0 && rat(b.Z).Cmp(limit) <= 0 && rat(c.Z).Cmp(limit) <= 0 {
			result.Bed.Lo.Add(result.Bed.Lo, area.Lo)
			result.Bed.Hi.Add(result.Bed.Hi, area.Hi)
			continue
		}
		if nz.Sign() >= 0 {
			continue
		}
		nz2 := square(nz)
		ratio := root(new(big.Rat).Quo(nz2, norm))
		if ratio.Lo.Cmp(result.Max.Lo) > 0 {
			result.Max.Lo.Set(ratio.Lo)
		}
		if ratio.Hi.Cmp(result.Max.Hi) > 0 {
			result.Max.Hi.Set(ratio.Hi)
		}
		if nz2.Cmp(mul(q, norm)) > 0 {
			result.Steep.Lo.Add(result.Steep.Lo, area.Lo)
			result.Steep.Hi.Add(result.Steep.Hi, area.Hi)
		}
	}
	return result, nil
}

// Float converts the exact interval to a midpoint and outward error bound.
func (iv Interval) Float() (float64, float64, bool) {
	denominator := new(big.Int).Lsh(big.NewInt(1), 128)
	lo := new(big.Rat).SetFrac(iv.Lo, denominator)
	hi := new(big.Rat).SetFrac(iv.Hi, denominator)
	mid := new(big.Rat).Quo(add(lo, hi), big.NewRat(2, 1))
	value, _ := mid.Float64()
	if math.IsInf(value, 1) {
		value = math.MaxFloat64
	}
	if math.IsInf(value, 0) || math.IsNaN(value) {
		return 0, 0, false
	}
	held := rat(value)
	dl := new(big.Rat).Abs(sub(lo, held))
	dh := new(big.Rat).Abs(sub(hi, held))
	if dh.Cmp(dl) > 0 {
		dl = dh
	}
	bound := proofbound.RatFloatUp(dl)
	if math.IsInf(bound, 0) || math.IsNaN(bound) {
		return 0, 0, false
	}
	return value, bound, true
}
