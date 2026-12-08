package pointquery

import (
	"context"
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// Transformed returns the rigid image with the transform's rounding charged to its bound.
func (s *Surface) Transformed(ctx context.Context, t r3.Transform) (*Surface, error) {
	if ctx == nil || s == nil {
		return nil, fmt.Errorf("%w: surface transform needs a surface and a context", decaderr.ErrDegenerate)
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	if !t.IsValid() {
		return nil, fmt.Errorf("%w: invalid surface transform", decaderr.ErrDegenerate)
	}
	matrix, err := massmoment.PlacementRotation(t)
	if err != nil {
		return nil, err
	}
	charge, err := massmoment.MapChargeOf(matrix)
	if err != nil {
		return nil, err
	}
	radius := max(math.Abs(s.lo.X), math.Abs(s.lo.Y), math.Abs(s.lo.Z), math.Abs(s.hi.X), math.Abs(s.hi.Y), math.Abs(s.hi.Z))
	verts := make([]r3.Vec, len(s.verts))
	exact := make([]proof.DyV3, len(s.verts))
	for i, v := range s.verts {
		if i%4096 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		verts[i] = t.Apply(v)
		if !proofbound.FiniteVec(verts[i]) {
			return nil, fmt.Errorf("%w: transformed vertex %d is not finite", decaderr.ErrNotFinite, i)
		}
		exact[i] = proof.DyVec(verts[i])
	}
	bound := transformBound(s.bound, matrix, t.Translation(), charge.Stretch, radius)
	if math.IsInf(bound, 0) || math.IsNaN(bound) {
		return nil, fmt.Errorf("%w: transformed surface bound is not finite", decaderr.ErrUnsupported)
	}
	out := &Surface{verts: verts, exact: exact, tris: s.tris, bound: bound, simplices: make([]simplex, len(s.tris)), allUsed: s.allUsed}
	if s.allUsed {
		out.smallest = verts[0]
		for _, v := range verts {
			if v.X < out.smallest.X || (v.X == out.smallest.X && (v.Y < out.smallest.Y || (v.Y == out.smallest.Y && v.Z < out.smallest.Z))) {
				out.smallest = v
			}
		}
	}
	first := true
	for i, tri := range s.tris {
		if i%4096 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		if !s.allUsed {
			for _, idx := range tri {
				v := verts[idx]
				if first {
					out.smallest = v
					first = false
				}
				if v.X < out.smallest.X || (v.X == out.smallest.X && (v.Y < out.smallest.Y || (v.Y == out.smallest.Y && v.Z < out.smallest.Z))) {
					out.smallest = v
				}
			}
		}
		out.simplices[i] = classify(verts, tri)
	}
	out.tree = s.tree.refit(verts, s.tris)
	// The root box is the union of the triangle boxes, so it is the box of
	// the vertices the triangles use.
	root := out.tree.nodes[0]
	out.lo = r3.Vec{X: root.lo[0], Y: root.lo[1], Z: root.lo[2]}
	out.hi = r3.Vec{X: root.hi[0], Y: root.hi[1], Z: root.hi[2]}
	return out, nil
}

// transformBound evaluates the T3 displacement allowance with rational arithmetic.
func transformBound(bound float64, m [3][3]*big.Rat, offset r3.Vec, stretch, radius float64) float64 {
	b, e, r := proof.FloatRat(bound), proof.FloatRat(stretch), proof.FloatRat(radius)
	maxRow := new(big.Rat)
	for i := range 3 {
		row := new(big.Rat)
		for k := range 3 {
			row.Add(row, new(big.Rat).Abs(m[i][k]))
		}
		if row.Cmp(maxRow) > 0 {
			maxRow.Set(row)
		}
	}
	maxTranslation := max(math.Abs(offset.X), math.Abs(offset.Y), math.Abs(offset.Z))
	magnitude := new(big.Rat).Mul(maxRow, r)
	magnitude.Add(magnitude, proof.FloatRat(maxTranslation))
	epsilon := new(big.Rat).Mul(proof.FloatRat(math.Ldexp(1, -50)), magnitude)
	epsilon.Add(epsilon, proof.FloatRat(math.Ldexp(1, -1070)))
	sqrt3 := big.NewRat(1732051, 1000000)
	onePlus2e := new(big.Rat).Add(big.NewRat(1, 1), new(big.Rat).Mul(big.NewRat(2, 1), e))
	total := new(big.Rat).Mul(onePlus2e, b)
	total.Add(total, new(big.Rat).Mul(sqrt3, new(big.Rat).Mul(e, r)))
	total.Add(total, new(big.Rat).Mul(sqrt3, epsilon))
	return proofbound.RatFloatUp(total)
}
