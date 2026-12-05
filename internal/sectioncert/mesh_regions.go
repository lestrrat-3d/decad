package sectioncert

import (
	"context"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/meshslice"
	"github.com/lestrrat-3d/decad/internal/sectionframe"
	"github.com/lestrrat-3d/r3"
)

// meshRegions requires the rounded loops to have the same nesting as the
// non-crossing exact mesh cut. Both orientations must describe material.
func meshRegions(ctx context.Context, exact [][]sectionframe.Point, rounded [][]planePoint) ([]meshslice.Region, bool, error) {
	areas := make([]*big.Rat, len(exact))
	parents := make([]int, len(exact))
	for i, ring := range exact {
		areas[i] = new(big.Rat)
		parents[i] = -1
		for j, p := range ring {
			q := ring[(j+1)%len(ring)]
			areas[i].Add(areas[i], new(big.Rat).Sub(new(big.Rat).Mul(p.U, q.V), new(big.Rat).Mul(p.V, q.U)))
		}
		if areas[i].Sign() == 0 {
			return nil, false, nil
		}
	}
	for i, ring := range exact {
		if err := ctx.Err(); err != nil {
			return nil, false, err
		}
		for j, candidate := range exact {
			if i == j {
				continue
			}
			inside, boundary := meshRingContains(candidate, ring[0])
			if boundary {
				return nil, false, nil
			}
			if inside && (parents[i] < 0 || new(big.Rat).Abs(areas[j]).Cmp(new(big.Rat).Abs(areas[parents[i]])) < 0) {
				parents[i] = j
			}
		}
	}
	var expected []meshslice.Region
	for i := range exact {
		depth := 0
		for parent := parents[i]; parent >= 0; parent = parents[parent] {
			depth++
			if depth > len(exact) {
				return nil, false, nil
			}
		}
		if (areas[i].Sign() > 0) != (depth%2 == 0) {
			return nil, false, nil
		}
		if depth%2 == 0 {
			r := meshslice.Region{Outer: i}
			for j, parent := range parents {
				if parent == i {
					r.Holes = append(r.Holes, j)
				}
			}
			expected = append(expected, r)
		}
	}
	loops := make([][]r3.Vec, len(rounded))
	for i, ring := range rounded {
		for _, p := range ring {
			loops[i] = append(loops[i], r3.Vec{X: p.U, Y: p.V})
		}
	}
	got, err := meshslice.Regions(ctx, r3.Vec{}, r3.Vec{Z: 1}, r3.Vec{X: 1}, loops)
	if err != nil {
		if ctx.Err() != nil {
			return nil, false, ctx.Err()
		}
		return nil, false, nil
	}
	if len(got) != len(expected) {
		return nil, false, nil
	}
	for i := range got {
		if got[i].Outer != expected[i].Outer || !slices.Equal(got[i].Holes, expected[i].Holes) {
			return nil, false, nil
		}
	}
	return expected, true, nil
}

// meshRingContains uses exact rational predicates for the nesting witness.
func meshRingContains(ring []sectionframe.Point, p sectionframe.Point) (bool, bool) {
	inside := false
	for i, a := range ring {
		b := ring[(i+1)%len(ring)]
		cross := new(big.Rat).Sub(
			new(big.Rat).Mul(new(big.Rat).Sub(b.U, a.U), new(big.Rat).Sub(p.V, a.V)),
			new(big.Rat).Mul(new(big.Rat).Sub(b.V, a.V), new(big.Rat).Sub(p.U, a.U)))
		if cross.Sign() == 0 && betweenRat(a.U, b.U, p.U) && betweenRat(a.V, b.V, p.V) {
			return false, true
		}
		if (a.V.Cmp(p.V) > 0) != (b.V.Cmp(p.V) > 0) &&
			((cross.Sign() > 0) == (b.V.Cmp(a.V) > 0)) {
			inside = !inside
		}
	}
	return inside, false
}

func betweenRat(a, b, p *big.Rat) bool {
	return (a.Cmp(p) <= 0 && p.Cmp(b) <= 0) || (b.Cmp(p) <= 0 && p.Cmp(a) <= 0)
}
