package brepgeom

import (
	"context"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proofbound"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
)

// ShellSense reads which side of a closed set of faces holds the material: 1 where the divergence sum of their volume is
// proven positive, so they enclose material, -1 where it is proven negative, so they enclose a hole in it, and 0 where it is
// neither. The sum, its restored regions and its displacement charges are IntegrateFaces' own; strips is what the bands on
// these faces add to three times the volume.
func ShellSense(ctx context.Context, faces []int, read func(int) (FaceMeasure, error), strips proofbound.RatInterval) (int, error) {
	vol3, displaced := strips, 0.0
	for _, fi := range faces {
		if err := ctx.Err(); err != nil {
			return 0, err
		}
		f, err := read(fi)
		if err != nil {
			return 0, err
		}
		if f.Planar {
			z := proofarith.FloatRat(f.RestoredZ0)
			if !f.Outward {
				z = new(big.Rat).Neg(z)
			}
			vol3 = proofbound.IntervalAdd(vol3, proofbound.IntervalScale(f.RestoredRegion.Area, z))
			displaced = proofbound.AbsSumUpper(displaced, proofbound.ProductUpper(f.Z0Delta,
				proofbound.AbsSumUpper(f.RestoredRegion.Upper, f.RestoredRegion.Displacement)))
			continue
		}
		terms, err := SegmentIntegrals(f.Wall)
		if err != nil {
			return 0, err
		}
		h := new(big.Rat).Sub(proofarith.FloatRat(f.RestoredZ1), proofarith.FloatRat(f.RestoredZ0))
		vol3 = proofbound.IntervalAdd(vol3, proofbound.IntervalScale(terms[0], h.Mul(h, big.NewRat(2, 1))))
		displaced = proofbound.AbsSumUpper(displaced, proofbound.ProductUpper(
			proofbound.AbsSumUpper(proofbound.UpRound(f.RestoredZ1-f.RestoredZ0), f.Z0Delta, f.Z1Delta),
			proofbound.SectionDisplacementArea(f.Delta, 1, proofbound.AbsSumUpper(f.Walk.Length, f.Walk.LengthBound))))
	}
	moved := proofbound.ProductUpper(3, displaced)
	if proofbound.IsNonFinite(moved) {
		return 0, nil
	}
	reach := proofarith.FloatRat(moved)
	switch {
	case vol3.Lo.Cmp(reach) > 0:
		return 1, nil
	case vol3.Hi.Cmp(reach.Neg(reach)) < 0:
		return -1, nil
	}
	return 0, nil
}
