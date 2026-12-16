package helicalsweep

import (
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	b "github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

type placementMap struct {
	columns     [3]b.IvVec3
	translation b.IvVec3
	charge      massmoment.MapCharge
	reversed    bool
	// identity reports a map that is exactly the identity, so that vector and
	// point need no products.
	identity bool
}

func readPlacement(xform r3.Transform) (placementMap, error) {
	matrix, err := massmoment.PlacementRotation(xform)
	if err != nil {
		return placementMap{}, err
	}
	charge, err := massmoment.MapChargeOf(matrix)
	if err != nil {
		return placementMap{}, err
	}
	translation, ok := b.IvVec3Of(xform.Translation())
	if !ok {
		return placementMap{}, fmt.Errorf("%w: the helical sweep placement is not finite", decaderr.ErrNotFinite)
	}
	out := placementMap{charge: charge, translation: translation, reversed: massmoment.Determinant(matrix).Sign() < 0}
	for col := range out.columns {
		for row := range out.columns[col] {
			out.columns[col][row] = b.PointInterval(matrix[row][col])
		}
	}
	out.identity = exactIdentity(matrix, translation)
	return out, nil
}

func exactIdentity(matrix [3][3]*big.Rat, translation b.IvVec3) bool {
	one := big.NewRat(1, 1)
	for row := range matrix {
		for col, entry := range matrix[row] {
			if row == col && proofarith.CmpRat(entry, one) != 0 || row != col && entry.Sign() != 0 {
				return false
			}
		}
		if translation[row].Lo.Sign() != 0 || translation[row].Hi.Sign() != 0 {
			return false
		}
	}
	return true
}

// vector applies the linear map. The exact identity returns v itself, whose
// numbers a product with 1 and sums with 0 would repeat. Callers must not write
// to the result.
func (p placementMap) vector(v b.IvVec3) b.IvVec3 {
	if p.identity {
		return v
	}
	return b.IvVec3Add3(b.IvVec3Mul(p.columns[0], v[0]), b.IvVec3Mul(p.columns[1], v[1]), b.IvVec3Mul(p.columns[2], v[2]))
}

// point applies the whole map. Like vector's, its result may be v itself.
func (p placementMap) point(v b.IvVec3) b.IvVec3 {
	if p.identity {
		return v
	}
	return b.IvVec3Add(p.translation, p.vector(v))
}
