package helicalsweep

import (
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	b "github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

type placementMap struct {
	columns     [3]b.IvVec3
	translation b.IvVec3
	charge      massmoment.MapCharge
	reversed    bool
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
	return out, nil
}

func (p placementMap) vector(v b.IvVec3) b.IvVec3 {
	return b.IvVec3Add3(b.IvVec3Mul(p.columns[0], v[0]), b.IvVec3Mul(p.columns[1], v[1]), b.IvVec3Mul(p.columns[2], v[2]))
}

func (p placementMap) point(v b.IvVec3) b.IvVec3 {
	return b.IvVec3Add(p.translation, p.vector(v))
}
