package prismplacement

import (
	"math/big"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// AxisMap is the exact map from B's plane-local coordinates into A's when B's
// axes are A's up to order and sign, with the sweeps parallel. No part of it is
// rounded: the offset is a fraction that need not be a float.
type AxisMap struct {
	// At is B's origin in A's axes U, V and N.
	At [3]*big.Rat
	// U and V are the images of B's axes: unit vectors along A's U or V.
	U, V r3.Vec
	// Flip marks sweeps that run opposite ways: a level z becomes At[2] - z.
	Flip bool
}

// AxisMapOf solves B's axes and origin against A's exactly. ok is false where the
// axes are no signed permutation of A's, or a stored value is not finite. As in
// ComposeExact, the third axis is the held value of Frame.N(), and equal
// placements are removed first.
func AxisMapOf(a, b Operand) (m AxisMap, ok bool) {
	return AxisMapAt(a, b, proofarith.DyVec(b.Frame.Origin()))
}

// AxisMapAt is AxisMapOf with origin, before B's placement, in place of the origin that B's frame holds.
func AxisMapAt(a, b Operand, origin proofarith.DyV3) (m AxisMap, ok bool) {
	if a.Xform == b.Xform {
		a.Xform, b.Xform = r3.Identity(), r3.Identity()
	}
	for _, v := range []r3.Vec{a.Frame.Origin(), b.Frame.Origin(), a.Xform.Translation(), b.Xform.Translation()} {
		if !proofbound.FiniteVec(v) {
			return AxisMap{}, false
		}
	}
	// signed is the image of B's axis v, where that is one of A's or its opposite.
	signed := func(v r3.Vec) (r3.Vec, bool) {
		cu, cv, cn := solveAxes(a, proofarith.DvSub(proofarith.DvTransform(b.Xform, proofarith.DyVec(v)),
			proofarith.DyVec(b.Xform.Translation())))
		if cu == nil {
			return r3.Vec{}, false
		}
		var held [3]float64
		ones := 0
		for i, c := range []*big.Rat{cu, cv, cn} {
			if c.Sign() == 0 {
				continue
			}
			if !c.IsInt() || !c.Num().IsInt64() || c.Num().Int64() != int64(c.Sign()) {
				return r3.Vec{}, false
			}
			held[i] = float64(c.Sign())
			ones++
		}
		return r3.NewVec(held[0], held[1], held[2]), ones == 1
	}
	var okU, okV, okN bool
	var n r3.Vec
	m.U, okU = signed(b.Frame.U())
	m.V, okV = signed(b.Frame.V())
	n, okN = signed(b.Frame.N())
	if !okU || !okV || !okN || n.Z == 0 {
		return AxisMap{}, false
	}
	m.Flip = n.Z < 0
	m.At[0], m.At[1], m.At[2] = solveAxes(a, proofarith.DvSub(
		proofarith.DvTransform(b.Xform, origin),
		proofarith.DvTransform(a.Xform, proofarith.DyVec(a.Frame.Origin()))))
	return m, true
}
