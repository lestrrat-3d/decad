package prismplacement

import (
	"math/big"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// TurnedMap is the exact map of a plane of B into a parallel plane of A whose axes are turned about the sweep. Only a
// circle about B's origin has an image under it.
type TurnedMap struct {
	// At is B's origin in A's axes U, V and N.
	At [3]*big.Rat
	// Stretch is the length of B's sweep axis in units of A's, which rounding can leave other than 1. It is positive.
	Stretch *big.Rat
	// Flip marks sweeps that run opposite ways: a level z becomes At[2] - Stretch·z.
	Flip bool
}

// TurnedMapOf solves B's axes and origin against A's exactly. ok is false where B's sweep is not parallel to A's,
// where B's plane axes leave A's plane, or a stored value is not finite.
func TurnedMapOf(a, b Operand) (m TurnedMap, ok bool) {
	if a.Xform == b.Xform {
		a.Xform, b.Xform = r3.Identity(), r3.Identity()
	}
	for _, v := range []r3.Vec{a.Frame.Origin(), b.Frame.Origin(), a.Xform.Translation(), b.Xform.Translation()} {
		if !proofbound.FiniteVec(v) {
			return TurnedMap{}, false
		}
	}
	image := func(v r3.Vec) (*big.Rat, *big.Rat, *big.Rat) {
		return solveAxes(a, proofarith.DvSub(proofarith.DvTransform(b.Xform, proofarith.DyVec(v)),
			proofarith.DyVec(b.Xform.Translation())))
	}
	for _, v := range []r3.Vec{b.Frame.U(), b.Frame.V()} {
		cu, _, cn := image(v)
		if cu == nil || cn.Sign() != 0 {
			return TurnedMap{}, false
		}
	}
	cu, cv, cn := image(b.Frame.N())
	if cu == nil || cu.Sign() != 0 || cv.Sign() != 0 || cn.Sign() == 0 {
		return TurnedMap{}, false
	}
	m.Flip = cn.Sign() < 0
	m.Stretch = new(big.Rat).Abs(cn)
	m.At[0], m.At[1], m.At[2] = solveAxes(a, proofarith.DvSub(
		proofarith.DvTransform(b.Xform, proofarith.DyVec(b.Frame.Origin())),
		proofarith.DvTransform(a.Xform, proofarith.DyVec(a.Frame.Origin()))))
	return m, m.At[0] != nil
}
