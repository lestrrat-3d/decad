package prismplacement

import (
	"math/big"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// Coordinates are the exact coefficients of the vector d, after every placement, in a's placed frame axes U, V and N. ok is
// false where the axes are linearly dependent or a number of a is not finite.
func Coordinates(a Operand, d proofarith.DyV3) (c [3]*big.Rat, ok bool) {
	for _, v := range []r3.Vec{a.Frame.U(), a.Frame.V(), a.Frame.N(), a.Xform.Translation()} {
		if !proofbound.FiniteVec(v) {
			return c, false
		}
	}
	c[0], c[1], c[2] = solveAxes(a, d)
	return c, c[0] != nil
}
