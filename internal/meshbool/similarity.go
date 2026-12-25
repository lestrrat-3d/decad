package meshbool

import (
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/r3"
)

// ExactSimilarityImage evaluates anchor + factor*(p-anchor) over the exact
// values of the supplied finite floats. It is the point that a rounded
// similarity vertex must enclose, including when anchor*(1-factor) rounds. Every
// coordinate is a dyadic, so the point has one spelling with its common twos
// removed.
func ExactSimilarityImage(anchor, p r3.Vec, factor float64) proof.Xpt {
	s := proof.MustDyOf(factor)
	image := func(a, v float64) proof.Dyadic {
		x := proof.MustDyOf(a)
		return proof.DyAdd(x, proof.DyMul(s, proof.DySubScalar(proof.MustDyOf(v), x)))
	}
	return proof.XptOfLift(proof.DyV3{image(anchor.X, p.X), image(anchor.Y, p.Y), image(anchor.Z, p.Z)})
}
