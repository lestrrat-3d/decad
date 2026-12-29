package meshrefine

import (
	"math"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/r3"
)

// binary32Positions reports that every coordinate of vertices survives a round
// trip through float32. It bounds the exponents of the edges and area normals
// well inside the float64 range, so scaling a normal by a power of two scales
// its directed norm bounds by the same power (agent-docs/mesh-import-design.md
// §11 N6).
func binary32Positions(vertices []r3.Vec) bool {
	for _, v := range vertices {
		if float64(float32(v.X)) != v.X || float64(float32(v.Y)) != v.Y || float64(float32(v.Z)) != v.Z {
			return false
		}
	}
	return true
}

// exactMidpoint reports that mid is exactly (a + b) / 2, where sum is the held
// a + b that mid was halved from.
func exactMidpoint(a, b, sum, mid r3.Vec) bool {
	return exactHalfSum(a.X, b.X, sum.X, mid.X) &&
		exactHalfSum(a.Y, b.Y, sum.Y, mid.Y) &&
		exactHalfSum(a.Z, b.Z, sum.Z, mid.Z)
}

func exactHalfSum(a, b, sum, mid float64) bool {
	return math.Abs(sum) <= math.MaxFloat64 && proofarith.AddRoundError(a, b, sum) == 0 && mid*2 == sum
}
