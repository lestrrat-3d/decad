package prismplacement

import (
	"math"

	"github.com/lestrrat-3d/r3"
)

// CardinalBasis reports whether the three frame directions are distinct signed axes.
func CardinalBasis(u, v, n r3.Vec) bool {
	axis := func(p r3.Vec) int {
		switch {
		case math.Abs(p.X) == 1 && p.Y == 0 && p.Z == 0:
			return 1
		case p.X == 0 && math.Abs(p.Y) == 1 && p.Z == 0:
			return 2
		case p.X == 0 && p.Y == 0 && math.Abs(p.Z) == 1:
			return 3
		default:
			return 0
		}
	}
	a, b, c := axis(u), axis(v), axis(n)
	return a != 0 && b != 0 && c != 0 && a != b && a != c && b != c
}
