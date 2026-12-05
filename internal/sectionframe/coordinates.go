package sectionframe

import (
	"math/big"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/r3"
)

// Point is an exact rational point in a frame's local coordinates.
type Point struct{ U, V *big.Rat }

// Coordinates resolves a point on the exact span of frame.U and frame.V.
func Coordinates(world [3]*big.Rat, frame r3.Frame) (Point, bool) {
	add := func(a, b *big.Rat) *big.Rat { return new(big.Rat).Add(a, b) }
	sub := func(a, b *big.Rat) *big.Rat { return new(big.Rat).Sub(a, b) }
	mul := func(a, b *big.Rat) *big.Rat { return new(big.Rat).Mul(a, b) }
	quo := func(a, b *big.Rat) *big.Rat { return new(big.Rat).Quo(a, b) }
	origin, uAxis, vAxis := proofarith.DyVec(frame.Origin()), proofarith.DyVec(frame.U()), proofarith.DyVec(frame.V())
	for a := range 3 {
		for b := a + 1; b < 3; b++ {
			det := sub(mul(uAxis[a].Rat(), vAxis[b].Rat()), mul(uAxis[b].Rat(), vAxis[a].Rat()))
			if det.Sign() == 0 {
				continue
			}
			da, db := sub(world[a], origin[a].Rat()), sub(world[b], origin[b].Rat())
			u := quo(sub(mul(da, vAxis[b].Rat()), mul(db, vAxis[a].Rat())), det)
			v := quo(sub(mul(uAxis[a].Rat(), db), mul(uAxis[b].Rat(), da)), det)
			for component := range 3 {
				lifted := add(origin[component].Rat(), add(mul(u, uAxis[component].Rat()), mul(v, vAxis[component].Rat())))
				if lifted.Cmp(world[component]) != 0 {
					return Point{}, false
				}
			}
			return Point{U: u, V: v}, true
		}
	}
	return Point{}, false
}
