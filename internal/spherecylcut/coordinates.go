package spherecylcut

import (
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/r3"
)

// point maps the exact chart through a signed permutation and translation.
func (s source) point(p [3]*big.Rat) [3]*big.Rat {
	var out [3]*big.Rat
	for i, axis := range s.axis {
		for j, sign := range [3]float64{axis.X, axis.Y, axis.Z} {
			switch sign {
			case 1:
				out[j] = new(big.Rat).Add(s.origin[j], p[i])
			case -1:
				out[j] = new(big.Rat).Sub(s.origin[j], p[i])
			}
		}
	}
	return out
}

func exactPoint(p [3]*big.Rat) (r3.Vec, bool) {
	var held [3]float64
	for i, coord := range p {
		value, exact := coord.Float64()
		if !exact {
			return r3.Vec{}, false
		}
		held[i] = value
	}
	return r3.NewVec(held[0], held[1], held[2]), true
}

var errGraphCoordinates = fmt.Errorf("%w: cannot represent the spherical graph mesh exactly in its source frame", decaderr.ErrUnsupported)
