package cornerfamily

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// This file steps around an arc in fixed point: integers of 2^-fixedBits with
// the error each carries, in those units. A step is a rotation, so the error of
// a unit vector grows by the step's own error and the two roundings, and never
// by a factor.

const fixedBits = 100

// fixed is a value in units of 2^-fixedBits and how far it may be from the
// value it stands for, in the same units.
type fixed struct {
	n   *big.Int
	err float64
}

func toFixed(a IV) fixed {
	scale := func(x *big.Rat) *big.Int {
		n := new(big.Int).Lsh(x.Num(), fixedBits)
		return n.Div(n, x.Denom()) // the floor
	}
	lo, hi := scale(a.Lo), scale(a.Hi)
	// The floor of the top stands one unit below it at most.
	width, _ := new(big.Int).Sub(hi, lo).Float64()
	return fixed{lo, proofbound.UpRound(width + 2)}
}

// mulFixed is a·b in units, rounded down.
func mulFixed(a, b *big.Int) *big.Int {
	p := new(big.Int).Mul(a, b)
	return p.Rsh(p, fixedBits)
}

// float is the nearest float to n units, and its distance from them in the
// value's own measure.
func float(n *big.Int) (float64, float64) {
	f, _ := new(big.Float).SetInt(n).Float64()
	v := math.Ldexp(f, -fixedBits)
	return v, proofbound.UpRound(math.Abs(v) * 0x1p-52)
}

func rotatedStations(a Arc, first, count int, hold func(u, v, moved float64)) error {
	sin, cos, ok := proofbound.RadSinCosSpan(a.Start)
	stepSin, stepCos, stepOK := proofbound.RadSinCosSpan(Mul(a.Sweep, Q(1, int64(count))))
	if !ok || !stepOK {
		return ErrUnbounded
	}
	s, c := toFixed(sin), toFixed(cos)
	sd, cd := toFixed(stepSin), toFixed(stepCos)
	r, cu, cv := toFixed(a.Radius), toFixed(a.Centre[0]), toFixed(a.Centre[1])
	radius := proofbound.RatFloatUp(proofbound.IntervalAbsUpper(a.Radius))
	// err bounds the distance of the held unit vector from the true one, and
	// step is what one rotation adds to it: the rotation's own error, over a
	// vector no longer than one but for that error, and the two roundings.
	err := proofbound.AbsSumUpper(s.err, c.err)
	step := proofbound.AbsSumUpper(proofbound.ProductUpper(2, proofbound.AbsSumUpper(sd.err, cd.err)), 4)
	// A radius-weighted unit-vector error, the radius's own error and the
	// product's rounding, with the centre's.
	one := math.Ldexp(1, -fixedBits)
	x, y := c.n, s.n
	for k := range count {
		if k >= first {
			u, uRound := float(new(big.Int).Add(cu.n, mulFixed(r.n, x)))
			v, vRound := float(new(big.Int).Add(cv.n, mulFixed(r.n, y)))
			arc := proofbound.AbsSumUpper(proofbound.ProductUpper(radius, err), proofbound.ProductUpper(2, r.err), 2)
			held := proofbound.AbsSumUpper(
				proofbound.ProductUpper(one, proofbound.AbsSumUpper(cu.err, arc)),
				proofbound.ProductUpper(one, proofbound.AbsSumUpper(cv.err, arc)), uRound, vRound)
			hold(u, v, held)
		}
		x, y = new(big.Int).Sub(mulFixed(x, cd.n), mulFixed(y, sd.n)), new(big.Int).Add(mulFixed(y, cd.n), mulFixed(x, sd.n))
		err = proofbound.AbsSumUpper(err, step)
	}
	return nil
}
