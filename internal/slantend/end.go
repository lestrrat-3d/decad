// Package slantend states the level at which a sweep ends on a plane that is not square to it, and reads lengths, areas
// and volumes under that level from closed forms over lines, arcs and circles
// (agent-docs/orthogonal-design.md B20). It knows no payload: a holder states the level in its own section coordinates.
package slantend

import (
	"math/big"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// End is the level A·u + B·v + C over the section point (u, v), measured along the sweep. The true end is that plane
// shifted along the sweep by at most Delta: A and B are exact, and Delta bounds C alone. A = B = 0 is a square end.
type End struct {
	A, B, C *big.Rat
	Delta   float64
}

// Level is the plane's exact level, without Delta.
func (e End) Level(u, v *big.Rat) *big.Rat {
	out := new(big.Rat).Mul(e.A, u)
	out.Add(out, new(big.Rat).Mul(e.B, v))
	return out.Add(out, e.C)
}

// LevelInterval encloses the plane's level over a point known to lie in u by v, without Delta.
func (e End) LevelInterval(u, v proofbound.RatInterval) proofbound.RatInterval {
	return proofbound.IntervalAdd(proofbound.IntervalAdd(proofbound.IntervalScale(u, e.A), proofbound.IntervalScale(v, e.B)),
		proofbound.PointInterval(e.C))
}

// At is the float nearest to the level over a float point, and how far the true level may lie from it. Every reader that
// holds a level as a float takes it from here, so two faces hold one corner alike. ok is false off the float range.
func (e End) At(u, v float64) (level, bound float64, ok bool) {
	ru, rv := proofarith.FloatRat(u), proofarith.FloatRat(v)
	if ru == nil || rv == nil {
		return 0, 0, false
	}
	at := e.Level(ru, rv)
	level, exact := at.Float64()
	held := proofarith.FloatRat(level)
	if held == nil {
		return 0, 0, false
	}
	if !exact {
		bound = proofbound.RatFloatUp(new(big.Rat).Abs(held.Sub(held, at)))
	}
	return level, proofbound.AbsSumUpper(bound, e.Delta), true
}

// Less is e lowered by level.
func (e End) Less(level *big.Rat) End {
	return End{A: e.A, B: e.B, C: new(big.Rat).Sub(e.C, level), Delta: e.Delta}
}

// Minus is the length from o up to e. Both must be stated in one section and along one sweep.
func (e End) Minus(o End) End {
	return End{A: new(big.Rat).Sub(e.A, o.A), B: new(big.Rat).Sub(e.B, o.B), C: new(big.Rat).Sub(e.C, o.C),
		Delta: proofbound.AbsSumUpper(e.Delta, o.Delta)}
}

// Neg is the level measured the other way along the sweep.
func (e End) Neg() End {
	return End{A: new(big.Rat).Neg(e.A), B: new(big.Rat).Neg(e.B), C: new(big.Rat).Neg(e.C), Delta: e.Delta}
}

// Flat reports a square end.
func (e End) Flat() bool { return e.A.Sign() == 0 && e.B.Sign() == 0 }

// SlopeSquared is A² + B².
func (e End) SlopeSquared() *big.Rat {
	return new(big.Rat).Add(new(big.Rat).Mul(e.A, e.A), new(big.Rat).Mul(e.B, e.B))
}

// Slope bounds the gradient of the level from both sides.
func (e End) Slope() (float64, float64) {
	sq := e.SlopeSquared()
	return proofbound.RatSqrtDown(sq), proofbound.RatSqrtUp(sq)
}

// delta is Delta as an exact number.
func (e End) delta() *big.Rat {
	if d := proofarith.FloatRat(e.Delta); d != nil {
		return d
	}
	return new(big.Rat)
}
