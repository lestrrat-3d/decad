// Package cornerfamily is the offset family of a section of lines and circular
// arcs in which each wall either moves inward by the offset amount or stays
// (agent-docs/modify-design.md Part D §15 and Part R §8.3.5): every corner as a
// function of the amount, and the section's readings enclosed in rational
// intervals. The drafted extrude moves every wall; the exact chamfer of part of
// a cap loop moves the selected ones.
package cornerfamily

import (
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// IV is a rational interval and Vec a plane vector of two of them.
type (
	IV  = proofbound.RatInterval
	Vec [2]IV
)

var (
	// ErrUnbounded is a corner or reading this package cannot enclose.
	ErrUnbounded = fmt.Errorf(`%w: this evaluator cannot enclose a corner of the section's offset`, decaderr.ErrUnsupported)
	// ErrRange is an amount at which two walls no longer meet or a wall is consumed.
	ErrRange = fmt.Errorf(`%w: the offset carries a corner to the point its two walls no longer meet, or consumes a wall, before the far end`, decaderr.ErrUnsupported)
)

// F encloses the float v exactly, and Q the fraction n/d.
func F(v float64) IV  { return proofbound.PointInterval(new(big.Rat).SetFloat64(v)) }
func Q(n, d int64) IV { return proofbound.PointInterval(big.NewRat(n, d)) }

// Add, Sub, Mul, Neg and Square are interval arithmetic rounded outward to the grid.
func Add(a, b IV) IV { return trim(proofbound.IntervalAdd(a, b)) }
func Sub(a, b IV) IV { return trim(proofbound.IntervalSub(a, b)) }
func Mul(a, b IV) IV { return trim(proofbound.IntervalMul(a, b)) }
func Neg(a IV) IV    { return proofbound.IntervalNeg(a) }
func Square(a IV) IV { return trim(proofbound.IntervalSquare(a)) }

// Above and Below report that every value of a is positive, or negative.
func Above(a IV) bool { return a.Lo.Sign() > 0 }
func Below(a IV) bool { return a.Hi.Sign() < 0 }

// FloatOf is a float near the middle of a, and ErrorOf how far a reaches from it.
func FloatOf(a IV) float64 { f, _ := new(big.Rat).Add(a.Lo, a.Hi).Float64(); return f / 2 }
func ErrorOf(a IV) float64 { return proofbound.IntervalFloatError(a, FloatOf(a)) }

// Dot and Cross are the plane products, and Minus the difference.
func Dot(a, b Vec) IV    { return Add(Mul(a[0], b[0]), Mul(a[1], b[1])) }
func Cross(a, b Vec) IV  { return Sub(Mul(a[0], b[1]), Mul(a[1], b[0])) }
func Minus(a, b Vec) Vec { return Vec{Sub(a[0], b[0]), Sub(a[1], b[1])} }

// PointVec encloses the recorded point (u, v) exactly.
func PointVec(u, v float64) Vec { return Vec{F(u), F(v)} }

// gridBits is the dyadic grid every interval is rounded outward to, so that
// the denominators of a long chain stay short.
const gridBits = 96

// Trim rounds a outward to the grid.
func Trim(a IV) IV { return trim(a) }

func trim(a IV) IV {
	lo, hi := a.Lo, a.Hi
	if lo.Denom().BitLen() > gridBits {
		lo = proofbound.RatFloorGrid(lo, gridBits)
	}
	if hi.Denom().BitLen() > gridBits {
		hi = new(big.Rat).Neg(proofbound.RatFloorGrid(new(big.Rat).Neg(hi), gridBits))
	}
	return proofbound.Interval(lo, hi)
}

// Quo divides, and refuses a divisor that meets zero.
func Quo(a, b IV) (IV, error) {
	out, ok := proofbound.IntervalQuo(a, b)
	if !ok {
		return IV{}, ErrUnbounded
	}
	return trim(out), nil
}

// Root is the square root, and refuses a negative radicand.
func Root(a IV) (IV, error) {
	out, ok := proofbound.SqrtInterval(a)
	if !ok {
		return IV{}, ErrUnbounded
	}
	return out, nil
}

// Angle encloses atan2(y, x) over a box that does not meet the branch cut.
func Angle(y, x IV) IV {
	var out IV
	for i, p := range [][2]*big.Rat{{y.Lo, x.Lo}, {y.Lo, x.Hi}, {y.Hi, x.Lo}, {y.Hi, x.Hi}} {
		a := proofbound.Atan2Interval(p[0], p[1], false)
		if i == 0 {
			out = a
			continue
		}
		out = Hull(out, a)
	}
	return trim(out)
}

// Hull is the least interval holding a and b.
func Hull(a, b IV) IV {
	lo, hi := a.Lo, a.Hi
	if b.Lo.Cmp(lo) < 0 {
		lo = b.Lo
	}
	if b.Hi.Cmp(hi) > 0 {
		hi = b.Hi
	}
	return proofbound.Interval(lo, hi)
}
