package slantend

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/circularbounds"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// Length encloses the length of e's edge over a recorded line, arc or circle. A shift by Delta does not change it.
func (e End) Length(seg sectionrecord.CurveSegment) (proofbound.RatInterval, bool) {
	line, ok := seg.(sectionrecord.LineSeg)
	if !ok {
		c, ok := CircularOf(seg)
		if !ok {
			return proofbound.RatInterval{}, false
		}
		return e.arcLength(c)
	}
	p, q := LineEnds(line)
	if p[0] == nil || p[1] == nil || q[0] == nil || q[1] == nil {
		return proofbound.RatInterval{}, false
	}
	sum := new(big.Rat)
	for _, d := range [3]*big.Rat{new(big.Rat).Sub(q[0], p[0]), new(big.Rat).Sub(q[1], p[1]),
		new(big.Rat).Sub(e.Level(q[0], q[1]), e.Level(p[0], p[1]))} {
		sum.Add(sum, d.Mul(d, d))
	}
	return proofbound.IntervalSqrt(proofbound.PointInterval(sum))
}

const (
	// lengthTerms is the most terms arcLength sums. The bound of a steep end grows with what is left out.
	lengthTerms = 400
	// lengthGrid is the binary place that arcLength rounds outward to.
	lengthGrid = 128
	// lengthEnough is the binary place at which the terms left out no longer matter.
	lengthEnough = 64
)

// arcLength encloses the length of e's edge over a circular walk of radius r.
//
// With g² = A² + B² and ψ twice the angle from (A, B), the integrand is r·√(1 + g²·sin²(ψ/2)), which is
// r·√(1 + g²/2)·√(1 − m·cos ψ) for m = g²/(2 + g²) < 1. The binomial series of the last root converges like mᵏ. Its terms
// integrate by J₀ = Δψ, J₁ = [sin ψ] and k·Jₖ = [cosᵏ⁻¹ψ·sin ψ] + (k−1)·Jₖ₋₂, so the walk's ends give them all.
func (e End) arcLength(c Circular) (proofbound.RatInterval, bool) {
	flat, ok := circularbounds.LengthInterval(c.Seg)
	if !ok || e.Flat() {
		return flat, ok
	}
	g2 := e.SlopeSquared()
	r2 := proofbound.IntervalSquare(c.Radius)
	r2 = proofbound.IntervalScale(r2, g2)
	var cos, sin [2]proofbound.RatInterval
	for i, t := range [2]float64{min(c.T0, c.T1), max(c.T0, c.T1)} {
		p, ok := c.away(t)
		if !ok {
			return proofbound.RatInterval{}, false
		}
		along := proofbound.IntervalAdd(proofbound.IntervalScale(p[0], e.A), proofbound.IntervalScale(p[1], e.B))
		across := proofbound.IntervalSub(proofbound.IntervalScale(p[1], e.A), proofbound.IntervalScale(p[0], e.B))
		twice := proofbound.IntervalScale(proofbound.IntervalMul(along, across), big.NewRat(2, 1))
		if cos[i], ok = proofbound.IntervalQuo(proofbound.IntervalSub(proofbound.IntervalSquare(along), proofbound.IntervalSquare(across)), r2); !ok {
			return proofbound.RatInterval{}, false
		}
		if sin[i], ok = proofbound.IntervalQuo(twice, r2); !ok {
			return proofbound.RatInterval{}, false
		}
		cos[i], sin[i] = grid(cos[i]), grid(sin[i])
	}
	turn, ok := proofbound.IntervalQuo(proofbound.IntervalScale(flat, big.NewRat(2, 1)), c.Radius)
	if !ok {
		return proofbound.RatInterval{}, false
	}
	turn = grid(turn)
	m := new(big.Rat).Quo(g2, new(big.Rat).Add(big.NewRat(2, 1), g2))
	step := grid(proofbound.PointInterval(m))
	j := [2]proofbound.RatInterval{turn, grid(proofbound.IntervalSub(sin[1], sin[0]))}
	power := [2]proofbound.RatInterval{proofbound.PointInterval(big.NewRat(1, 1)), proofbound.PointInterval(big.NewRat(1, 1))}
	sum := turn
	// factor is the coefficient of cosᵏψ: binomial(1/2, k)·(−m)ᵏ, negative from k = 1 on.
	factor := proofbound.PointInterval(big.NewRat(1, 1))
	small := new(big.Rat).SetFrac(big.NewInt(1), new(big.Int).Lsh(big.NewInt(1), lengthEnough))
	for k := int64(1); ; k++ {
		factor = grid(proofbound.IntervalScale(proofbound.IntervalMul(factor, step), big.NewRat(2*k-3, 2*k)))
		term := j[1]
		if k > 1 {
			for i := range power {
				power[i] = grid(proofbound.IntervalMul(power[i], cos[i]))
			}
			ends := proofbound.IntervalSub(proofbound.IntervalMul(power[1], sin[1]), proofbound.IntervalMul(power[0], sin[0]))
			term = grid(proofbound.IntervalScale(proofbound.IntervalAdd(ends, proofbound.IntervalScale(j[0], big.NewRat(k-1, 1))), big.NewRat(1, k)))
			j = [2]proofbound.RatInterval{j[1], term}
		}
		sum = proofbound.IntervalAdd(sum, proofbound.IntervalMul(factor, term))
		if size := proofbound.IntervalAbsUpper(factor); size.Cmp(small) < 0 || k == lengthTerms {
			// The coefficients fall at least as fast as mᵏ, and no Jₖ exceeds the turn.
			rest := new(big.Rat).Mul(size, step.Hi)
			rest.Quo(rest, new(big.Rat).Sub(big.NewRat(1, 1), step.Hi))
			sum = proofbound.IntervalWiden(sum, rest.Mul(rest, turn.Hi))
			break
		}
	}
	stretch, ok := proofbound.IntervalSqrt(proofbound.PointInterval(new(big.Rat).Add(big.NewRat(1, 1), new(big.Rat).Mul(g2, big.NewRat(1, 2)))))
	if !ok {
		return proofbound.RatInterval{}, false
	}
	return proofbound.IntervalScale(proofbound.IntervalMul(proofbound.IntervalMul(sum, stretch), c.Radius), big.NewRat(1, 2)), true
}

// grid rounds an enclosure outward so that its fractions stay short.
func grid(x proofbound.RatInterval) proofbound.RatInterval {
	hi := proofarith.RatFloorGrid(new(big.Rat).Neg(x.Hi), lengthGrid)
	return proofbound.Interval(proofarith.RatFloorGrid(x.Lo, lengthGrid), hi.Neg(hi))
}
