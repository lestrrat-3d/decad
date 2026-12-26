package sweeparc

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// RoundingAllowance is the largest distance that the rounding of points with these coordinates explains: 2^-48 of the
// largest coordinate, taken up to a power of two (agent-docs/sweep-design.md §3.6).
func RoundingAllowance(points ...r3.Vec) float64 {
	largest := 0.0
	for _, p := range points {
		largest = max(largest, math.Abs(p.X), math.Abs(p.Y), math.Abs(p.Z))
	}
	_, exponent := math.Frexp(largest)
	return math.Ldexp(1, exponent-48)
}

// square is the part of v square to the arc's axis.
func (r Record) square(v RatVec) RatVec {
	along := new(big.Rat).Quo(Dot(r.Axis, v), Dot(r.Axis, r.Axis))
	return Sub(v, Scale(r.Axis, along))
}

// EndMiss bounds how far the given end lies from where the arc's own turn takes its start: the two radii's difference
// in length and along the axis. It is zero for a record that passes the exact rules.
func (r Record) EndMiss() (float64, bool) {
	if !r.Rounded {
		return 0, true
	}
	start, end := r.square(r.RadiusStart), r.square(r.RadiusEnd)
	first, ok0 := proofbound.IntervalSqrt(proofbound.PointInterval(Dot(start, start)))
	last, ok1 := proofbound.IntervalSqrt(proofbound.PointInterval(Dot(end, end)))
	if !ok0 || !ok1 || first.Lo.Sign() <= 0 || last.Lo.Sign() <= 0 {
		return 0, false
	}
	rise := Sub(Sub(r.RadiusEnd, end), Sub(r.RadiusStart, start))
	return proofbound.AbsSumUpper(proofbound.RatSqrtUp(Dot(rise, rise)),
		proofbound.RatFloatUp(proofbound.IntervalAbsUpper(proofbound.IntervalSub(last, first)))), true
}

// HeldVec rounds v to floats.
func HeldVec(v RatVec) r3.Vec {
	x, _ := v[0].Float64()
	y, _ := v[1].Float64()
	z, _ := v[2].Float64()
	return r3.NewVec(x, y, z)
}

// Radii are the start and end radii the arc's angle is read between: square to the axis on a Rounded record too.
func (r Record) Radii() (start, end RatVec) {
	if !r.Rounded {
		return r.RadiusStart, r.RadiusEnd
	}
	return r.square(r.RadiusStart), r.square(r.RadiusEnd)
}
