package helicalsweep

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/coil"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	b "github.com/lestrrat-3d/decad/internal/proofbound"
)

// legFilter answers separation.proveLeg's distance comparison in float64
// intervals where they decide it (agent-docs/sweep-design.md §18.2).
//
// It repeats the exact comparison step by step. Every input is the finished
// exact interval rounded outward, and every step encloses the exact step's own
// result: the exact interval operations return their range without rounding,
// and meshbool.FloatInterval widens each end of that range by one float. So
// the exact squared distance and the exact squared limit lie in the float
// ones, and a float answer is the exact code's answer, yes or no. An interval
// that overflows encloses everything and decides nothing.
type legFilter struct {
	origin, normal, radial, side, end, direction meshbool.FivVec
	radius, rise, speed, diameter                meshbool.FloatInterval
	length                                       float64
	leftHand                                     bool
}

func newLegFilter(s *separation, end, direction b.IvVec3, length float64) *legFilter {
	return &legFilter{
		origin: outwardVec(s.rec.Origin), normal: outwardVec(s.rec.Normal),
		radial: outwardVec(s.rec.Radial), side: outwardVec(s.rec.Side),
		end: outwardVec(end), direction: outwardVec(direction),
		radius: outward(s.rec.Radius), rise: outward(s.rec.Rise),
		speed: outwardRat(s.speed), diameter: outwardRat(s.diameter),
		length: length, leftHand: s.rec.LeftHand,
	}
}

// legSteps holds each step's interval, in the order of separation.proveLeg.
type legSteps struct {
	radial, center, offset meshbool.FivVec
	proj, clamped          meshbool.FloatInterval
	closest, gap           meshbool.FivVec
	squared, limit         meshbool.FloatInterval
}

// farther reports whether the helix at turn is farther from the leg than the
// limit of a span of the given width, and whether the floats decide it. minLeg
// is the exact start of the leg part to compare, at least 0 and below the
// leg's length.
func (f *legFilter) farther(memo *b.TurnTrigMemo, turn, minLeg, width *big.Rat) (bool, bool) {
	steps, ok := f.steps(memo, turn, minLeg, width)
	if !ok {
		return false, false
	}
	return decideFarther(steps.squared, steps.limit)
}

// decideFarther compares an enclosed squared distance with an enclosed limit.
// An interval that encloses everything satisfies neither test.
func decideFarther(squared, limit meshbool.FloatInterval) (bool, bool) {
	switch {
	case squared.Lo > limit.Hi:
		return true, true
	case squared.Hi <= limit.Lo:
		return false, true
	}
	return false, false
}

func (f *legFilter) steps(memo *b.TurnTrigMemo, turn, minLeg, width *big.Rat) (legSteps, bool) {
	var out legSteps
	// Record.At holds the authored start at turn 0 instead of these steps.
	if turn.Sign() == 0 {
		return out, false
	}
	sine, cosine := coil.TurnSinCosMemo(memo, turn)
	if f.leftHand {
		sine = b.IntervalNeg(sine)
	}
	out.radial = fivAdd(fivScale(f.radial, outward(cosine)), fivScale(f.side, outward(sine)))
	out.center = fivAdd(fivAdd(f.origin, fivScale(out.radial, f.radius)),
		fivScale(f.normal, f.rise.Mul(outwardRat(turn))))
	out.offset = meshbool.FivSub(out.center, f.end)
	out.proj = meshbool.FivDot(out.offset, f.direction)
	least := outwardRat(minLeg)
	// The clamp would turn an abstaining projection into a finite interval.
	if out.proj.Abstains() || least.Abstains() {
		return out, false
	}
	// minLeg is below the leg's length, so the exact clamp is
	// min(max(v, minLeg), length), which grows with v and with minLeg.
	out.clamped = meshbool.FloatInterval{
		Lo: min(max(out.proj.Lo, least.Lo), f.length),
		Hi: min(max(out.proj.Hi, least.Hi), f.length),
	}
	out.closest = fivScale(f.direction, out.clamped)
	out.gap = meshbool.FivSub(out.offset, out.closest)
	out.squared = meshbool.FivDot(out.gap, out.gap)
	half := outwardRat(width).Mul(f.speed).Mul(meshbool.FivPoint(0.5))
	limit := f.diameter.Add(half)
	out.limit = limit.Mul(limit)
	return out, true
}

// outward is the narrowest float interval around iv, or the abstaining one.
func outward(iv b.RatInterval) meshbool.FloatInterval {
	lo, hi := b.RatFloatDown(iv.Lo), b.RatFloatUp(iv.Hi)
	if b.IsNonFinite(lo) || b.IsNonFinite(hi) {
		return meshbool.FivAbstain
	}
	return meshbool.FloatInterval{Lo: lo, Hi: hi}
}

func outwardRat(x *big.Rat) meshbool.FloatInterval { return outward(b.IntervalOwned(x, x)) }

func outwardVec(v b.IvVec3) meshbool.FivVec {
	return meshbool.FivVec{X: outward(v[0]), Y: outward(v[1]), Z: outward(v[2])}
}

func fivAdd(u, v meshbool.FivVec) meshbool.FivVec {
	return meshbool.FivVec{X: u.X.Add(v.X), Y: u.Y.Add(v.Y), Z: u.Z.Add(v.Z)}
}

func fivScale(v meshbool.FivVec, s meshbool.FloatInterval) meshbool.FivVec {
	return meshbool.FivVec{X: v.X.Mul(s), Y: v.Y.Mul(s), Z: v.Z.Mul(s)}
}
