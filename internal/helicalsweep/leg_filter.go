package helicalsweep

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/meshbool"
	b "github.com/lestrrat-3d/decad/internal/proofbound"
)

// legFilter answers one cell of separation.proveLeg in float64 intervals where
// they decide it (agent-docs/sweep-design.md §18.2).
//
// It repeats the exact comparison step by step. Every input encloses the exact
// value and every step encloses the exact step's own result: the exact interval
// operations return their range without rounding, meshbool.FloatInterval widens
// each end of that range by one float, and turnSinCos contains the exact
// trigonometric enclosure. So the exact squared distance and the exact squared
// limit lie in the float ones, and a float answer is the exact code's answer,
// yes or no. An interval that overflows encloses everything and decides
// nothing.
type legFilter struct {
	origin, normal, radial, side, end, direction meshbool.FivVec
	radius, rise, speed, diameter, limit         meshbool.FloatInterval
	length                                       float64
	leftHand                                     bool
}

func newLegFilter(s *separation, end, direction b.IvVec3, length float64) *legFilter {
	return &legFilter{
		origin: outwardVec(s.rec.Origin), normal: outwardVec(s.rec.Normal),
		radial: outwardVec(s.rec.Radial), side: outwardVec(s.rec.Side),
		end: outwardVec(end), direction: outwardVec(direction),
		radius: outward(s.rec.Radius), rise: outward(s.rec.Rise),
		speed: outwardRat(s.speed), diameter: outwardRat(s.diameter), limit: outwardRat(s.limit),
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

// farther answers cell as separation.proveLeg does, true where the whole cell
// needs no more work, and reports whether the floats decide it.
func (f *legFilter) farther(turns turnDomain, cell turnCell, incoming bool) (bool, bool) {
	if cell.deep != nil {
		return false, false
	}
	count := cell.index + 1
	if !incoming {
		count = int64(1)<<cell.depth - cell.index
	}
	advance := turns.at(count, cell.depth).Mul(f.speed)
	// Points closer than least along the leg use the local proof.
	least := f.limit.Sub(advance)
	if least.Lo >= f.length {
		return true, true
	}
	if !(least.Hi < f.length) {
		return false, false
	}
	steps, ok := f.steps(turns.at(2*cell.index+1, cell.depth+1),
		meshbool.FloatInterval{Lo: max(least.Lo, 0), Hi: max(least.Hi, 0)}, turns.at(1, cell.depth))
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

// steps compares the helix at turn with the leg part that starts at least, for
// a cell of the given width. turn is never 0, where Record.At holds the
// authored start instead of these steps.
func (f *legFilter) steps(turn, least, width meshbool.FloatInterval) (legSteps, bool) {
	var out legSteps
	sine, cosine := turnSinCos(turn)
	if f.leftHand {
		sine = fivNeg(sine)
	}
	out.radial = fivAdd(fivScale(f.radial, cosine), fivScale(f.side, sine))
	out.center = fivAdd(fivAdd(f.origin, fivScale(out.radial, f.radius)),
		fivScale(f.normal, f.rise.Mul(turn)))
	out.offset = meshbool.FivSub(out.center, f.end)
	out.proj = meshbool.FivDot(out.offset, f.direction)
	// The clamp would turn an abstaining projection into a finite interval.
	if out.proj.Abstains() || least.Abstains() {
		return out, false
	}
	// The part starts below the leg's length, so the exact clamp is
	// min(max(v, start), length), which grows with v and with the start.
	out.clamped = meshbool.FloatInterval{
		Lo: min(max(out.proj.Lo, least.Lo), f.length),
		Hi: min(max(out.proj.Hi, least.Hi), f.length),
	}
	out.closest = fivScale(f.direction, out.clamped)
	out.gap = meshbool.FivSub(out.offset, out.closest)
	out.squared = meshbool.FivDot(out.gap, out.gap)
	out.limit = squaredLimit(width, f.speed, f.diameter)
	return out, true
}

// squaredLimit encloses (diameter + width·speed/2)², fartherThan's limit.
func squaredLimit(width, speed, diameter meshbool.FloatInterval) meshbool.FloatInterval {
	limit := diameter.Add(width.Mul(speed).Mul(meshbool.FivPoint(0.5)))
	return limit.Mul(limit)
}

// helixFilter answers one cell of the helix turns' separation in float64
// intervals, as legFilter does for a leg.
type helixFilter struct {
	radiusSq, rise, speed, diameter, limit meshbool.FloatInterval
}

func newHelixFilter(s *separation, radiusSq b.RatInterval) helixFilter {
	return helixFilter{
		radiusSq: outward(radiusSq), rise: outward(s.rec.Rise),
		speed: outwardRat(s.speed), diameter: outwardRat(s.diameter), limit: outwardRat(s.limit),
	}
}

func (f helixFilter) proven(turns turnDomain, cell turnCell) (bool, bool) {
	if cell.deep != nil {
		return false, false
	}
	arc := turns.at(cell.index+1, cell.depth).Mul(f.speed)
	if arc.Hi <= f.limit.Lo {
		return true, true
	}
	if !(arc.Lo > f.limit.Hi) {
		return false, false
	}
	mid := turns.at(2*cell.index+1, cell.depth+1)
	_, cosine := turnSinCos(mid)
	radial := f.radiusSq.Mul(meshbool.FivPoint(1).Sub(cosine).Mul(meshbool.FivPoint(2)))
	axial := f.rise.Mul(mid)
	return decideFarther(radial.Add(axial.Mul(axial)), squaredLimit(turns.at(1, cell.depth), f.speed, f.diameter))
}

// turnSinCos encloses sin(2πt) and cos(2πt) for every t in turn, without libm.
//
// It takes the quarter turn nearest the interval off, leaving an angle x, and
// evaluates both Maclaurin series of x in outward-rounded intervals. For
// |x| <= 1 the first omitted terms are below 2^-48; an angle of the size this
// reduction leaves, at most π/4 and a few ulps, keeps them below 2^-54. The
// final 2^-50 pad covers them and the width of proofbound.TurnSinCosInterval's
// enclosure, about 2^-190, so the result contains that enclosure too. A wider
// angle abstains.
func turnSinCos(turn meshbool.FloatInterval) (meshbool.FloatInterval, meshbool.FloatInterval) {
	quarter := math.Round(4 * turn.Lo)
	twoPi := meshbool.FloatInterval{Lo: meshbool.FivNextDown(2 * math.Pi), Hi: meshbool.FivNextUp(2 * math.Pi)}
	x := turn.Sub(meshbool.FivPoint(quarter / 4)).Mul(twoPi)
	if !(x.Lo >= -0.8 && x.Hi <= 0.8) {
		return meshbool.FivAbstain, meshbool.FivAbstain
	}
	one, square := meshbool.FivPoint(1), x.Mul(x)
	// series is 1 − x²/(k(k+1))·(1 − x²/((k+2)(k+3))·(…)), ending at k = last.
	series := func(first, last int) meshbool.FloatInterval {
		sum := one
		for k := last; k >= first; k -= 2 {
			// The float quotient is correctly rounded, so FivRounded encloses 1/(k(k+1)).
			sum = one.Sub(square.Mul(sum).Mul(meshbool.FivRounded(1 / float64(k*(k+1)))))
		}
		return sum
	}
	pad := meshbool.FloatInterval{Lo: -0x1p-50, Hi: 0x1p-50}
	sine := x.Mul(series(2, 14)).Add(pad)
	cosine := series(1, 15).Add(pad)
	switch ((int64(quarter) % 4) + 4) % 4 {
	case 1:
		return cosine, fivNeg(sine)
	case 2:
		return fivNeg(sine), fivNeg(cosine)
	case 3:
		return fivNeg(cosine), sine
	}
	return sine, cosine
}

func fivNeg(x meshbool.FloatInterval) meshbool.FloatInterval {
	return meshbool.FloatInterval{Lo: -x.Hi, Hi: -x.Lo}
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
