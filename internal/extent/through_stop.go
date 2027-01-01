package extent

import (
	"cmp"
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

type throughStop[T any] struct {
	hi, delta float64
	denoted   *big.Rat
	ref       T
}

// ThroughStops resolves the far side of each occupied body against one sweep
// direction. Add must be called in live-body order so equal stops retain that
// order in the recorded dependencies.
type ThroughStops[T any] struct {
	origin, dir  r3.Vec
	travel, base float64
	square       bool
	exactBase    *big.Rat
	// start is how far along dir the sweep's start plane lies past the sketch
	// plane, nil when the sweep starts on the sketch plane.
	start *big.Rat
	stops []throughStop[T]
}

// NewThroughStops starts a body-relative stop reading in the travel direction.
// square states that coordinates along dir order points as their sweep levels
// do (squareSweepAxis).
func NewThroughStops[T any](origin, dir r3.Vec, travel float64, square bool) *ThroughStops[T] {
	s := &ThroughStops[T]{origin: origin, dir: dir, travel: travel, base: origin.Dot(dir), square: square}
	if !proofbound.IsNonFinite(s.base) {
		s.exactBase = ratDot(ratVec(origin), ratVec(dir))
	}
	return s
}

// From moves the start of the sweep to the level start along the sketch
// normal: only material beyond that plane is in the sweep's path. The stop
// level Finish publishes still counts from the sketch plane.
func (s *ThroughStops[T]) From(start Start) {
	if !start.IsSet() || s.exactBase == nil {
		return
	}
	dir := ratVec(s.dir)
	along := new(big.Rat).Mul(proofarith.FloatRat(s.travel), start.Exact)
	s.start = along.Mul(along, ratDot(dir, dir))
}

// Add examines a body's held far endpoint and both of its proven endpoint
// displacements. It refuses an interval that straddles the sketch plane.
// denoted is the exact stop level the body's far side denotes, or nil.
func (s *ThroughStops[T]) Add(hi, bound, axial float64, ref T, denoted *big.Rat) error {
	// An all-analytic endpoint with two zero displacement terms stays exact.
	delta := bound
	if axial != 0 {
		delta = axial
		if bound != 0 {
			delta = proofbound.AbsSumUpper(bound, axial)
		}
	}
	if s.exactBase == nil || proofbound.IsNonFinite(hi) || proofbound.IsNonFinite(delta) || delta < 0 {
		return fmt.Errorf("%w: invalid through-all interval", decaderr.ErrUnsupported)
	}
	// Compare in world coordinates. Subtracting a distant origin can
	// round distinct far sides to the same local coordinate.
	scale := math.Max(math.Abs(hi), math.Abs(s.base))
	from := s.exactBase
	if s.start != nil {
		from = new(big.Rat).Add(from, s.start)
		// A start offset may cancel the sketch origin, so the start plane's
		// own magnitude replaces it.
		scale = math.Max(math.Abs(hi), proofbound.RatFloatUp(new(big.Rat).Abs(from)))
		if proofbound.IsNonFinite(scale) {
			return errStartPlane
		}
	}
	tol := RelativeStopTolerance(scale)
	threshold := new(big.Rat).Add(from, proofarith.FloatRat(tol))
	h, d := proofarith.FloatRat(hi), proofarith.FloatRat(delta)
	switch {
	case new(big.Rat).Sub(h, d).Cmp(threshold) > 0:
		// Material lies beyond the plane outside its displacement.
	case new(big.Rat).Add(h, d).Cmp(threshold) <= 0:
		return nil
	default:
		beyond, plane := hi-s.base, "sketch plane"
		if s.start != nil {
			beyond, plane = hi-proofbound.RatFloatUp(from), "start plane"
		}
		return fmt.Errorf(`%w: a through-all sweep cannot decide whether a body is in its path: its far side sits %v mm beyond the %s, known only to a displacement of %v mm`, decaderr.ErrUnsupported, beyond, plane, delta)
	}
	s.stops = append(s.stops, throughStop[T]{hi: hi, delta: delta, denoted: denoted, ref: ref})
	return nil
}

// Finish publishes the held farthest stop, a bound covering every competing
// far-end interval, dependencies ordered nearest far side first, and the
// level the stop denotes. That level is the farthest body's denoted far side,
// and only when no other body can be the true farthest: its own denoted level
// lies no farther, or, on a square sweep axis, its far-end interval ends at or
// below the farthest one's lower end. It is nil otherwise.
//
// A held far side counts unit lengths along dir, a sweep level counts lengths
// of dir. The bound covers the difference that dir's rounding makes.
func (s *ThroughStops[T]) Finish() (float64, float64, []T, *big.Rat, error) {
	if len(s.stops) == 0 {
		return 0, 0, nil, nil, fmt.Errorf(`%w: a through-all sweep found no live body in its path`, decaderr.ErrDegenerate)
	}
	slices.SortStableFunc(s.stops, func(a, b throughStop[T]) int { return cmp.Compare(a.hi, b.hi) })
	refs := make([]T, len(s.stops))
	for i, stop := range s.stops {
		refs[i] = stop.ref
	}
	last := s.stops[len(s.stops)-1]
	// The last interval bounds the maximum from below. Every other
	// upper endpoint can widen it or invalidate the unique denotation.
	hi, reach := proofarith.FloatRat(last.hi), proofarith.FloatRat(last.delta)
	lower := new(big.Rat).Sub(hi, reach)
	denoted := last.denoted
	for _, other := range s.stops[:len(s.stops)-1] {
		upper := new(big.Rat).Add(proofarith.FloatRat(other.hi), proofarith.FloatRat(other.delta))
		if !s.noFarther(other, last) && (!s.square || upper.Cmp(lower) > 0) {
			denoted = nil
		}
		if excess := upper.Sub(upper, hi); excess.Cmp(reach) > 0 {
			reach = excess
		}
	}
	stop := s.travel * (last.hi - s.base)
	round := throughStopRound(s.origin, s.dir, last.hi, s.travel, stop)
	delta := proofbound.AbsSumUpper(round, proofbound.RatFloatUp(reach))
	if scale := s.scaleError(proofbound.AbsSumUpper(stop, delta)); scale != 0 {
		delta = proofbound.AbsSumUpper(delta, scale)
	}
	if denoted != nil {
		// The stop is the denoted level, so its distance from the held one is covered too.
		delta = max(delta, proofarith.RationalFloatError(denoted, stop))
	}
	if proofbound.IsNonFinite(stop) || proofbound.IsNonFinite(delta) {
		// With a start offset the start plane can be in range while the level,
		// counted from the sketch plane, is not.
		if s.start != nil {
			return 0, 0, nil, nil, errStartPlane
		}
		return 0, 0, nil, nil, fmt.Errorf("%w: through-all level or bound is not finite", decaderr.ErrUnsupported)
	}
	if denoted != nil {
		denoted = new(big.Rat).Set(denoted)
	}
	return stop, delta, refs, denoted, nil
}

// noFarther reports that a's denoted level lies no farther along travel than b's.
func (s *ThroughStops[T]) noFarther(a, b throughStop[T]) bool {
	if a.denoted == nil || b.denoted == nil {
		return false
	}
	order := a.denoted.Cmp(b.denoted)
	return order == 0 || (order < 0) == (s.travel > 0)
}

// scaleError bounds how far a level of at most reach moves when unit lengths
// along dir are read as multiples of dir: reach*|1/(dir.dir) - 1|, rounded up.
func (s *ThroughStops[T]) scaleError(reach float64) float64 {
	d := ratVec(s.dir)
	at := proofarith.FloatRat(reach)
	if at == nil || d[0] == nil || d[1] == nil || d[2] == nil {
		return math.Inf(1)
	}
	square := ratDot(d, d)
	if square.Sign() == 0 {
		return math.Inf(1)
	}
	off := new(big.Rat).Sub(square.Inv(square), big.NewRat(1, 1))
	return proofbound.RatFloatUp(off.Abs(off.Mul(off, at)))
}
