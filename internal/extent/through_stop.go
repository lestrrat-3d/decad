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
	exactBase    *big.Rat
	stops        []throughStop[T]
}

// NewThroughStops starts a body-relative stop reading in the travel direction.
func NewThroughStops[T any](origin, dir r3.Vec, travel float64) *ThroughStops[T] {
	s := &ThroughStops[T]{origin: origin, dir: dir, travel: travel, base: origin.Dot(dir)}
	if !proofbound.IsNonFinite(s.base) {
		s.exactBase = ratDot(ratVec(origin), ratVec(dir))
	}
	return s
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
	tol := RelativeStopTolerance(math.Max(math.Abs(hi), math.Abs(s.base)))
	threshold := new(big.Rat).Add(s.exactBase, proofarith.FloatRat(tol))
	h, d := proofarith.FloatRat(hi), proofarith.FloatRat(delta)
	switch {
	case new(big.Rat).Sub(h, d).Cmp(threshold) > 0:
		// Material lies beyond the plane outside its displacement.
	case new(big.Rat).Add(h, d).Cmp(threshold) <= 0:
		return nil
	default:
		return fmt.Errorf(`%w: a through-all sweep cannot decide whether a body is in its path: its far side sits %v mm beyond the sketch plane, known only to a displacement of %v mm`, decaderr.ErrUnsupported, hi-s.base, delta)
	}
	s.stops = append(s.stops, throughStop[T]{hi: hi, delta: delta, denoted: denoted, ref: ref})
	return nil
}

// Finish publishes the held farthest stop, a bound covering every competing
// far-end interval, dependencies ordered nearest far side first, and the
// level the stop denotes. That level is the farthest body's denoted far side,
// and only when every other body's far-end interval ends at or below the
// farthest one's lower end, so no other body can be the true farthest. It is
// nil otherwise.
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
		if upper.Cmp(lower) > 0 {
			denoted = nil
		}
		if excess := upper.Sub(upper, hi); excess.Cmp(reach) > 0 {
			reach = excess
		}
	}
	stop := s.travel * (last.hi - s.base)
	round := throughStopRound(s.origin, s.dir, last.hi, s.travel, stop)
	delta := proofbound.AbsSumUpper(round, proofbound.RatFloatUp(reach))
	if proofbound.IsNonFinite(stop) || proofbound.IsNonFinite(delta) {
		return 0, 0, nil, nil, fmt.Errorf("%w: through-all level or bound is not finite", decaderr.ErrUnsupported)
	}
	if denoted != nil {
		denoted = new(big.Rat).Set(denoted)
	}
	return stop, delta, refs, denoted, nil
}
