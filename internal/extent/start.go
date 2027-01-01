package extent

import (
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// Start is the level a linear sweep starts from, measured along the sketch
// plane's normal (agent-docs/evaluator-design.md §5): the held level, its
// proven displacement from the stated one, and that stated level exactly. The
// zero Start is the sketch plane itself.
type Start struct {
	Z, Delta float64
	Exact    *big.Rat
}

// StartFrom reads a signed start offset. A zero offset is the zero Start, so
// it sweeps exactly as no offset does.
func StartFrom(v units.Value) (Start, error) {
	z, delta, err := DisplacementIn(v, units.Length, units.Millimeter, "the start offset")
	if err != nil {
		return Start{}, err
	}
	if math.IsNaN(z) || math.IsInf(z, 0) {
		return Start{}, fmt.Errorf(`%w: the start offset is not finite`, decaderr.ErrNotFinite)
	}
	if z == 0 && delta == 0 {
		return Start{}, nil
	}
	return Start{Z: z, Delta: delta, Exact: ExactConversion(v, units.Millimeter)}, nil
}

// IsSet reports whether the sweep starts off the sketch plane.
func (s Start) IsSet() bool { return s.Exact != nil }

// Shift carries a level stated from the start onto the sketch plane's axis.
// level and delta are the held distance from the start and its displacement,
// and exact is the distance it denotes. The shifted level denotes the exact
// sum, and its displacement is that sum's distance from the held float. The
// zero Start returns its arguments.
func (s Start) Shift(level, delta float64, exact *big.Rat) (float64, float64, *big.Rat, error) {
	if !s.IsSet() {
		return level, delta, exact, nil
	}
	if exact == nil {
		return 0, 0, nil, fmt.Errorf(`%w: a level measured from a start offset has no exact distance`, decaderr.ErrUnsupported)
	}
	sum := new(big.Rat).Add(s.Exact, exact)
	held, _ := sum.Float64()
	if math.IsInf(held, 0) {
		return 0, 0, nil, fmt.Errorf(`%w: the swept level is not finite`, decaderr.ErrNotFinite)
	}
	return held, proofarith.RationalFloatError(sum, held), sum, nil
}

// Level is one end of a sweep interval. The zero Level is an end the extent
// does not state, which sits on the start. FromStart states that Z is a
// distance from the start, as a caller's distance is; otherwise Z already
// counts from the sketch plane, as a body-relative stop does. Exact is the
// level Z denotes, or that distance denotes, nil where none is known.
type Level struct {
	Z, Delta  float64
	Exact     *big.Rat
	FromStart bool
}

// resolve counts an end from the sketch plane.
func (s Start) resolve(l Level) (Level, error) {
	switch {
	case l == Level{}:
		return Level{Z: s.Z, Delta: s.Delta, Exact: s.Exact}, nil
	case l.FromStart:
		z, delta, exact, err := s.Shift(l.Z, l.Delta, l.Exact)
		return Level{Z: z, Delta: delta, Exact: exact}, err
	}
	return l, nil
}

// Between counts the ends lo and hi of a sweep from the sketch plane and
// refuses a sweep a start offset rounded to no thickness (Thick).
func (s Start) Between(lo, hi Level) (Level, Level, error) {
	lo, err := s.resolve(lo)
	if err != nil {
		return Level{}, Level{}, err
	}
	hi, err = s.resolve(hi)
	if err != nil {
		return Level{}, Level{}, err
	}
	return lo, hi, s.Thick(lo.Z, hi.Z)
}

// To is Between for a one-sided sweep from the start to stop, which lies ahead
// of the start along the plane normal or behind it.
func (s Start) To(stop Level, ahead bool) (Level, Level, error) {
	if ahead {
		return s.Between(Level{}, stop)
	}
	return s.Between(stop, Level{})
}

// Thick refuses an interval from z0 to z1 that holds no thickness under a
// start offset: the two held levels are one float.
func (s Start) Thick(z0, z1 float64) error {
	if s.IsSet() && !(z0 < z1) {
		return fmt.Errorf(`%w: the extent sweeps no solid from the start offset`, decaderr.ErrDegenerate)
	}
	return nil
}

// OnFrame refuses a start offset whose start plane on frame lies past the
// float range. The zero Start is the sketch plane itself.
func (s Start) OnFrame(frame r3.Frame) error {
	if !s.IsSet() {
		return nil
	}
	p := frame.Origin().Add(frame.N().Scale(s.Z))
	if proofbound.IsNonFinite(p.X) || proofbound.IsNonFinite(p.Y) || proofbound.IsNonFinite(p.Z) {
		return errStartPlane
	}
	return nil
}

// errStartPlane refuses a start plane, or a stop read from it, that no float
// holds.
var errStartPlane = fmt.Errorf(`%w: the start plane is too far out to read a stop from it`, decaderr.ErrNotFinite)
