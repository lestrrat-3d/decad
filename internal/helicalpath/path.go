// Package helicalpath records the denoted geometry of a constant-pitch helix.
package helicalpath

import (
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/coil"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	b "github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// Input is the authored helix geometry. Start fixes the radius and phase.
type Input struct {
	Start, AxisPoint, Axis r3.Vec
	Pitch, Turns           units.Value
	LeftHand               bool
}

// Record carries the exact source and outward intervals for its carrier.
type Record struct {
	Input
	Before, After                float64
	Origin, Normal, Radial, Side b.IvVec3
	Radius, Rise, Lead, Speed    b.RatInterval
	TotalTurns                   *big.Rat
}

// Station encloses a centerline position and its directed section frame.
type Station struct {
	Center, Tangent, Radial, Across b.IvVec3
}

// Read validates and encloses the helix in the caller's coordinate system.
func Read(in Input) (Record, error) {
	start, startOK := b.IvVec3Of(in.Start)
	axis, axisOK := b.IvVec3Of(in.Axis)
	base, baseOK := b.IvVec3Of(in.AxisPoint)
	if !startOK || !axisOK || !baseOK {
		return Record{}, fmt.Errorf("%w: a helix needs finite coordinates and axis", decaderr.ErrNotFinite)
	}
	pitch, err := Magnitude(in.Pitch, units.Length, false)
	if err != nil {
		return Record{}, fmt.Errorf("helix pitch: %w", err)
	}
	turns, err := Magnitude(in.Turns, units.Dimensionless, false)
	if err != nil {
		return Record{}, fmt.Errorf("helix turns: %w", err)
	}
	lengthSq := b.IvVec3NormSq(axis)
	if lengthSq.Lo.Sign() == 0 {
		return Record{}, fmt.Errorf("%w: a helix axis needs nonzero direction", decaderr.ErrDegenerate)
	}
	fromBase := b.IvVec3Sub(start, base)
	dot := b.IvVec3Dot(fromBase, axis)
	projection, _ := b.IntervalQuo(dot, lengthSq)
	origin := b.IvVec3Add(base, b.IvVec3Mul(axis, projection))
	radialRaw := b.IvVec3Sub(start, origin)
	radiusSq := b.IvVec3NormSq(radialRaw)
	if radiusSq.Lo.Sign() == 0 {
		return Record{}, fmt.Errorf("%w: a helix start must lie off the axis", decaderr.ErrDegenerate)
	}
	radius, _ := b.SqrtInterval(radiusSq)
	axisLength, _ := b.SqrtInterval(lengthSq)
	invAxis, axisResolved := b.IntervalQuo(Const(1, 1), axisLength)
	invRadius, radiusResolved := b.IntervalQuo(Const(1, 1), radius)
	if !axisResolved || !radiusResolved {
		return Record{}, fmt.Errorf("%w: cannot resolve the helix axis or radius", decaderr.ErrUnsupported)
	}
	normal := b.IvVec3Mul(axis, invAxis)
	radial := b.IvVec3Mul(radialRaw, invRadius)
	rise := b.PointInterval(proofarith.FloatRat(pitch))
	lead, _ := b.IntervalQuo(rise, b.TwoPiIv)
	speed, _ := b.SqrtInterval(b.IntervalAdd(radiusSq, b.IntervalSquare(lead)))
	if speed.Lo.Sign() <= 0 {
		return Record{}, fmt.Errorf("%w: cannot resolve helix speed", decaderr.ErrUnsupported)
	}
	return Record{
		Input: in, Origin: origin, Normal: normal, Radial: radial, Side: b.IvVec3Cross(normal, radial),
		Radius: radius, Rise: rise, Lead: lead, Speed: speed, TotalTurns: proofarith.FloatRat(turns),
	}, nil
}

// At encloses a station at an exact fraction measured in turns.
func (r Record) At(turn *big.Rat, memo *b.TurnTrigMemo) Station {
	sine, cosine := coil.TurnSinCosMemo(memo, turn)
	if r.LeftHand {
		sine = b.IntervalNeg(sine)
	}
	radial := b.IvVec3Add(b.IvVec3Mul(r.Radial, cosine), b.IvVec3Mul(r.Side, sine))
	angular := b.IvVec3Cross(r.Normal, radial)
	if r.LeftHand {
		angular = b.IvVec3Mul(angular, Const(-1, 1))
	}
	tangent := b.IvVec3Add(b.IvVec3Mul(angular, r.Radius), b.IvVec3Mul(r.Normal, r.Lead))
	reciprocal, _ := b.IntervalQuo(Const(1, 1), r.Speed)
	tangent = b.IvVec3Mul(tangent, reciprocal)
	center := b.IvVec3Add3(r.Origin, b.IvVec3Mul(radial, r.Radius),
		b.IvVec3Mul(r.Normal, b.IntervalScale(r.Rise, turn)))
	if turn.Sign() == 0 {
		center, _ = b.IvVec3Of(r.Start)
	}
	return Station{Center: center, Tangent: tangent, Radial: radial, Across: b.IvVec3Cross(tangent, radial)}
}

// Tip prolongs an endpoint along its shared directed tangent.
func (s Station) Tip(length float64) Station {
	s.Center = b.IvVec3Add(s.Center, b.IvVec3Mul(s.Tangent, b.PointInterval(proofarith.FloatRat(length))))
	return s
}

// Held publishes a vector and an outward Euclidean displacement bound.
func Held(v b.IvVec3) (r3.Vec, float64, bool) {
	var coords [3]float64
	var bounds [3]float64
	for i := range v {
		x, ok := coil.Held(v[i])
		if !ok {
			return r3.Vec{}, 0, false
		}
		coords[i], bounds[i] = x.Value, x.Bound
	}
	bound := b.AbsSumUpper(bounds[:]...)
	return r3.NewVec(coords[0], coords[1], coords[2]), bound, !b.IsNonFinite(bound)
}

// Const returns a point interval for a small exact rational.
func Const(n, d int64) b.RatInterval { return b.PointInterval(big.NewRat(n, d)) }

// Magnitude validates the kind, range and sign of a helical input.
func Magnitude(v units.Value, kind units.Kind, allowZero bool) (float64, error) {
	if v.Kind() != kind {
		return 0, fmt.Errorf("%w: expected %s, got %s", decaderr.ErrUnitKind, kind, v.Kind())
	}
	value := v.Base()
	if b.IsNonFinite(value) {
		return 0, fmt.Errorf("%w: the magnitude must be finite", decaderr.ErrNotFinite)
	}
	if value < 0 {
		return 0, fmt.Errorf("%w: the magnitude must be nonnegative", decaderr.ErrNegativeMagnitude)
	}
	if value == 0 && !allowZero {
		return 0, fmt.Errorf("%w: the magnitude must be positive", decaderr.ErrDegenerate)
	}
	return value, nil
}
