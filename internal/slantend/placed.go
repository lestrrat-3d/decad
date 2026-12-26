package slantend

import (
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/measurement"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// Map carries section coordinates (u, v, level) into the world: the point O + L·(u, v, level), read exactly from a held
// frame and placement.
type Map struct {
	L      [3][3]*big.Rat
	O      [3]*big.Rat
	Charge massmoment.MapCharge
}

// MapOf reads the map of a section on frame that xform places.
func MapOf(frame r3.Frame, xform r3.Transform) (Map, error) {
	l, err := massmoment.PrismRotation(frame, xform)
	if err != nil {
		return Map{}, err
	}
	out := Map{L: l}
	if out.Charge, err = massmoment.MapChargeOf(l); err != nil {
		return Map{}, err
	}
	basis, err := massmoment.PlacementRotation(xform)
	if err != nil {
		return Map{}, err
	}
	at, ok := massmoment.ExactVec(frame.Origin())
	if !ok {
		return Map{}, fmt.Errorf(`%w: a section's origin is not finite`, decaderr.ErrUnsupported)
	}
	shift, ok := massmoment.ExactVec(xform.Translation())
	if !ok {
		return Map{}, fmt.Errorf(`%w: a placement's shift is not finite`, decaderr.ErrUnsupported)
	}
	for i := range out.O {
		sum := shift[i]
		for k := range at {
			sum = new(big.Rat).Add(sum, new(big.Rat).Mul(basis[i][k], at[k]))
		}
		out.O[i] = sum
	}
	return out, nil
}

// Volume is the world volume of a set with section volume v.
func (m Map) Volume(v proofbound.RatInterval) (measurement.Measurement, bool) {
	det := massmoment.Determinant(m.L)
	return Measured(proofbound.IntervalScale(v, det.Abs(det)), units.CubicMillimeters)
}

// Area is the world area of a surface with section area a.
func (m Map) Area(a proofbound.RatInterval) (measurement.Measurement, bool) {
	return Measured(m.Charge.AreaInterval(a), units.SquareMillimeters)
}

// Centroid places a point known in section coordinates.
func (m Map) Centroid(local [3]proofbound.RatInterval) (measurement.VecMeasurement, bool) {
	var at [3]float64
	worst := 0.0
	for i := range at {
		sum := proofbound.PointInterval(m.O[i])
		for k := range local {
			sum = proofbound.IntervalAdd(sum, proofbound.IntervalScale(local[k], m.L[i][k]))
		}
		c, ok := Measured(sum, units.Millimeters)
		if !ok {
			return measurement.VecMeasurement{}, false
		}
		at[i], worst = c.Value.Base(), max(worst, c.Bound.Base())
	}
	bound := proofbound.Radius3D(worst)
	return measurement.VecMeasurement{Value: r3.NewVec(at[0], at[1], at[2]), Exactness: measurement.ExactnessOf(bound),
		Bound: units.Millimeters(bound)}, true
}

// Measured is a float in the middle of iv with a bound that covers iv.
func Measured(iv proofbound.RatInterval, unit func(float64) units.Value) (measurement.Measurement, bool) {
	v, bound, ok := Middle(iv)
	return measurement.Measurement{Value: unit(v), Exactness: measurement.ExactnessOf(bound), Bound: unit(bound)}, ok
}

// Middle is the float nearest to the middle of iv, and its distance from the far end of iv.
func Middle(iv proofbound.RatInterval) (middle, bound float64, ok bool) {
	mid := new(big.Rat).Add(iv.Lo, iv.Hi)
	v, _ := mid.Mul(mid, big.NewRat(1, 2)).Float64()
	at := proofarith.FloatRat(v)
	if at == nil {
		return 0, 0, false
	}
	off := new(big.Rat).Sub(iv.Hi, at)
	if d := new(big.Rat).Sub(at, iv.Lo); d.Cmp(off) > 0 {
		off = d
	}
	bound = proofbound.RatFloatUp(off)
	return v, bound, !proofbound.IsNonFinite(bound)
}
