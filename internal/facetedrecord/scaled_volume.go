package facetedrecord

import (
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/units"
)

// ScaledVolume is the volume of the uniform image by s of a body whose own
// volume is source, where held is the reading of the image's mesh. The image
// denotes the similar set of the body's own set, so its volume is s³ times
// source. The result is that product where it is strictly tighter than held
// and held otherwise. Two intervals that do not meet are ErrUnsupported: one
// of them is wrong.
func ScaledVolume(source, held measurement.Measurement, s float64) (measurement.Measurement, error) {
	factor := proofbound.MeasuredScalar(s, 0)
	v := proofbound.MeasuredScalar(source.Value.Base(), source.Bound.Base())
	for range 3 {
		v = proofbound.BoundedMul(v, factor)
	}
	if proofbound.IsNonFinite(v.Value) || proofbound.IsNonFinite(v.Bound) || v.Bound >= held.Bound.Base() {
		return held, nil
	}
	lo, hi := proofbound.BoundedEnds(v)
	heldLo, heldHi := proofbound.BoundedEnds(proofbound.MeasuredScalar(held.Value.Base(), held.Bound.Base()))
	if lo > heldHi || heldLo > hi {
		return measurement.Measurement{}, fmt.Errorf("%w: the scaled volume and its mesh disagree", decaderr.ErrUnsupported)
	}
	return measurement.Measurement{
		Value:     units.CubicMillimeters(v.Value),
		Exactness: measurement.ExactnessOf(v.Bound),
		Bound:     units.CubicMillimeters(v.Bound),
	}, nil
}
