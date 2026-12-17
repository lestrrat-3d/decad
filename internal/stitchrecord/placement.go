package stitchrecord

import (
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/measurement"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"

	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// This file holds what a placed stitched body owes its placement's held basis,
// which is orthonormal only to rounding. The body denotes the exact image of
// the body at rest under the held numbers (agent-docs/evaluator-design.md §5.1).

// placement is a transform read exactly, with the charge of its linear part.
// Both the basis and the charge are zero for the identity.
type placement struct {
	basis  [3][3]*big.Rat
	offset r3.Vec
	charge massmoment.MapCharge
}

func readPlacement(xform r3.Transform) (placement, error) {
	if xform == r3.Identity() {
		return placement{}, nil
	}
	basis, err := massmoment.PlacementRotation(xform)
	if err != nil {
		return placement{}, err
	}
	charge, err := massmoment.MapChargeOf(basis)
	if err != nil {
		return placement{}, err
	}
	return placement{basis: basis, offset: xform.Translation(), charge: charge}, nil
}

// stretchedBound bounds the image of a distance of at most bound. A basis that
// is exactly orthonormal leaves the bound as it is.
func stretchedBound(bound float64, charge massmoment.MapCharge) float64 {
	if charge.Stretch == 0 {
		return bound
	}
	return massmoment.PlacedBound(bound, charge)
}

// placedCornerBound bounds how far a placed held corner lies from the image of any corner its class stands for. A corner up to
// classBound away keeps that distance only up to the stretch of the held basis, and delta is the rounding of the held corner's
// own placement.
func placedCornerBound(charge massmoment.MapCharge, delta, classBound float64) float64 {
	if classBound == 0 {
		return delta
	}
	return proofbound.AbsSumUpper(delta, stretchedBound(classBound, charge))
}

// restMass is the volume and the centroid that the build at rest proved for a
// curved solid. Every later placement reads them.
type restMass struct {
	volume   measurement.Measurement
	centroid measurement.VecMeasurement
}

// chargeCurvedMass widens the volume and centroid bounds of a placed curved
// solid until they cover the exact image of the body at rest. That image has
// |det L| times the volume, and its centroid is the image of the centroid.
//
// The flux integral mixes placed axis points with radii at rest, so its value
// has taken an unknown part of the basis' stretch and no charge by |det L|
// alone covers it: a basis that stretches a cylinder along its axis and shrinks
// it across can keep the volume while the value grows. The value is therefore
// compared with the image itself. No value changes and no bound shrinks, and an
// exactly orthonormal basis that keeps its hand changes nothing.
//
// A mirror is compared even where its basis is exact: the flux of a mirrored
// solid reads planes whose frames were built again right-handed, so nothing but
// the comparison ties its value to the image.
func (p placement) chargeCurvedMass(body *topo.Body, rest *restMass) error {
	det := massmoment.Determinant(p.basis)
	if p.charge == (massmoment.MapCharge{}) && det.Sign() > 0 {
		return nil
	}
	if rest == nil {
		return fmt.Errorf(`%w: a placed curved stitched solid has no reading at rest to place`, decaderr.ErrUnsupported)
	}
	volume, at, spread := proofarith.FloatRat(body.Volume.Value.Base()), proofarith.FloatRat(rest.volume.Value.Base()), proofarith.FloatRat(rest.volume.Bound.Base())
	held, okHeld := massmoment.ExactVec(body.Centroid.Value)
	center, okCenter := massmoment.ExactVec(rest.centroid.Value)
	offset, okOffset := massmoment.ExactVec(p.offset)
	if volume == nil || at == nil || spread == nil || !okHeld || !okCenter || !okOffset {
		return fmt.Errorf(`%w: a placed curved stitched solid has a reading that is not finite`, decaderr.ErrNotFinite)
	}

	det.Abs(det)
	off := new(big.Rat).Sub(volume, at.Mul(at, det))
	off.Abs(off).Add(off, spread.Mul(spread, det))
	bound := max(body.Volume.Bound.Base(), proofbound.RatFloatUp(off))
	body.Volume.Bound, body.Volume.Exactness = units.CubicMillimeters(bound), measurement.ExactnessOf(bound)

	square := new(big.Rat)
	for i, row := range p.basis {
		gap := new(big.Rat).Sub(held[i], offset[i])
		for k, factor := range row {
			gap.Sub(gap, new(big.Rat).Mul(factor, center[k]))
		}
		square.Add(square, gap.Mul(gap, gap))
	}
	far := proofbound.AbsSumUpper(proofbound.RatSqrtUp(square), stretchedBound(rest.centroid.Bound.Base(), p.charge))
	bound = max(body.Centroid.Bound.Base(), far)
	body.Centroid.Bound, body.Centroid.Exactness = units.Millimeters(bound), measurement.ExactnessOf(bound)
	return nil
}
