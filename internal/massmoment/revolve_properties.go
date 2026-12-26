package massmoment

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveangle"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// RevolveRecord carries the section, exact axis, sweep, and placement that
// define a revolve's mass moments. Bounds and allowances state whether the
// analytic path can charge every term.
type RevolveRecord struct {
	Profile momentinput.Profile
	Frame   r3.Frame
	// OriginRest is what Frame's origin leaves out of the true one, before Transform.
	OriginRest                         r3.Vec
	Transform                          r3.Transform
	Den                                revolveangle.Sweep
	Phi0, Phi1                         float64
	AU, AV, DU, DV                     float64
	AUBound, AVBound, DUBound, DVBound float64
	SectionDelta                       float64
	// RadialAdmitAllow is how far the recorded section may reach across the axis, over AxialExtentUpper along it.
	RadialAdmitAllow, AxialExtentUpper float64
	// Snap is what the recorded section may differ from the one whose ends within SnapTol of the axis stand on it.
	Snap    revolveaxis.SnapAllow
	SnapTol float64
}

// RevolveProfileMoments integrates the section and angular factors about the
// exact axis anchor. A section displacement, an axis snap and a section that
// may reach across the axis widen every moment. A displaced axis or unstated
// sweep denotation is refused before integration.
func RevolveProfileMoments(ctx context.Context, p RevolveRecord) (Moments, error) {
	if !NonNegativeFinite(p.SectionDelta) {
		return Moments{}, fmt.Errorf("%w: revolve section displacement has no finite bound", decaderr.ErrUnsupported)
	}
	if p.AUBound != 0 || p.AVBound != 0 || p.DUBound != 0 || p.DVBound != 0 {
		return Moments{}, fmt.Errorf("%w: revolve axis is not exact", decaderr.ErrUnsupported)
	}
	if !NonNegativeFinite(p.Snap.First) || !NonNegativeFinite(p.SnapTol) ||
		!NonNegativeFinite(p.RadialAdmitAllow) || !NonNegativeFinite(p.AxialExtentUpper) {
		return Moments{}, fmt.Errorf("%w: revolve section at the axis has no finite charge", decaderr.ErrUnsupported)
	}
	if !p.Den.Phi0.Valid() || !p.Den.Phi1.Valid() {
		return Moments{}, fmt.Errorf("%w: revolve sweep has no exact denotation", decaderr.ErrUnsupported)
	}
	if err := ctx.Err(); err != nil {
		return Moments{}, err
	}
	plane, err := RevolveSectionMoments(ctx, p.Profile)
	if err != nil {
		return Moments{}, err
	}
	angular, ok := RevolveSweepFactors(p.Den, p.Phi0, p.Phi1)
	if !ok {
		return Moments{}, fmt.Errorf("%w: revolve sweep has no certified angular factors", decaderr.ErrUnsupported)
	}
	if err := ctx.Err(); err != nil {
		return Moments{}, err
	}
	moments, err := RevolveMoments(plane, p.AU, p.AV, p.DU, p.DV, angular)
	if err != nil || p.SectionDelta == 0 && p.Snap == (revolveaxis.SnapAllow{}) && p.RadialAdmitAllow == 0 {
		return moments, err
	}
	return widenRevolveSection(moments, p, angular.Width)
}

// widenRevolveSection charges what the section's displacement and its contact with the axis can move. The recorded and
// the denoted section differ by an area of at most the charge's Band, and every point of either has both plane coordinates within
// Envelope of the axis anchor's. So its distance along the axis and its radius are at most reach, and a moment of degree n
// over the sweep changes by at most width·Band·reach^(n+1): each volume element carries one radius. The snap's region has
// ∫ρ dA of at most Snap.First and lies within SnapTol of the recorded walks, so it adds width·Snap.First·reach^n. The part
// of the recorded section across the axis is at most RadialAdmitAllow wide and AxialExtentUpper long, so ∫|ρ| dA over it is
// at most RadialAdmitAllow²·AxialExtentUpper, and it adds the same way.
func widenRevolveSection(m Moments, p RevolveRecord, width proofbound.RatInterval) (Moments, error) {
	axis, work := revolveaxis.Frame{AU: p.AU, AV: p.AV}, freeform.NewFreeformWork()
	charge, err := revolveaxis.ChargeOf(p.Profile, axis, p.SectionDelta, work)
	if err != nil {
		return Moments{}, err
	}
	if p.Snap != (revolveaxis.SnapAllow{}) || p.RadialAdmitAllow != 0 {
		coordUpper, err := momentinput.CoordinateUpper(p.Profile, work, nil)
		if err != nil {
			return Moments{}, err
		}
		charge.Envelope = max(charge.Envelope,
			axis.RadialUpper(revolveaxis.SectionCoordUpper(coordUpper, proofbound.AbsSumUpper(p.SectionDelta, p.SnapTol))))
	}
	if !NonNegativeFinite(charge.Band) || !NonNegativeFinite(charge.Envelope) {
		return Moments{}, fmt.Errorf("%w: revolve section displacement has no finite charge", decaderr.ErrUnsupported)
	}
	// |z| = |du·DU + dv·DV| and |r| = |dv·DU − du·DV|, with |du| and |dv| at most Envelope.
	tilt := new(big.Rat).Add(proofbound.IntervalAbsUpper(proofbound.PointInterval(proofarith.FloatRat(p.DU))),
		proofbound.IntervalAbsUpper(proofbound.PointInterval(proofarith.FloatRat(p.DV))))
	reach := tilt.Mul(tilt, proofarith.FloatRat(charge.Envelope))
	e := new(big.Rat).Mul(proofarith.FloatRat(charge.Band), reach)
	e.Add(e, proofarith.FloatRat(p.Snap.First))
	across := proofarith.FloatRat(p.RadialAdmitAllow)
	e.Add(e, new(big.Rat).Mul(new(big.Rat).Mul(across, across), proofarith.FloatRat(p.AxialExtentUpper)))
	e.Mul(e, proofbound.IntervalAbsUpper(width))
	first := new(big.Rat).Mul(e, reach)
	second := new(big.Rat).Mul(first, reach)
	m.Volume = proofbound.IntervalWiden(m.Volume, e)
	for i := range m.First {
		m.First[i] = proofbound.IntervalWiden(m.First[i], first)
		for j := range m.Second[i] {
			m.Second[i][j] = proofbound.IntervalWiden(m.Second[i][j], second)
		}
	}
	if m.Volume.Lo.Sign() <= 0 {
		return Moments{}, fmt.Errorf("%w: volume interval does not prove positive volume", decaderr.ErrUnsupported)
	}
	return m, nil
}

// RevolveProperties maps the local moments through the recorded axis frame
// and placement, then publishes mass and world centroidal inertia.
func RevolveProperties(ctx context.Context, p RevolveRecord, center measurement.VecMeasurement,
	density units.Value) (MassReadings, error) {
	unit, err := RevolveUnitInertia(ctx, p)
	if err != nil {
		return MassReadings{}, err
	}
	return unit.Properties(ctx, center, density)
}

// RevolveUnitInertia is the world centroidal inertia of a revolve at density one.
func RevolveUnitInertia(ctx context.Context, p RevolveRecord) (UnitInertia, error) {
	moments, err := RevolveProfileMoments(ctx, p)
	if err != nil {
		return UnitInertia{}, err
	}
	linear, err := RevolveRotation(p.Frame, p.DU, p.DV, p.Transform)
	if err != nil {
		return UnitInertia{}, err
	}
	return UnitInertiaOf(moments, linear)
}
