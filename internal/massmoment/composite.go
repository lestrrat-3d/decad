package massmoment

import (
	"context"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// Composite is a solid stated by whole records: the parts of Prisms and Revolves together, which do not overlap, less
// those of PrismHoles and RevolveHoles, which do not overlap either and lie wholly in the former.
type Composite struct {
	Prisms, PrismHoles     []PrismRecord
	Revolves, RevolveHoles []RevolveRecord
}

// CompositeProperties sums the parts' world moments about center, then publishes mass and centroidal inertia. A part that
// its own integrator refuses refuses the whole.
func CompositeProperties(ctx context.Context, c Composite, center measurement.VecMeasurement, density units.Value) (MassReadings, error) {
	var total Moments
	for i := range 3 {
		total.First[i] = proofbound.PointInterval(new(big.Rat))
		for j := range 3 {
			total.Second[i][j] = proofbound.PointInterval(new(big.Rat))
		}
	}
	total.Volume = proofbound.PointInterval(new(big.Rat))
	for i, list := range [2][]PrismRecord{c.Prisms, c.PrismHoles} {
		for _, p := range list {
			part, err := PrismWorldMoments(ctx, p, center.Value)
			if err != nil {
				return MassReadings{}, err
			}
			total = [2]func(a, b Moments) Moments{Add, Sub}[i](total, part)
		}
	}
	for i, list := range [2][]RevolveRecord{c.Revolves, c.RevolveHoles} {
		for _, p := range list {
			part, err := RevolveWorldMoments(ctx, p, center.Value)
			if err != nil {
				return MassReadings{}, err
			}
			total = [2]func(a, b Moments) Moments{Add, Sub}[i](total, part)
		}
	}
	identity := [3][3]*big.Rat{}
	for i := range 3 {
		for j := range 3 {
			identity[i][j] = new(big.Rat)
			if i == j {
				identity[i][j].SetInt64(1)
			}
		}
	}
	inertia, mass, err := AffineInertia(total, identity, density)
	if err != nil {
		return MassReadings{}, err
	}
	return Publish(ctx, center, mass, inertia)
}

// RevolveWorldMoments integrates a Revolve about anchor in world coordinates.
// The intervals include the recorded frame and placement lift rounding.
func RevolveWorldMoments(ctx context.Context, p RevolveRecord, anchor r3.Vec) (Moments, error) {
	local, err := RevolveProfileMoments(ctx, p)
	if err != nil {
		return Moments{}, err
	}
	linear, err := RevolveRotation(p.Frame, p.DU, p.DV, p.Transform)
	if err != nil {
		return Moments{}, err
	}
	world := Transform(local, linear)
	heldOrigin := p.Transform.Apply(p.Frame.ToWorldUV(p.AU, p.AV))
	originBound := proofbound.ExactFrameLiftRound(p.Frame, p.Transform, p.AU, p.AV, 0, heldOrigin)
	delta := proofbound.HeldDelta(heldOrigin, anchor)
	world = Shift(world, [3]*big.Rat{delta[0].Rat(), delta[1].Rat(), delta[2].Rat()})
	return WidenTranslation(world, originBound)
}
