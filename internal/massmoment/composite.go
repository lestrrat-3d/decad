package massmoment

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// Composite states a solid by whole records: any integral over the solid is the sum over Prisms and Revolves less the sum
// over PrismHoles and RevolveHoles.
type Composite struct {
	Prisms, PrismHoles     []PrismRecord
	Revolves, RevolveHoles []RevolveRecord
}

// CompositeUnitInertia sums the parts' world moments about anchor and returns the centroidal inertia at density one. Where a
// part's own integrator refuses it, the whole is refused.
func CompositeUnitInertia(ctx context.Context, c Composite, anchor r3.Vec) (UnitInertia, error) {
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
			part, err := PrismWorldMoments(ctx, p, anchor)
			if err != nil {
				return UnitInertia{}, err
			}
			total = [2]func(a, b Moments) Moments{Add, Sub}[i](total, part)
		}
	}
	for i, list := range [2][]RevolveRecord{c.Revolves, c.RevolveHoles} {
		for _, p := range list {
			part, err := RevolveWorldMoments(ctx, p, anchor)
			if err != nil {
				return UnitInertia{}, err
			}
			total = [2]func(a, b Moments) Moments{Add, Sub}[i](total, part)
		}
	}
	return worldUnitInertia(total)
}

// worldUnitInertia is the centroidal inertia at density one of moments already stated in world coordinates.
func worldUnitInertia(world Moments) (UnitInertia, error) {
	identity := [3][3]*big.Rat{}
	for i := range 3 {
		for j := range 3 {
			identity[i][j] = new(big.Rat)
			if i == j {
				identity[i][j].SetInt64(1)
			}
		}
	}
	return UnitInertiaOf(world, identity)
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
	world := Transform(roundOut(local), linear)
	heldOrigin := p.Transform.Apply(p.Frame.ToWorldUV(p.AU, p.AV))
	originBound := proofbound.ExactFrameLiftRound(p.Frame, p.Transform, p.AU, p.AV, 0, heldOrigin)
	delta := proofbound.HeldDelta(heldOrigin, anchor)
	shift := [3]*big.Rat{delta[0].Rat(), delta[1].Rat(), delta[2].Rat()}
	if p.OriginRest != (r3.Vec{}) {
		placement, err := PlacementRotation(p.Transform)
		if err != nil {
			return Moments{}, err
		}
		rest, ok := ExactVec(p.OriginRest)
		if !ok {
			return Moments{}, fmt.Errorf("%w: revolve frame origin is not finite", decaderr.ErrNotFinite)
		}
		for i := range shift {
			for k := range rest {
				shift[i].Add(shift[i], new(big.Rat).Mul(placement[i][k], rest[k]))
			}
		}
	}
	world = Shift(world, shift)
	return WidenTranslation(world, originBound)
}
