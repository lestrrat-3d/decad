package pointquery

import (
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
)

// This file measures off the record of a full Revolve whose meridian carries a charge, and of solids of that kind that
// are apart (agent-docs/point-containment-design.md §10.1). No denoted point of the meridian lies farther from the
// recorded one than the charge, both ways.

// chargedRevolve reports a full solid Revolve whose meridian carries a charge and no rounding of another kind.
func chargedRevolve(rp revolveplan.Payload) bool {
	return rp.Full && !rp.SurfaceResult && rp.BlendDelta == 0 && rp.ArcShift == 0 && rp.OutlineDelta() > 0
}

// measuredCharged is the reading of such a Revolve: it locates as readChargedRevolve does, and states the charge in the
// distance it measures.
type measuredCharged struct{ blendedMeasured }

// readMeasuredCharged is readChargedRevolve with a distance.
func readMeasuredCharged(budget *proofbound.WorkBudget, rp revolveplan.Payload) (reading, error) {
	r, err := readChargedRevolve(budget, rp)
	if err != nil {
		return nil, err
	}
	charged, ok := asBlended(r)
	if !ok {
		return r, nil
	}
	inner, ok := charged.inner.(*revolveReading)
	if !ok {
		return r, nil
	}
	// A piece shorter than the charge has no distance enclosure. Its start is a point of the meridian within the charge
	// of all of it, so the outline leaves it out and measures that point.
	measure := *inner
	measure.rings, measure.points = charged.outline, charged.ends
	return &measuredCharged{blendedMeasured{blendedReading: *charged, measure: &measure}}, nil
}

// apartChargedNearest is the least distance from a point outside solids apart that are each measuredCharged. ok is false
// for every other reading.
func apartChargedNearest(budget *proofbound.WorkBudget, p *queryPoint, r reading) (nearestPlace, bool, error) {
	parts, ok := r.(apartReading)
	if !ok {
		return nearestPlace{}, false, nil
	}
	out := noPlace()
	for _, part := range parts {
		charged, ok := part.(*measuredCharged)
		if !ok {
			return nearestPlace{}, false, nil
		}
		place, ok, err := charged.nearest(budget, p)
		if err != nil || !ok {
			return nearestPlace{}, false, err
		}
		out = out.or(place)
	}
	return out, true, nil
}
