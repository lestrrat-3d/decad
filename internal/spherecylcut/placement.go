package spherecylcut

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/stitchflux"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

type placement struct {
	transform r3.Transform
	base      source
	centroid  measurement.VecMeasurement
	box       measurement.Box
	set       bool
}

// Transform returns the accumulated signed-permutation placement.
func (r Record) Transform() r3.Transform {
	if !r.placement.set {
		return r3.Identity()
	}
	return r.placement.transform
}

// Placed carries the chart and readings under an exact, orientation-preserving
// cardinal placement. A rounded mesh that cannot carry the original embedding
// proof, or a carrier that loses its exact coordinates, refuses.
func (r Record) Placed(ctx context.Context, env topo.Env, composed r3.Transform) (*topo.Body, error) {
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	frame, ok := placementFrame(composed)
	if !ok {
		return nil, errGraphPlacement
	}
	base := r.placement
	if !base.set {
		base = placement{base: r.source, centroid: r.centroid, box: r.box, set: true}
	}
	base.transform = composed
	r.placement = base
	r.source = base.base
	r.source.origin = frame.point(base.base.origin)
	for i, axis := range base.base.axis {
		r.source.axis[i] = composed.ApplyDir(axis)
	}
	if err := r.placeReadings(frame, base); err != nil {
		return nil, err
	}
	body, err := r.build(ctx, env, freeform.NewFreeformWork())
	if err != nil {
		return nil, err
	}
	if _, err := r.meshForBody(ctx, body, r.mesh, r.grid); err != nil {
		return nil, err
	}
	return body, nil
}

func placementFrame(xf r3.Transform) (source, bool) {
	b := xf.Basis()
	t, ok := stitchflux.RatVecOf(xf.Translation())
	if !ok || !cardinal(b.EX) || !cardinal(b.EY) || !cardinal(b.EZ) || b.EX.Cross(b.EY) != b.EZ {
		return source{}, false
	}
	return source{origin: t, axis: [3]r3.Vec{b.EX, b.EY, b.EZ}}, true
}

func (r *Record) placeReadings(frame source, base placement) error {
	centroid, shift, ok := mapReading(frame, base.centroid.Value)
	if !ok {
		return errGraphPlacement
	}
	centroidBound := proofbound.AbsSumUpper(base.centroid.Bound.Base(), shift)
	r.centroid = measurement.VecMeasurement{
		Value: centroid, Exactness: measurement.ExactnessOf(centroidBound), Bound: units.Millimeters(centroidBound),
	}
	lo, lr, loOK := mapReading(frame, base.box.Min)
	hi, hr, hiOK := mapReading(frame, base.box.Max)
	if !loOK || !hiOK {
		return errGraphPlacement
	}
	bound := proofbound.AbsSumUpper(base.box.Bound.Base(), max(lr, hr))
	if proofbound.IsNonFinite(bound) || proofbound.IsNonFinite(centroidBound) {
		return errGraphPlacement
	}
	r.box = measurement.Box{
		Min:   r3.NewVec(min(lo.X, hi.X), min(lo.Y, hi.Y), min(lo.Z, hi.Z)),
		Max:   r3.NewVec(max(lo.X, hi.X), max(lo.Y, hi.Y), max(lo.Z, hi.Z)),
		Bound: units.Millimeters(bound), Exactness: measurement.ExactnessOf(bound),
	}
	return nil
}

func mapReading(frame source, p r3.Vec) (r3.Vec, float64, bool) {
	exact, ok := stitchflux.RatVecOf(p)
	if !ok {
		return r3.Vec{}, 0, false
	}
	return roundedPoint(frame.point(exact))
}
