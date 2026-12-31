package decad

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/exactscale"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/heldmass"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/r3"
)

// exactImage is the image of shape as a record of its own kind, built without a
// mesh (agent-docs/evaluator-design.md "Positive uniform scale"). ok is false
// where some recorded number of the image would not be exact, where the record
// is not one exactscale maps, or where the image does not build: the caller
// then takes the faceted image. The only error is a context's own.
func exactImage(ctx context.Context, d *Document, ref producerID, shape *Body, anchor r3.Vec, s float64) (*Body, bool, error) {
	source := ownNode(shape)
	// A deferred arc pattern copy keeps the exact image an eager copy takes.
	if len(source.HeldCorners) != 0 || shape.placement != nil && !shape.placement.source.Arcs {
		return nil, false, nil
	}
	env := envOf(documentNode(d), ref)
	var scaled *Body
	var err error
	switch payload := source.ReadPayload().(type) {
	case prismPayload:
		next, ok := exactscale.Prism(payload, anchor, s)
		if !ok {
			return nil, false, nil
		}
		scaled, err = bodyResult(prismrecord.Build(ctx, env, next, freeform.NewFreeformWork()))
	case brepPayload:
		next, ok := exactscale.BRep(payload, anchor, s)
		if !ok {
			return nil, false, nil
		}
		scaled, err = bodyResult(breprecord.Build(ctx, env, next))
	case revolvePayload:
		next, ok, scaleErr := exactscale.Revolve(ctx, payload, anchor, s)
		if !ok {
			return nil, false, scaleErr
		}
		scaled, err = bodyResult(revolveplan.Build(ctx, env, next, next.WorkCounter()))
	default:
		return nil, false, nil
	}
	if err != nil {
		return nil, false, ctx.Err()
	}
	node := ownNode(scaled)
	if !exactscale.CarryFaceRoles(node, source) {
		return nil, false, nil
	}
	node.SharpWall, node.SharpOuter = source.SharpWall, source.SharpOuter
	if err := heldmass.ScaledFrom(node, source, anchor, s); err != nil {
		return nil, false, ctx.Err()
	}
	return scaled, true, nil
}
