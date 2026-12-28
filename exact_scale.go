package decad

import (
	"context"
	"reflect"
	"slices"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/exactscale"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/heldmass"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// exactImage is the image of shape as a record of its own kind, built without a
// mesh (agent-docs/evaluator-design.md "Positive uniform scale"). ok is false
// where some recorded number of the image would not be exact, where the record
// is not one exactscale maps, or where the image does not build: the caller
// then takes the faceted image. The only error is a context's own.
func exactImage(ctx context.Context, d *Document, ref producerID, shape *Body, anchor r3.Vec, s float64) (*Body, bool, error) {
	source := ownNode(shape)
	if len(source.HeldCorners) != 0 || shape.placement != nil {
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
	default:
		return nil, false, nil
	}
	if err != nil {
		return nil, false, ctx.Err()
	}
	node := ownNode(scaled)
	if !carryFaceRoles(node, source) {
		return nil, false, nil
	}
	node.SharpWall = source.SharpWall
	if err := heldmass.ScaledFrom(node, source, anchor, s); err != nil {
		return nil, false, ctx.Err()
	}
	return scaled, true, nil
}

// carryFaceRoles gives each face of image the roles of the face of source it is
// the image of, as Upstream roles keyed by the face's own role names, so a later
// Transform or Copy re-attaches them. It reports false where the two bodies do
// not correspond face for face.
func carryFaceRoles(image, source *topo.Body) bool {
	from, to := topobuild.Faces(source), topobuild.Faces(image)
	if len(from) != len(to) {
		return false
	}
	table := make(topo.UpstreamRoles, len(to))
	for i, face := range to {
		if reflect.TypeOf(face.Surface) != reflect.TypeOf(from[i].Surface) {
			return false
		}
		var roles []string
		for _, ref := range face.Origins {
			roles = append(roles, ref.Role)
		}
		table[i] = topo.UpstreamEntry{Roles: roles, Origins: slices.Clip(from[i].AllOrigins())}
	}
	switch p := image.Payload.(type) {
	case prismPayload:
		p.Upstream = table
		image.Payload = p
	case brepPayload:
		p.Upstream = table
		image.Payload = p
	default:
		return false
	}
	table.Apply(image)
	return true
}
