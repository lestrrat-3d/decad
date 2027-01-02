package decad

import (
	"context"
	"errors"

	"github.com/lestrrat-3d/decad/internal/booleaneval"
	"github.com/lestrrat-3d/decad/internal/boolupstream"
	"github.com/lestrrat-3d/decad/internal/brepmodify"
	"github.com/lestrrat-3d/decad/internal/crossprism"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/heldmass"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/runchamfer"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/units"
)

// exactRunChamfer builds the chamfer of whole runs of a prism's cap edges as exact faces (agent-docs/modify-design.md
// Part R §8.3.5). It reports false where internal/runchamfer does not admit the selection, and leaves the cutter route in
// charge. The result carries that route as the recipe of its mesh, under the identities this one reserves.
func exactRunChamfer(ctx context.Context, b *Body, edges []*topo.Edge, d float64) (blended, bool, error) {
	runs, ok := brepmodify.PartialPrismRuns(bodyNode(b), edges)
	if !ok {
		return blended{}, false, nil
	}
	p, ok, err := runchamfer.Admit(ctx, bodyNode(b), edges, d)
	if err != nil || !ok {
		return blended{}, false, err
	}
	// The cutter route takes two identities per run, a cutter's and its Cut's.
	p.Span = 2 * runs
	ref := documentHandle(b.n.Doc).producerID(ctx)
	body, err := runchamfer.Build(ctx, envOf(b.n.Doc, ref), p)
	if err != nil {
		if errors.Is(err, ErrUnsupported) && ctx.Err() == nil {
			return blended{}, false, nil
		}
		return blended{}, false, err
	}
	recipe := func(ctx context.Context) (*Body, error) {
		ctx, release := topo.WithRecipeIDs(topo.WithProducer(ctx, ref), b.n.Doc)
		defer release()
		res, matched, err := brepmodify.PartialLoopChamfer(ctx, envOf(b.n.Doc, ref), modifyHooks(), bodyNode(b), edges, d, 0, nil)
		if err != nil {
			return nil, err
		}
		if !matched || res.Span != p.Span {
			return nil, ErrUnsupported
		}
		if err := boolupstream.AttachBlended(ctx, res.Body, bodyNode(b)); err != nil {
			return nil, err
		}
		return bodyHandle(res.Body), nil
	}
	return blended{Body: body, Span: p.Span, recipe: recipe}, true, nil
}

// readChord is the chord of the reader view of an exact run chamfer, in millimetres. It keeps the view's bounds at the
// level of the cutter route's result.
const readChord = 0.001

// chamferMesh is the body a reader with no arm for an exact run chamfer reads: a faceted view of the body's own
// certified mesh (booleaneval.View), and b itself for any other body. Where the view is refused it is the cutter route's
// mesh result, and b where that is refused too. It returns only a context error. It is in root because the view is a
// field of Body.
func (b *Body) chamferMesh(ctx context.Context) (*Body, error) {
	if b == nil || !b.readsMesh() {
		return b, nil
	}
	return b.readView.Get(ctx, func(ctx context.Context) (*Body, error) {
		view, err := b.buildReadView(ctx)
		switch {
		case err == nil:
			return view, nil
		case ctx.Err() != nil:
			return nil, ctx.Err()
		case b.spare == nil:
			return b, nil
		}
		return b.shapeOf(ctx, b.spare)
	})
}

// buildReadView is the view under b's own identity, with b's own mass readings where they are the tighter ones.
func (b *Body) buildReadView(ctx context.Context) (*Body, error) {
	own := ownNode(b)
	ref := own.Origin.Producer
	ctx = topo.WithTransientIDs(topo.WithProducer(ctx, ref), b.n.Doc)
	fp, audit, err := booleaneval.View(ctx, own, readMeshes{})
	if err != nil {
		return nil, err
	}
	v, bound, exact, err := booleaneval.VolumeReading(ctx, audit, fp.VolSymDiff)
	if err != nil {
		return nil, err
	}
	volume := measurement.Measurement{Value: units.CubicMillimeters(v),
		Exactness: measurement.ExactnessOf(bound), Bound: units.CubicMillimeters(bound)}
	view, err := facetedrecord.BuildWithProof(ctx, envOf(b.n.Doc, ref), fp, audit, volume, exact)
	if err != nil {
		return nil, err
	}
	if err := heldmass.Tighter(view, heldmass.Of(own)); err != nil {
		return nil, err
	}
	topo.InheritHeldChecks(ctx, view, []*topo.Body{own})
	out := bodyHandle(view)
	out.n.Owner, out.cutOf = b, b
	out.n.SharpWall = out.n.SharpWall || b.n.SharpWall
	out.n.SharpOuter = out.n.SharpOuter || b.n.SharpOuter
	return out, nil
}

// readMeshes meshes the reader view's source no coarser than readChord.
type readMeshes struct{ pairMeshes }

func (m readMeshes) TessellateOperand(ctx context.Context, b *topo.Body, chord float64) (*topo.Mesh, bool, error) {
	return m.pairMeshes.TessellateOperand(ctx, b, min(chord, readChord))
}

// recipeMesh is the mesh result for a body with readsMesh, which the contact pair reads and the mass readings of a chamfer
// too, and b itself for any other body. It returns only a context error.
func (b *Body) recipeMesh(ctx context.Context) (*Body, error) {
	if b == nil || b.spare == nil || !b.readsMesh() {
		return b, nil
	}
	return b.shapeOf(ctx, b.spare)
}

// readsMesh reports that b's own shape is a record which only Verify, the measurements and the mesher read: an exact chamfer
// of whole runs of a cap loop, or the common part of two extrusions that cross. Every other reader takes its mesh. It is in
// root to read b's own node.
func (b *Body) readsMesh() bool {
	switch ownNode(b).ReadPayload().(type) {
	case runchamfer.Payload, crossprism.Payload:
		return true
	}
	return false
}
