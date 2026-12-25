package decad

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/booleaneval"
	"github.com/lestrrat-3d/decad/internal/boredshaft"
	"github.com/lestrrat-3d/decad/internal/crossbore"
	"github.com/lestrrat-3d/decad/internal/crossmesh"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// directBore cuts a round bore through a round shaft's wall without a mesh
// (agent-docs/bored-shaft-design.md). The result's own shape states the shaft's
// faces exactly: its wall with two closed mouths for each bore, and each bore's
// wall. Its second shape is a mesh, under the producer the call reserved, and
// the first reader that needs one builds it: straight from the exact faces, or by
// the Boolean the same call would have run where internal/crossmesh declines. ok
// is false, with nothing changed, where the pair is outside the class or the
// document cannot put a build off; the Boolean then runs as it always has.
func directBore(ctx context.Context, d *Document, a, b *Body) (*Body, bool, error) {
	if !d.n.DefersBuild(ctx) || b.cut != nil || a.cut != nil && !a.cut.exact {
		return nil, false, nil
	}
	p, ok := boredshaft.Of(ownNode(a), ownNode(b))
	if !ok {
		return nil, false, nil
	}
	ectx, err := d.evalContext(ctx)
	if err != nil {
		return nil, false, nil //nolint:nilerr // the Boolean reports it
	}
	ref := d.producerAt(ctx)
	out, err := bodyResult(boredshaft.Build(ectx, envOf(documentNode(d), ref), p))
	if err != nil {
		return nil, false, ctx.Err()
	}
	parts := []*topo.Body{ownNode(a), ownNode(b)}
	if a.cut != nil {
		parts = append(slices.Clone(a.cut.parts), ownNode(b))
	}
	out.cut = &cutShape{values: ctx, exact: true, parts: parts,
		build: func(ctx context.Context) (*Body, error) {
			if mesh, err := boredMesh(ctx, d, out, a, b, ref); err == nil || ctx.Err() != nil {
				return mesh, err
			}
			a, b := a, b
			if err := readOperands(ctx, &a, &b); err != nil {
				return nil, err
			}
			cut, err := booleanBody(topo.WithProducer(ctx, ref), meshbool.OpCut, a, b, ref)
			if err == nil {
				topo.InheritHeldChecks(ctx, ownNode(cut), []*topo.Body{bodyNode(a), bodyNode(b)})
			}
			return cut, err
		},
		ready: func() (*Body, error) { return out.operandIn(context.WithoutCancel(ctx)) },
		floor: func(context.Context) (float64, error) { return 0, nil }}
	out.cut.check = topo.NewHeldCheck(func(ctx context.Context) error {
		_, err := out.operandIn(ctx)
		return err
	})
	out.n.HeldChecks = append(out.n.HeldChecks, out.cut.check)
	kind := operationKindForBoolean(meshbool.OpCut)
	if err := d.commitOperationIn(ctx, nil, kind, operationInputsForBoolean(meshbool.OpCut, a, b), out, a, b); err != nil {
		return nil, false, err
	}
	return out, true, nil
}

// boredMesh builds the mesh of body, the cut of a by b, straight from its faces, so that a shaft with many bores is
// meshed once. It declines what crossmesh does.
func boredMesh(ctx context.Context, d *Document, body, a, b *Body, ref producerID) (*Body, error) {
	p, ok := ownNode(body).ReadPayload().(boredshaft.Payload)
	if !ok {
		return nil, ErrUnsupported
	}
	model, err := p.Model()
	if err != nil {
		return nil, err
	}
	// The tolerances that the Booleans of the same cuts ask for: the least of them for the shaft, and for the bores.
	parts, tol := body.cut.parts, []float64{math.Inf(1)}
	for _, tool := range parts[1:] {
		shaft, bore, err := booleaneval.CutChords(ctx, parts[0], tool)
		if err != nil {
			return nil, err
		}
		tol[0] = min(tol[0], shaft)
		tol = append(tol, bore)
	}
	// The strips beside a mouth hold long narrow facets, which add to the area bound. A tenth finer chords make up for it.
	tol[0] *= 0.9
	// The rule reads boxes along the world's axes, so a turned bore gets a coarser chord than the same bore along an axis.
	// Every bore takes the finest one.
	least := slices.Min(tol[1:])
	for i := range tol[1:] {
		tol[i+1] = least
	}
	mesh, err := crossmesh.Build(ctx, model, tol)
	if err != nil {
		return nil, err
	}
	var record *facetedrecord.CrossCylinderBoreRecord
	if a.cut == nil {
		record = crossbore.RecognizeBore(ownNode(a), ownNode(b))
	}
	out, err := bodyResult(mesh.Body(ctx, envOf(documentNode(d), ref), ownNode(body), record))
	if err != nil {
		return nil, err
	}
	topo.InheritHeldChecks(ctx, ownNode(out), parts)
	return out, nil
}
