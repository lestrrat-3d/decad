package decad

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/boredshaft"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// directBore cuts a round bore through a round shaft's wall without a mesh
// (agent-docs/bored-shaft-design.md). The result's own shape states the shaft's
// faces exactly: its wall with two closed mouths for each bore, and each bore's
// wall. Its second shape is the Boolean the same call would have built, under
// the producer the call reserved, and the first reader that needs a mesh builds
// it. ok is false, with nothing changed, where the pair is outside the class or
// the document cannot put a build off; the Boolean then runs as it always has.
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
	out.cut = &cutShape{values: ctx, exact: true,
		build: func(ctx context.Context) (*Body, error) {
			if err := readOperands(ctx, a, b); err != nil {
				return nil, err
			}
			cut, err := booleanBody(topo.WithProducer(ctx, ref), meshbool.OpCut, a, b, ref)
			if err == nil {
				topo.InheritHeldChecks(ctx, ownNode(cut), []*topo.Body{bodyNode(a), bodyNode(b)})
			}
			return cut, err
		},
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
