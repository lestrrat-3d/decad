package decad

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/boredshaft"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// directBars cuts a round bore through a round shaft's wall, joins two crossing
// round bars or keeps their common part without a mesh
// (agent-docs/bored-shaft-design.md). The result's own shape states its faces
// exactly. Its second shape is the Boolean the same call would have built, under
// the producer the call reserved, and the first reader that needs a mesh builds
// it. ok is false, with nothing changed, where the pair is outside the class or
// the document cannot put a build off; the Boolean then runs as it always has.
func directBars(ctx context.Context, d *Document, op meshbool.OperationKind, a, b *Body) (*Body, bool, error) {
	if !d.n.DefersBuild(ctx) {
		return nil, false, nil
	}
	ref := d.producerAt(ctx)
	out, err := exactBars(ctx, d, op, a, b, ref)
	if out == nil || err != nil {
		return nil, false, err
	}
	out.cut = &cutShape{values: ctx, exact: true,
		build: func(ctx context.Context) (*Body, error) {
			if err := readOperands(ctx, a, b); err != nil {
				return nil, err
			}
			cut, err := booleanBody(topo.WithProducer(ctx, ref), op, a, b, ref)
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
	kind := operationKindForBoolean(op)
	if err := d.commitOperationIn(ctx, nil, kind, operationInputsForBoolean(op, a, b), out, a, b); err != nil {
		return nil, false, err
	}
	return out, true, nil
}

// exactBars builds the exact faces of op on a and b and commits nothing. It is nil where the pair is outside the class,
// and returns only a context error. [Document.IntersectionVolume] reads it too, so that it answers as Intersect does.
func exactBars(ctx context.Context, d *Document, op meshbool.OperationKind, a, b *Body, ref producerID) (*Body, error) {
	if b.cut != nil || a.cut != nil && !a.cut.exact {
		return nil, nil
	}
	ectx, err := d.evalContext(ctx)
	if err != nil {
		return nil, nil //nolint:nilerr // the Boolean reports it
	}
	var out *topo.Body
	env := envOf(documentNode(d), ref)
	if op == meshbool.OpCut {
		p, ok := boredshaft.Of(ownNode(a), ownNode(b))
		if !ok {
			return nil, nil
		}
		out, err = boredshaft.Build(ectx, env, p)
	} else {
		p, ok := boredshaft.BarsOf(ownNode(a), ownNode(b), op == meshbool.OpIntersect)
		if !ok {
			return nil, nil
		}
		out, err = boredshaft.BuildBars(ectx, env, p)
	}
	if err != nil {
		return nil, ctx.Err()
	}
	return bodyResult(out, nil)
}
