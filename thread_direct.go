package decad

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/coilshell"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/opdiagnostic"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/threadpart"
	"github.com/lestrrat-3d/decad/internal/threadplan"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// This file hands Thread's request to internal/threadpart and publishes its body with the cut as its second shape
// (agent-docs/thread-surface-design.md §2, §4). It needs the document's operand meshes, its coil and its commit.

// directThread is a thread on face, a wall of b, whose axis is the V axis of frame.
type directThread struct {
	d                       *Document
	b                       *Body
	face                    *Face
	frame                   r3.Frame
	plan                    threadplan.Plan
	radius, length, pitch   float64
	stopped, external, left bool
	ends                    []threadplan.End // of b, read before the commit retires it
}

// run builds and commits the thread without a Boolean. It returns no body and the reason where the cut must be built
// instead. Its only error is one of the context or the commit.
func (t directThread) run(ctx context.Context) (*Body, string, error) {
	d := t.d
	if !d.n.DefersBuild(ctx) {
		return nil, "a private build", nil
	}
	ectx, err := d.evalContext(ctx)
	if err != nil {
		return nil, "a document option is invalid", nil //nolint:nilerr // the cut reports it
	}
	base := d.producerAt(ctx)
	part, why, err := threadpart.Build(ectx, threadpart.Request{Part: bodyNode(t.b), Face: faceNode(t.face), Frame: t.frame,
		Plan: t.plan, Radius: t.radius, Length: t.length, Pitch: t.pitch, Stopped: t.stopped, External: t.external, Left: t.left,
		Tool: base}, t.hooks())
	if part == nil || err != nil {
		return nil, why, err
	}
	out := bodyHandle(part.Body)
	if _, err := tessellateContext(ectx, out, units.Millimeters(part.MeshBound), VerifyNone); err != nil {
		return nil, "the mesh cannot be read back at its own bound", ctx.Err()
	}
	out.cut = &cutShape{values: ctx, room: part.Room,
		build: func(ctx context.Context) (*Body, error) { return t.cut(topo.WithProducer(ctx, base)) },
		floor: func(context.Context) (float64, error) { return part.AreaFloor, nil }}
	if err := d.commitOperationSpanPrefixIn(ctx, nil, OperationThread,
		[]OperationInput{{Body: t.b, Role: operationRoleTarget, Use: InputConsumed}}, out, 1, 1, t.b); err != nil {
		return nil, "", err
	}
	return out, "", nil
}

func (t directThread) hooks() threadpart.Hooks {
	return threadpart.Hooks{
		Env: func(ref provenance.Producer) topo.Env { return envOf(documentNode(t.d), ref) },
		Mesh: func(ctx context.Context, b *topo.Body, chord float64) (*topo.Mesh, error) {
			m, _, err := tessellateBooleanOperand(ctx, bodyHandle(b), chord)
			if err != nil {
				return nil, err
			}
			return &m.n, nil
		},
		Floor: func(ctx context.Context, sagitta float64) (coilshell.CutFloor, error) {
			coil, err := recordThreadCoil(ctx, t.d, t.frame, t.plan, t.pitch, t.left, true, t.ends)
			if err != nil {
				return coilshell.CutFloor{}, err
			}
			return coil.CutFloor(ctx, coilshell.CutStock{External: t.external, Radius: t.radius, Length: t.length, Sagitta: sagitta})
		},
	}
}

// cut is the same thread as combineTools cuts it, with the identities it gives, as a body the document does not hold.
func (t directThread) cut(ctx context.Context) (*Body, error) {
	toolCtx, capture := privateConstructionContext(ctx)
	coil, err := buildThreadCoil(toolCtx, t.d, t.frame, t.plan, t.pitch, t.left, true, t.ends)
	if err != nil {
		return nil, err
	}
	fine, err := withThreadCut(ctx, t.plan.Chord(t.pitch), coil)
	if err != nil {
		return nil, err
	}
	out, err := booleanBody(fine, meshbool.OpCut, t.b, coil, t.d.producerAt(ctx)+capture.producerSpan(ctx, t.d))
	if err != nil {
		return nil, err
	}
	var warnings opdiagnostic.CompositeSummaries
	warnings.Add(out.n.OperationWarnings, int(OperationThread))
	out.n.OperationWarnings = warnings.Records()
	topo.InheritHeldChecks(ctx, ownNode(out), []*topo.Body{bodyNode(t.b)})
	stampOperationWarningKind(out, OperationThread)
	return out, nil
}
