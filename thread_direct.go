package decad

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/coilshell"
	"github.com/lestrrat-3d/decad/internal/holeplan"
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
	d *Document
	b *Body
	// target is the body the operation kind consumes, and b that body or a private one made from it by cutting tools, which
	// took the prefix producers before the coil.
	target                  *Body
	kind                    OperationKind
	tools                   []*Body
	prefix                  producerID
	face                    *Face
	bore                    *threadpart.Bore // b where a mesh Boolean made that, in place of face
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
	base := d.producerAt(ctx) + t.prefix
	node, wall, names := bodyNode(t.b), faceNode(t.face), [][]provenance.Ref(nil)
	if t.bore != nil {
		node, wall, names = t.bore.Part, t.bore.Wall, t.bore.Names
	}
	part, why, err := threadpart.Build(ectx, threadpart.Request{Part: node, Face: wall, Names: names, Frame: t.frame,
		Plan: t.plan, Radius: t.radius, Length: t.length, Pitch: t.pitch, Stopped: t.stopped, External: t.external, Left: t.left,
		Tool: base, Result: base + 1 + producerID(len(t.tools))}, t.hooks())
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
	if err := d.commitOperationSpanPrefixIn(ctx, nil, t.kind,
		[]OperationInput{{Body: t.target, Role: operationRoleTarget, Use: InputConsumed}}, out, t.prefix+1, producerID(len(t.tools)+1), t.target); err != nil {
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

// cut is the same part as combineTools cuts it out of target, with the identities it gives, as a body the document does not hold.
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
	ref := t.d.producerAt(ctx) + capture.producerSpan(ctx, t.d)
	out := t.target
	var warnings opdiagnostic.CompositeSummaries
	for _, tool := range append(slices.Clip(t.tools), coil) {
		if out, err = booleanBody(fine, meshbool.OpCut, out, tool, ref); err != nil {
			return nil, err
		}
		warnings.Add(out.n.OperationWarnings, int(t.kind))
		ref++
	}
	out.n.OperationWarnings = warnings.Records()
	topo.InheritHeldChecks(ctx, ownNode(out), []*topo.Body{bodyNode(t.target)})
	stampOperationWarningKind(out, t.kind)
	return out, nil
}

// directHoleThread builds a straight hole through a plain prism with its thread, without a Boolean that meshes
// (agent-docs/thread-surface-design.md §4). bore holds the hole's tools, whose producers capture has counted. It returns no
// body where the hole must be cut with its thread.
func directHoleThread(ctx context.Context, d *Document, b *Body, spec holeSpec, in holeplan.Input, tap *holeTap, bore []*Body,
	capture *operationHistoryCapture) (*Body, error) {
	if _, through := spec.depth.(ThroughHole); !through || spec.head != nil || len(bore) != 1 || in.Margin != 0 ||
		!d.n.DefersBuild(ctx) || !threadpart.Plain(bodyNode(b)) {
		return nil, nil //nolint:nilnil // the caller cuts the thread
	}
	// The coil takes the producer after the bore's, the bored part the next one, and the threaded part the last.
	prefix := capture.producerSpan(ctx, d)
	trial, _ := topo.WithTrialChecks(ctx) // the threaded part does not rest on a mesh of the bored one
	bored, err := booleanBody(trial, meshbool.OpCut, b, bore[0], d.producerAt(ctx)+prefix+1)
	if err != nil {
		return nil, ctx.Err() // the caller's own cut reports it
	}
	if len(bored.n.OperationWarnings) > 0 {
		return nil, nil //nolint:nilnil // the caller cuts the thread
	}
	t := directThread{d: d, b: bored, target: b, kind: OperationHole, tools: bore, prefix: prefix, frame: tap.frame, plan: tap.plan,
		pitch: tap.pitch, stopped: spec.thread.lengthSet, left: tap.leftHand, ends: tapEnds(tap, in.Diameter/2, bore, b)}
	if threadpart.Plain(bodyNode(bored)) {
		t.face, t.length, t.radius = boreWall(bored, tap.frame)
	} else {
		if t.bore, err = threadpart.NewBore(ctx, envOf(documentNode(d), bored.n.Origin.Producer), bodyNode(b), bodyNode(bored), tap.frame,
			in.Diameter/2); err != nil {
			return nil, ctx.Err() // the caller cuts the thread
		}
		if t.bore != nil {
			t.length, t.radius = t.bore.Length, in.Diameter/2
		}
	}
	if t.face == nil && t.bore == nil {
		return nil, nil //nolint:nilnil // the caller cuts the thread
	}
	out, _, err := t.run(ctx)
	return out, err
}

// boreWall is the round wall of part whose axis passes nearest to the origin of frame, a tapped bore's, with its length and
// radius. How far off it stands is part of the thread's bound (threadpart, Slip). It is nil where part has no such wall.
func boreWall(part *Body, frame r3.Frame) (wall *Face, length, radius float64) {
	near := math.Inf(1)
	for _, f := range part.Faces() {
		cyl, ok := f.Surface().(Cylinder)
		if !ok {
			continue
		}
		v := frame.Origin().Sub(cyl.Origin)
		off := v.Cross(cyl.Axis).Len() / cyl.Axis.Len()
		if !(off < near) {
			continue
		}
		if _, l, external, r, err := threadFrame(f, cyl); err == nil && !external {
			wall, length, radius, near = f, l, r, off
		}
	}
	return wall, length, radius
}
