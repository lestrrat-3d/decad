package decad

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/booleandispatch"
	"github.com/lestrrat-3d/decad/internal/coilshell"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/opdiagnostic"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/threadpart"
	"github.com/lestrrat-3d/decad/internal/threadplan"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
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
	bore                    *threadpart.Bore // b and face where b is a mesh
	frame                   r3.Frame
	plan                    threadplan.Plan
	radius, length, pitch   float64
	stopped, external, left bool
	ends                    []threadplan.End // of b, read before the commit retires it
	// replan plans the same request on the cut of target and makes its tools, or is nil where target had one shape. What the
	// plan reads differs there: the box's bound, by which a through tool is as long, the last bit of a length, and the exact
	// circles at the ends, of which bare are the ones that every shape of target has.
	replan func(ctx context.Context, cut *Body) (directThread, error)
	bare   []threadplan.End
	work   *proofbound.WorkBudget // of the whole attempt, or nil for run to begin one
}

// run builds and commits the thread without a Boolean. It returns no body and the reason where the cut must be built
// instead. Its only error is one of the context or the commit.
func (t directThread) run(ctx context.Context) (*Body, string, error) {
	d := t.d
	if !d.n.DefersBuild(ctx) {
		return nil, "a private build", nil
	}
	if t.work == nil {
		t.work = threadpart.NewWork(ctx)
	}
	ectx, err := d.evalContext(proofbound.WithWork(ctx, t.work))
	if err != nil {
		return nil, "a document option is invalid", nil //nolint:nilerr // the cut reports it
	}
	ctx = proofbound.WithWork(ctx, nil) // the commit and the cut put off are no part of the attempt
	base := d.producerAt(ctx) + t.prefix
	bore := t.bore
	if bore == nil {
		bore = &threadpart.Bore{Part: bodyNode(t.b), Wall: faceNode(t.face)}
	}
	if err := t.work.Reserve(uint64(len(bore.Walls)) + 1); err != nil {
		return nil, err.Error(), ctx.Err()
	}
	req := threadpart.Request{Part: bore.Part, Names: bore.Names, Result: base + 1 + producerID(len(t.tools)),
		Walls: append(slices.Clip(bore.Walls), threadpart.Wall{Face: bore.Wall, Frame: t.frame, Plan: t.plan, Radius: t.radius,
			Length: t.length, Pitch: t.pitch, Stopped: t.stopped, External: t.external, Left: t.left, Tool: base, Floor: t.floor})}
	part, why, err := threadpart.Build(ectx, t.work, req, t.hooks())
	if part == nil || err != nil {
		return nil, why, err
	}
	out := bodyHandle(part.Body)
	if _, err := tessellateContext(ectx, out, units.Millimeters(part.MeshBound), VerifyNone); err != nil {
		return nil, "the mesh cannot be read back at its own bound", ctx.Err()
	}
	if err := t.work.Err(); err != nil { // a pass above may have taken it for a miss of its own
		return nil, err.Error(), ctx.Err()
	}
	pin := base
	if t.replan != nil {
		pin -= t.prefix // the cut makes the hole's tools anew
	}
	out.cut = &cutShape{values: ctx, room: part.Room, threads: &req,
		build: func(ctx context.Context) (*Body, error) { return t.cut(topo.WithProducer(ctx, pin)) },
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
	}
}

// floor is threadpart.Wall.Floor. Where the cut is planned anew its coil may have fewer of the ends, so the floor is the
// lesser for all of them and for the ones it surely has.
func (t directThread) floor(ctx context.Context, sagitta float64) (coilshell.CutFloor, error) {
	of := func(ends []threadplan.End) (coilshell.CutFloor, error) {
		coil, err := recordThreadCoil(ctx, t.d, t.frame, t.plan, t.pitch, t.left, true, ends)
		if err != nil {
			return coilshell.CutFloor{}, err
		}
		return coil.CutFloor(ctx, coilshell.CutStock{External: t.external, Radius: t.radius, Length: t.length, Sagitta: sagitta})
	}
	floor, err := of(t.ends)
	if err != nil || t.replan == nil {
		return floor, err
	}
	bare, err := of(t.bare)
	const below = 1 - 0x1p-40 // the plan's floats differ in their last bits
	floor.Area, floor.Reach = min(floor.Area, bare.Area)*below, min(floor.Reach, bare.Reach)*below
	return floor, err
}

// cut is the same part as combineTools cuts it out of target, with the identities it gives, as a body the document does not
// hold. It mints no identity of the document (agent-docs/steps-design.md I6): its own levels and curves are numbered aside.
func (t directThread) cut(ctx context.Context) (*Body, error) {
	out, err := t.target.operandIn(ctx) // a target with threads of its own is cut first
	if err != nil {
		return nil, err
	}
	ctx = topo.WithTransientIDs(ctx, documentNode(t.d))
	toolCtx, capture := privateConstructionContext(ctx)
	if t.replan != nil {
		if t, err = t.replan(toolCtx, out); err != nil {
			return nil, err
		}
	}
	coil, err := buildThreadCoil(toolCtx, t.d, t.frame, t.plan, t.pitch, t.left, true, t.ends)
	if err != nil {
		return nil, err
	}
	fine, err := withThreadCut(ctx, t.plan.Chord(t.pitch), coil)
	if err != nil {
		return nil, err
	}
	ref := t.d.producerAt(ctx) + capture.producerSpan(ctx, t.d)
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

// directHoleThread builds a straight hole through a plain prism, or through one with direct threads, with its own thread and
// without a Boolean that meshes (agent-docs/thread-surface-design.md §4). h is the plan of spec on shape, a shape of b, and
// bore holds its tools, whose producers capture has counted. It returns no body where the hole must be cut with its thread.
func directHoleThread(ctx context.Context, d *Document, b, shape *Body, spec holeSpec, h holePlan, bore []*Body,
	capture *operationHistoryCapture, work *proofbound.WorkBudget) (*Body, error) {
	threads := ownThreads(shape)
	if !spec.tapsThrough() || len(bore) != 1 || h.in.Margin != 0 || !d.n.DefersBuild(ctx) ||
		threads == nil && !threadpart.Plain(ownNode(shape)) {
		return nil, nil //nolint:nilnil // the caller cuts the thread
	}
	t, err := h.direct(work, spec, bore, shape)
	if err != nil {
		return nil, ctx.Err() // the caller cuts the thread
	}
	ctx = proofbound.WithWork(ctx, work)
	// The coil takes the producer after the bore's, the bored part the next one, and the threaded part the last.
	t.d, t.target, t.prefix, t.work = d, b, capture.producerSpan(ctx, d), work
	env := envOf(documentNode(d), d.producerAt(ctx)+t.prefix+1)
	private := topo.WithTransientIDs(ctx, documentNode(d))           // no part made here is one of the document's
	onMesh := func(r threadpart.Request) (*threadpart.Bore, error) { // as a Boolean on the mesh of r names its faces
		wall, _, _, err := boreWall(work, bore[0], h.tap.frame, false)
		if wall == nil || err != nil {
			return nil, err
		}
		return r.Bore(private, work, env, h.tap.frame, t.radius, wall.n.Origins)
	}
	if threads != nil {
		if t.bare, err = tapEnds(work, h.tap, t.radius, bore, nil); err != nil {
			return nil, ctx.Err() // the caller cuts the thread
		}
		t.bore, err = onMesh(*threads)
		t.replan = func(ctx context.Context, cut *Body) (directThread, error) {
			polled := proofbound.NewWorkBudget(ctx)
			h, err := planHole(ctx, cut, spec)
			if err != nil {
				return t, err
			}
			if err := h.planTap(spec); err != nil {
				return t, err
			}
			tools, err := buildHoleTools(ctx, d, h.plan)
			if err != nil {
				return t, err
			}
			next, err := h.direct(polled, spec, tools, cut)
			next.d, next.target = d, b
			return next, err
		}
	} else {
		trial, _ := topo.WithTrialChecks(private) // the threaded part does not rest on a mesh of the bored one
		bored, exact, err := exactCut(trial, b, bore[0], env.Ref)
		if err == nil && work.Err() != nil { // it may have been taken for a miss
			err = work.Err()
		}
		switch {
		case err != nil:
			return nil, ctx.Err() // the caller's own cut reports it
		case !exact:
			t.bore, err = onMesh(threadpart.Request{Part: ownNode(shape)})
		case len(bored.n.OperationWarnings) == 0 && threadpart.Plain(ownNode(bored)):
			t.b = bored
			t.face, t.length, t.radius, err = boreWall(work, bored, h.tap.frame, true)
		}
		if err != nil {
			return nil, ctx.Err() // the caller cuts the thread
		}
	}
	if err != nil {
		return nil, ctx.Err() // the caller cuts the thread
	}
	if t.bore != nil {
		t.length = t.bore.Length
	} else if t.face == nil {
		return nil, nil //nolint:nilnil // the caller cuts the thread
	}
	out, _, err := t.run(ctx)
	return out, err
}

// exactCut is booleanBody's cut of tool from b where one of its exact routes makes it. It reports false where that cut meshes
// both.
func exactCut(ctx context.Context, b, tool *Body, ref producerID) (*Body, bool, error) {
	d := documentHandle(b.n.Doc)
	ctx, err := d.evalContext(ctx)
	if err != nil {
		return nil, false, err
	}
	n, ok, err := booleandispatch.Analytic(ctx, meshbool.OpCut, envOf(documentNode(d), ref), bodyNode(b), bodyNode(tool), booleanHooks(booleanConfig{}))
	if err != nil || !ok {
		return nil, false, err
	}
	return bodyHandle(n), true, nil
}

// direct is the thread of h with the bore's tools, and with the ends that shape and they give it.
func (h holePlan) direct(work *proofbound.WorkBudget, spec holeSpec, tools []*Body, shape *Body) (directThread, error) {
	radius := h.in.Diameter / 2
	ends, err := tapEnds(work, h.tap, radius, tools, shape)
	return directThread{kind: OperationHole, tools: tools, frame: h.tap.frame, plan: h.tap.plan, pitch: h.tap.pitch,
		stopped: spec.thread.lengthSet, left: h.tap.leftHand, radius: radius, ends: ends}, err
}

// tapsThrough reports whether s is a straight tapped hole through the body, without a head.
func (s holeSpec) tapsThrough() bool {
	_, through := s.depth.(ThroughHole)
	return through && s.thread != nil && s.head == nil
}

// ownThreads is what the own mesh of b was built from where b keeps two shapes, or nil.
func ownThreads(b *Body) *threadpart.Request {
	if b == nil || b.cut == nil {
		return nil
	}
	return b.cut.threads
}

// boreWall is the round wall of part whose axis passes nearest to the origin of frame, with its length and radius: a tapped
// bore's where opened is true, and its tool's otherwise. How far off it stands is part of the thread's bound (threadpart,
// Slip). It is nil where part has no such wall. Its only error is one of work.
func boreWall(work *proofbound.WorkBudget, part *Body, frame r3.Frame, opened bool) (wall *Face, length, radius float64, err error) {
	faces, err := topobuild.FacesWithin(work, ownNode(part))
	if err != nil {
		return nil, 0, 0, err
	}
	near := math.Inf(1)
	for _, n := range faces {
		if err := work.Step(); err != nil {
			return nil, 0, 0, err
		}
		f := faceHandle(n)
		cyl, ok := f.Surface().(Cylinder)
		if !ok {
			continue
		}
		v := frame.Origin().Sub(cyl.Origin)
		off := v.Cross(cyl.Axis).Len() / cyl.Axis.Len()
		if !(off < near) {
			continue
		}
		if err := work.SpendWork(topobuild.UsesOf(n)); err != nil {
			return nil, 0, 0, err
		}
		if _, l, external, r, err := threadFrame(f, cyl); err == nil && external != opened {
			wall, length, radius, near = f, l, r, off
		}
	}
	return wall, length, radius, nil
}
