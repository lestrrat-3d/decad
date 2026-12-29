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
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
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
	blind                   []provenance.Ref // the floor's origins where the hole is blind (threadpart.Wall)
	head                    *threadpart.Head // the counterbore the bore starts at the floor of, or nil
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
		private := topo.WithTransientIDs(ctx, documentNode(d)) // the stand-in is none of the document's bodies
		bore, err = threadpart.Tube(private, t.work, envOf(documentNode(d), base), bodyNode(t.b), faceNode(t.face))
		if err != nil {
			return nil, err.Error(), ctx.Err()
		}
	}
	if bore == nil {
		private := topo.WithTransientIDs(ectx, documentNode(d)) // the rebuild draws from the attempt's budget
		bore, err = threadpart.Moved(private, t.work, envOf(documentNode(d), base), bodyNode(t.b), faceNode(t.face))
		if err != nil {
			return nil, err.Error(), ctx.Err()
		}
	}
	if bore == nil {
		bore = &threadpart.Bore{Part: bodyNode(t.b), Wall: faceNode(t.face)}
	}
	if err := t.work.Reserve(uint64(len(bore.Walls)) + 1); err != nil {
		return nil, err.Error(), ctx.Err()
	}
	req := threadpart.Request{Part: bore.Part, Names: bore.Names, Result: base + 1 + producerID(len(t.tools)),
		Walls: append(slices.Clip(bore.Walls), threadpart.Wall{Face: bore.Wall, Frame: t.frame, Plan: t.plan, Radius: t.radius,
			Length: t.length, Pitch: t.pitch, Stopped: t.stopped, External: t.external, Left: t.left, Blind: t.blind, Head: t.head, Tool: base,
			Floor: t.floor})}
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
	out.cut = &cutShape{values: ctx, room: part.Room, slanted: true, threads: &req,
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
			m, _, err := tessellateBooleanOperand(ctx, operandHandle(b), chord)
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
	_, through := spec.depth.(ThroughHole)
	if !spec.tapsDirect() || h.in.Margin != 0 || !d.n.DefersBuild(ctx) ||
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
	if c := h.plan.Counterbore; c != nil {
		of := threadpart.Request{Part: ownNode(shape)}
		if threads != nil {
			of = *threads
		}
		wall, _, _, err := boreWall(work, bore[1], h.tap.frame, false)
		if wall != nil && err == nil {
			t.head, err = of.Head(private, work, env, h.tap.frame, c.Radius, h.plan.HeadDepth, wall.n.Origins)
		}
		if t.head != nil && err == nil {
			t.head.Floor, err = toolFloor(work, bore[1], h.tap.frame)
		}
		if t.head == nil || t.head.Floor == nil || err != nil {
			return nil, ctx.Err() // the caller cuts the thread
		}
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
		if exact && err == nil && t.head != nil {
			var both bool
			if bored, both, err = exactCut(trial, bored, bore[1], env.Ref+1); err == nil && !both {
				return nil, ctx.Err() // the names of a mesh cut out of an exact part are the cut's to give
			}
		}
		if err == nil && work.Err() != nil { // it may have been taken for a miss
			err = work.Err()
		}
		switch {
		case err != nil:
			return nil, ctx.Err() // the caller's own cut reports it
		case !exact:
			t.bore, err = onMesh(threadpart.Request{Part: ownNode(shape)})
		case (!through || t.head != nil) && len(bored.n.OperationWarnings) == 0:
			// Recorded as the prism's own section with one more circle, and a floor (§3, "A blind hole"), under the names
			// the exact Boolean gives.
			if t.bore, err = onMesh(threadpart.Request{Part: ownNode(shape)}); t.bore != nil && err == nil {
				var wall, floor []provenance.Ref
				if wall, floor, err = exactNames(work, t.bore, bored, h); floor == nil {
					t.bore = nil
				} else if t.head != nil {
					t.head.Wall, t.head.Floor = wall, floor
				} else {
					t.blind = floor
				}
			}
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
	if t.bore != nil && !through {
		t.length, t.stopped = h.plan.Bore.Length-h.plan.HeadDepth, true
		if t.blind == nil { // as a Boolean on the mesh names the floor
			t.blind, err = toolFloor(work, bore[0], h.tap.frame)
		}
		if t.blind == nil || err != nil {
			return nil, ctx.Err() // the caller cuts the thread
		}
	} else if t.bore != nil {
		t.length = t.bore.Length - h.plan.HeadDepth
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

// exactNames gives each face of bore's part, a prism with the hole through it, the origins of the face of bored on the same
// surface, and returns the origins of the faces left over: the floor of the blind hole h, or its counterbore's wall and
// floor. bored is the hole as exact Booleans record it. Where several faces lie on one surface, as two walls on one plane do,
// the corners tell them apart. It returns no floor where the faces do not match one for one. Its only error is one of work.
func exactNames(work *proofbound.WorkBudget, bore *threadpart.Bore, bored *Body, h holePlan) (wall, floor []provenance.Ref, err error) {
	var lists [2][]*topo.Face
	for i, of := range [2]*topo.Body{bore.Part, ownNode(bored)} {
		if lists[i], err = topobuild.FacesWithin(work, of); err != nil {
			return nil, nil, err
		}
	}
	mine, theirs, extra := lists[0], lists[1], 1
	if h.plan.Counterbore != nil {
		extra = 2
	}
	if len(theirs) != len(mine)+extra {
		return nil, nil, nil
	}
	if err := work.Reserve(uint64(2 * len(theirs))); err != nil {
		return nil, nil, err
	}
	const near = 1e-9
	same := func(a, b surfacegeom.Surface) bool {
		switch a := a.(type) {
		case surfacegeom.Plane:
			b, ok := b.(surfacegeom.Plane)
			n := a.Frame.N()
			return ok && math.Abs(n.Dot(b.Frame.N())) > 1-near && math.Abs(b.Frame.Origin().Sub(a.Frame.Origin()).Dot(n)) < near
		case surfacegeom.Cylinder:
			b, ok := b.(surfacegeom.Cylinder)
			return ok && math.Abs(a.Radius.Base()-b.Radius.Base()) < near && a.Axis.Cross(b.Axis).Len() < near &&
				b.Origin.Sub(a.Origin).Cross(a.Axis).Len() < near
		}
		return false
	}
	names, used := make([][]provenance.Ref, len(mine)), make([]bool, len(theirs))
	for i, f := range mine {
		if err := work.SpendWork(uint64(len(theirs))); err != nil {
			return nil, nil, err
		}
		var on []int // the faces on f's surface, then those of them with its corners
		for k, g := range theirs {
			if same(f.Surface, g.Surface) {
				on = append(on, k)
			}
		}
		if len(on) > 1 {
			for _, k := range on {
				if err := work.SpendWork((1 + topobuild.UsesOf(f)) * (1 + topobuild.UsesOf(theirs[k]))); err != nil {
					return nil, nil, err
				}
			}
			on = slices.DeleteFunc(on, func(k int) bool { return !sameCorners(f, theirs[k], near) })
		}
		if len(on) != 1 || used[on[0]] || len(theirs[on[0]].Origins) == 0 {
			return nil, nil, nil
		}
		names[i], used[on[0]] = theirs[on[0]].Origins, true
	}
	// The plate has no face between its ends, so the flat one at the floor's level is the floor, and circles of the hole bound
	// it. The recess's wall runs from there to the mouth on the recess's cylinder.
	axis, mouth := h.tap.frame.V(), h.tap.frame.Origin()
	level, inner := h.plan.Bore.Length-h.plan.HeadDepth, h.in.Diameter/2
	outer := inner
	if c := h.plan.Counterbore; c != nil {
		level, outer = 0, c.Radius
	}
	place := func(v r3.Vec) (r, z float64) { // about the axis, from the mouth of the bore
		z = v.Sub(mouth).Dot(axis)
		return v.Sub(mouth).Sub(axis.Scale(z)).Len(), z
	}
	for k, g := range theirs {
		if used[k] {
			continue
		}
		if err := work.SpendWork(topobuild.UsesOf(g)); err != nil {
			return nil, nil, err
		}
		ok := false
		switch f := g.Surface.(type) {
		case surfacegeom.Plane:
			_, z := place(f.Frame.Origin())
			ok, floor = math.Abs(f.Frame.N().Dot(axis)) > 1-near && math.Abs(z-level) < near, g.Origins
		case surfacegeom.Cylinder:
			r, _ := place(f.Origin)
			ok, wall = f.Axis.Cross(axis).Len() < near && r < near && math.Abs(f.Radius.Base()-outer) < near, g.Origins
		}
		for _, c := range corners(g) {
			r, z := place(c)
			ok = ok && (math.Abs(r-outer) < near || math.Abs(r-inner) < near) && (math.Abs(z-level) < near || math.Abs(z+h.plan.HeadDepth) < near)
		}
		if !ok {
			return nil, nil, nil
		}
	}
	if len(floor) == 0 || (h.plan.Counterbore != nil) != (len(wall) > 0) {
		return nil, nil, nil
	}
	bore.Names = names
	return wall, floor, nil
}

// corners lists where the edge uses of f start.
func corners(f *topo.Face) []r3.Vec {
	var out []r3.Vec
	for _, l := range f.Loops {
		for _, c := range l.CoEdges {
			if v := topobuild.CoEdgeStart(c); v != nil {
				out = append(out, v.Position)
			}
		}
	}
	return out
}

// sameCorners reports whether a and b have as many corners, each within near of one of the other's.
func sameCorners(a, b *topo.Face, near float64) bool {
	p, q := corners(a), corners(b)
	within := func(p, q []r3.Vec) bool {
		return !slices.ContainsFunc(p, func(v r3.Vec) bool {
			return !slices.ContainsFunc(q, func(w r3.Vec) bool { return v.Sub(w).Len() < near })
		})
	}
	return len(p) == len(q) && within(p, q) && within(q, p)
}

// tapsDirect reports whether s is a straight tapped hole, through the body or blind, or one through it with a counterbore.
func (s holeSpec) tapsDirect() bool {
	_, through := s.depth.(ThroughHole)
	_, bored := s.head.(Counterbore)
	return s.thread != nil && (s.head == nil || through && bored)
}

// toolFloor is the origins of the flat face of a bore's tool that lies farthest along the V axis of frame: the floor a
// blind hole leaves. Its only error is one of work.
func toolFloor(work *proofbound.WorkBudget, tool *Body, frame r3.Frame) ([]provenance.Ref, error) {
	faces, err := topobuild.FacesWithin(work, ownNode(tool))
	if err != nil {
		return nil, err
	}
	var floor []provenance.Ref
	far := math.Inf(-1)
	for _, n := range faces {
		if err := work.Step(); err != nil {
			return nil, err
		}
		p, ok := faceHandle(n).Surface().(Plane)
		if at := p.Frame.Origin().Sub(frame.Origin()).Dot(frame.V()); ok && at > far {
			floor, far = n.Origins, at
		}
	}
	return floor, nil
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
