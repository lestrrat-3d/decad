package decad

import (
	"context"
	"fmt"
	"math"
	"slices"
	"sync/atomic"

	"github.com/lestrrat-3d/decad/internal/apartrecord"
	"github.com/lestrrat-3d/decad/internal/booleandispatch"
	"github.com/lestrrat-3d/decad/internal/boredshaft"
	"github.com/lestrrat-3d/decad/internal/boxball"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/cavityrecord"
	"github.com/lestrrat-3d/decad/internal/cutshape"
	"github.com/lestrrat-3d/decad/internal/draftrecord"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolvebore"
	"github.com/lestrrat-3d/decad/internal/revolveinset"
	"github.com/lestrrat-3d/decad/internal/runchamfer"
	"github.com/lestrrat-3d/decad/internal/threadpart"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/verifyrun"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// This file adapts a body with two shapes (agent-docs/thread-surface-design.md §2) to the handles and the operations.
// Each function here needs the private Body.cut or Body.cutOf, or maps a node to its handle. What reads plain data is in
// internal/cutshape.

// cutShape is the second shape of a body whose own node holds a mesh built directly, and never changes. The cut is
// today's Boolean result, held by a private handle whose cutOf names the body and whose node names it as Owner. The
// first operation that reads it builds it, and it is complete when it is published.
type cutShape struct {
	cell cutshape.Cell[Body]
	// build makes the cut. It runs with the values of the call that made the body, and ends with the call that needs it.
	build  func(context.Context) (*Body, error)
	values context.Context //nolint:containedctx // that call's values
	// floor is a floor under the area bound the cut states, and area keeps its answer.
	floor func(context.Context) (float64, error)
	area  atomic.Pointer[float64]
	// room is how far the corners of the own mesh may still move with its check sure to pass.
	room float64
	// finer reports that the mesh route of a later Boolean reads this shape, because it is finer than the record's mesh.
	finer bool
	// meet reports that a later Intersect reads this shape, while a later Cut or Union meshes the record.
	meet bool
	// refusedChord is the bits of cutShape.unread.
	refusedChord atomic.Uint64
	// booleans reports that every later Boolean reads this shape.
	booleans bool
	// blendOnMesh prefers this shape for a blend that picks the same edges on both shapes.
	blendOnMesh bool
	// selects names the queries on the body that this shape answers (booleandispatch.Hooks.Selects).
	selects booleandispatch.Selects
	// blendFirst puts every Fillet and Chamfer on this shape first, as a blind pocket's is (askPocketBlend).
	blendFirst bool
	// notches names the tool of each side notch the body holds (heldNotches). Where the body holds one, a chamfer whose
	// exact band rounds an inside corner into a cone is taken on this shape (askMitre).
	notches []provenance.Producer
	// slanted says that the cut is sure to have a facet that squares to no axis, as a thread's flanks have.
	slanted bool
	// turned marks the second shape of a Cut that only a turned tool's exact route answers, and that of each Boolean,
	// blend and placement made from one. Whatever puts the body under a pose reads this shape (Body.posed).
	turned bool
	// missed says, of a turned Cut's own pair, that every exact route misses it without the turned tool and asks nothing
	// of its mesh. The mesh Boolean then looks for none again.
	missed bool
	// threads is what the own mesh was built from, or nil for an image. A further thread builds it anew with one more wall.
	threads *threadpart.Request
	// ballRim marks the second shape of a ball pocket's blended rim. The record's point reader meshes the ball, so
	// LocatePoint reads this shape for a point the record leaves open.
	ballRim bool
	// exact marks a body whose own shape is exact faces with no mesh of its own (bore_direct.go). A reader that needs
	// a mesh, a check or a placement of such a body builds the cut and reads that.
	exact bool
	// strict marks a body whose own shape only some readers know (internal/apartrecord). They read it, and it has a mesh
	// and a placement of its own. Every other operation reads the cut, and where that is refused passes the refusal on.
	strict bool
	// ready builds the cut of either for a reader with no context, with the values of the call that made the body.
	ready func() (*Body, error)
	// parts are the round prisms such a body was made from: its shaft or thickest bar first, and
	// then each bore's tool or further bar in the order they came.
	parts []*topo.Body
	// drilled is the producer the cut of a bored pipe was reserved under. It is set only for such a body
	// (agent-docs/bored-shaft-design.md §8, "A coarser mesh"), and coarse keeps the last mesh Tessellate built at its own
	// tolerance.
	drilled producerID
	coarse  atomic.Pointer[coarseShape]
	// direct reports that the built cut of such a body is the mesh of its exact faces, or the image of one under exactly
	// the placement the body's record holds.
	direct atomic.Bool
	// asked reports that a Verify of the body returned a report and left this shape unbuilt or unchecked. Whoever builds it then runs its checks (shapeOf).
	asked atomic.Bool
	// refused is the Boolean's own refusal of the cut of such a body, nil until a reader has met it. check answers it
	// among the body's held checks, so that no reader and no verification takes the body for a checked one.
	refused atomic.Pointer[error]
	check   *topo.HeldCheck
}

// call is the context that the parts of s put off run under for a caller with ctx.
func (s *cutShape) call(ctx context.Context) context.Context {
	return withoutMeshRun(topo.WithAssumedChecks(proofbound.WithWork(cutshape.WithValuesOf(ctx, s.values), nil)))
}

// operand is the shape an operation reads: the cut of a body that keeps one, and b itself otherwise. It never builds:
// the operation's readOperands call has built the cut.
func (b *Body) operand() *Body {
	if o := b.builtCut(); o != nil {
		return o
	}
	if b.cut != nil && b.cut.ready != nil {
		// No reader of a mesh knows the own shape of this body, so one that built nothing reads the cut all the same.
		if o, err := b.cut.ready(); err == nil {
			return o
		}
	}
	return b
}

// operandIn is operand after building the cut under ctx. It returns only a context error. Where the cut is
// refused, operations read b's own shape. A body whose own shape is exact faces has no mesh to read instead: it
// returns the refusal, which names the cut.
func (b *Body) operandIn(ctx context.Context) (*Body, error) {
	if b == nil || b.cut == nil && b.spare == nil {
		return b, nil
	}
	if b.cut == nil {
		return b.spareIn(ctx)
	}
	if b.spare != nil { // a body of exact faces with the recipe of the ordinary mesh; where that is refused its own mesh stands in
		if o, err := b.spareIn(ctx); err != nil || o != b {
			return o, err
		}
	}
	o, err := b.shapeOf(ctx, b.cut)
	if err == nil && o == b {
		if refusal := b.cut.refused.Load(); refusal != nil {
			return b, *refusal
		}
	}
	return o, err
}

// shapeOf is the shape s of b, built under ctx at most once, or b itself where its build is refused. It returns only a
// context error.
func (b *Body) shapeOf(ctx context.Context, s *cutShape) (*Body, error) {
	out, err := s.cell.Get(ctx, func(ctx context.Context) (*Body, error) {
		o, err := s.build(s.call(ctx))
		if err != nil && s.turned && ctx.Err() == nil {
			o, err = b.facetsInstead(s.call(ctx), err)
		}
		if err != nil {
			if ctxErr := ctx.Err(); ctxErr != nil {
				return nil, ctxErr
			}
			if s.exact || s.strict {
				s.refused.Store(&err)
			}
			return b, nil
		}
		if o.n.Origin != b.n.Origin {
			panic("decad: the cut has another identity than its body")
		}
		o.n.Owner, o.cutOf = b, b
		o.n.SharpWall = o.n.SharpWall || b.n.SharpWall
		o.n.SharpOuter = o.n.SharpOuter || b.n.SharpOuter
		return o, nil
	})
	if err != nil || out == b || !s.asked.Load() {
		return out, err
	}
	// A Verify left this shape unbuilt, so its checks run here, before the reader that needed it.
	_ = topo.SettleHeldChecks(topo.WithVerifying(ctx), ownNode(out)) // the check keeps its refusal
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	return out, nil
}

// readOperands builds the shapes that an operation reads, under its own ctx, and returns only a context error. In a run on
// meshes it puts the private handle of the mesh in place of a body with a recipe (mesh_retry.go), and the operation reads
// that handle from there on. An operation calls it after the gates that need no geometry, so that they refuse a request
// ahead of a canceled build, and before it first reads operand or bodyNode of one of bodies. One of those gates is that
// each body is live. An operation that asks that later calls readLiveOperand.
func readOperands(ctx context.Context, bodies ...**Body) error {
	for _, b := range bodies {
		o, err := (*b).operandIn(ctx)
		if err != nil {
			return err
		}
		if (*b).inRunOnMeshes(o) {
			*b = o
		}
	}
	return nil
}

// readOperandList is readOperands for a list. It puts a new list in place of one that it changes.
func readOperandList(ctx context.Context, bodies *[]*Body) error {
	list := *bodies
	for i, b := range list {
		o, err := b.operandIn(ctx)
		if err != nil {
			return err
		}
		if !b.inRunOnMeshes(o) {
			continue
		}
		if &list[0] == &(*bodies)[0] {
			list = slices.Clone(list)
		}
		list[i] = o
	}
	*bodies = list
	return nil
}

// inRunOnMeshes reports that o, the shape an operation reads of b, is the mesh of a body with a recipe.
func (b *Body) inRunOnMeshes(o *Body) bool { return o != b && b.isBuiltMesh(o) }

// readLiveOperand is readOperands for an operation that has not asked yet whether b is live. A body with one shape gets no
// new gate here, so the operation refuses it in its own order.
func readLiveOperand(ctx context.Context, b **Body) error {
	if *b != nil && (*b).cut != nil {
		if err := documentHandle((*b).n.Doc).requireLive(*b); err != nil {
			return err
		}
	}
	return readOperands(ctx, b)
}

// builtCut is the cut of b where an operation has built it and it was not refused, and nil otherwise.
func (b *Body) builtCut() *Body {
	if b == nil || b.cut == nil {
		return nil
	}
	if o := b.cut.cell.Load(); o != b {
		return o
	}
	return nil
}

// passedCut is builtCut where the cut has also passed its checks. It builds nothing, and outside a verification it runs
// no check.
func (b *Body) passedCut(ctx context.Context) *Body {
	o := b.builtCut()
	if o == nil || ctx == nil || ctx.Err() != nil {
		return nil
	}
	if ok, err := topo.HeldChecksPassed(ctx, ownNode(o)); !ok || err != nil {
		return nil
	}
	return o
}

// proven is the shape a reader that rests on passed checks reads: b's own, or the cut where only that one has passed.
func (b *Body) proven(ctx context.Context) *Body {
	if b == nil || b.cut == nil || ctx == nil {
		return b
	}
	// No such reader knows the exact faces, and a carved box and ball states wider or fewer readings to one than its
	// cut does. The cut's own unrun checks still withhold its proofs.
	if b.cut.exact || b.boxCarved() {
		o, err := b.operandIn(ctx)
		if err != nil {
			_ = b.cut.check.Run(ctx) // it keeps the refusal for the reader
			return b
		}
		return o
	}
	if ok, err := topo.HeldChecksPassed(ctx, ownNode(b)); ok && err == nil {
		return b
	}
	if o := b.passedCut(ctx); o != nil {
		return o
	}
	return b
}

// recordedSource is the shape of source that n, a shape of its operation's result, was made from: the own mesh for the
// own mesh of an image that keeps two shapes, and otherwise the cut where source has one. The mesh of a body with a recipe,
// and a body that a run on meshes made, came from the mesh of source where that has one. It builds nothing, since the
// operation built the shape it read.
func recordedSource(n *topo.Body, source *Body) *topo.Body {
	b := bodyHandle(n)
	if b.fromMeshes || b.isMesh(n) {
		if o := source.meshFor(b); o != nil {
			return ownNode(o)
		}
	}
	if b.cut == nil || n != bodyIdentityNode(b) {
		if o := source.builtCut(); o != nil {
			return ownNode(o)
		}
	}
	return ownNode(source)
}

// heldLumps lists the lumps of b's own shape and of its cut where that is built.
func heldLumps(b *Body) []*topo.Lump {
	out := ownNode(b).ReadLumps()
	if o := b.builtCut(); o != nil {
		out = append(slices.Clip(out), ownNode(o).ReadLumps()...)
	}
	return out
}

func provenNode(ctx context.Context, b *Body) *topo.Body { return ownNode(b.proven(ctx)) }

// finalRefusal is what a reader of b's own mesh passes on once a check of that mesh gave refusal. It is the refusal of
// the cut where Verify found that failing too, refusal itself where the cut is refused, and nil otherwise.
func (b *Body) finalRefusal(ctx context.Context, refusal error) error {
	switch o := b.cut.cell.Load(); o {
	case nil:
		return nil
	case b:
		return refusal
	default:
		_, err := topo.HeldChecksPassed(ctx, ownNode(o))
		return err
	}
}

// turned reports that b is, or that operations read it as, the record of a Cut that only a turned tool's exact route
// answers, or was made from one. No record mesher charges a placement, so no such record goes under a pose
// (agent-docs/prism-boolean-design.md §3.1 "A tool turned about its sweep").
func (b *Body) turned() bool {
	_, s := b.turnedShape()
	return s != nil
}

// turnedShape is the marked second shape of b or of its built cut, with the body that holds it, or nil.
func (b *Body) turnedShape() (*Body, *cutShape) {
	for ; b != nil; b = b.builtCut() {
		for _, s := range []*cutShape{b.spare, b.cut} {
			if s != nil && s.turned {
				return b, s
			}
		}
	}
	return nil, nil
}

// facetsInstead is the mesh of the record of b, a turned body, where the mesh Boolean refuses with cause. The record is
// placed exactly, so that mesh states a proven bound, and it charges each later placement. Where the record gives no mesh
// either, or is not placed exactly, cause is returned.
func (b *Body) facetsInstead(ctx context.Context, cause error) (*Body, error) {
	if !booleandispatch.MovedExactly(ownNode(b).ReadPayload().Transform()) {
		return nil, cause
	}
	o, err := b.ownFacets(ctx, b.n.Origin.Producer)
	if err != nil {
		return nil, cause
	}
	return o, nil
}

// turnedMesh is the mesh Boolean's result of a turned body, or its record's own mesh where that Boolean refuses
// (facetsInstead), and b itself for any other body. A turned body with neither mesh is refused: its record is never
// handed to a reader that poses it.
func (b *Body) turnedMesh(ctx context.Context) (*Body, error) {
	for holder, s := b.turnedShape(); s != nil; holder, s = b.turnedShape() {
		o, err := holder.shapeOf(ctx, s)
		if err != nil {
			return nil, err
		}
		if o == holder {
			return nil, fmt.Errorf(`%w: the cut by a turned tool has no mesh to read under a placement`, ErrUnsupported)
		}
		b = o
	}
	return b, nil
}

// posed is the shape of b that may stand under the placement at: b itself where b is not turned or at is exactly
// orthonormal, and its mesh otherwise. Everything that places a body for good reads it. A reader that takes a pose per
// query, or places a body many times, reads turnedMesh.
func (b *Body) posed(ctx context.Context, at r3.Transform) (*Body, error) {
	if !b.turned() || booleandispatch.MovedExactly(at) {
		return b, nil
	}
	return b.turnedMesh(ctx)
}

// movingNode is the node of b that the motion engine places, once verifiedOperands has built it.
func movingNode(b *Body) *topo.Body {
	for holder, s := b.turnedShape(); s != nil; holder, s = b.turnedShape() {
		o := s.cell.Load()
		if o == nil || o == holder {
			break
		}
		b = o
	}
	return bodyNode(b)
}

// image is b's image under one placement or scaling, which place builds from the shape it is given. area is the factor
// the map multiplies areas by, and far the size of the fixed point's coordinates. The result keeps two shapes where b
// does: the image of b's own mesh now, and the image of its cut when an operation first reads it. It takes the cut's
// image alone where the own mesh has no room left for the map's rounding, or inside a build whose counters end with it.
func (b *Body) image(ctx context.Context, d *Document, area, far float64, place func(context.Context, *Body) (*Body, error)) (*Body, error) {
	if b.cut == nil {
		shape, err := b.operandIn(ctx)
		if err != nil {
			return nil, err
		}
		ref := d.producerAt(ctx)
		out, err := place(ctx, shape)
		if err == nil && shape == b && b.spare != nil && (!b.turned() || !isFaceted(out)) {
			b.keepMeshImage(ctx, out, ref, place)
		}
		return out, err
	}
	if d.n.DefersBuild(ctx) {
		out, err := b.ownImage(ctx, d, area, far, place)
		if out != nil || err != nil {
			return out, err
		}
	}
	if err := askMeshes(ctx, b); err != nil {
		return nil, err
	}
	o, err := b.operandIn(ctx)
	if err != nil {
		return nil, err
	}
	if o != b && o.turned() {
		return o.image(ctx, d, area, far, place) // its own mesh goes with it
	}
	return place(ctx, o)
}

// ownImage is image for the two shapes, or nil where the own mesh's image cannot be proven. It returns only a context
// error.
func (b *Body) ownImage(ctx context.Context, d *Document, area, far float64, place func(context.Context, *Body) (*Body, error)) (*Body, error) {
	next := d.producerAt(ctx)
	out, err := place(ctx, b)
	if err != nil {
		return nil, ctx.Err()
	}
	p := ownNode(out).ReadPayload()
	fp, ok := p.(facetedPayload)
	if !ok && !out.sewnRecord() {
		return nil, ctx.Err()
	} else if fp.MeshBound > 0 {
		if _, err := tessellateContext(ctx, out, units.Millimeters(fp.MeshBound), VerifyNone); err != nil {
			return nil, ctx.Err() // it could not be read back at its own bound
		}
	}
	for _, x := range []*Body{b, out} {
		far = max(far, x.n.Bounds.Min.Len(), x.n.Bounds.Max.Len())
	}
	room := cutshape.ImageRoom(b.cut.room, area, far)
	if !(room > 0) {
		return nil, ctx.Err()
	}
	out.cut = &cutShape{values: ctx, room: room, slanted: b.cut.slanted, turned: b.cut.turned,
		build: func(ctx context.Context) (*Body, error) {
			ctx = topo.WithProducer(ctx, next)
			o, err := b.operandIn(ctx)
			if err != nil {
				return nil, err
			}
			var placed *Body
			if o.turned() {
				placed, err = o.image(ctx, d, area, far, place) // its own mesh goes with it
			} else {
				placed, err = place(ctx, o)
			}
			if err != nil {
				return nil, err
			}
			topo.InheritHeldChecks(ctx, ownNode(placed), []*topo.Body{ownNode(o)})
			return placed, nil
		},
		floor: func(ctx context.Context) (float64, error) {
			x, err := b.cut.floor(ctx)
			return cutshape.ImageFloor(x, area), err
		}}
	out.cut.asked.Store(b.cut.asked.Load()) // the image of a verified body is read as a verified one
	out.strictCut(ctx)
	return out, nil
}

// exactMesh is the mesh of a body whose own shape is exact faces: the mesh of its cut, built here where no operation
// has built it, with its facets on the body's own faces where the two shapes' faces match.
func (b *Body) exactMesh(ctx context.Context, tol units.Value, verify Verification) (*Mesh, error) {
	o, err := b.operandIn(ctx)
	if err != nil {
		return nil, err
	}
	if mesh, err := b.cutMesh(ctx, o, tol, verify); err == nil || ctx.Err() != nil {
		return mesh, err
	}
	return ownMesh(ctx, o, tol, verify)
}

// exactEdges maps the edges of b, the cut of a body whose own shape is exact faces, to that body's edges. It is nil for
// every other body.
func (b *Body) exactEdges() map[*topo.Edge]*topo.Edge {
	if b.cutOf == nil || b.cutOf.cut == nil || !b.cutOf.cut.exact {
		return nil
	}
	return boredshaft.PairEdges(ownNode(b), ownNode(b.cutOf))
}

// whole is the public body a handle stands for.
func (b *Body) whole() *Body {
	if b != nil && b.cutOf != nil {
		return b.cutOf
	}
	return b
}

// shapeHandle returns the handle that holds n: the private one for the cut of a body.
func shapeHandle(n *topo.Body) *Body {
	b := bodyHandle(n)
	if b != nil && n != bodyIdentityNode(b) {
		if m := b.meshOf(n); m != nil {
			return m
		}
		if b.cut != nil {
			return b.cut.cell.Load()
		}
		if b.spare != nil {
			return b.spare.cell.Load()
		}
	}
	return b
}

// ownNode reads the shape a handle itself holds.
func ownNode(b *Body) *topo.Body {
	if b != nil {
		b.completePrismPlacement()
	}
	return shapeNode(b).RequireGeometry()
}

// operandNodes maps a live snapshot to the shapes an operation reads. It returns only a context error.
func operandNodes(ctx context.Context, live []*topo.Body) ([]*topo.Body, error) {
	out := make([]*topo.Body, len(live))
	for i, n := range live {
		o, err := bodyHandle(n).operandIn(ctx)
		if err != nil {
			return nil, err
		}
		out[i] = ownNode(o)
	}
	return out, nil
}

// verifiedOperands is operandNodes for the verifications that read every body as cut: VerifyMotion, VerifyLinkage and
// VerifyJointBox. It also runs the checks of each own mesh, which later queries and exports read.
func verifiedOperands(ctx context.Context, live []*topo.Body) ([]*topo.Body, error) {
	for _, n := range live {
		if b := bodyHandle(n); b.cut != nil {
			_ = topo.SettleHeldChecks(topo.WithVerifying(ctx), ownNode(b)) // the check keeps its refusal
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
	}
	out, err := operandNodes(ctx, live)
	if err != nil {
		return nil, err
	}
	// The motion engine reads no record of a cavity cut or of an exact run chamfer, so it takes the mesh of the pair. It
	// places a body under each pose, so it takes the mesh of a turned one too.
	for i, n := range live {
		b := bodyHandle(n)
		if b.turned() {
			if _, err := b.turnedMesh(ctx); err != nil {
				return nil, err
			}
			out[i] = movingNode(b)
			continue
		}
		_, cavity := n.ReadPayload().(cavityrecord.Payload)
		_, chamfer := n.ReadPayload().(runchamfer.Payload)
		if !cavity && !chamfer || b.spare == nil {
			continue
		}
		o, err := b.shapeOf(ctx, b.spare)
		if err != nil {
			return nil, err
		}
		out[i] = ownNode(o)
	}
	return out, nil
}

// operandFace is the face of the cut that f, a face of a body with two shapes, names. Any other face is itself. It builds
// the cut under ctx and returns only a context error.
func operandFace(ctx context.Context, f *Face) (*Face, error) {
	if f != nil && f.n.Body != nil {
		b := bodyHandle(f.n.Body)
		o, err := b.operandIn(ctx)
		if err != nil {
			return nil, err
		}
		if b.inRunOnMeshes(o) {
			return faceOn(o, f), nil
		}
	}
	return builtCutFace(f), nil
}

// builtCutFace is operandFace where the cut is already built, and f itself otherwise.
func builtCutFace(f *Face) *Face {
	if f == nil || f.n.Body == nil {
		return f
	}
	b := bodyHandle(f.n.Body)
	o := b.builtCut()
	if o == nil || f.n.Body != bodyIdentityNode(b) {
		return f
	}
	return faceOn(o, f)
}

// faceOn is the face of o, another shape of f's body, that f names, or f where the faces of the two do not match.
func faceOn(o *Body, f *Face) *Face {
	if to, ok := cutshape.Pair(ownNode(bodyHandle(f.n.Body)), ownNode(o)); ok {
		return faceHandle(to[&f.n])
	}
	return f
}

// cutMesh answers a query about b from the mesh of o, the cut, with its facets on b's own faces.
func (b *Body) cutMesh(ctx context.Context, o *Body, tol units.Value, verify Verification) (*Mesh, error) {
	mesh, err := ownMesh(ctx, o, tol, verify)
	if err != nil {
		return nil, err
	}
	return b.onOwnFaces(o, mesh)
}

// pipesOrdinary is the ordinary mesh Boolean of b, a record of several bent bars, for a reader that the record's own
// meshes do not serve. Such a record has no check for Verify to run, so the ordinary result's checks run here. Where that
// result is refused or one of its checks is, b itself comes back. An error is the context's own.
func (b *Body) pipesOrdinary(ctx context.Context) (*Body, error) {
	if b.cut == nil {
		return b, nil
	}
	o, err := b.operandIn(ctx)
	if err != nil || o == b {
		return b, err
	}
	if err := topo.SettleHeldChecks(topo.WithVerifying(ctx), ownNode(o)); err != nil {
		return b, ctx.Err()
	}
	return o, nil
}

// pipesMesh is the mesh of b, a record of several bent bars, where refusal is its own mesh's refusal of a chord too fine
// for its audits. The ordinary mesh answers, or states the floor that readers retry at (MeshBoundError).
func (b *Body) pipesMesh(ctx context.Context, tol units.Value, verify Verification, refusal error) (*Mesh, error) {
	o, err := b.operandIn(ctx)
	if err != nil {
		return nil, err
	}
	if o == b {
		return nil, refusal
	}
	// The floor does not depend on the checks, so it comes first, whether or not a reader has run them.
	mesh, err := tessellateContext(ctx, o, tol, VerifyNone)
	if err == nil && verify != VerifyNone {
		if o, err = b.pipesOrdinary(ctx); err == nil && o == b {
			err = refusal
		}
		if err == nil {
			mesh, err = tessellateContext(ctx, o, tol, verify)
		}
	}
	if err != nil {
		return nil, err
	}
	return b.onOwnFaces(o, mesh)
}

// chordNode is the node that a contact or sweep reads of b at chord. It is the ordinary mesh of a record of several bent
// bars where the record has no mesh at chord, or chord is zero: that mesh needs none. It is b's proven node otherwise.
func chordNode(ctx context.Context, b *Body, chord units.Value) (*topo.Body, error) {
	o := b.proven(ctx)
	if o != b || b.cut == nil || !b.severalPipes() {
		return ownNode(o), nil
	}
	if at := chord.Base(); at > 0 && at > b.cut.unread() {
		_, err := tessellateContext(ctx, b, chord, VerifyAll)
		if err == nil || ctx.Err() != nil {
			return ownNode(b), ctx.Err()
		}
		b.cut.refusedChord.Store(math.Float64bits(at))
	}
	o, err := b.pipesOrdinary(ctx)
	if err != nil {
		return nil, err
	}
	return ownNode(o), nil
}

// unread is the chord that chordNode last found the record to have no mesh at, and zero before.
func (s *cutShape) unread() float64 { return math.Float64frombits(s.refusedChord.Load()) }

// meshShape is the mesh Boolean result every mesh of b is read from. ok is false where b is meshed itself. A cavity
// record answers exact readings only, so its meshes and their bounds are the Boolean's, built at the first that asks.
func (b *Body) meshShape(ctx context.Context) (*Body, bool, error) {
	if b.spare == nil {
		return b, false, nil
	}
	if _, cavity := ownNode(b).ReadPayload().(cavityrecord.Payload); !cavity {
		return b, false, nil
	}
	o, err := b.shapeOf(ctx, b.spare)
	if err != nil {
		return b, false, err
	}
	return o, o != b, nil
}

// onOwnFaces is mesh, a mesh of the cut o, with its facets on b's own faces.
func (b *Body) onOwnFaces(o *Body, mesh *Mesh) (*Mesh, error) {
	return b.withFaces(mesh, func() (map[*topo.Face]*topo.Face, bool) { return cutshape.Pair(ownNode(o), ownNode(b)) })
}

// withFaces is mesh, of a shape b holds, with each facet's face replaced by the face of b that pair maps it to. It is in
// root because the Body caches the result.
func (b *Body) withFaces(mesh *Mesh, pair func() (map[*topo.Face]*topo.Face, bool)) (*Mesh, error) {
	// The same mesh of o maps to the same mesh of b, so a reader that keeps data on it finds that again.
	if kept := b.onFaces.Load(); kept != nil && kept[0] == mesh {
		return kept[1], nil
	}
	own, ok := pair()
	if !ok {
		return nil, fmt.Errorf(`%w: the faces of this body and of its cut do not match`, ErrUnsupported)
	}
	out := bornMesh(&Mesh{n: mesh.n})
	out.n.ReplayFaceBounds = nil // these and the planar record name the faces of the cut
	out.n.SetPlanarRecord(nil)
	out.n.Source = make([]*topo.Face, len(mesh.n.Source))
	for i, f := range mesh.n.Source {
		out.n.Source[i] = own[f]
	}
	if mesh.n.FaceBound != nil {
		out.n.FaceBound = make(map[*topo.Face]float64, len(mesh.n.FaceBound))
		for f, bound := range mesh.n.FaceBound {
			out.n.FaceBound[own[f]] = max(bound, out.n.FaceBound[own[f]]) // several faces may map to one
		}
	}
	b.onFaces.Store(&[2]*Mesh{mesh, out})
	return out, nil
}

// sameSolids maps each pair of the bodies in read, taken by the shapes they are read by, to its volume where their records
// are one solid's.
func sameSolids(read map[*topo.Body]*topo.Body) map[[2]*topo.Body]measurement.Measurement {
	same := map[[2]*topo.Body]measurement.Measurement{}
	for a, readA := range read {
		p, ok := a.ReadPayload().(boredshaft.Holes)
		if !ok {
			continue
		}
		for b, readB := range read {
			if q, ok := b.ReadPayload().(boredshaft.Holes); ok && a != b && p.Same(q) {
				same[[2]*topo.Body{readA, readB}] = a.Volume
			}
		}
	}
	return same
}

// meshRead reports that b's own shape is the record of a Cut into solids that are apart, whose meshes, pairs and surveys
// are read from its cut (agent-docs/prism-boolean-design.md Part L §4).
func (b *Body) meshRead() bool {
	p, ok := ownNode(b).ReadPayload().(apartrecord.Payload)
	return ok && p.MeshRead && b.cut != nil
}

// floored reports that b's own shape is the record of a bore from a flat floor.
func (b *Body) floored() bool {
	_, ok := ownNode(b).ReadPayload().(revolveinset.Floored)
	return ok
}

// flooredMesh is the mesh of b's kept mesh Boolean with each facet on the face of b that has its face's names. It is in
// root because it reads b's second shape, which the Body holds.
func (b *Body) flooredMesh(ctx context.Context, tol units.Value, verify Verification) (*Mesh, error) {
	o, err := b.operandIn(ctx)
	if err != nil {
		return nil, err
	}
	if o == b {
		return nil, fmt.Errorf(`%w: the mesh Boolean of this bore is refused`, ErrUnsupported)
	}
	mesh, err := ownMesh(ctx, o, tol, verify)
	if err != nil {
		return nil, err
	}
	return b.withFaces(mesh, func() (map[*topo.Face]*topo.Face, bool) {
		return cutshape.ByNames(ownNode(o), ownNode(b))
	})
}

// surveyedOnCut reports that b is a bore from a flat floor asked for a survey or a clearance. No survey or clearance
// reader takes that record, and reading its own shape first would double the work before the cut answers.
func (b *Body) surveyedOnCut(cfg verifyConfig) bool {
	return b.floored() && (cfg.Wall != nil || cfg.Pull != nil || cfg.ConcaveRadius || cfg.Clearances)
}

// verifyCut is the second shape Verify may read. A drilled draft, a post on a
// bored Revolve, a turned solid with a cavity and a grid edge blend keep ordinary recipes for unresolved clearance questions.
func (b *Body) verifyCut() *cutShape {
	if b.cut != nil || b.spare == nil {
		return b.cut
	}
	switch p := ownNode(b).ReadPayload().(type) {
	case draftrecord.Payload, runchamfer.Payload: // no survey reads either record
		return b.spare
	case revolvebore.Payload:
		// The wall and clearance surveys do not read a post on a bored Revolve, a bore off the axis or a blind pocket.
		if p.Boss != nil || p.Candidate.Through != nil || p.Candidate.Pocket != nil {
			return b.spare
		}
	case cavityrecord.Payload: // no survey reads a turned solid with a cavity
		return b.spare
	case breprecord.Payload:
		if p.GridEdgeBlend {
			return b.spare
		}
	}
	return nil
}

// bitePaired reports that n is a ball less an octant and that the box of another live body meets its box.
func bitePaired(n *topo.Body, live []*topo.Body) bool {
	bite, ok := n.ReadPayload().(boxball.Payload)
	return ok && bite.Bite() && slices.ContainsFunc(live, func(o *topo.Body) bool {
		return o != n && bite.Meets(o.Bounds.Min, o.Bounds.Max, o.Bounds.Bound.Base())
	})
}

// verifyLive verifies the live bodies, and reads a body as cut where its own shape leaves a question open.
func (d *Document) verifyLive(ctx context.Context, live []*topo.Body, cfg verifyConfig) (*verifyrun.Report, error) {
	// A body whose own shape is exact faces without a mesh is checked as cut from the start. So is one whose meshes are
	// read from its cut, whose checks the later readings of those meshes wait for, and a ball less an octant beside a
	// body its box meets: a pair read on the record's own faces is many times slower than on the cut.
	// Any other carved box and ball is read on its own faces. Alone, it leaves the cut unbuilt, and whoever builds it
	// runs its checks. Beside another body the cut's checks are settled here: the readers of that cut wait for them, and
	// so do the pairs of a box less a ball and of a common part (pairShape).
	read := map[*topo.Body]*topo.Body{}
	var unbuilt []*cutShape // marked once this Verify has a report: a failed or canceled one leaves the document as it was
	for i, n := range live {
		b := bodyHandle(n)
		if b.spare != nil && n == bodyIdentityNode(b) && cutshape.CrowdedPocket(n, live) {
			o, err := b.shapeOf(ctx, b.spare)
			if err != nil {
				return nil, err
			}
			if o != b {
				if len(read) == 0 {
					live = slices.Clone(live)
				}
				read[n], live[i] = ownNode(o), ownNode(o)
			}
			continue
		}
		if b.spare != nil && n == bodyIdentityNode(b) && (meshReadCavity(b) || b.exactRunChamfer()) {
			unbuilt = append(unbuilt, b.spare) // a reader of this record's mesh states what the mesh's own checks prove
		}
		if b.cut == nil || n != bodyIdentityNode(b) || !b.cut.exact && !b.boxCarved() && !b.meshRead() &&
			!b.surveyedOnCut(cfg) {
			continue
		}
		// One body alone has no pair to read on the cut of a carved box and ball, so that cut is not built for its report.
		if len(live) == 1 && b.boxCarved() && b.builtCut() == nil {
			unbuilt = append(unbuilt, b.cut)
			continue
		}
		o, err := b.operandIn(ctx)
		if ctxErr := ctx.Err(); ctxErr != nil {
			return nil, ctxErr
		}
		if err != nil {
			continue // its held check states the refusal
		}
		if !b.cut.exact && b.boxCarved() && !bitePaired(n, live) && topo.SettleHeldChecks(ctx, ownNode(o)) == nil {
			continue
		}
		if len(read) == 0 {
			live = slices.Clone(live)
		}
		read[n], live[i] = ownNode(o), ownNode(o)
	}
	if len(read) != 0 {
		pairs := slices.Clone(cfg.SkippedPairs)
		for i, p := range pairs {
			if o := read[p.A]; o != nil {
				pairs[i].A = o
			}
			if o := read[p.B]; o != nil {
				pairs[i].B = o
			}
		}
		cfg.SkippedPairs = pairs
		cfg.Same = sameSolids(read)
	}
	found, err := cutshape.Shapes{
		Run: func(ctx context.Context, nodes []*topo.Body, cfg verifyConfig) (*verifyrun.Report, error) {
			return verifyrun.Run(ctx, verifyHooks(ctx, d), nodes, cfg)
		},
		Surveys: func(n *topo.Body) bool {
			if p, ok := n.ReadPayload().(boxball.Payload); ok && p.Carved() { // no survey reads a carved box and ball
				return true
			}
			switch n.ReadPayload().(type) {
			case cavityrecord.Payload, runchamfer.Payload:
				return true
			}
			p, ok := ownNode(bodyHandle(n)).ReadPayload().(revolvebore.Payload)
			return ok && (p.Boss != nil || p.Candidate.Through != nil || p.Candidate.Pocket != nil)
		},
		Whole: func(n *topo.Body) *topo.Body { return bodyIdentityNode(bodyHandle(n)) },
		Kept: func(n *topo.Body) bool {
			b := bodyHandle(n)
			cut := b.verifyCut()
			return cut != nil && !cut.exact && n == bodyIdentityNode(b)
		},
		Cut: func(ctx context.Context, n *topo.Body) (*topo.Body, error) {
			b := bodyHandle(n)
			cut := b.verifyCut()
			var o *Body
			var err error
			if b.cut == nil {
				o, err = b.shapeOf(ctx, cut)
			} else {
				o, err = b.operandIn(ctx)
			}
			if cut.strict && err != nil && ctx.Err() == nil {
				return nil, nil //nolint:nilnil // there is no second shape to read
			}
			if err != nil || o == b {
				return nil, err
			}
			return ownNode(o), nil
		},
		MissesArea: func(ctx context.Context, n *topo.Body, cfg verifyConfig) (bool, error) {
			cut := bodyHandle(n).verifyCut()
			if cut.floor == nil {
				return false, nil
			}
			floor, err := cut.areaFloor(ctx)
			return err == nil && cutshape.MissesArea(floor, cfg.Rel, n), err
		},
		Slanted: func(n *topo.Body) bool { return bodyHandle(n).verifyCut().slanted },
	}.Verify(ctx, live, cfg)
	if err != nil {
		return nil, err
	}
	for _, s := range unbuilt {
		s.asked.Store(true)
	}
	return found, nil
}

// areaFloor is a floor under the area bound of the cut, or zero where none is proven. It returns only a context error.
func (s *cutShape) areaFloor(ctx context.Context) (float64, error) {
	if x := s.area.Load(); x != nil {
		return *x, nil
	}
	x, err := s.floor(s.call(ctx))
	if err != nil {
		if ctxErr := ctx.Err(); ctxErr != nil {
			return 0, ctxErr
		}
		x = 0
	}
	s.area.Store(&x)
	return x, nil
}
