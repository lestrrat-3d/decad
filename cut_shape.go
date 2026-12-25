package decad

import (
	"context"
	"fmt"
	"slices"
	"sync/atomic"

	"github.com/lestrrat-3d/decad/internal/cutshape"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/threadpart"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/verifyrun"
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
	// threads is what the own mesh was built from, or nil for an image. A further thread builds it anew with one more wall.
	threads *threadpart.Request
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
	return b
}

// operandIn is operand after building the cut under ctx. It returns only a context error. Where the cut is
// refused, operations read b's own shape.
func (b *Body) operandIn(ctx context.Context) (*Body, error) {
	if b == nil || b.cut == nil && b.spare == nil {
		return b, nil
	}
	if b.cut == nil {
		return b.spareIn(ctx)
	}
	return b.shapeOf(ctx, b.cut)
}

// shapeOf is the shape s of b, built under ctx at most once, or b itself where its build is refused. It returns only a
// context error.
func (b *Body) shapeOf(ctx context.Context, s *cutShape) (*Body, error) {
	return s.cell.Get(ctx, func(ctx context.Context) (*Body, error) {
		o, err := s.build(s.call(ctx))
		if err != nil {
			if ctxErr := ctx.Err(); ctxErr != nil {
				return nil, ctxErr
			}
			return b, nil
		}
		if o.n.Origin != b.n.Origin {
			panic("decad: the cut has another identity than its body")
		}
		o.n.Owner, o.cutOf = b, b
		return o, nil
	})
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
func (b *Body) inRunOnMeshes(o *Body) bool { return o != b && b.cut == nil }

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
	if b.fromMeshes || b.spare != nil && n != bodyIdentityNode(b) {
		if o := source.builtMesh(); o != nil {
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
		if err == nil && shape == b && b.spare != nil {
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
	o, err := b.operandIn(ctx)
	if err != nil {
		return nil, err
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
	if !ok && !out.turnedHoles() && !out.joinedPipe() {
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
	out.cut = &cutShape{values: ctx, room: room,
		build: func(ctx context.Context) (*Body, error) {
			ctx = topo.WithProducer(ctx, next)
			o, err := b.operandIn(ctx)
			if err != nil {
				return nil, err
			}
			placed, err := place(ctx, o)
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
	return out, nil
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
	return operandNodes(ctx, live)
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
	own, ok := cutshape.Pair(ownNode(o), ownNode(b))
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
			out.n.FaceBound[own[f]] = bound
		}
	}
	return out, nil
}

// verifyLive verifies the live bodies, and reads a body as cut where its own shape leaves a question open.
func (d *Document) verifyLive(ctx context.Context, live []*topo.Body, cfg verifyConfig) (*verifyrun.Report, error) {
	return cutshape.Shapes{
		Run: func(ctx context.Context, nodes []*topo.Body, cfg verifyConfig) (*verifyrun.Report, error) {
			return verifyrun.Run(ctx, verifyHooks(ctx, d), nodes, cfg)
		},
		Kept: func(n *topo.Body) bool { b := bodyHandle(n); return b.cut != nil && n == bodyIdentityNode(b) },
		Cut: func(ctx context.Context, n *topo.Body) (*topo.Body, error) {
			b := bodyHandle(n)
			o, err := b.operandIn(ctx)
			if err != nil || o == b {
				return nil, err
			}
			return ownNode(o), nil
		},
		MissesArea: func(ctx context.Context, n *topo.Body, cfg verifyConfig) (bool, error) {
			floor, err := bodyHandle(n).cut.areaFloor(ctx)
			return err == nil && cutshape.MissesArea(floor, cfg.Rel, n), err
		},
	}.Verify(ctx, live, cfg)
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
