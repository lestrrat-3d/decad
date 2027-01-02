package decad

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/boredshaft"
	"github.com/lestrrat-3d/decad/internal/conedprism"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// movedBores is the image or the copy of b under motion where b is a bored shaft, crossing bars or a bored pipe: the
// result keeps exact faces, proven again in their new place (agent-docs/bored-shaft-design.md,
// "Copies and placements"). Its second shape is
// built as that of a fresh cut is, from the moved faces, and is place applied to b's where that declines and under no
// motion. ok is false where
// b is no such body, the motion is outside what the record carries or the document cannot put a build off.
func movedBores(ctx context.Context, d *Document, b *Body, motion r3.Transform,
	place func(context.Context, *Body) (*Body, error)) (*Body, bool, error) {
	if b.cut == nil || !b.cut.exact || !d.n.DefersBuild(ctx) || onMeshes(ctx) {
		return nil, false, nil
	}
	ref := d.producerAt(ctx)
	ectx, err := d.evalContext(ctx)
	if err != nil {
		return nil, false, err
	}
	var node *topo.Body
	var ok bool
	if p, coned := ownNode(b).ReadPayload().(conedprism.Payload); coned {
		node, ok = conedprism.Moved(ectx, envOf(documentNode(d), ref), p, motion)
	} else {
		node, ok = boredshaft.Rebuild(ectx, envOf(documentNode(d), ref), ownNode(b).ReadPayload(), motion)
	}
	if !ok {
		return nil, false, ctx.Err()
	}
	out, err := bodyResult(node, nil)
	if err != nil {
		return nil, false, err
	}
	out.n.UnionSources = ownNode(b).UnionSources
	carryCorners(out, b, motion)
	out.cut = &cutShape{values: ctx, exact: true, parts: b.cut.parts, drilled: ref,
		build: func(ctx context.Context) (*Body, error) {
			// A motion takes the image of the mesh of the source's faces, charged the move alone, where that image is
			// that of the moved record exactly. A bored pipe that holds no mesh yet builds its own here: meshing its
			// moved faces proves a tilted mesh, which costs more than meshing the pipe and moving it. The other bored
			// bodies mesh their moved faces faster than that. A plain copy takes the source's own second shape below, so
			// later operations read what they read of the source.
			still := motion == r3.Identity()
			if !still && boredshaft.ExactImage(ownNode(b).ReadPayload(), motion) {
				o := b.builtCut()
				if o == nil && boredshaft.Piped(ownNode(b).ReadPayload()) {
					own, err := b.shapeOf(ctx, b.cut)
					if err != nil {
						return nil, err
					}
					o = own
				}
				if o != nil && o != b && b.cut.direct.Load() && movesMeshBy(o, motion) {
					placed, err := placedShape(topo.WithProducer(ctx, ref), o, place)
					if err == nil || ctx.Err() != nil {
						out.cut.direct.Store(err == nil)
						return placed, err
					}
				}
			}
			if !still {
				if mesh, err := exactMesh(ctx, d, out, nil, nil, ref); err == nil || ctx.Err() != nil {
					out.cut.direct.Store(err == nil)
					return mesh, err
				}
			}
			ctx = topo.WithProducer(ctx, ref)
			o, err := b.operandIn(ctx)
			if err != nil {
				return nil, err
			}
			placed, err := placedShape(ctx, o, place)
			out.cut.direct.Store(err == nil && still && b.cut.direct.Load() && movesMeshBy(o, motion))
			return placed, err
		},
		ready: func() (*Body, error) { return out.operandIn(context.WithoutCancel(ctx)) },
		floor: func(context.Context) (float64, error) { return 0, nil }}
	out.cut.check = topo.NewHeldCheck(func(ctx context.Context) error {
		_, err := out.operandIn(ctx)
		return err
	})
	out.n.HeldChecks = append(out.n.HeldChecks, out.cut.check)
	if b.spare != nil {
		b.keepMeshImage(ctx, out, ref, place)
		// A turned mesh states the turn's rounding on its faces, and no blend reads such a face.
		if motion.Basis() != r3.Identity().Basis() || b.faces != nil {
			keepFacesMesh(ctx, d, out, ref)
		}
	}
	return out, true, nil
}

// keepFacesMesh gives out, a turned image, the recipe of the mesh of its own faces.
func keepFacesMesh(ctx context.Context, d *Document, out *Body, ref producerID) {
	out.faces = &cutShape{values: ctx, build: func(ctx context.Context) (*Body, error) {
		ctx, release := topo.WithRecipeIDs(topo.WithProducer(ctx, ref), out.n.Doc)
		defer release()
		return exactMesh(ctx, d, out, nil, nil, ref)
	}}
}

// movesMeshBy reports that placing the mesh o under its own placement followed by motion moves its corners by motion
// itself. A mesh that has been turned before takes the move as what is left of that placement after undoing its own,
// which rounds.
func movesMeshBy(o *Body, motion r3.Transform) bool {
	held, ok := ownNode(o).ReadPayload().(facetedPayload)
	if !ok {
		return false
	}
	composed, err := held.Xform.Then(motion)
	if err != nil {
		return false
	}
	delta, err := facetedrecord.PlacementDelta(held.Xform, composed)
	return err == nil && delta == motion
}

// placedShape is place applied to o, a second shape, with o's checks.
func placedShape(ctx context.Context, o *Body, place func(context.Context, *Body) (*Body, error)) (*Body, error) {
	placed, err := place(ctx, o)
	if err == nil {
		topo.InheritHeldChecks(ctx, ownNode(placed), []*topo.Body{ownNode(o)})
	}
	return placed, err
}

// DrilledBoreSource returns the exact body a drilled pipe's directly built
// mesh stands for. A mesh made by a replacement Boolean has no such record.
func (h historyProducers) DrilledBoreSource(n *topo.Body) *topo.Body {
	b, owned := n.Owner.(*Body)
	if !owned || b.cut == nil || !b.cut.exact || !b.cut.direct.Load() {
		return nil
	}
	cut := b.builtCut()
	if cut == nil || ownNode(cut) != n {
		return nil
	}
	src := ownNode(b)
	if _, drilled := src.ReadPayload().(boredshaft.Drilled); !drilled {
		return nil
	}
	return src
}
