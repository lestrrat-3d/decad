package decad

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/exactscale"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/heldmass"
	"github.com/lestrrat-3d/decad/internal/opcommand"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// ScaledAt returns the command that scales b uniformly about anchor. Where b is
// an undisplaced solid Revolve, or solid prism or BRep with a curve, and every
// number of its image is exact, Do returns that image as a record of the same
// kind: its faces are analytic. Booleans of a scaled Revolve or placed body read
// the mesh of the image. Otherwise
// Do returns the positive uniform image of an authenticated point-loft
// Split slab, line/circular solid prism, solid stack, solid BRep with
// no blend face, solid Revolve (complete or partial), audited faceted Boolean result,
// or other faceted solid about anchor, then retires b. A nil context or a nil b
// is ErrDegenerate. For a faceted result, Verify runs the crossing audit of the
// scaled held mesh.
// Source roles and certified boundary and occupied-volume bounds follow the
// image. A prism, a stack, a BRep and a Revolve keep the Plane, Cylinder, Cone,
// Sphere or Torus of each face, scaled with the body. A faceted result keeps its
// plane faces and its retained surfaces of these kinds. Any other curved face,
// and one whose mesh is too coarse to bound a normal, reads Faceted. A cone face
// that reaches its axis keeps its surface; NormalAt states only the bound 2
// where that face has a normal, and refuses its apex. A refused or canceled call leaves the document unchanged.
func ScaledAt(b *Body, anchor r3.Vec, factor units.Value) *ScaledAtCommand {
	c := &ScaledAtCommand{b: b, anchor: anchor, factor: factor}
	if b == nil {
		c.state.Record("body", errNilBody)
	}
	return c
}

// ScaledAtCommand scales a body uniformly about a point. Build it with
// [ScaledAt].
type ScaledAtCommand struct {
	state  opcommand.State // consumed flag and first recorded fault
	b      *Body           // stored as given
	anchor r3.Vec          // the fixed point, gated at Do
	factor units.Value     // the factor, gated at Do
}

// Do scales the body and retires it, or returns the error of the first gate
// that refuses. A nil ctx is ErrDegenerate, and a second call returns
// ErrConsumed.
//
//go:noinline
func (c *ScaledAtCommand) Do(ctx context.Context) (*Body, error) {
	return runCommand(ctx, &c.state, OperationScaledAt, c.run)
}

func (c *ScaledAtCommand) run(ctx context.Context) (*Body, error) {
	return scaledAt(ctx, c.b, c.anchor, c.factor)
}

// scaledAt is ScaledAt's implementation. ctx is not nil, and the errors it
// returns carry no operation tag (agent-docs/command-api-design.md §11).
func scaledAt(ctx context.Context, b *Body, anchor r3.Vec, factor units.Value) (*Body, error) {
	if b == nil || b.n.Doc == nil {
		return nil, fmt.Errorf("%w: the body belongs to no document", ErrDegenerate)
	}
	d := documentHandle(b.n.Doc)
	if err := d.requireLive(b); err != nil {
		return nil, err
	}
	ctx, err := d.evalContext(ctx)
	if err != nil {
		return nil, err
	}
	if factor.Kind() != units.Dimensionless {
		return nil, fmt.Errorf("%w: the scale factor must be dimensionless", ErrUnitKind)
	}
	s := factor.Base()
	if proofbound.IsNonFinite(s) || !proofbound.FiniteVec(anchor) {
		return nil, fmt.Errorf("%w: scale factor and anchor must be finite", ErrNotFinite)
	}
	if s <= 0 {
		return nil, fmt.Errorf("%w: the scale factor must be positive", ErrDegenerate)
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	ref := d.producerAt(ctx)
	far := max(1, s) * (anchor.Len() + b.n.Bounds.Max.Len() + b.n.Bounds.Min.Len())
	scaled, err := b.image(ctx, d, s*s, far, func(ctx context.Context, shape *Body) (*Body, error) {
		// A moved body with a recipe of another route stays a mesh, so that each command reads of it what it did.
		ownRecipe := exactscale.KeepsMesh(ownNode(shape)) && b.spare != nil && !b.spare.booleans
		if shape == b && b.cut == nil && !ownRecipe {
			exact, ok, err := exactImage(ctx, d, ref, shape, anchor, s)
			// Where b holds a kept mesh already, b.image replaces this recipe with the image of that mesh
			// (keepMeshImage), so a second scale scales the held facets and tessellates nothing again.
			if ok && exactscale.KeepsMesh(ownNode(shape)) {
				keepScaleMesh(ctx, exact, d, ref, shape, anchor, s, far)
			}
			if ok || err != nil {
				return exact, err
			}
		}
		if shape.spare != nil && shape.spare.booleans {
			// An image that cannot stay exact scales the kept mesh, as the Booleans read it.
			mesh, err := shape.shapeOf(ctx, shape.spare)
			if err != nil {
				return nil, err
			}
			shape = mesh
		}
		return facetedScaleImage(ctx, d, ref, shape, anchor, s, far)
	})
	if err != nil {
		return nil, err
	}
	if _, faceted := ownNode(scaled).ReadPayload().(facetedPayload); faceted && scaled.spare != nil && scaled.spare.booleans {
		scaled.spare = nil // it is the mesh already
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	if err := d.commitOperationIn(ctx, nil, OperationScaledAt,
		[]OperationInput{{Body: b, Role: operationRoleSource, Use: InputConsumed}}, scaled, b); err != nil {
		return nil, err
	}
	return scaled, nil
}

// keepScaleMesh gives exact, an exact image of shape, the recipe of its mesh image.
func keepScaleMesh(ctx context.Context, exact *Body, d *Document, ref producerID, shape *Body, anchor r3.Vec, s, far float64) {
	exact.spare = &cutShape{values: ctx, booleans: true, build: func(ctx context.Context) (*Body, error) {
		ctx, release := topo.WithRecipeIDs(topo.WithProducer(ctx, ref), documentNode(d))
		defer release()
		return facetedScaleImage(ctx, d, ref, shape, anchor, s, far)
	}}
}

// facetedScaleImage is shape scaled about anchor as a mesh.
func facetedScaleImage(ctx context.Context, d *Document, ref producerID, shape *Body, anchor r3.Vec, s, far float64) (*Body, error) {
	image := func(ctx context.Context, fp facetedPayload) (*Body, error) {
		next, err := facetedrecord.ScaleImage(ctx, ownNode(shape), fp, anchor, s)
		if err != nil {
			return nil, err
		}
		scaled, err := bodyResult(facetedrecord.Build(ctx, envOf(documentNode(d), ref), next))
		if err != nil {
			return nil, err
		}
		return scaled, heldmass.ScaledFrom(ownNode(scaled), ownNode(shape), anchor, s)
	}
	fp, ok := ownNode(shape).ReadPayload().(facetedPayload)
	if !ok {
		var err error
		switch source := ownNode(shape).ReadPayload().(type) {
		case prismPayload:
			fp, err = prismScaleSource(ctx, shape, source, s)
		case revolvePayload:
			// A refusal of the finer mesh leaves the coarse one to try.
			scaled, fineErr := fineRevolveImage(ctx, shape, source, s, far, image)
			if ctxErr := ctx.Err(); ctxErr != nil {
				return nil, ctxErr
			}
			if fineErr == nil {
				return scaled, nil
			}
			fp, err = revolveScaleSource(ctx, shape, source, s)
		case stackedPrismPayload:
			fp, err = stackedScaleSource(ctx, shape, source)
		case brepPayload:
			fp, err = brepScaleSource(ctx, shape, source)
		default:
			return nil, fmt.Errorf("%w: this body has no certified similarity source", ErrUnsupported)
		}
		if err != nil {
			return nil, err
		}
	}
	return image(ctx, fp)
}
