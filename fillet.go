package decad

import (
	"cmp"
	"context"
	"errors"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/brepmodify"
	"github.com/lestrrat-3d/decad/internal/extent"
	"github.com/lestrrat-3d/decad/internal/modifyoption"
	"github.com/lestrrat-3d/decad/internal/opcommand"
	"github.com/lestrrat-3d/decad/internal/revolveinset"
	"github.com/lestrrat-3d/decad/internal/sectionaudit"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"

	"github.com/lestrrat-3d/decad/internal/offset2d"

	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/topo"

	"github.com/lestrrat-3d/units"
)

// This file is the fillet of agent-docs/modify-design.md: Fillet rounds the
// convex or concave lateral edges of a straight prism (Table R row R1). The
// reduction is §2's — a lateral edge is a CORNER of the recorded 2D section,
// and rounding it is a rewrite of that section into a tangent arc of radius r,
// fed back through evalPrism so mass properties, tessellation and the surveys
// come for free (§10, Table D). The section rewrite is decad's OWN synthesized
// geometry (§5), so decad owns its validity with exact closed-form tests — the
// §5 audit (S8 orientation, S6 self-consuming trim, S7 crossing/contact, S9
// nesting) —
// never a residual. The blend surface is a Cylinder (§6); its wall carries the
// side(i,j) role AND a second fillet(i,j) role naming the same (loop, segment)
// of the rewritten record (Table B, B1).
//
// Fillet rounds lateral edges — line/line, line/arc and arc/arc corners,
// convex and concave — with B1's roles and atomic commit (modify §13). A
// selection of complete cap loops is route L's fillet arm over the prism's
// face view (agent-docs/modify-design.md Part L RF3). Single straight cap edges take
// route E; complete loops with independent straight edges take route V
// (agent-docs/modify-design.md Part V). A revolve
// receiver takes the same corner rewrite on its meridian (revolve_blend.go,
// agent-docs/modify-design.md Part R §7), and a brep or stacked boolean result takes
// routes P and E of agent-docs/modify-design.md Part B (brep_modify.go); any other
// receiver is S3 (ErrUnsupported). A zero-twist, one-line solid Sweep reads
// its stored exact prism reduction for lateral-edge fillets. Other Sweep
// paths are S3, and its cap-edge selections are S1.
// A one-sided positive circular draft also admits its one complete far cap
// rim through the bounded meridian reduction in draft_circle.go.

// Fillet rounds selected section corners of a straight prism, its admitted
// one-line Sweep reduction, or an axial loft whose sections match in segment
// kinds with a tangent arc of radius r, returning the new body and retiring b
// (agent-docs/modify-design.md §6, core §8). A nil b is ErrDegenerate. sel is
// resolved against the live b; a query matching nothing is loud (ErrNoMatch / ErrCardinality,
// S16). r is a length magnitude, gated like every other (S15); a zero r is
// S13. One straight cap edge of a prism or one-line solid Sweep takes route E;
// other unsupported cap selections are S1 (ErrUnsupported). A rewritten
// section faces the §5 audit before anything is built.
//
// TangentChain expands the edges sel resolves to across every edge that
// continues them with proven G1 continuity before any receiver gate runs
// (agent-docs/modify-design.md Part R §5); sel's cardinality assertion applies to
// the seeds it names. A continuation that branches or that this evaluator
// cannot decide is ErrUnsupported (SX2), and so is a faceted boolean result
// (SX9), refused before expansion.
//
// Without TangentChain the named edges are rounded alone. Where the whole call refuses them as ErrUnsupported, Do
// runs it once more with TangentChain, and keeps that answer where it builds (Part R §5.1).
//
// On a revolve, Fillet rounds swept meridian junctions instead
// (agent-docs/modify-design.md Part R §7): a latitude Circle3 of a full turn or a
// junction Arc3 of a partial one, each the sweep of one corner of the
// recorded meridian. The meridian gets the same tangent arc, faces the same
// audit, and is re-gated against the axis — a new axis contact is
// ErrDegenerate, an arc centred across the axis ErrUnsupported — before the
// revolve is rebuilt over the receiver's own axis, sweep and placement. The
// blend is a Torus, or a Sphere when its centre lies on the axis. One
// quarter-turn rectangular angular-cap radial rim has a bounded faceted
// route; other cap edges and edges on the axis are SX5 (ErrUnsupported).
// An axial loft whose two hole-free sections have the same segment kinds in
// the same order also accepts line/arc corners. The second section may be the
// first turned about the axis, as for a helical gear. Each section receives
// its own tangent arc at the selected corner and the loft is rebuilt from the
// two rewritten records (agent-docs/loft-design.md §17). Unchanged free-form
// segments retain their recorded curves; a new analytic piece must be proven
// clear of each non-adjacent free-form segment.
//
// An analytic boolean result (a brep or stacked body) that reads as a prism
// along a reference axis is filleted as that prism
// (agent-docs/modify-design.md Part B route P): its lateral edges are the prism's, and
// the result is a prism. Any other selection of straight edges along one axis
// of such a body's face record takes route E (§5): a swept straight wall
// the edge ends on or runs along as a rim is first restated as the planar
// rectangle it sweeps (§5.2), both end faces of each edge take the tangent
// arc at their corner, the two faces beside it are trimmed to the arc's
// feet, and one cylindrical wall carrying a fillet(k) role is added; the
// result is a brep body whose record pairs every edge again before it is
// built. A curved edge, two selected edges sharing a vertex, an edge whose
// end face is a curved face or an earlier blend, a straight wall the route
// needs as a plane that is oblique, split or carries a displaced level, end
// faces whose arcs disagree, and a body whose faces carry a section
// displacement (SB1), outside brep-modify §4.4's lateral blend of a class-B
// crossing prism, are ErrUnsupported (Table SB).
// P8's exact front top edge uses a radius-1 quarter-cylinder cutter before
// route E's SB7 curved-third-face gate (modify-general §4.3c).
// Any other selection of such a body's edges is route L's
// (agent-docs/modify-design.md Part G §4): complete
// loops of planar faces are filleted as a pipe band at radius r
// (agent-docs/modify-design.md Part L) — a quarter cylinder along each line, a torus
// around each arc and at each reflex corner, cylinders meeting along an
// Ellipse3 at a line-line miter, and a FilletMiter3 at a regular sharp
// corner involving an arc — the walls beside each loop trimmed to its
// side level and the face holding it to its offset contour; the result is a
// brep body whose patches carry filletLoop(f,l,p). Selected straight edges
// on part of one planar loop form a partial band whose selected walls must
// all descend or all rise, as a block's root flush with a plate's side does;
// a swept common wall can be restated as that planar loop. Loops sharing an edge are SL1; complete loops
// mixed with independent straight edges take route V. A line–arc or arc–arc
// join tangent only to the record's rounding, as a sketch fillet or tangent
// constraint records it (sin²θ ≤ 2⁻⁶⁴), builds as a tangent join and its
// sliver widens the published bounds. A neighbour route L cannot trim SL2,
// and an offset miter that folds or cannot be bounded, or a join read as
// tangent that turns more, is SF1 (both ErrUnsupported).
// A prism's complete cap loops take the same arm through its face view and
// return a brep body (RF3). A single cap edge on a strictly convex straight
// prism uses a bounded faceted cutter when that edge or its terminal walls
// are oblique; the cutter and receiver commit atomically. A faceted Union of
// a rooted oblique circular boss and rectangular plate also accepts its one
// complete root junction (agent-docs/modify-design.md Part A). Any other
// receiver outside those routes, loft §17 and draft §10.4 is S3
// (ErrUnsupported).
//
// Where all of the above refuse straight edges one of which ends on a slanted
// flat face, such as an earlier chamfer, a brep body that kept no slabs and one
// straight cap edge of an exact prism take the retained edge blend on the faceted
// view (agent-docs/modify-design.md Part B §2.4). That result is a mesh-held body, not an exact record.
//
// A faceted Union of two rectangular prisms also admits one untouched outer
// vertical edge when the other prism is certified clear of the full removed
// radius band (agent-docs/modify-design.md Part R §10.1).
// An open concave junction of an exterior capsule prism and two tangent
// circular walls of a perpendicular prism admits a bounded fillet of the
// complete seam, trimmed by the original caps (modify-design Part E §4.10a).
// A loop-filleted body publishes its volume, centroid, area, box and
// through-all extent, and passes Verify; it meshes with an occupied-volume
// proof, exports to STEP, takes part in a mesh boolean, is surveyed for
// undercuts and concave radii, and is placed, mirrored and patterned like any
// brep body (agent-docs/modify-design.md Part L Table DF).
//
// The fillets built directly as a mesh (an oblique boss junction, an exterior
// collar) leave their crossing audit to [Document.Verify], which reports the
// result's validity undecided when it fails.
func Fillet(b *Body, sel EdgeSelector, r units.Value) *FilletCommand {
	c := &FilletCommand{b: b, sel: copyEdgeSelector(sel), r: r}
	if b == nil {
		c.state.Record("body", errNilBody)
	}
	return c
}

// FilletCommand rounds edges of a body. Build it with [Fillet].
type FilletCommand struct {
	state opcommand.State     // consumed flag and first recorded fault
	b     *Body               // stored as given
	sel   EdgeSelector        // copied at Fillet
	r     units.Value         // the radius, gated at Do
	chain tangentChainSetting // set by TangentChain
}

// TangentChain expands each selected seed edge across the edges that
// continue it with proven G1 continuity (agent-docs/modify-design.md Part R §5): an
// edge leaving the seed's endpoint along the exactly opposite tangent ray,
// whose two adjacent faces have the same outward normals there as the
// seed's. The expansion repeats from every edge it adds. The seed query's
// cardinality assertion applies to the seeds, before expansion. A
// continuation with more than one candidate, or one this evaluator cannot
// decide, is ErrUnsupported; the call never picks a branch or stops early.
// Calling it again is the same as calling it once.
func (c *FilletCommand) TangentChain() *FilletCommand { c.chain.set(); return c }

// Do rounds the edges and retires the body, or returns the error of the
// first gate that refuses, leaving the body live. A nil ctx is ErrDegenerate,
// and a second call returns ErrConsumed.
//
//go:noinline
func (c *FilletCommand) Do(ctx context.Context) (*Body, error) {
	var chain, last func(context.Context) (*Body, error)
	if !c.chain.on {
		chain, last = c.runChainOrRim, c.runLastView
	}
	return runCommandOr(ctx, &c.state, OperationFillet, c.run, chain, last)
}

func (c *FilletCommand) run(ctx context.Context) (*Body, error) {
	return fillet(ctx, c.b, c.sel, c.r, modifyoption.FilletConfig{TangentChain: c.chain.on})
}

// runChain is run with the selection grown along its tangent chain, refused where the chain adds no edge.
func (c *FilletCommand) runChain(ctx context.Context) (*Body, error) {
	return fillet(ctx, c.b, c.sel, c.r, modifyoption.FilletConfig{TangentChain: true, LongerChain: true})
}

// runChainOrRim is runChain, then the arc rim route. Both run only where run refuses, so the rim route changes no
// call that another route answers.
func (c *FilletCommand) runChainOrRim(ctx context.Context) (*Body, error) {
	out, err := c.runChain(ctx)
	if err == nil || !errors.Is(err, ErrUnsupported) {
		return out, err
	}
	if rim, matched, rimErr := filletArcRim(ctx, c.b, c.sel, c.r); matched || rimErr != nil {
		return rim, rimErr
	}
	if mixed, matched, mixedErr := filletMixedCorner(ctx, c.b, c.sel, c.r); matched || mixedErr != nil {
		return mixed, mixedErr
	}
	return out, err
}

// runLastView is the last view blend (agent-docs/modify-design.md Part B §2.4). It is a form of its own after
// runChainOrRim (orElse), so it runs only where run and runChainOrRim refuse on every shape, their mesh retries
// included. Where it takes no call, run's refusal stands.
func (c *FilletCommand) runLastView(ctx context.Context) (*Body, error) {
	view, matched, err := filletLastView(ctx, c.b, c.sel, c.r)
	if !matched && err == nil {
		err = ErrUnsupported
	}
	return view, err
}

// filletLastView commits the fillet the last view blend builds of the edges sel picks. matched is false, and nothing is
// committed, where it does not take the call.
func filletLastView(ctx context.Context, b *Body, sel EdgeSelector, r units.Value) (*Body, bool, error) {
	return filletBy(ctx, b, sel, r,
		func(ctx context.Context, env topo.Env, b *Body, call brepmodify.FilletCall) (blended, bool, error) {
			res, ok, err := brepmodify.LastViewFillet(ctx, env, bodyNode(b), call)
			return blended{Result: res}, ok, err
		})
}

// filletMixedCorner rounds a selection that holds a corner of two edges of one material wedge and one of the other, the
// odd edge first and then the others along the arc it leaves (agent-docs/modify-design.md Part R §8.6). It runs only
// where every other route refuses, so it changes no call that one of them answers.
func filletMixedCorner(ctx context.Context, b *Body, sel EdgeSelector, r units.Value) (*Body, bool, error) {
	return filletBy(ctx, b, sel, r,
		func(ctx context.Context, env topo.Env, b *Body, call brepmodify.FilletCall) (blended, bool, error) {
			res, ok, err := brepmodify.MixedCornerFillet(ctx, env, bodyNode(b), call)
			return blended{Result: res}, ok, err
		})
}

func filletArcRim(ctx context.Context, b *Body, sel EdgeSelector, r units.Value) (*Body, bool, error) {
	return filletBy(ctx, b, sel, r,
		func(ctx context.Context, env topo.Env, b *Body, call brepmodify.FilletCall) (blended, bool, error) {
			res, ok, err := brepmodify.ArcRimFillet(ctx, env, bodyNode(b), call)
			return blended{Body: res}, ok, err
		})
}

// filletBy commits the fillet that route builds of the edges sel picks. matched is false, and nothing is committed,
// where route does not take the call. A receiver, selector or radius that run reports is left to it.
func filletBy(ctx context.Context, b *Body, sel EdgeSelector, r units.Value,
	route func(context.Context, topo.Env, *Body, brepmodify.FilletCall) (blended, bool, error)) (*Body, bool, error) {
	q, ok := sel.(*EdgeQuery)
	if !ok || q == nil || b == nil || b.n.Doc == nil || documentHandle(b.n.Doc).requireLive(b) != nil {
		return nil, false, nil //nolint:nilerr // run reports the selector and the receiver
	}
	rmm, rDelta, err := extent.MagnitudeInBounded(r, units.Length, units.Millimeter, "the fillet radius")
	if err != nil || rDelta != 0 || rmm <= 0 {
		return nil, false, nil //nolint:nilerr // run reports the radius
	}
	matched := false
	out, err := commitBlend(ctx, OperationFillet, b, blendPick{edges: q},
		func(ctx context.Context, b *Body, on blendPick, recipe bool) (blended, error) {
			edges, err := selectBlendEdges(on.edges, b, recipe)
			if err != nil {
				return blended{}, err
			}
			env := envOf(b.n.Doc, documentHandle(b.n.Doc).producerID(ctx))
			call := brepmodify.FilletCall{Sel: fmt.Sprint(sel), Edges: edgeNodes(edges), R: rmm, Hooks: modifyHooks()}
			res, ok, err := route(ctx, env, b, call)
			if err != nil || !ok {
				return blended{}, cmp.Or(err, ErrUnsupported)
			}
			matched = true
			res.edges = edges
			return res, nil
		})
	if !matched {
		return nil, false, ctx.Err()
	}
	return out, true, err
}

// fillet is Fillet's implementation. ctx is not nil, and the errors it returns
// carry no operation tag (agent-docs/command-api-design.md §11).
func fillet(ctx context.Context, b *Body, sel EdgeSelector, r units.Value, o modifyoption.FilletConfig) (*Body, error) {
	if b == nil || b.n.Doc == nil {
		return nil, fmt.Errorf(`%w: the body belongs to no document`, ErrDegenerate)
	}
	d := documentHandle(b.n.Doc)
	// Stage 1 pre-gates (§4): a live receiver (S17), a valid magnitude (S15),
	// a non-zero one (S13), then a selector that matches (S16).
	if err := d.requireLive(b); err != nil {
		return nil, err
	}
	// Table X (agent-docs/surface-design.md §11): refused ahead of the selector gate
	// so the answer does not depend on what the selector matched.
	if err := refuseSheetOperand(b, "Fillet"); err != nil {
		return nil, err
	}
	rmm, rDelta, err := extent.MagnitudeInBounded(r, units.Length, units.Millimeter, "the fillet radius")
	if err != nil {
		return nil, err
	}
	if rmm == 0 {
		return nil, fmt.Errorf(`%w: a zero-radius fillet is the body the caller already holds`, ErrDegenerate)
	}
	// decad owns the selector vocabulary, so only the built-in query can be
	// resolved and recorded. Reject foreign implementations before invoking
	// their callback, and treat a typed nil query like an untyped nil.
	q, ok := sel.(*EdgeQuery)
	switch {
	case sel == nil:
		return nil, errNilSelector
	case !ok:
		return nil, fmt.Errorf(`%w: the fillet's edge selector is not a decad edge query (%T)`, ErrDegenerate, sel)
	case q == nil:
		return nil, errNilSelector
	}
	shape := func(ctx context.Context, b *Body, on blendPick, recipe bool) (blended, error) {
		return filletShape(ctx, b, sel, on.edges, rmm, rDelta, o, recipe)
	}
	// A rim takes a radius whose conversion to millimetres is exact.
	var corner revolveinset.CornerBlend
	if rDelta == 0 && !o.TangentChain {
		corner = func(loop sectionrecord.LoopRecord, walks []survey2d.SideWalk, ci int, off float64) (*offset2d.Blend, float64, bool) {
			// A corner that takes no blend of this size is an admission miss; the ordinary route says why.
			blend, err := offset2d.Fillet(walks, ci, rmm, sectionaudit.Tolerance)
			if err != nil {
				return nil, 0, false
			}
			charge, ok := brepmodify.CornerCharge(loop, walks, ci, blend, rmm, off)
			return blend, charge, ok
		}
	}
	if out, err := blendTurned(ctx, OperationFillet, b, q, nil, shape, "fillet", corner); out != nil || err != nil {
		return out, err
	}
	if err := askPocketBlend(ctx, b); err != nil {
		return nil, err
	}
	if !o.TangentChain {
		if err := askMatchedMeshBlend(ctx, b, q); err != nil {
			return nil, err
		}
	}
	exact := b
	if err := readOperands(ctx, &b); err != nil {
		return nil, err
	}
	blend := blendFunc(shape)
	if rDelta == 0 && !o.TangentChain {
		blend = keepingRim(blend, exact, q, rmm, true)
	}
	return commitBlend(ctx, OperationFillet, b, blendPick{edges: q}, blend)
}

// filletShape rounds the edges of the shape b that q selects, and commits nothing.
func filletShape(ctx context.Context, b *Body, sel, q EdgeSelector, rmm, rDelta float64, o modifyoption.FilletConfig, recipe bool) (blended, error) {
	edges, err := selectBlendEdges(q, b, recipe)
	if err != nil {
		return blended{}, err
	}
	// Reach stage 2 (agent-docs/modify-design.md Part R §4/§5): the seed query's
	// cardinality has been enforced above; the tangent chain expands it.
	if o.TangentChain {
		named := len(edges)
		if edges, err = expandTangentChain(ctx, b, sel, edges); err != nil {
			return blended{}, err
		}
		if o.LongerChain && len(edges) <= named {
			return blended{}, fmt.Errorf(`%w: the tangent chain adds no edge to the fillet's selection`, ErrUnsupported)
		}
	}

	env := envOf(b.n.Doc, documentHandle(b.n.Doc).producerID(ctx))
	call := brepmodify.FilletCall{
		Sel: fmt.Sprint(sel), Edges: edgeNodes(edges), R: rmm, RDelta: rDelta, Hooks: modifyHooks(),
	}
	res, err := brepmodify.Fillet(ctx, env, bodyNode(b), call)
	if err != nil {
		// A rim of a mesh result that a level of its operand split is blended whole (agent-docs/modify-design.md Part B §2.3).
		if joined, ok := brepmodify.JoinedFacetFillet(ctx, env, bodyNode(b), call); ok {
			return blended{Result: joined, edges: edges}, nil
		}
		if cut, ok, cutErr := brepmodify.PocketBlend(ctx, env, call.Hooks, bodyNode(b), call.Edges, err,
			func(ctx context.Context, env topo.Env, host *topo.Body, edges []*topo.Edge) (brepmodify.Result, error) {
				use := call
				use.Edges = edges
				return brepmodify.Fillet(ctx, env, host, use)
			}); ok || cutErr != nil {
			return blended{Result: cut, edges: edges}, cutErr
		}
		return blended{}, err
	}
	return blended{Result: res, edges: edges}, nil
}

// cornerLoop is survey2d.CornerLoop: one boundary loop resolved into its
// coalesced corner walk.
type cornerLoop = survey2d.CornerLoop

// cornerBlend is the shared fillet and chamfer section rewrite.
type cornerBlend = offset2d.Blend
