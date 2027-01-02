package decad

import (
	"cmp"
	"context"
	"errors"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/brepmodify"
	"github.com/lestrrat-3d/decad/internal/extent"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/opcommand"
	"github.com/lestrrat-3d/decad/internal/revolveinset"
	"github.com/lestrrat-3d/decad/internal/sectionaudit"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/topo"

	"github.com/lestrrat-3d/units"
)

// Chamfer turns selected sharp edges into flat bevels. A setback is how far
// the bevel starts from the original edge; a cap is an end face, while a
// lateral edge runs along the side. The code picks a construction route for
// the body's shape, checks the result, then replaces the old body in its document.

// This file is the chamfer of agent-docs/modify-design.md §7: Chamfer bevels the
// convex or concave lateral edges of a straight prism (Table R, R1). It is the
// fillet's sibling under the §2 reduction — a lateral edge is a CORNER of the
// recorded 2D section, and bevelling it is a rewrite of that section, fed back
// through evalPrism so mass properties, tessellation and the surveys come for
// free (§10, Table D). Chamfer's ONE new piece of geometry is the corner
// rewrite: the corner is cut off by a straight CHORD between the two setback
// feet (a LineSeg), never a tangent arc, so the bevel wall is a PLANE (§7). It
// then shares everything downstream with the fillet — the §5 audit
// (offset2d.AuditRewriteBudget, S8/S6/S7/S9), the profile rewrite (rewriteProfile), evalPrism,
// and the blend-role machinery (topobuild.AddBlendRoles) — via the common cornerBlend.
//
// The setback d is measured along the adjacent boundary curve, d from the
// corner along EACH walk; Asymmetric instead sets back d along the
// walk whose wall is the edge's reference face and its other distance along
// the other walk (agent-docs/modify-design.md Part R §6). There is NO S5 gate: a
// chord exists between any two distinct feet, so the fillet's no-blend-centre
// refusal has no chamfer case (Table B, B1). A revolve receiver takes the same chord on its meridian
// (revolve_blend.go, agent-docs/modify-design.md Part R §7), and a brep or stacked
// boolean result takes routes P and E of agent-docs/modify-design.md Part B and route
// L of agent-docs/modify-design.md Part G (brep_modify.go); any other non-prism
// receiver is S3 (ErrUnsupported), except a one-span straight solid Sweep's
// selected lateral edges or one straight cap edge, the bounded tapered
// full-circle far-rim case in agent-docs/modify-design.md Part D §10.5, and the
// source-authenticated perpendicular cylindrical bore mouth in
// agent-docs/modify-design.md Part X.
//
// Chamfer also takes agent-docs/modify-design.md Part R §8.3's second receiver class,
// which the fillet does not: a selection covering every geometric edge of one
// or more COMPLETE prism cap loops builds a cap-loop chamfer through
// capblend.go instead of this file's corner rewrite, at an equal setback or,
// under Asymmetric, at the two setbacks each cap's reference face
// picks (§8.3.1). A single straight cap edge takes route E through the
// prism's face view or the bounded cutter when its terminal walls are
// oblique. On a straight prism whose section is one convex polygon of lines,
// an Asymmetric chamfer of cap edges short of a whole loop, and a later
// Chamfer of that result's remaining cap edges, take
// agent-docs/modify-design.md Part R §8.3.3: every bevel is rebuilt from the
// prism, so calls with different setbacks give one body whenever both orders
// build. This holds when each call selects at least two cap edges, or one cap
// edge that route E and the bounded cutter refuse; a single-edge result those
// routes build carries no record. Other partial cap selections outside
// §8.3.2 and §8.3.3, and mixed cap/lateral selections, are SX4
// (ErrUnsupported).

// Chamfer bevels the selected lateral edges of a straight prism with a straight
// chord set back a distance d along each adjacent wall, returning the new body
// and retiring b (agent-docs/modify-design.md §7, core §8). A nil b is ErrDegenerate.
// sel is resolved against the live b; a query matching nothing is loud (ErrNoMatch /
// ErrCardinality, S16). d is a length magnitude, gated like every other (S15); a
// zero d is S13. The rewritten section faces the §5 audit before anything is
// built, so no unproven body is ever made and an over-large setback is refused
// (S6), never clipped.
//
// On a revolve, Chamfer bevels swept meridian junctions instead
// (agent-docs/modify-design.md Part R §7): the meridian corner gets the same chord,
// faces the same audit and the revolve's axis gates, and the revolve is rebuilt
// over the receiver's own axis, sweep and placement. The bevel is a Cone, a
// Cylinder where the chord runs parallel to the axis, or a Plane where it runs
// perpendicular. One source-authenticated quarter-turn rectangular radial
// cap rim takes the bounded faceted route in agent-docs/modify-design.md Part R §7.2.
// Other cap edges and edges on the axis are SX5 (ErrUnsupported).
//
// A one-sided positive-taper circular extrude also accepts one complete
// far-cap rim at an equal setback on its disk and cone (draft §10.5).
//
// A one-span straight solid Sweep takes selected lateral edges through its
// stored exact prism reduction. One straight cap edge takes that reduction's
// prism face view through route E. Other cap selections and asymmetric
// reference roles remain unsupported; other Sweep kinds are S3 (ErrUnsupported).
// A receiver outside the admitted classes is S3 (ErrUnsupported).
//
// TangentChain expands the edges sel resolves to as Fillet's does
// (agent-docs/modify-design.md Part R §5). Asymmetric sets each edge back
// d across its reference face and the option's other distance across the
// other adjacent face (§6), on a prism's lateral edges and a revolve's
// junctions alike; each setback faces the S6 audit on its own walk. On a
// complete cap loop the reference picks per cap (§8.3.1): the cap face takes d
// across the cap and the other distance down the side walls, and a side wall
// takes d down the side and the other distance across the cap. A reference
// that names no adjacent face of a chamfered edge, or both, or a face beside
// no chamfered edge, is ErrCardinality (SX3). An asymmetric chamfer of an
// independent straight brep edge takes route E, and a complete loop of a
// planar brep face takes route L. Stacked receivers use those same routes
// through their face view; selections outside them remain SX16. A straight
// prism's own cap edges take agent-docs/modify-design.md Part R §8.3.3 as above.
//
// A selection covering one straight prism cap edge uses route E or the
// bounded cutter for an admitted oblique edge. A selection
// covering every geometric edge of one or more complete prism cap loops uses
// agent-docs/modify-design.md Part R §8.3's cap-loop chamfer. It bevels each loop
// with a band of analytic patches, and the result is a cap-blend body whose
// volume, area, bounds, undercut and minimum-radius readings all answer.
// A selection covering the whole outer loop of one or both caps of a straight
// prism whose section holds fit splines and lines, with no corner past 10°,
// bevels it at an equal setback (agent-docs/modify-design.md Part R §8.5). Decad
// cannot offset a fit spline exactly, so the bevel's offset curves are fit
// splines through points of the exact offset, and the call refuses an offset
// that departs from it by more than 0.002 of the setback. The result is faceted,
// with one bevel face per segment of the outline, and it matches the ideal
// chamfer only within that ratio. A prism with holes, or one whose bevel
// cannot be meshed that way, is cut with a polyhedral cutter instead, and holds
// the Cut's own faces and bounds. A
// setback that reaches the outline's radius of curvature is ErrDegenerate.
//
// On a mesh Boolean result, whole loops of a retained planar face that the per-edge routes cannot bevel, such as a
// window of lines and arcs with sharp corners, are cut by a polyhedral cutter (agent-docs/modify-design.md Part M
// §15a): faceted, the Cut's own readings, and the bevel ruled between its two sections. A tangent chain whose edges
// share no one base plane, such as the rim of a bar rounded about z at one end and about y at the other, is cut by
// the bevel's section swept along the chain (§15b), with the same readings.
//
// Without TangentChain a selected edge that ends at a proven tangent junction still takes its continuation, as
// the target CAD's chamfer does (agent-docs/modify-design.md Part R §5.1): the selection grows to the whole chain. An
// expansion the oracle cannot decide leaves the selection as named.
//
// Around a whole cap loop the two bevels at a reflex corner of straight walls
// meet in a mitre, a square hole's mouth included. A reflex corner beside a
// circular wall is a cone instead. Every reflex corner of the call is a cone
// where a mitre would reach other material, or where the outline is known only
// to within a small distance (agent-docs/modify-design.md Part R §8.3).
//
// All twelve straight edges of an exact axis-aligned box take
// agent-docs/modify-design.md Part G §4.3b's simultaneous chamfer, with or
// without circular bores through the box along one of its axes: a flat
// triangle cuts off each corner, through the three points where the chamfer
// lines of the box faces meet, and each bore stays as it was. A
// selection that holds those twelve edges beside others, such as every edge of
// a box with holes and pockets, takes §4.3d: the box's bevels are the same,
// and the other edges take the bevels they take alone. Other partial cap selections outside §8.3.2 and
// §8.3.3, and mixed cap/lateral selections, are SX4 (ErrUnsupported). A
// setback across the cap that empties the cap contour is SX6 (ErrDegenerate), and bands whose
// setbacks down the side reach the far end of the sweep are SX7
// (ErrUnsupported). A chamfer whose setback is so small beside the geometry it
// displaces that the displacement rounds away is SX13 (ErrUnsupported), rather
// than a band with the taper gone: a circular wall so large beside the setback
// across the cap that the offset's radial change rounds back onto its own
// radius, or a sweep so tall beside the setback down the side that the band's
// side level rounds back onto its cap level. A further modify op on the
// result is SX10 (ErrUnsupported), and a clearance pair its bounding boxes do
// not already decide reads Suspect (Table DX row DX6).
//
// An analytic boolean result (a brep or stacked body) that reads as a prism
// along a reference axis is chamfered as that prism
// (agent-docs/modify-design.md Part B route P): lateral edges and complete cap loops
// alike, so a cross-drilled hole's mouth takes a countersink. Any other
// selection of straight edges along one axis of such a body's face record
// takes route E (§5): a swept straight wall the edge ends on or runs along
// as a rim is first restated as the planar rectangle it sweeps (§5.2), both
// end faces of each edge take the chord at their corner, the two faces beside
// it are trimmed to the chord's feet, and one planar wall carrying a
// chamfer(k) role is added; the result is a brep body whose record pairs
// every edge again before it is built. A curved edge, two selected edges
// sharing a vertex, an edge whose end face is a curved face or an earlier
// blend, a straight wall the route needs as a plane that is oblique, split
// or carries a displaced level, end faces whose chords disagree, and a body
// whose faces carry a section displacement (SB1), outside brep-modify §4.4's
// lateral blend of a class-B crossing prism, are ErrUnsupported (Table SB).
//
// A selection of one or more complete loops of planar faces of such a body
// takes route L (agent-docs/modify-design.md Part G §4): each loop's face takes
// the loop offset dc into its material, every face beside the loop is trimmed
// ds along the face's normal, and a band of Plane and Cone patches joins the
// two, removing a wedge where the walls beside the loop descend into the body
// (a hole mouth, a plate's top loop) and filling the concave corner where
// they rise off it (a boss root). The result is a brep body whose volume,
// area, centroid and box answer, which Verify, placement and a further modify
// op read; it tessellates, exports to STEP (analytic where every patch is a
// plane, faceted where a cone is), and its undercut and concave-radius
// surveys read the patches. It is a boolean operand where each band is a whole
// turn, or its corners are miters of straight and arc walls, reflex corners or
// exact tangent joins; a band that miters two circular walls is export-only and
// ErrUnsupported as an operand. Several convex edges of a solid every face of
// which squares to a world axis, which share corners and so have no route of their own, are the solid less the wedge
// of each edge, or with concave edges the solid plus it, each corner of three edges cut or filled to the flat triangle
// (agent-docs/orthogonal-design.md B17, B18), a faceted result
// with a bound. The solid is a mesh result or an exact brep or stacked Boolean result. A clearance
// pair its boxes do not decide reads Suspect. A selection that is part of a loop, mixes loops with lone edges or
// holds two loops sharing an edge is SL1, a face beside a loop that is curved,
// oblique, split or on both sides of the loop's face is SL2, and a band
// reaching a far face end is SX7 (each ErrUnsupported); a setback that
// empties a loop's offset is SX6 (ErrDegenerate).
//
// A Chamfer of further whole cap loops of a cap-loop chamfer body builds where one
// chamfer could name the old loops and the new ones together, and is that
// chamfer's body: a cap keeps one setback, and the other cap takes any. Any
// other Chamfer, Fillet or Shell of such a body is ErrUnsupported
// (agent-docs/modify-design.md Part R §8.3.4).
//
// Where all of the above refuse an equal-setback chamfer of straight edges of a
// brep body that kept no slabs, one of them ending on a slanted flat face such as
// an earlier chamfer, the retained edge blend runs on the faceted view (agent-docs/modify-design.md Part B §2.4). That
// result is a mesh-held body, not an exact record.
//
// The routes that cut with a mesh cutter, and the blends built directly as a
// mesh, leave their checks to [Document.Verify]: a cutter whose faces cross or
// that reaches another face of the body, and a Cut that removed nothing, all
// build, and Verify reports the result's validity undecided.
func Chamfer(b *Body, sel EdgeSelector, d units.Value) *ChamferCommand {
	c := &ChamferCommand{b: b, sel: copyEdgeSelector(sel), d: d}
	if b == nil {
		c.state.Record("body", errNilBody)
	}
	return c
}

// ChamferCommand bevels edges of a body. Build it with [Chamfer].
type ChamferCommand struct {
	state opcommand.State     // consumed flag and first recorded fault
	b     *Body               // stored as given
	sel   EdgeSelector        // copied at Chamfer
	d     units.Value         // the setback, gated at Do
	chain tangentChainSetting // set by TangentChain
	asym  asymmetricChamferSetting
}

// TangentChain expands the edges the selector resolves to as
// [FilletCommand.TangentChain] does (agent-docs/modify-design.md Part R §5).
func (c *ChamferCommand) TangentChain() *ChamferCommand { c.chain.set(); return c }

// Asymmetric sets back the chamfer's positional distance across reference and
// otherDistance across the other face adjacent to each selected edge
// (agent-docs/modify-design.md Part R §6). The method copies reference when
// it is called, so a later change to the caller's query does not reach the
// chamfer. reference resolves against the receiver after tangent expansion,
// and every chamfered edge must have exactly one adjacent face in it, and
// every face it resolves to must touch a chamfered edge; anything else is
// ErrCardinality. otherDistance is a length magnitude gated like the
// positional distance. A second call replaces the first.
func (c *ChamferCommand) Asymmetric(reference FaceSelector, otherDistance units.Value) *ChamferCommand {
	c.asym.set(reference, otherDistance)
	return c
}

// Do bevels the edges and retires the body, or returns the error of the first
// gate that refuses, leaving the body live. A nil ctx is ErrDegenerate, and a
// second call returns ErrConsumed.
//
//go:noinline
func (c *ChamferCommand) Do(ctx context.Context) (*Body, error) {
	var last func(context.Context) (*Body, error)
	if !c.chain.on && !c.asym.slot.IsSet() {
		last = c.runLastView
	}
	return runCommandOr(ctx, &c.state, OperationChamfer, c.run, last)
}

// runLastView is the last view blend (agent-docs/modify-design.md Part B §2.4), which runs only where run refuses on
// every shape.
// Where it takes no call, run's refusal stands.
func (c *ChamferCommand) runLastView(ctx context.Context) (*Body, error) {
	view, matched, err := chamferLastView(ctx, c.b, c.sel, c.d)
	if !matched && err == nil {
		err = ErrUnsupported
	}
	return view, err
}

// chamferLastView commits the chamfer the last view blend builds of the edges sel picks. matched is false, and nothing
// is committed, where it does not take the call.
func chamferLastView(ctx context.Context, b *Body, sel EdgeSelector, d units.Value) (*Body, bool, error) {
	q, ok := sel.(*EdgeQuery)
	if !ok || q == nil || b == nil || b.n.Doc == nil || documentHandle(b.n.Doc).requireLive(b) != nil {
		return nil, false, nil //nolint:nilerr // run reports the selector and the receiver
	}
	dmm, dDelta, err := extent.MagnitudeInBounded(d, units.Length, units.Millimeter, "the chamfer setback")
	if err != nil || dDelta != 0 || dmm <= 0 {
		return nil, false, nil //nolint:nilerr // run reports the setback
	}
	matched := false
	out, err := commitBlend(ctx, OperationChamfer, b, blendPick{edges: q},
		func(ctx context.Context, b *Body, on blendPick, recipe bool) (blended, error) {
			edges, err := selectBlendEdges(on.edges, b, recipe)
			if err != nil {
				return blended{}, err
			}
			// A selection that a tangent chain would grow keeps run's refusal: its bevel has no free end at the junction.
			if grown, gerr := expandTangentChain(ctx, b, sel, edges); gerr == nil && len(grown) > len(edges) {
				return blended{}, ErrUnsupported
			}
			env := envOf(b.n.Doc, documentHandle(b.n.Doc).producerID(ctx))
			call := brepmodify.ChamferCall{Sel: fmt.Sprint(sel), Edges: edgeNodes(edges), D: dmm, Hooks: modifyHooks()}
			res, ok, err := brepmodify.LastViewChamfer(ctx, env, bodyNode(b), call)
			if err != nil || !ok {
				return blended{}, cmp.Or(err, ErrUnsupported)
			}
			matched = true
			return blended{Result: res, edges: edges}, nil
		})
	if !matched {
		return nil, false, ctx.Err()
	}
	return out, true, err
}

func (c *ChamferCommand) run(ctx context.Context) (*Body, error) {
	a, err := c.asym.slot.Get()
	o := chamferSettings{tangentChain: c.chain.on, asymErr: err, asymSubject: "Asymmetric"}
	if c.asym.slot.IsSet() {
		o.asym = &a
	}
	return chamfer(ctx, c.b, c.sel, c.d, o)
}

// chamferSettings is the folded form of a chamfer's methods. asymErr is the
// fault of the second setback, refused where the option decode refused it, and
// asymSubject names what the diagnostic points at: the Asymmetric method when
// the caller made the call, and the argument the composite computed it from
// when a composite did (agent-docs/command-api-design.md section 11).
type chamferSettings struct {
	tangentChain bool
	asym         *asymmetricChamferOpts
	asymErr      error
	asymSubject  string
}

// chamfer is Chamfer's implementation. ctx is not nil, and the errors it
// returns carry no operation tag (agent-docs/command-api-design.md §11).
func chamfer(ctx context.Context, b *Body, sel EdgeSelector, d units.Value, o chamferSettings) (*Body, error) {
	if b == nil || b.n.Doc == nil {
		return nil, fmt.Errorf(`%w: the body belongs to no document`, ErrDegenerate)
	}
	doc := documentHandle(b.n.Doc)
	// Stage 1 pre-gates (§4): a live receiver (S17), a valid magnitude (S15),
	// a non-zero one (S13), then a selector that matches (S16).
	if err := doc.requireLive(b); err != nil {
		return nil, err
	}
	// Table X (agent-docs/surface-design.md §11): refused ahead of the selector gate
	// so the answer does not depend on what the selector matched.
	if err := refuseSheetOperand(b, "Chamfer"); err != nil {
		return nil, err
	}
	if o.asymErr != nil {
		return nil, subjectError(OperationChamfer, o.asymSubject, o.asymErr)
	}
	// Convert the requested length to millimeters. Keep the conversion's error
	// bound too, so later geometry checks do not assume the number is exact.
	dmm, dDelta, err := extent.MagnitudeInBounded(d, units.Length, units.Millimeter, "the chamfer setback")
	if err != nil {
		return nil, err
	}
	if dmm == 0 {
		return nil, fmt.Errorf(`%w: a zero-distance chamfer is the body the caller already holds`, ErrDegenerate)
	}
	// decad owns the selector vocabulary, so only the built-in query can be
	// resolved and recorded. Reject foreign implementations before invoking
	// their callback. An interface can hold a typed nil query even when the
	// interface itself is not nil, so the switch checks both forms.
	q, ok := sel.(*EdgeQuery)
	switch {
	case sel == nil:
		return nil, errNilSelector
	case !ok:
		return nil, fmt.Errorf(`%w: the chamfer's edge selector is not a decad edge query (%T)`, ErrDegenerate, sel)
	case q == nil:
		return nil, errNilSelector
	}
	shape := func(ctx context.Context, b *Body, on blendPick, recipe bool) (blended, error) {
		return chamferShape(ctx, doc, b, sel, on, dmm, dDelta, o, recipe)
	}
	// A rim takes an equal setback whose conversion to millimetres is exact.
	var corner revolveinset.CornerBlend
	if o.asym == nil && dDelta == 0 && !o.tangentChain {
		corner = func(loop sectionrecord.LoopRecord, walks []survey2d.SideWalk, ci int, off float64) (*offset2d.Blend, float64, bool) {
			// A corner that takes no blend of this size is an admission miss; the ordinary route says why.
			blend, err := offset2d.Chamfer(walks, ci, dmm, dmm, sectionaudit.Tolerance)
			if err != nil {
				return nil, 0, false
			}
			charge, ok := brepmodify.CornerCharge(loop, walks, ci, blend, dmm, off)
			return blend, charge, ok
		}
	}
	if out, err := blendTurned(ctx, OperationChamfer, b, q, o.asym, shape, "chamfer", corner); out != nil || err != nil {
		return out, err
	}
	if err := askPocketBlend(ctx, b); err != nil {
		return nil, err
	}
	if !o.tangentChain && o.asym == nil && o.asymErr == nil {
		if err := askMatchedMeshBlend(ctx, b, q); err != nil {
			return nil, err
		}
	}
	exact := b
	if err := readOperands(ctx, &b); err != nil {
		return nil, err
	}
	blend := blendFunc(shape)
	if o.asym == nil && dDelta == 0 && !o.tangentChain {
		blend = keepingRim(blend, exact, q, dmm, false)
	}
	return commitBlend(ctx, OperationChamfer, b, blendPick{edges: q}, blend)
}

// chamferShape bevels the edges of the shape b that on selects. Only the wedge route commits its result, and it is left out
// for a recipe, which commits nothing.
func chamferShape(ctx context.Context, doc *Document, b *Body, sel EdgeSelector, on blendPick, dmm, dDelta float64, o chamferSettings, recipe bool) (blended, error) {
	edges, err := selectBlendEdges(on.edges, b, recipe)
	if err != nil {
		return blended{}, err
	}
	// Native rim and cutter routes run outside brepmodify.Chamfer.
	if err := brepmodify.RequireRimBlendProof(bodyNode(b)); err != nil {
		return blended{}, err
	}
	// A tangent edge on an overlapping cylinder ends the exposed run at its
	// support. Establish this from both original solids before growing a chain.
	if !o.tangentChain && o.asym == nil && len(edges) == 1 && dDelta == 0 {
		out, ok, err := extendStraightRim(ctx, doc, b, edgeNodes(edges)[0], dmm)
		if err != nil {
			return blended{}, err
		}
		if !ok {
			out, ok, err = extendOuterRim(ctx, doc, b, edgeNodes(edges)[0], dmm)
			if err != nil {
				return blended{}, err
			}
		}
		if !ok {
			out, ok, err = extendTransverseRim(ctx, doc, b, edgeNodes(edges)[0], dmm)
			if err != nil {
				return blended{}, err
			}
		}
		if ok {
			return blended{Result: out, edges: edges}, nil
		}
	}
	// Reach stage 2 (agent-docs/modify-design.md Part R §4/§5): the seed query's
	// cardinality has been enforced above; the tangent chain expands it. Expand
	// first so every added edge can also receive an asymmetric reference face.
	if o.tangentChain {
		if edges, err = expandTangentChain(ctx, b, sel, edges); err != nil {
			return blended{}, err
		}
	} else if grown, gerr := expandTangentChain(ctx, b, sel, edges); gerr == nil && len(grown) > len(edges) {
		// A selected edge that ends at a proven tangent junction takes its continuation, as the target CAD's tangent
		// chain does (agent-docs/modify-design.md Part R §5): its bevel has no free end there. An expansion the oracle
		// cannot decide keeps the selection as named, and the routes refuse its open junction (SB7, SM2).
		edges = grown
	}
	// Reach stage 3 (§6, SX3): the asymmetric reference resolves against the
	// receiver, after expansion, to one adjacent face per chamfered edge.
	var asym *brepmodify.Asymmetric
	refs := on.refs
	if o.asym != nil {
		if refs == nil {
			faces := func(sel FaceSelector) ([]*Face, error) { return selectBlendFaces(sel, b, recipe) }
			if refs, err = resolveAsymmetricReference(faces, o.asym, edges); err != nil {
				return blended{}, err
			}
		}
		asym = &brepmodify.Asymmetric{Body: bodyNode(b), Refs: refs, D: dmm, Other: o.asym.OtherMM,
			DDelta: dDelta, OtherDelta: o.asym.OtherDelta}
	}

	call := brepmodify.ChamferCall{
		Sel: fmt.Sprint(sel), Edges: edgeNodes(edges), D: dmm, DDelta: dDelta, Asym: asym, Hooks: modifyHooks(),
	}
	res, err := brepmodify.Chamfer(ctx, envOf(b.n.Doc, documentHandle(b.n.Doc).producerID(ctx)), bodyNode(b), call)
	if err != nil {
		// Edges of an axis-square solid that share a corner can have no route of their own: the solid less the wedge of each
		// convex edge, or plus the wedge of each concave one, is their chamfer (agent-docs/orthogonal-design.md B17, B18).
		if errors.Is(err, ErrUnsupported) && asym == nil && !o.tangentChain {
			if !recipe {
				if out, handled, werr := chamferByWedges(ctx, doc, b, edges, dmm, wedgeBlock); werr != nil {
					return blended{}, werr
				} else if handled {
					return blended{committed: out}, nil
				}
			}
			// Whole loops with sharp corners on a mesh Boolean result are cut by a polyhedral cutter, after the exact
			// wedge route has declined them (agent-docs/modify-design.md Part M §15a).
			if res, matched, lerr := brepmodify.RetainedLoopChamfer(ctx, envOf(b.n.Doc, documentHandle(b.n.Doc).producerID(ctx)), modifyHooks(),
				bodyNode(b), edgeNodes(edges), dmm, dDelta, nil); matched {
				if lerr != nil {
					return blended{}, lerr
				}
				return blended{Result: res, edges: edges, refs: refs}, nil
			}
		}
		// A chamfer of whole runs of a cap loop's edges, each ending at a sharp corner (agent-docs/modify-design.md Part R
		// §8.3.2), is cut by one cutter per run.
		if errors.Is(err, ErrUnsupported) && asym == nil {
			// The same chamfer of a prism is built as exact faces where its corners are admitted (Part R §8.3.5), and the
			// cutter route is then kept as the recipe of its mesh.
			if !recipe && dDelta == 0 && b.cut == nil && b.spare == nil {
				if res, ok, xerr := exactRunChamfer(ctx, b, edgeNodes(edges), dmm); xerr != nil {
					return blended{}, xerr
				} else if ok {
					res.edges, res.refs = edges, refs
					return res, nil
				}
			}
			if res, matched, perr := brepmodify.PartialLoopChamfer(ctx, envOf(b.n.Doc, documentHandle(b.n.Doc).producerID(ctx)), modifyHooks(),
				bodyNode(b), edgeNodes(edges), dmm, dDelta, nil); matched {
				if perr != nil {
					return blended{}, perr
				}
				return blended{Result: res, edges: edges, refs: refs}, nil
			}
		}
		// Tangent chains of a mesh Boolean result that share no base plane are cut by one swept cutter per chain
		// (agent-docs/modify-design.md Part M §15b).
		if errors.Is(err, ErrUnsupported) && asym == nil {
			if res, matched, cerr := brepmodify.ChainCutterChamfer(ctx, envOf(b.n.Doc, documentHandle(b.n.Doc).producerID(ctx)), modifyHooks(),
				bodyNode(b), edgeNodes(edges), dmm, dDelta, nil); matched {
				if cerr != nil {
					return blended{}, cerr
				}
				return blended{Result: res, edges: edges, refs: refs}, nil
			}
		}
		// The same three cutters take a stacked BRep through its faceted view (agent-docs/modify-design.md Part B §2.3).
		if errors.Is(err, ErrUnsupported) && asym == nil {
			if res, matched, verr := brepmodify.ViewCutterChamfer(ctx, envOf(b.n.Doc, documentHandle(b.n.Doc).producerID(ctx)), modifyHooks(),
				bodyNode(b), edgeNodes(edges), dmm, dDelta, !o.tangentChain); verr != nil {
				return blended{}, verr
			} else if matched {
				return blended{Result: res, edges: edges, refs: refs}, nil
			}
		}
		if errors.Is(err, ErrUnsupported) && asym == nil && !o.tangentChain && len(edges) == 1 && dDelta == 0 {
			rr, ok, re := upperNativeRim(ctx, doc, b, edgeNodes(edges)[0], dmm)
			if !ok && re == nil {
				rr, ok, re = alignedNativeRim(ctx, doc, b, edgeNodes(edges)[0], dmm)
			}
			if re != nil {
				return blended{}, re
			}
			if ok {
				return blended{Result: rr, edges: edges, refs: refs}, nil
			}
		}
		// A rim of a mesh result that a level of its operand split is blended whole, after every route that reads the result as
		// it stands (agent-docs/modify-design.md Part B §2.3).
		env := envOf(b.n.Doc, documentHandle(b.n.Doc).producerID(ctx))
		if joined, ok := brepmodify.JoinedFacetChamfer(ctx, envOf(b.n.Doc, documentHandle(b.n.Doc).producerID(ctx)), bodyNode(b), call); ok {
			return blended{Result: joined, edges: edges, refs: refs}, nil
		}
		if asym == nil {
			cut, ok, cutErr := brepmodify.PocketBlend(ctx, env, call.Hooks, bodyNode(b), call.Edges, err,
				func(ctx context.Context, env topo.Env, host *topo.Body, edges []*topo.Edge) (brepmodify.Result, error) {
					use := call
					use.Edges = edges
					return brepmodify.Chamfer(ctx, env, host, use)
				})
			if ok || cutErr != nil {
				return blended{Result: cut, edges: edges}, cutErr
			}
		}
		// Whole loops beside a wall that is not normal to their face come last, so a loop another route builds keeps its
		// result (agent-docs/modify-design.md Part M §15a, "Slanted walls").
		if errors.Is(err, ErrUnsupported) && asym == nil && !o.tangentChain {
			slant, ok, slantErr := brepmodify.SlantedLoopChamfer(ctx, env, modifyHooks(), bodyNode(b), edgeNodes(edges), dmm, dDelta)
			if ok || slantErr != nil {
				return blended{Result: slant, edges: edges, refs: refs}, slantErr
			}
		}
		// Outer edges of a box no route above takes, such as a cap edge with the upright edge it meets
		// (agent-docs/modify-design.md Part G §4.3e).
		if errors.Is(err, ErrUnsupported) && asym == nil {
			bevelled, ok, bevelErr := brepmodify.BoxEdgeChamfer(ctx, env, bodyNode(b), call)
			if ok || bevelErr != nil {
				return blended{Result: bevelled, edges: edges, refs: refs}, bevelErr
			}
		}
		// The wedge route again, asking only that the bevels be clear, so a hole or cavity may reach behind a face within d
		// or into a corner triangle. It comes last, so that a chamfer another route builds keeps its result.
		if errors.Is(err, ErrUnsupported) && asym == nil && !o.tangentChain && !recipe && dDelta == 0 {
			out, handled, werr := chamferByWedges(ctx, doc, b, edges, dmm, wedgeBevel)
			if ctxErr := ctx.Err(); ctxErr != nil {
				return blended{}, ctxErr
			}
			if handled && werr == nil {
				return blended{committed: out}, nil
			}
		}
		return blended{}, err
	}
	if err := askMitre(ctx, b, res.Body); err != nil {
		return blended{}, err
	}
	return blended{Result: res, edges: edges, refs: refs}, nil
}
