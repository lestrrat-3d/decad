package brepmodify

import (
	"context"
	"errors"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/crossbore"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/draftrecord"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/loftcylinder"
	"github.com/lestrrat-3d/decad/internal/loftrecord"
	"github.com/lestrrat-3d/decad/internal/modifyselect"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/retainedblend"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionaudit"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/sweeprecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// ChamferCall is what Chamfer hands the node-level chamfer once it has
// resolved the options, the selector, the tangent chain and the asymmetric
// reference: the selector's text for refusals, the selected edges, the
// setback in millimetres with its conversion bound, and the asymmetric
// reference.
type ChamferCall struct {
	Sel       string
	Edges     []*topo.Edge
	D, DDelta float64
	Asym      *Asymmetric
	Hooks     Hooks
	// ShortWall is capblend.Payload.ShortWall for the cap loops a mixed selection chamfers after its side edges.
	ShortWall map[sectionrecord.Point2]float64
}

// Chamfer builds the chamfer of b from the receiver gates on. The result is
// not yet committed.
func Chamfer(ctx context.Context, env topo.Env, b *topo.Body, call ChamferCall) (Result, error) {
	sel, edges, dmm, dDelta, asym, hooks := call.Sel, call.Edges, call.D, call.DDelta, call.Asym, call.Hooks
	if err := RequireRimBlendProof(b); err != nil {
		return Result{}, err
	}
	if pp, ok := b.Payload.(prismrecord.Payload); ok && pp.InsetBlend {
		return Result{}, fmt.Errorf(`%w: a second blend on a rounded inset needs a new corner proof`, decaderr.ErrUnsupported)
	}
	// Further whole cap loops of a cap-loop chamfer join its bands (§8.3.4).
	if cbp, ok := b.Payload.(capblend.Payload); ok && asym == nil {
		setback := capblend.Setback{Dc: dmm, DcDelta: dDelta, Ds: dmm, DsDelta: dDelta}
		if body, matched, err := capChamferAgain(ctx, env, b, cbp, modifyselect.DropSeamEdges(b, edges), setback); matched || err != nil {
			return Result{Body: body}, err
		}
	}
	// SX10: a capBlendPayload receiver is staged before the generic
	// "not a prism" refusal, so the more specific reason leads.
	if err := capblend.RequireNotReceiver(b.Payload, "chamfers"); err != nil {
		return Result{}, err
	}
	// A tapered circular body's far rim has its own builder. It only supports
	// equal setbacks, and a matched rim stops us from trying a generic route.
	if asym == nil {
		node, matched, err := DraftCircleRimChamfer(ctx, env, b, edges, dmm, dDelta)
		if matched || err != nil {
			if err != nil {
				return Result{}, err
			}
			return Result{Body: node}, nil
		}
	}
	if err := draftrecord.RequireNotReceiver(b.Payload, "chamfers"); err != nil {
		return Result{}, err
	}
	edges = modifyselect.DropSeamEdges(b, edges)
	// A convex cap chamfer's result rebuilds from its prism with every bevel (modify-reach §8.3.3).
	if fp, ok := b.Payload.(facetedrecord.Payload); ok && fp.LiveConvexChamfer() != nil {
		if res, matched, err := ConvexCapChamfer(ctx, env, hooks, b, edges, dmm, dDelta, asym); matched || err != nil {
			return res, err
		}
	}
	// A smooth fit-spline cap rim cannot take the exact cap-loop band, so it takes a bevel of its own.
	if res, matched, err := FreeformRimChamfer(ctx, env, hooks, b, edges, dmm, dDelta, asym); matched || err != nil {
		return res, err
	}
	// Several body routes need the same flat cut at a section corner.
	// For unequal setbacks, the chosen reference face decides which nearby
	// section walk receives each distance.
	blend := BlendOp{
		Kind: blendKindChamfer,
		Corner: func(loop survey2d.CornerLoop, li, ci int, e *topo.Edge) (*offset2d.Blend, error) {
			if asym == nil {
				return computeChamfer(loop, ci, dmm, dmm)
			}
			dA, dB, err := asym.Setbacks(loop, li, ci, e)
			if err != nil {
				return nil, err
			}
			return computeChamfer(loop, ci, dA, dB)
		},
	}
	blend.SizeDelta, blend.Even = dDelta, dmm
	if asym != nil {
		blend.SizeDelta, blend.Even = max(dDelta, asym.DDelta, asym.OtherDelta), 0
	}
	// Give the boundary-representation (brep) builder the selected edges and
	// setback rules together. This lets it reuse the same request when the
	// receiver is a brep or a stack of earlier operations (§2).
	loopCall := Request{Op: "chamfers",
		Admits: func(pp prismrecord.Payload, caps PrismCaps) error {
			_, _, _, err := ClassifyChamferSelection(ctx, pp, caps, sel, edges)
			return err
		},
		Sel: sel, Edges: edges, Blend: &blend, Asym: asym, CurveName: hooks.CurveName,
		Loop: &capblend.Setback{Dc: dmm, DcDelta: dDelta, Ds: dmm, DsDelta: dDelta}, LoopKind: breprecord.BandChamfer}
	// A stacked shell's rounded cavity has no exact modify route; its faceted
	// view takes the retained edge blend (brep-modify §2.1).
	var asymRefs map[*topo.Edge]*topo.Face
	if asym != nil {
		asymRefs = asym.Refs
	}
	if out, matched, err := shellViewBlend(ctx, env, hooks, b, edges, asymRefs,
		func(view *topo.Body, fp facetedrecord.Payload, edges []*topo.Edge, refs map[*topo.Edge]*topo.Face) (*topo.Body, bool, error) {
			var ref *retainedblend.Reference
			if asym != nil {
				ref = &retainedblend.Reference{Refs: refs, Other: asym.Other, OtherDelta: asym.OtherDelta}
			}
			return retainedblend.Chamfer(ctx, env, view, fp, edges, dmm, dDelta, ref)
		}); matched || err != nil {
		return Result{Body: out}, err
	}
	// As for Fillet: the retained edge blend on the faceted view of a
	// stacked or slab-cut BRep (agent-docs/modify-design.md Part T T3).
	viewBlend := func() (*topo.Body, bool, error) {
		if out, matched, err := sidePocketViewBlend(ctx, env, hooks, b, edges, asymRefs,
			func(view *topo.Body, fp facetedrecord.Payload, edges []*topo.Edge, refs map[*topo.Edge]*topo.Face) (*topo.Body, bool, error) {
				var ref *retainedblend.Reference
				if asym != nil {
					ref = &retainedblend.Reference{Refs: refs, Other: asym.Other, OtherDelta: asym.OtherDelta}
				}
				return retainedblend.Chamfer(ctx, env, view, fp, edges, dmm, dDelta, ref)
			}); matched || err != nil {
			return out, matched, err
		}
		if asym == nil {
			if out, matched, err := gridEdgeBlend(ctx, env, hooks, b, edges, dmm, dDelta, false); matched || err != nil {
				return out, matched, err
			}
		}
		return stackedViewBlend(ctx, env, hooks, b, edges, asymRefs,
			func(view *topo.Body, fp facetedrecord.Payload, edges []*topo.Edge, refs map[*topo.Edge]*topo.Face) (*topo.Body, bool, error) {
				var ref *retainedblend.Reference
				if asym != nil {
					ref = &retainedblend.Reference{Refs: refs, Other: asym.Other, OtherDelta: asym.OtherDelta}
				}
				return retainedblend.Chamfer(ctx, env, view, fp, edges, dmm, dDelta, ref)
			})
	}
	// All twelve outer edges of a box, with or without edges inside it.
	if body, matched, err := boxBevel(ctx, env, b, loopCall); err != nil && matched {
		return viewBlendAfter(ctx, viewBlend, err)
	} else if matched || err != nil {
		return Result{Body: body}, err
	}
	route, err := Receiver(ctx, env, b, loopCall)
	if err != nil {
		res, refusal := viewBlendAfter(ctx, viewBlend, err)
		if refusal == nil {
			return res, nil
		}
		again := loopCall
		again.Retry = true
		if route, againErr := Receiver(ctx, env, b, again); againErr == nil && route.Body != nil {
			return Result{Body: route.Body}, nil
		}
		if ctxErr := ctx.Err(); ctxErr != nil {
			return Result{}, ctxErr
		}
		return res, refusal
	}
	if route.Body != nil {
		return Result{Body: route.Body}, nil
	}
	// These recorded shapes have specialized constructions. A recognized shape
	// returns its result or its specific refusal instead of falling through to
	// a route that does not understand that shape.
	if lp, ok := b.Payload.(loftrecord.Payload); ok {
		body, recognized, err := LoftCapChamfer(ctx, env, b, lp, edges, dmm, dDelta, asym)
		if recognized || err != nil {
			return Result{Body: body}, err
		}
		body, recognized, err = HeldLoftCapChamfer(ctx, env, hooks.Verified, b, lp, edges, dmm, dDelta, asym)
		if recognized || err != nil {
			return Result{Body: body}, err
		}
	}
	if _, ok := b.Payload.(facetedrecord.Payload); ok {
		size := dmm
		if asym != nil {
			size = max(size, asym.Other)
		}
		fp, _, err := facetedrecord.SettledNear(ctx, b, facetedrecord.NearBlend(b, edges, size))
		if err != nil {
			return Result{}, err
		}
		if fp.PrismUnionFillet != nil && asym == nil {
			if body, recognized, err := PrismUnionChamfer(ctx, env, hooks, b, edges, fp.PrismUnionFillet, dmm, dDelta); recognized || err != nil {
				return Result{Body: body}, err
			}
		}
		if body, recognized, err := SectionsCapChamfer(ctx, env, hooks.Verified, b, fp, edges, dmm, dDelta, asym); recognized || err != nil {
			return Result{Body: body}, err
		}
		node, recognized, err := crossbore.MouthChamfer(ctx, env, b, fp, edges, dmm, dDelta, asym != nil)
		if recognized || err != nil {
			return Result{Body: node}, err
		}
		node, recognized, err = loftcylinder.MirrorLoftCapChamfer(ctx, env, b, fp, edges, dmm, dDelta, asym != nil)
		if recognized || err != nil {
			return Result{Body: node}, err
		}
		node, recognized, err = loftcylinder.MirrorCapChamfer(ctx, env, b, fp, edges, dmm, dDelta, asym != nil)
		if recognized || err != nil {
			return Result{Body: node}, err
		}
		node, recognized, err = loftcylinder.CapChamfer(ctx, env, b, fp, edges, dmm, dDelta, asym != nil)
		if recognized || err != nil {
			return Result{Body: node}, err
		}
		// A closed saddle where a retained bore crosses a larger retained
		// cylinder is cut by a proven band-shaped tool (Table RR R7).
		node, span, recognized, err := retainedblend.SaddleChamfer(ctx, env, hooks.Mesher, b, fp, edges, dmm, dDelta, asym != nil)
		if recognized || err != nil {
			return Result{Body: node, Span: span}, err
		}
		var ref *retainedblend.Reference
		if asym != nil {
			ref = &retainedblend.Reference{Refs: asym.Refs, Other: asym.Other, OtherDelta: asym.OtherDelta}
		}
		node, recognized, err = retainedblend.Chamfer(ctx, env, b, fp, edges, dmm, dDelta, ref)
		if recognized || err != nil {
			return Result{Body: node}, err
		}
	}

	// Stage 2 (§4): the receiver's payload class (S3), then every selected
	// edge is a lateral edge mapped to a section corner (S1) OR — reach RX1's
	// second class — every geometric edge of one or more complete prism cap
	// loops (SX4 otherwise; agent-docs/modify-design.md Part R §4/§8.3).
	// Reach RX2 (agent-docs/modify-design.md Part R §7): a revolve receiver bevels its
	// swept meridian junctions through the same corner rewrite. One certified
	// quarter-turn radial cap rim takes the source-backed §7.2 route first.
	if rp, ok := b.Payload.(revolveplan.Payload); ok {
		if out, matched, err := RevolveCapRimChamfer(ctx, env, b, rp, edges, dmm, dDelta, asym); matched || err != nil {
			return Result{Body: out}, err
		}
		out, err := BlendRevolveJunctions(ctx, env, sel, edges, rp, blend)
		return Result{Body: out}, err
	}
	if asym == nil {
		if out, matched, err := sweepEndRimBlend(ctx, env, sel, b, edges, dmm, dDelta, blend); matched || err != nil {
			return Result{Body: out}, err
		}
	}
	pp, ok := b.Payload.(prismrecord.Payload)
	caps := CapsOf(b)
	// A brep route can supply an exact prism view even when the original body
	// is stored differently. Use that view for the remaining prism cases.
	if route.Prism != nil {
		pp, ok, caps = *route.Prism, true, route.Caps
	}
	// The selector has already resolved on the published Sweep. Only the
	// certified one-line solid reads through its stored exact prism.
	sweepStraight := false
	if reduction, admitted := sweeprecord.StraightPrismReduction(b.Payload); admitted {
		pp, ok, sweepStraight = reduction, true, true
	}
	if !ok {
		return Result{}, fmt.Errorf(`%w: this evaluator chamfers a straight prism, its one-line Sweep reduction, or a revolve only%s; selector %s matched [%s]`,
			decaderr.ErrUnsupported, unreadNote(b.Payload, edges), sel, modifyselect.EdgesContext(edges))
	}
	if sweepStraight && asym != nil {
		return Result{}, fmt.Errorf(`%w: an asymmetric chamfer of a Sweep wall has no mapped reference-face role`, decaderr.ErrUnsupported)
	}
	// Route P's displaced reading (agent-docs/modify-design.md Part B §4.4)
	// bevels lateral corners from the record's exact carriers; a cap edge or
	// a complete cap loop of it is PD1.
	if route.Carriers != nil {
		out, err := displacedChamfer(ctx, env, pp, caps, *route.Carriers, sel, edges, dmm, dDelta)
		if err != nil {
			return viewBlendAfter(ctx, viewBlend, err)
		}
		return out, nil
	}
	var loopRefusal error
	// The corner rewrite needs the original 2D outline, not an approximate
	// outline recovered from a rendered or sampled shape. A displaced prism
	// whose selected edges lie on loops with exact carriers takes the faceted
	// view's retained edge blend instead (brep-modify §2.2).
	// A displaced receiver whose carrier record is valid bevels its lateral
	// corners from the recorded carriers (agent-docs/prism-boolean-design.md Part K
	// §7), or chamfers complete cap loops that are exact on the section it
	// denotes (§8.1). The record is read once for both routes.
	if (pp.SectionDelta != 0 || prismrecord.HasInset(pp) && dDelta == 0 && asym == nil) && route.Prism == nil && !sweepStraight {
		cr, valid, err := prismrecord.BlendCarrierRecordOf(proofbound.NewWorkBudget(ctx), b)
		pp := pp
		if view, only := prismrecord.BlendView(b); only {
			pp = view
		}
		// An asymmetric chamfer read no record before the cap-loop route, so
		// only a cancellation ends it; any other error falls through to the
		// route it took then (§8.1).
		if err != nil && (asym == nil || cancellation(ctx, err) != nil) {
			return Result{}, err
		}
		if err == nil && valid {
			if asym == nil {
				out, matched, err := CarrierLateralBlend(ctx, env, pp, cr, sel, edges, dmm, dDelta, false)
				// A Table CB refusal of a chamfer falls through to the cap-loop
				// route, then RequireExactSection and the faceted view, as for a
				// receiver with no record (§7.1, §8.1).
				var refusal *CarrierRefusal
				if !errors.As(err, &refusal) && (matched || err != nil) {
					return out, err
				}
			}
			out, matched, err := CarrierCapLoopChamfer(ctx, env, pp, caps, cr, sel, edges, dmm, dDelta, asym)
			if matched || err != nil {
				return out, err
			}
			if !prismrecord.HasInset(pp) {
				node, matched, err := DisplacedLoopBlend(ctx, env, pp, cr, loopCall)
				if matched && err == nil {
					return Result{Body: node}, nil
				}
				if ctxErr := cancellation(ctx, err); ctxErr != nil {
					return Result{}, ctxErr
				}
				// The faceted view below may still blend loops whose own walls
				// are exact.
				loopRefusal = err
			}
		}
	}
	if err := pp.RequireExactSection("chamfers"); err != nil {
		if route.Prism == nil && !sweepStraight {
			out, matched, viewErr := exactCarrierViewBlend(ctx, env, hooks, b, edges, asymRefs,
				func(view *topo.Body, fp facetedrecord.Payload, edges []*topo.Edge, refs map[*topo.Edge]*topo.Face) (*topo.Body, bool, error) {
					var ref *retainedblend.Reference
					if asym != nil {
						ref = &retainedblend.Reference{Refs: refs, Other: asym.Other, OtherDelta: asym.OtherDelta}
					}
					return retainedblend.Chamfer(ctx, env, view, fp, edges, dmm, dDelta, ref)
				})
			if matched || viewErr != nil {
				return Result{Body: out}, viewErr
			}
		}
		if loopRefusal != nil {
			return Result{}, loopRefusal
		}
		return Result{}, err
	}
	// A single straight cap edge takes the bounded cutter or route E's corner
	// rewrite in the exact prism face view, including a straight Sweep's
	// stored reduction. Complete loops keep the cap-band route.
	if straightPrismCapEdge(caps, edges) {
		if original, ok := b.Payload.(prismrecord.Payload); ok {
			if out, recognized, err := ObliqueCapEdgeChamfer(ctx, env, hooks, b, original, edges, dmm, dDelta, asym); recognized {
				return out, err
			}
		}
		node, err := PrismFaceViewBlend(ctx, env, pp, loopCall)
		if err != nil {
			// An asymmetric single edge that route E refuses may still be a convex cap chamfer (§8.3.3).
			if asym != nil && errors.Is(err, decaderr.ErrUnsupported) {
				if res, matched, cerr := ConvexCapChamfer(ctx, env, hooks, b, edges, dmm, dDelta, asym); matched || cerr != nil {
					return res, cerr
				}
			}
			return Result{}, err
		}
		return Result{Body: node}, nil
	}

	// An asymmetric partial cap selection of a convex line prism cuts one wedge per bevel (modify-reach §8.3.3).
	if asym != nil && route.Prism == nil && !sweepStraight {
		if res, matched, err := ConvexCapChamfer(ctx, env, hooks, b, edges, dmm, dDelta, asym); matched || err != nil {
			return res, err
		}
	}
	// Side edges become corners in the 2D outline. A complete ring of cap edges
	// instead needs a bevel band around the end face; mixed selections cannot
	// use either construction.
	// Side edges named with whole cap loops of a plain prism are two chamfers in one call, side edges first, as the
	// mixed Fillet orders them.
	if asym == nil && route.Prism == nil && !sweepStraight {
		mixed, ok, err := splitMixedCapSelection(ctx, pp, caps, edges)
		if err != nil {
			return Result{}, err
		}
		if ok {
			out, err := chamferSidesThenCaps(ctx, env, b, call, mixed)
			// Where one of the two chamfers is refused the selection keeps the answer it has without them.
			if err == nil || !errors.Is(err, decaderr.ErrUnsupported) && !errors.Is(err, decaderr.ErrDegenerate) {
				return out, err
			}
		}
	}
	startLoops, endLoops, lateral, err := ClassifyChamferSelection(ctx, pp, caps, sel, edges)
	if err != nil {
		// Part of a cap's outline that runs along an arc is a chain of the exact face view (Part G §4.3a).
		if asym == nil && errors.Is(err, decaderr.ErrUnsupported) {
			node, matched, viewErr := prismSmoothChain(ctx, env, pp, loopCall)
			if ctxErr := ctx.Err(); ctxErr != nil {
				return Result{}, ctxErr
			}
			if matched && viewErr == nil {
				return Result{Body: node}, nil
			}
		}
		return Result{}, err
	}
	if sweepStraight && !lateral {
		return Result{}, fmt.Errorf(`%w: this straight Sweep chamfers only lateral edges; selector %s`, decaderr.ErrUnsupported, sel)
	}
	if !lateral {
		// An equal chamfer sets both caps back d across the cap and d down the
		// side; a two-distance one takes each cap's pair from its reference
		// face (agent-docs/modify-design.md Part R §8.3.1).
		// Dc measures across the end face; Ds measures down its side wall.
		start := capblend.Setback{Dc: dmm, DcDelta: dDelta, Ds: dmm, DsDelta: dDelta}
		end := start
		if asym != nil {
			if start, end, err = asym.CapSetbacks(caps, edges, startLoops, endLoops); err != nil {
				return Result{}, err
			}
		}
		node, err := capblend.BuildCheckedShortWalls(ctx, env, pp, start, end,
			startLoops, endLoops, call.ShortWall)
		if err != nil {
			return Result{}, err
		}
		return Result{Body: node}, nil
	}

	budget := proofbound.NewWorkBudget(ctx)
	loops, err := offset2d.ProfileCornerLoopsBudget(budget, pp.Profile)
	if err != nil {
		return Result{}, err
	}
	// Keep one lookup table per outline loop. First map each selected 3D edge
	// to a 2D corner; a nil value marks the spot until its bevel is computed.
	// The separate matched list keeps the original edge for useful errors.
	blendAt := make([]map[int]*offset2d.Blend, len(loops))
	for i := range blendAt {
		blendAt[i] = map[int]*offset2d.Blend{}
	}
	matched := make([]modifyselect.MatchedCorner, 0, len(edges))
	for ei, e := range edges {
		li, ci, found, err := modifyselect.MatchCorner(budget, pp, loops, e)
		if err != nil {
			return Result{}, err
		}
		if !found {
			return Result{}, fmt.Errorf(`%w: this cap-edge chamfer selection is unsupported; selector %s, %s`,
				decaderr.ErrUnsupported, sel, modifyselect.EdgeContext(ei, e))
		}
		matched = append(matched, modifyselect.NewMatchedCorner(ei, e, li, ci, loops[li]))
		blendAt[li][ci] = nil // marked; the bevel is computed in stage 3
	}

	// Stage 3 (§4): the construction's own gate, per corner — S4 (a corner
	// exists). There is no S5: a chord exists between any two distinct feet.
	for _, corner := range matched {
		// Large selections can visit many corners; check the shared work budget
		// on each one so cancellation can stop the operation promptly.
		if err := budget.Step(); err != nil {
			return Result{}, err
		}
		cb, err := blend.Corner(loops[corner.Loop], corner.Loop, corner.Corner, corner.Edge)
		if err != nil {
			return Result{}, fmt.Errorf(`%w; selector %s, %s`, err, sel, corner)
		}
		blendAt[corner.Loop][corner.Corner] = cb
	}

	// Replace marked corners with straight chords. Also remember which new
	// segments are bevels so later views can label their faces correctly.
	profile, chamferSegs, err := offset2d.RewriteProfileBudget(budget, pp.Profile, loops, blendAt)
	if err != nil {
		return Result{}, err
	}

	// Stage 4 (§4/§5): the same audit the fillet runs — S8, S6 (an over-large
	// setback that reaches or passes a walk's far end), S7, S9.
	// The audit checks the whole new outline before a body is built. Preserve
	// cancellation errors directly; add edge details only to geometry errors.
	if err := offset2d.AuditRewriteBudget(budget, pp.Profile, profile, loops, blendAt); err != nil {
		if errors.Is(err, context.Canceled) {
			return Result{}, context.Canceled
		}
		if errors.Is(err, context.DeadlineExceeded) {
			return Result{}, context.DeadlineExceeded
		}
		return Result{}, modifyselect.WrapAuditError(sel, matched, err)
	}

	// Build through evalPrism (§2): same frame, interval and placement, only
	// the section changed.
	// The blend descriptors ride on the payload so a re-evaluation (a copy or a
	// placement) re-mints its own chamfer(i,j) roles; evalPrism applies them.
	// The rewritten section is a NEW record no preflight has seen, so the build
	// opens its one counter here (agent-docs/spline-design.md §5.2).
	// A section rewrite is a change of the SECTION: both sweep levels come
	// through unchanged, and so does each one's own axial displacement.
	setbackDelta := dDelta
	if asym != nil {
		setbackDelta = max(dDelta, asym.OtherDelta)
	}
	body, err := prismrecord.Build(ctx, env, prismrecord.Payload{
		Profile:   profile,
		Frame:     pp.Frame,
		Z0:        pp.Z0,
		Z1:        pp.Z1,
		Z0Delta:   pp.Z0Delta,
		Z1Delta:   pp.Z1Delta,
		Xform:     pp.Xform,
		BlendSegs: chamferSegs,
		BlendKind: blendKindChamfer,
		Rounded:   blendRounding(pp, nil, 0, loops, blendAt, profile, 0, setbackDelta, nil),
	}, freeform.NewFreeformWork())
	if err != nil {
		return Result{}, err
	}
	return Result{Body: body}, nil
}

// displacedChamfer is the chamfer arm of route P's displaced reading
// (agent-docs/modify-design.md Part B §4.4): a selection that classifies as
// lateral takes DisplacedLateralChamfer, and a cap edge or complete cap loop
// is SB1 (PD1).
func displacedChamfer(ctx context.Context, env topo.Env, pp prismrecord.Payload, caps PrismCaps, carriers SectionCarriers,
	sel string, edges []*topo.Edge, dmm, dDelta float64) (Result, error) {
	if straightPrismCapEdge(caps, edges) {
		return Result{}, carriers.refuse("PD1", `a cap edge of a displaced prism takes no exact blend`)
	}
	_, _, lateral, err := ClassifyChamferSelection(ctx, pp, caps, sel, edges)
	if err != nil {
		return Result{}, err
	}
	if !lateral {
		return Result{}, carriers.refuse("PD1", `a complete cap loop of a displaced prism takes no exact band`)
	}
	return DisplacedLateralChamfer(ctx, env, pp, carriers, sel, edges, dmm, dDelta)
}

// computeChamfer builds one section corner blend.
func computeChamfer(loop survey2d.CornerLoop, ci int, dA, dB float64) (*offset2d.Blend, error) {
	// This shared numeric tolerance handles nearly smooth or tiny corners; it
	// does not change the two setback distances requested by the caller.
	return offset2d.Chamfer(loop.Walks, ci, dA, dB, sectionaudit.Tolerance)
}

func straightPrismCapEdge(caps PrismCaps, edges []*topo.Edge) bool {
	// This special route handles one straight edge on an end face. A curved
	// edge or a selection of several edges needs another construction.
	if len(edges) != 1 {
		return false
	}
	if _, straight := edges[0].Curve.(surfacegeom.Line3); !straight {
		return false
	}
	// Find the cap by face membership, since an edge's adjacent faces need
	// not appear in a particular order.
	for _, face := range edges[0].Faces {
		if face == caps.Start || face == caps.End {
			return true
		}
	}
	return false
}
