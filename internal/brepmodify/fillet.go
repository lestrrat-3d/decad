package brepmodify

import (
	"context"
	"errors"
	"fmt"
	"strings"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/draftrecord"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/loftrecord"
	"github.com/lestrrat-3d/decad/internal/modifyselect"
	"github.com/lestrrat-3d/decad/internal/obliqueboss"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/prismpattern"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/retainedblend"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionaudit"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/sweeprecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// FilletCall is what Fillet hands the node-level fillet once it has resolved
// the options, the selector and the tangent chain: the selector's text for
// refusals, the selected edges, and the radius in millimetres with its
// conversion bound.
type FilletCall struct {
	Sel       string
	Edges     []*topo.Edge
	R, RDelta float64
	Hooks     Hooks
}

// Fillet builds the fillet of b from the receiver gates on. The result is not
// yet committed.
func Fillet(ctx context.Context, env topo.Env, b *topo.Body, call FilletCall) (Result, error) {
	sel, edges, rmm, rDelta, hooks := call.Sel, call.Edges, call.R, call.RDelta, call.Hooks
	ctx = proofbound.WithMemo(ctx) // one loop fillet reads each pole arc many times
	if err := RequireRimBlendProof(b); err != nil {
		return Result{}, err
	}
	if pp, ok := b.Payload.(prismrecord.Payload); ok && pp.InsetBlend {
		return Result{}, fmt.Errorf(`%w: a second blend on a rounded inset needs a new corner proof`, decaderr.ErrUnsupported)
	}
	// SX10: a capBlendPayload receiver is staged before the generic "not a
	// prism" refusal, so the more specific reason leads.
	if err := capblend.RequireNotReceiver(b.Payload, "fillets"); err != nil {
		return Result{}, err
	}
	if node, matched, err := DraftCircleRimFillet(ctx, env, b, edges, rmm, rDelta); matched || err != nil {
		return Result{Body: node}, err
	}
	if err := draftrecord.RequireNotReceiver(b.Payload, "fillets"); err != nil {
		return Result{}, err
	}
	edges = modifyselect.DropSeamEdges(b, edges)
	if bp, ok := b.Payload.(breprecord.Payload); ok {
		out, matched, err := RoundedBrepCapEdgeFillet(ctx, env, hooks, b, bp, edges, rmm, rDelta)
		if err != nil {
			return Result{}, err
		}
		if matched {
			return out, nil
		}
	}
	// A stacked shell's rounded cavity has no exact modify route; its faceted
	// view takes the retained edge blend (brep-modify §2.1).
	if out, matched, err := shellViewBlend(ctx, env, hooks, b, edges, nil,
		func(view *topo.Body, fp facetedrecord.Payload, edges []*topo.Edge, _ map[*topo.Edge]*topo.Face) (*topo.Body, bool, error) {
			return retainedblend.Fillet(ctx, env, view, fp, edges, rmm, rDelta)
		}); matched || err != nil {
		return Result{Body: out}, err
	}
	blend := BlendOp{
		Size: rmm, SizeDelta: rDelta, Even: rmm,
		Kind: blendKindFillet,
		Corner: func(loop survey2d.CornerLoop, _, ci int, _ *topo.Edge) (*offset2d.Blend, error) {
			return offset2d.Fillet(loop.Walks, ci, rmm, sectionaudit.Tolerance)
		},
		AtCorner: func(loop survey2d.CornerLoop, ci int, swap bool) (*offset2d.Blend, error) {
			return offset2d.FilletAtCorner(loop.Walks, ci, rmm, sectionaudit.Tolerance, swap)
		},
	}
	// The exact P8 front top edge takes a bounded cutter before the brep
	// receiver's SB7 curved-third-face refusal (modify-general §4.3c).
	// Other brep and stacked receivers take agent-docs/modify-design.md Part B §2.
	// A loop's fillet radius is both of route L's setbacks
	// (agent-docs/modify-design.md Part L §4).
	loopCall := Request{
		Op: "fillets",
		Admits: func(pp prismrecord.Payload, _ PrismCaps) error {
			return modifyselect.RequireLateral(ctx, pp, edges)
		},
		Sel: sel, Edges: edges, Blend: &blend, CurveName: hooks.CurveName,
		Loop:     &capblend.Setback{Dc: rmm, DcDelta: rDelta, Ds: rmm, DsDelta: rDelta},
		LoopKind: breprecord.BandFillet,
	}
	// A stacked or slab-cut BRep result whose selection the receiver
	// routes refuse takes the retained edge blend on its faceted view
	// (agent-docs/modify-design.md Part T T3). It runs after them, so every
	// selection they build keeps its result.
	viewBlend := func() (*topo.Body, bool, error) {
		if out, matched, err := sidePocketViewBlend(ctx, env, hooks, b, edges, nil,
			func(view *topo.Body, fp facetedrecord.Payload, edges []*topo.Edge, _ map[*topo.Edge]*topo.Face) (*topo.Body, bool, error) {
				return retainedblend.Fillet(ctx, env, view, fp, edges, rmm, rDelta)
			}); matched || err != nil {
			return out, matched, err
		}
		if out, matched, err := gridEdgeBlend(ctx, env, hooks, b, edges, rmm, rDelta, true); matched || err != nil {
			return out, matched, err
		}
		// The record proves the tangent corners of a root arc's ends
		// (agent-docs/boss-root-overflow-design.md §5.5.2).
		var tangent retainedblend.TangentEnds
		if bp, ok := b.Payload.(breprecord.Payload); ok {
			tangent = stackedTangentEnds(b, bp)
		}
		return stackedViewBlend(ctx, env, hooks, b, edges, nil,
			func(view *topo.Body, fp facetedrecord.Payload, edges []*topo.Edge, _ map[*topo.Edge]*topo.Face) (*topo.Body, bool, error) {
				return retainedblend.FilletTangent(ctx, env, view, fp, edges, rmm, rDelta, tangent)
			})
	}
	route, err := Receiver(ctx, env, b, loopCall)
	if err != nil {
		out, matched, viewErr := viewBlend()
		if !matched || viewErr != nil {
			// A second attempt reads each arc's strip over its own angle.
			narrowed := loopCall
			narrowed.Retry = true
			if again, againErr := Receiver(ctx, env, b, narrowed); againErr == nil && again.Body != nil {
				return Result{Body: again.Body}, nil
			}
			if ctxErr := ctx.Err(); ctxErr != nil {
				return Result{}, ctxErr
			}
		}
		if matched || viewErr != nil {
			return Result{Body: out}, viewErr
		}
		return Result{}, err
	}
	if route.Body != nil {
		return Result{Body: route.Body}, nil
	}

	// Reach RX2 (agent-docs/modify-design.md Part R §7): a quarter-turn rectangular
	// revolve also admits its one outer angular-cap radial rim.
	if rp, ok := b.Payload.(revolveplan.Payload); ok {
		if out, matched, err := RevolveCapRimFillet(ctx, env, b, rp, edges, rmm, rDelta); matched || err != nil {
			return Result{Body: out}, err
		}
		out, err := BlendRevolveJunctions(ctx, env, sel, edges, rp, blend)
		return Result{Body: out}, err
	}
	if out, matched, err := sweepEndRimBlend(ctx, env, sel, b, edges, rmm, rDelta, blend); matched || err != nil {
		return Result{Body: out}, err
	}
	if lp, ok := b.Payload.(loftrecord.Payload); ok {
		node, err := loftrecord.FilletStraight(ctx, env, sel,
			edges, lp, rmm)
		if err != nil {
			return Result{}, err
		}
		return Result{Body: node}, nil
	}
	if fp, ok := b.Payload.(facetedrecord.Payload); ok && fp.ObliqueBoss != nil {
		node, err := obliqueboss.FilletBoss(ctx, env, edges,
			fp.ObliqueBoss, rmm, rDelta)
		if err != nil {
			return Result{}, err
		}
		return Result{Body: node}, nil
	}
	if fp, ok := b.Payload.(facetedrecord.Payload); ok && fp.PrismUnionFillet != nil {
		// A retained source pair alone does not authenticate this selection.
		// Keep the ordinary S3 refusal and its complete edge context on a miss.
		if out, matched, err := PrismUnionFillet(ctx, env, hooks, b, edges, fp.PrismUnionFillet, rmm, rDelta); matched || err != nil {
			return Result{Body: out}, err
		}
		if out, matched, err := exteriorCollarFillet(ctx, env, hooks.Verified, b, edges, fp.PrismUnionFillet, rmm, rDelta); matched || err != nil {
			return Result{Body: out}, err
		}
	}
	if fp, ok := b.Payload.(facetedrecord.Payload); ok && fp.PrismPatternJoin != nil {
		out, err := prismpattern.FilletBody(ctx, env,
			b, edges, rmm, rDelta)
		if err != nil {
			return Result{}, err
		}
		return Result{Body: out}, nil
	}

	if _, ok := b.Payload.(facetedrecord.Payload); ok {
		fp, _, err := facetedrecord.SettledNear(ctx, b, facetedrecord.NearBlend(b, edges, rmm))
		if err != nil {
			return Result{}, err
		}
		// A cross hole's saddle mouth rebuilds both walls near it and joins
		// them by a proven pipe (agent-docs/modify-design.md Part E §4.10).
		if out, recognized, err := retainedblend.SaddleFillet(ctx, env, b, fp, edges, rmm, rDelta); recognized || err != nil {
			return Result{Body: out}, err
		}
		// A closed circular rim between two retained faces rebuilds the held
		// mesh near it (agent-docs/modify-design.md Part E). A selection it does
		// not recognize keeps the ordinary S3 refusal and its edge context.
		out, recognized, err := retainedblend.Fillet(ctx, env, b, fp, edges, rmm, rDelta)
		if recognized || err != nil {
			return Result{Body: out}, err
		}
	}

	// Stage 2 (§4): the receiver's payload class (S3), then every selected
	// edge is a lateral edge mapped to a section corner (S1).
	pp, ok := b.Payload.(prismrecord.Payload)
	// A one-span straight solid Sweep builds through prismrecord.Build and keeps
	// that exact reduction beside its path. Its original edges can be matched
	// against the reduction's corners without replacing the public selector.
	sweepReduction := false
	if reduction, admitted := sweeprecord.StraightPrismReduction(b.Payload); admitted {
		pp, ok = reduction, true
		sweepReduction = true
	}
	if route.Prism != nil {
		pp, ok = *route.Prism, true
	}
	// Route P's displaced reading (agent-docs/modify-design.md Part B §4.4)
	// fillets from the record's exact carriers instead of its displaced
	// section.
	if route.Carriers != nil {
		out, err := DisplacedLateralFillet(ctx, env, pp, *route.Carriers, sel, edges, rmm, rDelta)
		if err != nil {
			return viewBlendAfter(ctx, viewBlend, err)
		}
		return out, nil
	}
	if !ok {
		return Result{}, fmt.Errorf(`%w: this evaluator fillets a straight prism, its one-line Sweep reduction, a revolve, or a matching-section axial loft only%s; selector %s matched [%s]`,
			decaderr.ErrUnsupported, unreadNote(b.Payload, edges), sel, modifyselect.EdgesContext(edges))
	}
	// A displaced receiver whose carrier record is valid fillets its lateral
	// corners from the recorded carriers (agent-docs/prism-boolean-design.md Part K
	// §5); any other displaced receiver keeps the refusal.
	if (pp.SectionDelta != 0 || prismrecord.HasInset(pp) && rDelta == 0) && route.Prism == nil && !sweepReduction {
		cr, valid, err := prismrecord.BlendCarrierRecordOf(proofbound.NewWorkBudget(ctx), b)
		pp := pp
		if view, only := prismrecord.BlendView(b); only {
			pp = view
		}
		if err != nil {
			return Result{}, err
		}
		if valid {
			if prismrecord.HasInset(pp) && insetEndRim(b, edges) {
				return insetRimFillet(ctx, env, pp, cr, loopCall)
			}
			out, matched, err := CarrierLateralBlend(ctx, env, pp, cr, sel, edges, rmm, rDelta, true)
			if matched || err != nil {
				return out, err
			}
			if !prismrecord.HasInset(pp) {
				node, matched, err := DisplacedLoopBlend(ctx, env, pp, cr, loopCall)
				if matched || err != nil {
					return Result{Body: node}, err
				}
			}
		}
	}
	if err := pp.RequireExactSection("fillets"); err != nil {
		if route.Prism == nil && !sweepReduction {
			out, matched, viewErr := exactCarrierViewBlend(ctx, env, hooks, b, edges, nil,
				func(view *topo.Body, fp facetedrecord.Payload, edges []*topo.Edge, _ map[*topo.Edge]*topo.Face) (*topo.Body, bool, error) {
					return retainedblend.Fillet(ctx, env, view, fp, edges, rmm, rDelta)
				})
			if matched || viewErr != nil {
				return Result{Body: out}, viewErr
			}
		}
		return Result{}, err
	}

	budget := proofbound.NewWorkBudget(ctx)
	loops, err := offset2d.ProfileCornerLoopsBudget(budget, pp.Profile)
	if err != nil {
		return Result{}, err
	}
	// Which corners each loop gets a fillet at, and the fillet's blend data.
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
			if sweepReduction {
				if len(edges) != 1 {
					return Result{}, fmt.Errorf(`%w: a straight Sweep fillets one cap edge at a time; selector %s matched [%s]`,
						decaderr.ErrUnsupported, sel, modifyselect.EdgesContext(edges))
				}
				if !straightSweepCapEdge(e) {
					return Result{}, fmt.Errorf(`%w: %s is not a cap edge of the straight Sweep`,
						decaderr.ErrUnsupported, modifyselect.EdgeContext(ei, e))
				}
				// The one-line Sweep was built from pp. Route E matches this
				// published edge to that exact prism's face view, then checks the
				// material wedge before rewriting either end face.
				bp, err := breprecord.OfPrism(pp)
				if err != nil {
					return Result{}, err
				}
				if err := breprecord.RequireExactSection(bp, loopCall.Op); err != nil {
					return Result{}, err
				}
				node, err := BlendEdges(ctx, env, bp, loopCall)
				if err != nil {
					return Result{}, err
				}
				return Result{Body: node}, nil
			}
			// RF3 (agent-docs/modify-design.md Part L §3): a cap edge sends the
			// prism through its brep face view. Route E, L or V then reads the
			// whole selection (agent-docs/modify-design.md Part V §2).
			if original, ok := b.Payload.(prismrecord.Payload); ok {
				if out, recognized, err := ObliqueCapEdgeFillet(ctx, env, hooks, b, original, edges, rmm, rDelta); recognized {
					return out, err
				}
			}
			node, err := PrismFaceViewBlend(ctx, env, pp, loopCall)
			if err != nil {
				return Result{}, err
			}
			return Result{Body: node}, nil
		}
		matched = append(matched, modifyselect.NewMatchedCorner(ei, e, li, ci, loops[li]))
		blendAt[li][ci] = nil // marked; the blend is computed in stage 3
	}

	// Stage 3 (§4): the construction's own gates, per corner — S4 (a corner
	// exists) then S5 (a blend of that radius exists).
	for _, corner := range matched {
		if err := survey2d.WallBudgetStep(budget); err != nil {
			return Result{}, err
		}
		cb, err := offset2d.Fillet(loops[corner.Loop].Walks, corner.Corner, rmm, sectionaudit.Tolerance)
		if err != nil {
			return Result{}, fmt.Errorf(`%w; selector %s, %s`, err, sel, corner)
		}
		blendAt[corner.Loop][corner.Corner] = cb
	}

	// The rewritten section, and the fillet arcs' (loop, segment) indices.
	profile, filletArcs, err := offset2d.RewriteProfileBudget(budget, pp.Profile, loops, blendAt)
	if err != nil {
		return Result{}, err
	}

	// Stage 4 (§4/§5): the audit of the rewritten profile — S8, S6, S7, S9.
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
	// placement) re-mints its own fillet(i,j) roles; evalPrism applies them.
	// The rewritten section is a NEW record no preflight has seen, so the build
	// opens its one counter here (agent-docs/spline-design.md §5.2).
	// A section rewrite is a change of the SECTION: both sweep levels come
	// through unchanged, and so does each one's own axial displacement.
	body, err := prismrecord.Build(ctx, env, prismrecord.Payload{
		Profile:   profile,
		Frame:     pp.Frame,
		Z0:        pp.Z0,
		Z1:        pp.Z1,
		Z0Delta:   pp.Z0Delta,
		Z1Delta:   pp.Z1Delta,
		Xform:     pp.Xform,
		BlendSegs: filletArcs,
		BlendKind: blendKindFillet,
		Rounded:   blendRounding(pp, nil, 0, loops, blendAt, profile, rmm, rDelta, nil),
	}, freeform.NewFreeformWork())
	if err != nil {
		return Result{}, err
	}
	return Result{Body: body}, nil
}

// straightSweepCapEdge checks the public role pair before the stored prism's
// face view matches the selected geometry. A one-line Sweep renames only its
// swept walls to side(0,loop,segment); its two cap roles are unchanged.
func straightSweepCapEdge(edge *topo.Edge) bool {
	facing := edge.Faces
	if len(facing) != 2 {
		return false
	}
	capRole, wallRole := false, false
	for _, face := range facing {
		for _, origin := range face.Origins {
			switch {
			case origin.Role == provenance.RoleCapStart || origin.Role == provenance.RoleCapEnd:
				capRole = true
			case strings.HasPrefix(origin.Role, "side(0,"):
				wallRole = true
			}
		}
	}
	return capRole && wallRole
}

// unreadNote is the retained-blend condition appended to the generic refusal of
// a mesh Boolean result: "; " and the first selected edge no retained class
// reads, from the face tags alone. It is empty for any other payload.
func unreadNote(payload any, edges []*topo.Edge) string {
	if _, ok := payload.(facetedrecord.Payload); !ok {
		return ""
	}
	if why := retainedblend.Unread(edges); why != "" {
		return "; " + why
	}
	return ""
}

// sweepEndRimBlend blends the end rims of a round composite Sweep whose end runs are straight
// (agent-docs/sweep-design.md §20).
func sweepEndRimBlend(ctx context.Context, env topo.Env, sel string, b *topo.Body, edges []*topo.Edge,
	size, sizeDelta float64, op BlendOp) (*topo.Body, bool, error) {
	return sweeprecord.BlendEndRims(ctx, env, b, edges, size, sizeDelta,
		func(_ *topo.Body, rp revolveplan.Payload, rim *topo.Edge) (*topo.Body, error) {
			return BlendRevolveJunctions(ctx, env, sel, []*topo.Edge{rim}, rp, op)
		})
}
