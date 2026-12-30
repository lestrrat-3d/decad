package prismcells

import (
	"context"
	"errors"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/sketch"
)

// This file implements agent-docs/prism-boolean-design.md §4.2's clean sub-case for
// Cut and Intersect: the structural whole-loop match against BuildScene's
// own tag map, after AdmitPairBudget's G1-G4 admission and work-budget gates.
// The selected profile needs no assembly or §6 build-time audit: it is one s.Profiles() result
// taken verbatim, so §5's authentication claim 1 (every individual segment is
// authentic) already covers claim 2 (the assembly is correct) entirely.
// Intersect records the selected private-scene profile directly; Cut also
// authenticates it against a fresh scene snapshot. When this search is
// unresolved, ResolveAndBuildCut/Intersect call payload_resolve.go's
// edge-orientation classifier before giving up. A pair whose operands'
// boundaries genuinely cross reaches that
// classifier, not straight to the mesh path; only what NEITHER path resolves
// falls through unresolved (§4.4).
//
// A structurally-matched loop's every edge is Whole (§4.2's own match
// condition), so the matched profile carries no cut charge (§7's δ_cut) —
// but a consumed source segment whose OWN recorded range already narrows its
// natural domain still entered BuildScene's private scene at a walked
// endpoint the boolean computed, and that charge (§7's δ_walk,
// WalkChargeOf) composes into both ops' own sectionDelta
// here, exactly as it does on Union's own merge path. A scene with a split
// boundary never matches (some entity is not whole), so it reaches the
// crossing sub-case, which charges its crossings (A6).

// ResolveAndBuildCut runs Cut's clean-nesting structural match (§4.2)
// first and, once it finds a unique candidate, authenticates it and builds
// §7's exactness. There is no §6 audit on this path (§6 audits Union's
// merge; §5 states the clean-nesting claim needs no second proof — the
// candidate is one s.Profiles() result taken verbatim, so §5's authentication
// claim 1 already covers claim 2 entirely). When the clean-nesting search
// comes back unresolved, this tries internal/prismcells/payload_resolve.go's
// edge-orientation classifier before giving up.
func ResolveAndBuildCut(ctx context.Context, budget *proofbound.WorkBudget, target, tool prismrecord.Payload, reexpress *Reexpression) (prismrecord.Payload, bool, error) {
	result, ok, err := resolveAndBuildNestedCut(ctx, budget, target, tool, reexpress)
	if err != nil || ok {
		return result, ok, err
	}
	// §4.2's crossing sub-case (ResolveAndBuildCutCrossing): the tool's
	// boundary genuinely crosses the target's, rather than leaving both
	// operands' loops untouched.
	result, ok, err = ResolveAndBuildCutCrossing(ctx, budget, target, tool, reexpress)
	if err != nil || ok {
		return result, ok, err
	}
	return widenedCut(budget, target, tool, reexpress)
}

// resolveAndBuildNestedCut is ResolveAndBuildCut without the crossing sub-case.
func resolveAndBuildNestedCut(ctx context.Context, budget *proofbound.WorkBudget, target, tool prismrecord.Payload, reexpress *Reexpression) (prismrecord.Payload, bool, error) {
	s, profiles, tags, sceneDelta, err := CutCells(ctx, budget, target.Profile, tool.Profile, reexpress)
	if err != nil {
		return prismrecord.Payload{}, false, err
	}
	match, resolved, err := MatchCut(budget, tags, profiles, len(target.Profile.Holes))
	if err != nil {
		return prismrecord.Payload{}, false, err
	}
	if !resolved && len(target.Profile.Holes) != 0 {
		// A tool that encloses holes of the target takes their place: the cell
		// outside the tool is the whole result.
		enclosing, found, err := MatchEnclosingCut(budget, tags, profiles, len(target.Profile.Holes))
		// Sketch can report a cell of this match invalid where the tool's curve
		// runs within its tolerance of an enclosed hole. That is a miss here.
		if errors.Is(err, decaderr.ErrUnsupported) && !IsWorkLimit(err) {
			err, found = nil, false
		}
		if err != nil {
			return prismrecord.Payload{}, false, err
		}
		match, resolved = enclosing.Outside, found
	}
	if !resolved {
		return prismrecord.Payload{}, false, nil
	}

	// Point of no return (§3.4): every further problem is a genuine refusal
	// (RB8 below). The matched profile is authenticated verbatim through the
	// existing public seam — no new authentication code (§5).
	profile, err := RecordProfileContext(ctx, s, match)
	if err != nil {
		return prismrecord.Payload{}, false, err
	}
	result := prismrecord.Payload{
		Profile: profile,
		// The record carries the TARGET's own frame/xform (operand A's — the
		// private scene's own reference plane, §4.1). The scene's returned
		// PlaneRecord describes that private scene's own world-XY plane, not
		// the body's; using it here would silently swap the result onto the
		// wrong plane, so it is discarded.
		Frame: target.Frame,
		Xform: target.Xform,
		// §3.2's Cut row: the result's z-interval is the target's own,
		// unchanged — the tool removes material across the target's full
		// height, never narrows it.
		Z0:      target.Z0,
		Z1:      target.Z1,
		Z0Delta: target.Z0Delta,
		Z1Delta: target.Z1Delta,
		// The levels are the target's own, so they keep what they denote
		// (agent-docs/prism-boolean-design.md Part S §2.1).
		Z0Denoted: target.Z0Denoted,
		Z1Denoted: target.Z1Denoted,
		// §7/Task 4.4: every matched edge is whole, so the cut charge is
		// zero — there is no fresh cut parameter to charge at all. What
		// remains is the same formula PR1's Union path uses for its own
		// re-expression and prior-displacement terms (now including each
		// operand's own walk charge), with the (already zero) cut term
		// omitted rather than added back in.
		SectionDelta: max(
			proofbound.AbsSumUpper(target.SectionDelta, sceneDelta.A),
			proofbound.AbsSumUpper(tool.SectionDelta, sceneDelta.B, reexpress.Delta),
		),
	}
	// The matched cell keeps the target's own loops whole, so a displaced
	// tool leaves the target's exact carriers exact (§7, "Exact carriers").
	if result.ExactCarriers, err = prismrecord.ListExactCarriers(budget, result, target); err != nil {
		return prismrecord.Payload{}, false, err
	}
	// A displaced wall must not reach the tool: the scene reads held sections
	// (agent-docs/prism-boolean-design.md Part S §7, "Displaced operands").
	displaced := proofbound.AbsSumUpper(target.SectionDelta, sceneDelta.A, tool.SectionDelta, sceneDelta.B, reexpress.Delta)
	if free, err := toolHoleClear(budget, tags, match, profile, target.Profile, displaced); err != nil || !free {
		return prismrecord.Payload{}, false, err
	}
	// A displaced target with a valid carrier record keeps one through a
	// clean-nesting Cut (agent-docs/prism-boolean-design.md Part K §5.4); any failed
	// condition leaves the result with no record.
	cr, raised, ok, err := CleanCutRecord(budget, CutRecordInput{
		Target: target, Tool: tool, Reexpress: reexpress, SceneDelta: sceneDelta,
		Match: match, Tags: tags, Profile: profile, SectionDelta: result.SectionDelta,
		Apart: func(tr prismrecord.CarrierRecord, h func(loop, seg int) float64) (bool, error) {
			return cutToolApart(budget, target, tool, tr, sceneDelta)
		},
	})
	if err != nil {
		return prismrecord.Payload{}, false, err
	}
	if ok {
		result.SectionDelta, cr.SectionDelta = raised, raised
		result.Carriers = cr
	}
	return result, true, nil
}

// ResolveAndBuildIntersect runs Intersect's clean-nesting structural
// match (§4.2) in both directions first and, once it finds the unique nested
// operand, records its unchanged region from the private scene and builds
// §7's exactness.
// There is no §6 audit on this path, for the same reason as Cut's. When
// neither direction matches, this tries internal/prismcells/payload_resolve.go's
// edge-orientation classifier before giving up.
func ResolveAndBuildIntersect(ctx context.Context, budget *proofbound.WorkBudget, pa, pb prismrecord.Payload, reexpress *Reexpression) (prismrecord.Payload, bool, error) {
	_, match, sceneDelta, nestedIsB, resolved, err := ResolveIntersect(ctx, budget, pa.Profile, pb.Profile, reexpress)
	if err != nil {
		return prismrecord.Payload{}, false, err
	}
	if !resolved {
		// §4.2's crossing sub-case (ResolveAndBuildIntersectCrossing): a
		// general-position overlap, rather than one operand's boundary
		// leaving the other's fully untouched.
		result, ok, err := ResolveAndBuildIntersectCrossing(ctx, budget, pa, pb, reexpress)
		return result, ok, err
	}

	profile, err := RecordArrangedProfileContext(ctx, match)
	if err != nil {
		return prismrecord.Payload{}, false, err
	}

	// §3.2's Intersect row, after G5's exact shift (prismplacement.ZShift) is applied
	// to B's own recorded interval. Each result endpoint is A's own recorded
	// float, or B's shifted endpoint rounded once with that rounding charged
	// (prismplacement.IntersectLowerEnd and IntersectUpperEnd). The end keeps
	// the winner's displacement unless the loser's range reaches past the
	// winner's, or the two tie; then it takes the larger of both.
	pbZ0, pbZ1 := prismplacement.AdmittedShiftedInterval(pa.PlacementOperand(), pb.PlacementOperand())
	z0, z0Delta := prismplacement.IntersectLowerEnd(pa.Z0, pa.Z0Delta, pbZ0, pb.Z0Delta)
	z1, z1Delta := prismplacement.IntersectUpperEnd(pa.Z1, pa.Z1Delta, pbZ1, pb.Z1Delta)

	// §7/Task 4.4: the record traces to the NESTED operand alone, so only
	// that operand's own displacement term (now including its own walk
	// charge) reaches the result — never the max of both, which would be
	// conservative where the code already knows which operand's coordinates
	// it took.
	sectionDelta := proofbound.AbsSumUpper(pa.SectionDelta, sceneDelta.A)
	if nestedIsB {
		sectionDelta = proofbound.AbsSumUpper(pb.SectionDelta, sceneDelta.B, reexpress.Delta)
	}

	result := prismrecord.Payload{
		Profile: profile,
		// The private scene's reference plane is always operand A's (§4.1),
		// regardless of which operand turned out to be nested — B's own
		// coordinates, when they are the ones that survive, already live in
		// A's frame through the scene's re-expression.
		Frame:        pa.Frame,
		Xform:        pa.Xform,
		Z0:           z0,
		Z1:           z1,
		Z0Delta:      z0Delta,
		Z1Delta:      z1Delta,
		SectionDelta: sectionDelta,
	}
	return result, true, nil
}

// toolHoleClear reports whether the tool's own hole of profile, recorded from
// match, keeps clear of every loop of target by more than displaced, the loops
// the tool encloses among them. Exact sections need no clearance.
func toolHoleClear(budget *proofbound.WorkBudget, tags map[sketch.Entity]Origin, match *sketch.Profile,
	profile, target momentinput.Profile, displaced float64) (bool, error) {
	if displaced == 0 {
		return true, nil
	}
	tool, err := LoopEntitySet(budget, tags, true, -1)
	if err != nil {
		return false, err
	}
	for i, hole := range match.Holes {
		own, err := LoopMatchesOrigin(budget, hole, tool)
		if err != nil {
			return false, err
		}
		if own && i < len(profile.Holes) {
			loops := append([]momentinput.LoopRecord{target.Outer}, target.Holes...)
			return LoopsClear(budget, profile.Holes[i], loops, displaced)
		}
	}
	return false, nil
}
