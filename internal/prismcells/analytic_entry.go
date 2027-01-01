package prismcells

import (
	"context"
	"errors"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// This file is agent-docs/prism-boolean-design.md's analytic reduction of
// Union/Cut/Intersect over co-directional straight prisms on one plane or on
// shared-axis offset planes, routed entirely through sketch (§4) rather than
// through the mesh boolean (evaluator-design §9). The entry gate (§3) is reject-only and never
// surfaces an error on a miss. A Cut can still prove its sections disjoint
// after a coplanarity miss (§3.1). Where either input
// carries a section displacement, a consumed source segment's own walk
// computed a coordinate (§7's δ_walk, WalkChargeOf), or B's re-expression is
// nonidentity, every crossing the arrangement cuts can amplify that
// displacement by 1/sin θ, and agent-docs/prism-boolean-design.md Part G §3 A6 charges
// it (SceneDelta.ChargeCrossings, CrossingCharge). Such a
// pair never refuses: a crossing too close to tangent to bound, or any later
// analytic failure, sends it to the mesh path (AmplifiedFallback). Every cut also charges the cut
// parameters' OWN rounding into the result's section displacement (§7,
// CutDelta) — a merged section built from fragments is never
// exact, whatever the operands were. A
// consumed source segment whose own recorded range is narrower than its
// natural domain enters the private scene at a WALKED endpoint the boolean
// itself computed (BuildScene's own doc comment) rather than at the
// record's own coordinate, and that computed endpoint is charged too — a
// trimmed circular carrier (ArcSeg/CircleSeg) moves by more than a
// coordinate displacement can state, so this file refuses that pair before
// building the scene at all rather than under-charge it
// (ProfileHasTrimmedCircularSource). Only once §4.2's remaining
// resolution finds a unique candidate does a further problem become a
// genuine, typed refusal (§3.4, §9) rather than a reroute to the mesh path.
//
// Union's resolution (§4.2) is the hole-free select-all/merge/chain path: the
// candidate is assembled from every returned cell, and §6's audit re-proves
// the assembly the same way every modify op re-checks its own rewrite. It
// uses Merge — the same chain/merge
// tail the crossing sub-case below reuses over its own, narrower cell
// selection. Cut/Intersect's clean-nesting structural match (§4.2's "clean"
// sub-case) is internal/prismcells/payload_nesting.go — see that file's own header for why
// it needs no assembly and no §6 audit. This file owns shared G1-G4
// admission and the work-budget cap; BuildScene owns scene construction.
//
// Cut/Intersect's crossing sub-case — genuine boundary contact, not clean
// nesting — is internal/prismcells/payload_resolve.go: §4.2's edge-orientation
// propagation over hole-free operands, dispatched by
// ResolveAndBuildCut/Intersect once the
// clean-nesting search comes back unresolved. It does not yet identify a
// coincident carrier shared under only one operand's entity (§4.2's own
// further extension) or admit a holed operand past what G6 already allows
// for Cut's target; either miss is silent fallback, never a refusal, so a
// pair needing them still reaches the mesh path exactly as before this
// increment. A pair whose operands' boundaries genuinely cross and whose
// membership this propagation cannot reach falls through to TryAnalytic
// returning ok=false, err=nil, exactly like any other unresolved topology
// (§4.4).

// TryAnalytic attempts the analytic reduction for op. ok=false (err
// always nil in that case) means "not admitted" per §3.1/§3.4: the caller
// MUST fall back to the unchanged mesh path with no error surfaced. A
// non-nil err means the bounded analytic resolution reached a genuine
// refusal (§3.4), and the caller MUST propagate it rather than reroute to
// the mesh path. A pair whose cuts carry an amplified displacement never
// refuses: it falls back (AmplifiedFallback).
//
// G1-G4 (AdmitPairBudget) and the work cap are shared, unchanged, by
// every op; G5 and G6 (§3.1) and the resolution path (§4.2) are op-specific,
// per §3.2's table. prismboolean.Try calls it after its holed Intersect
// route misses.
func TryAnalytic(ctx context.Context, op meshbool.OperationKind, a, b topo.Payload) (prismrecord.Payload, bool, error) {
	result, ok, err := tryAnalytic(ctx, op, a, b)
	// A record is minted by its producer (agent-docs/prism-boolean-design.md Part K
	// §3.4). A result that carries an operand's own record by pointer passed
	// it through with no proof that it denotes the operand's section, so it
	// keeps none.
	for _, operand := range []topo.Payload{a, b} {
		if pp, isPrism := operand.(prismrecord.Payload); isPrism && pp.Carriers != nil && result.Carriers == pp.Carriers {
			result.Carriers = nil
		}
	}
	if err != nil && ctx.Err() == nil && LevelsNeedSharedMotion(ctx, op, a, b) {
		// Only the shared motion admitted this pair. Without it the mesh path
		// takes the pair, so no refusal here may replace that answer.
		return prismrecord.Payload{}, false, nil
	}
	return result, ok, err
}

// LevelsNeedSharedMotion reports that TryAnalytic's level gate holds for the
// pair only by the record of a motion both operands share. Such a pair takes
// the mesh path wherever the prism route or the build of its result refuses.
// Under carried work (proofbound.WithWork) no pair reads the record: a trial
// that falls back would spend what the mesh path needs.
func LevelsNeedSharedMotion(ctx context.Context, op meshbool.OperationKind, a, b topo.Payload) bool {
	pa, okA := a.(prismrecord.Payload)
	pb, okB := b.(prismrecord.Payload)
	if !okA || !okB || proofbound.CarriedWork(ctx) != nil {
		return false
	}
	oa, ob := pa.PlacementOperand(), pb.PlacementOperand()
	switch op {
	case meshbool.OpUnion:
		return !prismplacement.UnionZIntervalMatches(oa, ob) && prismplacement.UnionZIntervalMatchesShared(oa, ob)
	case meshbool.OpCut:
		return !prismplacement.CutZIntervalSpans(oa, ob) && prismplacement.CutZIntervalSpansShared(oa, ob)
	}
	return false
}

func tryAnalytic(ctx context.Context, op meshbool.OperationKind, a, b topo.Payload) (prismrecord.Payload, bool, error) {
	if op == meshbool.OpIntersect {
		budget, pa, pb, reexpress, ok, err := AdmitIntersectPair(ctx, a, b)
		if err != nil {
			return prismrecord.Payload{}, false, err
		}
		if !ok {
			return prismrecord.Payload{}, false, nil
		}
		return ResolveAndBuildIntersect(ctx, budget, pa, pb, reexpress)
	}

	budget := proofbound.NewWorkBudget(ctx) // §10: one counter for the whole attempt
	if err := budget.Err(); err != nil {
		return prismrecord.Payload{}, false, err
	}
	pa, pb, admission, err := admitPair(budget, op, a, b) // G1-G4
	if err != nil {
		return prismrecord.Payload{}, false, err
	}
	if admission != pairAdmitted {
		// A strict transverse gap separates the full sweeps at any
		// axial offset. No scene or assembled boundary is involved.
		if op == meshbool.OpCut && admission == pairCoplanarityMiss {
			unchanged, err := optionalCertifiedDisjointCut(ctx, budget, pa, pb)
			if err != nil {
				return prismrecord.Payload{}, false, err
			}
			if unchanged {
				return unchangedCutPayload(pa), true, nil
			}
		}
		if op == meshbool.OpCut && admission == pairAxisCertificateMiss {
			return movedHoleCut(ctx, budget, pa, pb)
		}
		return prismrecord.Payload{}, false, nil
	}

	// A trimmed circular carrier (ArcSeg/CircleSeg) enters the private scene
	// through two cos/sin-COMPUTED points, so its rebuilt carrier's radius and
	// sweep both move, not merely its endpoints — a displacement
	// proofbound.WalkEndpointAllow's plain coordinate charge does not state. Rather than
	// publish an under-charged bound for it, the pair is refused before the
	// scene is even built, the same silent-fallback shape the entry gate
	// above already uses (§3.4).
	trimmedCircular, err := ProfileHasTrimmedCircularSource(budget, pa.Profile.Outer, pa.Profile.Holes)
	if err != nil {
		return prismrecord.Payload{}, false, err
	}
	if !trimmedCircular {
		if trimmedCircular, err = ProfileHasTrimmedCircularSource(budget, pb.Profile.Outer, pb.Profile.Holes); err != nil {
			return prismrecord.Payload{}, false, err
		}
	}
	if trimmedCircular {
		return prismrecord.Payload{}, false, nil
	}

	switch op {
	case meshbool.OpUnion:
		if len(pa.Profile.Holes) != 0 || len(pb.Profile.Holes) != 0 { // G6: both hole-free
			return prismrecord.Payload{}, false, nil
		}
		if !prismplacement.UnionZIntervalMatches(pa.PlacementOperand(), pb.PlacementOperand()) && // G5
			!LevelsNeedSharedMotion(ctx, op, pa, pb) {
			return prismrecord.Payload{}, false, nil
		}
	case meshbool.OpCut:
		if len(pb.Profile.Holes) != 0 { // G6: the TOOL must be hole-free; the target's own holes carry through
			return prismrecord.Payload{}, false, nil
		}
		if !prismplacement.CutZIntervalSpans(pa.PlacementOperand(), pb.PlacementOperand()) && // G5, §3.2's Cut row
			!LevelsNeedSharedMotion(ctx, op, pa, pb) {
			return prismrecord.Payload{}, false, nil
		}
	default:
		// No other op reaches this evaluator through performBoolean's dispatch
		// (meshbool.OpIntersect is handled above, before this shared preamble runs).
		return prismrecord.Payload{}, false, nil
	}

	overCap := func(segments int) error {
		return WithWorkLimit(fmt.Errorf(
			`%w: the analytic %s scene charges at least %d arranger segments against this evaluator's cap of %d (each line costs 1, each circle or arc up to 256 by its turn); combine the sections into one profile instead of applying this op once per feature, or accept the mesh path by making the pair non-coplanar`,
			decaderr.ErrUnsupported, op, segments, MaxArrangementSegments), segments)
	}
	// A Cut reads the cap in NearCutTarget: over it, the holes near the tool
	// may still be arranged alone.
	if op == meshbool.OpUnion {
		segments, withinCap, err := RegionsWithinWorkCap(budget, pa.Profile, pb.Profile)
		if err != nil {
			return prismrecord.Payload{}, false, err
		}
		if !withinCap {
			return prismrecord.Payload{}, false, overCap(segments)
		}
	}

	reexpress, err := NewChargedReexpression(budget, pa, pb)
	if err != nil {
		return prismrecord.Payload{}, false, err
	}

	if op == meshbool.OpUnion {
		return ResolveAndBuildUnion(ctx, budget, pa, pb, reexpress)
	}
	near, far, segments, ok, err := NearCutTarget(budget, pa, pb, reexpress)
	if err != nil {
		return prismrecord.Payload{}, false, err
	}
	if !ok {
		return prismrecord.Payload{}, false, overCap(segments)
	}
	// Set only now: NearCutTarget boxes the tool from corners that no proof covers, so its pruning keeps the allowance.
	reexpress.unrounded = reexpress.exact
	result, ok, err := ResolveAndBuildCut(ctx, budget, near, pb, reexpress)
	if err != nil || !ok || len(far) == 0 {
		return result, ok, err
	}
	result, err = restoreFarHoles(budget, result, pa, far)
	return result, err == nil, err
}

// movedHoleCut cuts a round tool that a translation along the sweep placed, where
// the tool leaves one whole hole through the target
// (agent-docs/prism-boolean-design.md §3.1, "Moved hole tool"). G3's placed axis
// makes the section map the identity, so an undisplaced pair records an
// undisplaced section unless a trimmed source segment charges its walk; that
// charge misses, because Fillet and ScaledAt refuse a displaced section where
// they accept the mesh result. A tool of any other section, or one that crosses
// or touches a target wall, misses too, and so does every refusal: the mesh path
// can build those pairs.
func movedHoleCut(ctx context.Context, budget *proofbound.WorkBudget, target, tool prismrecord.Payload) (prismrecord.Payload, bool, error) {
	if _, round := wholeCircleLoop(tool.Profile.Outer); !round || len(tool.Profile.Holes) != 0 ||
		target.SectionDelta != 0 || tool.SectionDelta != 0 ||
		!prismplacement.CutZIntervalSpans(target.PlacementOperand(), tool.PlacementOperand()) {
		return prismrecord.Payload{}, false, nil
	}
	trimmed, err := ProfileHasTrimmedCircularSource(budget, target.Profile.Outer, target.Profile.Holes)
	if err != nil || trimmed {
		return prismrecord.Payload{}, false, err
	}
	reexpress := &Reexpression{Identity: true}
	near, far, _, ok, err := NearCutTarget(budget, target, tool, reexpress)
	if err != nil || !ok {
		return prismrecord.Payload{}, false, err
	}
	result, ok, err := resolveAndBuildNestedCut(ctx, budget, near, tool, reexpress)
	if err == nil && ok && len(far) != 0 {
		result, err = restoreFarHoles(budget, result, target, far)
	}
	if errors.Is(err, decaderr.ErrUnsupported) {
		return prismrecord.Payload{}, false, ctx.Err()
	}
	if err != nil || !ok || result.SectionDelta != 0 {
		return prismrecord.Payload{}, false, err
	}
	return result, true, nil
}

// AdmitIntersectPair runs Intersect's own per-op preamble from
// TryAnalytic — G1-G4 (AdmitPairBudget), the trimmed-circular
// refusal (ProfileHasTrimmedCircularSource) on both operands, G6's
// hole-free arms, G5's Intersect z-interval overlap
// (prismplacement.IntersectZIntervalOverlaps), the arrangement work cap
// (RegionsWithinWorkCap), and the operand re-expression
// (NewReexpression) — shared by TryAnalytic's meshbool.OpIntersect arm
// (agent-docs/prism-boolean-design.md §4.5's "Entry" paragraph) so a second caller
// can share it unchanged rather than duplicate it: TryAnalytic's own
// meshbool.OpIntersect case above, and §4.5's overlap-area reading
// (prismcells.OverlapVolume). Every gate below keeps its order.
//
// ok=false (err always nil in that case) means "not admitted" (§3.1/§3.4):
// every miss above is silent fallback, exactly as TryAnalytic's own
// contract states. A non-nil err is RB7 (§9, the arrangement work cap — the
// one preamble refusal that is a genuine error, not a silent miss) or ctx
// cancellation.
// AdmitIntersectPair returns Intersect admission and its shared work budget.
func AdmitIntersectPair(ctx context.Context, a, b topo.Payload) (budget *proofbound.WorkBudget, pa, pb prismrecord.Payload, reexpress *Reexpression, ok bool, err error) {
	budget, pa, pb, reexpress, _, ok, err = admitIntersect(ctx, a, b, false)
	return budget, pa, pb, reexpress, ok, err
}

// admitIntersect is AdmitIntersectPair that also returns B's exact axial shift. parallel, which only the read-only overlap
// reading sets, also admits a pair that misses G3 alone and whose sections lie on parallel planes
// (prismplacement.ParallelShift).
func admitIntersect(ctx context.Context, a, b topo.Payload, parallel bool) (*proofbound.WorkBudget, prismrecord.Payload, prismrecord.Payload, *Reexpression, *big.Rat, bool, error) {
	budget := proofbound.NewWorkBudget(ctx) // §10: one counter for the whole attempt
	if err := budget.Err(); err != nil {
		return nil, prismrecord.Payload{}, prismrecord.Payload{}, nil, nil, false, err
	}
	pa, pb, admission, err := admitPair(budget, meshbool.OpIntersect, a, b) // G1-G4
	if err != nil {
		return nil, prismrecord.Payload{}, prismrecord.Payload{}, nil, nil, false, err
	}
	var shift *big.Rat
	switch {
	case admission == pairAdmitted:
		shift = prismplacement.ZShift(pa.PlacementOperand(), pb.PlacementOperand())
	case parallel && admission == pairCoplanarityMiss:
		shift, _ = prismplacement.ParallelShift(pa.PlacementOperand(), pb.PlacementOperand())
	}
	if shift == nil {
		return nil, prismrecord.Payload{}, prismrecord.Payload{}, nil, nil, false, nil
	}

	trimmedCircular, err := ProfileHasTrimmedCircularSource(budget, pa.Profile.Outer, pa.Profile.Holes)
	if err != nil {
		return nil, prismrecord.Payload{}, prismrecord.Payload{}, nil, nil, false, err
	}
	if !trimmedCircular {
		if trimmedCircular, err = ProfileHasTrimmedCircularSource(budget, pb.Profile.Outer, pb.Profile.Holes); err != nil {
			return nil, prismrecord.Payload{}, prismrecord.Payload{}, nil, nil, false, err
		}
	}
	if trimmedCircular {
		return nil, prismrecord.Payload{}, prismrecord.Payload{}, nil, nil, false, nil
	}

	if len(pa.Profile.Holes) != 0 || len(pb.Profile.Holes) != 0 { // G6: both hole-free (§4.4's multi-lump row is why)
		return nil, prismrecord.Payload{}, prismrecord.Payload{}, nil, nil, false, nil
	}
	if !prismplacement.IntersectZIntervalOverlapsBy(pa.PlacementOperand(), pb.PlacementOperand(), shift) { // G5
		return nil, prismrecord.Payload{}, prismrecord.Payload{}, nil, nil, false, nil
	}

	segments, withinCap, err := RegionsWithinWorkCap(budget, pa.Profile, pb.Profile)
	if err != nil {
		return nil, prismrecord.Payload{}, prismrecord.Payload{}, nil, nil, false, err
	}
	if !withinCap {
		return nil, prismrecord.Payload{}, prismrecord.Payload{}, nil, nil, false, WithWorkLimit(fmt.Errorf(
			`%w: the analytic %s scene charges at least %d arranger segments against this evaluator's cap of %d (each line costs 1, each circle or arc up to 256 by its turn); combine the sections into one profile instead of applying this op once per feature, or accept the mesh path by making the pair non-coplanar`,
			decaderr.ErrUnsupported, meshbool.OpIntersect, segments, MaxArrangementSegments), segments)
	}

	reexpress, err := NewChargedReexpression(budget, pa, pb)
	if err != nil {
		return nil, prismrecord.Payload{}, prismrecord.Payload{}, nil, nil, false, err
	}
	return budget, pa, pb, reexpress, shift, true, nil
}

// AdmitPairBudget checks G1 (both operands a prismrecord.Payload), G3 (the composed
// world normals are bit-identical and the two planes share one sweep axis,
// exactly) and G4 (every segment of both records is line/circle/arc) — §3.1.
// A reflected placement is no gate (agent-docs/prism-boolean-design.md Part G §3 A4):
// G3 reads each world normal through ApplyDir, which maps a reflection's
// sweep direction like any other, and BuildScene re-winds operand B's
// record when the composed relative map is a reflection
// (Reexpression.Rewind). Two operands reflected by one placement share
// it in G3's shared-axis arm and need no re-expression.
//
// G3 has a coplanar arm and two shared-axis arms. SharedAxisOf needs equal
// stored transform bases and frame U/V, and proves the composed-origin offset
// lies exactly along the transformed frame normal. The coplanar arm needs the
// float dot product of the world origin difference with the world normal to
// be the literal zero. Every
// comparison is ordinary Go == on the stored r3.Vec/float64 values (the
// design's "bit-identical" / "the literal zero") or exact dyadic arithmetic:
// Go's == already treats -0.0 and 0.0 as equal, so no separate zero-sign
// handling is needed.
// A miss on any row returns ok=false, never an error (§3.1: "passing them is
// not admission" for what follows, but MISSING one is never a refusal). The
// G4 scan shares the operation budget because a large rejected profile must
// remain cancelable too.
// AdmitPairBudget checks G1, G4, and G3 using the caller-owned work budget.
func AdmitPairBudget(budget *proofbound.WorkBudget, op meshbool.OperationKind, a, b topo.Payload) (prismrecord.Payload, prismrecord.Payload, bool, error) {
	pa, pb, admission, err := admitPair(budget, op, a, b)
	if admission != pairAdmitted {
		return prismrecord.Payload{}, prismrecord.Payload{}, false, err
	}
	return pa, pb, true, nil
}

type pairAdmission uint8

const (
	pairRejected pairAdmission = iota
	pairCoplanarityMiss
	// pairAxisCertificateMiss is a pair on G3's placed axis whose sections
	// PlacedAxisProfileAdmitted does not certify.
	pairAxisCertificateMiss
	pairAdmitted
)

func admitPair(budget *proofbound.WorkBudget, op meshbool.OperationKind, a, b topo.Payload) (prismrecord.Payload, prismrecord.Payload, pairAdmission, error) {
	pa, aok := a.(prismrecord.Payload) // G1
	pb, bok := b.(prismrecord.Payload)
	if !aok || !bok {
		return prismrecord.Payload{}, prismrecord.Payload{}, pairRejected, nil
	}
	aAnalytic, err := ProfileAnalytic(budget, pa.Profile)
	if err != nil {
		return prismrecord.Payload{}, prismrecord.Payload{}, pairRejected, err
	}
	bAnalytic, err := ProfileAnalytic(budget, pb.Profile)
	if err != nil {
		return prismrecord.Payload{}, prismrecord.Payload{}, pairRejected, err
	}
	if !aAnalytic || !bAnalytic { // G4
		return prismrecord.Payload{}, prismrecord.Payload{}, pairRejected, nil
	}
	worldNormalA := pa.Xform.ApplyDir(pa.Frame.N())
	worldNormalB := pb.Xform.ApplyDir(pb.Frame.N())
	if worldNormalA != worldNormalB { // G3: co-directional, bit-identical
		return prismrecord.Payload{}, prismrecord.Payload{}, pairRejected, nil
	}
	shared := prismplacement.SharedAxisOf(pa.PlacementOperand(), pb.PlacementOperand())
	if shared.OK && pa.Xform != pb.Xform {
		admitted, err := PlacedAxisProfileAdmitted(budget, op, pa, pb)
		if err != nil {
			return prismrecord.Payload{}, prismrecord.Payload{}, pairRejected, err
		}
		if !admitted {
			return pa, pb, pairAxisCertificateMiss, nil
		}
	}
	if !shared.OK { // G3
		worldOriginA := pa.Xform.Apply(pa.Frame.Origin())
		worldOriginB := pb.Xform.Apply(pb.Frame.Origin())
		dot := worldOriginB.Sub(worldOriginA).Dot(worldNormalA)
		if !finiteFloat(dot) {
			return prismrecord.Payload{}, prismrecord.Payload{}, pairRejected, nil
		}
		if dot != 0 {
			return pa, pb, pairCoplanarityMiss, nil
		}
	}
	return pa, pb, pairAdmitted, nil
}
