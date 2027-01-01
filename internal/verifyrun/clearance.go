package verifyrun

import (
	"context"
	"errors"

	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/verifiedmesh"

	"github.com/lestrrat-3d/decad/internal/boundaryaudit"

	"github.com/lestrrat-3d/decad/internal/clearance/pairkernel"
	"github.com/lestrrat-3d/decad/internal/helicalsweep"
	"github.com/lestrrat-3d/decad/internal/pair"
	"github.com/lestrrat-3d/decad/internal/pair/planar"
	"github.com/lestrrat-3d/decad/internal/planarpose"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// This file is the exact planar arm of Verify's pair partition
// (agent-docs/interference-design.md §3.2, agent-docs/clearance-design.md §7): a pair the
// analytic clearance kernel leaves undecided — because an operand has no
// carrier model there (a mitred sweep, a faceted Boolean result), or because
// its enumeration could not settle the pair — is handed to the exact planar
// relation of agent-docs/multibody-dynamics-design.md §9, over the same admitted
// snapshots Document.ContactPair reads (planarpose.SolidAtPose,
// internal/planarpose/pose.go). Every predicate there is an exact sign over
// dyadic coordinates, so a verdict it returns is a certificate, never a
// float estimate, and the one rounding — a positive gap's square root — is
// enclosed outward.
// planarPairVerdict decides an admitted pair (planarPairAdmits) through the
// exact planar relation and §10.4's displacement band. ok is false when the
// pair is not served, or when either body is refused a planar snapshot at
// its own placement: a sheet, a displaced section, or a held mesh the
// tessellator refuses.
//
// With δ the summed displacement of the two held boundaries, every true
// boundary point lies within δ of the held pair's, and a point off the held
// boundary by more than its body's displacement keeps its side of it
// (agent-docs/payload-verification-design.md §2.3's 1-Lipschitz rule). So:
//
//   - a held gap g, enclosed in [gLo, gHi], proves the true solids disjoint
//     only where gLo − δ > 0, and the true gap then lies in
//     [gLo − δ, gHi + δ], rounded outward; a held gap within δ proves
//     nothing and stays undecided;
//   - a held touch is boundaryaudit.PairTouching only at δ = 0, where the held boundary IS
//     the true one and the kernel's local-separation certificate is an
//     exact material-side claim; a touch within a band stays undecided;
//   - a held overlap is boundaryaudit.PairOverlapping at δ = 0, and otherwise only through
//     a vertex proven deeper than δ inside the other solid
//     (planar.PlanarDeepVertex), which survives any displacement within δ.
//
// The pair diameter the §7 gate reads is pairkernel.PairGateDiameter's, the
// same reading the interference path forms for this pair. The verdict never
// loosens the analytic kernel's: the caller consults this arm only for a
// boundaryaudit.PairUndecided result.
func planarPairVerdict(ctx context.Context, mesher verifiedmesh.Mesher, a, b *topo.Body, clearances bool) (pairkernel.Result, bool, error) {
	if !pairkernel.PlanarPairAdmits(a, b) {
		return pairkernel.Result{}, false, nil
	}
	// A zero chord admits no curved body (planarpose.heldMeshSolid): those keep
	// the analytic kernel's answer, and this arm reads only an all-planar
	// held boundary, which that chord reads exactly.
	res, ok, err := planarVerdict(ctx, a, b, clearances, func(budget *proofbound.WorkBudget, body *topo.Body) (planar.PlanarSolid, proofarith.Dyadic, bool, error) {
		return planarpose.SolidAtPose(ctx, budget, mesher, body, r3.Identity(), 0)
	})
	if errors.Is(err, planar.ErrWorkLimit) {
		// Too fine for the planar kernel: refused here, as heldPairVerdict refuses it.
		return pairkernel.Result{}, false, nil
	}
	return res, ok, err
}

// planarStep is the poll every planar arm scan charges: the budget's Step,
// which a test replaces to reach planar.ErrWorkLimit.
var planarStep = (*proofbound.WorkBudget).Step

// PlanarPairVerdict runs the exact planar arm, then the held arm when the
// exact arm does not admit the pair: the order Verify's pair partition and
// motion verification share for a pair the analytic kernel left undecided.
func PlanarPairVerdict(ctx context.Context, mesher verifiedmesh.Mesher, a, b *topo.Body, clearances bool) (pairkernel.Result, bool, error) {
	read := func(a, b *topo.Body) (pairkernel.Result, bool, error) {
		res, ok, err := planarPairVerdict(ctx, mesher, a, b, clearances)
		if err == nil && !ok {
			return heldPairVerdict(ctx, mesher, a, b, clearances)
		}
		return res, ok, err
	}
	if shapes, ok := mesher.(interface {
		SameSetPairBody(context.Context, *topo.Body) (*topo.Body, error)
	}); ok {
		x, err := shapes.SameSetPairBody(ctx, a)
		if err != nil {
			return pairkernel.Result{}, false, err
		}
		y, err := shapes.SameSetPairBody(ctx, b)
		if err != nil {
			return pairkernel.Result{}, false, err
		}
		if x != a || y != b {
			res, ok, err := read(x, y)
			if err != nil || ok && res.Verdict != boundaryaudit.PairUndecided {
				return res, ok, err
			}
		}
	}
	return read(a, b)
}

// narrowerGap is the analytic kernel's answer res for a requested gap, or that of again, a second proven reading of the
// pair, where res misses the relative tolerance rel: two gaps keep the interval they share (bothGaps). res stands where
// again states no gap, and a gap within the tolerance is not read again. Any refusal of again but a cancelled call
// leaves res.
func narrowerGap(ctx context.Context, res pairkernel.Result, rel float64, again func() (pairkernel.Result, bool, error)) (pairkernel.Result, error) {
	if res.Verdict != boundaryaudit.PairDisjoint {
		return res, nil
	}
	gap := pairkernel.GapMeasurement(res)
	if pass, _, _ := gapTolerance(gap, res.Diam, rel); pass {
		return res, nil
	}
	other, ok, err := again()
	if ctxErr := ctx.Err(); ctxErr != nil {
		return pairkernel.Result{}, ctxErr
	}
	if errors.Is(err, context.Canceled) || errors.Is(err, context.DeadlineExceeded) {
		return pairkernel.Result{}, err
	}
	if err == nil && ok && other.Verdict == boundaryaudit.PairDisjoint {
		return bothGaps(res, other), nil
	}
	return res, nil
}

// HeldChordFactor sets the chord the held arm reads a curved body at from
// that body's own box diagonal (HeldChord).
const HeldChordFactor = 1e-3

// HeldChord is the chord the held arm reads b at: its box diagonal times
// HeldChordFactor, one chord per body however many partners it has. A helical
// wire's box is closer than its mesh, so the diagonal makes room for the mesh.
func HeldChord(b *topo.Body) float64 {
	size := b.Bounds.Max.Sub(b.Bounds.Min)
	if wire, ok := b.Payload.(helicalsweep.Payload); ok {
		room := proofbound.ProductUpper(4, wire.MeshReach())
		size = size.Add(r3.NewVec(room, room, room))
	}
	return size.Len() * HeldChordFactor
}

// heldPairVerdict is the planar arm read off held meshes, for a pair the
// exact arm does not admit: each body enters through
// planarpose.HeldSolidAtPose at its own HeldChord, so a body with a curved
// face (a sweep, a loft, a curved prism) joins with its mesh's Bound in δ,
// and planarPairVerdict's verdict rules apply unchanged. A pair with no curved
// face gains nothing here and is not read.
//
// A reading that decides nothing, or states a gap too loosely to use
// (looseReading), is taken again at heldFinerChord times the chord, which
// narrows δ, and the two readings are joined (mergeReadings). An exact body is then read at least as finely as the mesh a
// Boolean of its operands would have held.
func heldPairVerdict(ctx context.Context, mesher verifiedmesh.Mesher, a, b *topo.Body, clearances bool) (pairkernel.Result, bool, error) {
	if !planarpose.HasCurvedFace(a) && !planarpose.HasCurvedFace(b) {
		return pairkernel.Result{}, false, nil
	}
	// A body whose meshes are its cut's is read on the cut itself where the pair stays open, so meshing both first only
	// repeats that reading on coarser ground.
	if m, ok := mesher.(interface{ ReadOnCut(*topo.Body) bool }); ok && (m.ReadOnCut(a) || m.ReadOnCut(b)) {
		return pairkernel.Result{}, false, nil
	}
	read := func(scale float64) (pairkernel.Result, bool, error) {
		return planarVerdict(ctx, a, b, clearances, func(budget *proofbound.WorkBudget, body *topo.Body) (planar.PlanarSolid, proofarith.Dyadic, bool, error) {
			return planarpose.HeldSolidAtPose(ctx, budget, mesher, body, r3.Identity(), HeldChord(body)*scale)
		})
	}
	res, ok, err := read(1)
	if errors.Is(err, planar.ErrWorkLimit) {
		// A pair too fine for the planar kernel is refused here, as
		// planarpose.ClassifyExactPair refuses it, and goes on to the
		// remaining pair checks.
		return pairkernel.Result{}, false, nil
	}
	if err != nil || !ok || !looseReading(res) {
		return res, ok, err
	}
	finer, finerOK, err := read(heldFinerChord)
	if errors.Is(err, planar.ErrWorkLimit) {
		// The finer mesh is past the planar kernel's limit, and the first
		// reading stands. A mesh the mesher refuses arrives as finerOK false.
		return res, true, nil
	}
	if err != nil {
		return pairkernel.Result{}, false, err
	}
	if !finerOK {
		return res, true, nil
	}
	return mergeReadings(res, finer), true, nil
}

// heldFinerChord scales HeldChord for the second held reading, and
// looseGapShare is the share of a stated gap its bound may take before that
// reading is made.
const (
	heldFinerChord = 0.125
	looseGapShare  = 0.125
)

// mergeReadings joins two proven readings of one pair. An undecided one adds
// nothing, two gaps keep what they share, and two verdicts that contradict each
// other leave the pair undecided.
func mergeReadings(first, second pairkernel.Result) pairkernel.Result {
	switch {
	case second.Verdict == boundaryaudit.PairUndecided:
		return first
	case first.Verdict == boundaryaudit.PairUndecided:
		return second
	case first.Verdict != second.Verdict:
		return pairkernel.Result{Diam: first.Diam}
	case first.Verdict == boundaryaudit.PairDisjoint:
		return bothGaps(first, second)
	}
	return first
}

// bothGaps states the interval two proven readings of one gap share, so that
// neither end is weaker than in either reading alone. Readings that share
// nothing cannot both be proven, and the pair is then undecided.
func bothGaps(first, second pairkernel.Result) pairkernel.Result {
	res := first
	res.Lo, res.Hi = max(first.Lo, second.Lo), min(first.Hi, second.Hi)
	if res.Lo > res.Hi {
		return pairkernel.Result{Diam: first.Diam}
	}
	res.Exact = res.Lo == res.Hi
	return res
}

func looseReading(res pairkernel.Result) bool {
	switch res.Verdict {
	case boundaryaudit.PairUndecided:
		return true
	case boundaryaudit.PairDisjoint:
		gap := pairkernel.GapMeasurement(res)
		return gap.Bound.Base() > looseGapShare*gap.Value.Base()
	default:
		return false
	}
}

// planarVerdict decides a pair over the snapshots solidAt reads, under the
// rules planarPairVerdict documents.
func planarVerdict(ctx context.Context, a, b *topo.Body, clearances bool,
	solidAt func(*proofbound.WorkBudget, *topo.Body) (planar.PlanarSolid, proofarith.Dyadic, bool, error)) (pairkernel.Result, bool, error) {
	budget := proofbound.NewWorkBudget(ctx)
	if err := budget.Err(); err != nil {
		return pairkernel.Result{}, false, err
	}
	poll := func() error { return planarStep(budget) }
	sa, deltaA, okA, err := solidAt(budget, a)
	if err != nil || !okA {
		return pairkernel.Result{}, false, err
	}
	sb, deltaB, okB, err := solidAt(budget, b)
	if err != nil || !okB {
		return pairkernel.Result{}, false, err
	}
	delta := proofarith.DyAdd(deltaA, deltaB)
	var result planar.PlanarResult
	if clearances {
		result, err = planar.ClassifyPlanarVerdict(&sa, &sb, poll)
	} else {
		result, err = planar.ClassifyPlanarVerdictWithin(&sa, &sb, delta, poll)
	}
	if err != nil {
		return pairkernel.Result{}, false, err
	}
	if !clearances {
		switch result.Relation {
		case pair.Separated:
			return pairkernel.Result{Verdict: boundaryaudit.PairDisjoint}, true, nil
		case pair.Touching:
			return pairkernel.Result{Verdict: boundaryaudit.PairTouching, Exact: true}, true, nil
		}
		if result.Relation == pair.Overlapping {
			if delta.Sign() == 0 {
				return pairkernel.Result{Verdict: boundaryaudit.PairOverlapping}, true, nil
			}
			deep, err := planar.PlanarDeepVertex(&sa, &sb, delta, poll)
			if err != nil {
				return pairkernel.Result{}, false, err
			}
			if deep {
				return pairkernel.Result{Verdict: boundaryaudit.PairOverlapping}, true, nil
			}
		}
		return pairkernel.Result{}, true, nil
	}
	diam, err := pairkernel.PairGateDiameter(ctx, a, b, nil)
	if err != nil {
		return pairkernel.Result{}, false, err
	}
	undecided := pairkernel.Result{Diam: diam}
	switch result.Relation {
	case pair.Separated:
		res, ok := pairkernel.DisjointResult(result.Gap, delta.Rat(), diam)
		if !ok {
			return undecided, true, nil
		}
		return res, true, nil
	case pair.Touching:
		if delta.Sign() != 0 {
			return undecided, true, nil
		}
		return pairkernel.Result{Verdict: boundaryaudit.PairTouching, Exact: true, Diam: diam}, true, nil
	case pair.Overlapping:
		if delta.Sign() == 0 {
			return pairkernel.Result{Verdict: boundaryaudit.PairOverlapping, Diam: diam}, true, nil
		}
		deep, err := planar.PlanarDeepVertex(&sa, &sb, delta, poll)
		if err != nil {
			return pairkernel.Result{}, false, err
		}
		if !deep {
			return undecided, true, nil
		}
		return pairkernel.Result{Verdict: boundaryaudit.PairOverlapping, Diam: diam}, true, nil
	default:
		return undecided, true, nil
	}
}
