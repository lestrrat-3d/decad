// Package booleaneval is the mesh-boolean pipeline of
// agent-docs/evaluator-design.md §9: the two operands' tessellations meet in exact
// triangle/triangle intersection segments, each cut facet is subdivided along
// them (internal/meshbool/boolean_cut.go), every resulting piece is classified
// against the other solid by an exact local side-of-contact test (or exact ray
// parity for the uncut regions), the kept pieces are stitched by shared exact
// vertices, and a conforming pass plus a closure audit prove the result
// watertight by construction — an audit failure is an error, never a wrong
// mesh.
package booleaneval

import (
	"context"
	"errors"
	"fmt"
	"maps"
	"math"
	"math/big"
	"slices"
	"unsafe"

	"github.com/lestrrat-3d/decad/internal/displacedface"
	"github.com/lestrrat-3d/decad/internal/draftrecord"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/booloperand"
	"github.com/lestrrat-3d/decad/internal/boolshift"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/chaintol"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/facetproof"
	"github.com/lestrrat-3d/decad/internal/gaptol"
	"github.com/lestrrat-3d/decad/internal/heldmass"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/occupancy"
	"github.com/lestrrat-3d/decad/internal/occupancyleaf"
	"github.com/lestrrat-3d/decad/internal/opdiagnostic"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/rimsplit"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/units"
)

// OperandMesher supplies the VerifyAll mesh the evaluation composes for one
// operand, and whether the operand restates a held mesh (booloperand.HeldFloor),
// which arms the local chain-depth gate at the pair tolerance. pairTol is the
// pair's own chord tolerance (booloperand.PairChord). Every implementation
// returns a mesh tessellated at VerifyAll, so the mesh carries its own proven
// bounds whatever tolerance it was asked for; the composition reads only those
// bounds, never the request.
type OperandMesher interface {
	TessellateOperand(ctx context.Context, b *topo.Body, pairTol float64) (*topo.Mesh, bool, error)
}

// FlatResultError reports a mesh Boolean whose own result holds a shell of exactly zero volume, as a part a few float
// steps thick does once its corners are rounded. The same defect in an operand never carries this type.
type FlatResultError struct{ Err error }

func (e *FlatResultError) Error() string { return e.Err.Error() }

func (e *FlatResultError) Unwrap() error { return e.Err }

// Evaluation is the geometry-only result of a mesh Boolean: the faceted
// payload with the occupied volume, its proven bound and exact value, and the
// closure audit. It holds no document reference or public model state.
type Evaluation struct {
	Payload     facetedrecord.Payload
	Volume      float64
	VolumeBound float64
	// volumeRounding is the part of VolumeBound that charges float rounding: the volume that rounding the stitched
	// vertices sweeps, and the rounding of the exact mesh volume to Volume. It is zero where a route states none.
	volumeRounding float64
	VolumeRat      *big.Rat
	Audit          *facetproof.MeshAudit
	// mass reads the volume and centroid from the operands' own readings, or is
	// nil. TightenMass runs it, so an evaluation that builds no body does not.
	mass func(context.Context) (*heldmass.Reading, error)
	// area is a reading of the surface area from a closed form or from the operands' stated areas, or nil.
	// TightenMass uses it too.
	area *measurement.Measurement
	// flushArea is the area read from the operands beside a coplanar contact, or nil. PublishFlushArea publishes it.
	flushArea *measurement.Measurement
	// box is the hull of the two operands' boxes, the box of a Union, or nil. TightenMass states it where its bound
	// is tighter.
	box *measurement.Box
	// OperandAGroups is the number of leading Payload.Groups that came from the first operand's faces; the
	// groups after them came from the second operand's.
	OperandAGroups   int
	Shift            *ShiftSummary
	ShiftCertificate *ShiftCertificate
	Chain            *ChainAllowanceSummary
	Chains           []ChainAllowanceSummary
	SimilarityCenter r3.Vec
	SimilarityScale  float64
	ShiftMove        r3.Vec
	HasSimilarity    bool
	// bare lists the source groups of a moved operand that the result holds a facet of and that had a surface which
	// the result does not publish. It is sorted.
	bare []int
}

// ChainAllowanceSummary records a local gate that the configured allowance
// raised above the pair's ordinary chord limit.
type ChainAllowanceSummary struct {
	Operand        int
	TouchedBound   float64
	PairChordLimit float64
	ChainAllowance float64
}

// ShiftSummary describes the accepted shifted retry, including coordinate
// rounding in the charge on the moved mesh pieces.
type ShiftSummary struct {
	DisplacementBound float64
	AllowedReach      float64
	Earlier           bool // the bound includes a boolshift.EarlierMove
}

// Diagnostics returns copied summaries from this accepted evaluation. Callers
// that combine private steps must aggregate these records at their public
// boundary and discard them if the enclosing operation fails.
func (e Evaluation) Diagnostics(op meshbool.OperationKind) []opdiagnostic.Record {
	var records []opdiagnostic.Record
	if e.Shift != nil {
		records = append(records, opdiagnostic.Record{
			Operation: int(op), Code: opdiagnostic.CodeGapShiftApplied, Operand: 1,
			Change:            opdiagnostic.ChangeGapShift,
			DisplacementBound: e.Shift.DisplacementBound,
			AllowedReach:      e.Shift.AllowedReach,
			EarlierShift:      e.Shift.Earlier,
		})
		if e.Shift.Earlier {
			records[0].Operand = -1 // an earlier shift moved a source inside either operand
		}
	}
	chains := e.Chains
	if chains == nil && e.Chain != nil {
		chains = []ChainAllowanceSummary{*e.Chain}
	}
	for _, chain := range chains {
		allowance := chain.ChainAllowance
		records = append(records, opdiagnostic.Record{
			Operation: int(op), Code: opdiagnostic.CodeChainAllowanceApplied,
			Operand: chain.Operand, TouchedBound: chain.TouchedBound,
			PairChordLimit: chain.PairChordLimit, ChainAllowance: &allowance,
		})
	}
	return records
}

// VolumeReading reads the audited mesh's exact component volumes and composes
// the symmetric-difference allowance with final float rounding.
func VolumeReading(ctx context.Context, audit *facetproof.MeshAudit, volSymDiff float64) (float64, float64, *big.Rat, error) {
	if err := ctx.Err(); err != nil {
		return 0, 0, nil, err
	}
	volF, bound, volRat, err := facetproof.VolumeFromAudit(audit, volSymDiff)
	if ctxErr := ctx.Err(); ctxErr != nil {
		return 0, 0, nil, ctxErr
	}
	if err != nil {
		return 0, 0, nil, err
	}
	return volF, bound, volRat, nil
}

// Evaluate runs the mesh Boolean of a and b under op. Both operands are meshed
// at the pair's own chord, scaled by chordScale; capFace and coneFace name the
// cap and cone faces whose contact the proximity gate exempts for a
// cone-tangent tooth (nil for every other Boolean).
//
// An operand pair whose contact the exact predicates cannot classify is tried
// again with b moved by up to the document's gap tolerance
// (agent-docs/gap-tolerance-design.md §5.2). A modeling operation also tries a
// pair with flat faces flush within rounding that way first.
//
// A modeling operation leaves the proximity gate to verification (leavesGates).
// When it cannot build a result that way, the gate's contacts say where to move
// b, so the pair is evaluated once more with them (contactRetry).
func Evaluate(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body,
	meshes OperandMesher, chordScale float64, capFace, coneFace *topo.Face) (Evaluation, error) {
	ctx, done := withPreparedMeshes(ctx)
	defer done()
	ev, err := evaluateMoved(ctx, op, a, b, meshes, chordScale, capFace, coneFace)
	if !contactRetry(ctx, err) {
		return ev, err
	}
	opened, oerr := evaluateMoved(withMoveSearch(ctx), op, a, b, meshes, chordScale, capFace, coneFace)
	if ctxErr := ctx.Err(); ctxErr != nil {
		return Evaluation{}, ctxErr
	}
	if oerr == nil || isEmptyResult(oerr) {
		return opened, oerr
	}
	return ev, err
}

// contactRetry reports whether err says that a modeling operation could not
// construct a result, and the gap tolerance lets a move open the contacts that
// stopped it. An empty result is an answer, not such a failure. A refusal to
// mesh an operand comes before any contact, so the gates cannot change it.
func contactRetry(ctx context.Context, err error) bool {
	if err == nil || ctx.Err() != nil || !leavesGates(ctx, nil, nil) || !(gaptol.Reach(ctx) > 0) || isEmptyResult(err) ||
		isOperandMeshRefusal(err) {
		return false
	}
	return errors.Is(err, decaderr.ErrUnsupported) || errors.Is(err, decaderr.ErrBooleanFailed)
}

// isOperandMeshRefusal reports whether err is evaluate's refusal of an operand
// its mesher could not mesh. The chain-depth gate shares the staging kind, but
// it reads the pair's contacts, so its refusal is not one.
func isOperandMeshRefusal(err error) bool {
	expected, ok := errors.AsType[*meshbool.BooleanExpectedError](err)
	if !ok {
		return false
	}
	switch expected.Kind {
	case meshbool.BooleanExpectedCoarseTessellation:
		return true
	case meshbool.BooleanExpectedStaging:
		_, held := errors.AsType[*meshbool.CoarseHeldContactError](err)
		return !held
	default:
		return false
	}
}

// evaluateMoved is Evaluate's single pass: the unmoved pair, then the pair with
// b moved to open the contacts that refused it.
func evaluateMoved(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body,
	meshes OperandMesher, chordScale float64, capFace, coneFace *topo.Face) (Evaluation, error) {
	if capFace == nil && coneFace == nil {
		if ev, ok, err := equalBars(ctx, op, a, b, meshes, chordScale); ok || err != nil {
			return ev, err
		}
		if ev, ok, err := equalTee(ctx, op, a, b, meshes); ok || err != nil {
			return ev, err
		}
		if ev, ok, err := sharedConeJoin(ctx, op, a, b, meshes, chordScale); ok || err != nil {
			return ev, err
		}
	}
	ev, err := evaluateNearFlush(ctx, op, func(ctx context.Context) (Evaluation, error) {
		return evaluateRetried(ctx, op, a, b, meshes, chordScale, capFace, coneFace)
	})
	if err == nil && capFace == nil && coneFace == nil {
		err = noteTee(ctx, op, a, b, meshes, &ev)
	}
	return ev, err
}

// evaluateRetried is Evaluate with the search for near-flush faces already on or off.
func evaluateRetried(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body,
	meshes OperandMesher, chordScale float64, capFace, coneFace *topo.Face) (Evaluation, error) {
	// Only evaluate charges an earlier move, so the routes that prove a Union from its records are left out.
	rebuilt := boolshift.EarlierMoveOf(ctx).Distance > 0
	if op == meshbool.OpUnion && capFace == nil && coneFace == nil && !rebuilt {
		if result, ok, err := retainedDiskUnion(ctx, a, b, meshes, chordScale); err != nil && !stationTrialDeclined(err) {
			return Evaluation{}, err
		} else if ok {
			return result, nil
		}
		result, ok, err := matchedPrismUnion(ctx, a, b, meshes, chordScale)
		if err != nil && !stationTrialDeclined(err) {
			return Evaluation{}, err
		}
		if ok {
			return result, nil
		}
	}
	pass := func(meshes OperandMesher) (Evaluation, error) {
		return evaluateMeshed(ctx, op, a, b, meshes, chordScale, capFace, coneFace, rebuilt)
	}
	if op == meshbool.OpUnion && capFace == nil && coneFace == nil {
		if seam, ok := seamStations(a, b, meshes); ok {
			return orElseBase(ctx, seam, meshes, pass)
		}
	}
	return pass(meshes)
}

// evaluateMeshed is evaluateRetried past the routes that chord their own operands.
func evaluateMeshed(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body,
	meshes OperandMesher, chordScale float64, capFace, coneFace *topo.Face, rebuilt bool) (Evaluation, error) {
	twins := &operandTwins{}
	ev, err := evaluate(ctx, op, a, b, meshes, chordScale, capFace, coneFace, twins, nil, nil, nil, nil, 0)
	if _, coarse := errors.AsType[*meshbool.CoarseHeldContactError](err); coarse && op == meshbool.OpCut && ctx.Value(wholeCutKey{}) != nil {
		trial := context.WithValue(ctx, wholeCutTrialKey{}, true)
		ev, err = evaluate(trial, op, a, b, meshes, chordScale, capFace, coneFace, twins, nil, nil, nil, nil, 0)
	}
	// On a coarse held contact, try the same operands with a directional
	// bound from their authenticated torus patches. The meter covers every
	// aligned attempt in this one Union.
	if _, coarse := errors.AsType[*meshbool.CoarseHeldContactError](err); op == meshbool.OpUnion && coarse && !retainedPlaneSlabDisabled(ctx) && (hasFilletTorus(a) || hasFilletTorus(b)) {
		ctx = context.WithValue(ctx, torusSlabTrialKey{}, proofbound.NewReplayTrialBudget())
		ev, err = evaluate(ctx, op, a, b, meshes, chordScale, capFace, coneFace, twins, nil, nil, nil, nil, 0)
	}
	if err == nil {
		return ev, nil
	}
	if op == meshbool.OpIntersect && capFace == nil && coneFace == nil {
		var contact *meshbool.TouchContactError
		if errors.As(err, &contact) && contact.SharedCarrierPlane {
			if trial, ok, retryErr := retryCircularIntersect(ctx, a, b, meshes, chordScale, twins); retryErr != nil {
				return Evaluation{}, retryErr
			} else if ok {
				return trial, nil
			}
		}
	}
	var touch *meshbool.TouchContactError
	if !errors.As(err, &touch) || !(gaptol.Reach(ctx) > 0) {
		return ev, err
	}
	tolMM, dPair, perr := booloperand.PairChord(ctx, a, b)
	if perr != nil {
		return ev, err
	}
	mb, _, terr := meshes.TessellateOperand(ctx, b, operandChord(ctx, b, tolMM*chordScale, chordDiameter(ctx, op, a, b, dPair), chordScale))
	if terr != nil {
		return ev, err
	}
	if op == meshbool.OpUnion && capFace == nil && coneFace == nil && !rebuilt && !nearFlushFound(ctx) {
		result, ok, retryErr := retryRadialInsetUnion(ctx, a, b, meshes, twins, mb, tolMM, dPair, chordScale)
		if retryErr != nil {
			return Evaluation{}, retryErr
		}
		if ok {
			return result, nil
		}
		if e := ctx.Err(); e != nil {
			return Evaluation{}, e
		}
	}
	attempt := foldLast(ctx, func(ctx context.Context, shifts map[int]pieceShift) (Evaluation, error) {
		if nearFlushFound(ctx) && pastSmallestStep(ctx, shifts) {
			return Evaluation{}, errShiftDeclined
		}
		return evaluate(ctx, op, a, b, meshes, chordScale, capFace, coneFace, twins, shifts, nil, nil, nil, 0)
	})
	piecesB := boolshift.PiecesOf(mb)
	retry := retryShifted
	if leavesGates(ctx, nil, nil) {
		retry = func(ctx context.Context, refusal error, op meshbool.OperationKind, pc pieces,
			attempt func(map[int]pieceShift) (Evaluation, error)) (Evaluation, error) {
			target := func() (*topo.Mesh, error) {
				ma, _, err := meshes.TessellateOperand(ctx, a, operandChord(ctx, a, tolMM*chordScale, chordDiameter(ctx, op, a, b, dPair), chordScale))
				return ma, err
			}
			return retryLeft(ctx, refusal, op, mb, target, pc, attempt)
		}
		if op == meshbool.OpUnion {
			if joined, serr := shrinkFlush(ctx, err, mb, piecesB, attempt); serr != err {
				return joined, serr
			}
		}
	}
	var used map[int]pieceShift
	if op == meshbool.OpCut && leavesGates(ctx, nil, nil) {
		built := recordShifts(attempt, &used)
		ev, rerr := retry(ctx, err, op, piecesB, built)
		if rerr != nil {
			return ev, rerr
		}
		target := func() (*topo.Mesh, error) {
			ma, _, err := meshes.TessellateOperand(ctx, a, operandChord(ctx, a, tolMM*chordScale, chordDiameter(ctx, op, a, b, dPair), chordScale))
			return ma, err
		}
		return tightenCut(gaptol.Reach(ctx), touch, ev, piecesB, used, target, mb, attempt), nil
	}
	ev, rerr := retry(ctx, err, op, piecesB, attempt)
	if rerr == nil && op == meshbool.OpUnion && leavesGates(ctx, nil, nil) {
		return tightenUnion(ctx, touch, ev, mb, piecesB, attempt), nil
	}
	if rerr != nil && op == meshbool.OpIntersect && capFace == nil && coneFace == nil && errors.As(rerr, &touch) {
		if empty := swappedEmpty(ctx, a, b, meshes, chordScale, tolMM, dPair, retry); empty != nil {
			return Evaluation{}, empty
		}
	}
	return ev, rerr
}

// swappedEmpty retries a refused Intersect of a and b with a as the moved operand, and returns its outcome only when
// it is the empty result (agent-docs/gap-tolerance-design.md §5.2 item 8). The retry moves only the second operand,
// and a second operand whose held mesh would fold under a move declines every shift, though moving the first operand
// the opposite way is the same relative move. Intersect is commutative, so the swapped pair's empty result is this
// pair's, within the same reach; any other swapped outcome is dropped, so a result body never comes from the swap and
// keeps this call's operand roles.
func swappedEmpty(ctx context.Context, a, b *topo.Body, meshes OperandMesher, chordScale, tolMM, dPair float64, retry shiftRetry) error {
	twins := &operandTwins{}
	_, err := evaluate(ctx, meshbool.OpIntersect, b, a, meshes, chordScale, nil, nil, twins, nil, nil, nil, nil, 0)
	if err == nil {
		return nil
	}
	if !isEmptyResult(err) {
		if _, touch := errors.AsType[*meshbool.TouchContactError](err); !touch {
			return nil
		}
		ma, _, terr := meshes.TessellateOperand(ctx, a, operandChord(ctx, a, tolMM*chordScale,
			chordDiameter(ctx, meshbool.OpIntersect, b, a, dPair), chordScale))
		if terr != nil {
			return nil //nolint:nilerr // the swap is a further try: its own failure keeps the first refusal
		}
		attempt := foldLast(ctx, func(ctx context.Context, shifts map[int]pieceShift) (Evaluation, error) {
			return evaluate(ctx, meshbool.OpIntersect, b, a, meshes, chordScale, nil, nil, twins, shifts, nil, nil, nil, 0)
		})
		_, err = retry(ctx, err, meshbool.OpIntersect, boolshift.PiecesOf(ma), attempt)
	}
	if isEmptyResult(err) {
		return err
	}
	return nil
}

// missedVolume is the most volume of a true Boolean result that can lie off the result of the meshes a and b: a point that
// the two results differ in lies where one mesh differs from its solid. A moved mesh carries its move in its own bound.
func missedVolume(a, b *topo.Mesh) float64 {
	symA, errA := meshbool.OperandSymDiff(a.BoundaryOK, a.SymDiffOK, a.VolSymDiff)
	symB, errB := meshbool.OperandSymDiff(b.BoundaryOK, b.SymDiffOK, b.VolSymDiff)
	if errA != nil || errB != nil {
		return math.Inf(1)
	}
	return proofbound.AbsSumUpper(symA, symB)
}

// isEmptyResult reports whether err is the empty result of a Boolean.
func isEmptyResult(err error) bool {
	expected, ok := errors.AsType[*meshbool.BooleanExpectedError](err)
	return ok && expected.Kind == meshbool.BooleanExpectedEmpty
}

// evaluate is Evaluate's single attempt, with the pieces of b's mesh moved by
// shifts when there are any. twins caches the operands' identity rebuilds
// across attempts.
func evaluate(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body,
	meshes OperandMesher, chordScale float64, capFace, coneFace *topo.Face, twins *operandTwins,
	shifts map[int]pieceShift, ordered *ReplayShifts, replay *proofbound.ReplayBudget, fixed *FixedShiftedTool, targetAllowance float64) (Evaluation, error) {
	// An earlier move is charged as a shift is, by an attempt that itself moves nothing too.
	earlier := boolshift.EarlierMoveOf(ctx)
	ctx, fold := takeFoldScan(ctx)
	hasShifts := len(shifts) > 0 || (ordered != nil && ordered.Len() > 0) || earlier.Distance > 0
	if err := ctx.Err(); err != nil {
		return Evaluation{}, err
	}

	var tolMM, dPair float64
	var err error
	if replay != nil {
		tolMM, dPair, err = booloperand.PairChordReplay(ctx, a, b, replay)
	} else {
		tolMM, dPair, err = booloperand.PairChord(ctx, a, b)
	}
	if err != nil {
		return Evaluation{}, err
	}
	tolMM *= chordScale
	tolMM = underChordCeiling(ctx, tolMM)
	if err := ctx.Err(); err != nil {
		return Evaluation{}, err
	}
	// A payload whose mesh cannot carry an occupied-volume proof is refused
	// BEFORE it is meshed. meshbool.OperandSymDiff is still the gate that decides
	// it — this only asks the same question of the payload class, where the
	// answer is already known, so a refusal costs a map lookup instead of a
	// complete tessellation and its facet-pair audit.
	if err := booloperand.RequireVolumeProof(ctx, a, 0); err != nil {
		return Evaluation{}, err
	}
	if err := booloperand.RequireVolumeProof(ctx, b, 1); err != nil {
		return Evaluation{}, err
	}
	// VerifyAll, passed explicitly rather than taken from Tessellate's default
	// (agent-docs/tessellation-design.md §11 step 1) by every operandMeshes: the
	// composition below reads every proof a mesh can carry, and the one-entry
	// cache keys on the level, so a caller's own earlier unverified mesh at
	// this same internal tolerance is a different entry and is never handed
	// back here.
	diam := dPair
	if replay == nil {
		diam = chordDiameter(ctx, op, a, b, dPair)
	}
	chordA, err := evaluationOperandChord(ctx, a, tolMM, diam, chordScale, op == meshbool.OpCut && spansTarget(a, b), replay)
	if err != nil {
		return Evaluation{}, err
	}
	ma, restatingA, err := meshes.TessellateOperand(ctx, a, chordA)
	if err != nil {
		if _, ok := errors.AsType[*tessellation.ExpectedError](err); ok {
			err = meshbool.ExpectedBoolean(meshbool.BooleanExpectedCoarseTessellation, err)
		} else if errors.Is(err, decaderr.ErrUnsupported) {
			// A tessellation decaderr.ErrUnsupported is a capability/staging limit on the
			// operand itself, reached before any contact is examined — never a
			// contact refusal (see meshbool.BooleanExpectedStaging).
			err = meshbool.ExpectedBooleanForOperand(meshbool.BooleanExpectedStaging, 0, err)
		}
		return Evaluation{}, err
	}
	if err := ctx.Err(); err != nil {
		return Evaluation{}, err
	}
	chordB, err := evaluationOperandChord(ctx, b, tolMM, diam, chordScale, false, replay)
	if err != nil {
		return Evaluation{}, err
	}
	var mb *topo.Mesh
	var restatingB bool
	// coneMove is the second operand with its copies of the pair's shared cones held off the first's
	// (agent-docs/shared-cone-join-design.md). Its mesh states bounds against the true operand, which stays put, so
	// only a proof that reads the operand's own facets is left out below.
	var coneMove *sharedConeMove
	if cones, ok := meshes.(*sharedConeMesher); ok {
		coneMove, err = cones.move(ctx, ma)
		if err == nil {
			mb, restatingB = coneMove.mesh, coneMove.restating
		}
	} else if fixed != nil {
		mb = fixed.charged
		restatingB = true
	} else {
		mb, restatingB, err = meshes.TessellateOperand(ctx, b, chordB)
	}
	if err != nil {
		if _, ok := errors.AsType[*tessellation.ExpectedError](err); ok {
			err = meshbool.ExpectedBoolean(meshbool.BooleanExpectedCoarseTessellation, err)
		} else if errors.Is(err, decaderr.ErrUnsupported) {
			// A tessellation decaderr.ErrUnsupported is a capability/staging limit on the
			// operand itself, reached before any contact is examined — never a
			// contact refusal (see meshbool.BooleanExpectedStaging).
			err = meshbool.ExpectedBooleanForOperand(meshbool.BooleanExpectedStaging, 1, err)
		}
		return Evaluation{}, err
	}
	if err := ctx.Err(); err != nil {
		return Evaluation{}, err
	}

	// Area slack covers a corresponding set of patches. It cannot
	// bound how far a shallow crossing moves the trim on either body.
	insetRim := HasInsetRim(a) || HasInsetRim(b)
	if insetRim && (hasShifts || fixed != nil || targetAllowance != 0 || !insetRimSeparated(a, b, ma, mb)) {
		return Evaluation{}, meshbool.ExpectedBoolean(meshbool.BooleanExpectedUnsupported,
			fmt.Errorf(`%w: cannot bound the trimmed area of an inset rim Boolean`, decaderr.ErrUnsupported))
	}

	// Global source-face ids: the operands' faces in order, so the payload
	// records provenance without holding live pointers.
	var facesA, facesB []*topo.Face
	if replay != nil {
		facesA, err = facesReplay(ctx, a, replay)
		if err != nil {
			return Evaluation{}, err
		}
		facesB, err = facesReplay(ctx, b, replay)
		if err != nil {
			return Evaluation{}, err
		}
		for _, faces := range [2][]*topo.Face{facesA, facesB} {
			for _, f := range faces {
				if f == nil {
					return Evaluation{}, fmt.Errorf("%w: nil source face", decaderr.ErrUnsupported)
				}
				if err := replay.SpendWork(ctx, 1); err != nil {
					return Evaluation{}, err
				}
				if err := replay.ReserveRecords(ctx, uint64(len(f.Origins)+len(f.Upstream))); err != nil {
					return Evaluation{}, err
				}
			}
		}
		if err := replay.ReserveRecords(ctx, 4*uint64(len(facesA)+len(facesB))+uint64(len(ma.Source)+len(mb.Source))+4); err != nil {
			return Evaluation{}, err
		}
		if err := replay.SpendWork(ctx, 2*uint64(len(facesA)+len(facesB))+uint64(len(ma.Source)+len(mb.Source))); err != nil {
			return Evaluation{}, err
		}
	} else {
		facesA = topobuild.Faces(a)
		facesB = topobuild.Faces(b)
	}
	targetFaces := len(facesA)
	totalFaces := targetFaces + len(facesB)
	if replay != nil {
		if err := replay.ReserveArray(ctx, uint64(totalFaces), uint64(unsafe.Sizeof(facetedrecord.Group{}))); err != nil {
			return Evaluation{}, err
		}
	}
	// The operands' PlaneRim claims carry only on an attempt whose operand meshes are the operands' own: not a
	// shifted retry, a fixed shifted tool, a bounded replay, or a mesher that stands a moved copy in for an operand.
	carryRim := replay == nil && fixed == nil && !hasShifts && !movesOperand(meshes)
	groups := make([]facetedrecord.Group, 0, totalFaces)
	var tagged []int // groups of a moved operand that had a surface before the move
	var sourceID map[*topo.Face]int
	var fixedSourceID *topo.FaceBoundTable
	if replay != nil {
		fixedSourceID, err = topo.NewFaceBoundTable(ctx, totalFaces, replay)
		if err != nil {
			return Evaluation{}, err
		}
	} else {
		sourceID = make(map[*topo.Face]int, totalFaces)
	}
	var (
		piecesB        pieces
		facePiece      map[*topo.Face]int
		fixedFacePiece *topo.FaceBoundTable
		reachB         float64
	)
	if hasShifts {
		if replay != nil {
			work, ok := proofbound.WallCheckedMul(uint64(len(facesB)), uint64(len(mb.Vertices)))
			if !ok {
				return Evaluation{}, replay.SpendWork(ctx, proofbound.MaxMultiwayWorkPerCall+1)
			}
			if err := replay.SpendWork(ctx, work); err != nil {
				return Evaluation{}, err
			}
		}
		if replay != nil {
			piecesB, err = boolshift.PiecesOfReplay(ctx, mb, replay)
			if err != nil {
				return Evaluation{}, err
			}

			if err := replay.SpendWork(ctx, 4*uint64(len(mb.Triangles))+2*uint64(len(mb.Vertices))); err != nil {
				return Evaluation{}, err
			}
			if err := replay.ReserveRecords(ctx, uint64(len(mb.Vertices)+len(mb.Triangles)+len(mb.FaceBound))); err != nil {
				return Evaluation{}, err
			}
		} else {
			piecesB = boolshift.PiecesOf(mb)
		}
		if replay != nil {
			fixedFacePiece, err = replayFacePieces(ctx, replay, mb, piecesB)
			if err != nil {
				return Evaluation{}, err
			}
			var beta []float64
			beta, err = topobuild.VertexBoundsReplay(ctx, mb, replay)
			if err != nil {
				return Evaluation{}, err
			}
			reachB = mb.Bound
			for _, v := range beta {
				if err := replay.SpendWork(ctx, 1); err != nil {
					return Evaluation{}, err
				}
				reachB = max(reachB, v)
			}
			reachB = proofbound.AbsSumUpper(reachB, mb.Bound)
		} else {
			facePiece = boolshift.FacePieces(mb, piecesB)
			reachB, err = boolshift.TagReach(mb)
		}
		if err != nil {
			return Evaluation{}, err
		}
	}
	// A placed analytic operand's tags are float images of its record's true
	// surfaces; each states how far it may lie off its own.
	var placed [2]placedDepartures
	for k, m := range [2]*topo.Mesh{ma, mb} {
		owner := a
		if k == 1 {
			owner = b
		}
		if fixed != nil && k == 1 {
			continue
		}
		if replay != nil {
			if _, faceted := owner.Payload.(facetedrecord.Payload); !faceted && owner.Payload.Transform() != r3.Identity() {
				if err := replay.SpendWork(ctx, 8); err != nil {
					return Evaluation{}, err
				}
				faces := facesA
				if k == 1 {
					faces = facesB
				}
				placed[k], err = replayPlacedRectangleDepartures(ctx, owner, m, faces, replay)
				if err != nil {
					return Evaluation{}, err
				}
				continue
			}
		}
		twin, err := twins.of(ctx, k, owner)
		if err != nil {
			return Evaluation{}, err
		}
		if placed[k], err = placedOperandDepartures(owner, twin, m); err != nil {
			return Evaluation{}, err
		}
	}
	// Rule DW (agent-docs/prism-boolean-design.md Part K §8.7): the displaced walls of
	// each operand, decided once with this call's context.
	var walls [2]map[*topo.Face]struct{}
	for k, owner := range [2]*topo.Body{a, b} {
		if walls[k], err = displacedface.Walls(proofbound.NewWorkBudget(ctx), owner); err != nil {
			return Evaluation{}, err
		}
	}
	for i := range totalFaces {
		var f *topo.Face
		if i < targetFaces {
			f = facesA[i]
		} else {
			f = facesB[i-targetFaces]
		}
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return Evaluation{}, err
			}
		}
		if replay != nil {
			if err := fixedSourceID.Set(ctx, f, float64(len(groups)), replay); err != nil {
				return Evaluation{}, err
			}
			for _, n := range []int{len(f.Origins), len(f.Upstream)} {
				if err := replay.ReserveArray(ctx, uint64(n), uint64(unsafe.Sizeof(provenance.Ref{}))); err != nil {
					return Evaluation{}, err
				}
			}
		} else {
			sourceID[f] = len(groups)
		}
		operand, ordinal, owner := 0, i, a
		if i >= targetFaces {
			operand, ordinal, owner = 1, i-targetFaces, b
		}
		// The tool of a Cut (every face of b) leaves its natural normal
		// pointing into the result (agent-docs/faceted-source-retention-design.md §3.1).
		if replay != nil {
			if err := replay.ReserveArray(ctx, 1, uint64(unsafe.Sizeof(facetedrecord.SourcePatch{}))); err != nil {
				return Evaluation{}, err
			}
		}
		group := sourceGroup(owner, operand, ordinal, f, op == meshbool.OpCut && i >= targetFaces, placed[operand],
			walls[operand], carryRim && planeRimCarried(owner))
		if owner.HasPlacedSlabs() && !hasShifts && fixed == nil && replay == nil && (coneMove == nil || i < targetFaces) {
			group.InheritPlacedSlab(f)
		}
		if fixed != nil && i >= targetFaces {
			if ordinal >= len(fixed.groups) {
				return Evaluation{}, fmt.Errorf("%w: shifted tool source groups changed", decaderr.ErrUnsupported)
			}
			group = fixed.groups[ordinal]
		}
		if hasShifts && i >= targetFaces {
			// A moved piece's true faces lie on its tags translated by the
			// shift, never on the unmoved tags.
			piece, ok := facePiece[f]
			if replay != nil {
				var v float64
				v, ok, err = fixedFacePiece.Lookup(ctx, f, replay)
				if err != nil {
					return Evaluation{}, err
				}
				piece = int(v)
			}
			if ordered != nil {
				sh, moved, e := ordered.Get(ctx, piece)
				if e != nil {
					return Evaluation{}, e
				}
				if moved && ok && piece != spanningPieces && sh.Grow == 0 && group.Surface != nil && group.Retained && group.Denoted == nil {
					return Evaluation{}, fmt.Errorf("%w: replay moved retained-tag proof is not bounded", decaderr.ErrUnsupported)
				} else {
					group = boolshift.MovedGroupWithShift(group, piece, ok, sh, moved, mb.Vertices, reachB)
				}
			} else {
				// Only a Union's retry reads bare.
				if op == meshbool.OpUnion && group.Surface != nil {
					tagged = append(tagged, len(groups))
				}
				group = boolshift.MovedGroup(group, piece, ok, shifts, mb.Vertices, reachB)
			}
		}
		groups = append(groups, group)
	}
	var srcA, srcB []int
	if replay != nil {
		srcA, err = replaySourceIDs(ctx, replay, ma.Source, fixedSourceID)
	} else {
		srcA, err = meshbool.SourceIDs(ctx, ma.Source, sourceID)
	}
	if err != nil {
		return Evaluation{}, err
	}
	if replay != nil {
		srcB, err = replaySourceIDs(ctx, replay, mb.Source, fixedSourceID)
	} else {
		srcB, err = meshbool.SourceIDs(ctx, mb.Source, sourceID)
	}
	if err != nil {
		return Evaluation{}, err
	}
	if err := ctx.Err(); err != nil {
		return Evaluation{}, err
	}
	// mbDecide is the mesh the contact gate reads: mb itself, unless b moved.
	mbDecide := mb
	// unmoved keeps b's own mesh: the chain gate's allowance is how far the
	// charged copy's bound grew past it.
	unmoved := mb
	if fixed != nil {
		mbDecide = fixed.decision
		unmoved = fixed.selected
	}
	shiftDisplacement := 0.0
	var shrink uniformShrink
	if hasShifts {
		// The cap and cone certificates authenticate the operands' own
		// geometry, which a moved operand no longer has.
		if capFace != nil || coneFace != nil {
			return Evaluation{}, errShiftDeclined
		}
		if replay != nil {
			if ordered != nil {
				mbDecide, mb, shiftDisplacement, err = boolshift.ShiftOperandMeshReplay(ctx, mb, piecesB, ordered, &shrink, replay)
			} else {
				mbDecide, mb, shiftDisplacement, err = boolshift.ShiftOperandMeshWithBudget(ctx, mb, piecesB, shifts, &shrink, replay)
			}
		} else if leavesGates(ctx, replay, fixed) {
			mbDecide, mb, shiftDisplacement, err = boolshift.ShiftOperandMeshUnscanned(ctx, mb, piecesB, shifts, &shrink)
		} else if fold != nil {
			mbDecide, mb, shiftDisplacement, err = boolshift.ShiftOperandMeshUnscanned(ctx, mb, piecesB, shifts, &shrink)
			if err == nil {
				fold.leave(func() error { return boolshift.RefuseMovedFold(ctx, unmoved, mbDecide) })
			}
		} else {
			mbDecide, mb, shiftDisplacement, err = boolshift.ShiftOperandMesh(ctx, mb, piecesB, shifts, &shrink)
		}
		if err != nil {
			return Evaluation{}, err
		}
		if earlier.Distance > 0 {
			shiftDisplacement = proofbound.AbsSumUpper(shiftDisplacement, earlier.Distance)
			if !(shiftDisplacement <= gaptol.Reach(ctx)) {
				return Evaluation{}, errShiftDeclined
			}
			earlier.Charge(mb)
		}
	}
	var bmA *meshbool.BoolMesh
	if replay != nil {
		if cached, ok := meshes.(*retainedReplayMesher); ok && hasShifts && cached.target != nil && cached.target.body == a {
			bmA, err = cached.prepareTarget(ctx, a, ma, chordA, srcA, !retainedPlaneSlabDisabled(ctx), replay)
		} else {
			bmA, err = PrepBoolMeshReplay(ctx, ma, srcA, !retainedPlaneSlabDisabled(ctx), replay)
		}
	} else {
		bmA, err = PrepBoolMesh(ctx, ma, srcA)
	}
	if err == nil {
		err = requireOutwardOperand(ctx, op, 0, bmA, replay)
	}
	if err != nil {
		if errors.Is(err, decaderr.ErrUnsupported) {
			err = meshbool.ExpectedBoolean(meshbool.BooleanExpectedUnsupported, err)
		}
		return Evaluation{}, err
	}
	var bmB *meshbool.BoolMesh
	if replay != nil {
		bmB, err = PrepBoolMeshReplay(ctx, mb, srcB, !hasShifts && !retainedPlaneSlabDisabled(ctx), replay)
	} else if hasShifts {
		bmB, err = prepBoolMesh(ctx, mb, srcB, false)
	} else {
		bmB, err = PrepBoolMesh(ctx, mb, srcB)
	}
	if err == nil {
		err = requireOutwardOperand(ctx, op, 1, bmB, replay)
	}
	if err != nil {
		if errors.Is(err, decaderr.ErrUnsupported) {
			err = meshbool.ExpectedBoolean(meshbool.BooleanExpectedUnsupported, err)
		}
		return Evaluation{}, err
	}
	// A refined operand (agent-docs/body-refine-design.md §3, R6) carries a
	// surface bound per facet: its true boundary near the facet lies within
	// that of the facet, which is all a slab half-width states. The rim
	// composition and the held-mesh gate read the smaller of it and the
	// crossing bound; vertex bounds, and so every reading of the new result's
	// old rims, keep the crossing record. A moved copy adds its move.
	surfaceMove := shiftDisplacement
	if coneMove != nil {
		surfaceMove = max(surfaceMove, coneMove.distance)
	}
	switch {
	case gateOnly(ctx):
		readLower(a, bmA)
		readLower(b, bmB)
	case leavesGates(ctx, replay, fixed):
		bmA.Lower = true
		carryLower(a, bmA)
		carryLower(b, bmB)
	}
	surfaces, err := readNearSurfaces(ctx, a, b, bmA, bmB, surfaceMove)
	if err != nil {
		return Evaluation{}, err
	}
	// moved says that the second operand, or a source of either, is off its own place. A mesher's moved copy is not: it holds
	// the true operand, which stays put, and its vertices are not the ones a body marks.
	moved := hasShifts || coneMove != nil || fixed != nil
	markUnplaced(a, ma, bmA, earlier.Distance > 0)
	markUnplaced(b, unmoved, bmB, moved)
	var sidesA, sidesB []meshbool.CapSide
	if replay == nil && fixed == nil {
		if (a.HasPlacedSlabs() || b.HasPlacedSlabs()) && !retainedPlaneSlabDisabled(ctx) {
			if a.HasPlacedSlabs() {
				bmA.SetPlacedSlabMesh(ma)
			}
			if b.HasPlacedSlabs() && !hasShifts && coneMove == nil {
				bmB.SetPlacedSlabMesh(mb)
			}
		}
		surfaceSlabs(a, ma, bmA, 0)
		slabMove := shiftDisplacement
		if coneMove != nil {
			slabMove = coneMove.distance
		}
		surfaceSlabs(b, mb, bmB, slabMove)
		cornerSlabs(a, ma, bmA, 0)
		cornerSlabs(b, mb, bmB, slabMove)
		bmA.Surface, bmA.Late = operandSurface(a, ma, 0)
		bmB.Surface, bmB.Late = operandSurface(b, mb, slabMove)
		if s := ma.Settled.Of(bmA.Verts, bmA.Tris); s != nil {
			bmA.VertKeys = s.Keys
		}
		if s := mb.Settled.Of(bmB.Verts, bmB.Tris); s != nil {
			bmB.VertKeys = s.Keys
		}
		// A shifted, grown or fixed-tool attempt admits no coplanar pair, so
		// the facets stay not exact (agent-docs/coplanar-contact-design.md §3.1).
		if !hasShifts {
			if err := bmA.SetExactFacets(ma); err != nil {
				return Evaluation{}, err
			}
			if err := bmB.SetExactFacets(mb); err != nil {
				return Evaluation{}, err
			}
			// Coplanar planar faces whose outlines keep their arrangement are admitted like exact ones
			// (agent-docs/flush-contact-design.md §4.5).
			budget := proofbound.NewWorkBudget(ctx)
			meshbool.AttachFlushFaces(ma, mb, bmA, bmB, flushPlanar(a), flushPlanar(b), op, budget)
			if coneMove != nil {
				meshbool.AttachSharedCones(ma, mb, bmA, bmB, flushPlanar(a), flushPlanar(b), coneMove.apart)
			}
			// Caps whose operands lie on opposite sides of their plane are admitted too, whatever their outlines
			// (agent-docs/coplanar-contact-design.md §19).
			sidesA, sidesB = capSides(a), capSides(b)
			meshbool.AttachCapSides(bmA, bmB, sidesA, sidesB)
			// An unshifted Intersect also reads its seats: carrier-exact faces resting on each other, and the walls
			// that leave their planes (agent-docs/coplanar-contact-design.md §16).
			if op == meshbool.OpIntersect {
				if circular, ok := meshes.(*circleWallMesher); ok {
					meshbool.AttachCircleWallTrial(bmA, circular.trial)
				}
				placedA, err := placedCarriers(ctx, a, ma)
				if err != nil {
					return Evaluation{}, err
				}
				placedB, err := placedCarriers(ctx, b, mb)
				if err != nil {
					return Evaluation{}, err
				}
				bmA.SetSeats(ma, placedA)
				bmB.SetSeats(mb, placedB)
			}
		}
	} else if replay != nil && fixed == nil && !hasShifts {
		// The bounded pass reads the same exactness from the metered face table.
		if err := bmA.SetExactFacetsReplay(ctx, ma, replay); err != nil {
			return Evaluation{}, err
		}
		if err := bmB.SetExactFacetsReplay(ctx, mb, replay); err != nil {
			return Evaluation{}, err
		}
	}
	// A restating operand's facets where the pair meets must hold within the
	// pair tolerance; the gate reads them on the contact classification below
	// (agent-docs/faceted-vertex-bounds-design.md §5). Any other operand is ungated.
	chain := chaintol.Of(ctx)
	bmB.AcrossFlat = op == meshbool.OpIntersect
	if restatingA {
		if fixed != nil {
			configureChainGate(bmA, tolMM, proofbound.AbsSumUpper(tolMM, targetAllowance))
		} else {
			configureChainGate(bmA, tolMM, chain)
		}
	}
	if restatingB {
		// A moved operand's facets carry the move in their bounds, which the
		// gate would read as a coarse mesh. The move is what the gap tolerance
		// permits and the composition of the result's bounds charges it, so the
		// gate allows the growth of the mesh bound the move charged.
		if fixed != nil || replay != nil && hasShifts {
			configureChainGate(bmB, tolMM, proofbound.AbsSumUpper(tolMM, mb.Bound-unmoved.Bound))
		} else {
			configureChainGate(bmB, tolMM+(mb.Bound-unmoved.Bound), chain)
			// A copy held off a shared cone is no coarser than the operand's own mesh, so its move is allowed on top.
			if coneMove != nil {
				bmB.Gate = proofbound.AbsSumUpper(bmB.Gate, coneMove.distance)
			}
		}
	}
	if err := ctx.Err(); err != nil {
		return Evaluation{}, err
	}
	// Only an unshifted ordinary operand's source records authenticate its
	// current carrier. A single bounded meter covers both operands.
	if trial, ok := ctx.Value(torusSlabTrialKey{}).(*proofbound.ReplayBudget); ok && !hasShifts && coneMove == nil && fixed == nil && replay == nil {
		budget := trial.WorkBudget(ctx)
		if err := bmA.TightenTorusSlabs(ma, budget); err != nil {
			return Evaluation{}, err
		}
		if err := bmB.TightenTorusSlabs(mb, budget); err != nil {
			return Evaluation{}, err
		}
	}
	// One memo per call, over exactly the two prepared operand tessellations
	// the gate and the mesh pass both walk; it is dropped when the call
	// returns (meshbool.ContactMemo).
	var memo *meshbool.ContactMemo
	if replay != nil {
		memo, err = meshbool.NewReplayContactMemo(ctx, bmA, bmB, replay)
		if err != nil {
			return Evaluation{}, err
		}
	} else {
		memo = meshbool.NewContactMemo(bmA, bmB)
		memo.SkipEmpty = gateOnly(ctx)
		memo.KindOnly = memo.SkipEmpty
	}
	station, matchedStations := meshes.(*stationMesher)
	matchedStations = matchedStations && station.matches(a, b, ma, mb)
	if matchedStations && !hasShifts && fixed == nil && replay == nil {
		ctx = meshbool.WithAxialRims(ctx, bmA, bmB, ma, mb, station.rims, station.budget)
	}
	var loftUnion *loftUnionFacets
	if source, ok := ctx.Value(loftUnionSourceKey{}).(loftUnionSource); ok && op == meshbool.OpCut &&
		!hasShifts && coneMove == nil && fixed == nil && replay == nil && capFace == nil && coneFace == nil && mbDecide == mb {
		loftUnion, err = prepareLoftUnionBinding(ctx, source, b, mb, bmB, meshes, chordB)
		if err != nil {
			if ctx.Err() != nil {
				return Evaluation{}, ctx.Err()
			}
			if !errors.Is(err, decaderr.ErrUnsupported) {
				return Evaluation{}, err
			}
			loftUnion = nil
		}
	}
	localCut := false
	if ctx.Value(wholeCutTrialKey{}) == true && op == meshbool.OpCut && !hasShifts && coneMove == nil && ordered == nil && fixed == nil && replay == nil && capFace == nil && coneFace == nil {
		localCut, err = bindWholeCut(ctx, a, b, ma, mb, bmA)
		if err != nil {
			return Evaluation{}, err
		}
		if localCut {
			defer func() { bmA.CutGateBounds = nil }()
		}
	}
	// Operands that lie on opposite sides of one plane and share a disc of it meet only there, so the gate has
	// nothing a chord could hide (agent-docs/coplanar-contact-design.md §19.3). Only the unshifted live attempt
	// carries cap sides: a moved operand no longer lies on its side of the plane.
	separated := false
	if replay == nil && fixed == nil && !hasShifts && capFace == nil && coneFace == nil {
		if separated, err = separatedUnmoved(ctx, op, a, b, bmA, bmB, sidesA, sidesB); err != nil {
			return Evaluation{}, err
		}
	}
	leaveGates := leavesGates(ctx, replay, fixed)
	// The scan of a cone move chooses the route: a move that folds declines the join, and the ordinary evaluation
	// follows. No check left to verification could make that choice, so it runs here.
	if coneMove != nil {
		if err := boolshift.RefuseMovedFold(ctx, coneMove.unmoved, mb); err != nil {
			return Evaluation{}, err
		}
	}
	bmA.LeaveChainGate, bmB.LeaveChainGate = leaveGates, leaveGates
	// The Boolean this gate answers for is built, so a gap between the operands' source planes decides the pair. A pair
	// read without a built result keeps the refusal, which starts its shifted retry (agent-docs/gap-tolerance-design.md §5.2).
	// Each operand also names the planes its features built, and the moved one names their images. The gate reads the
	// moved operand against the solid the result states, so its bounds leave out the move.
	bmA.SourcePlanes = gateOnly(ctx)
	if replay == nil && fixed == nil && !retainedPlaneSlabDisabled(ctx) {
		grooves, split := meshbool.ThreadWallsOf(ctx), meshbool.SplitSurfacesOf(ctx)
		of, name := trueSurfaces(grooves, split, groups[:targetFaces], srcA, 0)
		bmA.TrueSurfaceOf = of
		loadCoilWalls(bmA, a, grooves, name)
		if hasShifts {
			// The groups of a moved operand name the moved surfaces (boolshift.MovedGroup), but the maps still name the
			// unmoved ones. The first operand never moves.
			grooves, split = nil, nil
		}
		of, name = trueSurfaces(grooves, split, groups[targetFaces:], srcB, targetFaces)
		bmB.TrueSurfaceOf = of
		if !hasShifts {
			loadCoilWalls(bmB, b, grooves, name)
		}
		if !moved {
			bmA.ExactSurfaceOf, bmA.NoExactCylinder = exactSurfaces(a, ma, walls[0])
			bmB.ExactSurfaceOf, bmB.NoExactCylinder = exactSurfaces(b, mb, walls[1])
		}
		if !moved && slices.ContainsFunc(groups, restsSurface) {
			bmA.StatedSurfaceOf, _ = trueSurfaces(nil, nil, groups[:targetFaces], srcA, 0)
			bmB.StatedSurfaceOf, _ = trueSurfaces(nil, nil, groups[targetFaces:], srcB, targetFaces)
			bmA.CreaseLiesIn, bmB.CreaseLiesIn = creaseLiesIn(a, ma), creaseLiesIn(b, mb)
		}
	}
	// The rim's corners read the same planes and bounds in every attempt (faceted-vertex-bounds-design §3.2.1), so a replay
	// that moves its only piece names them too.
	moves := shifts
	if sh, ok := ordered.Single(replay); ok {
		moves = map[int]boolshift.PieceShift{0: sh}
	}
	// planesMoved says that bmB names the exact images of b's planes under this attempt's move alone.
	planesMoved := false
	var planesUnmoved func(facet int) (meshbool.SourcePlane, bool)
	if (ordered == nil || moves != nil) && !(earlier.Distance > 0) && !retainedPlaneSlabDisabled(ctx) {
		bmA.SourcePlaneOf = sourcePlanes(a, ma, walls[0])
		bmB.SourcePlaneOf = sourcePlanes(b, unmoved, walls[1])
		if hasShifts {
			planesUnmoved = bmB.SourcePlaneOf
			bmB.SourcePlaneOf = boolshift.MovedPlanes(unmoved, piecesB, moves, bmB.SourcePlaneOf)
			planesMoved = true
			// The move keeps a plane a plane and its normal, so a face's facets still share one.
			sheetB := sheets(b, unmoved, walls[1])
			movedB := boolshift.MovedPlanes(unmoved, piecesB, moves, func(facet int) (meshbool.SourcePlane, bool) {
				plane, _, ok := sheetB(facet)
				return plane, ok
			})
			bmA.SheetOf = sheets(a, ma, walls[0])
			bmB.SheetOf = func(facet int) (meshbool.SourcePlane, *topo.Face, bool) {
				_, face, ok := sheetB(facet)
				if !ok {
					return meshbool.SourcePlane{}, nil, false
				}
				plane, ok := movedB(facet)
				return plane, face, ok
			}
			if bmB.DecidedBound, err = topobuild.VertexBounds(mbDecide); err != nil {
				return Evaluation{}, err
			}
		}
		bmA.SourceBound, bmB.SourceBound = pieceBounds(ma), pieceBounds(mbDecide)
	}
	var proximityErr error
	var unmovable *moveSearch
	if !separated && !leaveGates {
		if replay != nil {
			proximityErr = meshbool.RefuseUndecidableProximityReplay(ctx, ma, mbDecide, bmA, bmB, memo, capFace, coneFace, replay)
		} else if inset, ok := meshes.(*radialInsetMesher); ok && inset.stockFirst && !hasShifts && fixed == nil && a == inset.body && ma == inset.mesh {
			proximityErr = meshbool.RefuseProximityWithPlaneEvidence(ctx, mbDecide, ma, bmB, bmA, meshbool.NewContactMemo(bmB, bmA), nil, nil, inset.budget.WorkBudget(ctx))
		} else if matchedStations && !hasShifts && fixed == nil && a == station.disk.body {
			// The penetration witness searches the first operand's faces first.
			// Use the same flange-first proof for either spelling of this Union.
			proximityErr = meshbool.RefuseUndecidableProximity(ctx, mbDecide, ma, bmB, bmA, meshbool.NewContactMemo(bmB, bmA), nil, nil)
		} else {
			var planeBudget *proofbound.WorkBudget
			if inset, ok := meshes.(*radialInsetMesher); ok && !hasShifts && fixed == nil {
				planeBudget = inset.budget.WorkBudget(ctx)
			}
			var faceEvidence func(*topo.Face, *topo.Face) (bool, error)
			if op == meshbool.OpCut && !hasShifts && coneMove == nil && fixed == nil && capFace == nil && coneFace == nil {
				faceEvidence = directLoftCapContactEvidence(ctx, ma, bmA, b, mbDecide, bmB)
				if faceEvidence == nil && loftUnion != nil {
					faceEvidence = loftUnionCapEvidence(ctx, loftUnion, ma, bmA, proofbound.NewStrictReplayBudget().WorkBudget(ctx))
				}
			}
			gate := ctx
			if fold != nil && growsAll(shifts) {
				// The growth search reads only whether a step still meets something (growShifted).
				gate = meshbool.WithFirstContactOnly(ctx)
			}
			if !hasShifts && fixed == nil && coneMove == nil && searchesMove(ctx, op, a, b, meshes) {
				unmovable = newMoveSearch(op, gaptol.Reach(ctx), boolshift.PiecesOf(mbDecide))
				gate = meshbool.WithContactStop(ctx, unmovable.add)
			}
			proximityErr = meshbool.RefuseProximityWithFaceEvidence(gate, ma, mbDecide, bmA, bmB, memo,
				capFace, coneFace, planeBudget, faceEvidence)
		}
	}
	var contact *meshbool.TouchContactError
	if !separated && op == meshbool.OpUnion && replay == nil && fixed == nil && !hasShifts &&
		capFace == nil && coneFace == nil &&
		(proximityErr == nil || errors.As(proximityErr, &contact)) {
		// A gate that stopped early may have left the held contact unread, or a chain-depth refusal.
		near := unmovable != nil && unmovable.stopped || memo.HasHeldContact()
		if leaveGates {
			near, err = meshbool.FacetBoxesMeet(ctx, bmA, bmB)
		}
		if err == nil && near {
			separated, err = separatedPrismWallContact(ctx, a, b, bmA, bmB, sidesA, sidesB)
		}
		if unmovable.rescans(separated, err) {
			return evaluate(withoutMoveSearch(ctx), op, a, b, meshes, chordScale, capFace, coneFace, twins, shifts, ordered,
				replay, fixed, targetAllowance)
		}
		if err != nil {
			return Evaluation{}, err
		}
		if separated {
			proximityErr = nil
		}
	}
	if err := proximityErr; err != nil {
		err = meshbool.StagingError(op, err)
		if errors.Is(err, decaderr.ErrUnsupported) {
			err = meshbool.ExpectedBoolean(meshbool.BooleanExpectedContact, err)
		}
		return Evaluation{}, err
	}
	if err := fold.settle(); err != nil {
		return Evaluation{}, err
	}
	if err := ctx.Err(); err != nil {
		return Evaluation{}, err
	}
	if gateOnly(ctx) {
		return Evaluation{}, nil
	}
	if leaveGates && !hasShifts && !separated && capFace == nil && coneFace == nil && !retainedPlaneSlabDisabled(ctx) {
		if err := refuseNearFlush(ctx, op, ma, mb, bmA, bmB, sourcePlanes(a, ma, walls[0]), sourcePlanes(b, mb, walls[1])); err != nil {
			return Evaluation{}, err
		}
	}
	var kept []meshbool.KeptFacet
	var maxRim, surface float64
	var late *meshbool.LateSurface
	// coplanarKeys is what the coplanar pass accepted, nil when it accepted
	// nothing (agent-docs/coplanar-contact-design.md §5).
	var coplanarKeys *meshbool.ContactKeys
	// rerunErr is the refusal of the wider run the mesh pass already tried (atNearCorner).
	var rerunErr error
	// The occupancy record (agent-docs/body-refine-design.md §5) is tracked on
	// the ordinary Union path only. deepTerm stays +Inf, which no record
	// admits, on every path that does not report it.
	deepTerm := math.Inf(1)
	var sites [][2]r3.Vec
	var occA, occB *occupancy.Record
	var pokesA, pokesB, deltaA, deltaB []float64
	// A gap-shift retry moves b's held mesh by at most shiftDisplacement and
	// leaves the true operand where it was (agent-docs/gap-tolerance-design.md
	// §4), so b's record holds once its leaves' bounds and drift grow by that.
	_, radiallyInset := meshes.(*radialInsetMesher)
	trackOccupancy := !localCut && !separated && !matchedStations && !radiallyInset && (op == meshbool.OpUnion || op == meshbool.OpCut) &&
		replay == nil && ordered == nil && fixed == nil && capFace == nil && coneFace == nil
	if trackOccupancy {
		if occA = occupancyleaf.Of(a, ma); occA != nil {
			own, displacement := unmoved, shiftDisplacement
			if coneMove != nil {
				own, displacement = coneMove.unmoved, coneMove.distance
			}
			if occB = occupancyleaf.Of(b, own); occB != nil && (hasShifts || coneMove != nil) {
				occB = occB.Shifted(displacement)
			}
			if occB != nil {
				deltaA, deltaB = occupancyleaf.BodyDeltas(a, ma), occupancyleaf.BodyDeltas(b, mb)
				bmA.Bulge, pokesA = occupancyleaf.BulgesPokes(occA, ma, deltaA)
				if op == meshbool.OpCut {
					// A tool facet's bulge is how far the true tool reaches past
					// it: the tool mesh's own two-sided bound.
					bmB.Bulge = deltaB
				} else {
					bmB.Bulge, pokesB = occupancyleaf.BulgesPokes(occB, mb, deltaB)
				}
			}
		}
	}
	var replayKeys *meshbool.ReplayKeys
	recordLower := false
	var flat meshbool.FlatBounds
	if replay != nil {
		replayKeys, err = meshbool.NewReplayKeysBounded(ctx, replay)
		if err != nil {
			return Evaluation{}, err
		}
		kept, maxRim, coplanarKeys, err = meshbool.MeshBooleanReplayWithKeys(ctx, op, bmA, bmB, memo, replay, replayKeys)
	} else {
		var stats meshbool.Stats
		if op == meshbool.OpCut && !hasShifts && coneMove == nil && fixed == nil && capFace == nil && coneFace == nil && mbDecide == mb {
			// An unshifted ordinary Cut may classify an edge its target shares with a direct loft
			// when source records prove it (agent-docs/coplanar-contact-design.md §22).
			if cert := newDirectLoftEdgeCertifier(ma, bmA, b, mb, bmB); cert != nil {
				memo.SharedEdges = cert
			} else if loftUnion != nil {
				if source := newDirectLoftEdgeCertifier(ma, bmA, loftUnion.loftBody, loftUnion.original, loftUnion.oldBool); source != nil {
					memo.SharedEdges = &mappedLoftEdgeCertifier{binding: loftUnion, source: source}
				}
			}
		}
		// Only an occupancy record reads the memo after this pass (composeOccupancy).
		memo.Closed = bmA.Bulge == nil
		if op == meshbool.OpUnion {
			bmA.RimLimit = dPair
		}
		pass := ctx
		if fixed == nil {
			pass = atNearCorner(ctx, surfaces, bmA, meshes, func(wide []meshbool.CornerReach) error {
				again, err := evaluate(nearWideCorners(ctx, wide), op, a, b, meshes, chordScale, capFace, coneFace, twins,
					shifts, ordered, replay, fixed, targetAllowance)
				if err == nil || ctx.Err() != nil {
					return &rerunDoneError{ev: again, err: err}
				}
				// The pass goes on: a refusal it reaches before the later test stands, and that test answers with this one.
				rerunErr = err
				return nil
			})
		}
		kept, stats, err = meshbool.MeshBooleanStats(pass, op, bmA, bmB, memo)
		if done, ok := errors.AsType[*rerunDoneError](err); ok {
			return done.ev, done.err
		}
		recordLower, flat = stats.Lower, stats.Flat
		maxRim, surface, late = stats.MaxRim, stats.Surface, stats.Late
		coplanarKeys = stats.Coplanar
		if trackOccupancy && bmA.Bulge != nil {
			deepTerm, sites = localDeepTerm(op, occA, occB, pokesA, pokesB, deltaA, deltaB, stats.Contacts)
		}
	}
	if err == nil && rimsplit.Of(ctx) {
		charge := meshbool.ReplaySpreadBudget(ctx, replay)
		kept, err = meshbool.SplitSpread(ctx, kept, bmA, bmB, tolMM, charge)
	}
	if err != nil {
		if op == meshbool.OpIntersect && bmA.Flush.SharedCarrierPlane() {
			var touch *meshbool.TouchContactError
			if errors.As(err, &touch) && touch.What == meshbool.TouchCoplanar {
				touch.SharedCarrierPlane = true
			}
		}
		return Evaluation{}, meshbool.StagingError(op, err)
	}
	if len(kept) == 0 {
		err := fmt.Errorf(`%w: the %s result is empty`, decaderr.ErrBooleanFailed, op)
		apart, readErr := surfaces.clear(ctx)
		if readErr != nil {
			return Evaluation{}, readErr
		}
		if surfaces.refused {
			// The held facets say nothing beside a patch without a bound, and no body is left to state that. Only boxes that
			// hold the true solids still prove an Intersect empty.
			apart = op == meshbool.OpIntersect && measurement.BoxesDisjoint(a.StatedBounds(ctx), b.StatedBounds(ctx))
			if err := ctx.Err(); err != nil {
				return Evaluation{}, err
			}
			if !apart {
				return Evaluation{}, meshbool.ErrUnprovenCorner()
			}
		} else if surfaces.loose {
			// The attempt left loose bounds out of the facets beside the other operand. They hold, so the emptiness is
			// decided with them taken in.
			return evaluate(withLoosePatches(ctx), op, a, b, meshes, chordScale, capFace, coneFace, twins, shifts, ordered,
				replay, fixed, targetAllowance)
		}
		if !apart {
			return evaluate(context.WithValue(ctx, wideCornersKey{}, []meshbool.CornerReach(nil)), op, a, b, meshes, chordScale, capFace,
				coneFace, twins, shifts, ordered, replay, fixed, targetAllowance)
		}
		missed := missedVolume(ma, mb)
		if hasShifts {
			return Evaluation{}, meshbool.EmptyByFacets(meshbool.ExpectedBooleanAfterShift(err, shiftDisplacement, gaptol.Reach(ctx)), missed)
		}
		return Evaluation{}, meshbool.EmptyByFacets(meshbool.ExpectedBoolean(meshbool.BooleanExpectedEmpty, err), missed)
	}
	if err := ctx.Err(); err != nil {
		return Evaluation{}, err
	}
	var stitched *meshbool.StitchedMesh
	var lowerFigures []float64
	if replay != nil {
		stitched, err = meshbool.StitchFacetsReplayContact(ctx, kept, replay, replayKeys, coplanarKeys)
	} else {
		opts := meshbool.StitchOptions{Coplanar: coplanarKeys, SimplifyPlanar: true, WeldUnwritable: true}
		if !hasShifts {
			opts.Operands = [2]meshbool.StitchOperand{
				{Verts: bmA.Verts, Tris: bmA.Tris, Settled: ma.Settled},
				{Verts: bmB.Verts, Tris: bmB.Tris, Settled: mb.Settled},
			}
		}
		opts.Lower = recordLower
		stitched, err = meshbool.StitchFacetsWith(ctx, kept, opts)
		if err == nil {
			lowerFigures = stitched.LowerBound
		}
	}
	if err != nil {
		if errors.Is(err, decaderr.ErrUnsupported) {
			err = meshbool.ExpectedBoolean(meshbool.BooleanExpectedUnsupported, err)
		}
		return Evaluation{}, err
	}
	if err := ctx.Err(); err != nil {
		return Evaluation{}, err
	}

	// Bound composition (§9, the verification-design shapes; the helpers own
	// every mechanism — internal/proofbound/bounds.go). The volume error obeys the
	// symmetric-difference identity |1_{A∘B} − 1_{A'∘B'}| ≤ |1_A − 1_A'| +
	// |1_B − 1_B'| for all three ops, so it is the sum of the operands' own
	// symmetric-difference bounds — each δ · (that operand's held area) — plus
	// what the final float rounding can move. The BOUNDARY bound is a different
	// question, answered per vertex (agent-docs/faceted-vertex-bounds-design.md §3):
	// a vertex the boolean itself creates sits at the crossing of two chord
	// PLANES, so it is displaced by its own facet pair's trim-amplified
	// (δ(t_A) + δ(t_B))/sin θ, not by δ, and the stitch adds each vertex's own
	// weld. The amplification is refused where it reaches the pair diameter.
	if err := meshbool.RefuseRimPastPair(maxRim, dPair); err != nil {
		return Evaluation{}, meshbool.ExpectedBoolean(meshbool.BooleanExpectedUnsupported, err)
	}
	symA, err := meshbool.OperandSymDiff(ma.BoundaryOK, ma.SymDiffOK, ma.VolSymDiff)
	if err != nil {
		return Evaluation{}, meshbool.ExpectedBooleanForOperand(meshbool.BooleanExpectedVolumeProof, 0, err)
	}
	symB, err := meshbool.OperandSymDiff(mb.BoundaryOK, mb.SymDiffOK, mb.VolSymDiff)
	if err != nil {
		return Evaluation{}, meshbool.ExpectedBooleanForOperand(meshbool.BooleanExpectedVolumeProof, 1, err)
	}
	// The final rounding's own volume error is what its vertex displacement
	// sweeps out over the surface it acted on — the stitched surface BEFORE the
	// weld dropped any collapsed facet from it (StitchedMesh.RoundingVolumeBound).
	// The held mesh's area is the WRONG yardstick here: a dropped facet is
	// missing from it, and its swept volume would go uncharged. The area the
	// weld dropped is likewise missing from every area the result reports, so
	// it joins the operands' own chord deficit in areaSlack, as does the area a
	// split of a nearly flat facet changed (StitchedMesh.RoundingAreaBound).
	roundVol := stitched.RoundingVolumeBound()
	volSymDiff, areaSlack := booleanProofBounds(
		symA, symB, roundVol,
		ma.AreaSlack, mb.AreaSlack, stitched.RoundingAreaBound(),
	)
	if replay != nil {
		if err := replay.SpendWork(ctx, uint64(len(stitched.Tris))); err != nil {
			return Evaluation{}, err
		}
	}
	payload := facetedrecord.Payload{
		InsetRim:    insetRim,
		Verts:       stitched.Verts,
		Settled:     stitched.Settled,
		VertexBound: stitched.VertexBound,
		Tris:        stitched.Tris,
		Src:         stitched.Src,
		Groups:      groups,
		MeshBound:   facetproof.FacetBoundMax(stitched.Tris, stitched.VertexBound),
		VolSymDiff:  volSymDiff,
		AreaSlack:   areaSlack,
		DPair:       dPair,
		Xform:       r3.Identity(),
		LoftProof:   ma.LoftProof || mb.LoftProof,
	}
	// Between exact operands the held solid is the true one, so its corners are too.
	exact := !slices.ContainsFunc(append(slices.Clone(bmA.VertexBound), bmB.VertexBound...), func(b float64) bool { return b != 0 })
	if replay == nil && fixed == nil && coneMove == nil && !movesOperand(meshes) && earlier.Distance == 0 && !bmA.UnprovenCorner &&
		(exact && !hasShifts || coplanarKeys == nil && !bmA.SkippedCorner && rimsSettled(a) && rimsSettled(b)) {
		payload.BindSettledRims()
	}
	// The pair's volume errors keep their places only where each mesh stands for
	// its own operand and no contact was snapped. A gap-shifted mesh does: its
	// volume error covers its shift. One whose sources an earlier shift moved
	// does not state the true operand's volume. Whether an operand's surface check has refused is not asked
	// (Body.Unproven): that would depend on who has read the operand before. Only this attempt's own whole read counts.
	standing := replay == nil && fixed == nil && !(earlier.Distance > 0) && coneMove == nil && !movesOperand(meshes) &&
		capFace == nil && coneFace == nil && (hasShifts || mbDecide == mb) && !insetRim && !bmA.UnprovenCorner && !a.AssumesCorner() && !b.AssumesCorner() && !surfaces.whole
	located := standing && coplanarKeys == nil
	// A coplanar contact keeps a Cut's or a Union's volume errors from being located, but not its area from being
	// read (agent-docs/evaluator-design.md §9 "Area beside a coplanar contact"). That read is extra, so under a
	// carried work budget it is left out: its steps could run out what a later step needs.
	flush := standing && coplanarKeys != nil && op != meshbool.OpIntersect && proofbound.CarriedWork(ctx) == nil
	var pair locatedPair
	if located {
		pair, err = locatePair(proofbound.NewWorkBudget(ctx), ma, mb)
		if err != nil {
			return Evaluation{}, err
		}
		payload.Located = topo.NewLocatedError(payload.Verts, payload.Tris, volSymDiff, pair.cells, proofbound.AbsSumUpper(pair.rest, roundVol))
	}
	if surface > 0 {
		payload.BindBoundary(proofbound.AbsSumUpper(surface, stitched.Move))
	}
	payload.BindLateBoundary(late.Moved(1, stitched.Move))
	if replay == nil && !hasShifts && coplanarKeys == nil {
		slabs, err := bmA.FacetSlabs(ctx, bmB, stitched)
		if err != nil {
			return Evaluation{}, err
		}
		payload.BindFacetSlabs(slabs)
	}
	if replay == nil && !hasShifts && !moved && !movesOperand(meshes) && earlier.Distance == 0 {
		payload.Flat = flatResult(stitched, flat, [2][]int{bmA.Src, bmB.Src}, [2]*topo.Mesh{ma, mb})
	}
	if op == meshbool.OpCut && replay == nil && fixed == nil && !moved && !movesOperand(meshes) &&
		earlier.Distance == 0 && coplanarKeys == nil && !insetRim {
		payload.CarrySectionWalls(ctx, a, b, ma, mb, bmA, bmB)
	}
	if stitched.Held != nil {
		payload.HeldChecks = []*topo.HeldCheck{stitched.Held}
	}
	if chainRefusal := errors.Join(bmA.ChainRefusal, bmB.ChainRefusal); leaveGates && (!separated || hasShifts || chainRefusal != nil) {
		if chainRefusal != nil {
			chainRefusal = meshbool.StagingError(op, chainRefusal)
		}
		payload.HeldChecks = append(payload.HeldChecks, gateAttempt{values: ctx, op: op, a: a, b: b, meshes: meshes,
			chordScale: chordScale, capFace: capFace, coneFace: coneFace, shifts: shifts, chain: chainRefusal}.heldCheck())
	}
	if bmA.UnprovenCorner {
		payload.HeldChecks = append(payload.HeldChecks, topo.NewUnprovenCheck(meshbool.ErrUnprovenCorner()))
	}
	window, wide, apart, err := bmA.Corners.Clear(ctx, surfaces.left, surfaces.margin)
	if err != nil {
		return Evaluation{}, err
	}
	if !apart {
		// A corner was read so far around that it may have met an operand's unread patch.
		if rerunErr != nil {
			return Evaluation{}, rerunErr
		}
		return evaluate(nearWideCorners(ctx, wide), op, a, b, meshes, chordScale, capFace, coneFace, twins,
			shifts, ordered, replay, fixed, targetAllowance)
	}
	quick := quickUnion(op, moved || replay != nil || insetRim, a, b, bmA)
	if err := bindSurface(ctx, &payload, a, b, surfaces, window, wide, stitched.Move, bmA, bmB, dPair, quick); err != nil {
		return Evaluation{}, err
	}
	if bmA.UnprovenCorner || a.AssumesCorner() || b.AssumesCorner() {
		if wide := topo.PairWideBound(dPair, a, b); wide != nil {
			payload.BindWide(wide)
			// The centroid's yardstick must span the true body too.
			payload.DPair = max(payload.DPair, wide.Reach)
		}
	}
	// An unshifted live Union carries each operand's cap side that the other operand stays strictly inside
	// (agent-docs/coplanar-contact-design.md §20.1).
	if op == meshbool.OpUnion && !hasShifts && replay == nil && fixed == nil {
		records := unionCapSides(sidesA, sidesB, facesA, facesB, ma, mb, bmA, bmB, stitched)
		if separated {
			records, err = carrySeparatedUnionSides(&payload, records, facesA, facesB, ma, mb, bmA, bmB, stitched)
			if err != nil {
				return Evaluation{}, err
			}
		}
		bindCapSides(&payload, records)
	}
	// A Cut's result lies inside its target, so it keeps the target's cap sides (§20.1).
	if op == meshbool.OpCut && !hasShifts && replay == nil && fixed == nil {
		records, err := targetCapSides(ctx, sidesA, facesA, b, bmA, bmB, stitched)
		if err != nil {
			return Evaluation{}, err
		}
		bindCapSides(&payload, records)
	}
	if circular, ok := meshes.(*circleWallMesher); ok {
		bindCapSides(&payload, intersectCapSides(circular.trial, facesA, facesB, stitched))
	}
	if trackOccupancy && bmA.Bulge != nil {
		payload.Occupancy = composeOccupancy(ctx, op, occA, occB, bmA, bmB, ma, mb, memo, stitched.Round, deepTerm, sites, coplanarKeys != nil)
		if payload.Occupancy != nil {
			payload.Occupancy.Mesh = occupancy.Bind(payload.Verts, payload.Tris)
		}
	}

	if err := ctx.Err(); err != nil {
		return Evaluation{}, err
	}
	var audit *facetproof.MeshAudit
	if replay != nil {
		var ok bool
		audit, ok, err = facetproof.AuditFacetedMeshReplay(ctx, replay.WorkBudget(ctx), payload.Verts, payload.Tris)
		if err == nil && !ok {
			err = fmt.Errorf("%w: bounded result audit refused", decaderr.ErrUnsupported)
		}
	} else {
		audit, err = facetproof.AuditFacetedMeshCarried(ctx, payload.Verts, payload.Tris, payload.Settled)
		if errors.Is(err, facetproof.ErrFlatShell) {
			err = &FlatResultError{Err: err}
		}
	}
	if err != nil {
		return Evaluation{}, err
	}
	var volume, volumeBound float64
	var volumeRat *big.Rat
	if replay != nil {
		var ok bool
		volume, volumeBound, volumeRat, ok, err = facetproof.VolumeFromAuditReplay(ctx, replay.WorkBudget(ctx), audit, payload.VolSymDiff)
		if err == nil && !ok {
			err = fmt.Errorf("%w: bounded volume proof refused", decaderr.ErrUnsupported)
		}
	} else {
		volume, volumeBound, volumeRat, err = VolumeReading(ctx, audit, payload.VolSymDiff)
	}
	if err != nil {
		return Evaluation{}, err
	}
	volumeRounding := proofbound.AbsSumUpper(roundVol, proofbound.RatAbsDiff(volumeRat, volume))
	// The mesh audit and occupied-volume reading certify this Boolean result
	// as a source for a later positive similarity. No unbuilt result is marked.
	payload.BooleanSimilaritySource = true
	if err := ctx.Err(); err != nil {
		return Evaluation{}, err
	}
	defer payload.Settled.Release()
	var area, flushArea *measurement.Measurement
	var contained *topo.Body
	whole := !hasShifts && len(bmA.Tris) == len(ma.Triangles) && len(bmB.Tris) == len(mb.Triangles)
	if located && whole {
		read, unclear, ok, err := pairArea(ctx, op, a, b, ma, mb, bmA, bmB, stitched, false)
		if err != nil {
			return Evaluation{}, err
		}
		if ok {
			area = &read
		}
		traceArea(ctx, ma, mb, bmA, bmB, stitched)
		// The mesh's own bound moves the edges it holds. The true bodies can meet where it holds none, but only in
		// the close parts. Copies and later Booleans read the record, not the body's stated area.
		payload.AreaSlack = proofbound.AbsSumUpper(payload.AreaSlack, unclear)
		// The Boolean stands without this read, so only cancellation stops it here. Under a carried work budget it is
		// left out: its steps could run out what a later step needs.
		if op == meshbool.OpIntersect && proofbound.CarriedWork(ctx) == nil {
			moved := proofbound.AbsSumUpper(roundVol, stitched.RoundingAreaBound(), stitched.MoveArea, stitched.Move)
			k, err := containedOperand(proofbound.NewWorkBudget(ctx), unclear, moved, ma, mb, stitched)
			if cerr := ctx.Err(); cerr != nil {
				return Evaluation{}, cerr
			}
			if err == nil && k >= 0 {
				m, sym := []*topo.Mesh{ma, mb}[k], []float64{symA, symB}[k]
				v, dv, rat, err := VolumeReading(ctx, audit, sym)
				if cerr := ctx.Err(); cerr != nil {
					return Evaluation{}, cerr
				}
				if err == nil {
					// The result is operand k: its mesh stands for it with that operand's own errors alone.
					contained = []*topo.Body{a, b}[k]
					volume, volumeBound, volumeRat = v, dv, rat
					payload.VolSymDiff, payload.AreaSlack = sym, m.AreaSlack
					payload.Located = m.Located.Of(m.Vertices, m.Triangles, m.VolSymDiff).Moved(payload.Verts, payload.Tris, sym, 0)
				}
			}
		}
	} else if hasShifts {
		// The result holds the Boolean with the shifted second mesh. Where two walls lie on one another the shift
		// leaves it strips that the Boolean of the operands themselves lacks, or takes some away. No reading is
		// made here, so the close parts are charged alone, each facet of the second mesh with the shift added.
		unclear, err := closeParts(ctx, ma, mb, bmA, bmB, meshbool.Shifted{Shift: surfaceMove, Op: op, MovedPlanes: planesMoved, Unmoved: planesUnmoved})
		if err != nil {
			return Evaluation{}, err
		}
		payload.AreaSlack = proofbound.AbsSumUpper(payload.AreaSlack, unclear)
	}
	// Main's result stands without this read, so only cancellation stops the Boolean here.
	if flush && whole {
		read, _, ok, err := pairArea(ctx, op, a, b, ma, mb, bmA, bmB, stitched, true)
		if cerr := ctx.Err(); cerr != nil {
			return Evaluation{}, cerr
		}
		if err == nil && ok {
			flushArea = &read
		}
	}
	ev := Evaluation{area: area, flushArea: flushArea, Payload: payload, Volume: volume, VolumeBound: volumeBound, volumeRounding: volumeRounding, VolumeRat: volumeRat, Audit: audit, OperandAGroups: targetFaces}
	ev.bare = bareGroups(payload, tagged)
	if located && !hasShifts && op == meshbool.OpUnion && len(ma.Triangles) > 0 && len(mb.Triangles) > 0 {
		ev.box = unionBox(a.Bounds, b.Bounds)
	}
	if located {
		held := heldmass.Held{Verts: payload.Verts, Tris: payload.Tris, Same: payload.Settled.SameOf(ma.Vertices, ma.Triangles)}
		moved := payload.MeshBound
		ev.mass = func(ctx context.Context) (*heldmass.Reading, error) {
			return pair.mass(ctx, op, a, b, ma, mb, held, roundVol, moved, volumeBound)
		}
	}
	if contained != nil {
		// The result is that operand, so each reading it states holds for the result too.
		ev.area, ev.box = &contained.Area, &contained.Bounds
		ev.mass = func(context.Context) (*heldmass.Reading, error) {
			r := heldmass.Of(contained)
			return &r, nil
		}
	}
	if hasShifts {
		if replay != nil {
			if err := replay.ReserveArray(ctx, 1, uint64(unsafe.Sizeof(ShiftSummary{}))); err != nil {
				return Evaluation{}, err
			}
		}
		ev.Shift = &ShiftSummary{DisplacementBound: shiftDisplacement, AllowedReach: gaptol.Reach(ctx), Earlier: earlier.Distance > 0}
		if replay != nil {
			ev.ShiftCertificate, err = captureReplayShift(ctx, a, b, unmoved, mbDecide, mb, piecesB, groups[targetFaces:], ordered, tolMM, chordScale, shiftDisplacement, replay)
			if err != nil {
				return Evaluation{}, err
			}
		} else if op == meshbool.OpCut || op == meshbool.OpUnion && shiftsHaveSingleComponentAdjustment(shifts) &&
			!(earlier.Distance > 0) {
			ev.ShiftCertificate = captureShiftCertificate(ctx, a, b, unmoved, mbDecide, mb, piecesB,
				groups[targetFaces:], facesB, shifts, tolMM, chordScale, shiftDisplacement)
		}
		if (op == meshbool.OpCut || op == meshbool.OpUnion && shiftsHaveSingleComponentAdjustment(shifts)) &&
			ev.ShiftCertificate != nil && len(ma.Vertices) <= 65536 && len(ma.Triangles) <= 65536 {
			if replay != nil {
				ev.ShiftCertificate.targetMesh, err = snapshotShiftMesh(ctx, ma, replay)
				if err != nil {
					return Evaluation{}, err
				}
			} else {
				var captureErr error
				ev.ShiftCertificate.targetMesh, captureErr = captureOrdinaryShiftMesh(ctx, ma, proofbound.NewReplayTrialBudget())
				if captureErr != nil {
					ev.ShiftCertificate = nil
				}
			}
			if ev.ShiftCertificate != nil {
				floor, _ := booloperand.HeldFloor(a)
				ev.ShiftCertificate.targetChord = max(chordA, floor)
			}
		}
	}
	if lowerFigures != nil && slices.Equal(ev.Payload.Verts, stitched.Verts) &&
		slices.Equal(ev.Payload.VertexBound, stitched.VertexBound) {
		ev.Payload.SetLowerBound(lowerFigures)
	}
	ev.Chain = summarizeChainAllowance(bmA, 0, bmB, 1)
	if replay != nil {
		if err := replay.ReserveRecords(ctx, 2); err != nil {
			return Evaluation{}, err
		}
		if err := replay.ReserveArray(ctx, 2, uint64(unsafe.Sizeof(ChainAllowanceSummary{}))); err != nil {
			return Evaluation{}, err
		}
		for i, m := range [2]*meshbool.BoolMesh{bmA, bmB} {
			if m.ChainAllowanceUsed {
				if ev.Chains == nil {
					ev.Chains = make([]ChainAllowanceSummary, 0, 2)
				}
				ev.Chains = append(ev.Chains, ChainAllowanceSummary{Operand: i, TouchedBound: m.ChainTouchedBound, PairChordLimit: m.PairChordLimit, ChainAllowance: m.ChainAllowance})
			}
		}
	}
	return ev, nil
}

func shiftsHaveSingleComponentAdjustment(shifts map[int]pieceShift) bool {
	if len(shifts) != 1 {
		return false
	}
	shift, ok := shifts[0]
	return ok && (shift.Move != (r3.Vec{}) || shift.Grow != 0) &&
		proofbound.FiniteVec(shift.Move) && !proofbound.IsNonFinite(shift.Grow)
}

// sourceGroup is the result group a mesh Boolean copies from face f of
// operand owner, at position ordinal of topobuild.Faces(owner): the face's
// retained tag (facetedrecord.SourceTag, flipped for the tool of a Cut) charged
// with the placed operand's departure, its roles and its identity.

// composeOccupancy composes agent-docs/body-refine-design.md §5's record for
// one mesh Union or Cut of two tracked operands, or nil. The deep-point step
// needs every pair of held facets t, u that come within 2·max(λ(t), λ(u)) of
// each other without a proven crossing to have been refused. The
// hidden-tangency pre-pass refuses every face pair within slack
// δ(face(t)) + δ(face(u)) (agent-docs/tessellation-design.md §11 step 4), so
// it suffices that each facet near the other operand has 2·λ(t) below its own
// face's bound. Where that fails, the same pre-pass runs again over face
// bounds raised to cover twice each face's largest bulge; a refusal there
// drops the record and changes nothing about the Boolean itself. A result whose
// pair the coplanar pass accepted a point of carries no record at all.
func composeOccupancy(ctx context.Context, op meshbool.OperationKind, ra, rb *occupancy.Record, bmA, bmB *meshbool.BoolMesh,
	ma, mb *topo.Mesh, memo *meshbool.ContactMemo, weld, deepTerm float64, sites [][2]r3.Vec, coplanar bool) *occupancy.Record {
	if coplanar {
		// The re-run below can give an admitted exact pair positive slack, and
		// no mesh refusal backs that deferral (agent-docs/coplanar-contact-design.md
		// §6). localDeepTerm reads Stats.Contacts, which never holds an admitted
		// coplanar contact.
		return nil
	}
	if !gateCovers(bmA, ma, bmB) || !gateCovers(bmB, mb, bmA) {
		wa, wb := widenedFaceBounds(ma, bmA.Bulge), widenedFaceBounds(mb, bmB.Bulge)
		if err := meshbool.RefuseUndecidableProximity(ctx, wa, wb, bmA, bmB, memo, nil, nil); err != nil {
			return nil
		}
	}
	if op == meshbool.OpCut {
		return occupancy.CutCompose(ra, rb, weld, deepTerm, sites)
	}
	return occupancy.Compose(ra, rb, weld, deepTerm, sites)
}

// requireOutwardOperand is meshbool.RequireOutwardOperand, on a replay's meter where there is one.
func requireOutwardOperand(ctx context.Context, op meshbool.OperationKind, operand int, bm *meshbool.BoolMesh,
	replay *proofbound.ReplayBudget) error {
	if replay != nil {
		return meshbool.RequireOutwardOperandReplay(ctx, op, operand, bm, replay)
	}
	return meshbool.RequireOutwardOperand(ctx, op, operand, bm)
}

// widenedFaceBounds is a shallow copy of m whose face bounds are raised to
// twice the largest bulge over each face's facets, padded past the float
// rounding of the sum.
func widenedFaceBounds(m *topo.Mesh, bulge []float64) *topo.Mesh {
	out := *m
	out.FaceBound = make(map[*topo.Face]float64, len(m.FaceBound))
	maps.Copy(out.FaceBound, m.FaceBound)
	for t, b := range bulge {
		f := m.Source[t]
		if need := 2 * b * (1 + 1e-9); need > out.FaceBound[f] {
			out.FaceBound[f] = need
		}
	}
	return &out
}

// gateCovers reports whether every facet of m whose box comes within twice
// its bulge of other's box has twice its bulge strictly below its source
// face's bound.
func gateCovers(m *meshbool.BoolMesh, mesh *topo.Mesh, other *meshbool.BoolMesh) bool {
	lo, hi := other.Boxes[0][0], other.Boxes[0][1]
	for _, b := range other.Boxes[1:] {
		lo = r3.Vec{X: math.Min(lo.X, b[0].X), Y: math.Min(lo.Y, b[0].Y), Z: math.Min(lo.Z, b[0].Z)}
		hi = r3.Vec{X: math.Max(hi.X, b[1].X), Y: math.Max(hi.Y, b[1].Y), Z: math.Max(hi.Z, b[1].Z)}
	}
	for t, b := range m.Bulge {
		if b == 0 {
			continue
		}
		// Widened past the float rounding of the comparison below.
		pad := 2 * b * (1 + 1e-9)
		box := m.Boxes[t]
		if box[0].X-pad > hi.X || lo.X > box[1].X+pad || box[0].Y-pad > hi.Y || lo.Y > box[1].Y+pad ||
			box[0].Z-pad > hi.Z || lo.Z > box[1].Z+pad {
			continue
		}
		face, ok := mesh.FaceBound[mesh.Source[t]]
		if !ok || !(proofbound.AbsSumUpper(b, b) < face) {
			return false
		}
	}
	return true
}

// localDeepTerm is the largest, over every contact segment, of
// 2·max(λ_a, λ_b)/sin θ with each λ read at that segment
// (occupancy.Record.LocalBulgeAt, from each facet's least leaf poke in pa and
// pb as occupancy.Record.BulgesPokes read them, and its own bound in da and
// db); a Cut tool's facets read
// their own bound, so a Cut reads no pb and takes nil. It answers +Inf for a segment with no proven positive sine or a term past
// occupancy.SiteReach, and the segments' boxes as the step's crossing sites.
func localDeepTerm(op meshbool.OperationKind, ra, rb *occupancy.Record, pa, pb, da, db []float64, contacts []meshbool.ContactSite) (float64, [][2]r3.Vec) {
	deep := 0.0
	sites := make([][2]r3.Vec, 0, len(contacts))
	for _, c := range contacts {
		sites = append(sites, c.Box)
		la := ra.LocalBulgeAt(pa[c.I], da[c.I], c.Box)
		lb := db[c.J]
		if op != meshbool.OpCut {
			lb = rb.LocalBulgeAt(pb[c.J], db[c.J], c.Box)
		}
		if b := max(la, lb); b > 0 {
			deep = max(deep, proofbound.DivUpper(proofbound.AbsSumUpper(b, b), c.Sin))
		}
	}
	if !(deep < occupancy.SiteReach) {
		return math.Inf(1), sites
	}
	return deep, sites
}

// surfaceSlabs lowers bm's slab half-widths to the operand's refined surface
// bounds, raised by move, when the operand is a refined faceted body whose
// restated mesh is its held one facet for facet, and records each source
// face's largest such bound for the proximity gate (BoolMesh.FaceSurface).
func surfaceSlabs(body *topo.Body, mesh *topo.Mesh, bm *meshbool.BoolMesh, move float64) {
	fp, ok := body.Payload.(facetedrecord.Payload)
	if !ok {
		return
	}
	sigma := fp.SurfaceBounds()
	if sigma == nil || len(sigma) != len(mesh.Triangles) || len(bm.SlabBound) != len(sigma) {
		return
	}
	for t, tri := range mesh.Triangles {
		if tri != fp.Tris[t] {
			return
		}
	}
	if len(mesh.Source) != len(sigma) {
		return
	}
	face := make(map[*topo.Face]float64)
	for t, s := range sigma {
		v := proofbound.AbsSumUpper(s, move)
		if v < bm.SlabBound[t] {
			bm.SlabBound[t] = v
		}
		if f := mesh.Source[t]; f != nil {
			face[f] = max(face[f], v)
		}
	}
	bm.FaceSurface = face
}

// cornerSlabs gives bm the operand's facetedrecord.Payload.FacetSlabs, raised by move, when mesh is its held one facet for
// facet.
func cornerSlabs(body *topo.Body, mesh *topo.Mesh, bm *meshbool.BoolMesh, move float64) {
	fp, ok := body.Payload.(facetedrecord.Payload)
	if !ok {
		return
	}
	slabs := fp.FacetSlabs()
	if slabs == nil || !slices.Equal(mesh.Vertices, fp.Verts) || !slices.Equal(mesh.Triangles, fp.Tris) {
		return
	}
	bm.CornerSlab = make([]float64, len(slabs))
	for t, slab := range slabs {
		bm.CornerSlab[t] = slab.Moved(move).Half
	}
}

// operandSurface is the surface bound of a faceted operand whose vertex bounds overstate it
// (facetedrecord.Payload.BoundaryBound), raised by move, or 0, with its late one. A mesh that is not the operand's held
// one has neither.
func operandSurface(body *topo.Body, mesh *topo.Mesh, move float64) (float64, *meshbool.LateSurface) {
	fp, ok := body.Payload.(facetedrecord.Payload)
	if !ok || !slices.Equal(mesh.Vertices, fp.Verts) {
		return 0, nil
	}
	late := fp.LateBoundaryOf().Moved(1, move)
	if bound := fp.BoundaryBound(); bound < fp.MeshBound {
		return proofbound.AbsSumUpper(bound, move), late
	}
	return 0, late
}

type torusSlabTrialKey struct{}

func hasFilletTorus(body *topo.Body) bool {
	payload, ok := body.Payload.(facetedrecord.Payload)
	if !ok {
		return false
	}
	for _, g := range payload.Groups {
		if g.FilletCarrier != nil {
			if _, ok := g.FilletCarrier.Surface.(surfacegeom.Torus); ok {
				return true
			}
		}
	}
	return false
}

// HasInsetRim reports whether trimming this body needs an independent
// area proof, including a faceted view or a disjoint Boolean result.
func HasInsetRim(b *topo.Body) bool {
	if dp, ok := b.Payload.(draftrecord.Payload); ok {
		return dp.HasInset()
	}
	switch pl := b.Payload.(type) {
	case stackedrecord.Payload:
		return pl.RepeatInsetLocal > 0
	case breprecord.Payload:
		return pl.InsetRim
	case facetedrecord.Payload:
		return pl.InsetRim
	}
	return false
}

func insetRimSeparated(a, b *topo.Body, ma, mb *topo.Mesh) bool {
	// Include both held meshes. Round the inflation strictly upward
	// because BoxesDisjoint would also admit touching boxes.
	x, y := a.Bounds, b.Bounds
	dx := math.Nextafter(proofbound.AbsSumUpper(x.Bound.Base(), ma.Bound), math.Inf(1))
	dy := math.Nextafter(proofbound.AbsSumUpper(y.Bound.Base(), mb.Bound), math.Inf(1))
	if proofbound.IsNonFinite(dx) || proofbound.IsNonFinite(dy) {
		return false
	}
	x.Bound, y.Bound = units.Millimeters(dx), units.Millimeters(dy)
	return measurement.BoxesDisjoint(x, y)
}

// bareGroups lists the groups of tagged that payload holds a facet of and publishes no surface for, in the order of
// tagged.
func bareGroups(payload facetedrecord.Payload, tagged []int) []int {
	if len(tagged) == 0 {
		return nil
	}
	held := make([]bool, len(payload.Groups))
	for _, g := range payload.Src {
		held[g] = true
	}
	var bare []int
	for _, g := range tagged {
		if held[g] && !facetedrecord.Publishes(payload.Groups[g], payload.MeshBound) {
			bare = append(bare, g)
		}
	}
	return bare
}
