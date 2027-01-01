package booleaneval

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/gaptol"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// nearFlushKey carries the nearFlushTrial of one modeling Boolean.
type nearFlushKey struct{}

// nearFlushTrial asks the unshifted attempt to look for flat faces that are
// flush within rounding, and records whether it found any.
type nearFlushTrial struct {
	found bool
	// flatEdges asks the move check to pass over an edge inside a flat face
	// (meshbool.MoveKeepsCrossingsByFaces). declined records a check that ran
	// without it and refused the move.
	flatEdges, declined bool
}

// evaluateNearFlush runs run with the search for flat faces flush within
// rounding on. Such a pair starts the shifted retry, with moves of one smallest
// step only (agent-docs/gap-tolerance-design.md §5.2, "Faces flush within
// rounding"). When that gives no body, run answers without the search, so the
// search neither refuses a pair nor calls one empty. An Intersect is never
// searched: a move there can only lose the overlap it is asked for.
//
// A result with a corner no proof bounds, where the move check refused, is built
// once more with the check reading faces instead of facets. That build is kept
// only when its corners are all proven, so a proven result is never replaced.
func evaluateNearFlush(ctx context.Context, op meshbool.OperationKind, run func(context.Context) (Evaluation, error)) (Evaluation, error) {
	if op == meshbool.OpIntersect || !leavesGates(ctx, nil, nil) || !(gaptol.Reach(ctx) > 0) {
		return run(ctx)
	}
	trial := &nearFlushTrial{}
	ev, err := run(context.WithValue(ctx, nearFlushKey{}, trial))
	if err == nil && trial.declined && assumesCorner(ev) {
		wide := &nearFlushTrial{flatEdges: true}
		moved, movedErr := run(context.WithValue(ctx, nearFlushKey{}, wide))
		if movedErr == nil && wide.found && !assumesCorner(moved) {
			return moved, nil
		}
		return ev, ctx.Err()
	}
	if err == nil || !trial.found || ctx.Err() != nil {
		return ev, err
	}
	return run(ctx)
}

// assumesCorner reports whether ev's body would rest on a corner proof that nothing gave.
func assumesCorner(ev Evaluation) bool {
	return slices.ContainsFunc(ev.Payload.HeldChecks, (*topo.HeldCheck).AssumesCorner)
}

// smallestStep is the length of the shortest move the shifted retry tries.
func smallestStep(ctx context.Context) float64 { return shiftSteps[0] * gaptol.Reach(ctx) }

// nearFlushFound reports whether the search of ctx started this retry.
func nearFlushFound(ctx context.Context) bool {
	trial, _ := ctx.Value(nearFlushKey{}).(*nearFlushTrial)
	return trial != nil && trial.found
}

// pastSmallestStep reports whether a piece of shifts moves farther than the
// smallest step.
func pastSmallestStep(ctx context.Context, shifts map[int]pieceShift) bool {
	for _, s := range shifts {
		if !(s.Move.Len()+math.Abs(s.Grow) <= smallestStep(ctx)) {
			return true
		}
	}
	return false
}

// refuseNearFlush returns the contact refusal that starts the shifted retry when
// ctx asks for the search, flat faces of the operands are flush within rounding,
// and a move of the smallest step undoes no other crossing. planesA and planesB name the operands' source planes (sourcePlanes),
// and only this search reads them: the operands keep none for the Boolean.
func refuseNearFlush(ctx context.Context, op meshbool.OperationKind, ma, mb *topo.Mesh, bmA, bmB *meshbool.BoolMesh,
	planesA, planesB func(facet int) (meshbool.SourcePlane, bool)) error {
	trial, _ := ctx.Value(nearFlushKey{}).(*nearFlushTrial)
	if trial == nil {
		return nil
	}
	bmA.SourcePlaneOf, bmB.SourcePlaneOf = planesA, planesB
	bmA.SourceBound, bmB.SourceBound = pieceBounds(ma), pieceBounds(mb)
	contact, err := meshbool.NearFlushContact(ctx, bmA, bmB, flatFacets(ma), flatFacets(mb))
	bmA.SourcePlaneOf, bmB.SourcePlaneOf, bmA.SourceBound, bmB.SourceBound = nil, nil, nil, nil
	if err != nil || contact == nil {
		return err
	}
	check := meshbool.MoveKeepsCrossings
	if trial.flatEdges {
		check = meshbool.MoveKeepsCrossingsByFaces
	}
	if keeps, err := check(ctx, bmA, bmB, smallestStep(ctx)); err != nil || !keeps {
		trial.declined = err == nil
		return err
	}
	trial.found = true
	return meshbool.ExpectedBoolean(meshbool.BooleanExpectedContact, meshbool.StagingError(op, contact))
}

// flatFacets returns a function that reports whether a facet of m belongs to a
// flat face.
func flatFacets(m *topo.Mesh) func(facet int) bool {
	flat := map[*topo.Face]bool{}
	return func(facet int) bool {
		if facet >= len(m.Source) || m.Source[facet] == nil {
			return false
		}
		f := m.Source[facet]
		is, seen := flat[f]
		if !seen {
			_, is = f.Surface.(surfacegeom.Plane)
			flat[f] = is
		}
		return is
	}
}
