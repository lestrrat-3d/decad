package booleaneval

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/gaptol"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// nearFlushKey carries the nearFlushTrial of one modeling Boolean.
type nearFlushKey struct{}

// nearFlushTrial asks the unshifted attempt to look for flat faces that are
// flush within rounding, and records whether it found any.
type nearFlushTrial struct{ found bool }

// evaluateNearFlush runs run with the search for flat faces flush within
// rounding on. Such a pair starts the shifted retry
// (agent-docs/gap-tolerance-design.md §5.2, "Faces flush within rounding").
// When the shifted attempts give neither a body nor the empty result, run
// answers without the search, so the search refuses nothing on its own.
func evaluateNearFlush(ctx context.Context, run func(context.Context) (Evaluation, error)) (Evaluation, error) {
	if !leavesGates(ctx, nil, nil) || !(gaptol.Reach(ctx) > 0) {
		return run(ctx)
	}
	trial := &nearFlushTrial{}
	ev, err := run(context.WithValue(ctx, nearFlushKey{}, trial))
	if err == nil || !trial.found || isEmptyResult(err) || ctx.Err() != nil {
		return ev, err
	}
	return run(ctx)
}

// refuseNearFlush returns the contact refusal that starts the shifted retry when
// ctx asks for the search and flat faces of the operands are flush within
// rounding. planesA and planesB name the operands' source planes (sourcePlanes),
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
