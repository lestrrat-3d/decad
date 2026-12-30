package booleaneval

import (
	"context"
	"errors"

	"github.com/lestrrat-3d/decad/internal/booloperand"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// flatCapsKey marks an evaluation that reads a facet lying in its face's recorded cap plane as flat
// (meshbool.BoolMesh.SetCapPlaneSlabs).
type flatCapsKey struct{}

// flatCaps reports whether ctx's evaluation reads recorded cap planes.
func flatCaps(ctx context.Context) bool { return ctx.Value(flatCapsKey{}) != nil }

// flatCapRetry reports whether the result ev, err of a and b is one to build again with flat caps
// (agent-docs/faceted-source-retention-design.md §11): a refusal, or a result with a vertex held coarser than the
// pair's chord tolerance. Operands with no recorded cap would build the same result again.
func flatCapRetry(ctx context.Context, a, b *topo.Body, chordScale float64, ev Evaluation, err error) bool {
	if ctx.Err() != nil || !hasCapRecord(a) && !hasCapRecord(b) {
		return false
	}
	if err != nil {
		return !isEmptyResult(err) && !isOperandMeshRefusal(err) &&
			(errors.Is(err, decaderr.ErrUnsupported) || errors.Is(err, decaderr.ErrBooleanFailed))
	}
	chord, _, perr := booloperand.PairChord(ctx, a, b)
	return perr == nil && worstVertexBound(ev) > chord*chordScale
}

func hasCapRecord(b *topo.Body) bool {
	for _, lump := range b.Lumps {
		for _, shell := range lump.Shells {
			for _, f := range shell.Faces {
				if f.CapRecord != nil {
					return true
				}
			}
		}
	}
	return false
}

// noWider reports whether no bound of a is wider than b's: the largest vertex bound, the volume bound, the area slack,
// the count of bare source groups, and a reading of the area or the mass that b holds. An empty result is not compared.
func noWider(a, b Evaluation) bool {
	if b.area != nil && (a.area == nil || a.area.Bound.Base() > b.area.Bound.Base()) {
		return false
	}
	if b.mass != nil && a.mass == nil {
		return false
	}
	return worstVertexBound(a) <= worstVertexBound(b) && a.VolumeBound <= b.VolumeBound &&
		a.Payload.AreaSlack <= b.Payload.AreaSlack && len(a.bare) <= len(b.bare)
}

// evaluateFlatCaps returns ev, err, or the result of building the pair again with flat caps: that one is taken only
// where ev, err is one flatCapRetry names, it builds, and no bound of it is wider than ev's.
func evaluateFlatCaps(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body, meshes OperandMesher,
	chordScale float64, capFace, coneFace *topo.Face, ev Evaluation, err error) (Evaluation, error) {
	if !flatCapRetry(ctx, a, b, chordScale, ev, err) {
		return ev, err
	}
	flat, ferr := evaluateOpened(context.WithValue(ctx, flatCapsKey{}, true), op, a, b, meshes, chordScale,
		capFace, coneFace)
	if ctxErr := ctx.Err(); ctxErr != nil {
		return Evaluation{}, ctxErr
	}
	if ferr != nil || err == nil && !noWider(flat, ev) {
		return ev, err
	}
	return flat, nil
}
