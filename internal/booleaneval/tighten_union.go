package booleaneval

import (
	"context"
	"slices"

	"github.com/lestrrat-3d/decad/internal/gaptol"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// tightenUnion returns ev, a Union that a move of the second operand built, or the Union another move builds when that
// one's largest vertex bound is smaller. The angle at which the moved operand crosses the first sets how far a rim's
// bound grows, so the first move that opens the contacts can leave a rim far coarser than the move itself. The Union
// runs the second attempt because Refine and the measurements read the result alone. A failed or canceled one keeps ev.
//
// Only a result held coarser than the gap tolerance is worth it, and only where the other move keeps the check the
// result carries answerable (tighterMove). The contacts and the bounds decide that before anything is copied or built.
func tightenUnion(ctx context.Context, touch *meshbool.TouchContactError, ev Evaluation, mb *topo.Mesh, pc pieces,
	attempt func(map[int]pieceShift) (Evaluation, error)) Evaluation {
	move := tighterMove(touch)
	if move == nil || !(worstVertexBound(ev) > gaptol.Reach(ctx)) {
		return ev
	}
	other, err := move(ctx, touch, mb, pc, attempt)
	if err == nil && worstVertexBound(other) < worstVertexBound(ev) {
		return other
	}
	return ev
}

// unionMove builds a Union by one kind of move of the second operand.
type unionMove func(ctx context.Context, touch *meshbool.TouchContactError, mb *topo.Mesh, pc pieces,
	attempt func(map[int]pieceShift) (Evaluation, error)) (Evaluation, error)

// tighterMove is the move that suits the contacts' kind, or nil for none. Flush faces take a shrink that passes their
// slack (shrinkNeed), so no facets are left within it. Operands that touch at isolated points cross there at an angle,
// so the shortest move serves, without the slack. Faces that rest on each other take neither: a move shorter than their
// slack leaves them too close for the proximity gate to decide. Contacts without slack already took the shortest move.
func tighterMove(touch *meshbool.TouchContactError) unionMove {
	if !slices.ContainsFunc(touch.Contacts, func(c meshbool.TouchContact) bool { return c.Slack > 0 }) {
		return nil
	}
	switch {
	case touch.What == meshbool.TouchPoint:
		return func(ctx context.Context, touch *meshbool.TouchContactError, _ *topo.Mesh, pc pieces,
			attempt func(map[int]pieceShift) (Evaluation, error)) (Evaluation, error) {
			return retryBare(ctx, touch, meshbool.OpUnion, pc, attempt)
		}
	case touch.What == meshbool.TouchCoplanar &&
		!slices.ContainsFunc(touch.Contacts, func(c meshbool.TouchContact) bool { return c.Decisive }):
		return func(ctx context.Context, touch *meshbool.TouchContactError, mb *topo.Mesh, pc pieces,
			attempt func(map[int]pieceShift) (Evaluation, error)) (Evaluation, error) {
			bare := withoutSlack(touch)
			return growShifted(ctx, bare, meshbool.OpUnion, groupContacts(pc, nil, bare.Contacts), attempt, true,
				shrinkNeed(mb, pc, touch.Contacts))
		}
	}
	return nil
}

// worstVertexBound is the largest bound a vertex of ev's mesh carries.
func worstVertexBound(ev Evaluation) float64 {
	worst := 0.0
	for _, bound := range ev.Payload.VertexBound {
		worst = max(worst, bound)
	}
	return worst
}
