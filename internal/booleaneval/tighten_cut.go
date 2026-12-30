package booleaneval

import (
	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/meshbool"
)

// recordShifts is attempt that also stores, in used, the move of each call that built a result.
func recordShifts(attempt func(map[int]pieceShift) (Evaluation, error),
	used *map[int]pieceShift) func(map[int]pieceShift) (Evaluation, error) {
	return func(shifts map[int]pieceShift) (Evaluation, error) {
		ev, err := attempt(shifts)
		if err == nil {
			*used = shifts
		}
		return ev, err
	}
}

// tightenCut returns ev, a Cut that the move used built, or the Cut the reversed move builds when that one is tighter
// (agent-docs/gap-tolerance-design.md §5.2). A Decisive contact moves the tool out of the target. Where the target
// turns away from a flat tool face along a curve, as a rounded corner does, that move crosses the curve at almost no
// angle, and the rim's bound grows far past the move. The reversed move is built only for a result held coarser than
// the gap tolerance, and only a failure to be tighter in every bound keeps ev.
func tightenCut(reach float64, touch *meshbool.TouchContactError, ev Evaluation, pc pieces, used map[int]pieceShift,
	attempt func(map[int]pieceShift) (Evaluation, error)) Evaluation {
	if !(worstVertexBound(ev) > reach) {
		return ev
	}
	reversed, ok := reverseDecisive(touch, pc, used)
	if !ok {
		return ev
	}
	other, err := attempt(reversed)
	if err != nil || !tighterResult(other, ev) {
		return ev
	}
	return other
}

// tighterResult reports whether a has a smaller largest vertex bound than b, and no wider volume bound, area slack or
// bare surface list.
func tighterResult(a, b Evaluation) bool {
	return worstVertexBound(a) < worstVertexBound(b) && a.VolumeBound <= b.VolumeBound &&
		a.Payload.AreaSlack <= b.Payload.AreaSlack && len(a.bare) <= len(b.bare)
}

// reverseDecisive is used with each translation reflected in the plane of every Decisive contact without slack that it
// moves its piece outward through. It reports false when nothing changes, or when a piece was grown.
func reverseDecisive(touch *meshbool.TouchContactError, pc pieces, used map[int]pieceShift) (map[int]pieceShift, bool) {
	byPiece := groupContacts(pc, nil, touch.Contacts)
	out := make(map[int]pieceShift, len(used))
	changed := false
	for c, sh := range used {
		if sh.Grow != 0 {
			return nil, false
		}
		v := sh.Move
		for _, contact := range byPiece[c] {
			if !contact.Decisive || contact.Slack > 0 || contact.NormalA == (r3.Vec{}) {
				continue
			}
			if along := v.Dot(contact.NormalA); along > 0 {
				v = snapShift(v.Sub(contact.NormalA.Scale(2 * along)))
				changed = true
			}
		}
		out[c] = pieceShift{Move: v}
	}
	return out, changed
}
