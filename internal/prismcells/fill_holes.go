package prismcells

import (
	"context"
	"errors"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// FillHoles is the Union of a prism with holes and a hole-free prism over one interval, where the second covers whole
// holes and meets no other loop: the result is the first prism without those holes, its other loops unchanged
// (agent-docs/prism-boolean-design.md §4.2 "Union that fills holes"). ok=false is a miss, which leaves the pair to the
// later routes. Every failure but cancellation is a miss.
func FillHoles(ctx context.Context, a, b topo.Payload) (prismrecord.Payload, bool, error) {
	target, aok := a.(prismrecord.Payload)
	plug, bok := b.(prismrecord.Payload)
	if !aok || !bok || (len(target.Profile.Holes) == 0) == (len(plug.Profile.Holes) == 0) {
		return prismrecord.Payload{}, false, nil
	}
	if len(target.Profile.Holes) == 0 {
		target, plug = plug, target
	}
	result, ok, err := fillHoles(ctx, proofbound.NewWorkBudget(ctx), target, plug)
	if ctxErr := ctx.Err(); ctxErr != nil {
		return prismrecord.Payload{}, false, ctxErr
	}
	if err != nil || !ok {
		return prismrecord.Payload{}, false, nil //nolint:nilerr // the later routes state their own refusal
	}
	return result, true, nil
}

func fillHoles(ctx context.Context, budget *proofbound.WorkBudget, target, plug prismrecord.Payload) (prismrecord.Payload, bool, error) {
	var none prismrecord.Payload
	_, _, admission, err := admitPair(budget, meshbool.OpUnion, target, plug)
	if err != nil || admission != pairAdmitted {
		return none, false, err
	}
	// The result keeps the target's loops as they are, so neither section may carry a displacement.
	if target.SectionDelta != 0 || plug.SectionDelta != 0 ||
		!prismplacement.UnionZIntervalMatches(target.PlacementOperand(), plug.PlacementOperand()) {
		return none, false, nil
	}
	for _, p := range []momentinput.Profile{target.Profile, plug.Profile} {
		trimmed, err := ProfileHasTrimmedCircularSource(budget, p.Outer, p.Holes)
		if err != nil || trimmed {
			return none, false, err
		}
	}
	reexpress, err := NewChargedReexpression(budget, target, plug)
	if err != nil || reexpress.Delta != 0 {
		return none, false, err
	}

	filled, ok := equalCircleHole(target, plug, reexpress)
	if !ok {
		filled, ok, err = enclosedHoles(ctx, budget, target, plug, reexpress)
		if err != nil || !ok {
			return none, false, err
		}
	}

	kept := make([]momentinput.LoopRecord, 0, len(target.Profile.Holes))
	for _, hole := range target.Profile.Holes {
		if _, gone := filled[&hole.Segments[0]]; !gone {
			kept = append(kept, hole)
		}
	}
	z0Delta, z1Delta := max(target.Z0Delta, plug.Z0Delta), max(target.Z1Delta, plug.Z1Delta)
	return prismrecord.Payload{
		Profile:   momentinput.Profile{Outer: target.Profile.Outer, Holes: kept},
		Frame:     target.Frame,
		Xform:     target.Xform,
		Z0:        target.Z0,
		Z1:        target.Z1,
		Z0Delta:   z0Delta,
		Z1Delta:   z1Delta,
		Z0Denoted: prismplacement.DenoteLevel(target.DenotedZ0(), target.Z0, z0Delta),
		Z1Denoted: prismplacement.DenoteLevel(target.DenotedZ1(), target.Z1, z1Delta),
	}, true, nil
}

// equalCircleHole names the target hole whose recorded circle is the plug's own whole circle, on the same frame and
// placement. A valid target has no material inside its hole, so the plug meets the material on that circle alone and
// the records state the result with no arrangement.
func equalCircleHole(target, plug prismrecord.Payload, reexpress *Reexpression) (map[*momentinput.CurveSegment]struct{}, bool) {
	circle, ok := wholeCircleLoop(plug.Profile.Outer)
	if !ok || !reexpress.Identity {
		return nil, false
	}
	for _, hole := range target.Profile.Holes {
		if h, ok := wholeCircleLoop(hole); ok && h.Center == circle.Center && h.Radius == circle.Radius {
			return map[*momentinput.CurveSegment]struct{}{&hole.Segments[0]: {}}, true
		}
	}
	return nil, false
}

// enclosedHoles names the target holes that sketch's arrangement puts whole inside the plug, the plug's loop being one
// further hole of the target's cell (MatchEnclosingCut). A pair whose plug box holds no hole box cannot match, so it
// builds no scene.
func enclosedHoles(ctx context.Context, budget *proofbound.WorkBudget, target, plug prismrecord.Payload,
	reexpress *Reexpression) (map[*momentinput.CurveSegment]struct{}, bool, error) {
	local, ok, err := loopBox(budget, plug.Profile.Outer)
	if err != nil || !ok {
		return nil, false, err
	}
	box, _ := targetBox(local, target, plug, reexpress)
	covers := false
	for _, hole := range target.Profile.Holes {
		h, ok, err := loopBox(budget, hole)
		if err != nil {
			return nil, false, err
		}
		if ok && h.u0 >= box.u0 && h.u1 <= box.u1 && h.v0 >= box.v0 && h.v1 <= box.v1 {
			covers = true
			break
		}
	}
	if !covers {
		return nil, false, nil
	}
	near, _, _, ok, err := NearCutTarget(budget, target, plug, reexpress)
	if err != nil || !ok {
		return nil, false, err
	}
	_, profiles, tags, sceneDelta, err := CutCells(ctx, budget, near.Profile, plug.Profile, reexpress)
	if err != nil || sceneDelta.A != 0 || sceneDelta.B != 0 {
		return nil, false, err
	}
	match, found, err := MatchEnclosingCut(budget, tags, profiles, len(near.Profile.Holes))
	if errors.Is(err, decaderr.ErrUnsupported) {
		return nil, false, nil
	}
	if err != nil || !found {
		return nil, false, err
	}
	filled := make(map[*momentinput.CurveSegment]struct{}, len(match.EnclosedHoles))
	for _, i := range match.EnclosedHoles {
		filled[&near.Profile.Holes[i].Segments[0]] = struct{}{}
	}
	return filled, true, nil
}
