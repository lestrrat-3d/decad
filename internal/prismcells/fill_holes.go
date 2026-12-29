package prismcells

import (
	"context"
	"errors"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// FillHoles is the Union of a prism with holes and a round prism over one interval, where the second covers whole round
// holes and clears every other wall by more than margin: the result is the first prism without those holes, its other
// loops unchanged (agent-docs/prism-boolean-design.md §4.2 "Union that fills holes"). Both are drawn on one frame and
// stand unplaced on a frame along the world axes through the origin. margin is the clearance beyond which the mesh of the pair keeps no face of the round prism's wall, so
// the result loses no face that the mesh names. ok=false is a miss, which leaves the pair to the later routes. Every
// failure but cancellation is a miss.
func FillHoles(ctx context.Context, a, b topo.Payload, margin float64) (prismrecord.Payload, bool, error) {
	target, aok := a.(prismrecord.Payload)
	plug, bok := b.(prismrecord.Payload)
	if !aok || !bok || (len(target.Profile.Holes) == 0) == (len(plug.Profile.Holes) == 0) {
		return prismrecord.Payload{}, false, nil
	}
	if len(target.Profile.Holes) == 0 {
		target, plug = plug, target
	}
	result, ok, err := fillHoles(ctx, proofbound.NewWorkBudget(ctx), target, plug, margin)
	if ctxErr := ctx.Err(); ctxErr != nil {
		return prismrecord.Payload{}, false, ctxErr
	}
	if err != nil || !ok {
		return prismrecord.Payload{}, false, nil //nolint:nilerr // the later routes state their own refusal
	}
	return result, true, nil
}

func fillHoles(ctx context.Context, budget *proofbound.WorkBudget, target, plug prismrecord.Payload,
	margin float64) (prismrecord.Payload, bool, error) {
	var none prismrecord.Payload
	rod, round := wholeCircleLoop(plug.Profile.Outer)
	// Where a mesh vertex is not the recorded number, as on a placed operand or a frame that is not along the world
	// axes through the origin, the mesh can move one operand off the other's caps, which leaves a face of the round wall.
	if !round || target.Frame != plug.Frame || !worldAxes(target.Frame) ||
		target.Xform != r3.Identity() || plug.Xform != r3.Identity() {
		return none, false, nil
	}
	_, _, admission, err := admitPair(budget, meshbool.OpUnion, target, plug)
	if err != nil || admission != pairAdmitted {
		return none, false, err
	}
	// The result keeps the target's loops as they are, so neither section may carry a displacement.
	if target.SectionDelta != 0 || plug.SectionDelta != 0 ||
		!prismplacement.UnionZIntervalMatches(target.PlacementOperand(), plug.PlacementOperand()) {
		return none, false, nil
	}
	trimmed, err := ProfileHasTrimmedCircularSource(budget, target.Profile.Outer, target.Profile.Holes)
	if err != nil || trimmed {
		return none, false, err
	}
	// Only declines: sketch decides below which holes the plug covers.
	if covers, err := clearOfWalls(budget, target.Profile, rod, margin); err != nil || !covers {
		return none, false, err
	}
	reexpress, err := NewChargedReexpression(budget, target, plug)
	if err != nil || reexpress.Delta != 0 {
		return none, false, err
	}
	near, _, _, ok, err := NearCutTarget(budget, target, plug, reexpress)
	if err != nil || !ok {
		return none, false, err
	}
	_, profiles, tags, sceneDelta, err := CutCells(ctx, budget, near.Profile, plug.Profile, reexpress)
	if err != nil || sceneDelta.A != 0 || sceneDelta.B != 0 {
		return none, false, err
	}
	match, found, err := MatchEnclosingCut(budget, tags, profiles, len(near.Profile.Holes))
	if errors.Is(err, decaderr.ErrUnsupported) {
		return none, false, nil
	}
	if err != nil || !found {
		return none, false, err
	}
	filled := make(map[*momentinput.CurveSegment]struct{}, len(match.EnclosedHoles))
	for _, i := range match.EnclosedHoles {
		filled[&near.Profile.Holes[i].Segments[0]] = struct{}{}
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

// worldAxes reports that frame stands at the world origin with both its directions along world axes, so a plane-local
// point of it is a world point with no rounding.
func worldAxes(frame r3.Frame) bool {
	// Each component is compared by itself: a sum of magnitudes rounds a small tilt away.
	axis := func(v r3.Vec) bool {
		x, y, z := math.Abs(v.X), math.Abs(v.Y), math.Abs(v.Z)
		return x == 1 && y == 0 && z == 0 || x == 0 && y == 1 && z == 0 || x == 0 && y == 0 && z == 1
	}
	return frame.Origin() == (r3.Vec{}) && axis(frame.U()) && axis(frame.V())
}

// clearOfWalls reports that rod holds at least one round hole of profile with more than margin to spare, and that the
// square around rod widened by margin reaches no other loop. false leaves the pair to the mesh.
func clearOfWalls(budget *proofbound.WorkBudget, profile momentinput.Profile, rod sectionrecord.CircleSeg,
	margin float64) (bool, error) {
	radius := rod.Radius.Base()
	var others []momentinput.LoopRecord
	covered := false
	for _, hole := range profile.Holes {
		if err := budget.Step(); err != nil {
			return false, err
		}
		h, ok := wholeCircleLoop(hole)
		if ok && math.Hypot(h.Center.U-rod.Center.U, h.Center.V-rod.Center.V)+h.Radius.Base()+margin < radius {
			covered = true
			continue
		}
		others = append(others, hole)
	}
	if !covered {
		return false, nil
	}
	box := emptyBox()
	box.add(rod.Center.U, rod.Center.V, radius)
	reaches, err := reachesLoops(budget, box, margin, momentinput.Profile{Outer: profile.Outer, Holes: others})
	return !reaches, err
}
