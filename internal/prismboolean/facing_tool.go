package prismboolean

import (
	"context"
	"errors"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// This file cuts a blind pocket with a tool drawn facing the other way and turned
// in its plane (agent-docs/prism-boolean-design.md §3.1 "A tool that faces the
// target").

// facingCut restates b as the same prism swept the way a sweeps and drawn on a's
// section plane, and runs the blind cut of the pair. The restatement is exact:
// the second axis and the section's v coordinates change sign, and the levels are
// read from the other end. Only the turn between the two frames' axes is left, and
// the blind cut charges its rounding as it does for a turned tool drawn facing
// a's way.
func facingCut(ctx context.Context, a, b topo.Payload) (topo.Payload, bool, error) {
	target, isPrism := a.(prismrecord.Payload)
	tool, isTool := b.(prismrecord.Payload)
	if !isPrism || !isTool || target.SectionDelta != 0 || tool.SectionDelta != 0 || len(tool.Profile.Holes) != 0 ||
		tool.SurfaceResult || prismrecord.HasInset(tool) {
		return nil, false, nil
	}
	budget := proofbound.NewWorkBudget(ctx)
	facing, ok, err := facingTool(budget, target, tool)
	if err != nil || !ok {
		return nil, false, err
	}
	out, ok, err := TryBlindStackedCut(ctx, target, facing)
	// A pair past the route's work cap keeps the mesh path, which built it before.
	if errors.Is(err, decaderr.ErrUnsupported) {
		return nil, false, ctx.Err()
	}
	if err != nil || !ok {
		return nil, false, err
	}
	return stackedrecord.Payload(out), true, nil
}

// facingTool is tool stated in a frame with the same first axis, the opposite
// second axis and so the target's normal, whose origin is the tool's moved along
// that normal onto the target's section plane. It misses unless both placements
// are the same, the two normals are exactly opposite, and every coordinate and
// level of the restatement is a float exactly.
func facingTool(budget *proofbound.WorkBudget, target, tool prismrecord.Payload) (prismrecord.Payload, bool, error) {
	var none prismrecord.Payload
	normal := target.Frame.N()
	if target.Xform != tool.Xform || tool.Frame.N() != normal.Scale(-1) {
		return none, false, nil
	}
	u, v, origin := tool.Frame.U(), tool.Frame.V().Scale(-1), tool.Frame.Origin()
	turned, err := r3.NewFrame(origin, u, v)
	if err != nil {
		return none, false, nil //nolint:nilerr // axes that make no frame are a miss
	}
	shift, ok := prismplacement.ParallelShift(target.PlacementOperand(),
		prismplacement.Operand{Frame: turned, Xform: tool.Xform})
	if !ok {
		return none, false, nil
	}
	var moved [3]float64
	at, along := [3]float64{origin.X, origin.Y, origin.Z}, [3]float64{normal.X, normal.Y, normal.Z}
	for i := range moved {
		from, step := proof.FloatRat(at[i]), proof.FloatRat(along[i])
		if from == nil || step == nil {
			return none, false, nil
		}
		var exact bool
		if moved[i], exact = from.Sub(from, new(big.Rat).Mul(shift, step)).Float64(); !exact {
			return none, false, nil
		}
	}
	frame, err := r3.NewFrame(r3.NewVec(moved[0], moved[1], moved[2]), u, v)
	if err != nil || frame.U() != u || frame.V() != v || frame.N() != normal {
		return none, false, nil //nolint:nilerr // a frame that rounds these axes is a miss
	}
	change, ok := placedInto(prismplacement.Operand{Frame: frame, Xform: tool.Xform}, tool.PlacementOperand())
	if !ok {
		return none, false, nil
	}
	slab, ok, err := change.slab(budget, stackedrecord.Slab{Regions: []momentinput.Profile{tool.Profile},
		Z0: tool.Z0, Z1: tool.Z1, Z0Delta: tool.Z0Delta, Z1Delta: tool.Z1Delta,
		Z0Denoted: tool.Z0Denoted, Z1Denoted: tool.Z1Denoted})
	if err != nil || !ok {
		return none, false, err
	}
	return prismrecord.Payload{Frame: frame, Xform: tool.Xform, Profile: slab.Regions[0],
		Z0: slab.Z0, Z1: slab.Z1}, true, nil
}
