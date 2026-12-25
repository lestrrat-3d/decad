package prismboolean

import (
	"context"
	"errors"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// OwnPlaneCut cuts a tool of whole lines, arcs or one circle, drawn on a plane of
// its own, out of a prism or a stacked prism (agent-docs/prism-boolean-design.md
// §3.1 "Tool on its own plane"). It states the tool in the target's frame, where that is exact, and runs
// the routes a tool drawn in that frame takes. A result with a displaced section
// misses, as does every refusal: the mesh path builds those pairs.
func OwnPlaneCut(ctx context.Context, a, b topo.Payload) (topo.Payload, bool, error) {
	tool, ok := b.(prismrecord.Payload)
	if !ok || tool.SurfaceResult || prismrecord.HasInset(tool) || tool.SectionDelta != 0 ||
		len(tool.Profile.Holes) != 0 {
		return nil, false, nil
	}
	var frame r3.Frame
	switch target := a.(type) {
	case prismrecord.Payload:
		if target.SectionDelta != 0 {
			return nil, false, nil
		}
		frame = target.Frame
	case stackedrecord.Payload:
		if target.SectionDelta != 0 {
			return nil, false, nil
		}
		frame = target.Frame
	default:
		return nil, false, nil
	}
	budget := proofbound.NewWorkBudget(ctx)
	if err := budget.Err(); err != nil {
		return nil, false, err
	}
	for _, segment := range tool.Profile.Outer.Segments {
		if err := budget.Step(); err != nil {
			return nil, false, err
		}
		if !wholeAnalytic(segment) {
			return nil, false, nil
		}
	}
	if a.Transform() != tool.Xform || prismplacement.SharedAxisOf(
		prismplacement.Operand{Frame: frame, Xform: tool.Xform}, tool.PlacementOperand()).OK {
		// The routes before this one read a tool that shares the target's axes.
		return nil, false, nil
	}
	change, stated := frameInto(frame, tool.Frame, tool.Xform)
	if !stated {
		return nil, false, nil
	}
	slab, stated, err := change.slab(budget, stackedrecord.Slab{Regions: []momentinput.Profile{tool.Profile},
		Z0: tool.Z0, Z1: tool.Z1, Z0Delta: tool.Z0Delta, Z1Delta: tool.Z1Delta,
		Z0Denoted: tool.Z0Denoted, Z1Denoted: tool.Z1Denoted})
	if err != nil || !stated {
		return nil, false, err
	}
	tool = prismrecord.Payload{Frame: frame, Xform: tool.Xform, Profile: slab.Regions[0],
		Z0: slab.Z0, Z1: slab.Z1, Z0Delta: slab.Z0Delta, Z1Delta: slab.Z1Delta,
		Z0Denoted: slab.Z0Denoted, Z1Denoted: slab.Z1Denoted}

	out, ok, err := cutInFrame(ctx, a, tool)
	if errors.Is(err, decaderr.ErrUnsupported) {
		return nil, false, ctx.Err()
	}
	return out, ok && err == nil, err
}

// cutInFrame runs the through and the blind route of a's record.
func cutInFrame(ctx context.Context, a topo.Payload, tool prismrecord.Payload) (topo.Payload, bool, error) {
	if _, ok := a.(prismrecord.Payload); ok {
		if out, ok, err := prismcells.TryAnalytic(ctx, meshbool.OpCut, a, tool); ok || err != nil {
			return out, ok && out.SectionDelta == 0, err
		}
		out, ok, err := TryBlindStackedCut(ctx, a, tool)
		return out, ok && out.SectionDelta == 0, err
	}
	for _, route := range []func(context.Context, topo.Payload, topo.Payload) (stackedrecord.Payload, bool, error){
		TryStackedThroughCut, TryStackedBlindCut,
	} {
		if out, ok, err := route(ctx, a, tool); ok || err != nil {
			return out, ok && out.SectionDelta == 0, err
		}
	}
	return nil, false, nil
}
