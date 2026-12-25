package prismboolean

import (
	"context"
	"errors"

	"github.com/lestrrat-3d/decad/internal/breprecord"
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
	tool, ok, err := ownPlaneTool(ctx, a, b)
	if err != nil || !ok {
		return nil, false, err
	}
	out, ok, err := cutInFrame(ctx, a, tool)
	if errors.Is(err, decaderr.ErrUnsupported) {
		return nil, false, ctx.Err()
	}
	return out, ok && err == nil, err
}

// OwnPlaneUnion joins a hole-free prism of whole lines, arcs or one circle, drawn
// on a plane of its own, to a prism or a stacked prism (agent-docs/prism-boolean-design.md
// §3.1 "Tool on its own plane"). It states b in a's frame as OwnPlaneCut does and
// runs the Union routes a prism drawn in that frame takes. A result with a displaced
// section misses, as does every refusal: the mesh path builds those pairs.
func OwnPlaneUnion(ctx context.Context, a, b topo.Payload) (topo.Payload, bool, error) {
	tool, ok, err := ownPlaneTool(ctx, a, b)
	if err != nil || !ok {
		return nil, false, err
	}
	out, ok, err := unionInFrame(ctx, a, tool)
	if errors.Is(err, decaderr.ErrUnsupported) {
		return nil, false, ctx.Err()
	}
	return out, ok && err == nil, err
}

// ownPlaneTool states b in a's frame. It misses unless b is an undisplaced,
// hole-free prism of whole analytic segments whose every center, corner and level
// has an exact image there, and unless the routes before it could not read b.
func ownPlaneTool(ctx context.Context, a, b topo.Payload) (prismrecord.Payload, bool, error) {
	tool, ok := b.(prismrecord.Payload)
	if !ok || tool.SurfaceResult || prismrecord.HasInset(tool) || tool.SectionDelta != 0 ||
		len(tool.Profile.Holes) != 0 {
		return prismrecord.Payload{}, false, nil
	}
	var frame r3.Frame
	switch target := a.(type) {
	case prismrecord.Payload:
		if target.SectionDelta != 0 {
			return prismrecord.Payload{}, false, nil
		}
		frame = target.Frame
	case stackedrecord.Payload:
		if target.SectionDelta != 0 {
			return prismrecord.Payload{}, false, nil
		}
		frame = target.Frame
	default:
		return prismrecord.Payload{}, false, nil
	}
	budget := proofbound.NewWorkBudget(ctx)
	if err := budget.Err(); err != nil {
		return prismrecord.Payload{}, false, err
	}
	for _, segment := range tool.Profile.Outer.Segments {
		if err := budget.Step(); err != nil {
			return prismrecord.Payload{}, false, err
		}
		if !wholeAnalytic(segment) {
			return prismrecord.Payload{}, false, nil
		}
	}
	if a.Transform() != tool.Xform || prismplacement.SharedAxisOf(
		prismplacement.Operand{Frame: frame, Xform: tool.Xform}, tool.PlacementOperand()).OK {
		// The routes before this one read a tool that shares the target's axes.
		return prismrecord.Payload{}, false, nil
	}
	change, stated := frameInto(frame, tool.Frame, tool.Xform)
	if !stated {
		return prismrecord.Payload{}, false, nil
	}
	slab, stated, err := change.slab(budget, stackedrecord.Slab{Regions: []momentinput.Profile{tool.Profile},
		Z0: tool.Z0, Z1: tool.Z1, Z0Delta: tool.Z0Delta, Z1Delta: tool.Z1Delta,
		Z0Denoted: tool.Z0Denoted, Z1Denoted: tool.Z1Denoted})
	if err != nil || !stated {
		return prismrecord.Payload{}, false, err
	}
	return prismrecord.Payload{Frame: frame, Xform: tool.Xform, Profile: slab.Regions[0],
		Z0: slab.Z0, Z1: slab.Z1, Z0Delta: slab.Z0Delta, Z1Delta: slab.Z1Delta,
		Z0Denoted: slab.Z0Denoted, Z1Denoted: slab.Z1Denoted}, true, nil
}

// unionInFrame runs the equal-interval route and the stacked route of a's record.
func unionInFrame(ctx context.Context, a topo.Payload, tool prismrecord.Payload) (topo.Payload, bool, error) {
	if _, ok := a.(prismrecord.Payload); ok {
		if out, ok, err := prismcells.TryAnalytic(ctx, meshbool.OpUnion, a, tool); ok || err != nil {
			return out, ok && out.SectionDelta == 0, err
		}
	}
	out, ok, err := TryStackedUnion(ctx, a, tool)
	if err != nil || !ok {
		return nil, false, err
	}
	switch out := out.(type) {
	case stackedrecord.Payload:
		return out, out.SectionDelta == 0, nil
	case breprecord.Payload:
		return out, out.SectionDelta() == 0, nil
	}
	return nil, false, nil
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
