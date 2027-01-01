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
	tool, ok, err := ownPlaneTool(ctx, a, b, true)
	if err != nil || !ok {
		return nil, false, err
	}
	out, ok, err := cutInFrame(ctx, a, tool)
	if errors.Is(err, decaderr.ErrUnsupported) {
		return nil, false, ctx.Err()
	}
	return out, ok && err == nil, err
}

// OwnPlaneUnion joins a prism of whole lines, arcs and circles, with or without holes, drawn
// on a plane of its own, to a prism or a stacked prism (agent-docs/prism-boolean-design.md
// §3.1 "Tool on its own plane"). It states b in a's frame as OwnPlaneCut does and
// runs the Union routes a prism drawn in that frame takes. A crossing of two round
// outlines rounds where they meet, so a stacked prism or a BRep may carry a section
// displacement, as it does for two prisms drawn in one frame. Every refusal misses:
// the mesh path builds those pairs.
func OwnPlaneUnion(ctx context.Context, a, b topo.Payload) (topo.Payload, bool, error) {
	tool, ok, err := statedTool(ctx, a, b, false, false, true)
	if err != nil || !ok {
		return nil, false, err
	}
	out, ok, err := unionInFrame(ctx, a, tool)
	if prismcells.TrialDeclined(err) {
		return nil, false, ctx.Err()
	}
	return out, ok && err == nil, err
}

// OwnPlaneIntersect intersects two prisms drawn on planes of their own
// (agent-docs/prism-boolean-design.md §3.1 "Tool on its own plane"). It states one
// operand in the other's frame as OwnPlaneCut does, the hole-free one where only one
// has holes, and runs the Intersect routes of one frame. A result with a displaced
// section misses, as does every refusal: the mesh path builds those pairs. It takes
// two prisms whose outlines carry no rounding from an earlier blend.
func OwnPlaneIntersect(ctx context.Context, a, b topo.Payload) (topo.Payload, bool, error) {
	if !unrounded(a) || !unrounded(b) {
		return nil, false, nil
	}
	if holed, ok := b.(prismrecord.Payload); ok && len(holed.Profile.Holes) != 0 {
		a, b = b, a
	}
	tool, ok, err := ownPlaneTool(ctx, a, b, false)
	if err != nil || !ok {
		return nil, false, err
	}
	out, ok, err := Try(ctx, meshbool.OpIntersect, a, tool)
	if prismcells.TrialDeclined(err) {
		return nil, false, ctx.Err()
	}
	return out, ok && err == nil && out.SectionDelta == 0, err
}

// unrounded reports whether payload is a prism that no blend or other rewrite left
// with rounding beside its SectionDelta (prismrecord.Payload.Rounded and its carrier records).
func unrounded(payload topo.Payload) bool {
	p, ok := payload.(prismrecord.Payload)
	return ok && p.Rounded == nil && p.Carriers == nil && p.BlendCarriers == nil && !p.InsetBlend && !prismrecord.HasInset(p)
}

// PlacedTool states b, placed differently from a as a tool moved by Transform is, in a's frame and placement, whatever
// axes the two share: the routes that want one placement then read it (agent-docs/prism-boolean-design.md §3.1 "Tool on
// its own plane"). It misses where the two are placed alike, and wherever ownPlaneTool cannot state b exactly.
func PlacedTool(ctx context.Context, a, b topo.Payload, cut bool) (prismrecord.Payload, bool, error) {
	if a == nil || b == nil || a.Transform() == b.Transform() {
		return prismrecord.Payload{}, false, nil
	}
	return statedTool(ctx, a, b, cut, true, false)
}

// ToolInFrame states b in a's frame, whether b is drawn on its own plane or moved there (agent-docs/prism-boolean-design.md
// Part G §3 "Counterbore of a banded body"). It misses wherever ownPlaneTool cannot state b exactly, once a round tool
// turned about its own axis has taken a's axes.
func ToolInFrame(ctx context.Context, a, b topo.Payload) (prismrecord.Payload, bool, error) {
	if a == nil || b == nil {
		return prismrecord.Payload{}, false, nil
	}
	if target, ok := a.(breprecord.Payload); ok && len(target.Faces) != 0 {
		if tool, ok := b.(prismrecord.Payload); ok {
			b = unturnedTool(target.Faces[0].Frame, tool)
		}
	}
	return statedTool(ctx, a, b, true, true, false)
}

// unturnedTool is tool with ref's axes where its section is one whole circle about its frame's origin: the turn of the
// frame about the circle's axis states the same solid. The held U and V are square only to rounding, and the record
// denotes the ideal circle. It is tool itself unless the new frame keeps the held normal exactly.
func unturnedTool(ref r3.Frame, tool prismrecord.Payload) prismrecord.Payload {
	if len(tool.Profile.Holes) != 0 || len(tool.Profile.Outer.Segments) != 1 {
		return tool
	}
	circle, ok := tool.Profile.Outer.Segments[0].(momentinput.CircleSeg)
	if !ok || circle.Center != (momentinput.Point2{}) {
		return tool
	}
	for _, axes := range [][2]r3.Vec{{ref.U(), ref.V()}, {ref.V(), ref.U()}} {
		frame, err := r3.NewFrame(tool.Frame.Origin(), axes[0], axes[1])
		if err == nil && frame.U() == axes[0] && frame.V() == axes[1] && frame.N() == tool.Frame.N() {
			tool.Frame = frame
			return tool
		}
	}
	return tool
}

// ownPlaneTool states b in a's frame. It misses unless b is an undisplaced,
// hole-free prism of whole analytic segments whose every center, corner and level
// has an exact image there, and unless the routes before it could not read b. The two may be placed differently, as a tool
// moved by Transform is. cut says that b is taken out of a, and a tool that reaches past both ends of a then needs no exact
// image of its own levels.
func ownPlaneTool(ctx context.Context, a, b topo.Payload, cut bool) (prismrecord.Payload, bool, error) {
	return statedTool(ctx, a, b, cut, false, false)
}

// statedTool is ownPlaneTool. With shared it also states a tool that shares the target's axes, and with holed a tool
// whose profile has holes, which only a Union reads.
func statedTool(ctx context.Context, a, b topo.Payload, cut, shared, holed bool) (prismrecord.Payload, bool, error) {
	tool, ok := b.(prismrecord.Payload)
	if !ok || tool.SurfaceResult || prismrecord.HasInset(tool) || tool.SectionDelta != 0 ||
		!holed && len(tool.Profile.Holes) != 0 {
		return prismrecord.Payload{}, false, nil
	}
	var frame r3.Frame
	var low, high float64 // a's ends
	switch target := a.(type) {
	case breprecord.Payload:
		if !shared || len(target.Faces) == 0 || target.SectionDelta() != 0 {
			return prismrecord.Payload{}, false, nil
		}
		// A BRep has no sweep of its own, so the frame takes the tool's, and no pair of ends, so the tool keeps its
		// own levels.
		var turned bool
		into := prismplacement.Operand{Frame: target.Faces[0].Frame, Xform: a.Transform()}
		if frame, turned = sweepFrame(into, tool.PlacementOperand()); !turned {
			return prismrecord.Payload{}, false, nil
		}
		cut = false
	case prismrecord.Payload:
		if target.SectionDelta != 0 {
			return prismrecord.Payload{}, false, nil
		}
		frame, cut = target.Frame, cut && plainLevel(target.Z0, target.Z0Delta, target.Z0Denoted) &&
			plainLevel(target.Z1, target.Z1Delta, target.Z1Denoted)
		low, high = target.Z0, target.Z1
	case stackedrecord.Payload:
		if target.SectionDelta != 0 {
			return prismrecord.Payload{}, false, nil
		}
		frame, cut = target.Frame, false
	default:
		return prismrecord.Payload{}, false, nil
	}
	budget := proofbound.NewWorkBudget(ctx)
	if err := budget.Err(); err != nil {
		return prismrecord.Payload{}, false, err
	}
	for _, loop := range append([]momentinput.LoopRecord{tool.Profile.Outer}, tool.Profile.Holes...) {
		for _, segment := range loop.Segments {
			if err := budget.Step(); err != nil {
				return prismrecord.Payload{}, false, err
			}
			if !wholeAnalytic(segment) {
				return prismrecord.Payload{}, false, nil
			}
		}
	}
	into := prismplacement.Operand{Frame: frame, Xform: a.Transform()}
	if !shared && prismplacement.SharedAxisOf(into, tool.PlacementOperand()).OK {
		// The routes before this one read a tool that shares the target's axes.
		return prismrecord.Payload{}, false, nil
	}
	change, stated := placedInto(into, tool.PlacementOperand())
	if !stated {
		return prismrecord.Payload{}, false, nil
	}
	own := stackedrecord.Slab{Regions: []momentinput.Profile{tool.Profile},
		Z0: tool.Z0, Z1: tool.Z1, Z0Delta: tool.Z0Delta, Z1Delta: tool.Z1Delta,
		Z0Denoted: tool.Z0Denoted, Z1Denoted: tool.Z1Denoted}
	slab, stated, err := change.slab(budget, own)
	if err == nil && !stated && cut {
		slab, stated, err = change.through(budget, own, low, high)
	}
	if err != nil || !stated {
		return prismrecord.Payload{}, false, err
	}
	return prismrecord.Payload{Frame: frame, Xform: into.Xform, Profile: slab.Regions[0],
		Z0: slab.Z0, Z1: slab.Z1, Z0Delta: slab.Z0Delta, Z1Delta: slab.Z1Delta,
		Z0Denoted: slab.Z0Denoted, Z1Denoted: slab.Z1Denoted}, true, nil
}

// sweepFrame is into's frame, or the frame at its origin with its axes taken in turn, whose sweep is the one of tool.
// The tool's axes are a signed permutation of that frame's exactly, so its record can be stated there. ok is false for a
// tool turned by any other angle.
func sweepFrame(into, tool prismplacement.Operand) (r3.Frame, bool) {
	u, v, n := into.Frame.U(), into.Frame.V(), into.Frame.N()
	for i, axes := range [3][2]r3.Vec{{u, v}, {v, n}, {n, u}} {
		frame := into.Frame
		if i > 0 {
			var err error
			frame, err = r3.NewFrame(into.Frame.Origin(), axes[0], axes[1])
			if err != nil || frame.U() != axes[0] || frame.V() != axes[1] {
				continue
			}
		}
		if _, ok := placedInto(prismplacement.Operand{Frame: frame, Xform: into.Xform}, tool); ok {
			return frame, true
		}
	}
	return r3.Frame{}, false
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
	switch out.(type) {
	case stackedrecord.Payload, breprecord.Payload:
		return out, true, nil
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
