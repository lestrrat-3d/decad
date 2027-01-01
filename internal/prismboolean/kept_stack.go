package prismboolean

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/classbgeom"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// KeepStack returns joined, class B's Union of a and b, with the slabs of the
// operand that holds a stack and the other operand's prism as one more region
// (agent-docs/prism-boolean-design.md Part G §3 "Slabs of a one-face Union"). The
// prism must span one slab exactly, without a hole or a displacement, and its
// outline's box must lie apart from the box of every region there. Any other
// record comes back as it is, without slabs. Only cancellation returns an error.
func KeepStack(ctx context.Context, joined, a, b topo.Payload) (topo.Payload, error) {
	out, ok := joined.(breprecord.Payload)
	if !ok {
		return joined, nil
	}
	target, ok := a.(breprecord.Payload)
	if !ok {
		target, ok = b.(breprecord.Payload)
		b = a
	}
	tool, prism := b.(prismrecord.Payload)
	if !ok || !prism || target.Stack == nil || target.Stack.Delta != 0 || len(tool.Profile.Holes) != 0 ||
		tool.SectionDelta != 0 || tool.SurfaceResult || prismrecord.HasInset(tool) || tool.Xform != target.Xform ||
		len(target.Faces) == 0 || len(out.Faces) == 0 || out.Faces[0].Frame != target.Faces[0].Frame {
		return joined, nil
	}
	budget := proofbound.NewWorkBudget(ctx)
	stack, ok, err := withRegion(budget, *target.Stack, target.Faces[0], tool, turnedPassOf(ctx))
	if err != nil || !ok {
		return joined, ctx.Err()
	}
	out.Stack = &stack
	return out, nil
}

// withRegion is stack with tool's section as one more region of the slab tool
// spans. It answers false where KeepStack states none. first is the face whose frame the
// slabs are recorded in.
func withRegion(budget *proofbound.WorkBudget, stack breprecord.Stack, first breprecord.Face, tool prismrecord.Payload,
	pass *TurnedPass) (breprecord.Stack, bool, error) {
	src, ok, err := prismSource(budget, tool, tool.Profile.Outer)
	if err != nil || !ok {
		return stack, false, err
	}
	change, ok := frameInto(first.Frame, tool.Frame, tool.Xform)
	if !ok || !pass.admits(change) {
		return stack, false, nil
	}
	own, ok, err := change.slab(budget, *src.prism)
	// A turned circle's radius charge has no place in the stack's record, so such a tool states no slab.
	if err != nil || !ok || !plainSlab(own) || change.radiusCharge(own.Regions[0]) != 0 {
		return stack, false, err
	}
	box, err := outlineBox(budget, own.Regions[0].Outer)
	if err != nil {
		return stack, false, err
	}
	for k, slab := range stack.Slabs {
		if slab.Z0 != own.Z0 || slab.Z1 != own.Z1 || !plainSlab(slab) {
			continue
		}
		for _, region := range slab.Regions {
			other, err := outlineBox(budget, region.Outer)
			if err != nil || !boxesApart(box, other) {
				return stack, false, err
			}
		}
		slab.Regions = append(append([]momentinput.Profile(nil), slab.Regions...), own.Regions[0])
		stack.Slabs = append([]stackedrecord.Slab(nil), stack.Slabs...)
		stack.Slabs[k] = slab
		stack.Joined = true
		return stack, true, nil
	}
	return stack, false, nil
}

// plainSlab reports whether both levels of a slab denote their held floats.
func plainSlab(s stackedrecord.Slab) bool {
	return plainLevel(s.Z0, s.Z0Delta, s.Z0Denoted) && plainLevel(s.Z1, s.Z1Delta, s.Z1Denoted)
}

func boxesApart(a, b classbgeom.Box2) bool {
	return classbgeom.Apart(a.Lo[0], a.Hi[0], b.Lo[0], b.Hi[0]) || classbgeom.Apart(a.Lo[1], a.Hi[1], b.Lo[1], b.Hi[1])
}

// outlineBox is an exact box round a loop.
func outlineBox(budget *proofbound.WorkBudget, loop momentinput.LoopRecord) (classbgeom.Box2, error) {
	var out classbgeom.Box2
	for i, segment := range loop.Segments {
		if err := budget.Step(); err != nil {
			return out, err
		}
		box, err := classbgeom.SegmentBox(segment)
		if err != nil {
			return out, err
		}
		if i > 0 {
			box = classbgeom.Union(out, box)
		}
		out = box
	}
	return out, nil
}
