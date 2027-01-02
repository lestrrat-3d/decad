package classbgeom

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// This file reads a tool that stands in an opening of a face it would else meet
// (agent-docs/prism-boolean-design.md Part G §3 "Tool inside a round wall"): a boss on a
// pocket's floor that reaches the pocket's rim.

// markOpenings sets FaceRecord.Open for each planar face across the tool's sweep that
// the tool passes through one hole of. It asks only about faces whose box meets the
// tool's tube and that clearOf does not clear by a circle.
func (cp *Pair) markOpenings(ctx context.Context) error {
	tube, err := cp.tool.tube()
	if err != nil {
		return err
	}
	for i, f := range cp.faces {
		if err := ctx.Err(); err != nil {
			return err
		}
		if f.Region == nil || len(f.Region.Holes) == 0 || f.Axis[2] != cp.d() {
			continue
		}
		face, err := f.near()
		if err != nil {
			return err
		}
		if face.Apart(tube) {
			continue
		}
		if apart, err := cp.tool.clearOf(f); err != nil {
			return err
		} else if apart {
			continue
		}
		if cp.faces[i].Open, err = cp.inOpening(ctx, i); err != nil {
			return err
		}
	}
	return nil
}

// inOpening reports whether the tool's section lies strictly inside one hole of face
// fi. Sketch's cells say that the hole holds the section (prismcells.MatchCutNoOp), and
// prismcells.LoopClear proves a gap between the two outlines, both stated exactly in g.
// False proves nothing.
func (cp *Pair) inOpening(ctx context.Context, fi int) (bool, error) {
	f, record := cp.x.Faces[fi], cp.faces[fi]
	slab, ok := Across(AcrossFace{Planar: true, Z0: record.Z0, Z0Delta: record.Z0Delta,
		Outward: record.Outward, Axis: record.Axis, Sign: record.Sign}, cp.d())
	if !ok {
		return false, nil
	}
	budget := proofbound.NewWorkBudget(ctx)
	face, err := RestateSlabFace(budget, SlabFaceInput{Region: f.Region, Z0: f.Z0, Z1: f.Z1,
		Sweep: f.Sweep, Normal: f.Frame.N()}, cp.embeds[fi], cp.axis, cp.sign, slab)
	if err != nil {
		return false, err
	}
	section := cp.y.Profile
	for _, hole := range face.Region.Holes {
		if leavesOuter(section.Outer, hole) {
			continue
		}
		apart, err := prismcells.LoopClear(budget, section.Outer, []sectionrecord.LoopRecord{hole}, cp.margin)
		if err != nil {
			return false, err
		}
		if !apart {
			continue
		}
		// The other holes take no part: a section inside this one is inside it whatever
		// else the face holds.
		alone := momentinput.Profile{Outer: face.Region.Outer, Holes: []sectionrecord.LoopRecord{hole}}
		in, err := cp.holeHolds(ctx, budget, alone)
		if err != nil || in {
			return in, err
		}
	}
	return false, nil
}

// holeHolds reports whether sketch arranges the tool's section inside the one hole of
// region.
func (cp *Pair) holeHolds(ctx context.Context, budget *proofbound.WorkBudget, region momentinput.Profile) (bool, error) {
	target := prismrecord.Payload{Profile: region, Frame: cp.g, Xform: cp.x.Xform, Z0: 0, Z1: 1}
	tool := prismrecord.Payload{Profile: cp.y.Profile, Frame: cp.g, Xform: cp.x.Xform, Z0: 0, Z1: 1}
	if _, within, err := prismcells.RegionsWithinWorkCap(budget, target.Profile, tool.Profile); err != nil || !within {
		return false, err
	}
	reexpress, err := prismcells.NewReexpression(target.PlacementOperand(), tool.PlacementOperand())
	if err != nil {
		return false, err
	}
	_, profiles, tags, delta, err := prismcells.CutCells(ctx, budget, target.Profile, tool.Profile, reexpress)
	if err != nil || delta.A != 0 || delta.B != 0 {
		return false, err
	}
	return prismcells.MatchCutNoOp(budget, tags, profiles, len(region.Holes))
}
