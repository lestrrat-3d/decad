package stackedrecord

import (
	"context"
	"errors"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// ApplyCavityCut records a Cut whose hole-free tool lies strictly inside one
// slab, both ends and the whole section: the slab splits in three and only the
// middle one is cut, leaving a closed cavity (agent-docs/prism-boolean-design.md
// Part S §7). outer places the stack; tool is admitted against it. ok=false is
// a miss. A scene or audit this route cannot finish is a miss too, since the
// mesh path answers the pair.
func ApplyCavityCut(ctx context.Context, budget *proofbound.WorkBudget, sp Payload,
	outer, tool prismrecord.Payload) (Payload, bool, error) {
	if len(tool.Profile.Holes) != 0 {
		return Payload{}, false, nil
	}
	trimmed, err := prismcells.ProfileHasTrimmedCircularSource(budget, tool.Profile.Outer, tool.Profile.Holes)
	if err != nil || trimmed {
		return Payload{}, false, err
	}
	shift := prismplacement.ZShift(outer.PlacementOperand(), tool.PlacementOperand())
	z0, z1, ok := prismplacement.ShiftedIntervalBy(tool.PlacementOperand(), shift)
	if !ok {
		return Payload{}, false, nil
	}
	_, _, lowRange, highRange, ok := prismplacement.IntervalRangesShift(
		outer.PlacementOperand(), tool.PlacementOperand(), shift)
	if !ok || !lowRange.Below(highRange) {
		return Payload{}, false, nil
	}
	k := rangeSplit(sp.Slabs, lowRange)
	if k < 0 || rangeSplit(sp.Slabs, highRange) != k || len(sp.Slabs[k].Regions) != 1 {
		return Payload{}, false, nil
	}
	low, lowDenoted := toolInnerEndShift(tool, z0, z1, false, shift)
	high, highDenoted := toolInnerEndShift(tool, z0, z1, true, shift)
	// The upper level splits first, so the lower one still falls in slab k.
	split, prior, ok := splitSlab(sp, k, high, highDenoted, tool.Z1Delta)
	if !ok {
		return Payload{}, false, nil
	}
	split.Interfaces = prior
	split, prior, ok = splitSlab(split, k, low, lowDenoted, tool.Z0Delta)
	if !ok {
		return Payload{}, false, nil
	}
	reexpress, err := prismcells.NewReexpression(outer.PlacementOperand(), tool.PlacementOperand())
	if err != nil {
		return Payload{}, false, err
	}
	active := make([]bool, len(split.Slabs))
	active[k+1] = true
	result, ok, err := CutSlabs(ctx, budget, split, outer, tool, reexpress, active, prior, -1)
	if errors.Is(err, decaderr.ErrUnsupported) && ctx.Err() == nil {
		return Payload{}, false, nil
	}
	if err != nil || !ok {
		return Payload{}, false, err
	}
	// The cut must add the tool as one new hole. A tool inside an existing
	// hole removes nothing, and one that encloses holes is another shape.
	if len(result.Slabs[k+1].Regions[0].Holes) != len(sp.Slabs[k].Regions[0].Holes)+1 {
		return Payload{}, false, nil
	}
	return result, true, nil
}
