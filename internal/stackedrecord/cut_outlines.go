package stackedrecord

import (
	"context"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// CutOutlines cuts a hole-free prism out of a stack whose outer loop changes
// between slabs, such as a plate with a boss
// (agent-docs/prism-boolean-design.md Part S §6 "Cuts beside and through a boss").
// Each slab the tool reaches in height is kept when the tool's section is apart
// from its outer loop, and cut when the section lies strictly inside. The tool
// ends outside the slabs it cuts or strictly inside one of them, which is split.
//
// Both answers need the tool's loop clear of the slab's loops
// (prismcells.LoopClear), so a touching pair is a miss, as is every refusal and
// every result the record does not state.
func CutOutlines(ctx context.Context, budget *proofbound.WorkBudget, sp Payload, tool prismrecord.Payload) (Payload, bool, error) {
	out, ok, err := cutOutlines(ctx, budget, sp, tool)
	if prismcells.TrialDeclined(err) {
		return Payload{}, false, budget.Err()
	}
	return out, ok && err == nil, err
}

func cutOutlines(ctx context.Context, budget *proofbound.WorkBudget, sp Payload, tool prismrecord.Payload) (Payload, bool, error) {
	outer := sp.OuterPrism()
	reexpress, err := prismcells.NewReexpression(outer.PlacementOperand(), tool.PlacementOperand())
	if err != nil {
		return Payload{}, false, err
	}
	section, displaced, ok, err := prismcells.RestatedOuter(ctx, budget, tool.Profile.Outer, reexpress)
	if err != nil || !ok {
		return Payload{}, false, err
	}
	displaced = proofbound.AbsSumUpper(displaced, tool.SectionDelta, sp.SectionDelta)
	shift := prismplacement.ZShift(outer.PlacementOperand(), tool.PlacementOperand())
	z0, ok0 := prismplacement.LevelRangeOf(tool.Z0, tool.Z0Delta, tool.Z0Denoted, shift)
	z1, ok1 := prismplacement.LevelRangeOf(tool.Z1, tool.Z1Delta, tool.Z1Denoted, shift)
	if !ok0 || !ok1 {
		return Payload{}, false, nil
	}

	active := make([]bool, len(sp.Slabs))
	apart := make([]bool, len(sp.Slabs))
	split, splitLow := -1, false
	for k, slab := range sp.Slabs {
		if len(slab.Regions) != 1 {
			return Payload{}, false, nil
		}
		lo, okLo := prismplacement.LevelRangeOf(slab.Z0, slab.Z0Delta, slab.Z0Denoted, new(big.Rat))
		hi, okHi := prismplacement.LevelRangeOf(slab.Z1, slab.Z1Delta, slab.Z1Denoted, new(big.Rat))
		if !okLo || !okHi {
			return Payload{}, false, nil
		}
		// The tool's section against the slab's outline is read for every slab:
		// a tool that ends at an interface meets the slab beyond it there.
		region := slab.Regions[0]
		if apart[k], err = outlinesApart(ctx, budget, region.Outer, section, displaced); err != nil {
			return Payload{}, false, err
		}
		if apart[k] || z1.AtOrBelow(lo) || hi.AtOrBelow(z0) {
			continue
		}
		loops := append([]sectionrecord.LoopRecord{region.Outer}, region.Holes...)
		if clears, err := prismcells.LoopClear(budget, section, loops, displaced); err != nil || !clears {
			return Payload{}, false, err
		}
		fromBelow, toAbove := z0.AtOrBelow(lo), hi.AtOrBelow(z1)
		switch {
		case fromBelow && toAbove:
		case split >= 0:
			return Payload{}, false, nil
		case toAbove && lo.Below(z0) && z0.Below(hi):
			split, splitLow = k, true
		case fromBelow && lo.Below(z1) && z1.Below(hi):
			split = k
		default:
			return Payload{}, false, nil
		}
		active[k] = true
	}

	result, prior := sp, sp.Interfaces
	if split >= 0 {
		bottom, top, lifted := prismplacement.ShiftedIntervalBy(tool.PlacementOperand(), shift)
		if !lifted {
			return Payload{}, false, nil
		}
		delta := tool.Z1Delta
		if splitLow {
			delta = tool.Z0Delta
		}
		inner, denoted := toolInnerEndShift(tool, bottom, top, !splitLow, shift)
		if result, prior, ok = splitSlab(sp, split, inner, denoted, delta); !ok {
			return Payload{}, false, nil
		}
		// The cut half is the one above the level when the tool's low end made it.
		active = append(active[:split], append([]bool{!splitLow, splitLow}, active[split+1:]...)...)
		apart = append(apart[:split], append([]bool{false, false}, apart[split+1:]...)...)
	}

	monotoneAt, cut := -1, false
	for k := range result.Slabs {
		cut = cut || active[k]
		if k == 0 || active[k-1] == active[k] {
			continue
		}
		if equalLoop(result.Slabs[k-1].Regions[0].Outer, result.Slabs[k].Regions[0].Outer) {
			if monotoneAt >= 0 {
				return Payload{}, false, nil
			}
			monotoneAt = k - 1
			continue
		}
		// One side of a changing outline is cut. The other side must stand off
		// the tool, or the cut would show its underside as a second open face.
		kept := k
		if active[k] {
			kept = k - 1
		}
		if !apart[kept] {
			return Payload{}, false, nil
		}
	}
	if !cut {
		return Payload{}, false, nil
	}
	return CutSlabs(ctx, budget, result, outer, tool, reexpress, active, prior, monotoneAt)
}

// outlinesApart reports whether the closed areas two hole-free loops bound share
// no point: the arrangement finds each whole, and the loops are clear.
func outlinesApart(ctx context.Context, budget *proofbound.WorkBudget, a, b sectionrecord.LoopRecord, displaced float64) (bool, error) {
	clears, err := prismcells.LoopClear(budget, a, []sectionrecord.LoopRecord{b}, displaced)
	if err != nil || !clears {
		return false, err
	}
	apart, _, err := prismcells.ProveGroupApartPairwise(ctx, budget, []momentinput.Profile{{Outer: a}, {Outer: b}}, displaced)
	if prismcells.TrialDeclined(err) {
		return false, budget.Err()
	}
	return apart && err == nil, err
}
