package prismcells

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// RestatedOuter is the outer loop of a hole-free section of operand B in operand
// A's frame, with a bound on how far each point lies from the one it denotes. The
// identity re-expression returns the record itself. Any other arranges the loop
// alone, so every coordinate is one sketch recorded. ok is false when sketch does
// not return the loop as one whole valid cell.
func RestatedOuter(ctx context.Context, budget *proofbound.WorkBudget, loop sectionrecord.LoopRecord,
	reexpress *Reexpression) (sectionrecord.LoopRecord, float64, bool, error) {
	if reexpress.Identity {
		return loop, 0, true, nil
	}
	section := momentinput.Profile{Outer: loop}
	if err := RequireRegionsWithinCap(budget, momentinput.Profile{}, section); err != nil {
		return sectionrecord.LoopRecord{}, 0, false, err
	}
	s, tags, charge, err := BuildScene(budget, momentinput.Profile{}, section, reexpress)
	if err != nil {
		return sectionrecord.LoopRecord{}, 0, false, err
	}
	profiles, err := ArrangeScene(ctx, s)
	if err != nil {
		return sectionrecord.LoopRecord{}, 0, false, err
	}
	want, err := LoopEntitySet(budget, tags, true, -1)
	if err != nil {
		return sectionrecord.LoopRecord{}, 0, false, err
	}
	match, resolved, err := FindLoopMatch(budget, profiles, want, nil)
	if err != nil || !resolved || !match.Valid {
		return sectionrecord.LoopRecord{}, 0, false, err
	}
	recorded, err := RecordArrangedProfileContext(ctx, match)
	if err != nil {
		return sectionrecord.LoopRecord{}, 0, false, err
	}
	return recorded.Outer, proofbound.AbsSumUpper(charge.B, reexpress.Delta), true, nil
}
