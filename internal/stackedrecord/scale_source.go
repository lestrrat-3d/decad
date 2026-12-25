package stackedrecord

import "github.com/lestrrat-3d/decad/internal/proofbound"

// StraightAndExact reports a stack whose sections and exposed faces hold lines
// alone and which carries no displacement. Each slab, loop and segment read
// charges budget one step.
func (sp Payload) StraightAndExact(budget *proofbound.WorkBudget) (bool, error) {
	if sp.SectionDelta != 0 {
		return false, nil
	}
	for _, slab := range sp.Slabs {
		if err := budget.Step(); err != nil {
			return false, err
		}
		if slab.Z0Delta != 0 || slab.Z1Delta != 0 {
			return false, nil
		}
		for _, region := range slab.Regions {
			if ok, err := region.AllLinesWithin(budget); err != nil || !ok {
				return false, err
			}
		}
	}
	for _, boundary := range sp.Interfaces {
		for _, region := range boundary.LowerExposed {
			if ok, err := region.AllLinesWithin(budget); err != nil || !ok {
				return false, err
			}
		}
		for _, region := range boundary.UpperExposed {
			if ok, err := region.AllLinesWithin(budget); err != nil || !ok {
				return false, err
			}
		}
	}
	return true, nil
}
