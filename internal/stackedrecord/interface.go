package stackedrecord

import (
	"context"
	"reflect"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// Exposed reverses each exclusive hole into one exposed patch.
func Exposed(ctx context.Context, holes []sectionrecord.LoopRecord) ([]momentinput.Profile, error) {
	out := make([]momentinput.Profile, 0, len(holes))
	for _, hole := range holes {
		reversed, err := offset2d.ReverseLoopRecordContext(ctx, hole)
		if err != nil {
			return nil, err
		}
		out = append(out, momentinput.Profile{Outer: reversed})
	}
	return out, nil
}

// SeparatedOpposed asks sketch for one valid, whole cell per exclusive hole
// interior, no two cells sharing a vertex and no curved pair that sketch's
// intersection query finds touching (prismcells.ProveGroupApart). A scene
// charge would leave their true separation unproved. Two opposed holes
// meeting at one corner or one tangency would leave the body meeting itself
// at that point, so they are not separate.
func SeparatedOpposed(ctx context.Context, budget *proofbound.WorkBudget,
	lowerOnly, upperOnly []sectionrecord.LoopRecord) (Interface, bool, error) {
	if len(lowerOnly) == 0 || len(upperOnly) == 0 {
		return Interface{}, false, nil
	}
	lower, err := Exposed(ctx, upperOnly)
	if err != nil {
		return Interface{}, false, err
	}
	upper, err := Exposed(ctx, lowerOnly)
	if err != nil {
		return Interface{}, false, err
	}
	regions := make([]momentinput.Profile, 0, len(lower)+len(upper))
	regions = append(regions, lower...)
	regions = append(regions, upper...)
	separate, charge, err := prismcells.ProveGroupApart(ctx, budget, regions)
	if err != nil || !separate || charge != 0 {
		return Interface{}, false, err
	}
	return Interface{LowerExposed: lower, UpperExposed: upper}, true, nil
}

// HasOpposed reports whether one interface exposes material on both sides.
func HasOpposed(interfaces []Interface) bool {
	for _, boundary := range interfaces {
		if len(boundary.LowerExposed) != 0 && len(boundary.UpperExposed) != 0 {
			return true
		}
	}
	return false
}

// EnclosingExposed records the material between a new, enclosing hole and
// the earlier holes it contains. The cut's sketch cells prove that nesting.
func EnclosingExposed(ctx context.Context, outer sectionrecord.LoopRecord,
	inner []sectionrecord.LoopRecord) ([]momentinput.Profile, error) {
	reversed, err := offset2d.ReverseLoopRecordContext(ctx, outer)
	if err != nil {
		return nil, err
	}
	holes := append([]sectionrecord.LoopRecord(nil), inner...)
	return []momentinput.Profile{{Outer: reversed, Holes: holes}}, nil
}

// UnionExposed records a wider region with the narrower outer as a reversed hole,
// followed by the wider region's holes that end at the interface. A hole both
// regions record runs through the narrower one and bounds no exposed patch. The
// caller proves that the ending holes lie apart from the narrower region.
func UnionExposed(ctx context.Context, wider, narrower momentinput.Profile) ([]momentinput.Profile, error) {
	hole, err := offset2d.ReverseLoopRecordContext(ctx, narrower.Outer)
	if err != nil {
		return nil, err
	}
	ending, _ := ExclusiveHoles(wider, narrower)
	holes := append([]sectionrecord.LoopRecord{hole}, ending...)
	return []momentinput.Profile{{Outer: wider.Outer, Holes: holes}}, nil
}

// ExclusiveHoles returns the recorded holes present on only one side of a
// slab interface. The caller proves nesting or separation before admission.
func ExclusiveHoles(lower, upper momentinput.Profile) ([]sectionrecord.LoopRecord, []sectionrecord.LoopRecord) {
	var lowerOnly, upperOnly []sectionrecord.LoopRecord
	for _, hole := range lower.Holes {
		if !containsLoop(upper.Holes, hole) {
			lowerOnly = append(lowerOnly, hole)
		}
	}
	for _, hole := range upper.Holes {
		if !containsLoop(lower.Holes, hole) {
			upperOnly = append(upperOnly, hole)
		}
	}
	return lowerOnly, upperOnly
}

func containsLoop(loops []sectionrecord.LoopRecord, wanted sectionrecord.LoopRecord) bool {
	for _, loop := range loops {
		// Segment records have several dynamic types, including slices and
		// unexported fields. A whole-record comparison preserves nil slices.
		if reflect.DeepEqual(loop, wanted) {
			return true
		}
	}
	return false
}
