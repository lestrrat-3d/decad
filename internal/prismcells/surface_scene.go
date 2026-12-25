package prismcells

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/sketchrecord"
	"github.com/lestrrat-3d/sketch"
)

func surfaceScene(ctx context.Context, budget *proofbound.WorkBudget, receiver, tool SurfaceOperand,
	op SurfaceOperation) (*sketch.Sketch, map[sketch.Entity]Origin, []*sketch.Profile, error) {
	limit := StandardSceneLimit
	if op == SurfaceSplit {
		// A split keeps every hole of its target, and a plate's round holes cost
		// 256 segments each (agent-docs/surface-intersection-design.md §3.1).
		limit = CircleSceneLimit
	}
	segments, withinCap, err := RegionsWithinSceneLimit(budget, limit, receiver.Profile, tool.Profile)
	if err != nil {
		return nil, nil, nil, err
	}
	if !withinCap {
		switch op {
		case SurfaceTrim:
			return nil, nil, nil, WithWorkLimit(fmt.Errorf(
				`%w: the trim scene charges at least %d arranger segments against this evaluator's cap of %d; simplify the receiver or tool before trimming`,
				decaderr.ErrUnsupported, segments, MaxArrangementSegments), segments)
		case SurfaceSplit:
			return nil, nil, nil, WithWorkLimit(fmt.Errorf(`%w: the split scene charges %d arranger segments against the cap of %d`,
				decaderr.ErrUnsupported, segments, limit.maximum()), segments)
		default:
			return nil, nil, nil, WithWorkLimit(fmt.Errorf(`%w: the extend scene charges %d segments against the cap of %d`,
				decaderr.ErrUnsupported, segments, MaxArrangementSegments), segments)
		}
	}
	reexpress, err := NewReexpression(receiver.Placement, tool.Placement)
	if err != nil {
		return nil, nil, nil, err
	}
	s, tags, _, err := buildSceneRegions(budget, limit,
		[]SceneProfile{{Outer: receiver.Profile.Outer, Holes: receiver.Profile.Holes}},
		[]SceneProfile{{Outer: tool.Profile.Outer, Holes: tool.Profile.Holes}}, reexpress)
	if err != nil {
		return nil, nil, nil, err
	}
	if err := budget.Err(); err != nil {
		return nil, nil, nil, err
	}
	profiles, err := ArrangeScene(ctx, s)
	if err != nil {
		return nil, nil, nil, err
	}
	if err := budget.Err(); err != nil {
		return nil, nil, nil, err
	}
	return s, tags, profiles, nil
}

// ResolveSurfaceTrim selects and records the receiver's open walks from the
// private arrangement of an admitted Trim pair.
func ResolveSurfaceTrim(ctx context.Context, budget *proofbound.WorkBudget,
	receiver, tool SurfaceOperand, keepInside bool) ([]sectionrecord.ChainRecord, float64, error) {
	_, tags, profiles, err := surfaceScene(ctx, budget, receiver, tool, SurfaceTrim)
	if err != nil {
		return nil, 0, err
	}
	if len(profiles) == 0 {
		return nil, 0, fmt.Errorf(`%w: the receiver and tool's arrangement holds no bounded cell`, decaderr.ErrUnsupported)
	}
	// The structural no-crossing check runs before the classifier because
	// nested and disjoint arrangements are valid trim answers too.
	walks, err := ResolveTrimWalks(budget, tags, profiles, len(receiver.Profile.Holes), keepInside)
	if err != nil {
		return nil, 0, err
	}
	return RecordTrimWalks(budget, walks)
}

// SurfaceCell is one arranged target cell and its own section cut charge.
type SurfaceCell struct {
	Profile  momentinput.Profile
	CutDelta float64
}

// ResolveSurfaceSplit selects and records the target's separated cells.
func ResolveSurfaceSplit(ctx context.Context, budget *proofbound.WorkBudget,
	target, tool SurfaceOperand) ([]SurfaceCell, error) {
	scene, tags, profiles, err := surfaceScene(ctx, budget, target, tool, SurfaceSplit)
	if err != nil {
		return nil, err
	}
	if len(profiles) == 0 {
		return nil, fmt.Errorf(`%w: the split arrangement holds no bounded cell`, decaderr.ErrUnsupported)
	}
	selected, err := ResolveSplitCells(budget, tags, profiles, len(target.Profile.Holes))
	if err != nil {
		return nil, err
	}
	result := make([]SurfaceCell, len(selected))
	for i, cell := range selected {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		profile, err := recordSurfaceCellContext(ctx, cell)
		if err != nil {
			return nil, err
		}
		cutDelta, err := SplitCellCutDelta(budget, cell)
		if err != nil {
			return nil, err
		}
		// A piece whose corners sketch certifies on both recorded lines is stated by those corners, so its cut moves
		// nothing. The admission lets no operand with a displacement of its own reach this cut.
		if len(cell.Holes) == 0 {
			if exact, ok := reparameterizeExactLineLoop(scene, cell.Outer, profile.Outer.Segments); ok {
				profile.Outer.Segments, cutDelta = exact, 0
			}
		}
		result[i] = SurfaceCell{Profile: profile, CutDelta: cutDelta}
	}
	return result, nil
}

// SheetCovers reports whether the hole-free region sheet encloses the whole
// outline of target, by clean nesting: Sketch returns one cell bounded by the
// sheet's untouched outline with the target's untouched outline as its only
// hole (agent-docs/prism-boolean-design.md §4.2). The target's holes play no part.
// The arrangement cuts neither a tangency nor a shallow crossing of a curve, so
// RegionContact also refuses any point the two outlines share. False means not
// proven: a shared, touching or crossed outline reads false too. The
// two placements must share one axis exactly.
func SheetCovers(ctx context.Context, budget *proofbound.WorkBudget, sheet, target SurfaceOperand) (bool, error) {
	if len(sheet.Profile.Holes) != 0 {
		return false, nil
	}
	target.Profile = momentinput.Profile{Outer: target.Profile.Outer}
	for _, operand := range [2]SurfaceOperand{sheet, target} {
		analytic, err := ProfileAnalytic(budget, operand.Profile)
		if err != nil {
			return false, err
		}
		if !analytic {
			return false, fmt.Errorf(`%w: Split admits only line, circle and arc segments`, decaderr.ErrUnsupported)
		}
		whole, err := TrimProfileFullyWhole(budget, operand.Profile.Outer, nil)
		if err != nil {
			return false, err
		}
		if !whole {
			return false, fmt.Errorf(`%w: every segment the target or tool consumes must span its entity's own natural domain`, decaderr.ErrUnsupported)
		}
	}
	_, tags, profiles, err := surfaceScene(ctx, budget, sheet, target, SurfaceSplit)
	if err != nil {
		return false, err
	}
	sheetOuter, err := LoopEntitySet(budget, tags, false, -1)
	if err != nil {
		return false, err
	}
	targetOuter, err := LoopEntitySet(budget, tags, true, -1)
	if err != nil {
		return false, err
	}
	match, found, err := FindLoopMatch(budget, profiles, sheetOuter, []map[sketch.Entity]struct{}{targetOuter})
	if err != nil || !found {
		return false, err
	}
	if !match.Valid {
		return false, InvalidRegionError("split")
	}
	touch, err := RegionContact(budget, tags)
	if err != nil {
		return false, err
	}
	return !touch, nil
}

func recordSurfaceCellContext(ctx context.Context, cell *sketch.Profile) (momentinput.Profile, error) {
	if err := ctx.Err(); err != nil {
		return momentinput.Profile{}, err
	}
	type result struct {
		profile momentinput.Profile
		err     error
	}
	done := make(chan result)
	go func() {
		outer, holes, err := sketchrecord.RecordProfileLoops(cell)
		done <- result{profile: momentinput.Profile{Outer: outer, Holes: holes}, err: err}
	}()
	select {
	case recorded := <-done:
		return recorded.profile, recorded.err
	case <-ctx.Done():
		<-done
		return momentinput.Profile{}, ctx.Err()
	}
}

// ResolveSurfaceExtend reads sketch's nearest cut on the named carrier and
// widens that carrier's recorded range in its own parameter order. The full
// carrier is recreated in ascending order, so the scene and record use the
// same parameter: a reversed LineSeg does not need a 1 − t conversion.
func ResolveSurfaceExtend(ctx context.Context, budget *proofbound.WorkBudget,
	receiver, tool SurfaceOperand, seg sectionrecord.CurveSegment, atStart bool) (sectionrecord.CurveSegment, float64, error) {
	t0, t1, err := SegmentParamRange(seg)
	if err != nil {
		return nil, 0, err
	}
	old := t1
	if atStart {
		old = t0
	}
	if old == 0 || old == 1 {
		return nil, 0, fmt.Errorf(`%w: the named section end already reaches its carrier's own domain`, decaderr.ErrUnsupported)
	}
	full, err := FullExtendSegment(seg)
	if err != nil {
		return nil, 0, err
	}
	receiver.Profile = momentinput.Profile{Outer: sectionrecord.LoopRecord{Segments: []sectionrecord.CurveSegment{full}}}
	s, tags, profiles, err := surfaceScene(ctx, budget, receiver, tool, SurfaceExtend)
	if err != nil {
		return nil, 0, err
	}
	nearest, edge, found, err := ResolveExtendCut(budget, tags, profiles,
		func() ([]*sketch.Chain, error) { return ChainsContext(ctx, s.Chains) }, t0, t1, atStart)
	if err != nil {
		return nil, 0, err
	}
	if !found {
		return nil, 0, fmt.Errorf(
			`%w: the tool has no cut past the named end at t = %v inside the carrier's own natural domain, which is %s`,
			decaderr.ErrUnsupported, old, ExtendCarrierDomain(seg))
	}
	if edge.Entity != nil {
		if _, err := sketchrecord.RecordEdge(edge); err != nil {
			return nil, 0, err
		}
	}
	widened := ExtendSetBound(seg, atStart, nearest)
	delta, err := CutDelta(sketch.BoundaryEdge{Partial: true}, widened)
	if err != nil {
		return nil, 0, err
	}
	return widened, delta, nil
}
