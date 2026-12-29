package prismshell

import (
	"context"
	"errors"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionaudit"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// Cavity is a cap shell's offset section. Where Merged is empty it is the
// section offset loop by loop, and CapShellInput.SectionDelta reads its
// displacement. Otherwise Merged lists, in increasing order, the holes whose
// grown loops the outline took in, and Delta is the section's displacement.
type Cavity struct {
	Section momentinput.Profile
	Merged  []int
	Delta   float64
}

// CavitySection is OffsetSection, and for an inward shell that keeps one cap it
// also takes a section whose grown holes cross the inset outline
// (agent-docs/modify-design.md §8, the merged hole). Every other refusal of
// OffsetSection is returned as it is.
func (in CapShellInput) CavitySection(ctx context.Context, budget *proofbound.WorkBudget) (Cavity, error) {
	offset, err := in.constructOffset(budget)
	if err != nil {
		return Cavity{}, err
	}
	refusal := offset2d.AuditOffsetSectionBudget(budget, in.Prism.Profile, offset)
	if refusal == nil {
		return Cavity{Section: offset}, nil
	}
	refusal = CancelCause(refusal)
	if in.Sense <= 0 || in.KeptCaps != 1 || in.Prism.SectionDelta != 0 || !errors.Is(refusal, decaderr.ErrUnsupported) {
		return Cavity{}, refusal
	}
	delta, err := in.SectionDelta(budget)
	if err != nil {
		return Cavity{}, err
	}
	cavity, ok, err := MergedCavity(ctx, budget, in.Prism.Profile, offset, delta)
	if err != nil {
		return Cavity{}, CancelCause(err)
	}
	if !ok {
		return Cavity{}, refusal
	}
	return cavity, nil
}

// MergedCavity takes into offset's outer loop every grown circular hole that
// crosses it: the cavity of an inward offset is the inset outline less the
// grown holes. offset is profile moved inward loop by loop, within delta of the
// exact offset. ok is false where the section is not of that kind: no hole
// crosses the outline, a crossing loop is no whole circle, two of the crossing
// circles meet, sketch does not cut the outline into one certified loop, or the
// result's loops are not clear of one another and nested by more than their
// displacements.
func MergedCavity(ctx context.Context, budget *proofbound.WorkBudget, profile, offset momentinput.Profile,
	delta float64) (Cavity, bool, error) {
	var none Cavity
	if len(offset.Holes) != len(profile.Holes) {
		return none, false, nil
	}
	audit := func(loops ...sectionrecord.LoopRecord) (bool, error) {
		entries, err := sectionaudit.EntriesOf(budget, loops)
		if err == nil {
			err = sectionaudit.Crossing(budget, entries)
		}
		if errors.Is(err, decaderr.ErrUnsupported) {
			return false, budget.Err()
		}
		return err == nil, err
	}
	var merged []int
	var circles, kept []sectionrecord.LoopRecord
	for i, hole := range offset.Holes {
		apart, err := audit(offset.Outer, hole)
		if err != nil {
			return none, false, err
		}
		if apart {
			kept = append(kept, hole)
			continue
		}
		if len(hole.Segments) != 1 {
			return none, false, nil
		}
		if _, ok := hole.Segments[0].(sectionrecord.CircleSeg); !ok {
			return none, false, nil
		}
		merged = append(merged, i)
		circles = append(circles, hole)
	}
	if len(merged) == 0 {
		return none, false, nil
	}
	if len(circles) > 1 {
		if apart, err := audit(circles...); err != nil || !apart {
			return none, false, err
		}
	}

	// One private scene holds the outline and every grown disk, so no cut reads
	// the computed end of an earlier one.
	disks := make([]momentinput.Profile, len(circles))
	for i, circle := range circles {
		disk, err := offset2d.ReverseLoopRecordContext(ctx, circle)
		if err != nil {
			return none, false, err
		}
		disks[i] = momentinput.Profile{Outer: disk}
	}
	outline := momentinput.Profile{Outer: offset.Outer}
	if _, within, err := prismcells.RegionsWithinWorkCap(budget, append([]momentinput.Profile{outline}, disks...)...); err != nil || !within {
		return none, false, err
	}
	s, tags, scene, err := prismcells.BuildProfileScene(budget, []momentinput.Profile{outline}, disks,
		&prismcells.Reexpression{Identity: true})
	if err != nil {
		return none, false, err
	}
	cells, err := prismcells.CellProfiles(ctx, budget, s)
	if err != nil || len(cells) == 0 {
		return none, false, err
	}
	if ok, err := scene.ChargeCrossings(budget, tags, cells, delta, delta, 0); err != nil || !ok {
		return none, false, err
	}
	selected, ok, err := prismcells.GroupCutCells(budget, prismcells.GroupScene{Sketch: s, Tags: tags, Profiles: cells, Delta: scene})
	if err != nil || !ok {
		return none, false, err
	}
	section, cutDelta, ok, err := prismcells.Merge(budget, selected)
	if fallBack, err := prismcells.AmplifiedFallback(scene.Amplified, err); fallBack || err != nil || !ok {
		return none, false, err
	}
	if len(section.Holes) != 0 {
		return none, false, nil
	}
	cur, curDelta := section, scene.Merged(delta, delta, 0, cutDelta)
	cur.Holes = kept

	loops := append([]sectionrecord.LoopRecord{cur.Outer}, cur.Holes...)
	entries, err := sectionaudit.EntriesOf(budget, loops)
	if err == nil {
		// The outline is within curDelta of the denoted one and each kept
		// loop within delta, so held loops must be that much further apart.
		var floor float64
		floor, err = sectionaudit.ContactFloor(budget, entries)
		if err == nil {
			floor = proofbound.AbsSumUpper(floor, curDelta, delta)
			if proofbound.IsNonFinite(floor) {
				return none, false, nil
			}
			err = sectionaudit.CrossingWithFloor(budget, entries, floor)
		}
	}
	if err == nil {
		err = sectionaudit.Nesting(budget, entries, len(loops))
	}
	if errors.Is(err, decaderr.ErrUnsupported) || errors.Is(err, decaderr.ErrDegenerate) {
		return none, false, budget.Err()
	}
	if err != nil {
		return none, false, err
	}
	return Cavity{Section: cur, Merged: merged, Delta: curDelta}, true, nil
}

// MergedSkinsClear reports whether each hole MergedCavity took in stays more
// than the wall's thickness from profile's outline, offset being profile's
// loop-by-loop inward offset by that thickness: the grown hole then does not
// reach the outline. A hole nearer than that leaves, between its own wall and
// the outline's, two facing skins closer than the thickness.
func MergedSkinsClear(budget *proofbound.WorkBudget, profile, offset momentinput.Profile, merged []int) (bool, error) {
	if len(offset.Holes) != len(profile.Holes) {
		return false, nil
	}
	for _, i := range merged {
		entries, err := sectionaudit.EntriesOf(budget, []sectionrecord.LoopRecord{profile.Outer, offset.Holes[i]})
		if err == nil {
			err = sectionaudit.Crossing(budget, entries)
		}
		if errors.Is(err, decaderr.ErrUnsupported) {
			return false, budget.Err()
		}
		if err != nil {
			return false, err
		}
	}
	return true, nil
}
