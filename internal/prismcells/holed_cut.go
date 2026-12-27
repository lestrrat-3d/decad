package prismcells

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/sketch"
)

// resolveAndBuildHoledCut is the crossing sub-case for a target with holes
// (agent-docs/prism-boolean-design.md §4.2, "Cut whose tool crosses a hole of the target"):
// a through tool that crosses a hole, or crosses the outline of a target with
// holes. Every cell is read against all loops of the target and against the
// tool, and the cells of the target outside the tool are merged into one
// region with holes.
//
// It takes undisplaced operands whose mapped coordinates are exact, with no
// walked endpoint and no shared wall, so the result carries a carrier record.
// Every problem is a miss, and the mesh path builds the pair. Only
// cancellation is an error.
func resolveAndBuildHoledCut(ctx context.Context, budget *proofbound.WorkBudget, target, tool prismrecord.Payload,
	reexpress *Reexpression) (prismrecord.Payload, bool, error) {
	if len(tool.Profile.Holes) != 0 || target.SectionDelta != 0 || tool.SectionDelta != 0 ||
		(!reexpress.Identity && !reexpress.exact) {
		return prismrecord.Payload{}, false, nil
	}
	cr, ok, err := holedRecord(ctx, budget, target, tool, reexpress, false, func(a, b bool) bool { return a && !b })
	if err != nil || !ok {
		return prismrecord.Payload{}, false, ctx.Err()
	}
	merged, delta := cr.Profile, cr.SectionDelta
	result := prismrecord.Payload{
		Profile:      merged,
		Frame:        target.Frame,
		Xform:        target.Xform,
		Z0:           target.Z0,
		Z1:           target.Z1,
		Z0Delta:      target.Z0Delta,
		Z1Delta:      target.Z1Delta,
		Z0Denoted:    target.Z0Denoted,
		Z1Denoted:    target.Z1Denoted,
		SectionDelta: delta,
		Carriers:     cr,
	}
	if result.ExactCarriers, err = prismrecord.ListExactCarriers(budget, result, target); err != nil {
		return prismrecord.Payload{}, false, ctx.Err()
	}
	return result, true, nil
}

// resolveAndBuildHoledIntersect is Intersect's crossing sub-case for one operand with holes and one without: the cells
// inside both are merged into one region with holes. It takes what resolveAndBuildHoledCut takes, and the result is
// written under pa's placement over the two sweeps' common range.
func resolveAndBuildHoledIntersect(ctx context.Context, budget *proofbound.WorkBudget, pa, pb prismrecord.Payload,
	reexpress *Reexpression) (prismrecord.Payload, bool, error) {
	if (len(pa.Profile.Holes) != 0) == (len(pb.Profile.Holes) != 0) || pa.SectionDelta != 0 || pb.SectionDelta != 0 ||
		(!reexpress.Identity && !reexpress.exact) {
		return prismrecord.Payload{}, false, nil
	}
	cr, ok, err := holedRecord(ctx, budget, pa, pb, reexpress, true, func(a, b bool) bool { return a && b })
	if err != nil || !ok {
		return prismrecord.Payload{}, false, ctx.Err()
	}
	pbZ0, pbZ1 := prismplacement.AdmittedShiftedInterval(pa.PlacementOperand(), pb.PlacementOperand())
	z0, z0Delta := prismplacement.IntersectLowerEnd(pa.Z0, pa.Z0Delta, pbZ0, pb.Z0Delta)
	z1, z1Delta := prismplacement.IntersectUpperEnd(pa.Z1, pa.Z1Delta, pbZ1, pb.Z1Delta)
	result := prismrecord.Payload{
		Profile:      cr.Profile,
		Frame:        pa.Frame,
		Xform:        pa.Xform,
		Z0:           z0,
		Z1:           z1,
		Z0Delta:      z0Delta,
		Z1Delta:      z1Delta,
		SectionDelta: cr.SectionDelta,
		Carriers:     cr,
	}
	if result.ExactCarriers, err = prismrecord.ListExactCarriers(budget, result, pa, pb); err != nil {
		return prismrecord.Payload{}, false, ctx.Err()
	}
	return result, true, nil
}

// holedRecord is holedCutRegion's region as a carrier record over its own profile, its arcs joined at their seams and
// its section displacement set, audited against target's outer loop.
func holedRecord(ctx context.Context, budget *proofbound.WorkBudget, target, tool prismrecord.Payload,
	reexpress *Reexpression, restateLines bool, keep func(a, b bool) bool) (*prismrecord.CarrierRecord, bool, error) {
	merged, chains, cutDelta, ok, err := holedCutRegion(ctx, budget, target.Profile, tool.Profile, reexpress, restateLines, keep)
	if err != nil || !ok {
		return nil, false, err
	}
	cr, ok, err := exactLoopsRecord(chains, merged, cutDelta)
	if err != nil || !ok {
		return nil, false, err
	}
	if cr, err = joinSeams(cr); err != nil {
		return nil, false, err
	}
	if err := AuditMergeSection(budget, target, cr.Profile); err != nil {
		return nil, false, err
	}
	// CR4: a trimmed arc's Lemma H bound is twice its larger junction entry.
	delta := max(cr.SectionDelta, cr.HMax())
	if proofbound.IsNonFinite(delta) {
		return nil, false, nil
	}
	cr.SectionDelta = delta
	return cr, true, nil
}

// holedCutRegion is the one region of the cells keep takes, its outer loop first, with
// each loop's arranged edges in record order and the largest cut charge. It
// misses where the arrangement cuts nothing, where the result is empty or
// several lumps, and where two of its loops touch.
func holedCutRegion(ctx context.Context, budget *proofbound.WorkBudget, target, tool momentinput.Profile,
	reexpress *Reexpression, restateLines bool, keep func(a, b bool) bool) (momentinput.Profile, [][]sketch.BoundaryEdge, float64, bool, error) {
	miss := func(err error) (momentinput.Profile, [][]sketch.BoundaryEdge, float64, bool, error) {
		return momentinput.Profile{}, nil, 0, false, err
	}
	s, tags, sceneDelta, err := BuildScene(budget, target, tool, reexpress)
	if err != nil || sceneDelta.A != 0 || sceneDelta.B != 0 {
		return miss(err)
	}
	cells, err := CellProfiles(ctx, budget, s)
	if err != nil {
		return miss(err)
	}
	if split, err := HasSplitBoundary(budget, cells); err != nil || !split {
		return miss(err)
	}
	if ok, err := sceneDelta.ChargeCrossings(budget, tags, cells, 0, 0, 0); err != nil || !ok || sceneDelta.HasSharedSpans() {
		return miss(err)
	}
	matter, ok, err := ClassifyRegions(budget, tags, cells)
	if err != nil || !ok {
		return miss(err)
	}
	inTarget, inTool := matter[RegionKey{}], matter[RegionKey{IsB: true}]
	if inTarget == nil || inTool == nil {
		return miss(nil)
	}
	kept, err := Select(budget, cells, inTarget, inTool, keep)
	if err != nil || len(kept) == 0 {
		return miss(err)
	}
	loops, chains, cutDelta, ok, err := MergeLoopsWithChains(budget, kept)
	if err != nil || !ok {
		return miss(err)
	}
	if touch, err := chainsTouch(budget, chains); err != nil || touch {
		return miss(err)
	}
	outer, ok, err := outerLoop(budget, loops, cutDelta)
	if err != nil || !ok {
		return miss(err)
	}
	loops[0], loops[outer] = loops[outer], loops[0]
	chains[0], chains[outer] = chains[outer], chains[0]
	if restateLines && cutDelta != 0 && reexpress.Identity {
		exact, ok, err := restateHoledLines(budget, s, tags, sceneDelta.shared, chains, loops)
		if err != nil {
			return miss(err)
		}
		if ok {
			loops, cutDelta = exact, 0
		}
	}

	return momentinput.Profile{Outer: loops[0], Holes: loops[1:]}, chains, cutDelta, true, nil
}

// restateHoledLines accepts a zero section displacement only when all the loops
// are straight and Sketch authenticates each arranged line junction exactly.
func restateHoledLines(budget *proofbound.WorkBudget, scene *sketch.Sketch, tags map[sketch.Entity]Origin,
	shared CoincidentReading, chains [][]sketch.BoundaryEdge, loops []sectionrecord.LoopRecord,
) ([]sectionrecord.LoopRecord, bool, error) {
	exact := make([]sectionrecord.LoopRecord, len(loops))
	for i, loop := range loops {
		for _, segment := range loop.Segments {
			if _, ok := segment.(sectionrecord.LineSeg); !ok {
				return nil, false, nil
			}
		}
		lines, ok, err := exactLineLoop(budget, scene, tags, shared, chains[i], loop.Segments)
		if err != nil || !ok || len(lines) != len(chains[i]) {
			return nil, false, err
		}
		exact[i] = loop
		exact[i].Segments = lines
	}
	return exact, true, nil
}

// chainsTouch reports whether two merged loops meet at a point the
// arrangement leaves uncut, or walk one entity. The arrangement cuts no
// tangency, so a tool tangent to a second hole arrives here with its loops whole.
func chainsTouch(budget *proofbound.WorkBudget, chains [][]sketch.BoundaryEdge) (bool, error) {
	tags := map[sketch.Entity]Origin{}
	for l, chain := range chains {
		for _, e := range chain {
			if err := budget.Step(); err != nil {
				return false, err
			}
			if have, ok := tags[e.Entity]; ok && have.Region != l {
				return true, nil
			}
			tags[e.Entity] = Origin{Region: l}
		}
	}
	return RegionContact(budget, tags)
}

// outerLoop is the index of the one loop that walks its region
// counter-clockwise. Every loop keeps the material on its left, so the outer
// loop has a positive area and each hole a negative one. The area is read as
// an enclosure of the denoted loop's, whose arcs move by at most twice the cut
// charge. ok=false means an area with no proven sign, or a number of outer
// loops other than one.
func outerLoop(budget *proofbound.WorkBudget, loops []sectionrecord.LoopRecord, cutDelta float64) (int, bool, error) {
	outer := -1
	for l, loop := range loops {
		area, ok, err := LoopAreaEnclosure(budget, loop, proofbound.ProductUpper(2, cutDelta))
		if err != nil || !ok {
			return 0, false, err
		}
		switch {
		case area.Lo.Sign() > 0:
			if outer >= 0 {
				return 0, false, nil
			}
			outer = l
		case area.Hi.Sign() >= 0:
			return 0, false, nil
		}
	}
	return outer, outer >= 0, nil
}

// exactLoopsRecord is ExactOperandsRecord for a section of several loops:
// chains[l] holds the edges of loop l in record order, the outer loop first.
func exactLoopsRecord(chains [][]sketch.BoundaryEdge, merged momentinput.Profile,
	sectionDelta float64) (*prismrecord.CarrierRecord, bool, error) {
	loops := append([]sectionrecord.LoopRecord{merged.Outer}, merged.Holes...)
	if len(chains) != len(loops) {
		return nil, false, nil
	}
	cr := prismrecord.ZeroCarrierRecord(merged)
	cr.SectionDelta = sectionDelta
	for l, loop := range loops {
		segs, chain := loop.Segments, chains[l]
		if len(chain) != len(segs) || len(segs) == 0 {
			return nil, false, nil
		}
		for j := range segs {
			k := (j + 1) % len(segs)
			endCut, endDelta, err := cutEnd(chain[j], segs[j], false)
			if err != nil {
				return nil, false, err
			}
			startCut, startDelta, err := cutEnd(chain[k], segs[k], true)
			if err != nil {
				return nil, false, err
			}
			delta := 0.0
			if endCut {
				delta = endDelta
			}
			if startCut {
				delta = math.Max(delta, startDelta)
			}
			if delta > sectionDelta {
				return nil, false, nil
			}
			cr.Junction[l][j] = delta
		}
	}
	return &cr, true, nil
}

// joinSeams is cr over its profile with each arc that sketch cut at its
// circle's parameter zero stated as one segment, so the wall it sweeps is one
// face. The junction there goes with it. Where the joined range rounds, that
// end moved along its circle, and the junctions at both ends of the arc are
// charged for it.
func joinSeams(cr *prismrecord.CarrierRecord) (*prismrecord.CarrierRecord, error) {
	loops := append([]sectionrecord.LoopRecord{cr.Profile.Outer}, cr.Profile.Holes...)
	junction := make([][]float64, len(loops))
	delta := cr.SectionDelta
	for l, loop := range loops {
		joined, last, shift := sectionrecord.JoinLoopSeams(loop)
		junction[l] = make([]float64, len(last))
		for j, from := range last {
			junction[l][j] = cr.Junction[l][from]
		}
		for j, moved := range shift {
			if moved == 0 {
				continue
			}
			speed, err := CarrierSpeedUpper(joined.Segments[j])
			if err != nil {
				return nil, err
			}
			charge := proofbound.ProductUpper(speed, moved)
			for _, k := range []int{j, (j + len(last) - 1) % len(last)} {
				junction[l][k] = proofbound.AbsSumUpper(junction[l][k], charge)
				delta = max(delta, junction[l][k])
			}
		}
		loops[l] = joined
	}
	out := prismrecord.ZeroCarrierRecord(momentinput.Profile{Outer: loops[0], Holes: loops[1:]})
	out.Junction, out.SectionDelta = junction, delta
	return &out, nil
}
