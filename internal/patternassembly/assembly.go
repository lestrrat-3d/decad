package patternassembly

import (
	"context"
	"errors"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/patternrecord"
	"github.com/lestrrat-3d/decad/internal/pointquery"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// frameOf reads the frame, placement and regions a frame-keeping instance
// shares with its receiver.
func frameOf(payload topo.Payload) (r3.Frame, r3.Transform, []momentinput.Profile, bool) {
	switch p := payload.(type) {
	case prismrecord.Payload:
		return p.Frame, p.Xform, []momentinput.Profile{p.Profile}, true
	case stackedrecord.Payload:
		regions := make([]momentinput.Profile, 0, len(p.Slabs))
		for _, slab := range p.Slabs {
			regions = append(regions, slab.Regions...)
		}
		return p.Frame, p.Xform, regions, true
	default:
		return r3.Frame{}, r3.Transform{}, nil, false
	}
}

// KeepsFrame decides §4.3's frame-keeping arm: a prism or stacked receiver
// whose every segment is a line, arc or circle with no trimmed arc or circle,
// under a co-directional motion. Co-direction is read on the composed world
// normal xform.ApplyDir(frame.N()), as prism-boolean G3 reads it: a linear
// Dir whose exact rational dot product with that normal is zero, or a
// circular Axis bit-identical to ±that normal.
func KeepsFrame(budget *proofbound.WorkBudget, rp patternrecord.Spec, payload topo.Payload) (bool, error) {
	frame, xform, regions, ok := frameOf(payload)
	if !ok {
		return false, nil
	}
	if ok, err := keepableSegments(budget, regions); err != nil || !ok {
		return false, err
	}
	n := xform.ApplyDir(frame.N())
	if rp.Circular {
		return rp.Axis == n || rp.Axis == n.Scale(-1), nil
	}
	return patternrecord.Perpendicular(rp.Dir, n), nil
}

// keepableSegments reports whether every segment of regions is a line, arc or
// circle with no trimmed arc or circle, as §4.3's frame-keeping arm needs.
func keepableSegments(budget *proofbound.WorkBudget, regions []momentinput.Profile) (bool, error) {
	for _, region := range regions {
		for _, loop := range append([]sectionrecord.LoopRecord{region.Outer}, region.Holes...) {
			for _, seg := range loop.Segments {
				switch seg.(type) {
				case sectionrecord.LineSeg, sectionrecord.ArcSeg, sectionrecord.CircleSeg:
				default:
					return false, nil
				}
			}
		}
		trimmed, err := prismcells.ProfileHasTrimmedCircularSource(budget, region.Outer, region.Holes)
		if err != nil {
			return false, err
		}
		if trimmed {
			return false, nil
		}
	}
	return true, nil
}

func moveRegion(budget *proofbound.WorkBudget, region momentinput.Profile,
	mv patternrecord.PointMotion) (momentinput.Profile, float64, float64, error) {
	moved, delta, pointCharge, err := patternrecord.MoveRegion(budget,
		patternrecord.Region{Outer: region.Outer, Holes: region.Holes}, mv)
	if err != nil {
		return momentinput.Profile{}, 0, 0, err
	}
	return momentinput.Profile{Outer: moved.Outer, Holes: moved.Holes}, delta, pointCharge, nil
}

// MovePrismProfile prepares a frame-keeping instance without building its geometry.
func MovePrismProfile(ctx context.Context, rp patternrecord.Spec, p prismrecord.Payload, i int) (prismrecord.Payload, error) {
	budget := proofbound.NewWorkBudget(ctx)
	cavity, err := cavityBound(budget, p)
	if err != nil {
		return prismrecord.Payload{}, err
	}
	miss, axial := rp.Miss(p.Frame, p.Xform, i, patternRegions([]momentinput.Profile{p.Profile}), sweepHeight(p.Z0, p.Z1))
	mv, err := rp.Motion(p.Frame, p.Xform, i)
	if err != nil {
		return prismrecord.Payload{}, err
	}
	moved, delta, pointCharge, err := moveRegion(budget, p.Profile, mv)
	if err != nil {
		return prismrecord.Payload{}, err
	}
	sourceExact := p.SectionDelta == 0 && cavity == 0
	// The moved record is no longer the one the cavity's own bound belongs to.
	p.SectionDelta = patternrecord.WithDelta(p.SectionDelta, cavity)
	delta = patternrecord.WithDelta(delta, miss)
	pointCharge = patternrecord.WithDelta(pointCharge, miss)
	// An unmoved level keeps its denotation. A moved one states its source level
	// and this motion, which proves it equal to another copy's level.
	motion := sharedMotion(rp, p.Frame, p.Xform, i)
	p.Z0Delta, p.Z0Denoted = movedLevel(p.Z0, p.Z0Delta, p.Z0Denoted, axial, motion)
	p.Z1Delta, p.Z1Denoted = movedLevel(p.Z1, p.Z1Delta, p.Z1Denoted, axial, motion)
	p.Profile = moved
	p.Rounded = instanceRounding(rp, p.Rounded, p.Frame, p.Xform, i, i+1)
	p.SectionDelta = patternrecord.WithDelta(p.SectionDelta, delta)
	// The listing and the record name the receiver's loops, not the
	// moved ones (§3.4: every copy clears the record except a producer).
	p.ExactCarriers = nil
	p.Carriers = nil
	if sourceExact && p.SectionDelta != 0 {
		// An undisplaced source's instance denotes the source moved by the
		// exact motion, and every datum moved by at most the motion's charge
		// (agent-docs/prism-boolean-design.md Part K §5.1).
		if cr, raised, ok := instanceRecord(moved, p.SectionDelta, pointCharge); ok {
			p.SectionDelta = raised
			p.Carriers = &cr
		}
	}
	p.Walks = nil
	return p, nil
}

func sharedMotion(rp patternrecord.Spec, frame r3.Frame, xform r3.Transform, i int) prismplacement.SharedMotion {
	m := prismplacement.SharedMotion{Frame: frame, Xform: xform, Circular: rp.Circular, Dir: rp.Dir,
		Center: rp.Center, Axis: rp.Axis, Count: rp.Count, Index: i}
	if rp.StepRat != nil {
		m.Step = rp.StepRat.RatString()
	}
	return m
}

// movedLevel is one level of an instance that the motion takes axial along the
// sweep. A record another motion left never survives this one, even at zero
// axial: the section it was stated for has moved.
func movedLevel(held, delta float64, d prismplacement.LevelDenotation, axial float64,
	motion prismplacement.SharedMotion) (float64, prismplacement.LevelDenotation) {
	if axial == 0 {
		return delta, d.Unshared()
	}
	wider := patternrecord.WithDelta(delta, axial)
	if source := prismplacement.DenotedLevel(held, delta, d); source != nil {
		return wider, prismplacement.DenoteMoved(source, held, wider, motion)
	}
	return wider, d.Unshared()
}

// FrameKeepingInstance builds instance i on the receiver's frame and
// placement, moving its record in the plane and charging the motion's
// displacement. fallback asks root to use its Copy arm for a union-built
// multi-slab stack or a prism group whose motion has a charge.
func FrameKeepingInstance(ctx context.Context, env topo.Env, rp patternrecord.Spec,
	payload topo.Payload, i int) (*topo.Body, bool, error) {
	switch p := payload.(type) {
	case prismrecord.Payload:
		p, err := MovePrismProfile(ctx, rp, p, i)
		if err != nil {
			return nil, false, err
		}
		if p.Carriers != nil {
			body, err := prismrecord.BuildWithRecord(ctx, env, p, *p.Carriers)
			return body, false, err
		}
		body, err := prismrecord.Build(ctx, env, p, freeform.NewFreeformWork())
		return body, false, err
	case stackedrecord.Payload:
		budget := proofbound.NewWorkBudget(ctx)
		mv, err := rp.Motion(p.Frame, p.Xform, i)
		if err != nil {
			return nil, false, err
		}
		slabs := make([]stackedrecord.Slab, len(p.Slabs))
		delta := 0.0
		miss, axial := stackedMiss(rp, p, i)
		for k, slab := range p.Slabs {
			slabs[k] = slab
			slabs[k].Z0Delta = patternrecord.WithDelta(slab.Z0Delta, axial)
			slabs[k].Z1Delta = patternrecord.WithDelta(slab.Z1Delta, axial)
			slabs[k].Z0Denoted, slabs[k].Z1Denoted = slab.Z0Denoted.Unshared(), slab.Z1Denoted.Unshared()
			slabs[k].Regions = make([]momentinput.Profile, len(slab.Regions))
			for r, region := range slab.Regions {
				moved, charge, _, err := moveRegion(budget, region, mv)
				if err != nil {
					return nil, false, err
				}
				slabs[k].Regions[r] = moved
				delta = math.Max(delta, patternrecord.WithDelta(charge, miss))
			}
		}
		if delta != 0 {
			runs := p.OuterRuns()
			if len(runs) != 1 {
				// A union-built stack's narrower outer sits inside the wider
				// one by construction, which no audit re-proves. A motion that
				// rounds could move the two outers apart by its own rounding,
				// so only an exact motion keeps the frame; the rest copy.
				// A prism group copies here too, a repeat-shelled tube among
				// them: Build would read that tube's displacement from
				// RepeatInsetLocal and lose this motion's charge.
				return nil, true, nil
			}
		}
		interfaces, err := stackedrecord.Derive(ctx, slabs, p.Interfaces)
		if err != nil {
			return nil, false, err
		}
		p.Slabs, p.Interfaces = slabs, interfaces
		p.Rounded = instanceRounding(rp, p.Rounded, p.Frame, p.Xform, i, i+1)
		p.SectionDelta = patternrecord.WithDelta(p.SectionDelta, delta)
		body, err := stackedrecord.Build(ctx, env, p, stackedrecord.OwnPlan{})
		return body, false, err
	default:
		return nil, false, fmt.Errorf(`%w: a %T receiver has no frame-keeping pattern instance`,
			decaderr.ErrUnsupported, payload)
	}
}

// proveApart first takes prismcells.DiscsApart, which answers separated whole
// circles without a scene and with a zero walk charge. Otherwise it asks
// prismcells.ProveGroupApart for one scene of every outer when
// that scene fits the arranger cap, and otherwise proves the instances apart
// pair by pair (prismcells.ProveGroupApartPairwise). A group within the cap
// takes the same single scene it always did. inflate is the instances' charged
// displacement, which the pairwise boxes absorb.
func proveApart(ctx context.Context, budget *proofbound.WorkBudget,
	regions []momentinput.Profile, inflate float64) (bool, float64, error) {
	discs, err := prismcells.DiscsApart(budget, regions, inflate)
	if err != nil || discs {
		return discs, 0, err
	}
	outers := make([]momentinput.Profile, len(regions))
	for i, region := range regions {
		outers[i] = momentinput.Profile{Outer: region.Outer}
	}
	_, within, err := prismcells.RegionsWithinWorkCap(budget, outers...)
	if err != nil {
		return false, 0, err
	}
	if within {
		apart, delta, err := prismcells.ProveGroupApart(ctx, budget, regions)
		if !prismcells.IsWorkLimit(err) {
			return apart, delta, err
		}
		// The scene's own count is over the cap: take the pairwise proof.
	}
	return prismcells.ProveGroupApartPairwise(ctx, budget, regions, inflate)
}

// Group applies §6.1's rules 1 and 2 on the frame-keeping arm. For a prism
// or a prism group it moves every region into every instance (§6.2) and asks
// prismcells.ProveGroupApart whether sketch proves the outers pairwise
// disjoint and touching nowhere, not even at one tangent point or one
// vertex; proven, the group is the one-slab stacked prism
// over all of them (ok), and not proven is a silent miss to rule 3. A
// multi-slab stack proven disjoint the same way, over its one outer loop, is
// rule 2's ErrUnsupported. A union-built stack, whose outer changes between
// slabs, is not tried.
//
// The group's section displacement is the receiver's own plus the largest
// instance δ_pattern, and at least the disjointness scene's walk charge, as a
// group Union's is (prismboolean.TryGroupUnion).
func Group(ctx context.Context, rp patternrecord.Spec, payload topo.Payload) (stackedrecord.Payload, bool, error) {
	group, ok, err := buildGroup(ctx, rp, payload)
	if err != nil || !ok || group.SectionDelta == 0 {
		return group, ok, err
	}
	if ok, err = groupClear(proofbound.NewWorkBudget(ctx), group); err != nil || !ok {
		return stackedrecord.Payload{}, false, err
	}
	return group, true, nil
}

// groupClear proves that the outlines a group denotes are apart. The scene reads
// the held outlines, so every gap must also exceed what twice the group's
// section displacement can close. A proof that is unsupported is a miss.
func groupClear(budget *proofbound.WorkBudget, group stackedrecord.Payload) (bool, error) {
	outers := make([]sectionrecord.LoopRecord, len(group.Slabs[0].Regions))
	for i, region := range group.Slabs[0].Regions {
		outers[i] = region.Outer
	}
	ok, err := pointquery.OutlinesClear(budget, outers, group.SectionDelta)
	if errors.Is(err, decaderr.ErrUnsupported) {
		return false, nil
	}
	return ok, err
}

// buildGroup is Group before the gap proof.
func buildGroup(ctx context.Context, rp patternrecord.Spec, payload topo.Payload) (stackedrecord.Payload, bool, error) {
	budget := proofbound.NewWorkBudget(ctx)
	frame, xform, _, _ := frameOf(payload)
	var regions []momentinput.Profile
	var slab stackedrecord.Slab
	var sectionDelta float64
	var rounded *prismrecord.Rounding
	multiSlab := false
	switch p := payload.(type) {
	case prismrecord.Payload:
		cavity, err := cavityBound(budget, p)
		if err != nil {
			return stackedrecord.Payload{}, false, err
		}
		regions = []momentinput.Profile{p.Profile}
		slab = stackedrecord.Slab{Z0: p.Z0, Z1: p.Z1, Z0Delta: p.Z0Delta, Z1Delta: p.Z1Delta,
			Z0Denoted: p.Z0Denoted, Z1Denoted: p.Z1Denoted}
		sectionDelta, rounded = patternrecord.WithDelta(p.SectionDelta, cavity), p.Rounded
	case stackedrecord.Payload:
		if p.IsGroup() {
			regions = p.Slabs[0].Regions
			slab = p.Slabs[0]
			sectionDelta, rounded = p.SectionDelta, p.Rounded
			break
		}
		runs := p.OuterRuns()
		if len(runs) != 1 {
			return stackedrecord.Payload{}, false, nil
		}
		regions = []momentinput.Profile{{Outer: p.Slabs[0].Regions[0].Outer}}
		multiSlab = true
	default:
		return stackedrecord.Payload{}, false, nil
	}
	all := append([]momentinput.Profile(nil), regions...)
	delta, worst := 0.0, 0.0
	for i := 1; i < rp.Count; i++ {
		miss, axial := rp.Miss(frame, xform, i, patternRegions(regions), sweepHeight(slab.Z0, slab.Z1))
		worst = math.Max(worst, axial)
		mv, err := rp.Motion(frame, xform, i)
		if err != nil {
			return stackedrecord.Payload{}, false, err
		}
		for _, region := range regions {
			moved, charge, _, err := moveRegion(budget, region, mv)
			if err != nil {
				return stackedrecord.Payload{}, false, err
			}
			all = append(all, moved)
			delta = math.Max(delta, patternrecord.WithDelta(charge, miss))
		}
	}
	disjoint, walk, err := proveApart(ctx, budget, all, math.Max(delta, sectionDelta))
	if err != nil || !disjoint {
		return stackedrecord.Payload{}, false, err
	}
	if multiSlab {
		return stackedrecord.Payload{}, false, fmt.Errorf(`%w: the pattern's instances are disjoint stacked prisms, and no payload holds several lumps of a multi-slab stack; use PatternCopies to keep them as separate bodies`, decaderr.ErrUnsupported)
	}
	slab.Regions = all
	slab.Z0Denoted, slab.Z1Denoted = slab.Z0Denoted.Unshared(), slab.Z1Denoted.Unshared()
	slab.Z0Delta = patternrecord.WithDelta(slab.Z0Delta, worst)
	slab.Z1Delta = patternrecord.WithDelta(slab.Z1Delta, worst)
	return stackedrecord.Payload{
		Slabs: []stackedrecord.Slab{slab},
		Frame: frame, Xform: xform,
		SectionDelta: math.Max(patternrecord.WithDelta(sectionDelta, delta), walk),
		Rounded:      instanceRounding(rp, rounded, frame, xform, 0, rp.Count),
	}, true, nil
}

// ParallelGroup is Group for a circular pattern that misses KeepsFrame only
// because Axis is not bit-identical to the rounded normal, though the in-plane
// turn is exactly the world turn (patternrecord.Spec.TurnsExactly). It answers
// for a prism or a prism group alone. Group proves the held outlines apart, so
// this also asks that the outlines they denote are: every gap must exceed what
// the source's section displacement and the turn's rounding can close. A miss,
// or a proof that is unsupported here, leaves the pattern to placed copies, so
// no other result changes.
func ParallelGroup(ctx context.Context, rp patternrecord.Spec, payload topo.Payload) (stackedrecord.Payload, bool, error) {
	switch p := payload.(type) {
	case prismrecord.Payload:
		// A group is a solid, and its record holds neither a shelled cavity's
		// own bound nor the mark of walls without a proven direction.
		if p.SurfaceResult || prismrecord.HasInset(p) || p.InsetBlend {
			return stackedrecord.Payload{}, false, nil
		}
	case stackedrecord.Payload:
		if !p.IsGroup() || p.RepeatInsetLocal != 0 {
			return stackedrecord.Payload{}, false, nil
		}
	}
	frame, xform, regions, ok := frameOf(payload)
	if !ok || !rp.TurnsExactly(frame, xform) {
		return stackedrecord.Payload{}, false, nil
	}
	budget := proofbound.NewWorkBudget(ctx)
	if ok, err := keepableSegments(budget, regions); err != nil || !ok {
		return stackedrecord.Payload{}, false, err
	}
	group, ok, err := buildGroup(ctx, rp, payload)
	if err == nil && ok {
		ok, err = groupClear(budget, group)
	}
	if err != nil || !ok {
		if errors.Is(err, decaderr.ErrUnsupported) {
			err = nil
		}
		return stackedrecord.Payload{}, false, err
	}
	return group, true, nil
}

// cavityBound is how far a shelled tube's held cavity lies from the exact inset,
// beyond its section displacement. A record that is moved or grouped loses the
// witness that states it, so the caller adds it to the displacement.
func cavityBound(budget *proofbound.WorkBudget, p prismrecord.Payload) (float64, error) {
	inset, err := p.InsetSection(budget)
	if err != nil || inset == nil {
		return 0, err
	}
	return inset.LocalBound(), nil
}

func patternRegions(regions []momentinput.Profile) []patternrecord.Region {
	out := make([]patternrecord.Region, len(regions))
	for i, r := range regions {
		out[i] = patternrecord.Region{Outer: r.Outer, Holes: r.Holes}
	}
	return out
}

func sweepHeight(z0, z1 float64) float64 { return math.Max(math.Abs(z0), math.Abs(z1)) }

func stackedMiss(rp patternrecord.Spec, p stackedrecord.Payload, i int) (float64, float64) {
	var regions []momentinput.Profile
	height := 0.0
	for _, slab := range p.Slabs {
		regions = append(regions, slab.Regions...)
		height = math.Max(height, sweepHeight(slab.Z0, slab.Z1))
	}
	return rp.Miss(p.Frame, p.Xform, i, patternRegions(regions), height)
}

// instanceRounding is the blend rounding of a section that holds instances first to end-1 of the curves rounded names.
func instanceRounding(rp patternrecord.Spec, rounded *prismrecord.Rounding, frame r3.Frame, xform r3.Transform, first, end int) *prismrecord.Rounding {
	if rounded == nil {
		return nil
	}
	sources := make([]prismrecord.RoundingSource, 0, end-first)
	for i := first; i < end; i++ {
		placed := xform
		if i != 0 {
			// A motion that does not come out leaves the zero transform, which JoinRounding charges to every curve.
			placed = r3.Transform{}
			if motion, err := rp.WorldMotion(i); err == nil {
				placed, _ = xform.Then(motion)
			}
		}
		sources = append(sources, prismrecord.RoundingSource{Rounded: rounded, Frame: frame, Xform: placed})
	}
	return prismrecord.JoinRounding(frame, xform, sources)
}
