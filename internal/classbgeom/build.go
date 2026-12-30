package classbgeom

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// buildClassB assembles op's result (§4) over the reach, in g. Each slab face
// becomes a planar face in g carrying Y's section as a new hole, its region
// the perpendicular-face scene's answer (§5): prism-boolean's clean-nesting
// match of the face's region against Y's section. A scene that does not
// return that match leaves the pair outside the reach and misses silently
// (prism-boolean §3.4); every refusal after it is an error.
//
// Along g's normal, Y spans [a, b] and the slab faces sit at s (rooted) or
// s0 < s1 (through). X's material over Y's section is [s0, s1], or the side of
// s its face's outward normal points away from. Two faces whose outward
// normals point at each other instead bound a gap of X that a flush tool
// bridges, its caps at s0 and s1 (FlushReach). Then:
//
//   - Cut keeps X's other faces, the slab faces, and Y's walls reversed over
//     the inside interval; rooted, the inside end is the hole's floor, Y's
//     section facing back up the hole.
//   - Union keeps X's other faces, the slab faces, and Y's walls with Y's caps
//     over the parts of [a, b] outside X; a bridging tool keeps its walls
//     over [s0, s1] and no cap.
//   - Intersect is Y's section swept over the inside interval: a prism.
func buildClassB(ctx context.Context, op meshbool.OperationKind, cp Pair, reach []Slab) (topo.Payload, bool, error) {
	budget := proofbound.NewWorkBudget(ctx)
	slabs := make([]SlabFace, len(reach))
	for i, s := range reach {
		f := cp.x.Faces[s.Face]
		face, err := RestateSlabFace(budget, SlabFaceInput{
			Region: f.Region, Wall: f.Wall, Z0: f.Z0, Z1: f.Z1,
			Z0Delta: f.Z0Delta, Z1Delta: f.Z1Delta, Delta: f.Delta,
			Sweep: f.Sweep, Normal: f.Frame.N(),
		}, cp.embeds[s.Face], cp.axis, cp.sign, s)
		if err != nil {
			return nil, false, err
		}
		if cp.margin > 0 {
			// The arrangement below nests the section in the recorded region;
			// the denoted one lies within f.Delta of it.
			apart, err := regionApart(budget, face.Region, cp.y.Profile.Outer, f.Delta)
			if err != nil || f.Region == nil || !apart {
				return nil, false, err
			}
		}
		region, matched, err := classBPerpendicularRegion(ctx, cp, face.Region)
		if err != nil || !matched {
			return nil, false, err
		}
		face.Region = region
		slabs[i] = face
	}
	if len(slabs) == 2 && slabs[1].Level < slabs[0].Level {
		slabs[0], slabs[1] = slabs[1], slabs[0]
	}
	// Two faces whose outward normals point at each other bound a gap of X:
	// a flush tool bridging it (FlushReach's FlushOutside), which only a
	// Union reaches.
	bridge := len(slabs) == 2 && slabs[0].Outward
	if bridge && op != meshbool.OpUnion {
		return nil, false, fmt.Errorf(`%w: class B builds a tool bridging the gap between two faces by Union alone, not %s`, decaderr.ErrUnsupported, op)
	}
	// The interval of [a, b] inside X, each end with its displacement.
	type end struct {
		level, delta float64
		denoted      prismplacement.LevelDenotation
	}
	a, b := end{cp.y.Z0, cp.y.Z0Delta, cp.y.Z0Denoted}, end{cp.y.Z1, cp.y.Z1Delta, cp.y.Z1Denoted}
	at := func(s SlabFace) end { return end{s.Level, s.LevelDelta, s.Denoted} }
	var inside [2]end
	var outside [][2]end
	switch {
	case bridge:
		// The tool's caps lie in the two faces: the whole tool is outside X.
		outside = [][2]end{{at(slabs[0]), at(slabs[1])}}
	case len(slabs) == 2:
		inside = [2]end{at(slabs[0]), at(slabs[1])}
		outside = [][2]end{{a, inside[0]}, {inside[1], b}}
	case slabs[0].Outward:
		// Outward +N: the material lies below the face.
		inside = [2]end{a, at(slabs[0])}
		outside = [][2]end{{inside[1], b}}
	default:
		inside = [2]end{at(slabs[0]), b}
		outside = [][2]end{{a, inside[0]}}
	}
	if op == meshbool.OpIntersect {
		return prismrecord.Payload{Profile: cp.y.Profile, Frame: cp.g, Xform: cp.x.Xform,
			Z0: inside[0].level, Z1: inside[1].level, Z0Delta: inside[0].delta, Z1Delta: inside[1].delta,
			Z0Denoted: inside[0].denoted, Z1Denoted: inside[1].denoted}, true, nil
	}
	// Point of no return (prism-boolean §3.4).
	out := breprecord.Payload{Xform: cp.x.Xform, LoopBands: cp.x.LoopBands}
	var err error
	if out.Faces, err = cp.holedFaces(ctx, budget, slabs); err != nil {
		return nil, false, err
	}
	walls := func(loop sectionrecord.LoopRecord, lo, hi end) {
		for _, seg := range loop.Segments {
			out.Faces = append(out.Faces, breprecord.Face{Frame: cp.g, Wall: seg,
				Z0: lo.level, Z1: hi.level, Z0Delta: lo.delta, Z1Delta: hi.delta})
		}
	}
	section := cp.y.Profile
	addCap := func(at end, outward bool) {
		region := section
		out.Faces = append(out.Faces, breprecord.Face{Frame: cp.g, Region: &region, Outward: outward,
			Z0: at.level, Z1: at.level, Z0Delta: at.delta, Z1Delta: at.delta, Denoted: at.denoted})
	}
	switch op {
	case meshbool.OpCut:
		hole, err := offset2d.ReverseLoopRecordContext(ctx, section.Outer)
		if err != nil {
			return nil, false, err
		}
		walls(hole, inside[0], inside[1])
		if len(slabs) == 1 {
			// The floor faces back up the hole: outward toward the open end.
			if slabs[0].Outward {
				addCap(inside[0], true)
			} else {
				addCap(inside[1], false)
			}
		}
	case meshbool.OpUnion:
		for _, part := range outside {
			walls(section.Outer, part[0], part[1])
		}
		if bridge {
			// Both caps lie in X's faces, which take the section as holes.
			break
		}
		if len(slabs) == 2 || !slabs[0].Outward {
			addCap(a, false)
		}
		if len(slabs) == 2 || slabs[0].Outward {
			addCap(b, true)
		}
	default:
		return nil, false, fmt.Errorf(`%w: class B has no %s`, decaderr.ErrUnsupported, op)
	}
	out.AssignRoles()
	return out, true, nil
}

// leavesOuter reports that a point of loop lies outside the box that holds outer,
// both in one plane, so loop does not lie inside outer. The points tested are a
// line's ends and a whole circle's extremes. False proves nothing.
func leavesOuter(loop, outer sectionrecord.LoopRecord) bool {
	if len(outer.Segments) == 0 {
		return false
	}
	var hull Box2
	for i, seg := range outer.Segments {
		b, err := SegmentBox(seg)
		if err != nil {
			return false
		}
		if i > 0 {
			b = Union(hull, b)
		}
		hull = b
	}
	for _, seg := range loop.Segments {
		var b Box2
		switch s := seg.(type) {
		case sectionrecord.LineSeg:
			var err error
			if b, err = SegmentBox(s); err != nil {
				return false
			}
		case sectionrecord.CircleSeg:
			u, v, r := proofarith.FloatRat(s.Center.U), proofarith.FloatRat(s.Center.V), proofarith.FloatRat(s.Radius.Base())
			if u == nil || v == nil || r == nil {
				return false
			}
			b.Lo = [2]*big.Rat{new(big.Rat).Sub(u, r), new(big.Rat).Sub(v, r)}
			b.Hi = [2]*big.Rat{u.Add(u, r), v.Add(v, r)}
		default:
			continue
		}
		for k := range 2 {
			if b.Lo[k].Cmp(hull.Lo[k]) < 0 || b.Hi[k].Cmp(hull.Hi[k]) > 0 {
				return true
			}
		}
	}
	return false
}

// regionApart reports whether section is certified clear of every loop of
// region when each of those lies within delta of its record
// (agent-docs/prism-boolean-design.md Part K §8.3, T1 and T2).
func regionApart(budget *proofbound.WorkBudget, region momentinput.Profile, section sectionrecord.LoopRecord, delta float64) (bool, error) {
	loops := append(append([]sectionrecord.LoopRecord{region.Outer}, region.Holes...), section)
	deltas := make([]float64, len(loops))
	for i := range deltas[:len(deltas)-1] {
		deltas[i] = delta
	}
	floor, err := prismcells.ContactFloorOf(budget, loops)
	if err != nil || !(proofbound.ProductUpper(4, delta) < floor) {
		return false, err
	}
	apart, _, err := prismcells.CertifiedGapsLoops(budget, loops, deltas, make([]float64, len(loops)))
	return apart, err
}

// classBPerpendicularRegion is the perpendicular-face scene (§5) of one slab
// face: its region and Y's section, both in g, resolved by prism-boolean's
// clean-nesting Cut match and authenticated through RecordProfile. Over the
// arrangement cap, or in a body with bands, holes apart from the section stay
// out of the scene. matched
// is false when the scene returned no such match.
func classBPerpendicularRegion(ctx context.Context, cp Pair, region momentinput.Profile) (momentinput.Profile, bool, error) {
	budget := proofbound.NewWorkBudget(ctx)
	target := prismrecord.Payload{Profile: region, Frame: cp.g, Xform: cp.x.Xform, Z0: 0, Z1: 1}
	tool := prismrecord.Payload{Profile: cp.y.Profile, Frame: cp.g, Xform: cp.x.Xform, Z0: 0, Z1: 1}
	reexpress, err := prismcells.NewReexpression(target.PlacementOperand(), tool.PlacementOperand())
	if err != nil {
		return momentinput.Profile{}, false, err
	}
	// Without bands the face takes its holes from this record, so a scene the
	// cap admits keeps them all, in their order.
	near, far := target, []sectionrecord.LoopRecord(nil)
	segments, within, err := prismcells.RegionsWithinWorkCap(budget, target.Profile, tool.Profile)
	if err == nil && (!within || len(cp.x.LoopBands) != 0) {
		near, far, segments, within, err = prismcells.NearCutTarget(budget, target, tool, reexpress)
	}
	if err != nil {
		return momentinput.Profile{}, false, err
	}
	if !within {
		return momentinput.Profile{}, false, prismcells.WithWorkLimit(fmt.Errorf(`%w: the class-B face scene charges at least %d arranger segments against this evaluator's cap of %d`,
			decaderr.ErrUnsupported, segments, prismcells.MaxArrangementSegments), segments)
	}
	if len(cp.x.LoopBands) != 0 && leavesOuter(tool.Profile.Outer, region.Outer) {
		return momentinput.Profile{}, false, nil // the scene has no nested match, and the arrangement would only say so
	}
	s, match, sceneDelta, resolved, err := prismcells.ResolveCut(ctx, budget, near.Profile, tool.Profile, reexpress)
	if err != nil || !resolved || sceneDelta.A != 0 || sceneDelta.B != 0 {
		return momentinput.Profile{}, false, err
	}
	profile, err := prismcells.RecordProfileContext(ctx, s, match)
	if err != nil {
		return momentinput.Profile{}, false, err
	}
	return prismcells.WithFarHoles(profile, far), true, nil
}
