package prismcells

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// farHoleGap is the clearance, relative to the larger coordinate magnitude of
// the pair, that a hole's box must keep from the tool's box to leave a Cut
// scene. It is far above box rounding and the arranger's touch tolerance. A
// hole inside it only stays in the scene.
const farHoleGap = 1e-6

// planeBox is an axis-aligned box in a section plane.
type planeBox struct{ u0, v0, u1, v1 float64 }

func emptyBox() planeBox {
	return planeBox{math.Inf(1), math.Inf(1), math.Inf(-1), math.Inf(-1)}
}

func (b *planeBox) add(u, v, r float64) {
	b.u0, b.v0 = min(b.u0, u-r), min(b.v0, v-r)
	b.u1, b.v1 = max(b.u1, u+r), max(b.v1, v+r)
}

func (b planeBox) reach() float64 {
	return max(math.Abs(b.u0), math.Abs(b.v0), math.Abs(b.u1), math.Abs(b.v1))
}

// loopBox encloses every whole carrier of loop, so it encloses the recorded
// ranges too. ok=false means a segment kind it cannot enclose.
func loopBox(budget *proofbound.WorkBudget, loop momentinput.LoopRecord) (planeBox, bool, error) {
	box := emptyBox()
	for _, segment := range loop.Segments {
		if err := budget.Step(); err != nil {
			return box, false, err
		}
		switch s := segment.(type) {
		case momentinput.LineSeg:
			box.add(s.Start.U, s.Start.V, 0)
			box.add(s.End.U, s.End.V, 0)
		case momentinput.CircleSeg:
			box.add(s.Center.U, s.Center.V, math.Abs(s.Radius.Base()))
		case momentinput.ArcSeg:
			r := max(math.Hypot(s.Start.U-s.Center.U, s.Start.V-s.Center.V),
				math.Hypot(s.End.U-s.Center.U, s.End.V-s.Center.V))
			box.add(s.Center.U, s.Center.V, r)
		default:
			return box, false, nil
		}
	}
	return box, len(loop.Segments) != 0, nil
}

// NearCutTarget returns the target a Cut scene arranges. The holes strictly
// apart from the tool leave the scene and come back as far, for the caller to
// put back into its result, when the pair is over the arrangement cap or the
// tool is also apart from the outline. Every other pair keeps every hole. ok=false means the scene stays over the cap; segments
// is then the whole pair's charge.
func NearCutTarget(budget *proofbound.WorkBudget, target, tool prismrecord.Payload,
	reexpress *Reexpression) (near prismrecord.Payload, far []momentinput.LoopRecord, segments int, ok bool, err error) {
	segments, ok, err = RegionsWithinWorkCap(budget, target.Profile, tool.Profile)
	if err != nil || ok && len(target.Profile.Holes) == 0 {
		return target, nil, segments, ok, err
	}
	near, far, err = splitFarCutHoles(budget, target, tool, reexpress)
	if err != nil || len(far) == 0 {
		return target, nil, segments, ok, err
	}
	if !ok {
		_, ok, err = RegionsWithinWorkCap(budget, near.Profile, tool.Profile)
		return near, far, segments, ok, err
	}
	// Within the cap the far holes leave the scene only for a tool that keeps clear of the outline too. Such a tool
	// trims no loop, so the result is the one the whole scene gives, and its scene does not grow with the holes.
	local, _, err := loopBox(budget, tool.Profile.Outer)
	if err != nil {
		return target, nil, segments, true, err
	}
	box, displaced := targetBox(local, target, tool, reexpress)
	reaches, err := reachesLoops(budget, box, displaced, momentinput.Profile{Outer: target.Profile.Outer})
	if err != nil || reaches {
		return target, nil, segments, true, err
	}
	return near, far, segments, true, nil
}

// OrderApartTools reports the order in which a multi-tool Cut may apply its
// tools to target one after another, as indices into tools. ok=false means the
// caller unites the tools and cuts once.
//
// The order is available when the tools' outer boxes are strictly apart on
// one plane, so no two tools touch or overlap and no union has to join them,
// and at most one tool can reach a loop of target. That tool goes last:
// cutting it trims the loop it crosses, and no later Cut admits a trimmed
// circular carrier. A target that already holds one has no such order.
//
// Two sets keep the united tools, which cut target exactly where a tool alone
// would not. A tool that reaches a loop of a displaced target needs that target
// without holes, so it needs a scene over the cap, where NearCutTarget leaves
// the holes cut before it out. A tool that meets no material has no exact cut of its own, so it is
// cut in turn only where the tools together are over the cap.
func OrderApartTools(budget *proofbound.WorkBudget, target prismrecord.Payload,
	tools []prismrecord.Payload) (order []int, ok bool, err error) {
	trimmed, err := ProfileHasTrimmedCircularSource(budget, target.Profile.Outer, target.Profile.Holes)
	if err != nil || trimmed {
		return nil, false, err
	}
	normal := target.Xform.ApplyDir(target.Frame.N())
	for _, tool := range tools {
		if tool.Frame != tools[0].Frame || tool.Xform != tools[0].Xform || tool.Xform.ApplyDir(tool.Frame.N()) != normal {
			return nil, false, nil
		}
	}
	reexpress, err := NewReexpression(target.PlacementOperand(), tools[0].PlacementOperand())
	if err != nil {
		return nil, false, err
	}
	boxes := make([]planeBox, len(tools))
	var last []int
	idle := false
	for i, tool := range tools {
		box, ok, err := loopBox(budget, tool.Profile.Outer)
		if err != nil || !ok {
			return nil, false, err
		}
		for _, other := range boxes[:i] {
			if err := budget.Step(); err != nil {
				return nil, false, err
			}
			if !boxesApart(box, other, 0) {
				return nil, false, nil
			}
		}
		boxes[i] = box
		mapped, displaced := targetBox(box, target, tool, reexpress)
		reaches, err := reachesLoops(budget, mapped, displaced, target.Profile)
		if err != nil {
			return nil, false, err
		}
		if reaches {
			last = append(last, i)
			continue
		}
		if !idle {
			inside, err := insideMaterial(budget, mapped, target.Profile)
			if err != nil {
				return nil, false, err
			}
			idle = !inside
		}
		order = append(order, i)
	}
	if len(last) > 1 {
		return nil, false, nil
	}
	if idle || len(last) == 1 {
		var scene []momentinput.Profile
		if !idle {
			scene = append(scene, target.Profile)
		}
		for _, tool := range tools {
			scene = append(scene, tool.Profile)
		}
		if _, within, err := RegionsWithinWorkCap(budget, scene...); err != nil || within {
			return nil, false, err
		}
	}
	return append(order, last...), true, nil
}

// ToolsApart reports whether tools lie on one plane with outer boxes strictly
// apart, so that no two of them touch or overlap.
func ToolsApart(budget *proofbound.WorkBudget, tools []prismrecord.Payload) (bool, error) {
	boxes := make([]planeBox, len(tools))
	for i, tool := range tools {
		if tool.Frame != tools[0].Frame || tool.Xform != tools[0].Xform {
			return false, nil
		}
		box, ok, err := loopBox(budget, tool.Profile.Outer)
		if err != nil || !ok {
			return false, err
		}
		for _, other := range boxes[:i] {
			if err := budget.Step(); err != nil {
				return false, err
			}
			if !boxesApart(box, other, 0) {
				return false, nil
			}
		}
		boxes[i] = box
	}
	return true, nil
}

// targetBox is the tool-plane box local read in target's plane, with the
// displacement the two sections and that mapping carry.
func targetBox(local planeBox, target, tool prismrecord.Payload, reexpress *Reexpression) (planeBox, float64) {
	box, rounding := emptyBox(), 0.0
	for _, corner := range [4]momentinput.Point2{
		{U: local.u0, V: local.v0}, {U: local.u1, V: local.v0},
		{U: local.u1, V: local.v1}, {U: local.u0, V: local.v1},
	} {
		p := reexpress.place(&rounding, corner)
		box.add(p.U, p.V, 0)
	}
	return box, proofbound.AbsSumUpper(target.SectionDelta, tool.SectionDelta, rounding)
}

// reachesLoops reports whether some carrier of profile may meet box. false is
// certain to the clearance boxesApart asks; true may be a near miss.
func reachesLoops(budget *proofbound.WorkBudget, box planeBox, displaced float64, profile momentinput.Profile) (bool, error) {
	for _, loop := range append([]momentinput.LoopRecord{profile.Outer}, profile.Holes...) {
		for _, segment := range loop.Segments {
			if err := budget.Step(); err != nil {
				return false, err
			}
			own, ok, err := loopBox(budget, momentinput.LoopRecord{Segments: []momentinput.CurveSegment{segment}})
			if err != nil || !ok {
				return true, err
			}
			if boxesApart(own, box, displaced) {
				continue
			}
			gap := proofbound.AbsSumUpper(displaced, farHoleGap*max(1, own.reach(), box.reach()))
			switch s := segment.(type) {
			case momentinput.LineSeg:
				if !boxBesideLine(box, s.Start, s.End, gap) {
					return true, nil
				}
			case momentinput.CircleSeg, momentinput.ArcSeg:
				// own is the square around the whole circle.
				u, v, r := (own.u0+own.u1)/2, (own.v0+own.v1)/2, (own.u1-own.u0)/2
				near := math.Hypot(max(box.u0-u, 0, u-box.u1), max(box.v0-v, 0, v-box.v1))
				far := math.Hypot(max(u-box.u0, box.u1-u), max(v-box.v0, box.v1-v))
				if near <= r+gap && far >= r-gap {
					return true, nil
				}
			default:
				return true, nil
			}
		}
	}
	return false, nil
}

// insideMaterial reports whether box, which reaches no loop of profile, lies in
// its material: a ray from the box's middle crosses the loops an odd number of
// times. It only picks between two sound routes, so a float reading serves, and
// one that cannot be decided answers false.
func insideMaterial(budget *proofbound.WorkBudget, box planeBox, profile momentinput.Profile) (bool, error) {
	u, v := (box.u0+box.u1)/2, (box.v0+box.v1)/2
	tol := farHoleGap * max(1, box.reach())
	var walls []survey2d.SurveyElem
	for _, loop := range append([]momentinput.LoopRecord{profile.Outer}, profile.Holes...) {
		for _, segment := range loop.Segments {
			if err := budget.Step(); err != nil {
				return false, err
			}
			walk, err := boundarywalk.WalkOf(segment, nil)
			if err != nil {
				return false, nil //nolint:nilerr // A wall that cannot be read leaves the tools united.
			}
			wall, ok := survey2d.WalkElem(walk)
			if !ok {
				return false, nil
			}
			walls = append(walls, wall)
		}
	}
	for _, angle := range [...]float64{0.5, 2.9, 5.3, 1.4} {
		crossings, decided := 0, true
		for _, wall := range walls {
			if err := budget.Step(); err != nil {
				return false, err
			}
			n, ok := survey2d.RayCrossings(wall, u, v, math.Cos(angle), math.Sin(angle), tol)
			if decided = ok; !ok {
				break
			}
			crossings += n
		}
		if decided {
			return crossings%2 == 1, nil
		}
	}
	return false, nil
}

// boxBesideLine reports whether all of box lies on one side of the line
// through a and b, more than gap from it.
func boxBesideLine(box planeBox, a, b momentinput.Point2, gap float64) bool {
	du, dv := b.U-a.U, b.V-a.V
	length := math.Hypot(du, dv)
	if !(length > 0) {
		return false
	}
	low, high := math.Inf(1), math.Inf(-1)
	for _, u := range [2]float64{box.u0, box.u1} {
		for _, v := range [2]float64{box.v0, box.v1} {
			side := (du*(v-a.V) - dv*(u-a.U)) / length
			low, high = min(low, side), max(high, side)
		}
	}
	return low > gap || high < -gap
}

// boxesApart reports a clearance between a and b of more than displaced plus
// farHoleGap of their size.
func boxesApart(a, b planeBox, displaced float64) bool {
	gap := proofbound.AbsSumUpper(displaced, farHoleGap*max(1, a.reach(), b.reach()))
	return a.u1+gap < b.u0 || b.u1+gap < a.u0 || a.v1+gap < b.v0 || b.v1+gap < a.v0
}

// splitFarCutHoles separates the target holes whose box is strictly apart
// from the hole-free tool's box. Such a hole cannot meet the tool, so the Cut
// keeps it whole and its scene need not arrange it
// (agent-docs/prism-boolean-design.md §10). near is the target without those
// holes, its carrier record kept for the loops that stay. far is empty when the
// split is not available: a tool box that cannot be read.
func splitFarCutHoles(budget *proofbound.WorkBudget, target, tool prismrecord.Payload,
	reexpress *Reexpression) (near prismrecord.Payload, far []momentinput.LoopRecord, err error) {
	local, ok, err := loopBox(budget, tool.Profile.Outer)
	if err != nil || !ok {
		return target, nil, err
	}
	box, displaced := targetBox(local, target, tool, reexpress)
	kept := make([]momentinput.LoopRecord, 0, len(target.Profile.Holes))
	var stay []int
	for i, hole := range target.Profile.Holes {
		h, ok, err := loopBox(budget, hole)
		if err != nil {
			return target, nil, err
		}
		if ok && boxesApart(h, box, displaced) {
			far = append(far, hole)
			continue
		}
		kept = append(kept, hole)
		stay = append(stay, i)
	}
	near = target
	near.Profile.Holes = kept
	if held := target.Carriers; held != nil && len(far) != 0 {
		cr := prismrecord.ZeroCarrierRecord(near.Profile)
		cr.SectionDelta = held.SectionDelta
		cr.Segment[0], cr.Junction[0] = held.Segment[0], held.Junction[0]
		for k, i := range stay {
			cr.Segment[1+k], cr.Junction[1+k] = held.Segment[1+i], held.Junction[1+i]
		}
		near.Carriers = &cr
	}
	return near, far, nil
}

// WithFarHoles is region with the holes a Cut scene did not arrange ahead of
// the ones it did.
func WithFarHoles(region momentinput.Profile, far []momentinput.LoopRecord) momentinput.Profile {
	if len(far) != 0 {
		region.Holes = append(append([]momentinput.LoopRecord(nil), far...), region.Holes...)
	}
	return region
}

// restoreFarHoles puts the holes splitFarCutHoles set aside back into the
// Cut's result, ahead of the holes its scene arranged. A hole of an undisplaced
// target denotes itself, so a carrier record of the result takes it with zero
// entries. A displaced target's far holes take the entries of its own record;
// with no record there, or one wider than the result's, the result's is
// dropped. Exact carriers are listed again over the whole section.
func restoreFarHoles(budget *proofbound.WorkBudget, result, target prismrecord.Payload,
	far []momentinput.LoopRecord) (prismrecord.Payload, error) {
	result.Profile = WithFarHoles(result.Profile, far)
	if arranged := result.Carriers; arranged != nil {
		result.Carriers = nil
		if target.SectionDelta == 0 {
			cr := prismrecord.ZeroCarrierRecord(result.Profile)
			cr.SectionDelta = arranged.SectionDelta
			cr.Segment[0], cr.Junction[0] = arranged.Segment[0], arranged.Junction[0]
			copy(cr.Segment[1+len(far):], arranged.Segment[1:])
			copy(cr.Junction[1+len(far):], arranged.Junction[1:])
			result.Carriers = &cr
		} else if held := target.Carriers; held != nil && held.SectionDelta <= arranged.SectionDelta {
			cr := prismrecord.ZeroCarrierRecord(result.Profile)
			cr.SectionDelta = arranged.SectionDelta
			cr.Segment[0], cr.Junction[0] = arranged.Segment[0], arranged.Junction[0]
			copy(cr.Segment[1+len(far):], arranged.Segment[1:])
			copy(cr.Junction[1+len(far):], arranged.Junction[1:])
			k := 0
			for i, hole := range target.Profile.Holes {
				if k < len(far) && &hole.Segments[0] == &far[k].Segments[0] {
					cr.Segment[1+k], cr.Junction[1+k] = held.Segment[1+i], held.Junction[1+i]
					k++
				}
			}
			if k == len(far) {
				result.Carriers = &cr
			}
		}
	}
	var err error
	result.ExactCarriers, err = prismrecord.ListExactCarriers(budget, result, target)
	if err != nil {
		return prismrecord.Payload{}, err
	}
	return result, nil
}
