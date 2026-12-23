package prismcells

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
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

// NearCutTarget returns the target a Cut scene arranges. A pair within the
// arrangement cap keeps every hole. Over the cap, the holes strictly apart
// from the tool leave the scene and come back as far, for the caller to put
// back into its result. ok=false means the scene stays over the cap; segments
// is then the whole pair's charge.
func NearCutTarget(budget *proofbound.WorkBudget, target, tool prismrecord.Payload,
	reexpress *Reexpression) (near prismrecord.Payload, far []momentinput.LoopRecord, segments int, ok bool, err error) {
	segments, ok, err = RegionsWithinWorkCap(budget, target.Profile, tool.Profile)
	if err != nil || ok {
		return target, nil, segments, ok, err
	}
	near, far, err = splitFarCutHoles(budget, target, tool, reexpress)
	if err != nil || len(far) == 0 {
		return target, nil, segments, false, err
	}
	_, ok, err = RegionsWithinWorkCap(budget, near.Profile, tool.Profile)
	return near, far, segments, ok, err
}

// ToolsNeedNoUnion reports whether a multi-tool Cut may apply its tools one
// after another: their sections exceed the arrangement cap together, so one
// union scene cannot hold them, and their outer boxes are strictly apart on
// one plane, so no two tools touch or overlap.
func ToolsNeedNoUnion(budget *proofbound.WorkBudget, tools []prismrecord.Payload) (bool, error) {
	profiles := make([]momentinput.Profile, len(tools))
	for i, tool := range tools {
		if tool.Frame != tools[0].Frame || tool.Xform != tools[0].Xform {
			return false, nil
		}
		profiles[i] = tool.Profile
	}
	_, within, err := RegionsWithinWorkCap(budget, profiles...)
	if err != nil || within {
		return false, err
	}
	boxes := make([]planeBox, len(tools))
	for i, tool := range tools {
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
// holes. far is empty when the split is not available: a tool box that cannot
// be read, or a target with a carrier record, whose entries are indexed by
// the full list of loops.
func splitFarCutHoles(budget *proofbound.WorkBudget, target, tool prismrecord.Payload,
	reexpress *Reexpression) (near prismrecord.Payload, far []momentinput.LoopRecord, err error) {
	if target.Carriers != nil {
		return target, nil, nil
	}
	local, ok, err := loopBox(budget, tool.Profile.Outer)
	if err != nil || !ok {
		return target, nil, err
	}
	box, rounding := emptyBox(), 0.0
	for _, corner := range [4]momentinput.Point2{
		{U: local.u0, V: local.v0}, {U: local.u1, V: local.v0},
		{U: local.u1, V: local.v1}, {U: local.u0, V: local.v1},
	} {
		p := prismplacement.Point(reexpress.relative, &rounding, corner)
		box.add(p.U, p.V, 0)
	}
	displaced := proofbound.AbsSumUpper(target.SectionDelta, tool.SectionDelta, rounding)
	kept := make([]momentinput.LoopRecord, 0, len(target.Profile.Holes))
	for _, hole := range target.Profile.Holes {
		h, ok, err := loopBox(budget, hole)
		if err != nil {
			return target, nil, err
		}
		if ok && boxesApart(h, box, displaced) {
			far = append(far, hole)
			continue
		}
		kept = append(kept, hole)
	}
	near = target
	near.Profile.Holes = kept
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
// Cut's result, ahead of the holes its scene arranged. The result drops any
// carrier record, which names only the arranged loops; its SectionDelta
// already covers every entry. Exact carriers are listed again over the whole
// section.
func restoreFarHoles(budget *proofbound.WorkBudget, result, target prismrecord.Payload,
	far []momentinput.LoopRecord) (prismrecord.Payload, error) {
	result.Profile = WithFarHoles(result.Profile, far)
	result.Carriers = nil
	var err error
	result.ExactCarriers, err = prismrecord.ListExactCarriers(budget, result, target)
	if err != nil {
		return prismrecord.Payload{}, err
	}
	return result, nil
}
