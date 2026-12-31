package classbgeom

import (
	"context"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// This file is the counterbore of a brep body with blended loops
// (agent-docs/prism-boolean-design.md Part G §3 "Counterbore of a banded body"):
// a round tool that widens one circular hole of a planar face down to a floor
// inside the hole's wall. It edits the record alone: the face's hole becomes the
// tool's circle, the wall ends at the floor, and a pocket wall and a floor ring
// are added. Every face keeps its index, so the bands and their roles stay.

// counterbore is the admitted pair: the target, the tool in the target's frame,
// and the record indexes the edit changes.
type counterbore struct {
	x    breprecord.Payload
	tool prismrecord.Payload
	// face holds hole, the index of the hole loop the tool widens in its region.
	face, hole int
	// wall is the swept face that runs from the hole's rim into the body.
	wall  int
	floor float64
	// outward is the face's sense along the frame's normal: the tool enters
	// against it.
	outward bool
}

// Counterbore is the record of a less b, where a is a brep record with whole
// loop bands and b a round prism in a's frame and placement that widens one
// circular hole of a planar face of a and ends inside that hole's wall, and no
// other face or band of a meets it. ok=false with a nil error is a miss. Every
// test is exact and strict, and nothing is solved or sampled.
func Counterbore(ctx context.Context, a, b topo.Payload) (breprecord.Payload, bool, error) {
	x, okX := a.(breprecord.Payload)
	tool, okY := b.(prismrecord.Payload)
	if !okX || !okY {
		return breprecord.Payload{}, false, ctx.Err()
	}
	circle, ok := counterboreOperands(x, tool)
	if !ok {
		return breprecord.Payload{}, false, ctx.Err()
	}
	cb, ok := findHole(x, tool, circle)
	if !ok || !findWall(&cb, circle) {
		return breprecord.Payload{}, false, ctx.Err()
	}
	ok, err := cb.clear(ctx)
	if err != nil || !ok {
		return breprecord.Payload{}, false, err
	}
	out, err := cb.record(ctx)
	if err != nil {
		return breprecord.Payload{}, false, err
	}
	return out, true, nil
}

// counterboreOperands is the record class: an undisplaced brep with at least one
// band, every band one whole loop, and an undisplaced whole circle prism along
// the frame's normal under the same placement, whose circle it returns.
func counterboreOperands(x breprecord.Payload, tool prismrecord.Payload) (sectionrecord.CircleSeg, bool) {
	if len(x.LoopBands) == 0 || !wholeLoopBands(x) || x.BossShell != nil || x.PocketShell != nil || x.BoxBevel != nil ||
		x.CarrierCharge != 0 || x.SectionDelta() != 0 || len(x.Faces) == 0 {
		return sectionrecord.CircleSeg{}, false
	}
	if tool.SurfaceResult || prismrecord.HasInset(tool) || tool.SectionDelta != 0 || tool.Z0Delta != 0 || tool.Z1Delta != 0 ||
		tool.Xform != x.Xform || tool.Frame != x.Faces[0].Frame || len(tool.Profile.Holes) != 0 ||
		len(tool.Profile.Outer.Segments) != 1 || !NaturalRecord([]sectionrecord.LoopRecord{tool.Profile.Outer}) {
		return sectionrecord.CircleSeg{}, false
	}
	circle, ok := tool.Profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	return circle, ok && circle.CCW
}

// findHole is the one planar face in the tool's frame whose level the tool
// passes through from outside, with a hole that is one whole circle about the
// tool's center and narrower than the tool.
func findHole(x breprecord.Payload, tool prismrecord.Payload, circle sectionrecord.CircleSeg) (counterbore, bool) {
	var found []counterbore
	for i, f := range x.Faces {
		if f.Region == nil || f.Frame != tool.Frame || f.Z0Delta != 0 || f.Delta != 0 {
			continue
		}
		floor := tool.Z0
		if f.Outward && !(tool.Z0 < f.Z0 && f.Z0 <= tool.Z1) {
			continue
		}
		if !f.Outward {
			if !(tool.Z0 <= f.Z0 && f.Z0 < tool.Z1) {
				continue
			}
			floor = tool.Z1
		}
		for j, h := range f.Region.Holes {
			hole, ok := wholeCircle(h)
			if ok && hole.Center == circle.Center && hole.Radius.Base() < circle.Radius.Base() {
				found = append(found, counterbore{x: x, tool: tool, face: i, hole: j, floor: floor, outward: f.Outward})
			}
		}
	}
	if len(found) != 1 {
		return counterbore{}, false
	}
	return found[0], true
}

// findWall is the one swept face of the hole's circle whose rim lies at the
// face's level and whose other end lies strictly past the floor.
func findWall(cb *counterbore, circle sectionrecord.CircleSeg) bool {
	face := cb.x.Faces[cb.face]
	hole, ok := wholeCircle(face.Region.Holes[cb.hole])
	if !ok {
		return false
	}
	count := 0
	for i, f := range cb.x.Faces {
		wall, ok := f.Wall.(sectionrecord.CircleSeg)
		if !ok || f.Frame != cb.tool.Frame || wall.Center != circle.Center || wall.Radius != hole.Radius {
			continue
		}
		rim, far := f.Z1, f.Z0
		if !cb.outward {
			rim, far = f.Z0, f.Z1
		}
		past := far < cb.floor && cb.floor < face.Z0
		if !cb.outward {
			past = face.Z0 < cb.floor && cb.floor < far
		}
		if rim != face.Z0 || !past || f.Outward || f.Z0Delta != 0 || f.Z1Delta != 0 || f.Delta != 0 ||
			len(f.Side0) != 0 || len(f.Side1) != 0 || f.HasRimCuts() || f.Joined != 0 ||
			!NaturalRecord([]sectionrecord.LoopRecord{{Segments: []sectionrecord.CurveSegment{wall}}}) {
			continue
		}
		cb.wall = i
		count++
	}
	return count == 1
}

// wholeCircle is loop's one circle, over its natural range.
func wholeCircle(loop sectionrecord.LoopRecord) (sectionrecord.CircleSeg, bool) {
	if len(loop.Segments) != 1 || !NaturalRecord([]sectionrecord.LoopRecord{loop}) {
		return sectionrecord.CircleSeg{}, false
	}
	circle, ok := loop.Segments[0].(sectionrecord.CircleSeg)
	return circle, ok
}

// clear reports that the tool's closed tube meets no face but the widened face
// and the hole's wall, meets no other loop of the widened face, and clears every
// band. So the tube holds no other boundary of the target: it is material
// between the face and the floor outside the hole, and empty past the face.
func (cb counterbore) clear(ctx context.Context) (bool, error) {
	embeds, err := breprecord.Embeds(cb.x.Faces)
	if err != nil {
		return false, nil //nolint:nilerr // frames with no exact map onto the reference are a miss
	}
	tool := ToolRecord{Profile: cb.tool.Profile, Z0: cb.tool.Z0, Z1: cb.tool.Z1,
		Axis: [3]int{0, 1, 2}, Sign: [3]float64{1, 1, 1}, ByCircle: true}
	tube, err := tool.tube()
	if err != nil {
		return false, err
	}
	faces := make([]FaceRecord, len(cb.x.Faces))
	for i, f := range cb.x.Faces {
		faces[i] = FaceRecord{Region: f.Region, Wall: f.Wall, Z0: f.Z0, Z1: f.Z1, Z0Delta: f.Z0Delta, Z1Delta: f.Z1Delta,
			Denoted: f.Denoted, Outward: f.Outward, Axis: embeds[i].Axis, Sign: embeds[i].Sign, Brep: true}
	}
	for i, f := range faces {
		if err := ctx.Err(); err != nil {
			return false, err
		}
		if i == cb.face || i == cb.wall {
			continue
		}
		box, err := f.near()
		if err != nil {
			return false, err
		}
		if box.Apart(tube) {
			continue
		}
		if ok, err := tool.clearOf(f); err != nil || !ok {
			return false, err
		}
	}
	face := faces[cb.face]
	loops := face.loops()
	for i, loop := range loops {
		if i == cb.hole+1 {
			continue
		}
		if ok, err := tool.clearOfLoop(face, loop); err != nil || !ok {
			return false, err
		}
	}
	// A band of the widened face lies outside its region, between the loop's
	// contour and its recorded outline, so a tool clear of both is clear of it.
	// One on the widened hole itself has no such reading.
	for _, b := range cb.x.LoopBands {
		if b.Face == cb.wall || b.Face == cb.face && b.Loop == cb.hole+1 {
			return false, nil
		}
		if b.Face == cb.face {
			if ok, err := tool.clearOfLoop(face, b.Orig); err != nil || !ok {
				return false, err
			}
		}
	}
	return bandsClear(Pair{x: cb.x, faces: faces, tool: tool, axis: tool.Axis, sign: tool.Sign})
}

// clearOfLoop reports that the tool's closed disk meets no segment of loop, a
// loop of face f across the sweep: each segment's box stands apart from the
// disk's, or its whole circle does from the disk.
func (t ToolRecord) clearOfLoop(f FaceRecord, loop sectionrecord.LoopRecord) (bool, error) {
	section, err := SegmentBox(t.Profile.Outer.Segments[0])
	if err != nil {
		return false, err
	}
	zero := new(big.Rat)
	// The face's plane holds the same two reference axes as the tool's.
	disk := Place(section, zero, zero, t.Axis, t.Sign)
	for _, seg := range loop.Segments {
		box, err := SegmentBox(seg)
		if err != nil {
			return false, err
		}
		if Place(box, zero, zero, f.Axis, f.Sign).Apart(disk) {
			continue
		}
		if _, line := seg.(sectionrecord.LineSeg); line {
			return false, nil
		}
		side, err := t.side(f, seg)
		if err != nil || side == circleMet {
			return false, err
		}
	}
	return true, nil
}

// record is the target with the hole widened to the tool's circle down to the
// floor.
func (cb counterbore) record(ctx context.Context) (breprecord.Payload, error) {
	reversed, err := offset2d.ReverseLoopRecordContext(ctx, cb.tool.Profile.Outer)
	if err != nil {
		return breprecord.Payload{}, err
	}
	out := cb.x
	out.Faces = slices.Clone(cb.x.Faces)
	out.Stack, out.Reads, out.Walks, out.SidePocket, out.PointQueryCut = nil, nil, nil, nil, nil

	face := out.Faces[cb.face]
	narrow := face.Region.Holes[cb.hole]
	region := momentinput.Profile{Outer: face.Region.Outer, Holes: slices.Clone(face.Region.Holes)}
	region.Holes[cb.hole] = reversed
	out.Faces[cb.face].Region = &region

	wall := out.Faces[cb.wall]
	pocket := wall
	pocket.Wall = reversed.Segments[0]
	if cb.outward {
		out.Faces[cb.wall].Z1, pocket.Z0 = cb.floor, cb.floor
	} else {
		out.Faces[cb.wall].Z0, pocket.Z1 = cb.floor, cb.floor
	}
	floor := breprecord.Face{Frame: face.Frame, Outward: face.Outward, Z0: cb.floor, Z1: cb.floor,
		Region: &momentinput.Profile{Outer: cb.tool.Profile.Outer, Holes: []sectionrecord.LoopRecord{narrow}}}
	out.Faces = append(out.Faces, pocket, floor)
	out.AssignRoles()
	return out, nil
}
