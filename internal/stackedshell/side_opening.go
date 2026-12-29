package stackedshell

import (
	"context"
	"slices"

	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
)

// A shell that opens one side wall is the closed shell with that side's cavity wall moved out to the removed face,
// which becomes a rim (agent-docs/modify-design.md Part G §3.1h). sidePocket admits it only where the cavity meets
// the removed face in a rectangle, between the two walls beside it, the floor and the ceiling.

// sideWall is a removed face that is one whole flat side wall of the lower slab: the side of a rectangle it faces
// (sideVLo and the rest), its coordinate, its extent along the side and its two levels.
type sideWall struct {
	face, side int
	level      float64
	s0, s1     float64
	z0, z1     float64
}

// recordedSideWall reads face i of view as a side wall in frame: a whole straight swept segment square to an axis,
// or the flat rectangle of four edges a Union states such a wall as.
func recordedSideWall(view breprecord.Payload, i int, frame r3.Frame) (sideWall, bool) {
	f := view.Faces[i]
	if view.Faces[0].Frame != frame || len(f.Side0) != 0 || len(f.Side1) != 0 || f.Z0Delta != 0 || f.Z1Delta != 0 {
		return sideWall{}, false
	}
	if f.Planar() {
		return planarSideWall(view, i)
	}
	line, ok := sectionWalkLine(f.Wall)
	if !ok || f.Frame != frame || min(line.TStart, line.TEnd) != 0 || max(line.TStart, line.TEnd) != 1 {
		return sideWall{}, false
	}
	a, b := line.Start, line.End
	if (a.U == b.U) == (a.V == b.V) {
		return sideWall{}, false
	}
	w := sideWall{face: i, z0: f.Z0, z1: f.Z1}
	// The material lies on the left of a section's walk, so an upward walk faces +u.
	if a.U == b.U {
		w.side, w.level, w.s0, w.s1 = sideUHi, a.U, min(a.V, b.V), max(a.V, b.V)
		if b.V < a.V {
			w.side = sideULo
		}
		return w, true
	}
	w.side, w.level, w.s0, w.s1 = sideVLo, a.V, min(a.U, b.U), max(a.U, b.U)
	if b.U < a.U {
		w.side = sideVHi
	}
	return w, true
}

// planarSideWall reads the planar face i as a side wall in the coordinates of the record's first face.
func planarSideWall(view breprecord.Payload, i int) (sideWall, bool) {
	f := view.Faces[i]
	if f.Region == nil || len(f.Region.Holes) != 0 || len(f.Region.Outer.Segments) != 4 {
		return sideWall{}, false
	}
	embeds, err := breprecord.Embeds(view.Faces)
	if err != nil {
		return sideWall{}, false
	}
	e := embeds[i]
	axis := e.Axis[2]
	if axis > 1 {
		return sideWall{}, false
	}
	var along, up []float64
	for _, seg := range f.Region.Outer.Segments {
		line, ok := sectionWalkLine(seg)
		if !ok {
			return sideWall{}, false
		}
		p := e.Canon(line.Start.U, line.Start.V, f.Z0)
		along, up = append(along, p[1-axis]), append(up, p[2])
	}
	w := sideWall{face: i, level: e.Canon(0, 0, f.Z0)[axis], s0: slices.Min(along), s1: slices.Max(along),
		z0: slices.Min(up), z1: slices.Max(up)}
	for k := range along {
		if along[k] != w.s0 && along[k] != w.s1 || up[k] != w.z0 && up[k] != w.z1 {
			return sideWall{}, false
		}
	}
	// The face's outward normal along its axis names the side.
	outward := e.Sign[2]
	if !f.Outward {
		outward = -outward
	}
	switch {
	case axis == 0 && outward > 0:
		w.side = sideUHi
	case axis == 0:
		w.side = sideULo
	case outward > 0:
		w.side = sideVHi
	default:
		w.side = sideVLo
	}
	return w, true
}

// inward is the coordinate t inside the wall.
func (w sideWall) inward(t float64) (float64, bool) {
	s := t
	if w.side == sideUHi || w.side == sideVHi {
		s = -t
	}
	c := w.level + s
	return c, proofbound.ExactSumRound(c, w.level, s) == 0
}

// across splits a point into its coordinate across the wall and along it.
func (w sideWall) across(p sectionrecord.Point2) (float64, float64) {
	if w.side == sideUHi || w.side == sideULo {
		return p.U, p.V
	}
	return p.V, p.U
}

// openLoop moves the one segment of a cavity outline that runs t inside w, over exactly w's extent less t at each
// end, out to the wall, with the two ends of its neighbours. It returns the moved segment's index.
func (w sideWall) openLoop(loop sectionrecord.LoopRecord, t float64) (sectionrecord.LoopRecord, int, bool) {
	c, ok := w.inward(t)
	if !ok || proofbound.ExactSumRound(w.s0+t, w.s0, t) != 0 || proofbound.ExactSumRound(w.s1-t, w.s1, -t) != 0 {
		return loop, 0, false
	}
	at := -1
	var ends [2]sectionrecord.Point2
	for i, seg := range loop.Segments {
		line, ok := sectionWalkLine(seg)
		if !ok {
			continue
		}
		x0, s0 := w.across(line.Start)
		x1, s1 := w.across(line.End)
		if x0 == c && x1 == c && min(s0, s1) == w.s0+t && max(s0, s1) == w.s1-t {
			if at >= 0 {
				return loop, 0, false
			}
			at, ends = i, [2]sectionrecord.Point2{line.Start, line.End}
		}
	}
	if at < 0 {
		return loop, 0, false
	}
	move := func(p sectionrecord.Point2) sectionrecord.Point2 {
		if p != ends[0] && p != ends[1] {
			return p
		}
		if w.side == sideUHi || w.side == sideULo {
			p.U = w.level
		} else {
			p.V = w.level
		}
		return p
	}
	out := sectionrecord.LoopRecord{Segments: make([]sectionrecord.CurveSegment, len(loop.Segments))}
	for i, seg := range loop.Segments {
		line, ok := sectionWalkLine(seg)
		switch {
		case ok:
			out.Segments[i] = lineTo(move(line.Start), move(line.End))
		default:
			arc, isArc := seg.(sectionrecord.ArcSeg)
			if !isArc || move(arc.Start) != arc.Start || move(arc.End) != arc.End {
				return loop, 0, false
			}
			out.Segments[i] = seg
		}
	}
	return out, at, true
}

// rim is the removed wall less the cavity's rectangle, which spans s0+t to s1−t between bottom and top.
func (w sideWall) rim(ctx context.Context, frame r3.Frame, t, bottom, top float64) (breprecord.Face, bool, error) {
	uWall := w.side == sideUHi || w.side == sideULo
	axis := 1
	if uWall {
		axis = 0
	}
	face, _, err := brepgeom.AxisFrame(frame, axis)
	if err != nil {
		return breprecord.Face{}, false, nil //nolint:nilerr // an inexact frame permutation leaves the stack unmatched
	}
	box := func(s0, z0, s1, z1 float64) momentinput.Profile {
		p := []sectionrecord.Point2{{U: s0, V: z0}, {U: s1, V: z0}, {U: s1, V: z1}, {U: s0, V: z1}}
		var segs []sectionrecord.CurveSegment
		for i := range p {
			segs = append(segs, lineTo(p[i], p[(i+1)%4]))
		}
		if !uWall {
			segs = swapLoop(segs)
		}
		return momentinput.Profile{Outer: sectionrecord.LoopRecord{Segments: segs}}
	}
	region := box(w.s0, w.z0, w.s1, w.z1)
	hole, err := offset2d.ReverseLoopRecordContext(ctx, box(w.s0+t, bottom, w.s1-t, top).Outer)
	if err != nil {
		return breprecord.Face{}, false, err
	}
	region.Holes = []sectionrecord.LoopRecord{hole}
	return breprecord.Face{Frame: face, Region: &region, Z0: w.level, Z1: w.level,
		Outward: w.side == sideUHi || w.side == sideVHi}, true, nil
}

// cutCavity takes a section's cavity outline out of profile's outline. A cavity edge lying on an outline edge opens
// the outline there; otherwise the cavity is a hole. Both loops run counter-clockwise.
func cutCavity(profile momentinput.Profile, cavity sectionrecord.LoopRecord) momentinput.Profile {
	for i, seg := range profile.Outer.Segments {
		a, ok := sectionWalkLine(seg)
		if !ok {
			continue
		}
		j := slices.IndexFunc(cavity.Segments, func(seg sectionrecord.CurveSegment) bool {
			b, ok := sectionWalkLine(seg)
			within := func(x, p, q float64) bool { return x >= min(p, q) && x <= max(p, q) }
			return ok && (a.Start.U == a.End.U && b.Start.U == a.Start.U && b.End.U == a.Start.U &&
				within(b.Start.V, a.Start.V, a.End.V) && within(b.End.V, a.Start.V, a.End.V) ||
				a.Start.V == a.End.V && b.Start.V == a.Start.V && b.End.V == a.Start.V &&
					within(b.Start.U, a.Start.U, a.End.U) && within(b.End.U, a.Start.U, a.End.U))
		})
		if j < 0 {
			continue
		}
		b, _ := sectionWalkLine(cavity.Segments[j])
		walk := append(slices.Clone(profile.Outer.Segments[:i]), lineTo(a.Start, b.Start))
		for k, n := 1, len(cavity.Segments); k < n; k++ {
			walk = append(walk, brepgeom.ReverseSegment(cavity.Segments[(j+n-k)%n]))
		}
		walk = append(walk, lineTo(b.End, a.End))
		profile.Outer = sectionrecord.LoopRecord{Segments: append(walk, profile.Outer.Segments[i+1:]...)}
		// The holes of an opened outline lie inside the cavity, whose own holes carry the walls round them.
		profile.Holes = nil
		return profile
	}
	profile.Holes = []sectionrecord.LoopRecord{reverseSectionLoop(cavity)}
	return profile
}
