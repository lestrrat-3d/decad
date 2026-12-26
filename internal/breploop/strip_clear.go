package breploop

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// This file keeps a chamfer along a smooth chain (agent-docs/modify-design.md Part G §4.3a) away from the faces its own
// audits do not read. The chain's face, the walls it trims and its end faces are audited in their planes. A face
// anywhere else, such as the bottom of a blind bore below the strip, is only met in space.

// selectsArc reports whether selected takes a circular segment of sel's loop.
func (r *State) selectsArc(sel Sel, selected []bool) bool {
	for i, seg := range r.Payload.Faces[sel.Face].RegionLoop(sel.Loop).Segments {
		if _, ok := seg.(sectionrecord.ArcSeg); ok && i < len(selected) && selected[i] {
			return true
		}
	}
	return false
}

// refBox is an axis-aligned box in the record's reference coordinates.
type refBox struct{ lo, hi [3]float64 }

func emptyRefBox() refBox {
	inf := math.Inf(1)
	return refBox{lo: [3]float64{inf, inf, inf}, hi: [3]float64{-inf, -inf, -inf}}
}

func (b *refBox) add(p [3]float64) {
	for k := range 3 {
		b.lo[k], b.hi[k] = math.Min(b.lo[k], p[k]), math.Max(b.hi[k], p[k])
	}
}

// apart reports a gap of more than margin between b and o along some axis.
func (b refBox) apart(o refBox, margin float64) bool {
	for k := range 3 {
		if o.lo[k]-b.hi[k] > margin || b.lo[k]-o.hi[k] > margin {
			return true
		}
	}
	return false
}

// addWalk adds w between two levels. An arc adds its circle's extreme points inside its window. It reports false for a
// curve that is no line, arc or circle.
func (b *refBox) addWalk(canon func(u, v, z float64) [3]float64, w survey2d.SegmentWalk, levels ...float64) bool {
	points := []sectionrecord.Point2{{U: w.StartU, V: w.StartV}, {U: w.EndU, V: w.EndV}}
	if w.IsCircular() {
		lo, hi := math.Min(w.Th0, w.Th1), math.Max(w.Th0, w.Th1)
		for q := math.Floor(lo / (math.Pi / 2)); q <= math.Ceil(hi/(math.Pi/2)); q++ {
			// A quarter point a rounding outside the window only widens the box.
			if th := q * math.Pi / 2; w.Closed || (th > lo-1e-9 && th < hi+1e-9) {
				s, c := math.Sincos(th)
				points = append(points, sectionrecord.Point2{U: w.CU + w.Radius*c, V: w.CV + w.Radius*s})
			}
		}
	} else if !w.IsLine() {
		return false
	}
	for _, p := range points {
		for _, z := range levels {
			b.add(canon(p.U, p.V, z))
		}
	}
	return true
}

// requireStripsClear refuses unless every face the chamfer's audits do not read lies outside the box of every strip. A
// strip stays inside the box of its walk and its two feet, between the face and the side level: the arc on the face is
// concentric, so it reaches past the feet nowhere the walk does not. The faces the audits read are sel's own, the ones
// beside the selected walks, and the end faces of the free ends. reach is the stated distance of the strips' own corners
// from the true ones: the contour's on the face, the face level's and the side level's.
func (r *State) requireStripsClear(sel Sel, selected []bool, blends []*breprecord.EdgeBlend, walks []survey2d.SideWalk,
	joins []offset2d.Join, sideRef, reach float64) error {
	f, eF := r.Payload.Faces[sel.Face], r.Topology.Embeds[sel.Face]
	n := eF.Axis[2]
	read := map[int]struct{}{sel.Face: {}}
	var strips []refBox
	scale := math.Abs(sideRef)
	for i, on := range selected {
		if !on {
			continue
		}
		read[r.Topology.Uses[sel.Beside[i].Use].Face] = struct{}{}
		box := emptyRefBox()
		if !box.addWalk(eF.Canon, walks[i].SegmentWalk, f.Z0) {
			return r.Refuse("SL1", `a partial chamfer takes a free-form walk`)
		}
		for _, j := range [2]offset2d.Join{joins[i], joins[(i+1)%len(joins)]} {
			box.add(eF.Canon(j.M.U, j.M.V, f.Z0))
		}
		box.lo[n], box.hi[n] = math.Min(box.lo[n], sideRef), math.Max(box.hi[n], sideRef)
		for k := range 3 {
			scale = max(scale, math.Abs(box.lo[k]), math.Abs(box.hi[k]))
		}
		strips = append(strips, box)
	}
	for _, eb := range blends {
		for k, terminal := range eb.Terminal {
			if terminal {
				read[eb.End[k].Face] = struct{}{}
			}
		}
	}
	// The boxes' corners carry a few roundings at their own size, the strips reach, and a displaced face its stated distance.
	standsClear := func(box refBox, moved float64) bool {
		for _, strip := range strips {
			if !strip.apart(box, proofbound.AbsSumUpper(moved, reach, 1e-9*(1+scale))) {
				return false
			}
		}
		return true
	}
	for fi, face := range r.Payload.Faces {
		if _, ok := read[fi]; ok {
			continue
		}
		box, ok := emptyRefBox(), true
		canon := r.Topology.Embeds[fi].Canon
		if face.Planar() {
			for _, seg := range face.RegionLoop(0).Segments {
				w, err := boundarywalk.WalkOf(seg, nil)
				ok = ok && err == nil && box.addWalk(canon, w, face.Z0)
			}
		} else {
			ok = box.addWalk(canon, r.Topology.Walls[fi], face.Z0, face.Z1)
		}
		if !ok || !standsClear(box, proofbound.AbsSumUpper(face.Delta, face.Z0Delta, face.Z1Delta)) {
			return r.Refuse("SL1", `another face lies beside or below a strip of the partial chamfer`)
		}
	}
	for _, b := range r.Payload.LoopBands {
		face := r.Payload.Faces[b.Face]
		sideZ, sideDelta := b.SideLevel(face)
		box, ok := emptyRefBox(), true
		for _, seg := range b.Orig.Segments {
			w, err := boundarywalk.WalkOf(seg, nil)
			ok = ok && err == nil && box.addWalk(r.Topology.Embeds[b.Face].Canon, w, face.Z0, sideZ)
		}
		if !ok || !standsClear(box, proofbound.AbsSumUpper(face.Delta, sideDelta, b.Setback.Dc, b.Setback.DcDelta)) {
			return r.Refuse("SL1", `an earlier blend lies beside a strip of the partial chamfer`)
		}
	}
	return nil
}
