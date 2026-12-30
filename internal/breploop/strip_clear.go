package breploop

import (
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// BlendClearanceError carries the exact rewrite's refusal when an unaudited
// face might enter its sweep. Cutter routes may still build the actual result.
type BlendClearanceError struct {
	Err error
}

func (e *BlendClearanceError) Error() string { return e.Err.Error() }
func (e *BlendClearanceError) Unwrap() error { return e.Err }

// This file is the one clearance check every exact BRep blend passes (agent-docs/modify-design.md Part G §4.3a). Each
// rewrite audits the blended face, the walls it trims and its end faces in their planes. A face anywhere else, such as
// the floor of a blind pocket below the blend, is only met in space, and requireBlendClear reads it there.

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

// blendStrip is what a blend changes along one walk of its face's loop. a is the distance into the face from the
// walk and b the depth below the face towards the side level: a chamfer changes a/da + b/db <= 1, and a fillet of
// radius da = db changes the part of the corner square outside its circle.
type blendStrip struct {
	box    refBox // the walk, its joins' feet and the side level
	n      int    // the face's normal axis
	level  float64
	down   float64 // the sense of depth along axis n
	da, db float64
	flat   bool // a chamfer's face
	round  bool // a fillet's circle is read; false keeps the whole corner square

	line      bool
	at, in    [3]float64 // a line walk: a point of it and the unit normal into the face
	center    [3]float64 // an arc walk
	radius    float64
	inwardArc bool // the face lies inside the arc's circle
	// cells are boxes that together hold an arc strip, one per step of its angle. They are read where both of the arc's
	// joins are tangent, so nothing of the strip passes the arc's ends.
	cells []refBox
}

// arcCells is the number of angle steps arc strips are boxed in.
const arcCells = 8

// cellsOf boxes the strip of arc w, da wide and between the face level and sideRef, one box per angle step. The first
// and last boxes hold the recorded end points and their offset feet, which the recorded centre, radius and angles only
// reach to rounding; every box is widened by what that rounding can move a point at the circle's own size.
func (s blendStrip) cellsOf(canon func(u, v, z float64) [3]float64, w survey2d.SegmentWalk, z0 float64, sideZ float64) []refBox {
	across := w.Radius + s.da
	if s.inwardArc {
		across = w.Radius - s.da
	}
	if across <= 0 {
		return nil
	}
	pad := proofbound.AbsSumUpper(w.RadiusBound,
		1e-14*proofbound.AbsSumUpper(w.CU, w.CV, w.Radius, across))
	step := (w.Th1 - w.Th0) / arcCells
	cells := make([]refBox, arcCells)
	for i := range cells {
		cells[i] = emptyRefBox()
		for _, radius := range [2]float64{w.Radius, across} {
			// onRing is p moved along its ray from the centre to the ring of this radius.
			onRing := func(u, v float64) (float64, float64) {
				if radius == w.Radius {
					return u, v
				}
				f := radius / w.Radius
				return w.CU + (u-w.CU)*f, w.CV + (v-w.CV)*f
			}
			part := w
			part.Radius, part.Closed = radius, false
			part.Th0, part.Th1 = w.Th0+float64(i)*step, w.Th0+float64(i+1)*step
			part.StartU, part.StartV = w.CU+radius*math.Cos(part.Th0), w.CV+radius*math.Sin(part.Th0)
			part.EndU, part.EndV = w.CU+radius*math.Cos(part.Th1), w.CV+radius*math.Sin(part.Th1)
			if i == 0 {
				part.StartU, part.StartV = onRing(w.StartU, w.StartV)
			}
			if i == arcCells-1 {
				part.EndU, part.EndV = onRing(w.EndU, w.EndV)
			}
			cells[i].addWalk(canon, part, z0)
		}
		for k := range 3 {
			cells[i].lo[k], cells[i].hi[k] = cells[i].lo[k]-pad, cells[i].hi[k]+pad
		}
		cells[i].lo[s.n], cells[i].hi[s.n] = math.Min(cells[i].lo[s.n], sideZ), math.Max(cells[i].hi[s.n], sideZ)
	}
	return cells
}

// cellsApart reports that box stands more than margin from every cell of the strip.
func (s blendStrip) cellsApart(box refBox, margin float64) bool {
	for _, cell := range s.cells {
		if !cell.apart(box, margin) {
			return false
		}
	}
	return len(s.cells) > 0
}

// clears reports that nothing of a face meets what the strip changes, by more than margin. box is the face's box.
// radial, when given, bounds how far the face lies from a point across the strip's normal axis; it reads a round wall
// standing along that axis closer than its box does.
func (s blendStrip) clears(box refBox, margin float64, radial func([3]float64) (float64, float64, bool)) bool {
	if s.box.apart(box, margin) || s.cellsApart(box, margin) {
		return true
	}
	bMin, bMax := s.down*(box.lo[s.n]-s.level), s.down*(box.hi[s.n]-s.level)
	if s.down < 0 {
		bMin, bMax = bMax, bMin
	}
	var aMin, aMax float64
	if s.line {
		for k := range 3 {
			u, v := s.in[k]*(box.lo[k]-s.at[k]), s.in[k]*(box.hi[k]-s.at[k])
			aMin, aMax = aMin+math.Min(u, v), aMax+math.Max(u, v)
		}
	} else {
		var near, far [3]float64
		for k := range 3 {
			if k == s.n {
				continue
			}
			near[k] = math.Max(0, math.Max(box.lo[k]-s.center[k], s.center[k]-box.hi[k]))
			far[k] = math.Max(math.Abs(box.lo[k]-s.center[k]), math.Abs(box.hi[k]-s.center[k]))
		}
		lo, hi := math.Hypot(math.Hypot(near[0], near[1]), near[2]), math.Hypot(math.Hypot(far[0], far[1]), far[2])
		aMin, aMax = s.radialOffsets(lo, hi)
		if s.clearsOffsets(aMin, aMax, bMin, bMax, margin) {
			return true
		}
		if radial != nil {
			if l, h, ok := radial(s.center); ok {
				aMin, aMax = s.radialOffsets(max(lo, l), min(hi, h))
			}
		}
	}
	return s.clearsOffsets(aMin, aMax, bMin, bMax, margin)
}

func (s blendStrip) radialOffsets(lo, hi float64) (float64, float64) {
	if s.inwardArc {
		return s.radius - hi, s.radius - lo
	}
	return lo - s.radius, hi - s.radius
}

func (s blendStrip) clearsOffsets(aMin, aMax, bMin, bMax, margin float64) bool {
	// Check separation from the strip's walls and outer lines after allowing for the stated displacement.
	if aMax < -margin || bMax < -margin ||
		aMin >= s.da+margin || bMin >= s.db+margin {
		return true
	}
	a, b := math.Max(aMin-margin, 0), math.Max(bMin-margin, 0)
	switch {
	case s.flat:
		return a/s.da+b/s.db > 1
	case s.round:
		return math.Hypot(s.da-a, s.db-b) < s.da
	}
	return false
}

// stripsOf reads the strips of the walks selected (all of them when selected is nil). ok is false for a walk that is no
// line, arc or circle.
func (r *State) stripsOf(sel Sel, selected []bool, walks []survey2d.SideWalk, joins []offset2d.Join,
	setback capblend.Setback, sideRef float64, round bool) ([]blendStrip, bool) {
	f, eF := r.Payload.Faces[sel.Face], r.Topology.Embeds[sel.Face]
	n := eF.Axis[2]
	level := eF.Canon(0, 0, f.Z0)[n]
	var strips []blendStrip
	for i := range walks {
		if selected != nil && !selected[i] {
			continue
		}
		w := walks[i].SegmentWalk
		s := blendStrip{box: emptyRefBox(), n: n, level: level, down: 1, da: setback.Dc,
			db: math.Abs(sideRef - level), round: round, flat: r.Kind == breprecord.BandChamfer}
		if sideRef < level {
			s.down = -1
		}
		if !s.box.addWalk(eF.Canon, w, f.Z0) {
			return nil, false
		}
		if w.IsCircular() && w.Th1 < w.Th0 {
			// The offset of a clockwise arc can extend past both join feet at an interior cardinal point.
			offset := w
			offset.Radius += setback.Dc
			factor := offset.Radius / w.Radius
			offset.StartU, offset.StartV = w.CU+(w.StartU-w.CU)*factor, w.CV+(w.StartV-w.CV)*factor
			offset.EndU, offset.EndV = w.CU+(w.EndU-w.CU)*factor, w.CV+(w.EndV-w.CV)*factor
			s.box.addWalk(eF.Canon, offset, f.Z0)
		}
		if len(joins) == len(walks) {
			for _, j := range [2]offset2d.Join{joins[i], joins[(i+1)%len(joins)]} {
				if !j.Arc {
					s.box.add(eF.Canon(j.M.U, j.M.V, f.Z0))
				} else {
					s.box.add(eF.Canon(j.PA.U, j.PA.V, f.Z0))
					s.box.add(eF.Canon(j.PB.U, j.PB.V, f.Z0))
					s.box.add(eF.Canon(j.VertU-setback.Dc, j.VertV-setback.Dc, f.Z0))
					s.box.add(eF.Canon(j.VertU+setback.Dc, j.VertV+setback.Dc, f.Z0))
				}
			}
		} else {
			// A whole circle has no join: its strip reaches the setback past it.
			for k := range 3 {
				if k != n {
					s.box.lo[k], s.box.hi[k] = s.box.lo[k]-setback.Dc, s.box.hi[k]+setback.Dc
				}
			}
		}
		s.box.lo[n], s.box.hi[n] = math.Min(s.box.lo[n], sideRef), math.Max(s.box.hi[n], sideRef)
		// The walk keeps its face on its left.
		if w.IsLine() {
			du, dv := w.EndU-w.StartU, w.EndV-w.StartV
			length := math.Hypot(du, dv)
			s.line, s.at = true, eF.Canon(w.StartU, w.StartV, f.Z0)
			to := eF.Canon(w.StartU-dv/length, w.StartV+du/length, f.Z0)
			for k := range 3 {
				s.in[k] = to[k] - s.at[k]
			}
		} else {
			s.center, s.radius = eF.Canon(w.CU, w.CV, f.Z0), w.Radius
			s.inwardArc = w.Th1 > w.Th0
			if r.ArcSectors && len(joins) == len(walks) && joins[i].G1 && joins[(i+1)%len(joins)].G1 {
				s.cells = s.cellsOf(eF.Canon, w, f.Z0, sideRef)
			}
		}
		strips = append(strips, s)
	}
	return strips, true
}

// requireStripsClear is requireBlendClear for a partial chamfer: it also holds each earlier blend's box clear.
func (r *State) requireStripsClear(sel Sel, selected []bool, blends []*breprecord.EdgeBlend, walks []survey2d.SideWalk,
	joins []offset2d.Join, sideRef, reach float64) error {
	strips, ok := r.stripsOf(sel, selected, walks, joins, *r.Setback, sideRef, false)
	if !ok {
		return r.Refuse("SL1", `a partial chamfer takes a free-form walk`)
	}
	for i := range strips {
		strips[i].flat = true
	}
	return r.requireBlendClear(strips, r.partialReads(sel, selected, blends), reach, true)
}

// requireBlendClear refuses unless every face outside read is clear of every strip. reach is the stated distance of the
// strips' own corners from the true ones: the contour's on the face, the face level's and the side level's. earlier
// also holds each earlier blend's box clear, which no face's own box covers.
func (r *State) requireBlendClear(strips []blendStrip, read map[int]struct{}, reach float64, earlier bool) error {
	scale := 0.0
	for _, s := range strips {
		for k := range 3 {
			scale = max(scale, math.Abs(s.box.lo[k]), math.Abs(s.box.hi[k]))
		}
	}
	// The boxes' corners carry a few roundings at their own size, the strips reach, and a displaced face its stated distance.
	standsClear := func(box refBox, moved float64, boxesOnly bool, radial radialBounds, circle *sweptCircle) bool {
		margin := proofbound.AbsSumUpper(moved, reach, 1e-9*(1+scale))
		for _, strip := range strips {
			var own func([3]float64) (float64, float64, bool)
			if radial != nil {
				own = func(c [3]float64) (float64, float64, bool) { return radial(strip.n, c) }
			}
			if boxesOnly && !strip.box.apart(box, margin) || !boxesOnly && !strip.clears(box, margin, own) && !circle.clears(strip, margin) {
				return false
			}
		}
		return true
	}
	if fi, ok := firstMet(r.Payload, r.Topology, read, func(_ int, box refBox, moved float64, radial radialBounds, circle *sweptCircle) bool {
		return standsClear(box, moved, false, radial, circle)
	}); ok {
		return &BlendClearanceError{Err: r.Refuse("SL1", fmt.Sprintf(`the face %s lies beside or below the blend`, r.Payload.Faces[fi].Role))}
	}
	if !earlier {
		return nil
	}
	for _, b := range r.Payload.LoopBands {
		face := r.Payload.Faces[b.Face]
		sideZ, sideDelta := b.SideLevel(face)
		box, ok := emptyRefBox(), true
		for _, seg := range b.Orig.Segments {
			w, err := boundarywalk.WalkOf(seg, nil)
			ok = ok && err == nil && box.addWalk(r.Topology.Embeds[b.Face].Canon, w, face.Z0, sideZ)
		}
		if !ok || !standsClear(box, proofbound.AbsSumUpper(face.Delta, sideDelta, b.Setback.Dc, b.Setback.DcDelta), true, nil, nil) {
			return r.Refuse("SL1", `an earlier blend lies beside a strip of the partial chamfer`)
		}
	}
	return nil
}

// walkDistances bounds the distance from (u, v) to the points of w.
func walkDistances(w survey2d.SegmentWalk, u, v float64) (float64, float64, bool) {
	if w.IsCircular() {
		if !w.Closed {
			return survey2d.ArcWalkDistances(w, u, v)
		}
		d := math.Hypot(w.CU-u, w.CV-v)
		return math.Abs(d - w.Radius), d + w.Radius, true
	}
	if !w.IsLine() {
		return 0, 0, false
	}
	du, dv := w.EndU-w.StartU, w.EndV-w.StartV
	t := math.Max(0, math.Min(1, ((u-w.StartU)*du+(v-w.StartV)*dv)/(du*du+dv*dv)))
	lo := math.Hypot(w.StartU+t*du-u, w.StartV+t*dv-v)
	return lo, math.Max(math.Hypot(w.StartU-u, w.StartV-v), math.Hypot(w.EndU-u, w.EndV-v)), true
}

// radialBounds bounds how far a face lies from the point c across axis n.
type radialBounds func(n int, c [3]float64) (float64, float64, bool)

// sweptCircle encloses the transverse curve of a cylindrical wall, including a partial one.
type sweptCircle struct {
	axis          int
	center        [3]float64
	radius, reach float64
}

// clears proves separation from the strip's whole transverse rectangle. A
// round plate's wall box can cover the rectangle of a pocket-mouth bevel even
// when every point of the rectangle lies strictly inside the outer circle.
func (w *sweptCircle) clears(s blendStrip, margin float64) bool {
	if w == nil || w.axis != s.n {
		return false
	}
	r := proofarith.FloatRat(w.radius)
	reach := proofarith.FloatRat(proofbound.AbsSumUpper(w.reach, margin))
	if r == nil || reach == nil {
		return false
	}
	distance2 := proofbound.PointInterval(new(big.Rat))
	for _, axis := range [2]int{(s.n + 1) % 3, (s.n + 2) % 3} {
		center := proofarith.FloatRat(w.center[axis])
		lo, hi := proofarith.FloatRat(s.box.lo[axis]), proofarith.FloatRat(s.box.hi[axis])
		if center == nil || lo == nil || hi == nil {
			return false
		}
		offset := proofbound.Interval(lo.Sub(lo, center), hi.Sub(hi, center))
		distance2 = proofbound.IntervalAdd(distance2, proofbound.IntervalSquare(offset))
	}
	outside := proofbound.RatAdd(r, reach)
	inside := new(big.Rat).Sub(r, reach)
	return distance2.Lo.Cmp(proofbound.RatMul(outside, outside)) > 0 ||
		inside.Sign() > 0 && distance2.Hi.Cmp(proofbound.RatMul(inside, inside)) < 0
}

// firstMet walks every face outside read and returns the first one clears does not accept. clears takes the face's box,
// the distance it states between its record and the true face, and for a wall its radial bounds.
func firstMet(bp breprecord.Payload, topology *breprecord.Topology, read map[int]struct{},
	clears func(int, refBox, float64, radialBounds, *sweptCircle) bool) (int, bool) {
	for fi, face := range bp.Faces {
		if _, ok := read[fi]; ok {
			continue
		}
		box, ok := emptyRefBox(), true
		e := topology.Embeds[fi]
		var radial radialBounds
		var circle *sweptCircle
		if face.Planar() {
			for _, seg := range face.RegionLoop(0).Segments {
				w, err := boundarywalk.WalkOf(seg, nil)
				ok = ok && err == nil && box.addWalk(e.Canon, w, face.Z0)
			}
		} else {
			w := topology.Walls[fi]
			ok = box.addWalk(e.Canon, w, face.Z0, face.Z1)
			if w.IsCircular() {
				circle = &sweptCircle{axis: e.Axis[2], center: e.Canon(w.CU, w.CV, 0), radius: w.Radius, reach: w.RadiusBound}
			}
			radial = func(n int, c [3]float64) (float64, float64, bool) {
				if e.Axis[2] != n {
					return 0, 0, false
				}
				at := e.Local(c)
				return walkDistances(topology.Walls[fi], at[0], at[1])
			}
		}
		if !ok || !clears(fi, box, proofbound.AbsSumUpper(face.Delta, face.Z0Delta, face.Z1Delta), radial, circle) {
			return fi, true
		}
	}
	return 0, false
}
