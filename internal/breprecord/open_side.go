package breprecord

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismshell"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
)

// FlatSide names one flat side of a closed shell to open, of one rectangle or several apart: the plane at Level along the world axis Axis, the
// direction Inward (+1 or -1) from it into the solid, and the wall thickness T.
type FlatSide struct {
	Axis   int
	Level  float64
	Inward float64
	T      float64
}

// OpenSide states the closed inward shell bp with one side opened (agent-docs/modify-design.md Part G §3.1i): each
// cavity wall T inside the side is dropped, the cavity walls, floor and ceiling beside it run out to the side, and
// each face of the side keeps a rim round its cavity's rectangle.
//
// The caller proves that the solid between the side and 2T inside it is the side's rectangles swept inward, so the
// true open cavity there is each rectangle less T all round. The record is read exactly: the flat faces on the side,
// one rectangular cavity face T inside each matching it less T all round, and every other point on the side, on
// those cavity faces' plane or beyond it. A pocket or boss shell's band holds one opening only. ok=false with a nil
// error is a record this does not open.
func OpenSide(ctx context.Context, bp Payload, o FlatSide) (Payload, bool, error) {
	if len(bp.Faces) == 0 || bp.Xform != r3.Identity() || bp.Faces[0].Frame.Origin() != (r3.Vec{}) ||
		bp.SectionDelta() != 0 || len(bp.LoopBands) != 0 || len(bp.Junctions) != 0 || bp.InsetRim || bp.BoxBevel != nil {
		return Payload{}, false, nil
	}
	ref := bp.Faces[0].Frame
	var world r3.Vec
	switch o.Axis {
	case 0:
		world = r3.NewVec(1, 0, 0)
	case 1:
		world = r3.NewVec(0, 1, 0)
	default:
		world = r3.NewVec(0, 0, 1)
	}
	s := sideCoords{axis: -1}
	for i, a := range [3]r3.Vec{ref.U(), ref.V(), ref.N()} {
		for _, sign := range [2]float64{1, -1} {
			if a == world.Scale(sign) {
				s.axis, s.side, s.inward = i, sign*o.Level, sign*o.Inward
			}
		}
	}
	if s.axis < 0 {
		return Payload{}, false, nil
	}
	s.cavity = s.side + s.inward*o.T
	if proofbound.ExactSumRound(s.cavity, s.side, s.inward*o.T) != 0 {
		return Payload{}, false, nil
	}
	// A flush boss's band names faces of its flush walls, which an opening would restate.
	if bp.BossShell != nil && bp.BossShell.Flush() {
		return Payload{}, false, nil
	}
	embeds, err := Embeds(bp.Faces)
	if err != nil {
		return Payload{}, false, nil //nolint:nilerr // a record with unrelated frames is not opened
	}
	var sides, cavities []flatRect
	for fi, f := range bp.Faces {
		box, rect, ok := faceBox(f, embeds[fi])
		if !ok {
			return Payload{}, false, nil
		}
		if box.lo[s.axis] != box.hi[s.axis] {
			continue
		}
		switch box.lo[s.axis] {
		case s.side:
			if !rect {
				return Payload{}, false, nil
			}
			sides = append(sides, flatRect{face: fi, box: box})
		case s.cavity:
			if !rect {
				return Payload{}, false, nil
			}
			cavities = append(cavities, flatRect{face: fi, box: box})
		}
	}
	if len(sides) == 0 || len(cavities) != len(sides) || len(sides) > 1 && (bp.PocketShell != nil || bp.BossShell != nil) {
		return Payload{}, false, nil
	}
	// inside[i] is the cavity face inside sides[i].
	inside := make([]flatRect, len(sides))
	for k, side := range sides {
		i := slices.IndexFunc(cavities, func(c flatRect) bool { return s.matches(side.box, c.box, o.T) })
		if i < 0 {
			return Payload{}, false, nil
		}
		inside[k] = cavities[i]
	}
	onOpening := func(fi int) bool {
		at := func(r flatRect) bool { return r.face == fi }
		return slices.ContainsFunc(sides, at) || slices.ContainsFunc(cavities, at)
	}

	out := bp
	out.Faces = slices.Clone(bp.Faces)
	for fi, f := range out.Faces {
		if onOpening(fi) {
			continue
		}
		moved, ok := s.face(f, embeds[fi])
		if !ok {
			return Payload{}, false, nil
		}
		out.Faces[fi] = moved
	}
	embeds = slices.Clone(embeds)
	for k, side := range sides {
		fi := side.face
		if !out.Faces[fi].Planar() {
			rs, err := restateWall(bp, fi)
			if err != nil {
				return Payload{}, false, nil //nolint:nilerr // a side wall that is no plane is not opened
			}
			out.Faces[fi] = rs.Face
			embeds[fi] = rs.Embed
		}
		rim, ok := s.rim(out.Faces[fi], embeds[fi], inside[k].box)
		if !ok {
			return Payload{}, false, nil
		}
		out.Faces[fi] = rim
	}
	// cavities is in face order, so deleting from the last keeps the earlier indices.
	for _, cavity := range slices.Backward(cavities) {
		out.Faces = slices.Delete(out.Faces, cavity.face, cavity.face+1)
	}
	if !s.openBand(&out, ref, cavities[0].face) {
		return Payload{}, false, nil
	}
	out.Stack = nil
	out.OpenedSides = len(sides) > 1
	out.AssignRoles()
	if err := ctx.Err(); err != nil {
		return Payload{}, false, err
	}
	return out, true, nil
}

// flatRect is a rectangular face of a side opening: its index in the record and its box.
type flatRect struct {
	face int
	box  coordBox
}

// matches reports whether cavity is the rectangle side less t all round, exactly.
func (s sideCoords) matches(side, cavity coordBox, t float64) bool {
	for i := range 3 {
		if i == s.axis {
			continue
		}
		lo, hi := side.lo[i]+t, side.hi[i]-t
		if cavity.lo[i] != lo || cavity.hi[i] != hi || !(lo < hi) ||
			proofbound.ExactSumRound(lo, side.lo[i], t) != 0 || proofbound.ExactSumRound(hi, side.hi[i], -t) != 0 {
			return false
		}
	}
	return true
}

// sideCoords is a side opening in the record's reference coordinates: the axis across the side, the side's
// coordinate, the coordinate of the cavity face inside it and the direction from the side into the solid.
type sideCoords struct {
	axis                 int
	side, cavity, inward float64
}

type coordBox struct{ lo, hi [3]float64 }

// faceBox is the box of face f's segment ends and levels in reference coordinates. rect reports a face that is the
// whole of that box: a straight wall along a reference axis with no split side line, or a plane of four straight
// sides and no hole whose ends are the box's corners.
func faceBox(f Face, e brepgeom.Embed) (coordBox, bool, bool) {
	var points [][3]float64
	lines := true
	add := func(seg sectionrecord.CurveSegment, z float64) bool {
		switch seg := seg.(type) {
		case sectionrecord.LineSeg:
			if min(seg.TStart, seg.TEnd) != 0 || max(seg.TStart, seg.TEnd) != 1 {
				return false
			}
			points = append(points, e.Canon(seg.Start.U, seg.Start.V, z), e.Canon(seg.End.U, seg.End.V, z))
		case sectionrecord.ArcSeg:
			lines = false
			points = append(points, e.Canon(seg.Start.U, seg.Start.V, z), e.Canon(seg.End.U, seg.End.V, z))
		case sectionrecord.CircleSeg:
			lines = false
			points = append(points, e.Canon(seg.Center.U, seg.Center.V, z))
		default:
			return false
		}
		return true
	}
	rect := false
	if f.Planar() {
		for _, loop := range append([]sectionrecord.LoopRecord{f.Region.Outer}, f.Region.Holes...) {
			for _, seg := range loop.Segments {
				if !add(seg, f.Z0) {
					return coordBox{}, false, false
				}
			}
		}
		rect = lines && len(f.Region.Holes) == 0 && len(f.Region.Outer.Segments) == 4
	} else {
		if !add(f.Wall, f.Z0) || !add(f.Wall, f.Z1) {
			return coordBox{}, false, false
		}
		rect = lines && len(f.Side0) == 0 && len(f.Side1) == 0
	}
	if len(points) == 0 {
		return coordBox{}, false, false
	}
	box := coordBox{lo: points[0], hi: points[0]}
	for _, p := range points {
		for i := range 3 {
			box.lo[i], box.hi[i] = min(box.lo[i], p[i]), max(box.hi[i], p[i])
		}
	}
	if rect {
		flat := 0
		for i := range 3 {
			if box.lo[i] == box.hi[i] {
				flat++
			}
		}
		for _, p := range points {
			for i := range 3 {
				rect = rect && (p[i] == box.lo[i] || p[i] == box.hi[i])
			}
		}
		rect = rect && flat == 1
	}
	return box, rect, true
}

// move takes a coordinate across the side from the cavity face's plane to the side's. ok=false is a coordinate
// between the two planes or outside the side.
func (s sideCoords) move(c float64) (float64, bool) {
	switch {
	case c == s.cavity:
		return s.side, true
	case c == s.side, s.inward*(c-s.cavity) > 0:
		return c, true
	}
	return c, false
}

// loop moves a loop whose local axis at crosses the side, with sign its direction. A curve must lie beyond the
// cavity face's plane, its whole circle included.
func (s sideCoords) loop(in sectionrecord.LoopRecord, at int, sign float64) (sectionrecord.LoopRecord, bool) {
	coord := func(p *sectionrecord.Point2) *float64 {
		if at == 0 {
			return &p.U
		}
		return &p.V
	}
	out := sectionrecord.LoopRecord{Segments: slices.Clone(in.Segments)}
	for i, seg := range out.Segments {
		beyond := func(center sectionrecord.Point2, radius float64) bool {
			return s.inward*(sign*(*coord(&center))-s.cavity) > radius
		}
		switch seg := seg.(type) {
		case sectionrecord.LineSeg:
			for _, p := range []*sectionrecord.Point2{&seg.Start, &seg.End} {
				c, ok := s.move(sign * (*coord(p)))
				if !ok {
					return in, false
				}
				*coord(p) = sign*c + 0
			}
			out.Segments[i] = seg
		case sectionrecord.ArcSeg:
			du, dv := seg.Start.U-seg.Center.U, seg.Start.V-seg.Center.V
			if !beyond(seg.Center, math.Hypot(du, dv)) {
				return in, false
			}
		case sectionrecord.CircleSeg:
			if !beyond(seg.Center, seg.Radius.Base()) {
				return in, false
			}
		default:
			return in, false
		}
	}
	return out, true
}

// face moves one face other than the side and the cavity face inside it.
func (s sideCoords) face(f Face, e brepgeom.Embed) (Face, bool) {
	at := slices.Index(e.Axis[:], s.axis)
	if f.Planar() {
		if at == 2 {
			c := e.Sign[2] * f.Z0
			return f, s.inward*(c-s.cavity) > 0
		}
		region := momentinput.Profile{Holes: slices.Clone(f.Region.Holes)}
		var ok bool
		if region.Outer, ok = s.loop(f.Region.Outer, at, e.Sign[at]); !ok {
			return f, false
		}
		for i := range region.Holes {
			if region.Holes[i], ok = s.loop(region.Holes[i], at, e.Sign[at]); !ok {
				return f, false
			}
		}
		f.Region = &region
		return f, true
	}
	if at == 2 {
		if len(f.Side0) != 0 || len(f.Side1) != 0 {
			return f, false
		}
		for _, z := range []*float64{&f.Z0, &f.Z1} {
			c, ok := s.move(e.Sign[2] * (*z))
			if !ok {
				return f, false
			}
			*z = e.Sign[2]*c + 0
		}
		return f, f.Z0 < f.Z1
	}
	loop, ok := s.loop(sectionrecord.LoopRecord{Segments: []sectionrecord.CurveSegment{f.Wall}}, at, e.Sign[at])
	if !ok || (loop.Segments[0] != f.Wall && (f.WallLine != nil || f.HasRimCuts())) {
		return f, false
	}
	f.Wall = loop.Segments[0]
	return f, true
}

// rim adds the cavity's rectangle, moved out to the side, to the side's plane as a hole walked against its outline.
func (s sideCoords) rim(f Face, e brepgeom.Embed, cavity coordBox) (Face, bool) {
	u0, u1 := math.Inf(1), math.Inf(-1)
	v0, v1 := math.Inf(1), math.Inf(-1)
	for _, c := range [2][3]float64{cavity.lo, cavity.hi} {
		c[s.axis] = s.side
		p := e.Local(c)
		u0, u1 = min(u0, p[0]), max(u1, p[0])
		v0, v1 = min(v0, p[1]), max(v1, p[1])
	}
	area := 0.0
	for _, seg := range f.Region.Outer.Segments {
		line, ok := seg.(sectionrecord.LineSeg)
		if !ok {
			return f, false
		}
		a, b := line.Start, line.End
		if line.TStart > line.TEnd {
			a, b = b, a
		}
		area += a.U*b.V - b.U*a.V
	}
	corners := []sectionrecord.Point2{{U: u0, V: v0}, {U: u0, V: v1}, {U: u1, V: v1}, {U: u1, V: v0}}
	if area < 0 {
		slices.Reverse(corners)
	}
	var hole sectionrecord.LoopRecord
	for i, p := range corners {
		hole.Segments = append(hole.Segments, sectionrecord.LineSeg{Start: p, End: corners[(i+1)%4], TStart: 0, TEnd: 1})
	}
	f.Region = &momentinput.Profile{Outer: f.Region.Outer, Holes: []sectionrecord.LoopRecord{hole}}
	return f, true
}

// openBand restates a pocket or boss shell's band for the opened record: its cavity rectangle runs out to the side,
// its cavity is no longer closed, and its face indices skip the dropped face.
func (s sideCoords) openBand(bp *Payload, ref r3.Frame, dropped int) bool {
	var frame r3.Frame
	switch {
	case bp.PocketShell != nil:
		frame = bp.PocketShell.Frame
	case bp.BossShell != nil:
		frame = bp.BossShell.Frame
	default:
		return true
	}
	embeds, err := brepgeom.Embeds([]r3.Frame{ref, frame}, nil)
	if err != nil {
		return false
	}
	e := embeds[1]
	at := slices.Index(e.Axis[:], s.axis)
	if at > 1 {
		return false
	}
	from, to := e.Sign[at]*s.cavity+0, e.Sign[at]*s.side+0
	widen := func(r prismshell.BossRect) (prismshell.BossRect, bool) {
		lo, hi := &r.U0, &r.U1
		if at == 1 {
			lo, hi = &r.V0, &r.V1
		}
		switch from {
		case *lo:
			*lo = to
		case *hi:
			*hi = to
		default:
			return r, false
		}
		return r, true
	}
	index := func(i int) int {
		if i > dropped {
			return i - 1
		}
		return i
	}
	var ok bool
	if bp.PocketShell != nil {
		band := *bp.PocketShell
		if band.Round != nil {
			return false
		}
		if band.Inner, ok = widen(band.Inner); !ok {
			return false
		}
		band.Closed = false
		band.FloorFace = index(band.FloorFace)
		band.More = slices.Clone(band.More)
		for i := range band.More {
			band.More[i].FloorFace = index(band.More[i].FloorFace)
		}
		bp.PocketShell = &band
		return true
	}
	band := *bp.BossShell
	band.Closed = false
	band.LedgeFace = index(band.LedgeFace)
	if band.PlateSections != nil {
		sections := *band.PlateSections
		// The section's coordinates are the band frame's, so the same move applies.
		local := sideCoords{side: to, cavity: from, inward: s.inward * e.Sign[at]}
		if sections.Inner.Outer, ok = local.loop(sections.Inner.Outer, at, 1); !ok {
			return false
		}
		for _, hole := range sections.Inner.Holes {
			// A hole of the cavity's section stays where it is, clear of the side.
			if moved, ok := local.loop(hole, at, 1); !ok || !slices.Equal(moved.Segments, hole.Segments) {
				return false
			}
		}
		band.PlateSections = &sections
		if widened, ok := widen(band.Lower); ok {
			band.Lower = widened
		}
	} else if band.Lower, ok = widen(band.Lower); !ok {
		return false
	}
	bp.BossShell = &band
	return true
}
