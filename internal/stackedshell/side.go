package stackedshell

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/prismshell"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// This file shells a rectangular block with one box cut that reaches its top and one side (a top slot) or two
// adjacent sides (a corner notch), agent-docs/modify-design.md Part G §3.1g. The cut grown by the wall t is taken
// out of the inner box: each of its edges inside the box takes a quarter cylinder, each corner of two inside walls
// and the floor a sphere octant, and a cylinder that runs into an open side ends flat on the inner wall there.
//
// The record states the sharp cavity and one partial fillet band round the grown cut's floor, the form a partial
// loop fillet writes: the measures, the mesh and the exports read it as they read such a fillet.

// The sides of a rectangle, counter-clockwise: side k runs from corner k to corner k+1, corner 0 at the low u
// and low v.
const (
	sideVLo = iota
	sideUHi
	sideVHi
	sideULo
)

func rectCorners(r prismshell.BossRect) [4]sectionrecord.Point2 {
	return [4]sectionrecord.Point2{{U: r.U0, V: r.V0}, {U: r.U1, V: r.V0}, {U: r.U1, V: r.V1}, {U: r.U0, V: r.V1}}
}

// sideLevels are the coordinate of each side of r.
func sideLevels(r prismshell.BossRect) [4]float64 { return [4]float64{r.V0, r.U1, r.V1, r.U0} }

// sideDirs is the walk direction of each side.
var sideDirs = [4][2]float64{{1, 0}, {0, 1}, {-1, 0}, {0, -1}}

func lineTo(from, to sectionrecord.Point2) sectionrecord.CurveSegment {
	return sectionrecord.LineSeg{Start: from, End: to, TStart: 0, TEnd: 1}
}

// cutChain is the sides of g that lie inside the block, from the open side before them to the open side after
// them, with a quarter arc of radius r at each corner between two of them; r zero leaves the corners sharp.
// first is the first inside side and n the number of them.
func cutChain(g prismshell.BossRect, first, n int, r float64) []sectionrecord.CurveSegment {
	c := rectCorners(g)
	var out []sectionrecord.CurveSegment
	for i := range n {
		k := (first + i) % 4
		d := sideDirs[k]
		from, to := c[k], c[(k+1)%4]
		if i > 0 {
			from = sectionrecord.Point2{U: from.U + r*d[0], V: from.V + r*d[1]}
		}
		if i < n-1 {
			to = sectionrecord.Point2{U: to.U - r*d[0], V: to.V - r*d[1]}
		}
		out = append(out, lineTo(from, to))
		if i < n-1 && r > 0 {
			next := sideDirs[(k+1)%4]
			corner := c[(k+1)%4]
			end := sectionrecord.Point2{U: corner.U + r*next[0], V: corner.V + r*next[1]}
			center := sectionrecord.Point2{U: to.U + r*next[0], V: to.V + r*next[1]}
			out = append(out, brepgeom.ArcPiece(center, to, end, true))
		}
	}
	return out
}

// besideCut is the outline of box less the region a cut chain bounds in it: box's own boundary from the chain's
// start to its end, then the chain walked back.
func besideCut(box prismshell.BossRect, chain []sectionrecord.CurveSegment, start, end sectionrecord.Point2,
	first, n int) sectionrecord.LoopRecord {
	c := rectCorners(box)
	var out []sectionrecord.CurveSegment
	at := start
	for i := 0; i <= n; i++ {
		next := c[(first+i)%4]
		out = append(out, lineTo(at, next))
		at = next
	}
	out = append(out, lineTo(at, end))
	for _, seg := range slices.Backward(chain) {
		out = append(out, brepgeom.ReverseSegment(seg))
	}
	return sectionrecord.LoopRecord{Segments: out}
}

// openRun reads the open sides of a cut: one side, or two adjacent ones. first is the first inside side after
// them and n the number of inside sides.
func openRun(open [4]bool) (first, n int, ok bool) {
	count, start := 0, -1
	for k := range 4 {
		if open[k] {
			count++
		} else {
			n++
			if open[(k+3)%4] {
				first, start = k, k
			}
		}
	}
	if count == 0 || count > 2 || start < 0 {
		return 0, 0, false
	}
	// Two open sides must be adjacent: the inside ones then form one run too.
	for i := range n {
		if open[(first+i)%4] {
			return 0, 0, false
		}
	}
	return first, n, true
}

// sideCut is the two-slab stack this file takes: the block's rectangle, and the box cut from its upper slab.
type sideCut struct {
	outer, cut     prismshell.BossRect
	open           [4]bool
	first, n       int
	z0, floor, top float64
}

// recordedSideCut reads sp as a rectangular block with one box cut reaching one side of its rectangle, or two
// adjacent sides.
func recordedSideCut(sp stackedrecord.Payload) (sideCut, bool) {
	// A record that keeps its slabs states no interfaces.
	if len(sp.Slabs) != 2 || len(sp.Slabs[0].Regions) != 1 || len(sp.Slabs[1].Regions) != 1 {
		return sideCut{}, false
	}
	lower, upper := sp.Slabs[0], sp.Slabs[1]
	outer, ok := prismshell.RecordedBossRect(lower.Regions[0])
	if !ok || len(upper.Regions[0].Holes) != 0 {
		return sideCut{}, false
	}
	var verts []sectionrecord.Point2
	for _, seg := range upper.Regions[0].Outer.Segments {
		line, ok := seg.(sectionrecord.LineSeg)
		if !ok || line.TStart != 0 || line.TEnd != 1 {
			return sideCut{}, false
		}
		verts = append(verts, line.Start)
	}
	corners := rectCorners(outer)
	cut := prismshell.BossRect{U0: math.Inf(1), V0: math.Inf(1), U1: math.Inf(-1), V1: math.Inf(-1)}
	for _, p := range verts {
		if slices.Contains(corners[:], p) {
			continue
		}
		cut = prismshell.BossRect{U0: min(cut.U0, p.U), V0: min(cut.V0, p.V), U1: max(cut.U1, p.U), V1: max(cut.V1, p.V)}
	}
	if !(cut.U0 >= outer.U0 && cut.V0 >= outer.V0 && cut.U1 <= outer.U1 && cut.V1 <= outer.V1 &&
		cut.U0 < cut.U1 && cut.V0 < cut.V1) {
		return sideCut{}, false
	}
	var open [4]bool
	for k, level := range sideLevels(cut) {
		open[k] = level == sideLevels(outer)[k]
	}
	first, n, ok := openRun(open)
	if !ok {
		return sideCut{}, false
	}
	// The upper outline must be the block's rectangle less the cut, from any of its vertices.
	chain := cutChain(cut, first, n, 0)
	want := besideCut(outer, chain, rectCorners(cut)[first], rectCorners(cut)[(first+n)%4], first, n)
	if len(want.Segments) != len(verts) {
		return sideCut{}, false
	}
	at := slices.Index(verts, rectCorners(cut)[first])
	if at < 0 {
		return sideCut{}, false
	}
	for i, seg := range want.Segments {
		line, ok := seg.(sectionrecord.LineSeg)
		if !ok {
			return sideCut{}, false
		}
		// A reversed segment states its walk by its range.
		from := line.Start
		if line.TStart > line.TEnd {
			from = line.End
		}
		if verts[(at+i)%len(verts)] != from {
			return sideCut{}, false
		}
	}
	return sideCut{outer: outer, cut: cut, open: open, first: first, n: n,
		z0: lower.Z0, floor: lower.Z1, top: upper.Z1}, true
}

// openWall is the inner wall on an open side: the rectangle of its extent s0..s1 from bottom to top, less the
// grown cut's section n0..n1 above floor−t. A rounded end of that section is the quarter arc of radius r about the
// cut's own edge; an end that is not rounded reaches the wall's own side. The loop runs counter-clockwise in
// (s, z); arcs holds the index of the low and of the high arc, −1 where there is none.
type openWall struct {
	s0, s1, n0, n1 float64
	low, high      bool
}

func (w openWall) loop(bottom, top, floor, r float64) ([]sectionrecord.CurveSegment, [2]int) {
	pt := func(s, z float64) sectionrecord.Point2 { return sectionrecord.Point2{U: s, V: z} }
	var out []sectionrecord.CurveSegment
	arcs := [2]int{-1, -1}
	at := pt(w.s0, bottom)
	line := func(to sectionrecord.Point2) {
		out = append(out, lineTo(at, to))
		at = to
	}
	arc := func(end int, center, to sectionrecord.Point2) {
		arcs[end] = len(out)
		out = append(out, brepgeom.ArcPiece(center, at, to, false))
		at = to
	}
	line(pt(w.s1, bottom))
	if w.high {
		line(pt(w.s1, top))
		line(pt(w.n1, top))
		line(pt(w.n1, floor+r))
		if r > 0 {
			arc(1, pt(w.n1-r, floor+r), pt(w.n1-r, floor))
		}
	} else {
		line(pt(w.s1, floor))
	}
	if w.low {
		line(pt(w.n0+r, floor))
		if r > 0 {
			arc(0, pt(w.n0+r, floor+r), pt(w.n0, floor+r))
		}
		line(pt(w.n0, top))
		line(pt(w.s0, top))
	} else {
		line(pt(w.s0, floor))
	}
	line(pt(w.s0, bottom))
	return out, arcs
}

// swapLoop restates a loop of (a, b) in (b, a), walked so it stays counter-clockwise.
func swapLoop(segs []sectionrecord.CurveSegment) []sectionrecord.CurveSegment {
	swap := func(p sectionrecord.Point2) sectionrecord.Point2 { return sectionrecord.Point2{U: p.V, V: p.U} }
	out := make([]sectionrecord.CurveSegment, len(segs))
	for i, seg := range segs {
		var mapped sectionrecord.CurveSegment
		switch s := seg.(type) {
		case sectionrecord.LineSeg:
			mapped = lineTo(swap(s.End), swap(s.Start))
		case sectionrecord.ArcSeg:
			// openWall walks its arcs clockwise, so End is the walk's start: the swapped walk runs
			// counter-clockwise from the old Start's image.
			mapped = brepgeom.ArcPiece(swap(s.Center), swap(s.Start), swap(s.End), false)
		}
		out[len(segs)-1-i] = mapped
	}
	return out
}

// sidePocket takes only the exact two-slab record of a rectangular block with one box cut reaching its top and
// one or two adjacent sides, inward: closed, open at the block's top or bottom, or open at a side the cut does not
// reach. Every other stack, and every cut this construction does not hold, is unmatched rather than refused, so the
// caller's own route still answers it.
func sidePocket(ctx context.Context, env topo.Env, sp stackedrecord.Payload, view breprecord.Payload,
	call Call) (*topo.Body, bool, error) {
	c, ok := recordedSideCut(sp)
	var side sideWall
	sideOpen := false
	if ok && call.HasSide {
		side, sideOpen = recordedSideWall(view, call.Side, sp.Frame)
	}
	topOpen := call.Removed == 1 && call.CapEnd
	if !ok || !call.Inward || call.Removed != 0 && !call.CapStart && !topOpen && !sideOpen ||
		!exactSlabs(sp, call.TDelta) {
		return nil, false, nil
	}
	t := call.T
	lowerZ, ceilingZ, bottomZ := c.floor-t, c.top-t, c.z0+t
	if !(c.floor-c.z0 > 2*t && c.top-c.floor > t && c.outer.Width() > 2*t && c.outer.Height() > 2*t) ||
		proofbound.ExactSumRound(lowerZ, c.floor, -t) != 0 || proofbound.ExactSumRound(ceilingZ, c.top, -t) != 0 ||
		proofbound.ExactSumRound(bottomZ, c.z0, t) != 0 || lowerZ+t != c.floor ||
		!prismshell.BossRectArithmeticExact(c.outer, t) || !prismshell.BossRectArithmeticExact(c.cut, t) {
		return nil, false, nil
	}
	// cavityTop is where the cavity's walls end: under the ceiling, or at the opened top.
	cavityTop := ceilingZ
	if topOpen {
		cavityTop = c.top
	}
	inner := c.outer.Inset(t)
	var rim breprecord.Face
	if sideOpen {
		if c.open[side.side] || side.level != sideLevels(c.outer)[side.side] || side.z0 != c.z0 || side.z1 != c.top {
			return nil, false, nil
		}
		loop, _, ok := side.openLoop(inner.Profile().Outer, t)
		if !ok {
			return nil, false, nil
		}
		if inner, ok = prismshell.RecordedBossRect(momentinput.Profile{Outer: loop}); !ok {
			return nil, false, nil
		}
		var err error
		if rim, ok, err = side.rim(ctx, sp.Frame, t, bottomZ, ceilingZ); !ok || err != nil {
			return nil, false, err
		}
	}
	// A cut side inside the block keeps more than the wall and its rounding from the block's side. Where the
	// opposite side is open the cut must reach past the inner wall there, so its full section crosses it.
	cutAt, outerAt, innerAt := sideLevels(c.cut), sideLevels(c.outer), sideLevels(inner)
	outward := [4]float64{-1, 1, 1, -1}
	for k := range 4 {
		if c.open[k] {
			continue
		}
		if !(outward[k]*(outerAt[k]-cutAt[k]) > 2*t) {
			return nil, false, nil
		}
		if opposite := (k + 2) % 4; c.open[opposite] && !(outward[opposite]*(innerAt[opposite]-cutAt[k]) > 0) {
			return nil, false, nil
		}
	}
	pick := func(k int, open, other float64) float64 {
		if c.open[k] {
			return open
		}
		return other
	}
	grown := prismshell.BossRect{
		U0: pick(sideULo, inner.U0, c.cut.U0-t), V0: pick(sideVLo, inner.V0, c.cut.V0-t),
		U1: pick(sideUHi, inner.U1, c.cut.U1+t), V1: pick(sideVHi, inner.V1, c.cut.V1+t),
	}
	flat := prismshell.BossRect{
		U0: pick(sideULo, inner.U0, c.cut.U0), V0: pick(sideVLo, inner.V0, c.cut.V0),
		U1: pick(sideUHi, inner.U1, c.cut.U1), V1: pick(sideVHi, inner.V1, c.cut.V1),
	}
	chain := cutChain(grown, c.first, c.n, t)
	gc := rectCorners(grown)
	start, end := gc[c.first], gc[(c.first+c.n)%4]
	orig := sectionrecord.LoopRecord{Segments: slices.Clone(chain)}
	for k := c.first + c.n; k < c.first+4; k++ {
		orig.Segments = append(orig.Segments, lineTo(gc[k%4], gc[(k+1)%4]))
	}
	selected := make([]bool, len(orig.Segments))
	sphere := make([]bool, len(orig.Segments))
	amounts := make([]float64, len(orig.Segments))
	for i := range chain {
		_, sphere[i] = chain[i].(sectionrecord.ArcSeg)
		selected[i], amounts[i] = true, t
	}
	budget := proofbound.NewWorkBudget(ctx)
	loop, err := capblend.OneLoopCornerLoop(budget, orig, freeform.NewFreeformWork())
	if err != nil {
		return nil, true, err
	}
	if len(loop.Walks) != len(selected) {
		return nil, false, nil
	}
	floorSegs, _, capWalk, capArc, err := offset2d.PartialFilletContour(budget, loop.Walks, selected, sphere, amounts,
		offset2d.ShellTol)
	if err != nil {
		return nil, true, err
	}
	// The contour must be the cut's own floor, clipped to the inner box, exactly.
	flatCorners := rectCorners(flat)
	if len(floorSegs) != 4 || slices.ContainsFunc(floorSegs, func(s sectionrecord.CurveSegment) bool {
		line, ok := s.(sectionrecord.LineSeg)
		return !ok || !slices.Contains(flatCorners[:], line.Start) || !slices.Contains(flatCorners[:], line.End)
	}) {
		return nil, false, nil
	}

	capIdx, removed := -1, -1
	if call.Removed != 0 && !sideOpen && !topOpen {
		var why string
		if capIdx, why = soleCap(view.Faces, sp.Frame, c.z0, false, "bottom cap"); why != "" {
			return nil, false, nil
		}
		bottomZ, removed = c.z0, capIdx
	}
	if sideOpen {
		removed = side.face
	}
	if topOpen {
		var why string
		if removed, why = soleCap(view.Faces, sp.Frame, c.top, true, "top cap"); why != "" {
			return nil, false, nil
		}
	}
	r := newRecord(sp, view, removed, 17)
	if sideOpen {
		r.p.Faces = append(r.p.Faces, rim)
	}
	if capIdx < 0 {
		r.plane(inner.Profile(), bottomZ, true)
	} else {
		rim, err := annulus(ctx, c.outer.Profile(), inner.Profile())
		if err != nil {
			return nil, true, err
		}
		r.plane(rim, c.z0, false)
	}
	ic := rectCorners(inner)
	ceiling := besideCut(inner, chain, start, end, c.first, c.n)
	if topOpen {
		// The opened top keeps the ring between the notched outline and the cavity's section.
		ring, err := annulus(ctx, *view.Faces[removed].Region, momentinput.Profile{Outer: ceiling})
		if err != nil {
			return nil, true, err
		}
		r.plane(ring, c.top, true)
	} else {
		r.plane(momentinput.Profile{Outer: ceiling}, ceilingZ, false)
	}
	// The inner box's sides: a full wall where the cut stays inside, a notched planar face where it runs out.
	restore := map[int]breprecord.Face{}
	arcAt := [4][2]int{}
	wallFace := [4]int{}
	for k := range 4 {
		if sideOpen && k == side.side {
			continue
		}
		if !c.open[k] {
			r.p.Faces = append(r.p.Faces, breprecord.Face{Frame: sp.Frame,
				Wall: brepgeom.ReverseSegment(lineTo(ic[k], ic[(k+1)%4])), Z0: bottomZ, Z1: cavityTop})
			continue
		}
		uWall := k == sideUHi || k == sideULo
		w := openWall{s0: inner.U0, s1: inner.U1, n0: grown.U0, n1: grown.U1, low: !c.open[sideULo], high: !c.open[sideUHi]}
		axis := 1
		if uWall {
			w = openWall{s0: inner.V0, s1: inner.V1, n0: grown.V0, n1: grown.V1, low: !c.open[sideVLo], high: !c.open[sideVHi]}
			axis = 0
		}
		frame, _, err := brepgeom.AxisFrame(sp.Frame, axis)
		if err != nil {
			return nil, false, nil //nolint:nilerr // an inexact frame permutation leaves the stack unmatched
		}
		face := func(radius float64) (breprecord.Face, [2]int) {
			segs, arcs := w.loop(bottomZ, cavityTop, lowerZ, radius)
			if !uWall {
				for i := range arcs {
					if arcs[i] >= 0 {
						arcs[i] = len(segs) - 1 - arcs[i]
					}
				}
				segs = swapLoop(segs)
			}
			region := momentinput.Profile{Outer: sectionrecord.LoopRecord{Segments: segs}}
			// The wall's material lies beyond the side: its outward normal points into the cavity.
			return breprecord.Face{Frame: frame, Region: &region, Z0: innerAt[k], Z1: innerAt[k],
				Outward: k == sideULo || k == sideVLo}, arcs
		}
		rounded, arcs := face(t)
		sharp, _ := face(0)
		wallFace[k], arcAt[k] = len(r.p.Faces), arcs
		restore[len(r.p.Faces)] = sharp
		r.p.Faces = append(r.p.Faces, rounded)
	}
	for _, seg := range chain {
		face := breprecord.Face{Frame: sp.Frame, Wall: seg, Z0: c.floor, Z1: cavityTop}
		sharp := face
		sharp.Z0 = lowerZ
		restore[len(r.p.Faces)] = sharp
		r.p.Faces = append(r.p.Faces, face)
	}
	floor := r.plane(momentinput.Profile{Outer: sectionrecord.LoopRecord{Segments: floorSegs}}, lowerZ, false)
	sharpFloor := r.p.Faces[floor]
	sharpFloor.Region = &momentinput.Profile{Outer: orig}
	restore[floor] = sharpFloor

	// The chain's two ends run into open sides: each floor cylinder ends flat on the wall there, in the wall's
	// own arc at the end of its section the chain's side lies on.
	terminal := func(openSide, side, walk int) breprecord.BandTerminal {
		end := 0
		if side == sideUHi || side == sideVHi {
			end = 1
		}
		return breprecord.BandTerminal{Face: wallFace[openSide], Seg: arcAt[openSide][end], Walk: walk}
	}
	r.p.LoopBands = []breprecord.LoopBand{{
		Face: floor, Orig: orig, Setback: capblend.Setback{Dc: t, Ds: t}, Sigma: -1, Kind: breprecord.BandFillet,
		Selected: selected, CapWalk: capWalk, CapArc: capArc, Restore: restore,
		Terminals: []breprecord.BandTerminal{
			terminal((c.first+3)%4, c.first, 0),
			terminal((c.first+c.n)%4, (c.first+c.n-1)%4, len(chain)-1),
		},
	}}
	r.p.SidePocket = &breprecord.SidePocketSection{
		Frame: sp.Frame,
		Outer: c.outer, Inner: inner, Cut: c.cut, Open: c.open, First: c.first, Sides: c.n,
		Base: c.z0, Floor: c.floor, Top: c.top, CavityBottom: bottomZ, CavityTop: cavityTop, Thickness: t,
	}
	r.p.AssignRoles()
	body, err := breprecord.BuildSidePocketShell(ctx, env, r.p)
	return body, true, err
}
