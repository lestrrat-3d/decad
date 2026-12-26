package breprecord

import (
	"context"
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/partialchamfer"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// BoxBevel is the simultaneous chamfer of all twelve outer edges of a box
// (agent-docs/modify-design.md Part G §4.3d). Six faces of the record are the
// box's planes, each with its outer loop moved in by D, and twelve flat
// bevels close the gap between them. The three bevels at a box corner meet in
// the one point D/2 inside it along each axis, so a bevel has six corners.
// The bevels are faces of the body and no face of the record. Every other
// face of the record lies inside the box, clear of the bevels (clear).
type BoxBevel struct {
	// Box is the sharp box's two levels along each reference axis.
	Box [3][2]float64
	D   float64
	// Faces is the record face on each box plane, by reference axis and side.
	Faces [3][2]int
	// Named gives each reference axis the axis its bevels' roles name, from 1
	// to 3, negative where that axis runs the other way.
	Named [3]int
}

// BevelPatch is one bevel: its role and its corners in reference coordinates,
// counterclockwise seen from outside.
type BevelPatch struct {
	Role   string
	Points [6][3]float64
	// Axis is the reference axis the bevel runs along, and Side the box side
	// it lies on along the two axes after it in cyclic order.
	Axis int
	Side [2]int
}

// inward is d, signed to point into the box from its plane on side.
func inward(side int, d float64) float64 {
	if side == 0 {
		return d
	}
	return -d
}

// rationalSumEquals reports whether held is a + b with no rounding.
func rationalSumEquals(a, b, held float64) bool {
	return proofarith.FloatRat(held).Cmp(new(big.Rat).Add(proofarith.FloatRat(a), proofarith.FloatRat(b))) == 0
}

// at is the coordinate inset inside the box plane on side of axis.
func (bv BoxBevel) at(axis, side int, inset float64) float64 {
	return bv.Box[axis][side] + inward(side, inset)
}

// Patches lists the twelve bevels, by axis and then by side.
func (bv BoxBevel) Patches() []BevelPatch {
	out := make([]BevelPatch, 0, 12)
	half := bv.D / 2
	for axis := range 3 {
		b, c := (axis+1)%3, (axis+2)%3
		for sb := range 2 {
			for sc := range 2 {
				point := func(side int, along, inB, inC float64) [3]float64 {
					var p [3]float64
					p[axis] = bv.at(axis, side, along)
					p[b], p[c] = bv.at(b, sb, inB), bv.at(c, sc, inC)
					return p
				}
				patch := BevelPatch{Role: bv.role(axis, sb, sc), Axis: axis, Side: [2]int{sb, sc}, Points: [6][3]float64{
					point(0, bv.D, 0, bv.D), point(0, half, half, half), point(0, bv.D, bv.D, 0),
					point(1, bv.D, bv.D, 0), point(1, half, half, half), point(1, bv.D, 0, bv.D),
				}}
				if sb != sc {
					p := &patch.Points
					p[0], p[1], p[2], p[3], p[4], p[5] = p[5], p[4], p[3], p[2], p[1], p[0]
				}
				out = append(out, patch)
			}
		}
	}
	return out
}

// role is chamfer(axis,side,side) over the named axes, the sides in the
// cyclic order after the bevel's own axis.
func (bv BoxBevel) role(axis, sb, sc int) string {
	var sides [3]int
	for k, side := range map[int]int{(axis + 1) % 3: sb, (axis + 2) % 3: sc} {
		if bv.Named[k] < 0 {
			side = 1 - side
		}
		sides[bv.namedAxis(k)] = side
	}
	named := bv.namedAxis(axis)
	return fmt.Sprintf("chamfer(%d,%d,%d)", named, sides[(named+1)%3], sides[(named+2)%3])
}

func (bv BoxBevel) namedAxis(axis int) int { return max(bv.Named[axis], -bv.Named[axis]) - 1 }

// Fits reports whether D is a positive setback that leaves every box face a
// width.
func (bv BoxBevel) Fits() bool {
	if !(bv.D > 0) || math.IsInf(bv.D, 0) {
		return false
	}
	twice := new(big.Rat).Mul(big.NewRat(2, 1), proofarith.FloatRat(bv.D))
	for _, levels := range bv.Box {
		if math.IsNaN(levels[1]-levels[0]) || math.IsInf(levels[1]-levels[0], 0) ||
			new(big.Rat).Sub(proofarith.FloatRat(levels[1]), proofarith.FloatRat(levels[0])).Cmp(twice) <= 0 {
			return false
		}
	}
	return true
}

// Exact reports whether every corner the bevels need is a float.
func (bv BoxBevel) Exact() bool {
	half := bv.D / 2
	if half+half != bv.D {
		return false
	}
	for axis, levels := range bv.Box {
		for side, level := range levels {
			if !rationalSumEquals(level, inward(side, bv.D), bv.at(axis, side, bv.D)) ||
				!rationalSumEquals(level, inward(side, half), bv.at(axis, side, half)) {
				return false
			}
		}
	}
	return true
}

// faceEdges is the outer loop of the box face on side of axis, as edge keys.
func (bv BoxBevel) faceEdges(axis, side int) map[brepgeom.EdgeKey]struct{} {
	b, c := (axis+1)%3, (axis+2)%3
	corner := func(sb, sc int) [3]float64 {
		var p [3]float64
		p[axis], p[b], p[c] = bv.Box[axis][side], bv.at(b, sb, bv.D), bv.at(c, sc, bv.D)
		return p
	}
	out := make(map[brepgeom.EdgeKey]struct{}, 4)
	for _, ends := range [4][2][3]float64{
		{corner(0, 0), corner(1, 0)}, {corner(1, 0), corner(1, 1)},
		{corner(1, 1), corner(0, 1)}, {corner(0, 1), corner(0, 0)},
	} {
		out[brepgeom.LineKey(ends[0], ends[1])] = struct{}{}
	}
	return out
}

// keys refuses a record whose six box faces are not the planes and rectangles
// the bevels need, and gives add the 24 edges those faces share with a bevel.
func (bv BoxBevel) keys(bp Payload, embeds []brepgeom.Embed, add func(e brepgeom.Embed, seg sectionrecord.CurveSegment, z float64) (brepgeom.EdgeKey, error)) error {
	if bp.BossShell != nil || bp.PocketShell != nil || bp.InsetRim || !bv.Fits() || !bv.Exact() {
		return fmt.Errorf(`%w: the bevelled box's corners are not exact`, decaderr.ErrUnsupported)
	}
	for axis, sides := range bv.Faces {
		for side, fi := range sides {
			if fi < 0 || fi >= len(bp.Faces) || !bp.Faces[fi].Planar() {
				return fmt.Errorf(`%w: a bevelled box side is no planar face`, decaderr.ErrUnsupported)
			}
			f, e := bp.Faces[fi], embeds[fi]
			sign := e.Sign[2]
			if !f.Outward {
				sign = -sign
			}
			if f.Delta != 0 || f.Z0Delta != 0 || e.Axis[2] != axis || sign != float64(2*side-1) ||
				e.Canon(0, 0, f.Z0)[axis] != bv.Box[axis][side] || len(f.Region.Outer.Segments) != 4 {
				return fmt.Errorf(`%w: brep face %s is not the bevelled box's side`, decaderr.ErrUnsupported, f.Role)
			}
			want := bv.faceEdges(axis, side)
			for _, seg := range f.Region.Outer.Segments {
				key, err := add(e, seg, f.Z0)
				if err != nil {
					return err
				}
				if _, ok := want[key]; !ok {
					return fmt.Errorf(`%w: brep face %s's outline is not the bevelled box side`, decaderr.ErrUnsupported, f.Role)
				}
				delete(want, key)
			}
		}
	}
	return nil
}

// extent is an axis-aligned box in reference coordinates that holds some walks.
type bevelExtent struct{ lo, hi [3]float64 }

func newBevelExtent() bevelExtent {
	inf := math.Inf(1)
	return bevelExtent{lo: [3]float64{inf, inf, inf}, hi: [3]float64{-inf, -inf, -inf}}
}

// include widens x to hold w between two levels, each displaced by up to slack.
func (x *bevelExtent) include(e brepgeom.Embed, w survey2d.SegmentWalk, z0, z1, slack float64) {
	u0, u1 := min(w.StartU, w.EndU), max(w.StartU, w.EndU)
	v0, v1 := min(w.StartV, w.EndV), max(w.StartV, w.EndV)
	if w.IsCircular() {
		r := w.Radius
		if w.RadiusBound != 0 {
			r = proofbound.AbsSumUpper(r, w.RadiusBound)
		}
		u0, u1 = min(u0, freeform.DownRound(w.CU-r)), max(u1, proofbound.UpRound(w.CU+r))
		v0, v1 = min(v0, freeform.DownRound(w.CV-r)), max(v1, proofbound.UpRound(w.CV+r))
	} else {
		slack = proofbound.AbsSumUpper(slack, proofbound.WalkEndBoundAllow(w.StartBound), proofbound.WalkEndBoundAllow(w.EndBound))
	}
	a, b := e.Canon(u0, v0, min(z0, z1)), e.Canon(u1, v1, max(z0, z1))
	for k := range 3 {
		lo, hi := min(a[k], b[k]), max(a[k], b[k])
		if slack > 0 {
			lo, hi = freeform.DownRound(lo-slack), proofbound.UpRound(hi+slack)
		}
		x.lo[k], x.hi[k] = min(x.lo[k], lo), max(x.hi[k], hi)
	}
}

// clear proves that everything inside the box stays off the bevels. A bevel
// cuts away the points whose distances to its two box sides add to less than
// D, so a face inside the box is clear where, for every two axes, its box's
// distances to the nearest box sides add to more than D. The condition is
// linear in each pair, so it also covers every patch a loop band spans
// between two contours that satisfy it.
func (bv BoxBevel) clear(ctx context.Context, bp Payload, btopo *Topology) error {
	side := map[int]bool{}
	for _, sides := range bv.Faces {
		side[sides[0]], side[sides[1]] = true, true
	}
	for fi, f := range bp.Faces {
		if err := ctx.Err(); err != nil {
			return err
		}
		e := btopo.Embeds[fi]
		if !f.Planar() {
			x := newBevelExtent()
			x.include(e, btopo.Walls[fi], f.Z0, f.Z1, proofbound.AbsSumUpper(f.Delta, f.Z0Delta, f.Z1Delta))
			if err := bv.admit(x, f.Role); err != nil {
				return err
			}
			continue
		}
		loops := btopo.Planar[fi]
		if side[fi] {
			loops = loops[1:] // the outer loop is the bevels' own
		}
		for _, loop := range loops {
			x := newBevelExtent()
			for _, w := range loop {
				x.include(e, w, f.Z0, f.Z0, proofbound.AbsSumUpper(f.Delta, f.Z0Delta))
			}
			if err := bv.admit(x, f.Role); err != nil {
				return err
			}
		}
	}
	work := freeform.NewFreeformWork()
	for _, b := range bp.LoopBands {
		f := bp.Faces[b.Face]
		sideZ, sideDelta := b.SideLevel(f)
		x := newBevelExtent()
		for _, seg := range b.Orig.Segments {
			w, err := boundarywalk.WalkOf(seg, work)
			if err != nil {
				return err
			}
			x.include(btopo.Embeds[b.Face], w, f.Z0, sideZ, proofbound.AbsSumUpper(f.Delta, f.Z0Delta, sideDelta))
		}
		if err := bv.admit(x, f.Role); err != nil {
			return err
		}
	}
	return nil
}

// admit refuses an extent that leaves the box or reaches a bevel.
func (bv BoxBevel) admit(x bevelExtent, role string) error {
	var gap [3]float64
	for k, levels := range bv.Box {
		if x.lo[k] < levels[0] || x.hi[k] > levels[1] {
			return fmt.Errorf(`%w: brep face %s reaches outside the box whose outer edges are chamfered`, decaderr.ErrUnsupported, role)
		}
		gap[k] = freeform.DownRound(min(x.lo[k]-levels[0], levels[1]-x.hi[k]))
	}
	for k := range 3 {
		if !(freeform.DownRound(gap[k]+gap[(k+1)%3]) > bv.D) {
			return fmt.Errorf(`%w: brep face %s reaches the chamfer of the box's outer edges`, decaderr.ErrUnsupported, role)
		}
	}
	return nil
}

// bevelEdge is one edge of a bevel and the reference point it starts at.
type bevelEdge struct {
	edge *topo.Edge
	from [3]float64
}

// boxBevelEdges builds the 24 edges the box faces share with the bevels and
// the 24 seams between two bevels, from a box face's corner to the point
// where three bevels meet.
func boxBevelEdges(alloc topo.Alloc, bp Payload, btopo *Topology, placeVertex func(c [3]float64, faceDelta, levelDelta, endAllow float64) *topo.Vertex, out *openSet) error {
	bv := bp.BoxBevel
	out.bevel = make(map[brepgeom.EdgeKey]bevelEdge, 48)
	for _, sides := range bv.Faces {
		for _, fi := range sides {
			view := bp.Faces[fi].View(bp.Xform)
			for _, ui := range btopo.FaceUses[fi] {
				u := btopo.Uses[ui]
				if u.Loop != 0 {
					continue
				}
				edge, err := bandEdge(alloc, view, u.Walk, false, placeVertex(u.DirFrom, 0, 0, 0), placeVertex(u.DirTo, 0, 0, 0))
				if err != nil {
					return err
				}
				out.coedge[ui] = topo.CoEdge{Edge: edge, Forward: true}
				out.bevel[u.Key] = bevelEdge{edge: edge, from: u.DirFrom}
			}
		}
	}
	for corner := range 8 {
		side := [3]int{corner & 1, corner >> 1 & 1, corner >> 2}
		var tip [3]float64
		for k := range 3 {
			tip[k] = bv.at(k, side[k], bv.D/2)
		}
		end := placeVertex(tip, 0, 0, 0)
		for axis := range 3 {
			var from [3]float64
			for k := range 3 {
				from[k] = bv.at(k, side[k], bv.D)
			}
			from[axis] = bv.Box[axis][side[axis]]
			seam, _, err := capblend.SlantEdge(alloc, nil, sectionrecord.Point2{U: from[0], V: from[1]}, placeVertex(from, 0, 0, 0), end,
				tip[0], tip[1], from[2], tip[2], 0, 0, survey2d.SideWalk{}, survey2d.SideWalk{}, capblend.Setback{}, true)
			if err != nil {
				return err
			}
			out.bevel[brepgeom.LineKey(from, tip)] = bevelEdge{edge: seam, from: from}
		}
	}
	return nil
}

// attachBoxBevel builds the twelve bevels on the edges boxBevelEdges made and
// reads their exact terms in the body's sums.
func attachBoxBevel(ctx context.Context, alloc topo.Alloc, body *topo.Body, ref provenance.Producer, bp Payload, open openSet) ([]*topo.Face, bandMass, error) {
	mass := zeroBandMass()
	walls, err := bp.bevelWalls()
	if err != nil {
		return nil, bandMass{}, err
	}
	var faces []*topo.Face
	for i, patch := range bp.BoxBevel.Patches() {
		if err := ctx.Err(); err != nil {
			return nil, bandMass{}, err
		}
		p := patch.Points
		loop := topobuild.NewLoop(alloc, topo.Loop{Outer: true})
		for k, from := range p {
			be, ok := open.bevel[brepgeom.LineKey(from, p[(k+1)%len(p)])]
			if !ok {
				return nil, bandMass{}, fmt.Errorf(`%w: bevel %s has no edge along one of its sides`, decaderr.ErrUnsupported, patch.Role)
			}
			loop.CoEdges = append(loop.CoEdges, topo.CoEdge{Edge: be.edge, Forward: be.from == from})
		}
		plane, record, err := walls[i].tag()
		if err != nil {
			return nil, bandMass{}, err
		}
		areaIv, vol3, moments, err := partialchamfer.PolygonMass(p[:])
		if err != nil {
			return nil, bandMass{}, err
		}
		area, areaBound := heldOf(areaIv)
		face := topobuild.NewFace(alloc, topo.Face{Area: area, AreaBound: areaBound, Surface: plane, NormalRecord: record,
			Origins: []provenance.Ref{{Producer: ref, Role: patch.Role}}, Body: body, Loops: []*topo.Loop{loop}})
		walls[i].view.StateWallPlane(face, []sectionrecord.CurveSegment{walls[i].line}, []int{0})
		for _, ce := range loop.CoEdges {
			ce.Edge.Faces = append(ce.Edge.Faces, face)
		}
		faces = append(faces, face)
		mass.add(bandMass{vol3: proofbound.PointInterval(vol3), area: proofbound.MeasuredScalar(area, areaBound),
			moments: [3]proofbound.RatInterval{proofbound.PointInterval(moments[0]), proofbound.PointInterval(moments[1]), proofbound.PointInterval(moments[2])}})
	}
	return faces, mass, nil
}

// bevelWall is a bevel as a wall swept along its own axis: its line, with the material on the left, in the frame of the
// box face across that axis.
type bevelWall struct {
	view prismrecord.Payload
	line sectionrecord.LineSeg
}

// bevelWalls lists the bevels as walls, in the order of Patches.
func (bp Payload) bevelWalls() ([]bevelWall, error) {
	embeds, err := Embeds(bp.Faces)
	if err != nil {
		return nil, err
	}
	var out []bevelWall
	for _, patch := range bp.BoxBevel.Patches() {
		fi := bp.BoxBevel.Faces[patch.Axis][1]
		var outward [3]float64
		for i, side := range patch.Side {
			outward[(patch.Axis+1+i)%3] = float64(2*side - 1)
		}
		// Corners 0 and 2 are the two ends of the bevel's width at one end of its length.
		n, a, b := embeds[fi].Local(outward), embeds[fi].Local(patch.Points[0]), embeds[fi].Local(patch.Points[2])
		if (b[0]-a[0])*-n[1]+(b[1]-a[1])*n[0] < 0 {
			a, b = b, a
		}
		out = append(out, bevelWall{
			view: prismrecord.Payload{Frame: bp.Faces[fi].Frame, Xform: bp.Xform, Z0: a[2]},
			line: sectionrecord.LineSeg{Start: sectionrecord.Point2{U: a[0], V: a[1]}, End: sectionrecord.Point2{U: b[0], V: b[1]}, TEnd: 1},
		})
	}
	return out, nil
}

// tag is the wall's plane facing out, with the record that bounds its normal. Its directions come from the recorded line
// and the sweep: placed corners are rounded, and far from the origin they name another direction.
func (w bevelWall) tag() (surfacegeom.Plane, *topo.NormalRef, error) {
	du, dv := w.line.End.U-w.line.Start.U, w.line.End.V-w.line.Start.V
	if w.view.Reflected() {
		du, dv = -du, -dv
	}
	frame, err := r3.NewFrame(w.view.Point(w.line.Start.U, w.line.Start.V, w.view.Z0), w.view.Dir(du, dv, 0), w.view.Dir(0, 0, 1))
	if err != nil {
		return surfacegeom.Plane{}, nil, fmt.Errorf(`%w: a bevel has no plane: %s`, decaderr.ErrDegenerate, err)
	}
	plane := surfacegeom.Plane{Frame: frame}
	return plane, topo.RefNormalRecord(w.view.NewWallLift().Record(plane, []sectionrecord.CurveSegment{w.line}, []int{0}, nil)), nil
}

// tips is a prism whose eight corners are the points where three bevels meet,
// the only corners of the bevels no face of the record holds.
func (bv BoxBevel) tips(bp Payload) prismrecord.Payload {
	half := bv.D / 2
	corner := func(su, sv int) sectionrecord.Point2 {
		return sectionrecord.Point2{U: bv.at(0, su, half), V: bv.at(1, sv, half)}
	}
	line := func(a, b sectionrecord.Point2) sectionrecord.CurveSegment {
		return sectionrecord.LineSeg{Start: a, End: b, TEnd: 1}
	}
	view := bp.RefView()
	view.Z0, view.Z1 = bv.at(2, 0, half), bv.at(2, 1, half)
	view.Profile = momentinput.Profile{Outer: sectionrecord.LoopRecord{Segments: []sectionrecord.CurveSegment{
		line(corner(0, 0), corner(1, 0)), line(corner(1, 0), corner(1, 1)),
		line(corner(1, 1), corner(0, 1)), line(corner(0, 1), corner(0, 0)),
	}}}
	return view
}

// BevelPull is a bevel's role beside the wall that has its normal.
type BevelPull struct {
	Role string
	Face brepgeom.PullFace
}

// BevelPulls states each bevel as a wall swept along its own axis, for a survey of outward normals.
func (bp Payload) BevelPulls() ([]BevelPull, error) {
	if bp.BoxBevel == nil {
		return nil, nil
	}
	walls, err := bp.bevelWalls()
	if err != nil {
		return nil, err
	}
	out := make([]BevelPull, len(walls))
	for i, patch := range bp.BoxBevel.Patches() {
		out[i] = BevelPull{Role: patch.Role, Face: brepgeom.PullFace{Frame: walls[i].view.Frame, Transform: bp.Xform, Wall: walls[i].line}}
	}
	return out, nil
}

// HasPatches reports whether the body has faces that are no face of the
// record: a loop band's, a stacked shell's or a bevelled box's.
func (bp Payload) HasPatches() bool {
	return len(bp.LoopBands) != 0 || bp.BossShell != nil || bp.PocketShell != nil || bp.BoxBevel != nil
}
