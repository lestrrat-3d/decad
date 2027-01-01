package breprecord

import (
	"context"
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/partialchamfer"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/surfacenormal"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// BoxBevel is the simultaneous chamfer of outer edges of a box
// (agent-docs/modify-design.md Part G §4.3d and §4.3e). Six faces of the
// record are the box's planes, and one flat bevel stands on each chamfered
// edge. A box face moves in by D along a chamfered edge of its own, and loses
// a corner where a chamfered edge ends on it. Two bevels that meet are cut
// along their common line. Where three meet, a flat triangle through the three
// box faces' inset corners cuts the corner off, and each bevel ends on one of
// its sides. The bevels and triangles are faces of the body and no face of the
// record. Every other face of the record lies inside the box, clear of them
// (clear).
type BoxBevel struct {
	// Box is the sharp box's two levels along each reference axis.
	Box [3][2]float64
	D   float64
	// Faces is the record face on each box plane, by reference axis and side.
	Faces [3][2]int
	// Named gives each reference axis the axis its bevels' roles name, from 1
	// to 3, negative where that axis runs the other way.
	Named [3]int
	// Edges marks the chamfered box edges, by the reference axis an edge runs
	// along and its box side along each of the two axes after it in cyclic
	// order.
	Edges [3][2][2]bool
}

// AllEdges marks all twelve box edges.
func AllEdges() [3][2][2]bool {
	both := [2][2]bool{{true, true}, {true, true}}
	return [3][2][2]bool{both, both, both}
}

// Full reports whether all twelve box edges are chamfered.
func (bv BoxBevel) Full() bool { return bv.Edges == AllEdges() }

// chamfered reports whether the box edge along axis at the corner on side is
// chamfered.
func (bv BoxBevel) chamfered(axis int, side [3]int) bool {
	return bv.Edges[axis][side[(axis+1)%3]][side[(axis+2)%3]]
}

// tipped reports whether three bevels meet at the corner on side.
func (bv BoxBevel) tipped(side [3]int) bool {
	return bv.chamfered(0, side) && bv.chamfered(1, side) && bv.chamfered(2, side)
}

func boxCorner(corner int) [3]int { return [3]int{corner & 1, corner >> 1 & 1, corner >> 2} }

// BevelPatch is one bevel or corner triangle: its role and its corners in
// reference coordinates, counterclockwise seen from outside.
type BevelPatch struct {
	Role   string
	Points [][3]float64
	// Span is the two ends of the bevel's width at one end of its length: the
	// low end where the bevel's two sides are alike, else the high end.
	Span [2][3]float64
	// Axis is the reference axis the bevel runs along, and Side the box side
	// it lies on along the two axes after it in cyclic order. A corner triangle
	// has neither, and no Span.
	Axis int
	Side [2]int
	// Corner marks the triangle at a box corner where three bevels meet, and At
	// is that corner's side along each axis.
	Corner bool
	At     [3]int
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

// Patches lists the bevels, by axis and then by side, and then the corner
// triangles.
func (bv BoxBevel) Patches() []BevelPatch {
	out := make([]BevelPatch, 0, 20)
	for axis := range 3 {
		b, c := (axis+1)%3, (axis+2)%3
		for sb := range 2 {
			for sc := range 2 {
				if !bv.Edges[axis][sb][sc] {
					continue
				}
				point := func(side int, along, inB, inC float64) [3]float64 {
					var p [3]float64
					p[axis] = bv.at(axis, side, along)
					p[b], p[c] = bv.at(b, sb, inB), bv.at(c, sc, inC)
					return p
				}
				// An end of the bevel reaches the box plane on a side whose
				// own edge at that corner stays sharp.
				end := func(side int) (onB, onC [3]float64) {
					var at [3]int
					at[axis], at[b], at[c] = side, sb, sc
					var alongB, alongC float64
					if bv.chamfered(c, at) {
						alongB = bv.D
					}
					if bv.chamfered(b, at) {
						alongC = bv.D
					}
					return point(side, alongB, 0, bv.D), point(side, alongC, bv.D, 0)
				}
				onB0, onC0 := end(0)
				onB1, onC1 := end(1)
				points := [][3]float64{onB0, onC0, onC1, onB1}
				span := [2][3]float64{onB0, onC0}
				if sb != sc {
					slices.Reverse(points)
					span = [2][3]float64{onB1, onC1}
				}
				out = append(out, BevelPatch{Role: bv.role(axis, sb, sc), Axis: axis, Side: [2]int{sb, sc},
					Points: points, Span: span})
			}
		}
	}
	for corner := range 8 {
		at := boxCorner(corner)
		if !bv.tipped(at) {
			continue
		}
		points := [][3]float64{bv.faceInset(0, at), bv.faceInset(1, at), bv.faceInset(2, at)}
		// The three points in axis order turn counterclockwise seen from
		// outside at a corner with an even number of low sides.
		if (at[0]+at[1]+at[2])%2 == 0 {
			slices.Reverse(points)
		}
		out = append(out, BevelPatch{Role: bv.cornerRole(at), Points: points, Corner: true, At: at})
	}
	return out
}

// faceInset is the corner of the box face across axis at the box corner on at,
// moved in by D along both of that face's axes.
func (bv BoxBevel) faceInset(axis int, at [3]int) [3]float64 {
	var p [3]float64
	for k := range 3 {
		p[k] = bv.at(k, at[k], bv.D)
	}
	p[axis] = bv.Box[axis][at[axis]]
	return p
}

// cornerRole is chamferCorner(side,side,side) over the named axes in order.
func (bv BoxBevel) cornerRole(at [3]int) string {
	var sides [3]int
	for k, side := range at {
		if bv.Named[k] < 0 {
			side = 1 - side
		}
		sides[bv.namedAxis(k)] = side
	}
	return fmt.Sprintf("chamferCorner(%d,%d,%d)", sides[0], sides[1], sides[2])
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
	for axis, levels := range bv.Box {
		for side, level := range levels {
			if !rationalSumEquals(level, inward(side, bv.D), bv.at(axis, side, bv.D)) {
				return false
			}
		}
	}
	return true
}

// BevelSide is one side of a box face's outline, in walk order.
type BevelSide struct {
	From, To [3]float64
	// Bevelled is set where a bevel shares this side. Any other side is the
	// box face's edge with another box face.
	Bevelled bool
}

// Outline is the outer loop of the box face on side of axis.
func (bv BoxBevel) Outline(axis, side int) []BevelSide {
	b, c := (axis+1)%3, (axis+2)%3
	var points [][3]float64
	var bevelled []bool // of the outline's side from each point
	for k, corner := range [4][2]int{{0, 0}, {1, 0}, {1, 1}, {0, 1}} {
		var at [3]int
		at[axis], at[b], at[c] = side, corner[0], corner[1]
		point := func(inB, inC float64) [3]float64 {
			var p [3]float64
			p[axis], p[b], p[c] = bv.Box[axis][side], bv.at(b, corner[0], inB), bv.at(c, corner[1], inC)
			return p
		}
		// The side leaving this corner runs along b from corners 0 and 2, and
		// along c from corners 1 and 3.
		next := b
		if k%2 == 1 {
			next = c
		}
		leaving := bv.chamfered(next, at)
		var inB, inC float64
		if bv.chamfered(c, at) {
			inB = bv.D
		}
		if bv.chamfered(b, at) {
			inC = bv.D
		}
		switch {
		case inB != 0 || inC != 0 || !bv.chamfered(axis, at):
			points, bevelled = append(points, point(inB, inC)), append(bevelled, leaving)
		case next == b: // the side arriving runs along c
			points = append(points, point(0, bv.D), point(bv.D, 0))
			bevelled = append(bevelled, true, leaving)
		default:
			points = append(points, point(bv.D, 0), point(0, bv.D))
			bevelled = append(bevelled, true, leaving)
		}
	}
	out := make([]BevelSide, len(points))
	for i, p := range points {
		out[i] = BevelSide{From: p, To: points[(i+1)%len(points)], Bevelled: bevelled[i]}
	}
	return out
}

// keys refuses a record whose six box faces are not the planes and outlines
// the bevels need, and gives add the sides those faces share with a bevel.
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
			outline := bv.Outline(axis, side)
			if f.Delta != 0 || f.Z0Delta != 0 || e.Axis[2] != axis || sign != float64(2*side-1) ||
				e.Canon(0, 0, f.Z0)[axis] != bv.Box[axis][side] || len(f.Region.Outer.Segments) != len(outline) {
				return fmt.Errorf(`%w: brep face %s is not the bevelled box's side`, decaderr.ErrUnsupported, f.Role)
			}
			want := make(map[brepgeom.EdgeKey]bool, len(outline))
			for _, s := range outline {
				want[brepgeom.LineKey(s.From, s.To)] = s.Bevelled
			}
			for _, seg := range f.Region.Outer.Segments {
				line, ok := seg.(sectionrecord.LineSeg)
				var key brepgeom.EdgeKey
				if ok {
					key = brepgeom.LineKey(e.Canon(line.Start.U, line.Start.V, f.Z0), e.Canon(line.End.U, line.End.V, f.Z0))
				}
				bevelled, found := want[key]
				if !ok || !found {
					return fmt.Errorf(`%w: brep face %s's outline is not the bevelled box side`, decaderr.ErrUnsupported, f.Role)
				}
				delete(want, key)
				if bevelled {
					if _, err := add(e, seg, f.Z0); err != nil {
						return err
					}
				}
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
// between two contours that satisfy it. A corner triangle also cuts away the
// points whose distances to its three box sides add to less than 2D, so at
// each such corner those distances must add to more.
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
	for corner := range 8 {
		at := boxCorner(corner)
		if !bv.tipped(at) {
			continue
		}
		var from [3]float64
		for k, levels := range bv.Box {
			if at[k] == 0 {
				from[k] = freeform.DownRound(x.lo[k] - levels[0])
			} else {
				from[k] = freeform.DownRound(levels[1] - x.hi[k])
			}
		}
		if !(freeform.DownRound(freeform.DownRound(from[0]+from[1])+from[2]) > 2*bv.D) {
			return fmt.Errorf(`%w: brep face %s reaches the chamfer of a corner of the box`, decaderr.ErrUnsupported, role)
		}
	}
	return nil
}

// bevelEdge is one edge of a bevel and the reference point it starts at.
type bevelEdge struct {
	edge *topo.Edge
	from [3]float64
}

// boxBevelEdges builds the edges the box faces share with the bevels and the
// seams between two bevels: where three meet, the sides of the corner
// triangle between the box faces' corners; where two meet, from the sharp box edge to their common box face.
func boxBevelEdges(alloc topo.Alloc, bp Payload, btopo *Topology, placeVertex func(c [3]float64, faceDelta, levelDelta, endAllow float64) *topo.Vertex, out *openSet) error {
	bv := bp.BoxBevel
	out.bevel = make(map[brepgeom.EdgeKey]bevelEdge, 48)
	for _, sides := range bv.Faces {
		for _, fi := range sides {
			view := bp.Faces[fi].View(bp.Xform)
			for _, ui := range btopo.FaceUses[fi] {
				u := btopo.Uses[ui]
				if u.Loop != 0 || btopo.EdgeOf[ui] >= 0 {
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
	seam := func(from, to [3]float64) error {
		edge, _, err := capblend.SlantEdge(alloc, nil, sectionrecord.Point2{U: from[0], V: from[1]}, placeVertex(from, 0, 0, 0), placeVertex(to, 0, 0, 0),
			to[0], to[1], from[2], to[2], 0, 0, survey2d.SideWalk{}, survey2d.SideWalk{}, capblend.Setback{}, true)
		if err != nil {
			return err
		}
		out.bevel[brepgeom.LineKey(from, to)] = bevelEdge{edge: edge, from: from}
		return nil
	}
	for corner := range 8 {
		side := boxCorner(corner)
		var inset [3]float64
		var sharp, count int
		for k := range 3 {
			inset[k] = bv.at(k, side[k], bv.D)
			if bv.chamfered(k, side) {
				count++
			} else {
				sharp = k
			}
		}
		switch count {
		case 3:
			for axis := range 3 {
				if err := seam(bv.faceInset(axis, side), bv.faceInset((axis+1)%3, side)); err != nil {
					return err
				}
			}
		case 2:
			from := inset
			from[sharp] = bv.Box[sharp][side[sharp]]
			to := [3]float64{bv.Box[0][side[0]], bv.Box[1][side[1]], bv.Box[2][side[2]]}
			to[sharp] = inset[sharp]
			if err := seam(from, to); err != nil {
				return err
			}
		}
	}
	return nil
}

// attachBoxBevel builds the bevels on the edges boxBevelEdges made and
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
		var plane surfacegeom.Plane
		var record *topo.NormalRef
		if patch.Corner {
			plane, record, err = bp.cornerTag(patch)
		} else {
			plane, record, err = walls[i].tag()
		}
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
		if !patch.Corner {
			walls[i].view.StateWallPlane(face, []sectionrecord.CurveSegment{walls[i].line}, []int{0})
		}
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

// bevelWalls lists the bevels as walls, in the order of Patches, which puts
// them before the corner triangles.
func (bp Payload) bevelWalls() ([]bevelWall, error) {
	embeds, err := Embeds(bp.Faces)
	if err != nil {
		return nil, err
	}
	var out []bevelWall
	for _, patch := range bp.BoxBevel.Patches() {
		if patch.Corner {
			break
		}
		fi := bp.BoxBevel.Faces[patch.Axis][1]
		var outward [3]float64
		for i, side := range patch.Side {
			outward[(patch.Axis+1+i)%3] = float64(2*side - 1)
		}
		n, a, b := embeds[fi].Local(outward), embeds[fi].Local(patch.Span[0]), embeds[fi].Local(patch.Span[1])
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

// BevelPull is a bevel's or corner triangle's role beside a face that has its normal.
type BevelPull struct {
	Role string
	Face brepgeom.PullFace
	// Turn is how far Face's normal is from the patch's own.
	Turn float64
}

// BevelPulls states each bevel as a wall swept along its own axis, and each corner triangle as a plane, for a survey of
// outward normals.
func (bp Payload) BevelPulls() ([]BevelPull, error) {
	if bp.BoxBevel == nil {
		return nil, nil
	}
	walls, err := bp.bevelWalls()
	if err != nil {
		return nil, err
	}
	patches := bp.BoxBevel.Patches()
	out := make([]BevelPull, len(patches))
	for i, patch := range patches {
		if !patch.Corner {
			out[i] = BevelPull{Role: patch.Role, Face: brepgeom.PullFace{Frame: walls[i].view.Frame, Transform: bp.Xform, Wall: walls[i].line}}
			continue
		}
		// The placement's own rounding is the survey's to allow, so the plane is stated before it.
		unplaced := bp
		unplaced.Xform = r3.Identity()
		plane, record, err := unplaced.cornerTag(patch)
		if err != nil {
			return nil, err
		}
		out[i] = BevelPull{Role: patch.Role, Turn: record.Record().Charge().Turn,
			Face: brepgeom.PullFace{Frame: plane.Frame, Transform: bp.Xform, Planar: true, Outward: true}}
	}
	return out, nil
}

// cornerTurn is the topo.NormalRecord of a corner triangle: how far its plane tag's normal is from the triangle's.
type cornerTurn float64

// Charge is the turn alone.
func (t cornerTurn) Charge() topo.NormalCharge { return topo.NormalCharge{Turn: float64(t)} }

// cornerTag is a corner triangle's plane facing out. The tag is built from placed corners, which are rounded, so its
// record charges how far the tag's normal is from the exact cross product of the triangle's sides under the record's
// frame and placement.
func (bp Payload) cornerTag(patch BevelPatch) (surfacegeom.Plane, *topo.NormalRef, error) {
	view := bp.RefView()
	o, a, b := patch.Points[0], patch.Points[1], patch.Points[2]
	if view.Reflected() {
		a, b = b, a
	}
	at := func(p [3]float64) r3.Vec { return view.Point(p[0], p[1], p[2]) }
	side := func(p [3]float64) r3.Vec { return view.Dir(p[0]-o[0], p[1]-o[1], p[2]-o[2]) }
	frame, err := r3.NewFrame(at(o), side(a), side(b))
	if err != nil {
		return surfacegeom.Plane{}, nil, fmt.Errorf(`%w: a corner triangle has no plane: %s`, decaderr.ErrDegenerate, err)
	}
	basis := view.Xform.Basis()
	var columns [3]proofarith.DyV3
	for k, axis := range [3]r3.Vec{view.Frame.U(), view.Frame.V(), view.Frame.N()} {
		d := proofarith.DyVec(axis)
		columns[k] = proofarith.DvAdd(proofarith.DvAdd(proofarith.DvScale(proofarith.DyVec(basis.EX), d[0]),
			proofarith.DvScale(proofarith.DyVec(basis.EY), d[1])), proofarith.DvScale(proofarith.DyVec(basis.EZ), d[2]))
	}
	exact := func(p [3]float64) proofarith.DyV3 {
		d := proofarith.DvSub(proofarith.DyVec(r3.NewVec(p[0], p[1], p[2])), proofarith.DyVec(r3.NewVec(o[0], o[1], o[2])))
		return proofarith.DvAdd(proofarith.DvAdd(proofarith.DvScale(columns[0], d[0]), proofarith.DvScale(columns[1], d[1])),
			proofarith.DvScale(columns[2], d[2]))
	}
	turn, status := surfacenormal.DirectionAllow(proofarith.DvCross(exact(a), exact(b)), frame.N())
	if status != surfacenormal.Proven {
		return surfacegeom.Plane{}, nil, fmt.Errorf(`%w: a corner triangle's normal has no bound`, decaderr.ErrUnsupported)
	}
	return surfacegeom.Plane{Frame: frame}, topo.RefNormalRecord(cornerTurn(turn)), nil
}

// HasPatches reports whether the body has faces that are no face of the
// record: a loop band's, a stacked shell's or a bevelled box's.
func (bp Payload) HasPatches() bool {
	return len(bp.LoopBands) != 0 || bp.BossShell != nil || bp.PocketShell != nil || bp.BoxBevel != nil
}
