package meshbool

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// CloseArea bounds the area of the facets of bmA and of bmB whose place inside
// or outside the other true body the held facets do not show
// (agent-docs/evaluator-design.md §9 "Area from the operands").
//
// boundA and boundB hold each facet's bound; a negative one leaves the facet
// out. Move both held boundaries to their true ones along straight lines. A
// point of facet i changes sides only when it meets the other boundary on the
// way, so it starts within boundA[i]+boundB[j] of some facet j. CloseArea sums
// the part of each facet that close to each facet of the other mesh, and no
// facet counts with more than its own area. It reads no crossing of the held
// facets, so it holds where they show none.
//
// A facet whose true piece lies in a plane on record moves along that plane, and
// off it only as far as its corners and its true piece lie off it (facetMove). Two points that meet on the way differ, along the normal of
// either facet, by no more than both moves along that normal, so the slab about
// each facet's plane is only that wide. An exact tool face that crosses such a
// planar face square counts nothing: the planar face still lies in its plane.
//
// A facet whose true piece lies on a cylinder on record moves outward from its
// own plane by its bound at most, and inward only a little (cylinderSide): its
// held points lie inside the cylinder and its true points on it. The slab about
// such a facet's plane is that much narrower on the inner side.
//
// A pair that separatedSourcePlanes proves apart counts nothing. The held and
// the true piece of each facet then lie in one open half-space, the other
// facet's in the opposite one, so no line between a facet's own held and true
// points leaves its half-space and the two never meet.
func CloseArea(ctx context.Context, bmA, bmB *BoolMesh, boundA, boundB []float64) (float64, error) {
	return CloseAreaShifted(ctx, bmA, bmB, boundA, boundB, Shifted{})
}

// Shifted says how the second mesh of CloseAreaShifted lies off its operand: by
// at most Shift, for the operation Op. MovedPlanes says that the planes its
// SourcePlaneOf names are the exact images of the operand's planes under a move
// that keeps every normal (boolshift.MovedPlanes); without it no pair is read
// as two parallel sheets.
//
// Unmoved names the operand's own plane for a facet, before the move. With it a
// pair of sheets of which Op keeps both or none is read too, where the planes
// show that the move did not change which (staysOnItsSide).
type Shifted struct {
	Shift       float64
	Op          OperationKind
	MovedPlanes bool
	Unmoved     func(facet int) (SourcePlane, bool)
}

// CloseAreaShifted is CloseArea for a second mesh that lies off its operand by
// at most shift in any direction, with the true body of bmB being that operand.
// boundB holds the shift already. The planes on record for bmB are the shifted
// ones, so a planar facet of bmB moves off its plane by shift more, and a pair
// counts as apart only when its planes prove a gap wider by shift.
//
// Two flat facets in parallel planes may pass through one another on the way.
// Where by.Op keeps one of the two sheets on either side of that meeting
// (keepsOneSheet), the kept area does not change with it, so such a pair counts
// only the parts within reach of an edge of the other facet (edgeParts), where
// a sheet may end.
func CloseAreaShifted(ctx context.Context, bmA, bmB *BoolMesh, boundA, boundB []float64, by Shifted) (float64, error) {
	shift := by.Shift
	index, err := bmB.pairCover(ctx)
	if err != nil {
		return 0, err
	}
	widest := 0.0
	for _, b := range boundB {
		widest = max(widest, b)
	}
	scan := newFacetCoverScan(index)
	sheetsA, sheetsB := newSheetReader(bmA, false), newSheetReader(bmB, true)
	regions := make([]*closeRegion, len(bmB.Tris))
	closeB := make([]float64, len(bmB.Tris))
	total := 0.0
	budget := proofbound.NewWorkBudget(ctx)
	var near []int
	for i, bound := range boundA {
		if i%64 == 0 {
			if err := ctx.Err(); err != nil {
				return 0, err
			}
		}
		if bound < 0 {
			continue
		}
		ta := TriCorners(bmA, i)
		near, err = scan.appendNear(near[:0], ta, bmA.Boxes[i], proofbound.AbsSumUpper(bound, widest), ctx.Err)
		if err != nil {
			return 0, err
		}
		if len(near) == 0 {
			continue
		}
		regionA := newCloseRegion(ta)
		regionA.move = newFacetMove(bmA, i, bound)
		regionA.cylinderSide(bmA, i)
		closeA := 0.0
		for n, j := range near {
			if n%4096 == 4095 {
				if err := ctx.Err(); err != nil {
					return 0, err
				}
			}
			if boundB[j] < 0 {
				continue
			}
			reach := proofbound.AbsSumUpper(bound, boundB[j])
			if reach == 0 && bmA.exact(i) && bmB.exact(j) {
				// Each facet is its own true piece (BoolMesh.Exact), so neither
				// moves and no point of one meets the other on its way.
				continue
			}
			if !BoxesWithin(bmA.Boxes[i], bmB.Boxes[j], reach*(1+0x1p-20)) {
				continue
			}
			if regions[j] == nil {
				region := newCloseRegion(TriCorners(bmB, j))
				region.move = newFacetMove(bmB, j, boundB[j])
				if shift > 0 && region.move.flat {
					region.move.off = proofbound.AbsSumUpper(region.move.off, shift)
				}
				if shift == 0 {
					// cylinderSide reads where the facet's true piece lies from the
					// cylinder on record; that reading has no proof for a shifted facet.
					region.cylinderSide(bmB, j)
				}
				regions[j] = &region
			}
			regionB := regions[j]
			// Either facet outside the other's region proves the two farther
			// apart than reach, so neither has a close part.
			if regionB.misses(&ta, reach) || regionA.misses(&regionB.tri, reach) {
				continue
			}
			partA := regionB.partArea(&ta, reach, regionB.across(&regionA.move, reach))
			partB := regionA.partArea(&regionB.tri, reach, regionA.across(&regionB.move, reach))
			if partA == 0 && partB == 0 {
				continue
			}
			if shift > 0 && by.MovedPlanes {
				if tilt, one := keepsOneSheet(sheetsA, i, sheetsB, j, by); one {
					partA = min(partA, proofbound.AbsSumUpper(sheetsB.edgeParts(j, &ta, reach), proofbound.ProductUpper(tilt, partA)))
					partB = min(partB, proofbound.AbsSumUpper(sheetsA.edgeParts(i, &regionB.tri, reach), proofbound.ProductUpper(tilt, partB)))
					if partA == 0 && partB == 0 {
						continue
					}
				}
			}
			apart, err := separatedSourcePlanesBy(budget, bmA, []int{i}, bmB, []int{j}, shift)
			if err != nil {
				return 0, err
			}
			if apart {
				continue
			}
			closeA = proofbound.AbsSumUpper(closeA, partA)
			closeB[j] = proofbound.AbsSumUpper(closeB[j], partB)
		}
		total = proofbound.AbsSumUpper(total, min(closeA, polygonAreaUpper(ta[:])))
	}
	for j, c := range closeB {
		if c > 0 {
			total = proofbound.AbsSumUpper(total, min(c, polygonAreaUpper(regions[j].tri[:])))
		}
	}
	return total, nil
}

// keepsOneSheet reports whether facet i of ma and facet j of mb, the shifted
// mesh, are flat sheets (flatSheet) whose kept area a meeting of the two does
// not change by more than the factor tilt, the sine of the angle between their
// planes. tilt is zero for parallel planes and at most sheetTilt.
//
// Take the outward normal of facet i as up. With both facets facing up, the one
// in front is outside the other body and the one behind inside it: a union keeps
// the front one and a common part the back one. With facet j facing down, either
// both are outside the other body or both inside; a cut keeps facet i in the
// first case and facet j in the second. Those kinds keep exactly one sheet over
// each point of the ground both cover, whichever is in front there, and the two
// kept parts meet along the line where the planes cross, with no wall between.
// One sheet over a piece of ground has the area of the other times the cosine
// of the angle or its inverse, which differs from 1 by less than the sine for
// the angles sheetTilt admits.
//
// The other kinds keep both sheets on one side and none on the other
// (keepsBoth), so they count in full unless the planes are parallel and
// staysOnItsSide shows that the move changed nothing.
func keepsOneSheet(ma *sheetReader, i int, mb *sheetReader, j int, by Shifted) (tilt float64, ok bool) {
	a, ok := ma.sheet(i)
	if !ok {
		return 0, false
	}
	b, ok := mb.sheet(j)
	if !ok {
		return 0, false
	}
	way := facing(a.plane.n, b.plane.n)
	if way == 0 {
		if tilt = a.plane.sine(b.plane); !(tilt <= sheetTilt) {
			return 0, false
		}
		way = proof.DyCmp(proof.DvDot(a.plane.n, b.plane.n), proof.DyZero())
		return tilt, way == 1 && by.Op != OpCut || way == -1 && by.Op == OpCut
	}
	if way == 1 && by.Op != OpCut || way == -1 && by.Op == OpCut {
		return 0, true
	}
	return 0, a.exact && b.exact && staysOnItsSide(ma.bm, i, a.plane.n, mb.bm, j, way, by)
}

// sheetTilt is the largest sine of the angle between two sheets that
// keepsOneSheet reads as one. Below it 1/cos - 1 is less than the sine.
const sheetTilt = 0x1p-20

// keepsBoth reports whether op keeps both of two parallel sheets, and not
// neither, when facet j's sheet lies on side above facet i's, counted along the
// outward normal of facet i: 1 above, -1 below. way is their facing.
//
// A cut of two sheets that face one way leaves a skin between them when the
// tool's sheet lies below, inside the body. A union of two that face opposite
// ways keeps both while a gap parts them, above. A common part of two such
// keeps both where the bodies overlap, below.
func keepsBoth(op OperationKind, way, side int) bool {
	switch {
	case op == OpCut && way == 1, op == OpIntersect && way == -1:
		return side < 0
	case op == OpUnion && way == -1:
		return side > 0
	}
	return false
}

// staysOnItsSide reports whether the held sheet of facet j and the sheet of its
// operand before the move give the same count of kept sheets against facet i,
// with none between: both lie strictly on one side of facet i's plane, or the
// operand's sheet lies exactly in that plane and the held one on the side that
// keeps neither. Two sheets in one plane bound nothing between them, so the
// result has neither there, as on that side. On the straight way between the two
// places the sheet does not pass facet i's plane before its end.
func staysOnItsSide(ma *BoolMesh, i int, na proof.DyV3, mb *BoolMesh, j, way int, by Shifted) bool {
	if by.Unmoved == nil {
		return false
	}
	own, ok := by.Unmoved(j)
	if !ok || own.delta != 0 || facing(na, own.plane.n) == 0 {
		return false
	}
	at := proof.DyVec(TriCorners(ma, i)[0])
	held := proof.DvDot(na, proof.DvSub(proof.DyVec(TriCorners(mb, j)[0]), at)).Sign()
	true0 := proof.DvDot(na, proof.DvSub(own.plane.o, at)).Sign()
	if held == 0 {
		return false
	}
	return true0 == held || true0 == 0 && !keepsBoth(by.Op, way, held)
}

// sheet is the plane of a flat sheet: the true piece of its facet lies in
// plane, or in a plane parallel to it when face is set. exact says that the
// true piece lies in plane itself and so do the facet's held corners.
type sheet struct {
	plane slabPlane
	face  *topo.Face
	exact bool
}

// flatSheet names the plane the true piece of facet f lies in: the plane
// truePlane names with no distance, or a plane parallel to the one SheetOf
// names. For a moved mesh the first must be the one SourcePlaneOf names, the
// exact image of the operand's plane, and not a plane read from held corners.
func (bm *BoolMesh) flatSheet(f int, moved bool) (sheet, bool) {
	plane, named := slabPlane{}, false
	if moved {
		if bm.SourcePlaneOf != nil {
			if source, ok := bm.SourcePlaneOf(f); ok && source.delta == 0 {
				plane, named = source.plane, true
			}
		}
	} else if at, delta, ok := bm.truePlane(f); ok && delta == 0 {
		plane, named = at, true
	}
	if !named {
		if bm.SheetOf == nil {
			return sheet{}, false
		}
		source, face, ok := bm.SheetOf(f)
		return sheet{plane: source.plane, face: face}, ok && face != nil
	}
	out := sheet{plane: plane, exact: true}
	for _, v := range TriCorners(bm, f) {
		out.exact = out.exact && plane.along(v).IsZero()
	}
	return out, true
}

// facing is 1 when the exact normals a and b are parallel and point one way, -1
// when they are parallel and point opposite ways, and 0 otherwise.
func facing(a, b proof.DyV3) int {
	for _, c := range proof.DvCross(a, b) {
		if !c.IsZero() {
			return 0
		}
	}
	return proof.DyCmp(proof.DvDot(a, b), proof.DyZero())
}

// sheetReader reads the sheets of one mesh for a CloseAreaShifted call, each facet's once, and for each of its edges
// once whether the sheet ends there. It holds nothing until the first facet is read, so a call that charges no pair
// of sheets pays nothing for it.
type sheetReader struct {
	bm    *BoolMesh
	moved bool
	at    []sheet
	// read is 1 for a facet that is no sheet and 2 for one that is; ends is 1 for an edge where the sheet goes on and
	// 2 for one where it ends. Zero is not read yet.
	read []uint8
	ends [][3]uint8
}

func newSheetReader(bm *BoolMesh, moved bool) *sheetReader {
	return &sheetReader{bm: bm, moved: moved}
}

// sheet is flatSheet of facet f.
func (r *sheetReader) sheet(f int) (sheet, bool) {
	if r.read == nil {
		n := len(r.bm.Tris)
		r.at, r.read, r.ends = make([]sheet, n), make([]uint8, n), make([][3]uint8, n)
	}
	if r.read[f] == 0 {
		r.read[f] = 1
		if at, ok := r.bm.flatSheet(f, r.moved); ok {
			r.at[f], r.read[f] = at, 2
		}
	}
	return r.at[f], r.read[f] == 2
}

// edgeParts bounds the area of the part of t within reach of an edge of facet f
// where its flat sheet ends. The sheet goes on across an edge whose other
// facet is a flat sheet in the same plane that faces the same way.
func (r *sheetReader) edgeParts(f int, t *[3]r3.Vec, reach float64) float64 {
	of := TriCorners(r.bm, f)
	total := 0.0
	if _, flat := r.sheet(f); !flat {
		for k := range of {
			edge := newCloseRegion([3]r3.Vec{of[k], of[(k+1)%3], of[(k+1)%3]})
			total = proofbound.AbsSumUpper(total, edge.partArea(t, reach, [2]float64{reach, reach}))
		}
		return total
	}
	for k := range of {
		if r.ends[f][k] == 0 {
			r.ends[f][k] = 2
			if own, flat := r.sheet(f); flat && r.sheetGoesOn(f, k, own) {
				r.ends[f][k] = 1
			}
		}
		if r.ends[f][k] == 1 {
			continue
		}
		edge := newCloseRegion([3]r3.Vec{of[k], of[(k+1)%3], of[(k+1)%3]})
		total = proofbound.AbsSumUpper(total, edge.partArea(t, reach, [2]float64{reach, reach}))
	}
	return total
}

// sheetGoesOn reports whether the facet across edge k of facet f, whose sheet
// is own, is a flat sheet in the same plane that faces the same way: a facet of
// the same face, or one whose named plane is own's.
func (r *sheetReader) sheetGoesOn(f, k int, own sheet) bool {
	if r.bm.Owner == nil {
		return false
	}
	g, ok := r.bm.TwinFacet(f, k)
	if !ok {
		return false
	}
	other, ok := r.sheet(g)
	if !ok || facing(own.plane.n, other.plane.n) != 1 {
		return false
	}
	if own.face != nil || other.face != nil {
		return own.face == other.face
	}
	return proof.DvDot(own.plane.n, proof.DvSub(other.plane.o, own.plane.o)).IsZero()
}

// exact reports whether facet f is its own true piece (Exact).
func (m *BoolMesh) exact(f int) bool {
	return f < len(m.Exact) && m.Exact[f]
}

// facetMove bounds how far a point of a facet moves on its way to its true
// point: by bound at most. With flat set the facet's true piece lies in a plane
// with unit normal n (truePlane), and off is how far the corners plus how far
// the true piece lie from it, so the move has at most off along n.
type facetMove struct {
	n          r3.Vec
	bound, off float64
	flat       bool
}

func newFacetMove(bm *BoolMesh, f int, bound float64) facetMove {
	out := facetMove{bound: bound}
	plane, delta, ok := bm.truePlane(f)
	if !ok {
		return out
	}
	if out.n, out.flat = dyadicVec(plane.n).Normalize(); out.flat {
		out.off = proofbound.AbsSumUpper(plane.farthest(bm, f), delta)
	}
	return out
}

// along bounds the move along the unit vector d: its part along n times the
// cosine of n and d, and its part across n, at most bound, times their sine.
// The 2⁻⁴⁰ cover the rounding of n, of d and of the sine.
func (m *facetMove) along(d r3.Vec) float64 {
	if !m.flat {
		return m.bound
	}
	return min(m.bound, proofbound.AbsSumUpper(proofbound.ProductUpper(m.off, 1+0x1p-40),
		proofbound.ProductUpper(m.bound, m.n.Cross(d).Len()+0x1p-40)))
}

// closeRegion holds the half-spaces that every point within a reach of a
// triangle lies in, once each is moved out by the reach: the slab about its
// plane, and for each edge the side of the edge's line the triangle is on.
//
// The readings run in floats, on differences from the corner with the largest
// sine, opposite the longest edge. Each difference carries a relative rounding
// of 2⁻⁵³, and the normal turns by a few of those over that sine, so a plane is
// off by a few times 2⁻⁵³ of the lengths read over the sine. pad widens the
// reach by 2⁻⁴⁰ of that quotient. A triangle with no usable normal has no
// planes and holds every point.
//
// The quotient grows without limit as the sine falls, so a needle, a triangle
// whose largest sine is at most needleSine, takes the box about its longest edge
// that holds its corners instead. Its six planes need no normal of the triangle.
type closeRegion struct {
	tri [3]r3.Vec
	// move is how the region's facet moves. normal is the unit normal of the
	// two planes of the slab, which come first, or zero where the region has
	// no slab.
	move   facetMove
	normal r3.Vec
	// inner bounds the move of the region's facet against side·normal, where
	// side is 1 or -1 (cylinderSide). side is 0 where no such bound is known.
	inner, side float64
	origin      r3.Vec
	// planes[k] holds a point p where planes[k].n·(p-origin) is at most
	// planes[k].d plus the reach. No plane has a zero normal.
	planes [6]struct {
		n r3.Vec
		d float64
	}
	count int
	size  float64
	sine  float64
}

func newCloseRegion(o [3]r3.Vec) closeRegion {
	out := closeRegion{tri: o}
	var e1, e2 r3.Vec
	for k := range o {
		u, v := o[(k+1)%3].Sub(o[k]), o[(k+2)%3].Sub(o[k])
		if s := u.Cross(v).Len() / (u.Len() * v.Len()); s > out.sine {
			out.origin, e1, e2, out.sine = o[k], u, v, s
		}
	}
	add := func(n r3.Vec, d float64) {
		out.planes[out.count].n, out.planes[out.count].d = n, d
		out.count++
	}
	if !(out.sine > needleSine) {
		out.boxNeedle(add)
		return out
	}
	n, ok := e1.Cross(e2).Normalize()
	if !ok {
		return out
	}
	out.size, out.normal = e1.Len()+e2.Len(), n
	add(n, 0)
	add(n.Scale(-1), 0)
	for _, e := range [3][2]r3.Vec{{{}, e1}, {e1, e2}, {e2, {}}} {
		if side, ok := e[1].Sub(e[0]).Cross(n).Normalize(); ok {
			add(side, side.Dot(e[0]))
		}
	}
	return out
}

// needleSine is the largest sine at which a facet reads as a needle.
const needleSine = 0x1p-20

// boxNeedle adds the planes of the box about the longest edge of the region's
// triangle. The box holds the corners and so the triangle, whatever the rounding
// of its axes. With no edge longer than zero it adds none.
func (c *closeRegion) boxNeedle(add func(r3.Vec, float64)) {
	var long r3.Vec
	for k, p := range c.tri {
		if e := c.tri[(k+1)%3].Sub(p); e.Len() > long.Len() {
			c.origin, long = p, e
		}
	}
	along, ok := long.Normalize()
	if !ok {
		return
	}
	// The coordinate axis farthest from the edge gives a side of a usable length.
	axis := r3.Vec{X: 1}
	if x, y, z := math.Abs(along.X), math.Abs(along.Y), math.Abs(along.Z); y <= x && y <= z {
		axis = r3.Vec{Y: 1}
	} else if z <= x && z <= y {
		axis = r3.Vec{Z: 1}
	}
	side, ok := along.Cross(axis).Normalize()
	if !ok {
		return
	}
	for _, n := range [3]r3.Vec{along, side, along.Cross(side)} {
		lo, hi := 0.0, 0.0
		for _, p := range c.tri {
			at := n.Dot(p.Sub(c.origin))
			lo, hi = min(lo, at), max(hi, at)
		}
		add(n, hi)
		add(n.Scale(-1), -lo)
	}
	// Every reading runs on unit axes, so its rounding has no small divisor.
	c.size, c.sine = long.Len(), 1
}

// across is the slab about the region's plane that holds every point of the
// other facet, which moves as other does, that can meet a point of the region's
// facet on the way. It reaches across[0] along the slab's normal and across[1]
// against it: at most reach, and at most what both moves have that way.
func (c *closeRegion) across(other *facetMove, reach float64) [2]float64 {
	if c.normal == (r3.Vec{}) {
		return [2]float64{reach, reach}
	}
	theirs := other.along(c.normal)
	wide := min(reach, proofbound.AbsSumUpper(c.move.along(c.normal), theirs))
	out := [2]float64{wide, wide}
	if c.side != 0 {
		// Two points that meet differ against side·normal by the region's own
		// move that way plus the other's.
		k := 0
		if c.side > 0 {
			k = 1
		}
		out[k] = min(wide, proofbound.AbsSumUpper(c.inner, theirs))
	}
	return out
}

// cylinderSide sets inner and side for a facet f of bm whose true piece lies on a
// cylinder on record, with every corner on one side of the axis.
//
// Let rho be the distance from the axis, which is convex, and x = q + v the true
// point of a held point q, so that rho(x) is at least R - Delta. With r the unit
// vector away from the axis at x, rho(q) >= rho(x) - r·v. q is a mean of the
// corners, so rho(q) is at most the largest rho of a corner, and
// r·v >= R - Delta - rho(q) >= -(Delta + max rho - R).
// Take d = side·normal, the facet's normal away from the axis, and r(q) the unit
// vector away from the axis at q. d·P(q), with P the part of q across the axis,
// is linear in q, so it is at least its least value m over the corners, and
// d·r(q) >= m / max rho = c. Then |d - r(q)| <= sqrt(2(1 - c)), and r turns by
// at most 2|v|/(R - Delta) from q to x. So
// d·v >= r·v - |d - r||v| >= -(Delta + max rho - R) - bound·(sqrt(2(1-c)) + 2·bound/(R-Delta)).
// The 2⁻⁴⁰ of the lengths read cover the rounding.
func (c *closeRegion) cylinderSide(bm *BoolMesh, f int) {
	cyl := bm.surfaceOf(f).Cylinder
	if cyl == nil || c.normal == (r3.Vec{}) {
		return
	}
	axis, ok := cyl.Axis.Normalize()
	room := cyl.Radius - cyl.Delta
	if !ok || !(room > 0) || !(cyl.Delta >= 0) {
		return
	}
	bound := c.move.bound
	least, most, far, size := math.Inf(1), math.Inf(-1), 0.0, cyl.Radius
	for _, p := range c.tri {
		w := p.Sub(cyl.Origin)
		across := w.Sub(axis.Scale(w.Dot(axis)))
		at := c.normal.Dot(across)
		least, most, far = min(least, at), max(most, at), max(far, across.Len())
		size = max(size, w.Len())
	}
	pad := size * 0x1p-40
	side := 1.0
	if most < 0 {
		side, least = -1, -most
	}
	least -= pad
	far += pad
	if !(least > 0) {
		return
	}
	turn := math.Sqrt(2*max(0, 1-least/far)) + 2*bound/room + 0x1p-40
	inner := proofbound.AbsSumUpper(max(0, cyl.Delta+far-cyl.Radius), proofbound.ProductUpper(bound, turn), pad)
	if proofbound.IsNonFinite(inner) {
		return
	}
	c.inner, c.side = inner, side
}

// place is t from the region's origin, and what widens a reach for the rounding
// of every reading of it. ok is false when the region cannot read t.
func (c *closeRegion) place(t *[3]r3.Vec, reach float64) (d [3]r3.Vec, size, pad float64, ok bool) {
	if c.count == 0 {
		return d, 0, 0, false
	}
	for k, p := range t {
		d[k] = p.Sub(c.origin)
		size = max(size, math.Abs(d[k].X)+math.Abs(d[k].Y)+math.Abs(d[k].Z))
	}
	size += c.size
	pad = size * 0x1p-40 / c.sine
	return d, size, pad, !proofbound.IsNonFinite(proofbound.AbsSumUpper(reach, pad))
}

// misses reports whether t lies wholly outside the region widened by reach. It
// is then farther than reach from the region's triangle.
func (c *closeRegion) misses(t *[3]r3.Vec, reach float64) bool {
	d, _, pad, ok := c.place(t, reach)
	if !ok {
		return false
	}
	for _, h := range c.planes[:c.count] {
		limit := h.d + proofbound.AbsSumUpper(reach, pad)
		if h.n.Dot(d[0]) > limit && h.n.Dot(d[1]) > limit && h.n.Dot(d[2]) > limit {
			return true
		}
	}
	return false
}

// partArea bounds the area of the part of t within reach of the region's
// triangle and no farther from its plane than across[0] along the region's
// normal and across[1] against it.
func (c *closeRegion) partArea(t *[3]r3.Vec, reach float64, across [2]float64) float64 {
	d, size, pad, ok := c.place(t, reach)
	if !ok {
		return polygonAreaUpper(t[:])
	}
	// Each clip of a convex polygon adds at most one corner.
	var a, b [3 + len(c.planes)]r3.Vec
	part, spare := append(a[:0], d[:]...), b[:0]
	for k, h := range c.planes[:c.count] {
		wide := proofbound.AbsSumUpper(reach, pad)
		if k < 2 && c.normal != (r3.Vec{}) {
			wide = proofbound.AbsSumUpper(across[k], pad)
		}
		next := clipWithin(spare, part, h.n, h.d+wide)
		part, spare = next, part[:0]
		if len(part) < 3 {
			return 0
		}
	}
	// The corners lie within a few roundings of size of the true ones.
	return proofbound.AbsSumUpper(polygonAreaUpper(part), size*size*0x1p-44)
}

// clipWithin appends to dst the part of the convex polygon poly where n·p is at
// most d.
func clipWithin(dst, poly []r3.Vec, n r3.Vec, d float64) []r3.Vec {
	for k, p := range poly {
		q := poly[(k+1)%len(poly)]
		fp, fq := n.Dot(p)-d, n.Dot(q)-d
		if fp <= 0 {
			dst = append(dst, p)
		}
		if (fp < 0 && fq > 0) || (fp > 0 && fq < 0) {
			dst = append(dst, p.Add(q.Sub(p).Scale(math.Abs(fp)/(math.Abs(fp)+math.Abs(fq)))))
		}
	}
	return dst
}

// polygonAreaUpper bounds the area of the convex polygon poly.
func polygonAreaUpper(poly []r3.Vec) float64 {
	total := 0.0
	for k := 1; k+1 < len(poly); k++ {
		a, b, c := poly[0], poly[k], poly[k+1]
		total = proofbound.AbsSumUpper(total, b.Sub(a).Cross(c.Sub(a)).Len()/2, proofbound.FacetAreaTermSlop(a, b, c))
	}
	return total
}
