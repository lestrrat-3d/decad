package meshbool

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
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
			if shift > 0 && by.MovedPlanes && keepsOneSheet(bmA, i, bmB, j, by) {
				partA = min(partA, edgeParts(bmB, j, true, &ta, reach))
				partB = min(partB, edgeParts(bmA, i, false, &regionB.tri, reach))
				if partA == 0 && partB == 0 {
					continue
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
// mesh, are flat sheets (flatSheet) in parallel planes whose kept area a meeting
// of the two does not change. The facing is read from the exact normals of the
// two facets.
//
// Take the outward normal of facet i as up. With both facets facing up, the one
// in front is outside the other body and the one behind inside it: a union keeps
// the front one and a common part the back one. With facet j facing down, either
// both are outside the other body or both inside; a cut keeps facet i in the
// first case and facet j in the second. Those kinds keep exactly one sheet
// whichever is in front.
//
// The other kinds keep both sheets on one side and none on the other
// (keepsBoth), so they count in full unless staysOnItsSide shows that the move
// changed nothing.
func keepsOneSheet(ma *BoolMesh, i int, mb *BoolMesh, j int, by Shifted) bool {
	na, ok := ma.flatSheet(i, false)
	if !ok {
		return false
	}
	nb, ok := mb.flatSheet(j, true)
	if !ok {
		return false
	}
	way := facing(na, nb)
	switch {
	case way == 0:
		return false
	case way == 1 && by.Op != OpCut, way == -1 && by.Op == OpCut:
		return true
	}
	return staysOnItsSide(ma, i, na, mb, j, way, by)
}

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

// flatSheet reports whether facet f and its true piece each lie in one plane
// with one normal, and returns the facet's exact outward normal. The facet's
// corners lie exactly on a plane on record whose true piece lies in it (delta
// 0). For a moved mesh that plane must be the one SourcePlaneOf names, the exact
// image of the operand's plane: the true piece then lies in a parallel plane,
// since the move keeps the normal.
func (bm *BoolMesh) flatSheet(f int, moved bool) (proof.DyV3, bool) {
	var plane slabPlane
	if moved {
		if bm.SourcePlaneOf == nil {
			return proof.DyV3{}, false
		}
		source, ok := bm.SourcePlaneOf(f)
		if !ok || source.delta != 0 {
			return proof.DyV3{}, false
		}
		plane = source.plane
	} else {
		at, delta, ok := bm.truePlane(f)
		if !ok || delta != 0 {
			return proof.DyV3{}, false
		}
		plane = at
	}
	t := TriCorners(bm, f)
	own, ok := slabPlaneThrough(t[0], t[1], t[2])
	if !ok {
		return proof.DyV3{}, false
	}
	for _, v := range t {
		if !plane.along(v).IsZero() {
			return proof.DyV3{}, false
		}
	}
	return own.n, true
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

// edgeParts bounds the area of the part of t within reach of an edge of facet f
// of bm where its flat sheet ends. The sheet goes on across an edge whose other
// facet is a flat sheet in the same plane that faces the same way.
func edgeParts(bm *BoolMesh, f int, moved bool, t *[3]r3.Vec, reach float64) float64 {
	of := TriCorners(bm, f)
	normal, flat := bm.flatSheet(f, moved)
	total := 0.0
	for k := range of {
		if flat && bm.sheetGoesOn(f, k, normal, moved) {
			continue
		}
		edge := newCloseRegion([3]r3.Vec{of[k], of[(k+1)%3], of[(k+1)%3]})
		total = proofbound.AbsSumUpper(total, edge.partArea(t, reach, reach))
	}
	return total
}

// sheetGoesOn reports whether the facet across edge k of facet f, whose exact
// normal is normal, is a flat sheet that faces the same way. The two share an
// edge and have parallel normals, so they lie in one plane.
func (bm *BoolMesh) sheetGoesOn(f, k int, normal proof.DyV3, moved bool) bool {
	if bm.Owner == nil {
		return false
	}
	g, ok := bm.TwinFacet(f, k)
	if !ok {
		return false
	}
	other, ok := bm.flatSheet(g, moved)
	return ok && facing(normal, other) == 1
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
	origin r3.Vec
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

// across is the half-width of the slab about the region's plane that holds every
// point of the other facet, which moves as other does, that can meet a point of
// the region's facet on the way: at most reach, and at most what both moves have
// along the slab's normal.
func (c *closeRegion) across(other *facetMove, reach float64) float64 {
	if c.normal == (r3.Vec{}) {
		return reach
	}
	return min(reach, proofbound.AbsSumUpper(c.move.along(c.normal), other.along(c.normal)))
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
// triangle and within across of its plane.
func (c *closeRegion) partArea(t *[3]r3.Vec, reach, across float64) float64 {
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
			wide = proofbound.AbsSumUpper(across, pad)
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
