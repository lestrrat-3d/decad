package meshbool

import (
	"context"
	"math"
	"slices"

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
// A point of such a facet that lies a gap inside the cylinder moves at least
// that gap away from the axis, so it has less than its bound left to move
// sideways (gapStrip). The facet is read in strips, each with its smallest gap.
//
// With by.OnePlane, two flat facets whose held and true pieces lie in one
// plane (onePlane) owe only the parts near an edge where the other facet's flat sheet ends: within
// the facet's own bound and how far that edge can move (edgeMove). In that
// plane the held and the true overlap differ only beside such an edge.
//
// A pair that separatedSourcePlanes proves apart counts nothing. The held and
// the true piece of each facet then lie in one open half-space, the other
// facet's in the opposite one, so no line between a facet's own held and true
// points leaves its half-space and the two never meet. A pair of a flat face and
// a round wall that at most touches it counts nothing either (besideWall).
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
	// WeightA and WeightB, when set, scale the area each facet of the first and the second mesh counts with. A facet of
	// weight zero counts nothing and still bounds its solid. The part that counts is a part of the held facet, so a weight
	// proves nothing about the area of the true one. A weighted call reads no besideWall: its exact test takes most
	// of the time of a call over whole solids, and a pair it spares counts little.
	WeightA, WeightB []float64
	// OnePlane charges a pair of facets in one plane only beside the edges where their sheets end (onePlane), for an
	// unshifted, unweighted call. Without it such a pair counts as any other.
	OnePlane bool
	// CornerA and CornerB let a facet that stands for the triangle on its corners' true points move each point by its corners'
	// own bounds (cornerDrop), instead of the largest of the three, in the first and the second mesh. The caller states by it that the operand's vertex bounds reach its true corners. A shifted call reads
	// neither.
	CornerA, CornerB bool
}

// weigh is area times the weight of facet f.
func weigh(weights []float64, f int, area float64) float64 {
	if weights == nil {
		return area
	}
	return proofbound.ProductUpper(weights[f], area)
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
	sheetsA, sheetsB := newSheetReader(bmA, false), newSheetReader(bmB, shift > 0 || !by.OnePlane)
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
		regionA.cutStrips(bmA, i)
		if by.CornerA && shift == 0 {
			regionA.cornerDrop(bmA, i, bound)
		}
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
			if by.WeightA != nil && by.WeightA[i] == 0 && by.WeightB[j] == 0 {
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
					// cylinderSide and cutStrips read where the facet's true piece lies
					// from the cylinder on record; that has no proof for a shifted facet.
					region.cylinderSide(bmB, j)
					region.cutStrips(bmB, j)
					if by.CornerB {
						region.cornerDrop(bmB, j, boundB[j])
					}
				}
				regions[j] = &region
			}
			regionB := regions[j]
			// Either facet outside the other's region proves the two farther
			// apart than reach, so neither has a close part.
			if regionB.misses(ta[:], reach) || regionA.misses(regionB.tri[:], reach) {
				continue
			}
			partA := regionB.partOf(&regionA, reach)
			partB := regionA.partOf(regionB, reach)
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
			if apart || shift == 0 && by.WeightA == nil && (besideWall(bmA, i, bmB, j) || besideWall(bmB, j, bmA, i)) {
				continue
			}
			if by.OnePlane && shift == 0 && by.WeightA == nil && onePlane(sheetsA, i, sheetsB, j) {
				moveA, okA := bmA.edgeMove(i)
				moveB, okB := bmB.edgeMove(j)
				// With no move stated nothing says where the true trim runs, so the pair counts in full.
				if okA && okB && moveA+moveB > 0 {
					partA = min(partA, sheetsB.edgeParts(j, &ta, proofbound.AbsSumUpper(bound, moveB)))
					partB = min(partB, sheetsA.edgeParts(i, &regionB.tri, proofbound.AbsSumUpper(boundB[j], moveA)))
				}
			}
			closeA = proofbound.AbsSumUpper(closeA, partA)
			closeB[j] = proofbound.AbsSumUpper(closeB[j], partB)
		}
		total = proofbound.AbsSumUpper(total, weigh(by.WeightA, i, min(closeA, polygonAreaUpper(ta[:]))))
	}
	for j, c := range closeB {
		if c > 0 {
			total = proofbound.AbsSumUpper(total, weigh(by.WeightB, j, min(c, polygonAreaUpper(regions[j].tri[:]))))
		}
	}
	return total, nil
}

// onePlane reports whether facet i of ma and facet j of mb are flat sheets
// whose true pieces and held corners all lie in one plane.
func onePlane(ma *sheetReader, i int, mb *sheetReader, j int) bool {
	a, ok := ma.sheet(i)
	if !ok || !a.exact {
		return false
	}
	b, ok := mb.sheet(j)
	return ok && b.exact && a.samePlane(b)
}

// edgeMove bounds how far an edge of facet f lies from the true edge it stands
// for: the largest bound of f, of the facets across its edges, and of its
// corners (agent-docs/faceted-vertex-bounds-design.md §4.2). The face across a
// chorded trim carries the chord's deficit, which f's own bound need not. ok is
// false where a facet across an edge is not known.
func (bm *BoolMesh) edgeMove(f int) (move float64, ok bool) {
	if bm.Owner == nil {
		return 0, false
	}
	of := func(g int) float64 {
		if bm.PlanarFull == nil {
			return bm.FacetBound[g]
		}
		return max(bm.FacetBound[g], bm.PlanarFull[g])
	}
	move = of(f)
	for k, v := range bm.Tris[f] {
		g, known := bm.TwinFacet(f, k)
		if !known {
			return 0, false
		}
		move = max(move, of(g))
		if bm.VertexBound != nil {
			move = max(move, bm.decidedVertexBound(v))
		}
	}
	return move, true
}

// Moved is bm for CloseAreaShifted alone, with every facet within move of its true piece and no record of a face.
func (bm *BoolMesh) Moved(move float64) *BoolMesh {
	return &BoolMesh{Verts: bm.Verts, Tris: bm.Tris, Boxes: bm.Boxes, Src: bm.Src, boxTree: bm.boxTree,
		FacetBound: slices.Repeat([]float64{move}, len(bm.Tris))}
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
	if way == 0 || a.tilt > 0 || b.tilt > 0 {
		// Each true plane lies within an angle of 2·tilt of the one on record.
		if tilt = proofbound.AbsSumUpper(a.plane.sine(b.plane), 2*a.tilt, 2*b.tilt); !(tilt <= sheetTilt) {
			return 0, false
		}
		way = proof.DyCmp(proof.DvDot(a.plane.n, b.plane.n), proof.DyZero())
		return tilt, way == 1 && by.Op != OpCut || way == -1 && by.Op == OpCut
	}
	if way == 1 && by.Op != OpCut || way == -1 && by.Op == OpCut {
		return 0, true
	}
	return 0, a.exact && staysOnItsSide(ma.bm, i, a.plane.n, mb.bm, j, way, by)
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
// places the sheet does not pass facet i's plane before its end. That needs the
// three held corners on one side, not in the plane on record: the move rounds them.
func staysOnItsSide(ma *BoolMesh, i int, na proof.DyV3, mb *BoolMesh, j, way int, by Shifted) bool {
	if by.Unmoved == nil {
		return false
	}
	own, ok := by.Unmoved(j)
	if !ok || own.delta != 0 || facing(na, own.plane.n) == 0 {
		return false
	}
	at := proof.DyVec(TriCorners(ma, i)[0])
	corners := TriCorners(mb, j)
	held := proof.DvDot(na, proof.DvSub(proof.DyVec(corners[0]), at)).Sign()
	for _, v := range corners[1:] {
		if proof.DvDot(na, proof.DvSub(proof.DyVec(v), at)).Sign() != held {
			return false
		}
	}
	true0 := proof.DvDot(na, proof.DvSub(own.plane.o, at)).Sign()
	if held == 0 {
		return false
	}
	return true0 == held || true0 == 0 && !keepsBoth(by.Op, way, held)
}

// sheet is the plane of a flat sheet: the true piece of its facet lies in
// plane, or in a plane parallel to it when face is set. The plane's normal
// points out of the solid (sheetReader.outward). exact says that the
// true piece lies in plane itself and so do the facet's held corners.
type sheet struct {
	plane slabPlane
	face  *topo.Face
	exact bool
	// tilt bounds the sine of the angle between plane and the true one.
	tilt float64
}

// flatSheet names the plane the true piece of facet f lies in: the plane
// truePlane names with no distance, or a plane parallel to the one SheetOf
// names. For a moved mesh the first must be the one SourcePlaneOf names, the
// exact image of the operand's plane, and not a plane read from held corners.
// Its normal may point either way: no record of a plane says which side of it
// the solid lies on.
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
		return sheet{plane: source.plane, face: face, tilt: source.tilt}, ok && face != nil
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
	// out holds, for each source face, the first of its facets that windingHolds. It is nil until a facet asks that does
	// not.
	out map[int]int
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
			if at.plane.n, ok = r.outward(f, at); ok {
				r.at[f], r.read[f] = at, 2
			}
		}
	}
	return r.at[f], r.read[f] == 2
}

// outward is the normal of own, the plane on record for facet f, turned to point out of the solid. The facet's winding
// tells the side where windingHolds. Otherwise that of another facet of its face does, where the record gives both one
// plane: a flat face has one outer side. ok is false where neither tells.
func (r *sheetReader) outward(f int, own sheet) (_ proof.DyV3, ok bool) {
	n := own.plane.n
	held, ok := r.bm.windingHolds(f)
	if !ok {
		if f >= len(r.bm.Src) {
			return n, false
		}
		if r.out == nil {
			r.out = map[int]int{}
			for g, src := range r.bm.Src {
				if _, seen := r.out[src]; seen {
					continue
				}
				if _, ok := r.bm.windingHolds(g); ok {
					r.out[src] = g
				}
			}
		}
		g, named := r.out[r.bm.Src[f]]
		if !named {
			return n, false
		}
		if other, flat := r.bm.flatSheet(g, r.moved); !flat || !own.samePlane(other) {
			return n, false
		}
		held, _ = r.bm.windingHolds(g)
	}
	along := proof.DvDot(held, n)
	if own.tilt > 0 {
		// The true normal lies within 2·tilt of n, which must not change the side.
		least := proof.DyMul(proof.DyOfFinite(2*own.tilt), proof.DyOfFinite(2*own.tilt))
		if proof.DyCmp(proof.DyMul(along, along), proof.DyMul(least, proof.DyMul(proof.DvDot(held, held), proof.DvDot(n, n)))) <= 0 {
			return n, false
		}
	}
	switch along.Sign() {
	case 1:
		return n, true
	case -1:
		return proof.DvScale(n, proof.DyOfFinite(-1)), true
	}
	return n, false
}

// samePlane reports whether the true pieces of a and b lie in one plane: they are of one face with a plane parallel to
// its tag, or their named planes are one.
func (a sheet) samePlane(b sheet) bool {
	if a.face != nil || b.face != nil {
		return a.face == b.face
	}
	return facing(a.plane.n, b.plane.n) != 0 && proof.DvDot(a.plane.n, proof.DvSub(b.plane.o, a.plane.o)).IsZero()
}

// windingHolds gives the normal of held facet f by its winding, and reports whether the true piece is proven to face
// the same side of its plane.
//
// The true piece is the triangle on the true corners that the held ones stand for
// (agent-docs/faceted-vertex-bounds-design.md §2), each within b, the largest vertex bound of the three. FacetBound and
// SourceBound can be smaller: they say how far the piece lies from the facet or its face, and not where its corners are.
//
// Move the held corners to the true ones along straight lines. At time t each corner lies within (1-t)·b of the true
// plane, and the triangle is at least h - 2tb wide, with h the smallest height of the held one. A triangle square to
// the true plane would be at most 2(1-t)b wide there, so for h > 2b none on the way is square to it, and the facing
// never changes.
func (bm *BoolMesh) windingHolds(f int) (n proof.DyV3, ok bool) {
	t := TriCorners(bm, f)
	own, ok := slabPlaneThrough(t[0], t[1], t[2])
	if !ok || bm.VertexBound == nil {
		return n, false
	}
	bound, longest := 0.0, 0.0
	for k, v := range bm.Tris[f] {
		bound = max(bound, bm.decidedVertexBound(v))
		longest = max(longest, proofbound.DvLenUpper(proof.DvSub(proof.DyVec(t[(k+1)%3]), proof.DyVec(t[k]))))
	}
	if bound == 0 {
		return own.n, true
	}
	// 1/h is the longest edge over twice the area, the length of own.n.
	return own.n, proofbound.ProductUpper(2*bound, proofbound.DivUpper(longest, proof.DySqrtDown(own.nn))) < 1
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
			total = proofbound.AbsSumUpper(total, edge.partArea(t[:], nil, nil, reach, [2]float64{reach, reach}))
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
		total = proofbound.AbsSumUpper(total, edge.partArea(t[:], nil, nil, reach, [2]float64{reach, reach}))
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
	return own.samePlane(other)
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
// sine s, opposite the longest edge. With L the lengths read, a plane and all
// readings of it are off by less than 84·2⁻⁵³·L/s, and a clipped corner by less
// than 36·2⁻⁵³·L (agent-docs/evaluator-design.md §9 "Area from the operands",
// Rounding of a clip). pad widens the reach by clipRound·L/s. A triangle with no
// usable normal has no planes and holds every point.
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
	// strips cut the region's facet where it lies on a cylinder on record
	// (cutStrips). count of them is strip.
	strips [8]gapStrip
	strip  int
	// drop, set where dropped, is how far below the facet's bound each corner's own move stays, less the rounding of a
	// clip that carries it (cornerDrop).
	drop    [3]float64
	dropped bool
	origin  r3.Vec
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

// clipRound is 256 times 2⁻⁵³, more than any clip of a closeRegion rounds: it widens the reach by itself times the
// lengths read over the sine, and the part's area by itself times the square of those lengths.
const clipRound = 0x1p-45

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

// slab is the slab about the region's plane that holds every point of another
// facet that can meet a point of the region's facet on the way, where the other
// facet's move has between lo and hi along the slab's normal. It reaches slab[0]
// along the normal and slab[1] against it, at most reach.
//
// Two points p and q that meet differ by a part of v - u, with u the move of p
// and v that of q. Along the normal that is at most v's most less u's least,
// and against it u's most less v's least. Neither side is below zero.
func (c *closeRegion) slab(lo, hi, reach float64) [2]float64 {
	if c.normal == (r3.Vec{}) {
		return [2]float64{reach, reach}
	}
	most := c.move.along(c.normal)
	least := most
	switch {
	case c.side > 0:
		least = min(least, c.inner)
	case c.side < 0:
		most = min(most, c.inner)
	}
	return [2]float64{min(reach, sumUpper(most, -lo)), min(reach, sumUpper(least, hi))}
}

// sumUpper bounds a + b from above, and by zero from below, for a at least zero.
func sumUpper(a, b float64) float64 {
	if b >= 0 {
		return proofbound.AbsSumUpper(a, b)
	}
	return max(0, (a+b)+(a-b)*0x1p-50)
}

// partOf bounds the area of the part of other's facet that can meet a point of
// the region's facet on the way: each strip of other with its own move, or the
// whole facet with its bound to either side.
func (c *closeRegion) partOf(other *closeRegion, reach float64) float64 {
	var drop []float64
	if other.dropped {
		drop = other.drop[:]
	}
	if c.normal == (r3.Vec{}) {
		return c.partArea(other.tri[:], nil, drop, reach, [2]float64{reach, reach})
	}
	whole := other.move.along(c.normal)
	if other.strip == 0 {
		return c.partArea(other.tri[:], nil, drop, reach, c.slab(-whole, whole, reach))
	}
	total := 0.0
	for k := range other.strips[:other.strip] {
		s := &other.strips[k]
		lo, hi := s.along(other.move.bound, c.normal)
		total = proofbound.AbsSumUpper(total, c.partArea(s.poly[:s.n], other, nil, reach, c.slab(max(lo, -whole), min(hi, whole), reach)))
	}
	return total
}

// gapStrip is a part of a facet whose true piece lies on a cylinder on record.
// poly holds its corners from the origin of the facet's region, so a facet far
// from the world's origin is cut at its own scale.
// away is the unit vector away from the axis at one of its points, and the
// same vector at any other point differs from it by at most turn. gap is a
// lower bound, with its sign, of how far the move of any point of the strip
// goes along the vector away from the axis at that point.
type gapStrip struct {
	poly      [5]r3.Vec
	n         int
	away      r3.Vec
	gap, turn float64
}

// along bounds the part along the unit vector d of the move u of a point of the
// strip, |u| <= bound. Write a for u's part away from the axis, at least gap,
// and c for the cosine of d with that direction. The most u has along d is
// bound where bound*c reaches gap, and gap*c + sqrt(bound² - gap²)*sin
// otherwise: there a stays at gap. That value does not fall as c grows, so the
// largest c of the strip gives it. The least is the same for -d, negated.
func (s *gapStrip) along(bound float64, d r3.Vec) (lo, hi float64) {
	c := s.away.Dot(d)
	most := func(c float64) float64 {
		c = min(1, c+s.turn+0x1p-40)
		// Past this the free maximum, at a = bound*c, is allowed.
		if !(bound*c < s.gap*(1-0x1p-40)-bound*0x1p-40) {
			return bound
		}
		sine := math.Sqrt(max(0, 1-c*c)) + 0x1p-40
		return min(bound, proofbound.AbsSumUpper(s.gap*c+math.Sqrt(max(0, bound*bound-s.gap*s.gap))*sine, bound*0x1p-40))
	}
	return -most(-c), most(c)
}

// cutStrips cuts the region's facet f of bm into strips along the axis of the
// cylinder on record its true piece lies on, and bounds each strip's gap.
//
// Let rho be the distance from the axis and x = p + u the true point of a point
// p, so rho(x) >= R - Delta. rho is convex with a unit gradient r(x), so
// r(x)·u >= R - Delta - rho(p). r at p differs from r(x) by at most
// 2|u|/(R - Delta), so u has at least R - Delta - rho(p) - 2·bound²/(R - Delta)
// away from the axis at p. rho is convex, so over a strip it is at most its
// largest value at a corner. The 2⁻⁴⁰ of the lengths read cover the rounding.
// Where a bound does not follow the region keeps no strips.
func (c *closeRegion) cutStrips(bm *BoolMesh, f int) {
	cyl := bm.surfaceOf(f).Cylinder
	bound := c.move.bound
	if cyl == nil || c.normal == (r3.Vec{}) || !(bound > 0) {
		return
	}
	axis, ok := cyl.Axis.Normalize()
	room := cyl.Radius - cyl.Delta
	if !ok || !(room > 0) || !(cyl.Delta >= 0) {
		return
	}
	width, ok := c.normal.Cross(axis).Normalize()
	if !ok {
		return
	}
	// Every reading below runs from the region's origin, a corner of the facet.
	base := c.origin.Sub(cyl.Origin)
	across := func(p r3.Vec) r3.Vec {
		w := base.Add(p)
		return w.Sub(axis.Scale(w.Dot(axis)))
	}
	var local [3]r3.Vec
	lo, hi, size, wide := math.Inf(1), math.Inf(-1), cyl.Radius, 0.0
	for k, p := range c.tri {
		local[k] = p.Sub(c.origin)
		at := width.Dot(local[k])
		lo, hi = min(lo, at), max(hi, at)
		size = max(size, p.Sub(cyl.Origin).Len())
		wide = max(wide, local[k].Len())
	}
	// Each strip is cut this much wider than its share, more than any clip
	// rounds, so the strips together hold the whole facet.
	over := wide * 0x1p-40
	pad := size * 0x1p-40
	if !(hi-lo > pad) {
		return
	}
	var a, b [5]r3.Vec
	for k := range len(c.strips) {
		from, to := lo+(hi-lo)*float64(k)/float64(len(c.strips)), lo+(hi-lo)*float64(k+1)/float64(len(c.strips))
		if k == len(c.strips)-1 {
			to = math.Inf(1)
		}
		part := clipWithin(a[:0], local[:], width, to+over)
		if k > 0 {
			part = clipWithin(b[:0], part, width.Scale(-1), over-from)
		}
		if len(part) < 3 {
			continue
		}
		s := &c.strips[c.strip]
		s.n = copy(s.poly[:], part)
		var mid r3.Vec
		far, span := 0.0, 0.0
		for i, p := range part {
			mid = mid.Add(across(p).Scale(1 / float64(len(part))))
			far = max(far, across(p).Len())
			for _, q := range part[:i] {
				span = max(span, across(p).Sub(across(q)).Len())
			}
		}
		near := mid.Len() - span - pad
		if s.away, ok = mid.Normalize(); !ok || !(near > 0) {
			c.strip = 0
			return
		}
		s.turn = (span + pad) / near
		s.gap = max(-bound, min(bound, room-far-pad-proofbound.ProductUpper(2*bound, bound/room)))
		if proofbound.IsNonFinite(s.turn) || proofbound.IsNonFinite(s.gap) {
			c.strip = 0
			return
		}
		c.strip++
	}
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

// cornerDrop sets drop for facet f of bm, whose bound is bound, when the true piece of f is the triangle on its
// corners' true points: f lies on a planar face, clear of every chord of its curved trims (topo.PlanarRecord), and no
// surface patch raised a bound of bm past its corners. The point of f with weights λ on the corners then moves to
// the point with the same weights on the true ones, at most the same weighted sum of the vertex bounds away, so by
// that sum of drop less than bound. An edge shared with a facet off a planar face may stand for an arc, so both its
// ends keep the larger of their two bounds (agent-docs/evaluator-design.md §9 "Area from the operands", Corner
// bounds).
func (c *closeRegion) cornerDrop(bm *BoolMesh, f int, bound float64) {
	if bm.raised || bm.Owner == nil || !bm.flat(f) || f >= len(bm.PlanarChords) ||
		!ChordClear(bm.Boxes[f][0], bm.Boxes[f][1], bm.PlanarChords[f], bm.PlanarReach[f]) {
		return
	}
	largest := 0.0
	for _, v := range bm.Tris[f] {
		largest = max(largest, bm.VertexBound[v])
	}
	if largest != bound {
		return
	}
	var own [3]float64
	for k, v := range bm.Tris[f] {
		own[k] = bm.VertexBound[v]
	}
	for k := range own {
		if g, ok := bm.TwinFacet(f, k); !ok || !bm.flat(g) {
			both := max(bm.VertexBound[bm.Tris[f][k]], bm.VertexBound[bm.Tris[f][(k+1)%3]])
			own[k], own[(k+1)%3] = max(own[k], both), max(own[(k+1)%3], both)
		}
	}
	for k := range own {
		// The 2⁻⁴⁰ of the bound cover the rounding of the difference and of clipDropped at the scale of the bound. A
		// corner with the whole bound needs them too, so its drop is below zero.
		c.drop[k] = bound - own[k] - bound*0x1p-40
		c.dropped = c.dropped || c.drop[k] > 0
	}
}

// place is t from the region's origin, and what widens a reach for the rounding
// of every reading of it. t is a strip of the facet of the region strip, read
// from its origin, where strip is set. ok is false when the region cannot read t.
func (c *closeRegion) place(t []r3.Vec, strip *closeRegion, reach float64) (d [5]r3.Vec, size, pad float64, ok bool) {
	if c.count == 0 || len(t) > len(d) {
		return d, 0, 0, false
	}
	if strip != nil {
		// The difference of the two origins rounds at its own scale and its sum
		// with a corner at the scale of the two that go in, which may cancel, so
		// size counts the difference and the corner. A strip's corners were cut
		// at the scale of its whole facet, which pad counts too.
		shift := strip.origin.Sub(c.origin)
		far := math.Abs(shift.X) + math.Abs(shift.Y) + math.Abs(shift.Z)
		for k, p := range t {
			d[k] = shift.Add(p)
			size = max(size, far+math.Abs(p.X)+math.Abs(p.Y)+math.Abs(p.Z))
		}
		size += c.size
		pad = (size + strip.size) * clipRound / c.sine
		return d, size, pad, !proofbound.IsNonFinite(proofbound.AbsSumUpper(reach, pad))
	}
	for k, p := range t {
		d[k] = p.Sub(c.origin)
		size = max(size, math.Abs(d[k].X)+math.Abs(d[k].Y)+math.Abs(d[k].Z))
	}
	size += c.size
	pad = size * clipRound / c.sine
	return d, size, pad, !proofbound.IsNonFinite(proofbound.AbsSumUpper(reach, pad))
}

// misses reports whether t lies wholly outside the region widened by reach. It
// is then farther than reach from the region's triangle.
func (c *closeRegion) misses(t []r3.Vec, reach float64) bool {
	d, _, pad, ok := c.place(t, nil, reach)
	if !ok {
		return false
	}
	for _, h := range c.planes[:c.count] {
		limit := h.d + proofbound.AbsSumUpper(reach, pad)
		out := true
		for k := range t {
			out = out && h.n.Dot(d[k]) > limit
		}
		if out {
			return true
		}
	}
	return false
}

// partArea bounds the area of the part of the convex polygon t, a strip as place
// reads it where strip is set, within reach of the region's
// triangle and no farther from its plane than across[0] along the region's
// normal and across[1] against it. drop, where set, is one value for each corner of t, linear between them: a point is
// also no farther from the region's planes than reach less its value.
func (c *closeRegion) partArea(t []r3.Vec, strip *closeRegion, drop []float64, reach float64, across [2]float64) float64 {
	d, size, pad, ok := c.place(t, strip, reach)
	if !ok {
		return polygonAreaUpper(t)
	}
	// Each clip of a convex polygon adds at most one corner.
	var a, b [5 + len(c.planes)]r3.Vec
	part, spare := append(a[:0], d[:len(t)]...), b[:0]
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
	// Each corner lies within 36·2⁻⁵³ of size from its exact place, and the part's outline is at most 2π·size long. A
	// strip's corners are off by 11·2⁻⁵³ of its facet's size more.
	off := size
	if strip != nil {
		off += strip.size / 2
	}
	area := proofbound.AbsSumUpper(polygonAreaUpper(part), size*off*clipRound)
	if drop == nil {
		return area
	}
	wide := proofbound.AbsSumUpper(reach, pad)
	cut := c.clipDropped(spare, d[:len(t)], drop, wide, [2]float64{proofbound.AbsSumUpper(across[0], pad), proofbound.AbsSumUpper(across[1], pad)})
	if len(cut) < 3 {
		return 0
	}
	// Its corners may differ and so its rounding charges, which the part without drops bounds too.
	return min(area, proofbound.AbsSumUpper(polygonAreaUpper(cut), size*off*clipRound))
}

// droppedPoint is a point of a facet and its drop, the mean of the corners' drops with the point's weights on them.
type droppedPoint struct {
	p    r3.Vec
	drop float64
}

// clipDropped appends to dst the part of the triangle tri where each plane of the region holds a point p with n·p at
// most its d plus wide less p's drop, and where the two planes of a slab hold it with across in place of wide. drop
// gives the values at the corners of tri.
//
// Each clipped corner takes its place and its drop from the same ratio on the same edge, so both stand for one point
// of tri, and no gradient of the drop is read. A narrow tri or a far region costs no more than any other clip
// (agent-docs/evaluator-design.md §9 "Area from the operands", Rounding of a clip).
func (c *closeRegion) clipDropped(dst, tri []r3.Vec, drop []float64, wide float64, across [2]float64) []r3.Vec {
	// Each clip of a convex polygon adds at most one corner.
	var a, b [3 + 2 + len(c.planes)]droppedPoint
	part, spare := a[:0], b[:0]
	for k, p := range tri {
		part = append(part, droppedPoint{p, drop[k]})
	}
	for k, h := range c.planes[:c.count] {
		if k < 2 && c.normal != (r3.Vec{}) {
			part, spare = clipDroppedWithin(spare, part, h.n, h.d+across[k], 0), part[:0]
		}
		part, spare = clipDroppedWithin(spare, part, h.n, h.d+wide, 1), part[:0]
		if len(part) < 3 {
			return dst
		}
	}
	for _, q := range part {
		dst = append(dst, q.p)
	}
	return dst
}

// clipDroppedWithin is clipWithin for the part of poly where n·p plus share times the drop of p is at most d.
func clipDroppedWithin(dst, poly []droppedPoint, n r3.Vec, d, share float64) []droppedPoint {
	for k, p := range poly {
		q := poly[(k+1)%len(poly)]
		fp, fq := n.Dot(p.p)+share*p.drop-d, n.Dot(q.p)+share*q.drop-d
		if fp <= 0 {
			dst = append(dst, p)
		}
		if (fp < 0 && fq > 0) || (fp > 0 && fq < 0) {
			t := math.Abs(fp) / (math.Abs(fp) + math.Abs(fq))
			dst = append(dst, droppedPoint{p.p.Add(q.p.Sub(p.p).Scale(t)), p.drop + t*(q.drop-p.drop)})
		}
	}
	return dst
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

// besideWall reports that no point of facet i of ma meets one of facet j of mb before the end of the way, where i is flat
// and j is part of a cylinder's wall (agent-docs/evaluator-design.md §9 "Area from the operands", Touching walls).
//
// Facet i lies in its proven plane, held and true. The whole proven cylinder of facet j lies on one closed side of that
// plane, and so do j's held corners, not all of them in the plane. Everything is read exactly, and only from surfaces
// proven exact (BoolMesh.ExactSurfaceOf): a rounded tag may touch where the true wall passes through.
func besideWall(ma *BoolMesh, i int, mb *BoolMesh, j int) bool {
	if mb.NoExactCylinder || ma.ExactSurfaceOf == nil || mb.ExactSurfaceOf == nil {
		return false
	}
	flat, cyl := ma.ExactSurfaceOf(i).Plane, mb.ExactSurfaceOf(j).Cylinder
	if flat == nil || cyl == nil || flat.delta != 0 || cyl.Delta != 0 || !(cyl.Radius > 0) ||
		!proof.DvDot(flat.plane.n, proof.DyVec(cyl.Axis)).IsZero() {
		return false
	}
	for _, v := range TriCorners(ma, i) {
		if !flat.plane.along(v).IsZero() {
			return false
		}
	}
	// along is the distance times the normal's length, whose square is nn.
	at, r := flat.plane.along(cyl.Origin), proof.DyOfFinite(cyl.Radius)
	if proof.DyCmp(proof.DyMul(at, at), proof.DyMul(proof.DyMul(r, r), flat.plane.nn)) < 0 {
		return false
	}
	off := false
	for _, v := range TriCorners(mb, j) {
		s := flat.plane.along(v).Sign()
		if s == -at.Sign() {
			return false
		}
		off = off || s != 0
	}
	return off
}
