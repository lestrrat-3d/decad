package meshbool

import (
	"math"
	"math/big"
	"sync"
	"sync/atomic"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// SetSlabBounds sets SlabBound for the facets whose true piece lies in an
// exact plane (agent-docs/faceted-source-retention-design.md §11). planeOf returns
// the frame of facet i's plane and true for such a facet. Every other facet
// keeps FacetBound. SetVertexBounds must have run. Slab applies the plane on a
// facet's first read, so planeOf and what it reads must not change until the
// Boolean ends.
func (bm *BoolMesh) SetSlabBounds(planeOf func(facet int) (r3.Frame, bool)) {
	bm.SetChargedSlabBounds(func(i int) (r3.Frame, float64, bool) {
		frame, ok := planeOf(i)
		return frame, 0, ok
	})
}

// SetChargedSlabBounds is SetSlabBounds for planes the true piece may lie off
// by a proven displacement. planeOf also returns delta, the largest distance
// along the plane's normal between the true piece and the frame's plane. Let
// x be a true point and x_T its foot on T, so |x − x_T| ≤ delta. Then
// |x_T − y| ≤ β + delta and
//
//	dist(x, P) ≤ dist(x_T, P) + delta ≤ h + (β + delta)·sin φ + delta ≤ h + β·sin φ + 2·delta,
//
// so the slab widens by 2·delta. A negative or non-finite delta applies no
// slab, which leaves FacetBound in force.
func (bm *BoolMesh) SetChargedSlabBounds(planeOf func(facet int) (frame r3.Frame, delta float64, ok bool)) {
	bm.pendingSlabs().plane = planeOf
}

// lazySlabs holds the tightenings SlabBound has not yet taken. Each proof costs
// exact arithmetic, and a Boolean reads only the facets near its contacts.
type lazySlabs struct {
	mu    sync.Mutex // serialises the proofs; the sources memoise per face
	done  []atomic.Bool
	plane func(facet int) (r3.Frame, float64, bool)
	cyl   func(facet int) (SlabCylinder, bool)
	flat  func(facet int) bool // the facet's own plane holds its true piece (SetCapPlaneSlabs)
}

// pendingSlabs returns bm's pending tightenings with every facet unread.
func (bm *BoolMesh) pendingSlabs() *lazySlabs {
	if bm.lazy == nil {
		bm.lazy = &lazySlabs{}
	}
	bm.lazy.done = make([]atomic.Bool, len(bm.Tris))
	return bm.lazy
}

// Slab is SlabBound[i], tightened by the facet's plane and cylinder on its
// first read. Concurrent calls are safe.
func (bm *BoolMesh) Slab(i int) float64 {
	if bm.lazy != nil && !bm.lazy.done[i].Load() {
		bm.tightenSlab(i)
	}
	return bm.SlabBound[i]
}

func (bm *BoolMesh) tightenSlab(i int) {
	l := bm.lazy
	l.mu.Lock()
	defer l.mu.Unlock()
	if l.done[i].Load() {
		return
	}
	// A tightening only lowers a bound and is never negative, so a facet held exactly has none to find.
	if bm.SlabBound[i] == 0 {
		l.done[i].Store(true)
		return
	}
	if l.flat != nil && l.flat(i) {
		bm.SlabBound[i] = 0
		l.done[i].Store(true)
		return
	}
	if l.plane != nil {
		if frame, delta, ok := l.plane(i); ok {
			if slab, proved := bm.chargedPlaneSlab(i, frame, delta); proved {
				bm.SlabBound[i] = min(bm.SlabBound[i], slab)
			}
		}
	}
	if l.cyl != nil {
		if cyl, ok := l.cyl(i); ok {
			bm.lowerCylinderSlab(i, cyl)
		}
	}
	l.done[i].Store(true)
}

func (bm *BoolMesh) chargedPlaneSlab(i int, frame r3.Frame, delta float64) (float64, bool) {
	if !(delta >= 0) || math.IsInf(delta, 0) {
		return 0, false
	}
	slab, ok := bm.planeSlab(i, frame)
	if ok && delta != 0 {
		slab = proofbound.AbsSumUpper(slab, 2*delta)
	}
	return slab, ok && !proofbound.IsNonFinite(slab)
}

// planeSlab bounds how far the true piece of facet i lies from the facet's own
// plane, given that the piece lies in the plane T of frame and within
// FacetBound[i] of the facet, or PlanarFull[i] for a HeldRecord where that is
// larger. Let h be the largest distance of a corner from T, so every point y of the facet lies within h of T (the distance to a plane
// is convex), and let φ be the angle between the facet's plane P and T. A
// point x of T within β, that bound, of y has |x − y_T| ≤ β for y_T the
// projection of y onto T, because the projection is 1-Lipschitz. The distance
// to P is affine on T with slope sin φ, and dist(y_T, P) ≤ |y_T − y| ≤ h, so
//
//	dist(x, P) ≤ h + β·sin φ.
//
// The bound is the slab half-width RimBound reads. Both h and sin φ are
// computed exactly from the held floats and rounded up.
func (bm *BoolMesh) planeSlab(i int, frame r3.Frame) (float64, bool) {
	// These finite held floats and their sums and products are all dyadic.
	// Keep them exact without general-fraction normalization until division.
	o := proof.DyVec(frame.Origin())
	n := proof.DvCross(proof.DyVec(frame.U()), proof.DyVec(frame.V()))
	nn := proof.DvDot(n, n)
	if nn.IsZero() {
		return 0, false
	}
	tri := bm.Tris[i]
	corners := [3]proof.DyV3{proof.DyVec(bm.Verts[tri[0]]), proof.DyVec(bm.Verts[tri[1]]), proof.DyVec(bm.Verts[tri[2]])}
	farthest := proof.DyZero()
	for _, c := range corners {
		s := proof.DvDot(n, proof.DvSub(c, o))
		s = proof.DyMul(s, s)
		if proof.DyCmp(s, farthest) > 0 {
			farthest = s
		}
	}
	nt := proof.DvCross(proof.DvSub(corners[1], corners[0]), proof.DvSub(corners[2], corners[0]))
	ntnt := proof.DvDot(nt, nt)
	if ntnt.IsZero() {
		return 0, false
	}
	if farthest.IsZero() {
		return 0, true // the facet's plane is T itself
	}
	h := proofbound.RatSqrtUp(proof.QuoRat(new(big.Rat), farthest.Rat(), nn.Rat()))
	cross := proof.DvCross(nt, n)
	sin2 := proof.QuoRat(new(big.Rat), proof.DvDot(cross, cross).Rat(), proof.DyMul(ntnt, nn).Rat())
	slope := proofbound.RatSqrtUp(sin2)
	beta := bm.FacetBound[i]
	if bm.HeldRecord {
		beta = max(beta, bm.PlanarFull[i])
	}
	slab := proofbound.AbsSumUpper(h, proofbound.ProductUpper(beta, slope))
	if proofbound.IsNonFinite(slab) {
		return 0, false
	}
	return slab, true
}

// trimClearRim returns rim, the bound of the segment contact c of facets i and
// j, or the wider bound read from both faces' whole bounds where a curved trim
// can matter. A facet's plane bounds its true piece only where the piece
// exists. The true rim lies within rim of the held segment, so the facets keep
// their smaller slabs only when every point that close to the segment is clear
// of both faces' chords (agent-docs/faceted-source-retention-design.md §11).
// One failure drops both slabs, because the wider rim reaches farther than the
// other facet was cleared for.
func trimClearRim(ma, mb *BoolMesh, i, j int, c TriContact, rim float64) float64 {
	if !ma.trimmed(i) && !mb.trimmed(j) {
		return rim
	}
	// Both facets' boxes hold the contact, so where they meet clear of the chords the segment's own box is not needed.
	if i < len(ma.Boxes) && j < len(mb.Boxes) {
		if both, ok := boxMeet(ma.Boxes[i], mb.Boxes[j]); ok && ma.trimClear(i, both, rim) && mb.trimClear(j, both, rim) {
			return rim
		}
	}
	site := segmentSite(c.P0, c.P1)
	if ma.trimClear(i, site, rim) && mb.trimClear(j, site, rim) {
		return rim
	}
	return max(rim, RimBound(ma.wholeSlab(i), mb.wholeSlab(j), c.Sin2))
}

// clearRim returns the smaller of rim and the bound the facets' lower figures give. A facet of a flat face that
// reaches a curved trim reads the face's whole bound, however far from the trim this contact lies; between two flat
// faces, where the contact is clear of both faces' chords, each facet gives its own bound. A facet that carries a lower
// figure from an earlier Boolean (VertexNear) gives that one. Every decision still reads rim.
func clearRim(ma, mb *BoolMesh, i, j int, c TriContact, rim float64) float64 {
	flat := ma.flat(i) && mb.flat(j)
	a := ma.lowerSlab(i, flat)
	b := mb.lowerSlab(j, flat)
	if a >= ma.contactSlab(i) && b >= mb.contactSlab(j) {
		return rim
	}
	near := RimBound(a, b, c.Sin2)
	if near >= rim {
		return rim
	}
	site := segmentSite(c.P0, c.P1)
	// A facet's slab may already hold only clear of the chords, where trimClearRim dropped it: each facet that reads less
	// than its whole bound is checked at the smaller rim.
	if a < ma.wholeSlab(i) && !ma.clearAt(i, site, near) || b < mb.wholeSlab(j) && !mb.clearAt(j, site, near) {
		return rim
	}
	return near
}

// lowerSlab is the lower slab of facet i: the one a lower figure carried to it gives, and, when flat allows it, its
// face's own bound where that is less still.
func (bm *BoolMesh) lowerSlab(i int, flat bool) float64 {
	slab := min(bm.contactSlab(i), bm.nearFacet(i))
	if flat {
		slab = min(slab, bm.PlanarOwn[i])
	}
	return slab
}

// lowerClearRims states each rim point's smaller bound (clearRim) in near, a copy of rims, once every decision is
// made. stated holds each point's figure with its segments' near bounds, as the corner rule read it; ends are the
// in-plane contacts', and bounds the points a coplanar pair bounds, which keep theirs.
func lowerClearRims(near, stated map[string]float64, ends []inPlaneEnd, bounds map[string]float64) {
	for _, e := range ends {
		if low, ok := stated[e.key]; ok && e.rim > low {
			stated[e.key] = e.rim
		}
	}
	for k, low := range stated {
		if _, settled := bounds[k]; !settled && low < near[k] {
			near[k] = low
		}
	}
}

// flat reports whether facet i lies on a planar face whose record states its own bound.
func (bm *BoolMesh) flat(i int) bool {
	return bm.PlanarOwn != nil && !math.IsInf(bm.PlanarOwn[i], 1)
}

// trimmed reports whether facet i lies on a planar face with a curved trim and
// reads less than that face's whole bound. No facet of a held record does.
func (bm *BoolMesh) trimmed(i int) bool {
	return !bm.HeldRecord && bm.PlanarChords != nil && len(bm.PlanarChords[i]) > 0 && bm.contactSlab(i) < bm.PlanarFull[i]
}

func (bm *BoolMesh) trimClear(i int, site [2]r3.Vec, rim float64) bool {
	return !bm.trimmed(i) || ChordClear(site[0], site[1], bm.PlanarChords[i], proofbound.AbsSumUpper(bm.PlanarReach[i], rim))
}

// clearAt reports whether every point within rim of site is clear of the chords of facet i's face.
func (bm *BoolMesh) clearAt(i int, site [2]r3.Vec, rim float64) bool {
	return bm.PlanarChords == nil || len(bm.PlanarChords[i]) == 0 ||
		ChordClear(site[0], site[1], bm.PlanarChords[i], proofbound.AbsSumUpper(bm.PlanarReach[i], rim))
}

// wholeSlab is the slab of facet i that holds beside a curved trim too.
func (bm *BoolMesh) wholeSlab(i int) float64 {
	if bm.trimmed(i) {
		return bm.PlanarFull[i]
	}
	return bm.contactSlab(i)
}
