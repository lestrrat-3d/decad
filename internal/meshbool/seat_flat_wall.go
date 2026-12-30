package meshbool

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// This file reads flat walls that are held within a bound beside a seat plane
// (agent-docs/coplanar-contact-design.md §16.2, "Flat held walls"). Such a wall meets the plane along a straight stretch
// that ends at two corners, so its rim is open, and its side edges have to be shown to leave the plane.

// flatRing is the faces that meet a seat plane P around a carrier face F: every face but F with a corner on F, reached
// from one wall through the corners on F. leaves reports whether each of them is proven to lie on F's material side and
// to meet P only along its edges and corners on F.
type flatRing struct {
	pf      int // a facet of F
	members []int
	leaves  bool
	seated  bool
}

// flatRings holds the rings one operand has read.
type flatRings struct {
	byFace map[[2]int]*flatRing // by source of member and of F
	onBase map[int]map[int]bool // the vertices of each F read
}

// flatRing returns the ring of the wall of facet t around the face of facet pf, or nil when it is not proven to leave
// pf's plane P. The caller has shown that pf's face F is a carrier face. It requires that
//
//   - every face of the ring is truly flat (flushFace.planar);
//   - each vertex of the ring is a corner of F, so it lies in P exactly, or lies on the material side of P farther than
//     its face's largest facet bound, and no facet of the ring has all three vertices on F;
//   - an edge between two faces of the ring that starts at a corner v of F ends at a vertex m off F, and any other
//     such edge at m from a corner u of F starts too far from v for both true edges to end above P (cornerDrops).
//
// The proof is in the design section.
func (bm *BoolMesh) flatRing(t, pf int, rings *flatRings) *flatRing {
	op := bm.flushOperand()
	if op == nil {
		return nil
	}
	if f := op.head(bm.Src[t]); f == nil || !f.planar {
		return nil
	}
	base := bm.Src[pf]
	ring, ok := rings.byFace[[2]int{bm.Src[t], base}]
	if !ok {
		ring = &flatRing{pf: pf, members: []int{bm.Src[t]}}
		ring.leaves = bm.readFlatRing(op, ring, rings)
		for _, s := range ring.members {
			rings.byFace[[2]int{s, base}] = ring
		}
	}
	if !ring.leaves {
		return nil
	}
	return ring
}

func (bm *BoolMesh) readFlatRing(op *flushOperand, ring *flatRing, rings *flatRings) bool {
	base := bm.Src[ring.pf]
	pl := newSeatPlane(bm, ring.pf)
	onBase := rings.onBase[base]
	if onBase == nil {
		onBase = map[int]bool{}
		for _, t := range op.facetsOf[base] {
			for _, v := range bm.Tris[t] {
				onBase[v] = true
			}
		}
		rings.onBase[base] = onBase
	}
	in := map[int]bool{ring.members[0]: true}
	corners := map[int]bool{} // the ring's corners on F
	for i := 0; i < len(ring.members); i++ {
		f := op.head(ring.members[i])
		if f == nil || !f.planar {
			return false
		}
		beta := 0.0
		for _, t := range f.facets {
			beta = max(beta, bm.FacetBound[t])
		}
		for _, t := range f.facets {
			on := 0
			for _, v := range bm.Tris[t] {
				if !onBase[v] {
					if !(pl.depthLower(bm.Verts[v]) > beta) {
						return false
					}
					continue
				}
				on++
				if corners[v] {
					continue
				}
				corners[v] = true
				for _, x := range op.around.at(bm, v) {
					if s := bm.Src[x]; s != base && !in[s] {
						if rings.byFace[[2]int{s, base}] != nil {
							return false // an earlier reading from s failed before it reached this face
						}
						in[s] = true
						ring.members = append(ring.members, s)
					}
				}
			}
			if on == 3 {
				return false
			}
		}
	}
	for v := range corners {
		for _, t := range op.around.at(bm, v) {
			if bm.Src[t] != base && !bm.cornerDrops(op, t, v, base, onBase, pl) {
				return false
			}
		}
	}
	return true
}

// cornerDrops reads the edges of facet t of a ring at the corner v on F that t shares with another face of the ring.
// Such an edge (v, m) leaves P when its true far end lies below P. It does unless every other true edge at that end also
// comes from a corner u of F: the end then lies within the facets' bound w of both held edges, and where it is not below
// P it lies within w·(1 + length/depth) of v and, by the same reading, of u. Corners farther apart than the sum of the
// two exclude that.
func (bm *BoolMesh) cornerDrops(op *flushOperand, t, v, base int, onBase map[int]bool, pl seatPlane) bool {
	// reach is how far from corner a the true edge of facet x's edge (a, m) can still touch P.
	reach := func(x, twin, a, m int) float64 {
		w := max(bm.FacetBound[x], bm.FacetBound[twin])
		length := proofbound.DvLenUpper(proof.DvSub(proof.DyVec(bm.Verts[m]), proof.DyVec(bm.Verts[a])))
		return proofbound.ProductUpper(w, proofbound.AbsSumUpper(1, proofbound.DivUpper(length, pl.depthLower(bm.Verts[m]))))
	}
	for k := range 3 {
		a, b := bm.Tris[t][k], bm.Tris[t][(k+1)%3]
		if a != v && b != v {
			continue
		}
		twin, ok := bm.TwinFacet(t, k)
		if !ok {
			return false
		}
		if bm.Src[twin] == bm.Src[t] || bm.Src[twin] == base {
			continue
		}
		m := a + b - v
		if onBase[m] {
			return false
		}
		own := reach(t, twin, v, m)
		for _, x := range op.around.at(bm, m) {
			for j := range 3 {
				p, q := bm.Tris[x][j], bm.Tris[x][(j+1)%3]
				if p != m && q != m {
					continue
				}
				u := p + q - m
				if u == v || !onBase[u] {
					continue
				}
				across, ok := bm.TwinFacet(x, j)
				if !ok {
					return false
				}
				if bm.Src[across] == bm.Src[x] {
					continue
				}
				both := proofbound.AbsSumUpper(own, reach(x, across, u, m))
				apart := proof.DvSub(proof.DyVec(bm.Verts[u]), proof.DyVec(bm.Verts[v]))
				if proofbound.IsNonFinite(both) || !proof.DySquareAtMost(math.Nextafter(both, math.Inf(1)), proof.DvDot(apart, apart)) {
					return false
				}
			}
		}
	}
	return true
}

// seatPlane is the exact plane of a held facet: its first corner o, its outward normal n, unscaled, and an upper bound
// of n's length.
type seatPlane struct {
	o, n   proof.DyV3
	length float64
}

func newSeatPlane(bm *BoolMesh, t int) seatPlane {
	tri := bm.Tris[t]
	o := proof.DyVec(bm.Verts[tri[0]])
	n := proof.DvCross(proof.DvSub(proof.DyVec(bm.Verts[tri[1]]), o), proof.DvSub(proof.DyVec(bm.Verts[tri[2]]), o))
	return seatPlane{o: o, n: n, length: proofbound.DvLenUpper(n)}
}

// normal is the unit normal rounded from the exact one, so it is right to a few ulps however thin the facet is.
func (pl seatPlane) normal() (r3.Vec, bool) {
	x, _ := pl.n[0].Float64()
	y, _ := pl.n[1].Float64()
	z, _ := pl.n[2].Float64()
	return r3.NewVec(x, y, z).Normalize()
}

// depthLower is a lower bound of how far p lies below the plane, on the side n points away from, or 0 when p does not lie
// strictly below it or no positive bound is found. The normal is exact: a thin facet's float normal may point anywhere.
func (pl seatPlane) depthLower(p r3.Vec) float64 {
	h := proof.DvDot(pl.n, proof.DvSub(pl.o, proof.DyVec(p)))
	if h.Sign() <= 0 {
		return 0
	}
	num, _ := h.Float64()
	depth := math.Nextafter(math.Nextafter(num, 0)/pl.length, 0)
	if proofbound.IsNonFinite(num) || proofbound.IsNonFinite(pl.length) || !(depth > 0) {
		return 0
	}
	return depth
}

// flushOperand is bm's side of the attempt's flush reading, which knows which source faces are truly flat, or nil.
func (bm *BoolMesh) flushOperand() *flushOperand {
	if bm.Flush == nil {
		return nil
	}
	for _, op := range bm.Flush.ops {
		if op != nil && op.bm == bm {
			return op
		}
	}
	return nil
}

// vertexFacets lists the facets at each vertex of one mesh, read on first use.
type vertexFacets struct {
	start, facets []int
}

func (vf *vertexFacets) at(bm *BoolMesh, v int) []int {
	if vf.start == nil {
		vf.start = make([]int, len(bm.Verts)+1)
		for _, tri := range bm.Tris {
			for _, x := range tri {
				vf.start[x+1]++
			}
		}
		for x := range bm.Verts {
			vf.start[x+1] += vf.start[x]
		}
		vf.facets = make([]int, 3*len(bm.Tris))
		next := append([]int(nil), vf.start...)
		for t, tri := range bm.Tris {
			for _, x := range tri {
				vf.facets[next[x]] = t
				next[x]++
			}
		}
	}
	return vf.facets[vf.start[v]:vf.start[v+1]]
}
