package retainedblend

import (
	"slices"

	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// A closed rim's cylinder-wall cut gives each cut vertex the bound of the held
// facet it cuts plus the strip tolerance, so a facet it emits carries that
// bound over its whole length, though only the band beside the cut needs it.
// Where clearance would refuse a pair, partsClear divides such a facet into a
// near part beside the cut, which keeps the facet's bound B, and a far part
// that takes δ(t) + slack, where t is the held facet it is a part of and δ(t)
// is t's facet bound. No vertex, facet, bound or payload changes.
//
// The division is sound. Let d(x) be the depth of x from the rim's plane, along
// the unit rim axis toward the kept wall, M the largest held depth of any wall
// vertex the cut removes and of any vertex the cut makes, and D the largest
// facet bound of any held wall facet the cut removes all or part of. The far
// part of an emitted facet of bound B starts at depth L = M + max(D, B) + B,
// past rounding. A rim vertex may be cut at a replaced height (rimDepth), so it
// can lie deeper than any chord; M is read from held positions. The blend only removes
// surface from the wall, so a true point p of the new wall outside the blend
// face is a true point of the held one, and some q of some held facet t has
// |p − q| ≤ δ(t).
//
//   - q lies in the part of t the cut keeps. An emitted facet of t holds q. Its
//     bound is at least δ(t), because its cut vertices take at least the bounds
//     of both ends of the edges they cut. So p is within that bound of its near
//     part, or within δ(t) of its far part.
//   - q lies in the removed part of any held facet t. Every removed point of t
//     is in the hull of its removed corners and cut vertices, and depth is
//     linear, so d(q) ≤ M; and δ(t) ≤ D. The rewrite's claim gives a q' of an
//     emitted facet of bound B with |p − q'| ≤ B. Then d(q') ≤ M + D + B ≤ L,
//     so q' lies in that facet's near part. The two facets need not be the
//     same or neighbours.
//
// So every true wall point lies within a near part's bound of that part or
// within a far part's bound of that part. If the true pieces of two facets
// touched, two of their parts would lie within the sum of their bounds, and
// partsClear proves that no two do.

// rimCut is what one closed rim's cylinder-wall cut says of every facet it
// emits: the unit rim axis toward the kept wall (down), D, the largest facet
// bound of the held wall facets it removes all or part of (reach), and M.
type rimCut struct {
	down  r3.Vec
	reach float64
	// from is a point at depth zero, and deep the largest depth of the removed surface (removedDepth).
	from r3.Vec
	deep float64
}

// clippedFacet is what a wall cut knows of one facet it emitted: delta, the
// facet bound of the held facet t it is a part of, and cut, both ends of the
// chord the cut made across t, whether or not the facet holds both. The zero
// value is a facet no wall cut emitted, which is never divided.
type clippedFacet struct {
	*rimCut
	delta float64
	cut   [2]int
}

// clip is the clippedFacet of the emitted facet at index at.
type clip struct {
	at int
	clippedFacet
}

// scanPart is a part of a scanned facet and how far the true face may lie from
// it.
type scanPart struct {
	tri   [3]r3.Vec
	bound float64
}

// parts divides facet i, of facet bound bound, at depth L below its wall cut.
// It returns the whole facet where no wall cut emitted it, where delta leaves
// nothing to gain, or where an edge from a cut corner does not reach depth L.
func (s *contactScan) parts(i int, bound float64) []scanPart {
	whole := []scanPart{{s.corners(i), bound}}
	k := i - s.kept
	if k < 0 || k >= len(s.clipped) || !(s.clipped[k].delta > 0) {
		return whole
	}
	c := s.clipped[k]
	far := proofbound.AbsSumUpper(c.delta, s.slack)
	if !(far < bound) {
		return whole
	}
	depth := func(p r3.Vec) float64 { return p.Sub(c.from).Dot(c.down) }
	level := proofbound.AbsSumUpper(c.deep, max(c.reach, bound), bound,
		proofbound.ProductUpper(4, s.slack))
	t := s.tris[i]
	isCut := func(k int) bool { return slices.Contains(c.cut[:], t[k]) }
	// at is the point of the edge from cut corner hi to kept corner lo just past
	// depth L.
	at := func(hi, lo int) (r3.Vec, bool) {
		a, b := s.verts[t[hi]], s.verts[t[lo]]
		da, db := depth(a), depth(b)
		want := proofbound.AbsSumUpper(level, level/1024)
		if !(db > want) || !(da < want) {
			return r3.Vec{}, false
		}
		x := a.Add(b.Sub(a).Scale((want - da) / (db - da)))
		return x, depth(x) >= level
	}
	n := 0
	for k := range 3 {
		if isCut(k) {
			n++
		}
	}
	for u := range 3 {
		p, q := (u+1)%3, (u+2)%3
		if n == 1 && isCut(u) {
			x, okx := at(u, p)
			y, oky := at(u, q)
			if !okx || !oky {
				return whole
			}
			return []scanPart{
				{[3]r3.Vec{s.verts[t[u]], x, y}, bound},
				{[3]r3.Vec{x, s.verts[t[p]], s.verts[t[q]]}, far},
				{[3]r3.Vec{x, s.verts[t[q]], y}, far},
			}
		}
		if n == 2 && !isCut(u) {
			x, okx := at(p, u)
			y, oky := at(q, u)
			if !okx || !oky {
				return whole
			}
			return []scanPart{
				{[3]r3.Vec{s.verts[t[p]], s.verts[t[q]], y}, bound},
				{[3]r3.Vec{s.verts[t[p]], y, x}, bound},
				{[3]r3.Vec{x, y, s.verts[t[u]]}, far},
			}
		}
	}
	return whole
}

// partsClear reports whether every part of facet i is proven to lie farther
// from every part of facet j than their two bounds together. It is false at
// once where neither facet divides, since the whole facets' proof has failed.
func (s *contactScan) partsClear(run *meshbool.DistanceRun, i, j int, bi, bj float64) bool {
	pi, pj := s.parts(i, bi), s.parts(j, bj)
	if len(pi) == 1 && len(pj) == 1 {
		return false
	}
	for _, a := range pi {
		for _, b := range pj {
			pad := proofbound.AbsSumUpper(max(a.bound, b.bound), min(a.bound, b.bound), s.slack)
			if !run.Exceeds(a.tri, b.tri, pad) {
				return false
			}
		}
	}
	return true
}
