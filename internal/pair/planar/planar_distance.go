package planar

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proof"
)

func (k *planarKernel) addSite(site contactSite) {
	if k.seen == nil {
		k.seen = make(map[PlanarContact]struct{})
	}
	if _, ok := k.seen[site.contact]; ok {
		return
	}
	k.seen[site.contact] = struct{}{}
	k.sites = append(k.sites, site)
}

// offer folds one candidate squared distance into the running minimum.
func (k *planarKernel) offer(d frac) {
	if !k.hasBest || fracCmp(d, k.best) < 0 {
		k.best, k.bestUp, k.bestLo, k.hasBest = d, fracAbove(d), fracBelow(d), true
		k.nearest = k.cur
	}
}

// endpointOfferPruned skips an endpoint-to-segment offer only when one outward
// box axis proves the endpoint farther than the current best. The one-axis
// lower bound is deliberately cheaper than the general box distance test.
func (k *planarKernel) endpointOfferPruned(point, segment *floatBox) bool {
	if !k.hasBest {
		return false
	}
	for axis := range 3 {
		var gap float64
		switch {
		case point.hi[axis] < segment.lo[axis]:
			gap = nonnegative(subDown(segment.lo[axis], point.hi[axis]))
		case segment.hi[axis] < point.lo[axis]:
			gap = nonnegative(subDown(point.lo[axis], segment.hi[axis]))
		default:
			continue
		}
		if nonnegative(mulDown(gap, gap)) > k.bestUp {
			return true
		}
	}
	return false
}

// pruned reports whether a box pair is provably farther than the current
// minimum, or than the cap, so no candidate inside it can lower the minimum or
// touch. Every offered candidate has a nonnegative numerator, so boxes that
// are not apart (gap zero) are never pruned, and against a zero minimum over a
// positive denominator any boxes apart are. fa and fb are the boxes' outward
// float copies. A float gap already past a bound's float copy prunes without
// an exact test (planar_prune.go): that bound is at least zero, so a float gap
// past it also proves the boxes apart.
func (k *planarKernel) pruned(alo, ahi, blo, bhi [3]proof.Dyadic, fa, fb floatBox) bool {
	if result, decided := k.prunedFloat(fa, fb); decided {
		return result
	}
	return k.prunedExact(alo, ahi, blo, bhi)
}

func (k *planarKernel) prunedFloat(fa, fb floatBox) (bool, bool) {
	up, bounded := k.boundUp()
	if !bounded {
		return false, true
	}
	if gapSquaredBelowLimit(fa, fb, up) > up {
		return true, true
	}
	if fa.tight && fb.tight && k.clearlyWithin(fa, fb) {
		return false, true
	}
	return false, false
}

func (k *planarKernel) prunedExact(alo, ahi, blo, bhi [3]proof.Dyadic) bool {
	if !boxesApart(alo, ahi, blo, bhi) {
		return false
	}
	var gap *frac
	beyond := func(bound frac) bool {
		if bound.num.Sign() == 0 && bound.den.Sign() > 0 {
			return true
		}
		if gap == nil {
			gap = &frac{num: boxGapSquared(alo, ahi, blo, bhi), den: proof.DyInt(1)}
		}
		return fracCmp(*gap, bound) > 0
	}
	return (k.hasBest && beyond(k.best)) || (k.hasCap && beyond(k.cap))
}

// clearlyWithin reports whether two tight boxes' squared gap is proven below
// every bound that is set, so neither exact comparison below could find the
// gap beyond it and pruned would answer false. A bound whose float lower copy
// is zero never qualifies, so the zero bound's rule stays with the exact test.
func (k *planarKernel) clearlyWithin(fa, fb floatBox) bool {
	gap := gapSquaredAbove(fa, fb)
	return (!k.hasBest || gap < k.bestLo) && (!k.hasCap || gap < k.capLo)
}

// boundUp returns the least float upper bound among the running minimum's and
// the cap's, and false when neither is set.
func (k *planarKernel) boundUp() (float64, bool) {
	switch {
	case k.hasBest && k.hasCap:
		return math.Min(k.bestUp, k.capUp), true
	case k.hasBest:
		return k.bestUp, true
	case k.hasCap:
		return k.capUp, true
	}
	return 0, false
}

// distances computes the exact minimum squared distance over vertex-facet
// and edge-edge candidates and records every zero-distance site. The scan
// visits each vertex against the facets, and each edge of a against the
// edges of b, in index order; a box tree skips the boxes past the bound
// (planar_prune.go).
func (k *planarKernel) distances() error {
	k.a.floatBoxes()
	k.b.floatBoxes()
	k.applyHint()
	if !k.noSeed {
		k.seedCap()
	}
	return k.scan()
}

func (k *planarKernel) scan() error {
	var near []int
	for _, side := range [][2]*planarPrep{{k.a, k.b}, {k.b, k.a}} {
		verts, tris := side[0], side[1]
		tree := tris.boxTree()
		for v, point := range verts.s.Verts {
			near = tree.queryWithin(verts.vertBox[v], k.limitUp(), near)
			if err := k.poll(); err != nil {
				return err
			}
			for _, t := range near {
				if err := k.poll(); err != nil {
					return err
				}
				prune, decided := k.prunedFloat(verts.vertBox[v], tris.triBox[t])
				if !decided {
					lo, hi := tris.triangleBounds(t)
					prune = k.prunedExact(point, point, lo, hi)
				}
				if prune {
					continue
				}
				k.cur = vertexFacetHint(verts == k.b, v, t)
				k.vertexFacet(verts, v, tris, t)
				if k.stopAtCap && k.hasBest && fracCmp(k.best, k.cap) <= 0 {
					k.withinCap = true
					return nil
				}
			}
		}
	}
	tree := k.b.edgeBoxTree()
	for ea := range k.a.edges {
		near = tree.queryWithin(k.a.edgeBox[ea], k.limitUp(), near)
		if err := k.poll(); err != nil {
			return err
		}
		for _, eb := range near {
			if err := k.poll(); err != nil {
				return err
			}
			prune, decided := k.prunedFloat(k.a.edgeBox[ea], k.b.edgeBox[eb])
			if !decided {
				alo, ahi := k.a.edgeBounds(ea)
				blo, bhi := k.b.edgeBounds(eb)
				prune = k.prunedExact(alo, ahi, blo, bhi)
			}
			if prune {
				continue
			}
			k.cur = PlanarHint{kind: hintEdgeEdge, i: ea, j: eb}
			k.edgeEdge(ea, eb)
			if k.stopAtCap && k.hasBest && fracCmp(k.best, k.cap) <= 0 {
				k.withinCap = true
				return nil
			}
		}
	}
	return nil
}

// limitUp is the float bound a box tree query prunes past: boundUp's, or
// +Inf while neither a minimum nor a cap is set, which prunes nothing. The
// bound only falls as the scan goes on, so a box a query prunes is one the
// scan would prune when it reached it.
func (k *planarKernel) limitUp() float64 {
	if up, bounded := k.boundUp(); bounded {
		return up
	}
	return math.Inf(1)
}

// vertexFacet offers the distance from a vertex to a facet's plane when its
// projection lies in the closed facet; projections outside are covered by
// the edge-edge candidates. A zero distance records a site at the vertex.
// Each side sign is edgeSide's, read through the triangle's side planes and
// their float pre-test (planar_prune.go).
func (k *planarKernel) vertexFacet(verts *planarPrep, v int, tris *planarPrep, t int) {
	point := verts.s.Verts[v]
	tri := tris.s.Tris[t]
	normal := tris.normal[t]
	planes, boxes := tris.sidePlanes(t)
	var sides [3]int
	for i := range 3 {
		sign, ok := floatDotSign(verts.vertBox[v], tris.vertBox[tri[i]], boxes[i])
		if !ok {
			sign = proof.DvDot(proof.DvSub(point, tris.s.Verts[tri[i]]), planes[i]).Sign()
		}
		sides[i] = sign
		if sides[i] < 0 {
			return
		}
	}
	height := proof.DvDot(normal, proof.DvSub(point, tris.s.Verts[tri[0]]))
	k.offer(frac{num: proof.DyMul(height, height), den: proof.DvDot(normal, normal)})
	if height.Sign() != 0 {
		return
	}
	var onTri PlanarFeature
	zeros := 0
	for i := range 3 {
		if sides[i] == 0 {
			zeros++
		}
	}
	switch zeros {
	case 0:
		onTri = PlanarFeature{Kind: FeatureFacet, Facet: t}
	case 1:
		for i := range 3 {
			if sides[i] == 0 {
				u, w := tri[i], tri[(i+1)%3]
				onTri = PlanarFeature{Kind: FeatureEdge, Edge: [2]int{min(u, w), max(u, w)}}
			}
		}
	default:
		for i := range 3 {
			if sides[i] == 0 && sides[(i+2)%3] == 0 {
				onTri = PlanarFeature{Kind: FeatureVertex, Vertex: tri[i]}
			}
		}
	}
	fv := PlanarFeature{Kind: FeatureVertex, Vertex: v}
	contact := PlanarContact{A: fv, B: onTri}
	if verts == k.b {
		contact = PlanarContact{A: onTri, B: fv}
	}
	k.addSite(contactSite{contact: contact, at: dyPoint(point)})
}

// edgeEdge offers the exact squared distance between two segments: the four
// endpoint-to-segment distances, and the line distance when the closest pair
// is interior to both. An interior crossing records a site at the crossing; a
// collinear overlap records a site at its midpoint along its direction.
func (k *planarKernel) edgeEdge(edgeAI, edgeBI int) {
	edgeA, edgeB := k.a.edges[edgeAI], k.b.edges[edgeBI]
	p0, p1 := k.a.s.Verts[edgeA[0]], k.a.s.Verts[edgeA[1]]
	q0, q1 := k.b.s.Verts[edgeB[0]], k.b.s.Verts[edgeB[1]]
	d1, d2 := proof.DvSub(p1, p0), proof.DvSub(q1, q0)
	r := proof.DvSub(p0, q0)
	a, c := proof.DvDot(d1, d1), proof.DvDot(d2, d2)
	if !k.endpointOfferPruned(&k.a.vertBox[edgeA[0]], &k.b.edgeBox[edgeBI]) {
		k.offer(pointSegmentRelative(r, d2, c))
	}
	if !k.endpointOfferPruned(&k.a.vertBox[edgeA[1]], &k.b.edgeBox[edgeBI]) {
		k.offer(pointSegmentRelative(proof.DvSub(p1, q0), d2, c))
	}
	if !k.endpointOfferPruned(&k.b.vertBox[edgeB[0]], &k.a.edgeBox[edgeAI]) {
		k.offer(pointSegmentRelative(proof.DvSub(q0, p0), d1, a))
	}
	if !k.endpointOfferPruned(&k.b.vertBox[edgeB[1]], &k.a.edgeBox[edgeAI]) {
		k.offer(pointSegmentRelative(proof.DvSub(q1, p0), d1, a))
	}
	cross := proof.DvCross(d1, d2)
	contact := PlanarContact{A: PlanarFeature{Kind: FeatureEdge, Edge: edgeA},
		B: PlanarFeature{Kind: FeatureEdge, Edge: edgeB}}
	if proof.DvIsZero(cross) {
		if !proof.DvIsZero(proof.DvCross(r, d1)) {
			return
		}
		t0 := proof.DvDot(proof.DvSub(q0, p0), d1)
		t1 := proof.DvDot(proof.DvSub(q1, p0), d1)
		lo, hi := proof.DyMax(proof.DyZero(), proof.DyMin(t0, t1)), proof.DyMin(a, proof.DyMax(t0, t1))
		if proof.DyCmp(lo, hi) >= 0 {
			return
		}
		w := proof.DyMul(proof.DyInt(2), a)
		mid := hpoint{x: proof.DvAdd(dvScale(p0, w), dvScale(d1, proof.DyAdd(lo, hi))), w: w}
		k.addSite(contactSite{contact: contact, at: mid, dir: d1, cell: true})
		return
	}
	b := proof.DvDot(d1, d2)
	d, e := proof.DvDot(d1, r), proof.DvDot(d2, r)
	den := proof.DvDot(cross, cross)
	s := proof.DySubScalar(proof.DyMul(b, e), proof.DyMul(c, d))
	t := proof.DySubScalar(proof.DyMul(a, e), proof.DyMul(b, d))
	if s.Sign() <= 0 || proof.DyCmp(s, den) >= 0 || t.Sign() <= 0 || proof.DyCmp(t, den) >= 0 {
		return
	}
	height := proof.DvDot(r, cross)
	k.offer(frac{num: proof.DyMul(height, height), den: den})
	if height.Sign() != 0 {
		return
	}
	at := hpoint{x: proof.DvAdd(dvScale(p0, den), dvScale(d1, s)), w: den}
	k.addSite(contactSite{contact: contact, at: at})
}

// pointSegment is the exact squared distance from x to the segment s0s1.
func pointSegment(x, s0, s1 proof.DyV3) frac {
	d := proof.DvSub(s1, s0)
	rel := proof.DvSub(x, s0)
	return pointSegmentRelative(rel, d, proof.DvDot(d, d))
}

func pointSegmentRelative(rel, d proof.DyV3, den proof.Dyadic) frac {
	t := proof.DvDot(rel, d)
	one := proof.DyInt(1)
	switch {
	case t.Sign() <= 0:
		return frac{num: proof.DvDot(rel, rel), den: one}
	case proof.DyCmp(t, den) >= 0:
		far := proof.DvSub(rel, d)
		return frac{num: proof.DvDot(far, far), den: one}
	default:
		return frac{num: proof.DySubScalar(proof.DyMul(proof.DvDot(rel, rel), den), proof.DyMul(t, t)), den: den}
	}
}
