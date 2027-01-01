package planar

import (
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/r3"
)

// crossings records every certified transversal crossing in both directions
// and every matching coplanar facet overlap in k.crossed, and every coplanar
// edge-in-facet chord and opposed coplanar facet pair as a contact site, until
// no later step reads one (sitesUnread). Any recorded crossing proves an
// overlap. A float box pair apart skips a pair as its exact boxes would
// (planar_prune.go). The box trees keep only pairs whose float boxes are not
// apart, and two tight float boxes are the exact boxes, so the exact box test
// runs only when one of the two is not tight.
func (k *planarKernel) crossings() error {
	k.a.floatBoxes()
	k.b.floatBoxes()
	var near []int
	for _, side := range [][2]*planarPrep{{k.a, k.b}, {k.b, k.a}} {
		edges, tris := side[0], side[1]
		tree := tris.boxTree()
		for e, edge := range edges.edges {
			near = tree.query(edges.edgeBox[e], near)
			if err := k.poll(); err != nil {
				return err
			}
			for _, t := range near {
				if err := k.poll(); err != nil {
					return err
				}
				if !edges.edgeBox[e].tight || !tris.triBox[t].tight {
					elo, ehi := edges.edgeBounds(e)
					tlo, thi := tris.triangleBounds(t)
					if boxesApart(elo, ehi, tlo, thi) {
						continue
					}
				}
				sp, sq := crossingPlaneSign(tris, t, edges, edge[0]), crossingPlaneSign(tris, t, edges, edge[1])
				if sp*sq < 0 && edgeThroughInterior(tris, t, edges, edge) {
					edgePart := CrossingPart{Edge: true, Ends: edge, Facets: edges.edgeFacets[e]}
					facetPart := CrossingPart{Facets: [2]int{t, t}}
					crossing := PlanarCrossing{A: edgePart, B: facetPart}
					if edges == k.b {
						crossing = PlanarCrossing{A: facetPart, B: edgePart}
					}
					k.crossed = append(k.crossed, crossing)
					if k.stopAtCross {
						return nil
					}
					continue
				}
				// An edge between two corners of the facet lies on its boundary, so it
				// has no point strictly inside.
				if sp == 0 && sq == 0 && !k.sitesUnread() &&
					(cornerAt(tris, t, edges, edge[0]) < 0 || cornerAt(tris, t, edges, edge[1]) < 0) &&
					!sidePlanesRejectEdge(edges, e, tris, t) {
					k.edgeInFacet(edges, edge, tris, t)
				}
			}
		}
	}
	tree := k.b.boxTree()
	for ta := range k.a.s.Tris {
		near = tree.query(k.a.triBox[ta], near)
		if err := k.poll(); err != nil {
			return err
		}
		for _, tb := range near {
			if err := k.poll(); err != nil {
				return err
			}
			if !k.a.triBox[ta].tight || !k.b.triBox[tb].tight {
				alo, ahi := k.a.triangleBounds(ta)
				blo, bhi := k.b.triangleBounds(tb)
				if boxesApart(alo, ahi, blo, bhi) {
					continue
				}
			}
			if !facetsCoplanar(k.a, ta, k.b, tb) {
				continue
			}
			// Most coplanar pairs do not overlap, so the exact product of the
			// normals waits for one that does, unless it alone skips the pair.
			unread := k.sitesUnread()
			if !unread && !coplanarAreaOverlap(k.a, ta, k.b, tb) {
				continue
			}
			matching := proof.DvDot(k.a.normal[ta], k.b.normal[tb]).Sign() > 0
			if unread && (!matching || !coplanarAreaOverlap(k.a, ta, k.b, tb)) {
				continue
			}
			if matching {
				k.crossed = append(k.crossed, PlanarCrossing{
					A: CrossingPart{Facets: [2]int{ta, ta}},
					B: CrossingPart{Facets: [2]int{tb, tb}},
				})
				if k.stopAtCross {
					return nil
				}
				continue
			}
			// Opposed coplanar facets put the two materials on opposite
			// sides of one plane; their shared interior needs no local test.
			k.addSite(contactSite{contact: PlanarContact{
				A: PlanarFeature{Kind: FeatureFacet, Facet: ta},
				B: PlanarFeature{Kind: FeatureFacet, Facet: tb},
			}, skipLocal: true})
		}
	}
	return nil
}

// sitesUnread reports that classify returns before it reads any contact site:
// a recorded crossing already proves Overlapping, and under stopAtCap the
// distance scan alone decides. The crossing scan then adds no more sites.
func (k *planarKernel) sitesUnread() bool { return k.stopAtCap || len(k.crossed) > 0 }

// cornerAt returns which corner of facet t is the very point of vertex v of
// verts, or -1 when the float boxes do not prove one. Equal tight boxes are
// equal exact points, and a point at a corner needs no arithmetic to place.
func cornerAt(tris *planarPrep, t int, verts *planarPrep, v int) int {
	x := &verts.vertBox[v]
	if !x.tight {
		return -1
	}
	for i, u := range tris.s.Tris[t] {
		if at := &tris.vertBox[u]; at.tight && at.lo == x.lo {
			return i
		}
	}
	return -1
}

// crossingPlaneSign returns the exact sign of the vertex against the facet
// plane. The adaptive orientation uses exact float coordinates when available.
// For other coordinates an outward dot enclosure may still prove the sign.
func crossingPlaneSign(tris *planarPrep, t int, verts *planarPrep, v int) int {
	tri := &tris.s.Tris[t]
	a, b, c := &tris.vertBox[tri[0]], &tris.vertBox[tri[1]], &tris.vertBox[tri[2]]
	d := &verts.vertBox[v]
	if cornerAt(tris, t, verts, v) >= 0 {
		return 0
	}
	if a.tight && b.tight && c.tight && d.tight {
		if sign, decided := proof.OrientSignFloat(boxPoint(a), boxPoint(b), boxPoint(c), boxPoint(d)); decided {
			return sign
		}
	} else if sign, decided := floatDotSign(*d, *a, tris.normalBox[t]); decided {
		return sign
	}
	return proof.DvDot(tris.normal[t], proof.DvSub(verts.s.Verts[v], tris.s.Verts[tri[0]])).Sign()
}

// boxPoint reads the exact vertex of a tight vertex box.
func boxPoint(b *floatBox) r3.Vec { return r3.NewVec(b.lo[0], b.lo[1], b.lo[2]) }

// sidePlanesRejectEdge skips the exact coplanar edge test only when one
// outward interval proves the whole edge box lies outside a triangle side.
func sidePlanesRejectEdge(edges *planarPrep, e int, tris *planarPrep, t int) bool {
	_, sideBoxes := tris.sidePlanes(t)
	tri := tris.s.Tris[t]
	for i := range 3 {
		if sign, decided := floatDotSign(edges.edgeBox[e], tris.vertBox[tri[i]], sideBoxes[i]); decided && sign < 0 {
			return true
		}
	}
	return false
}

// edgeThroughInterior reports whether the line pq passes strictly inside
// triangle t: the three edge orientations share one nonzero sign.
func edgeThroughInterior(tris *planarPrep, t int, edges *planarPrep, edge [2]int) bool {
	tri := tris.s.Tris[t]
	a, b := &edges.vertBox[edge[0]], &edges.vertBox[edge[1]]
	if a.tight && b.tight && tris.triBox[t].tight {
		sign := 0
		for i := range 3 {
			c, d := &tris.vertBox[tri[i]], &tris.vertBox[tri[(i+1)%3]]
			s, decided := proof.OrientSignFloat(boxPoint(a), boxPoint(b), boxPoint(c), boxPoint(d))
			if !decided {
				break
			}
			if s == 0 || (sign != 0 && s != sign) {
				return false
			}
			if i == 2 {
				return true
			}
			sign = s
		}
	}
	p, q := edges.s.Verts[edge[0]], edges.s.Verts[edge[1]]
	d := proof.DvSub(q, p)
	sign := 0
	for i := range 3 {
		u, w := tris.s.Verts[tri[i]], tris.s.Verts[tri[(i+1)%3]]
		s := proof.DvDot(d, proof.DvCross(proof.DvSub(u, p), proof.DvSub(w, p))).Sign()
		if s == 0 || (sign != 0 && s != sign) {
			return false
		}
		sign = s
	}
	return true
}

// coplanarAreaOverlap reports whether two coplanar triangles share a
// positive-area region: no edge line of either weakly separates them.
func coplanarAreaOverlap(a *planarPrep, ta int, b *planarPrep, tb int) bool {
	separates := func(p *planarPrep, t int, other *planarPrep, ot int) bool {
		// A facet's side planes are built only for a vertex that is not one of
		// its own corners.
		var planes *[3]proof.DyV3
		var boxes *[3]floatBox
		var corner [3]int
		for j, v := range other.s.Tris[ot] {
			corner[j] = cornerAt(p, t, other, v)
		}
		for i := range 3 {
			outside := true
			for j, v := range other.s.Tris[ot] {
				// Side i runs from corner i to the next: a corner on it is on
				// the plane, and the opposite corner is inside.
				if c := corner[j]; c >= 0 {
					if c != i && c != (i+1)%3 {
						outside = false
						break
					}
					continue
				}
				if planes == nil {
					planes, boxes = p.sidePlanes(t)
				}
				if vertexSide(p, t, i, &planes[i], &boxes[i], other, v) > 0 {
					outside = false
					break
				}
			}
			if outside {
				return true
			}
		}
		return false
	}
	return !separates(a, ta, b, tb) && !separates(b, tb, a, ta)
}

// vertexSide is edgeSide of other's vertex v against edge i of triangle t.
// plane and box are that edge's side plane and its float box (sidePlanes). A
// float evaluation decides the sign when its error cannot reach zero
// (planar_prune.go).
func vertexSide(p *planarPrep, t, i int, plane *proof.DyV3, box *floatBox, other *planarPrep, v int) int {
	u := p.s.Tris[t][i]
	x, at := &other.vertBox[v], &p.vertBox[u]
	if sign, decided := tightDotSign(x, at, box); decided {
		return sign
	}
	if sign, decided := floatDotSign(*x, *at, *box); decided {
		return sign
	}
	return proof.DvDot(proof.DvSub(other.s.Verts[v], p.s.Verts[u]), *plane).Sign()
}

// edgeInFacet records the open chord of a coplanar edge through a facet's
// interior. A chord that only reaches the facet's boundary is covered by the
// vertex and edge-edge sites.
func (k *planarKernel) edgeInFacet(edges *planarPrep, edge [2]int, tris *planarPrep, t int) {
	p, q := edges.s.Verts[edge[0]], edges.s.Verts[edge[1]]
	d := proof.DvSub(q, p)
	tri := tris.s.Tris[t]
	normal := tris.normal[t]
	lo, hi := frac{num: proof.DyZero(), den: proof.DyInt(1)}, frac{num: proof.DyInt(1), den: proof.DyInt(1)}
	for i := range 3 {
		u, w := tris.s.Verts[tri[i]], tris.s.Verts[tri[(i+1)%3]]
		at := proof.DvDot(proof.DvCross(proof.DvSub(w, u), proof.DvSub(p, u)), normal)
		slope := proof.DvDot(proof.DvCross(proof.DvSub(w, u), d), normal)
		switch slope.Sign() {
		case 0:
			if at.Sign() < 0 {
				return
			}
		case 1:
			bound := frac{num: proof.DyNeg(at), den: slope}
			if fracCmp(bound, lo) > 0 {
				lo = bound
			}
		default:
			bound := frac{num: at, den: proof.DyNeg(slope)}
			if fracCmp(bound, hi) < 0 {
				hi = bound
			}
		}
	}
	if fracCmp(lo, hi) >= 0 {
		return
	}
	// The chord midpoint t = (lo + hi) / 2 in homogeneous form.
	tw := proof.DyMul(proof.DyInt(2), proof.DyMul(lo.den, hi.den))
	tn := proof.DyAdd(proof.DyMul(lo.num, hi.den), proof.DyMul(hi.num, lo.den))
	mid := hpoint{x: proof.DvAdd(dvScale(p, tw), dvScale(d, tn)), w: tw}
	for i := range 3 {
		if edgeSide(normal, tris.s.Verts[tri[i]], tris.s.Verts[tri[(i+1)%3]], mid) <= 0 {
			return
		}
	}
	fe := PlanarFeature{Kind: FeatureEdge, Edge: edge}
	ff := PlanarFeature{Kind: FeatureFacet, Facet: t}
	contact := PlanarContact{A: fe, B: ff}
	if edges == k.b {
		contact = PlanarContact{A: ff, B: fe}
	}
	k.addSite(contactSite{contact: contact, at: mid, dir: d, cell: true})
}
