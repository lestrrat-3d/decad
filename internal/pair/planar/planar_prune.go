package planar

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proof"
)

// This file holds the float shortcuts of the planar relation (planar.go). None
// changes an answer. Each one stands in for an exact computation only where it
// yields the same answer as that computation.
//
//   - A float pre-test of every box test. A pair of outward float boxes
//     strictly apart on some axis proves the exact boxes apart (floatApart),
//     so the crossing scan skips the pair as the exact box test would, and a
//     point x/w whose outward float box (hpoint.floatBox) misses a triangle's
//     float box is outside the triangle's exact box, which pointInFacet
//     rejects.
//   - A float pre-test of the axis parity cast (planarKernel.cast). A ray
//     along a coordinate axis from p stays at p's two other coordinates. A
//     triangle whose float box misses p's on one of those axes lies wholly to
//     one side of the ray, so p's projection along the axis lies strictly
//     outside the triangle's projection. When that projection has nonzero
//     area (the triangle's normal has a nonzero component on the axis), the
//     three edge orientations around p then hold both signs, and the cast
//     skips the triangle as its exact signs would. A triangle seen edge-on
//     falls through to the exact test: when p lies in its plane, the exact
//     test reports an ambiguous ray.
//   - A float pre-test of the box prune. Each box carries an outward-rounded
//     float copy, and the running minimum carries a float upper bound. Each
//     float step rounds toward a weaker claim. When the float lower bound on
//     the boxes' squared gap still exceeds the minimum's upper bound, the exact
//     gap exceeds the exact minimum, so the exact prune would also prune. In
//     every other case the exact test decides, as before. The deep-vertex
//     scan (planarKernel.deepInside) skips a triangle the same way, against
//     the float upper bound of the squared margin.
//   - A hinted bound on the minimum. The caller may name one candidate pair,
//     usually the nearest pair of an earlier call (ClassifyPlanarHinted). Its
//     exact squared distance, when it offers one, is a candidate, so it is at
//     or above the exact minimum, and it prunes box pairs as the running
//     minimum does (the cap). It is never offered. Every box pair that holds
//     a candidate at the minimum has a squared gap at or below the minimum,
//     so at or below the cap, and is scanned as before. In particular the
//     first such candidate in scan order is still the first one to reach the
//     minimum, so the recorded minimum is the same fraction. Every
//     zero-distance site lies in a box pair with a zero gap, which no bound
//     prunes, so the sites are the same, in the same order.
//   - The scan's own guess at the nearest pair (seedCap, planar_seed.go). Before
//     the scan, a walk over float vertex distances finds a nearby vertex pair,
//     and the vertices of each solid nearest to the other's are read against the
//     facets nearest to them, and the nearest of those facets' corners; the
//     least exact distance found lowers the cap, as a hint's does, whether or
//     not the caller named one.
//     The cap is a candidate's exact distance, so every argument above holds
//     for it and the answers are the same with or without the guess.
//   - Box trees. The crossing, distance and deep-vertex scans ask a tree over
//     the other solid's facet, or edge, float boxes (planar_boxtree.go) for the
//     boxes the pre-test above keeps, in index order, instead of testing every
//     one. A node's box holds its boxes, so a node the pre-test prunes holds
//     none that it keeps. The visit order is unchanged; a scan polls once per
//     query and once per box kept. The deep-vertex scan's casts ask, per ray
//     axis, a tree over the facet boxes with that axis collapsed for the
//     facets the axis pre-test keeps, and add every facet seen edge-on
//     (axisCastIndex), so each ray reads the facets castAlong reads.
//   - Crossing signs (planar_crossing.go). The facet-plane and transverse
//     edge-interior tests use certified orientations when their coordinates
//     are exactly representable as floats. For other facet-plane inputs an
//     outward dot enclosure decides the sign if it excludes zero. Uncertain
//     signs use the dyadic formulas.
//   - The deep-vertex scan's outer box. A closed solid lies in the union of
//     its facet boxes, so a vertex whose float box misses that union is
//     outside the solid, never deep, and needs no scan or cast.
//   - Per-triangle side planes for the vertex-facet test. The edge test
//     ((w−u)×(x−u))·n equals (x−u)·(n×(w−u)) exactly, by the scalar triple
//     product, so its sign is the same. The plane n×(w−u) is computed once per
//     triangle edge instead of once per vertex tested against it.
//   - A float pre-test of each side sign. The dot product (x−u)·m is enclosed
//     in a float interval from the outward float boxes of x, u and m, with
//     every operation rounded outward. An interval that excludes zero states
//     the exact sign. An interval that holds zero, or any NaN, defers to the
//     exact dot product. The coplanar overlap test of the crossing scan reads
//     its vertices against the same planes (vertexSide), after a cheaper float
//     test with a proven error for exact float points (tightDotSign).

// floatBox is a closed box rounded outward to floats: lo is at or below the
// exact lower corner and hi at or above the exact upper corner, on every axis.
// A coordinate whose float is not finite widens to an infinity on that side.
type floatBox struct {
	lo, hi [3]float64
	// tight is set when the float box is the exact box: every coordinate that
	// bounds it is a float. A tight box's float gap to another tight box is the
	// exact gap up to rounding, so it can be enclosed from above as well as
	// below (gapSquaredAbove). The zero value is not tight.
	tight bool
}

// floatBoxes fills p's outward float boxes for vertices, triangles, edges and
// normals. ClassifyPlanar fills them before its crossing scan, and
// PlanarDeepVertex before its deep-inside scans and casts.
func (p *planarPrep) floatBoxes() {
	if p.vertBox != nil {
		return
	}
	if p.shared != nil {
		p.sharedFloatBoxes()
		return
	}
	p.buildFloatBoxes()
}

// buildFloatBoxes computes floatBoxes' boxes into p.
func (p *planarPrep) buildFloatBoxes() {
	p.vertBox = make([]floatBox, len(p.s.Verts))
	for v, point := range p.s.Verts {
		p.vertBox[v] = pointFloatBox(point)
	}
	p.triBox = make([]floatBox, len(p.s.Tris))
	p.normalBox = make([]floatBox, len(p.normal))
	for t, tri := range p.s.Tris {
		p.triBox[t] = p.unionBox(tri[:])
		p.normalBox[t] = pointFloatBox(p.normal[t])
	}
	p.edgeBox = make([]floatBox, len(p.edges))
	for e, edge := range p.edges {
		p.edgeBox[e] = p.unionBox(edge[:])
	}
}

// boxTree returns the tree over p's triangle float boxes, built on first use.
// floatBoxes must have run.
func (p *planarPrep) boxTree() *boxTree {
	if p.triTree == nil {
		if p.shared != nil {
			p.triTree = sharedTree(&p.shared.triTree, p.triBox)
		} else {
			p.triTree = newBoxTree(p.triBox)
		}
	}
	return p.triTree
}

// edgeBoxTree returns the tree over p's edge float boxes, built on first use.
// floatBoxes must have run.
func (p *planarPrep) edgeBoxTree() *boxTree {
	if p.edgeTree == nil {
		if p.shared != nil {
			p.edgeTree = sharedTree(&p.shared.edgeTree, p.edgeBox)
		} else {
			p.edgeTree = newBoxTree(p.edgeBox)
		}
	}
	return p.edgeTree
}

// unionBox is the smallest float box holding the float boxes of the given
// vertices. It holds every exact vertex, so it holds their exact box.
func (p *planarPrep) unionBox(indices []int) floatBox {
	out := p.vertBox[indices[0]]
	for _, v := range indices[1:] {
		out.tight = out.tight && p.vertBox[v].tight
		for axis := range 3 {
			out.lo[axis] = minFloat(out.lo[axis], p.vertBox[v].lo[axis])
			out.hi[axis] = maxFloat(out.hi[axis], p.vertBox[v].hi[axis])
		}
	}
	return out
}

// pointFloatBox is the outward float box of the exact point v.
func pointFloatBox(v proof.DyV3) floatBox {
	var out floatBox
	out.tight = true
	for axis := range 3 {
		out.lo[axis], out.hi[axis] = proof.FloatBounds(v[axis])
		out.tight = out.tight && out.lo[axis] == out.hi[axis]
	}
	return out
}

// floatApart reports whether two float boxes are strictly apart along some
// axis. Each float box holds its exact box, so float boxes apart prove the
// exact boxes apart.
func floatApart(a, b floatBox) bool {
	for axis := range 3 {
		if a.hi[axis] < b.lo[axis] || b.hi[axis] < a.lo[axis] {
			return true
		}
	}
	return false
}

// floatApartOff reports whether two float boxes are strictly apart along an
// axis other than skip.
func floatApartOff(a, b floatBox, skip int) bool {
	for axis := range 3 {
		if axis != skip && (a.hi[axis] < b.lo[axis] || b.hi[axis] < a.lo[axis]) {
			return true
		}
	}
	return false
}

// floatBox returns an outward float box holding x/w, and false when the floats
// cannot bound it: w's float bounds hold zero, or a quotient is NaN.
func (h hpoint) floatBox() (floatBox, bool) {
	wlo, whi := proof.FloatBounds(h.w)
	if !(wlo > 0) && !(whi < 0) {
		return floatBox{}, false
	}
	var out floatBox
	for axis := range 3 {
		xlo, xhi := proof.FloatBounds(h.x[axis])
		lo, hi := divEnclosure(xlo, xhi, wlo, whi)
		if math.IsNaN(lo) || math.IsNaN(hi) {
			return floatBox{}, false
		}
		out.lo[axis], out.hi[axis] = lo, hi
	}
	return out, true
}

// divEnclosure encloses every quotient of a value in [a, b] by one in [c, d],
// an interval that excludes zero: the quotients lie between the least and
// greatest corner quotient. An infinity over an infinity makes both ends NaN.
func divEnclosure(a, b, c, d float64) (float64, float64) {
	lo := minFloat(minFloat(divDown(a, c), divDown(a, d)), minFloat(divDown(b, c), divDown(b, d)))
	hi := maxFloat(maxFloat(divUp(a, c), divUp(a, d)), maxFloat(divUp(b, c), divUp(b, d)))
	return lo, hi
}

// The directed operations below each round one float operation to nearest
// and then step the result one ulp outward. The exact result lies within half
// an ulp of the rounded one, so the step lands on the far side of it. An
// overflow to an infinity steps to MaxFloat64 toward zero, which the exact
// result also passes. A down result is at or below the exact result and an up
// result at or above it. The explicit float64 conversion of a product stops
// the compiler from fusing it into a later add, which would round differently.
func down(x float64) float64        { return proof.NextDown(x) }
func up(x float64) float64          { return proof.NextUp(x) }
func addDown(a, b float64) float64  { return down(a + b) }
func addUp(a, b float64) float64    { return up(a + b) }
func subDown(a, b float64) float64  { return down(a - b) }
func subUp(a, b float64) float64    { return up(a - b) }
func mulDown(a, b float64) float64  { return down(float64(a * b)) }
func mulUp(a, b float64) float64    { return up(float64(a * b)) }
func divDown(a, b float64) float64  { return down(a / b) }
func divUp(a, b float64) float64    { return up(a / b) }
func nonnegative(x float64) float64 { return maxFloat(x, 0) }

// minFloat is math.Min, bit for bit, at the cost of a NaN test and the
// compiler's inlined builtin min. The builtin differs from math.Min only when
// one operand is NaN and the other an infinity (math.Min(-Inf, NaN) is -Inf,
// the builtin gives NaN), so a NaN operand takes the math call.
func minFloat(a, b float64) float64 {
	if a != a || b != b {
		return math.Min(a, b)
	}
	return min(a, b)
}

// maxFloat is math.Max, bit for bit; see minFloat.
func maxFloat(a, b float64) float64 {
	if a != a || b != b {
		return math.Max(a, b)
	}
	return max(a, b)
}

// gapSquaredBelow is a float at or below the exact squared gap of two boxes
// whose float boxes are a and b. Each term is nonnegative, so a bound below
// zero is raised to zero.
func gapSquaredBelow(a, b floatBox) float64 {
	return gapSquaredBelowLimit(a, b, math.Inf(1))
}

// gapSquaredBelowLimit stops once a partial lower bound exceeds limit. Every
// remaining axis adds a nonnegative term, so that partial sum already proves
// the full gap exceeds limit.
func gapSquaredBelowLimit(a, b floatBox, limit float64) float64 {
	sum := 0.0
	for axis := range 3 {
		var gap float64
		switch {
		case a.hi[axis] < b.lo[axis]:
			gap = nonnegative(subDown(b.lo[axis], a.hi[axis]))
		case b.hi[axis] < a.lo[axis]:
			gap = nonnegative(subDown(a.lo[axis], b.hi[axis]))
		default:
			continue
		}
		sum = nonnegative(addDown(sum, nonnegative(mulDown(gap, gap))))
		if sum > limit {
			return sum
		}
	}
	return sum
}

// fracAbove is a float at or above x = num/den, or +Inf when no finite bound
// follows from the floats. num is nonnegative and den positive.
func fracAbove(x frac) float64 {
	_, num := proof.FloatBounds(x.num)
	den, _ := proof.FloatBounds(x.den)
	if !(den > 0) {
		return math.Inf(1)
	}
	return divUp(num, den)
}

// fracBelow is a float at or below x = num/den: zero when the floats give no
// positive bound. num is nonnegative and den positive.
func fracBelow(x frac) float64 {
	num, _ := proof.FloatBounds(x.num)
	_, den := proof.FloatBounds(x.den)
	if !(num > 0) || !(den > 0) || math.IsInf(den, 1) {
		return 0
	}
	if q := divDown(num, den); q > 0 {
		return q
	}
	return 0
}

// gapSquaredAbove is a float at or above the exact squared gap of two tight
// float boxes (floatBox.tight), which are their exact boxes. Each axis gap is
// a difference of two floats, so rounding it up and squaring it up stays at or
// above the exact value. +Inf or NaN reads as no bound.
func gapSquaredAbove(a, b floatBox) float64 {
	sum := 0.0
	for axis := range 3 {
		var gap float64
		switch {
		case a.hi[axis] < b.lo[axis]:
			gap = subUp(b.lo[axis], a.hi[axis])
		case b.hi[axis] < a.lo[axis]:
			gap = subUp(a.lo[axis], b.hi[axis])
		default:
			continue
		}
		sum = addUp(sum, mulUp(gap, gap))
	}
	return sum
}

// sidePlanes returns the three side planes n×(w−u) of triangle t, one per
// directed edge u->w in winding order, and their outward float boxes,
// computing both on first use. Callers only read them: over a shared record
// they are other callers' too.
func (p *planarPrep) sidePlanes(t int) (*[3]proof.DyV3, *[3]floatBox) {
	if p.shared != nil {
		return p.sharedSidePlanes(t)
	}
	if p.sides == nil {
		p.sides = make([][3]proof.DyV3, len(p.s.Tris))
		p.sideBoxes = make([][3]floatBox, len(p.s.Tris))
		p.sidesSet = make([]bool, len(p.s.Tris))
	}
	if !p.sidesSet[t] {
		p.computeSidePlanes(t, &p.sides[t], &p.sideBoxes[t])
		p.sidesSet[t] = true
	}
	return &p.sides[t], &p.sideBoxes[t]
}

// computeSidePlanes writes triangle t's side planes and their float boxes.
func (p *planarPrep) computeSidePlanes(t int, planes *[3]proof.DyV3, boxes *[3]floatBox) {
	tri := p.s.Tris[t]
	for i := range 3 {
		u, w := p.s.Verts[tri[i]], p.s.Verts[tri[(i+1)%3]]
		plane := proof.DvCross(p.normal[t], proof.DvSub(w, u))
		planes[i] = plane
		for axis := range 3 {
			// The local keeps the component alive across the call (golang/go#83201).
			c := plane[axis]
			boxes[i].lo[axis], boxes[i].hi[axis] = proof.FloatBounds(c)
		}
	}
}

// mulEnclosure encloses every product of a value in [a, b] and one in [c, d]:
// the products lie between the least and greatest corner product. A NaN
// corner, from an infinity times zero, makes both ends NaN.
func mulEnclosure(a, b, c, d float64) (float64, float64) {
	p, q, r, s := float64(a*c), float64(a*d), float64(b*c), float64(b*d)
	if p != p || q != q || r != r || s != s {
		return mulEnclosureSlow(a, b, c, d)
	}
	// down and up never decrease with their argument, so stepping the least
	// and greatest rounded corner is the least of the stepped corners.
	return down(min(min(p, q), min(r, s))), up(max(max(p, q), max(r, s)))
}

// mulEnclosureSlow is mulEnclosure's corner-by-corner form, which a NaN
// corner needs: minFloat and maxFloat order a NaN against an infinity as
// math.Min and math.Max do.
func mulEnclosureSlow(a, b, c, d float64) (float64, float64) {
	lo := minFloat(minFloat(mulDown(a, c), mulDown(a, d)), minFloat(mulDown(b, c), mulDown(b, d)))
	hi := maxFloat(maxFloat(mulUp(a, c), mulUp(a, d)), maxFloat(mulUp(b, c), mulUp(b, d)))
	return lo, hi
}

// dotEnclosure encloses (x−u)·m for every x, u and m in the float boxes given.
// A NaN, from an infinity times zero, makes the enclosure NaN, which
// floatDotSign treats as undecided. A box's lo is never +Inf and its hi never
// −Inf, so the differences and sums never meet opposed infinities.
func dotEnclosure(x, u, m floatBox) (float64, float64) {
	lo, hi := 0.0, 0.0
	for axis := range 3 {
		plo, phi := mulEnclosure(subDown(x.lo[axis], u.hi[axis]), subUp(x.hi[axis], u.lo[axis]), m.lo[axis], m.hi[axis])
		lo, hi = addDown(lo, plo), addUp(hi, phi)
	}
	return lo, hi
}

// floatDotSign returns the sign of (x−u)·m when its float enclosure excludes
// zero, and false otherwise.
func floatDotSign(x, u, m floatBox) (int, bool) {
	lo, hi := dotEnclosure(x, u, m)
	switch {
	case lo > 0:
		return 1, true
	case hi < 0:
		return -1, true
	}
	return 0, false
}

// tightDotSign is floatDotSign for tight boxes x and u, in one float evaluation
// with an error bound instead of an enclosure. Per axis let d be the float
// difference x−u and m the low end of the normal's box, whose width is w. The
// exact difference is d·(1+e) with |e| ≤ 2^-53, and the exact component lies in
// [m, m+w]. The exact product then lies within |d|·w·(1+2^-53) + 2^-53·|d·m| of
// d·m, and the roundings of the three products and two sums add less than
// 2^-51·Σ|d·m|. The factor 2^-49 on size and the doubled spread cover those and
// the roundings of the bound itself. Every nonzero product is at least 2^-1000,
// so none leaves the normal range, or the sign is left undecided. An infinity or
// a NaN fails the comparisons.
func tightDotSign(x, u, m *floatBox) (int, bool) {
	if !x.tight || !u.tight {
		return 0, false
	}
	var dot, size, spread float64
	for axis := range 3 {
		d := x.lo[axis] - u.lo[axis]
		if d == 0 {
			continue
		}
		low := m.lo[axis]
		width := m.hi[axis] - low
		product := float64(d * low)
		if low != 0 && !(math.Abs(product) >= 0x1p-1000) || width != 0 && !(math.Abs(d)*width >= 0x1p-1000) {
			return 0, false
		}
		dot += product
		size += math.Abs(product)
		spread += math.Abs(d) * width
	}
	bound := size*0x1p-49 + 2*spread
	switch {
	case dot > bound && bound <= math.MaxFloat64:
		return 1, true
	case dot < -bound && bound <= math.MaxFloat64:
		return -1, true
	}
	return 0, false
}

// hintKind names the kind of candidate pair a PlanarHint names.
type hintKind uint8

const (
	// A vertex of the first solid against a facet of the second. The zero
	// kind names no pair.
	hintVertexFacet hintKind = iota + 1
	// A vertex of the second solid against a facet of the first.
	hintFacetVertex
	// An edge of the first solid against an edge of the second.
	hintEdgeEdge
)

// PlanarHint names one candidate pair of the distance scan by index: a vertex
// and a facet, or two edges. The zero hint names none.
type PlanarHint struct {
	kind hintKind
	i, j int
}

func vertexFacetHint(second bool, v, t int) PlanarHint {
	if second {
		return PlanarHint{kind: hintFacetVertex, i: v, j: t}
	}
	return PlanarHint{kind: hintVertexFacet, i: v, j: t}
}

// applyHint sets the cap from the hinted candidate pair's exact squared
// distance. A hint with an index out of range, or a vertex whose projection
// misses the facet, offers nothing and sets no cap. The candidate is read in a
// scratch kernel, so it offers nothing to best and records no site here.
func (k *planarKernel) applyHint() {
	h := k.hint
	scratch := &planarKernel{a: k.a, b: k.b, poll: k.poll}
	switch h.kind {
	case hintVertexFacet, hintFacetVertex:
		verts, tris := k.a, k.b
		if h.kind == hintFacetVertex {
			verts, tris = k.b, k.a
		}
		if h.i < 0 || h.i >= len(verts.s.Verts) || h.j < 0 || h.j >= len(tris.s.Tris) {
			return
		}
		scratch.vertexFacet(verts, h.i, tris, h.j)
	case hintEdgeEdge:
		if h.i < 0 || h.i >= len(k.a.edges) || h.j < 0 || h.j >= len(k.b.edges) {
			return
		}
		scratch.edgeEdge(h.i, h.j)
	default:
		return
	}
	if scratch.hasBest {
		k.cap, k.capUp, k.capLo, k.hasCap = scratch.best, scratch.bestUp, scratch.bestLo, true
	}
}
