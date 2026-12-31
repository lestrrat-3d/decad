package pointquery

import (
	"cmp"
	"context"
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/meshbody"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// Clearance is the least distance between the parity regions of two closed meshes, with witness points.
type Clearance struct {
	Distance   measurement.Measurement // millimetres
	A, B       r3.Vec                  // rounded exact witnesses on a and b
	OffSurface float64                 // largest rounding distance of A or B, millimetres
}

// maxClearancePairs is the most triangle pairs one MeshClearance call counts. It is a variable only
// so a test can lower it.
var maxClearancePairs uint64 = proofbound.MaxFacetPairTestsPerCall

// clearancePollInterval is how many node-pair pops MeshClearance makes between context checks.
const clearancePollInterval = 256

// clearanceTree is a box tree over the triangles of one mesh that have nonzero area, and the triangle list its
// order slots index.
type clearanceTree struct {
	index *distanceIndex
	tris  [][3]int
}

// clearanceTree returns m's cached distance index when every triangle passed its check. Otherwise it builds one
// over the triangles with a nonzero exact normal: a closed mesh's zero-area triangles join no edge or shell, so the
// clearance ignores them.
func (m *PreparedMesh) clearanceTree(ctx context.Context) (clearanceTree, error) {
	index, err := m.cleanDistanceIndex(ctx)
	if err != nil {
		return clearanceTree{}, err
	}
	if index != nil {
		return clearanceTree{index: index, tris: m.tris}, nil
	}
	live := make([][3]int, 0, len(m.tris))
	for _, tri := range m.tris {
		if checkTriangleIndices(tri, len(m.verts)) != nil {
			return clearanceTree{}, fmt.Errorf(`%w: mesh clearance has an invalid triangle index`, decaderr.ErrUnsupported)
		}
		if !degenerateTriangle(m.verts[tri[0]], m.verts[tri[1]], m.verts[tri[2]]) {
			live = append(live, tri)
		}
	}
	if len(live) == 0 {
		return clearanceTree{}, fmt.Errorf(`%w: mesh clearance needs a triangle with area`, decaderr.ErrDegenerate)
	}
	if index, err = buildDistanceIndex(ctx, m.verts, live); err != nil {
		return clearanceTree{}, err
	}
	if !index.clean {
		return clearanceTree{}, fmt.Errorf(`%w: mesh clearance cannot index the mesh`, decaderr.ErrUnsupported)
	}
	return clearanceTree{index: index, tris: live}, nil
}

// boxPairLower is a downward-rounded lower bound on the squared distance between the closed boxes [alo, ahi] and
// [blo, bhi], computed as boxLower computes a point's: rounding is monotone, so a node pair's bound never exceeds
// the bound of a triangle pair inside it, nor the pair's exact squared distance.
func boxPairLower(alo, ahi, blo, bhi *[3]float64) float64 {
	var result float64
	for k := range 3 {
		var gap float64
		switch {
		case ahi[k] < blo[k]:
			gap = proof.NextDown(blo[k] - ahi[k])
		case bhi[k] < alo[k]:
			gap = proof.NextDown(alo[k] - bhi[k])
		default:
			continue
		}
		gap = max(0, gap)
		squared := max(0, proof.NextDown(float64(gap*gap)))
		result = max(0, proof.NextDown(result+squared))
	}
	return result
}

// pairEntry is a heap entry of the dual traversal: a node of a's tree and a node of b's, with the
// downward-rounded lower bound on their boxes' squared distance.
type pairEntry struct {
	lower  float64
	na, nb int32
}

// pairHeap is a binary min-heap on lower.
type pairHeap []pairEntry

func (h *pairHeap) push(e pairEntry) {
	*h = append(*h, e)
	a := *h
	i := len(a) - 1
	for i > 0 {
		parent := (i - 1) / 2
		if a[parent].lower <= a[i].lower {
			break
		}
		a[parent], a[i] = a[i], a[parent]
		i = parent
	}
}

func (h *pairHeap) pop() pairEntry {
	a := *h
	top := a[0]
	last := len(a) - 1
	a[0] = a[last]
	a = a[:last]
	i := 0
	for {
		child := 2*i + 1
		if child >= len(a) {
			break
		}
		if r := child + 1; r < len(a) && a[r].lower < a[child].lower {
			child = r
		}
		if a[i].lower <= a[child].lower {
			break
		}
		a[i], a[child] = a[child], a[i]
		i = child
	}
	*h = a
	return top
}

// MeshClearance returns the least distance between the parity regions of the closed meshes a and b, with witness
// points (agent-docs/mesh-import-design.md §16). It evaluates exact triangle pairs, zero-area triangles skipped,
// in a dual traversal of both meshes' box trees, pruning a node pair only when its downward-rounded box bound
// exceeds the upward-rounded best exact squared distance, so every pair that could tie is evaluated. A triangle pair
// is counted but not evaluated when a float axis proves it farther than the best (trianglesBeyond), or when its boxes
// prove that it can at most tie with a witness no smaller than the best one (surfaceTieSkip), or when an exact
// plane test at the best witness proves the same of its corners (witnessPlane). Among equal
// candidates the lexicographically smallest exact witness pair wins, so the witness does not depend on triangle or
// vertex order. When the boundaries are disjoint, one vertex per shell decides whether either region contains a
// shell of the other; containment is distance zero.
//
// A nil mesh is ErrDegenerate. More counted triangle pairs than proofbound.MaxFacetPairTestsPerCall is
// ErrUnsupported carrying its work counts. A point location that is neither inside nor outside is ErrUnsupported,
// and a location error is returned unchanged. A canceled context returns its error.
func MeshClearance(ctx context.Context, a, b *PreparedMesh) (Clearance, error) {
	if a == nil || b == nil {
		return Clearance{}, fmt.Errorf(`%w: mesh clearance needs two meshes`, decaderr.ErrDegenerate)
	}
	if err := ctx.Err(); err != nil {
		return Clearance{}, err
	}
	if a == b {
		shells, err := meshbody.ShellRepresentatives(ctx, a.verts, a.tris)
		if err != nil {
			return Clearance{}, err
		}
		if len(shells) == 0 {
			return Clearance{}, fmt.Errorf(`%w: mesh clearance needs a triangle with area`, decaderr.ErrDegenerate)
		}
		v := a.verts[shells[0]]
		return Clearance{Distance: zeroLength(), A: v, B: v}, nil
	}
	treeA, err := a.clearanceTree(ctx)
	if err != nil {
		return Clearance{}, err
	}
	treeB, err := b.clearanceTree(ctx)
	if err != nil {
		return Clearance{}, err
	}
	best, err := closestTrianglePair(ctx, a.verts, treeA, b.verts, treeB)
	if err != nil {
		return Clearance{}, err
	}
	if best.distance.Sign() == 0 {
		point, round, err := roundPoint(best.a)
		if err != nil {
			return Clearance{}, err
		}
		return Clearance{Distance: zeroLength(), A: point, B: point, OffSurface: round}, nil
	}
	// The boundaries are disjoint, so each shell lies wholly inside or wholly outside the other region, and one vertex
	// decides it. The location reads only the triangles with area, as the traversal did.
	liveA, liveB := a.withTriangles(treeA.tris), b.withTriangles(treeB.tris)
	for _, pair := range [2][2]*PreparedMesh{{liveA, liveB}, {liveB, liveA}} {
		v, inside, err := containedShellVertex(ctx, pair[0], pair[1])
		if err != nil {
			return Clearance{}, err
		}
		if inside {
			return Clearance{Distance: zeroLength(), A: v, B: v}, nil
		}
	}
	root, ok := proofbound.IntervalSqrt(proofbound.PointInterval(best.distance))
	if !ok {
		return Clearance{}, fmt.Errorf(`%w: mesh clearance has no square root`, decaderr.ErrUnsupported)
	}
	distance, ok := RatIntervalMeasurement(root.Lo, root.Hi)
	if !ok {
		return Clearance{}, fmt.Errorf(`%w: mesh clearance has no finite measurement`, decaderr.ErrUnsupported)
	}
	pointA, roundA, err := roundPoint(best.a)
	if err != nil {
		return Clearance{}, err
	}
	pointB, roundB, err := roundPoint(best.b)
	if err != nil {
		return Clearance{}, err
	}
	return Clearance{Distance: distance, A: pointA, B: pointB, OffSurface: max(roundA, roundB)}, nil
}

func zeroLength() measurement.Measurement {
	return measurement.Measurement{Value: units.Millimeters(0), Bound: units.Millimeters(0), Exactness: measurement.Exact}
}

// containedShellVertex returns the first shell-representative vertex of inner, in ascending index order, that lies
// inside outer's parity region. Outside lets the search continue; any other location is ErrUnsupported, because the
// boundaries were proven disjoint, and never reads as outside.
func containedShellVertex(ctx context.Context, inner, outer *PreparedMesh) (r3.Vec, bool, error) {
	shells, err := meshbody.ShellRepresentatives(ctx, inner.verts, inner.tris)
	if err != nil {
		return r3.Vec{}, false, err
	}
	for _, index := range shells {
		v := inner.verts[index]
		location, err := LocatePrepared(ctx, v, outer, 0, 0)
		if err != nil {
			return r3.Vec{}, false, err
		}
		switch location {
		case Inside:
			return v, true, nil
		case Outside:
			continue
		default:
			return r3.Vec{}, false, fmt.Errorf(`%w: mesh clearance cannot locate a shell vertex`, decaderr.ErrUnsupported)
		}
	}
	return r3.Vec{}, false, nil
}

// withTriangles returns m when tris is m's own triangle list, keeping its caches, and otherwise a prepared mesh over
// the same vertices and tris. tris comes from m.clearanceTree, which returns either m's whole list or a strictly
// shorter one, so the lengths tell them apart.
func (m *PreparedMesh) withTriangles(tris [][3]int) *PreparedMesh {
	if len(tris) == len(m.tris) {
		return m
	}
	return NewPreparedMesh(m.verts, tris)
}

func triangleCorners(verts []r3.Vec, tri [3]int) [3]r3.Vec {
	return [3]r3.Vec{verts[tri[0]], verts[tri[1]], verts[tri[2]]}
}

// trianglesBeyond reports whether float arithmetic proves the squared distance of two triangles greater than
// bestUpper. Such a pair neither improves on the best pair found nor ties it, so skipping its exact evaluation
// leaves the least distance and its witness unchanged. The axis joins the pair's float nearest points, so the test
// leaves little but the ties. False proves nothing, and nothing is beyond an infinite bestUpper.
func trianglesBeyond(va, vb *[3]r3.Vec, bestUpper float64) bool {
	return !math.IsInf(bestUpper, 1) && axisFloatSeparates(va, vb, witnessAxis(va, vb), bestUpper)
}

// trianglePairWithin returns trianglePairNearest's witness when its squared distance is at most bestUpper, and
// otherwise some witness farther than bestUpper or none. va and vb are the float corners s and t lift.
//
// It evaluates the fifteen candidates in ascending order of their float distance and skips one that a float axis
// proves farther than bestUpper or than a candidate already evaluated, and one whose feature boxes surfaceTieSkip
// proves unable to beat the best candidate. A skipped candidate neither improves nor changes the witness, and the
// least of the candidates under pairWitness.better does not depend on their order. A pair a float
// axis proves disjoint has no common point, so it skips the intersection tests as disjoint boxes do.
func trianglePairWithin(va, vb *[3]r3.Vec, s, t [3]ratVec, boxesDisjoint bool, bestUpper float64) (pairWitness, error) {
	if !boxesDisjoint && !trianglesBeyond(va, vb, 0) {
		if x, ok := trianglePairHit(s, t); ok {
			return pairWitness{distance: new(big.Rat), a: x, b: x}, nil
		}
	}
	candidates := nearestCandidates(va, vb)
	var best pairWitness
	var ties surfaceTieSkip
	for i := range candidates {
		c := &candidates[i]
		if !math.IsInf(bestUpper, 1) && axisFloatSeparates(&c.va, &c.vb, c.axis, bestUpper) {
			continue
		}
		alo, ahi := cornerBox(&c.va)
		blo, bhi := cornerBox(&c.vb)
		if ties.boxesDominated(&alo, &ahi, &blo, &bhi) {
			continue
		}
		w, err := c.exact(s, t)
		if err != nil {
			return pairWitness{}, err
		}
		if w.better(best) {
			best = w
			upper := proofbound.RatFloatUp(w.distance)
			bestUpper = min(bestUpper, upper)
			ties.set(best, upper)
		}
	}
	return best, nil
}

// cornerBox returns the box of a feature's float corners.
func cornerBox(v *[3]r3.Vec) ([3]float64, [3]float64) {
	lo, hi := vecArray(v[0]), vecArray(v[0])
	for _, p := range v[1:] {
		a := vecArray(p)
		for k := range 3 {
			lo[k], hi[k] = min(lo[k], a[k]), max(hi[k], a[k])
		}
	}
	return lo, hi
}

// nearestCandidate is one of the fifteen feature pairs whose least distance is a disjoint triangle pair's distance:
// a corner of one triangle against the other triangle, or an edge of each.
type nearestCandidate struct {
	// va and vb are the features' float corners, a shorter feature repeating one.
	va, vb [3]r3.Vec
	// axis joins the features' float nearest points, and length2 is its squared length.
	axis    r3.Vec
	length2 float64
	kind    candidateKind
	i, j    int
}

type candidateKind uint8

const (
	// Corner i of the first triangle against the second triangle.
	cornerTriangle candidateKind = iota
	// The first triangle against corner i of the second.
	triangleCorner
	// Edge i of the first triangle against edge j of the second.
	edgeEdge
)

// exact is the candidate's exact least distance between the lifted triangles s and t, with its witness points.
func (c *nearestCandidate) exact(s, t [3]ratVec) (pairWitness, error) {
	switch c.kind {
	case cornerTriangle:
		distance, foot, err := triangleNearest(s[c.i], t[0], t[1], t[2])
		return pairWitness{distance: distance, a: s[c.i], b: foot}, err
	case triangleCorner:
		distance, foot, err := triangleNearest(t[c.i], s[0], s[1], s[2])
		return pairWitness{distance: distance, a: foot, b: t[c.i]}, err
	default:
		return segmentPairNearest(s[c.i], s[(c.i+1)%3], t[c.j], t[(c.j+1)%3]), nil
	}
}

// nearestCandidates lists the fifteen feature pairs of the triangles va and vb by ascending float distance.
func nearestCandidates(va, vb *[3]r3.Vec) [15]nearestCandidate {
	var out [15]nearestCandidate
	n := 0
	add := func(c nearestCandidate, p, q r3.Vec) {
		c.axis = p.Sub(q)
		c.length2 = c.axis.Dot(c.axis)
		out[n] = c
		n++
	}
	for i := range 3 {
		p, q := va[i], vb[i]
		add(nearestCandidate{va: [3]r3.Vec{p, p, p}, vb: *vb, kind: cornerTriangle, i: i}, p, nearestOnTriangle(p, vb))
		add(nearestCandidate{va: *va, vb: [3]r3.Vec{q, q, q}, kind: triangleCorner, i: i}, nearestOnTriangle(q, va), q)
	}
	for i := range 3 {
		for j := range 3 {
			a0, a1, b0, b1 := va[i], va[(i+1)%3], vb[j], vb[(j+1)%3]
			p, q := nearestOnSegments(a0, a1, b0, b1)
			add(nearestCandidate{va: [3]r3.Vec{a0, a1, a1}, vb: [3]r3.Vec{b0, b1, b1}, kind: edgeEdge, i: i, j: j}, p, q)
		}
	}
	slices.SortStableFunc(out[:], func(a, b nearestCandidate) int { return cmp.Compare(a.length2, b.length2) })
	return out
}

// witnessPlane prunes triangle pairs that cannot replace the best witness (a, b). With n = b − a, a point pair (p, q)
// with n·(p − a) ≤ 0 and n·(q − b) ≥ 0 has n·(q − p) ≥ n·n, so it is at least |n| apart, and exactly |n| apart only
// when q = p + n and both dot products are zero. Both conditions hold over a whole triangle once they hold at its
// corners. The points p of a first triangle that can tie then lie in the hull of its corners on the plane through a,
// whose lexicographically smallest point is one of those corners, so when none of them is before a, every tie has a
// witness that is a itself (and then b) or one after it. All signs are exact dyadics.
type witnessPlane struct {
	// ok reports that a and b are exact floats; the test proves nothing otherwise.
	ok      bool
	a, b    r3.Vec
	da, db  proof.DyV3
	n, negN proof.DyV3
}

// set records a new best witness.
func (w *witnessPlane) set(best pairWitness) {
	var v [6]float64
	for i := range v {
		c := best.a[i%3]
		if i >= 3 {
			c = best.b[i%3]
		}
		var exact bool
		if v[i], exact = c.Float64(); !exact {
			w.ok = false
			return
		}
	}
	w.ok = true
	w.a, w.b = r3.NewVec(v[0], v[1], v[2]), r3.NewVec(v[3], v[4], v[5])
	w.da, w.db = dyVec(w.a), dyVec(w.b)
	for i := range w.n {
		w.n[i] = proof.DySubScalar(w.db[i], w.da[i])
		w.negN[i] = proof.DySubScalar(w.da[i], w.db[i])
	}
}

// dominates reports whether no point pair of the triangles va and vb beats the best witness.
func (w *witnessPlane) dominates(va, vb *[3]r3.Vec) bool {
	if !w.ok {
		return false
	}
	// The second triangle is tested first: its corners fail more often, and need no tie order.
	for _, q := range vb {
		if dySide(&w.n, q, &w.db) < 0 {
			return false
		}
	}
	for _, p := range va {
		switch side := dySide(&w.negN, p, &w.da); {
		case side < 0:
			return false
		case side == 0 && cmp.Or(cmp.Compare(p.X, w.a.X), cmp.Compare(p.Y, w.a.Y), cmp.Compare(p.Z, w.a.Z)) < 0:
			return false
		}
	}
	return true
}

func dyVec(v r3.Vec) proof.DyV3 {
	return proof.DyV3{proof.MustDyOf(v.X), proof.MustDyOf(v.Y), proof.MustDyOf(v.Z)}
}

// dySide is the exact sign of n·(p − origin).
func dySide(n *proof.DyV3, p r3.Vec, origin *proof.DyV3) int {
	d := dyVec(p)
	sum := proof.DyZero()
	for i := range d {
		sum = proof.DyAdd(sum, proof.DyMul(n[i], proof.DySubScalar(d[i], origin[i])))
	}
	return sum.Sign()
}

// closestTrianglePair returns the best exact triangle-pair witness of the mesh over vertsA indexed by treeA against
// the mesh over vertsB indexed by treeB.
func closestTrianglePair(ctx context.Context, vertsA []r3.Vec, treeA clearanceTree, vertsB []r3.Vec,
	treeB clearanceTree) (pairWitness, error) {
	exactA, exactB := newLazyVertices(vertsA), newLazyVertices(vertsB)
	corners := func(exact *lazyVertices, tri [3]int) [3]ratVec {
		return [3]ratVec{exact.at(tri[0]), exact.at(tri[1]), exact.at(tri[2])}
	}
	budget := proofbound.NewWorkBudget(ctx)
	var best pairWitness
	bestUpper := math.Inf(1)
	var ties surfaceTieSkip
	var plane witnessPlane
	var pairs uint64
	ia, ib := treeA.index, treeB.index
	heap := make(pairHeap, 0, 64)
	heap.push(pairEntry{lower: boxPairLower(&ia.nodes[0].lo, &ia.nodes[0].hi, &ib.nodes[0].lo, &ib.nodes[0].hi)})
	pops := 0
	for len(heap) > 0 {
		top := heap.pop()
		if top.lower > bestUpper {
			break
		}
		pops++
		if pops%clearancePollInterval == 0 {
			if err := budget.Err(); err != nil {
				return pairWitness{}, err
			}
		}
		na, nb := &ia.nodes[top.na], &ib.nodes[top.nb]
		if na.leafCount > 0 && nb.leafCount > 0 {
			for sa := na.leafStart; sa < na.leafStart+na.leafCount; sa++ {
				for sb := nb.leafStart; sb < nb.leafStart+nb.leafCount; sb++ {
					triangleLower := boxPairLower(&ia.boxLo[sa], &ia.boxHi[sa], &ib.boxLo[sb], &ib.boxHi[sb])
					if triangleLower > bestUpper {
						continue
					}
					if err := budget.Step(); err != nil {
						return pairWitness{}, err
					}
					pairs++
					if pairs > maxClearancePairs {
						return pairWitness{}, proofbound.WithWorkLimit(
							fmt.Errorf(`%w: mesh clearance needs more than %d triangle-pair tests`,
								decaderr.ErrUnsupported, maxClearancePairs),
							"mesh clearance pairs", pairs, maxClearancePairs)
					}
					triA, triB := treeA.tris[ia.order[sa]], treeB.tris[ib.order[sb]]
					cornersA, cornersB := triangleCorners(vertsA, triA), triangleCorners(vertsB, triB)
					if trianglesBeyond(&cornersA, &cornersB, bestUpper) ||
						ties.boxesDominated(&ia.boxLo[sa], &ia.boxHi[sa], &ib.boxLo[sb], &ib.boxHi[sb]) ||
						plane.dominates(&cornersA, &cornersB) {
						continue
					}
					w, err := trianglePairWithin(&cornersA, &cornersB, corners(exactA, triA), corners(exactB, triB),
						triangleLower > 0, bestUpper)
					if err != nil {
						return pairWitness{}, err
					}
					if w.better(best) {
						best = w
						bestUpper = proofbound.RatFloatUp(best.distance)
						ties.set(best, bestUpper)
						plane.set(best)
					}
				}
			}
			continue
		}
		childrenA, childrenB := [2]int32{top.na, -1}, [2]int32{top.nb, -1}
		if na.leafCount == 0 {
			childrenA = [2]int32{na.left, na.right}
		}
		if nb.leafCount == 0 {
			childrenB = [2]int32{nb.left, nb.right}
		}
		for _, ca := range childrenA {
			for _, cb := range childrenB {
				if ca < 0 || cb < 0 {
					continue
				}
				c, d := &ia.nodes[ca], &ib.nodes[cb]
				if lower := boxPairLower(&c.lo, &c.hi, &d.lo, &d.hi); lower <= bestUpper {
					heap.push(pairEntry{lower: lower, na: ca, nb: cb})
				}
			}
		}
	}
	if err := budget.Err(); err != nil {
		return pairWitness{}, err
	}
	if best.distance == nil {
		return pairWitness{}, fmt.Errorf(`%w: mesh clearance evaluated no triangle pair`, decaderr.ErrUnsupported)
	}
	return best, nil
}
