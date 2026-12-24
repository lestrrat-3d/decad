package pointquery

import (
	"context"
	"fmt"
	"math"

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

// maxClearancePairs is the most exact triangle-pair evaluations one MeshClearance call makes. It is a variable only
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
func (m *PreparedMesh) clearanceTree() (clearanceTree, error) {
	if index := m.cleanDistanceIndex(); index != nil {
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
	index := buildDistanceIndex(m.verts, live)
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
// exceeds the upward-rounded best exact squared distance, so every pair that could tie is evaluated. Among equal
// candidates the lexicographically smallest exact witness pair wins, so the witness does not depend on triangle or
// vertex order. When the boundaries are disjoint, one vertex per shell decides whether either region contains a
// shell of the other; containment is distance zero.
//
// A nil mesh is ErrDegenerate. More exact pair evaluations than proofbound.MaxFacetPairTestsPerCall is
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
	treeA, err := a.clearanceTree()
	if err != nil {
		return Clearance{}, err
	}
	treeB, err := b.clearanceTree()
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

// closestTrianglePair returns the best exact triangle-pair witness of the mesh over vertsA indexed by treeA against
// the mesh over vertsB indexed by treeB.
func closestTrianglePair(ctx context.Context, vertsA []r3.Vec, treeA clearanceTree, vertsB []r3.Vec,
	treeB clearanceTree) (pairWitness, error) {
	exactA, exactB := newLazyVertices(vertsA), newLazyVertices(vertsB)
	corners := func(exact *lazyVertices, tri [3]int) [3]ratVec {
		return [3]ratVec{exact.at(tri[0]), exact.at(tri[1]), exact.at(tri[2])}
	}
	budget := proofbound.NewWorkBudget(ctx)
	dyadic := func(verts []r3.Vec, tri [3]int) [3]proof.DyV3 {
		return [3]proof.DyV3{proof.DyVec(verts[tri[0]]), proof.DyVec(verts[tri[1]]), proof.DyVec(verts[tri[2]])}
	}
	var best pairWitness
	bestFraction := dyFraction{proof.DyZero(), dyOne} // best.distance, once best is set
	bestUpper := math.Inf(1)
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
					da, db := dyadic(vertsA, triA), dyadic(vertsB, triB)
					disjoint := triangleLower > 0 || planeSeparates(&da, &db, triangleNormal(da[0], da[1], da[2])) ||
						planeSeparates(&db, &da, triangleNormal(db[0], db[1], db[2]))
					fraction := dyFraction{proof.DyZero(), dyOne}
					if disjoint {
						// Only a pair at least as near as the best one needs its witness.
						f, err := trianglePairFraction(&da, &db)
						if err != nil {
							return pairWitness{}, err
						}
						if best.distance != nil && bestFraction.less(f) {
							continue
						}
						fraction = f
					}
					w, err := trianglePairNearestWithDisjointBoxes(corners(exactA, triA), corners(exactB, triB), disjoint)
					if err != nil {
						return pairWitness{}, err
					}
					if w.better(best) {
						if !disjoint && w.distance.Sign() != 0 {
							if fraction, err = trianglePairFraction(&da, &db); err != nil {
								return pairWitness{}, err
							}
						}
						best, bestFraction = w, fraction
						bestUpper = proofbound.RatFloatUp(best.distance)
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
