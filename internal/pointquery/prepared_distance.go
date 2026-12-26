package pointquery

import (
	"context"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// distanceIndexFits reports whether n triangles can be addressed by the
// int32 fields of distanceNode and distanceIndex.order.
func distanceIndexFits(n int) bool { return n <= math.MaxInt32 }

// distanceIndex answers MeshDistanceSquared for one immutable held mesh whose
// triangles were all checked once. A mesh that fails the check is not clean
// and keeps MeshDistanceSquared. After construction the index is read-only,
// so concurrent queries share it without a lock.
type distanceIndex struct {
	clean bool
	boxTree
	// exact holds every vertex as an exact dyadic.
	exact []proof.DyV3
}

func vecArray(v r3.Vec) [3]float64 { return [3]float64{v.X, v.Y, v.Z} }

// buildDistanceIndex checks the mesh once, with the checks MeshDistanceSquared
// makes on every call: every vertex finite, every triangle index in range and
// every triangle's exact normal nonzero. It returns an index that is not clean
// when any check fails, the mesh has no triangle or it has more triangles
// than int32 addresses. Its only error is ctx's, or that of the budget ctx carries.
func buildDistanceIndex(ctx context.Context, verts []r3.Vec, tris [][3]int) (*distanceIndex, error) {
	budget, d := proofbound.NewWorkBudget(ctx), &distanceIndex{}
	if err := d.build(budget, verts, tris); err != nil {
		return nil, err
	}
	if err := budget.Err(); err != nil { // the caller may keep d
		return nil, err
	}
	return d, nil
}

// build fills d, and leaves it not clean where a check fails.
func (d *distanceIndex) build(budget *proofbound.WorkBudget, verts []r3.Vec, tris [][3]int) error {
	if len(tris) == 0 || !distanceIndexFits(len(tris)) {
		return nil
	}
	for _, v := range verts {
		if err := budget.Step(); err != nil {
			return err
		}
		if !proofbound.FiniteVec(v) {
			return nil
		}
	}
	for _, tri := range tris {
		if err := budget.Step(); err != nil {
			return err
		}
		if checkTriangleIndices(tri, len(verts)) != nil {
			return nil //nolint:nilerr // d stays not clean, which is the answer
		}
		a, b, c := verts[tri[0]], verts[tri[1]], verts[tri[2]]
		if !normalNonzeroFloat(a, b, c) && degenerateTriangle(a, b, c) {
			return nil
		}
	}
	d.exact = make([]proof.DyV3, len(verts))
	for i, v := range verts {
		if err := budget.Step(); err != nil {
			return err
		}
		d.exact[i] = proof.DyVec(v)
	}
	var err error
	if d.boxTree, err = buildBoxTree(budget, verts, tris); err != nil {
		return err
	}
	d.clean = true
	return nil
}

// boxLower is boxDistanceSquaredLower over the closed box [lo, hi]: the same
// downward-rounded gaps, squares and partial sums. Rounding is monotone, so a
// node's bound never exceeds the bound of a triangle inside it.
func boxLower(p [3]float64, lo, hi *[3]float64) float64 {
	var result float64
	for k := range 3 {
		var gap float64
		switch {
		case p[k] < lo[k]:
			gap = proof.NextDown(lo[k] - p[k])
		case p[k] > hi[k]:
			gap = proof.NextDown(p[k] - hi[k])
		default:
			continue
		}
		gap = max(0, gap)
		squared := max(0, proof.NextDown(float64(gap*gap)))
		result = max(0, proof.NextDown(result+squared))
	}
	return result
}

// distanceEntry is a heap entry: a node (node >= 0) or a triangle slot
// (node < 0) with its downward-rounded lower bound.
type distanceEntry struct {
	lower float64
	node  int32
	slot  int32
}

// distanceHeap is a binary min-heap on lower.
type distanceHeap []distanceEntry

func (h *distanceHeap) push(e distanceEntry) {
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

func (h *distanceHeap) pop() distanceEntry {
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

// distanceSquared returns the exact squared distance from p, finite, to the
// triangles tris of a clean mesh, the value MeshDistanceSquared returns for
// that mesh. It visits triangles in ascending order of their downward-rounded
// box bound and stops at the first entry whose bound is at or above the
// upward-rounded exact minimum. A skipped triangle's exact distance is at
// least its bound, so it cannot lower the minimum. Candidates are compared as
// exact fractions; only a new minimum is normalised to a big.Rat. A cancelled
// context returns its error, checked before the search and every
// proofbound.WorkPollInterval heap pops.
func (d *distanceIndex) distanceSquared(ctx context.Context, p r3.Vec, tris [][3]int) (*big.Rat, error) {
	minimum, _, err := d.nearest(ctx, p, tris)
	return minimum, err
}

// nearest is distanceSquared together with the index in tris of the first triangle at that distance. A triangle visit skips
// is no such one: a box bound lies below the distance itself unless both are zero, and then p is the nearest point.
func (d *distanceIndex) nearest(ctx context.Context, p r3.Vec, tris [][3]int) (*big.Rat, int, error) {
	point := proof.DyVec(p)
	var minimum dyFraction
	var minimumRat *big.Rat
	upper, closest := math.Inf(1), -1
	err := d.visit(ctx, p, &upper, func(i int32) error {
		tri := tris[i]
		distance, err := triangleDistanceFraction(point, d.exact[tri[0]], d.exact[tri[1]], d.exact[tri[2]])
		if err != nil {
			return err
		}
		if minimumRat != nil {
			if order := distance.cmp(minimum); order >= 0 {
				if order == 0 {
					closest = min(closest, int(i))
				}
				return nil
			}
		}
		minimum, closest = distance, int(i)
		minimumRat = distance.rat()
		upper = proofbound.RatFloatUp(minimumRat)
		return nil
	})
	if err != nil {
		return nil, -1, err
	}
	return minimumRat, closest, nil
}

// visit calls each for the triangles in ascending order of their box bound, and stops at the first entry whose bound is
// at or above *upper, which each lowers. *upper starts at +Inf, and every box bound is finite.
func (d *distanceIndex) visit(ctx context.Context, p r3.Vec, upper *float64, each func(tri int32) error) error {
	if err := ctx.Err(); err != nil {
		return err
	}
	q := vecArray(p)
	heap := make(distanceHeap, 0, 64)
	root := &d.nodes[0]
	heap.push(distanceEntry{lower: boxLower(q, &root.lo, &root.hi), node: 0, slot: -1})
	budget := proofbound.NewWorkBudget(ctx)
	for len(heap) > 0 {
		top := heap.pop()
		if top.lower >= *upper {
			break
		}
		if err := budget.Step(); err != nil {
			return err
		}
		if top.node < 0 {
			if err := each(d.order[top.slot]); err != nil {
				return err
			}
			continue
		}
		node := &d.nodes[top.node]
		if node.leafCount > 0 {
			for s := node.leafStart; s < node.leafStart+node.leafCount; s++ {
				if lower := boxLower(q, &d.boxLo[s], &d.boxHi[s]); lower < *upper {
					heap.push(distanceEntry{lower: lower, node: -1, slot: s})
				}
			}
			continue
		}
		for _, child := range [2]int32{node.left, node.right} {
			c := &d.nodes[child]
			if lower := boxLower(q, &c.lo, &c.hi); lower < *upper {
				heap.push(distanceEntry{lower: lower, node: child, slot: -1})
			}
		}
	}
	return nil
}
