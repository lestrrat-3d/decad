package pointquery

import (
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// distanceLeafSize is the most triangles a distance index leaf holds.
const distanceLeafSize = 8

// distanceNode is one node of a boxTree: the closed float box of its
// triangles, and either two children or a leaf run of order slots.
type distanceNode struct {
	lo, hi               [3]float64
	left, right          int32
	leafStart, leafCount int32
}

// boxTree holds triangle boxes and their leaf order.
type boxTree struct {
	nodes        []distanceNode
	order        []int32
	boxLo, boxHi [][3]float64
}

// buildBoxTree builds a tree over the boxes of a nonempty, validated triangle set. Its only error is one of budget.
func buildBoxTree(budget *proofbound.WorkBudget, verts []r3.Vec, tris [][3]int) (boxTree, error) {
	var t boxTree
	n := len(tris)
	lo := make([][3]float64, n)
	hi := make([][3]float64, n)
	mid := make([][3]float64, n)
	for i, tri := range tris {
		if err := budget.Step(); err != nil {
			return boxTree{}, err
		}
		a, b, c := vecArray(verts[tri[0]]), vecArray(verts[tri[1]]), vecArray(verts[tri[2]])
		for k := range 3 {
			lo[i][k] = min(a[k], b[k], c[k])
			hi[i][k] = max(a[k], b[k], c[k])
			mid[i][k] = lo[i][k]/2 + hi[i][k]/2
		}
	}
	t.order = make([]int32, n)
	for i := range t.order {
		t.order[i] = int32(i)
	}
	if _, err := t.buildNode(budget, lo, hi, mid, 0, n); err != nil {
		return boxTree{}, err
	}
	t.boxLo = make([][3]float64, n)
	t.boxHi = make([][3]float64, n)
	for s, ti := range t.order {
		t.boxLo[s], t.boxHi[s] = lo[ti], hi[ti]
	}
	return t, nil
}

// buildNode appends the node over order[start:end], splitting at the median
// box centre of the longest axis, and returns its index. A node's box is the
// union of its triangles' boxes.
func (t *boxTree) buildNode(budget *proofbound.WorkBudget, lo, hi, mid [][3]float64, start, end int) (int32, error) {
	node := distanceNode{left: -1, right: -1}
	node.lo, node.hi = lo[t.order[start]], hi[t.order[start]]
	for _, ti := range t.order[start+1 : end] {
		if err := budget.Step(); err != nil {
			return 0, err
		}
		for k := range 3 {
			node.lo[k] = min(node.lo[k], lo[ti][k])
			node.hi[k] = max(node.hi[k], hi[ti][k])
		}
	}
	id := int32(len(t.nodes))
	t.nodes = append(t.nodes, node)
	if end-start <= distanceLeafSize {
		t.nodes[id].leafStart, t.nodes[id].leafCount = int32(start), int32(end-start)
		return id, nil
	}
	axis, extent := 0, -1.0
	for k := range 3 {
		if e := node.hi[k] - node.lo[k]; e > extent {
			axis, extent = k, e
		}
	}
	err := proofbound.SortWithin(budget, t.order[start:end], func(x, y int32) int {
		switch cx, cy := mid[x][axis], mid[y][axis]; {
		case cx < cy:
			return -1
		case cx > cy:
			return 1
		}
		return int(x - y)
	})
	if err != nil {
		return 0, err
	}
	half := (start + end) / 2
	left, err := t.buildNode(budget, lo, hi, mid, start, half)
	if err != nil {
		return 0, err
	}
	right, err := t.buildNode(budget, lo, hi, mid, half, end)
	if err != nil {
		return 0, err
	}
	t.nodes[id].left, t.nodes[id].right = left, right
	return id, nil
}

// refit preserves node topology and leaf order while replacing every box.
func (t boxTree) refit(verts []r3.Vec, tris [][3]int) boxTree {
	out := boxTree{nodes: append([]distanceNode(nil), t.nodes...), order: t.order, boxLo: make([][3]float64, len(t.order)), boxHi: make([][3]float64, len(t.order))}
	for slot, ti := range out.order {
		tri := tris[ti]
		a, b, c := vecArray(verts[tri[0]]), vecArray(verts[tri[1]]), vecArray(verts[tri[2]])
		for k := range 3 {
			out.boxLo[slot][k] = min(a[k], b[k], c[k])
			out.boxHi[slot][k] = max(a[k], b[k], c[k])
		}
	}
	for i := len(out.nodes) - 1; i >= 0; i-- {
		node := &out.nodes[i]
		if node.leafCount > 0 {
			node.lo, node.hi = out.boxLo[node.leafStart], out.boxHi[node.leafStart]
			for slot := node.leafStart + 1; slot < node.leafStart+node.leafCount; slot++ {
				for k := range 3 {
					node.lo[k] = min(node.lo[k], out.boxLo[slot][k])
					node.hi[k] = max(node.hi[k], out.boxHi[slot][k])
				}
			}
		} else {
			left, right := &out.nodes[node.left], &out.nodes[node.right]
			for k := range 3 {
				node.lo[k] = min(left.lo[k], right.lo[k])
				node.hi[k] = max(left.hi[k], right.hi[k])
			}
		}
	}
	return out
}
