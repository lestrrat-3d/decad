package planar

import (
	"math"
	"slices"
)

// boxTree is a static bounding-volume tree over a prep's float boxes. A query
// returns, in ascending index order, every box that is not floatApart from the
// query box (query), or that the distance scan's float gap does not put past
// a bound (queryWithin). That is the set a full scan with the same pre-test
// keeps, so a scan visits the same pairs in the same order without touching
// the rest.
type boxTree struct {
	boxes   []floatBox
	centres [][3]float64
	order   []int
	nodes   []boxTreeNode
}

// boxTreeNode holds the union box of order[lo:hi]. An inner node has two
// children; a leaf has none.
type boxTreeNode struct {
	box         floatBox
	lo, hi      int
	left, right int
}

// boxTreeLeaf is the largest run of boxes one leaf holds.
const boxTreeLeaf = 8

func newBoxTree(boxes []floatBox) *boxTree {
	t := &boxTree{
		boxes:   boxes,
		centres: make([][3]float64, len(boxes)),
		order:   make([]int, len(boxes)),
		nodes:   make([]boxTreeNode, 0, boxTreeNodeCount(len(boxes))),
	}
	for i := range t.order {
		t.order[i] = i
		for axis := range 3 {
			t.centres[i][axis] = boxCentre(boxes[i], axis)
		}
	}
	if len(boxes) > 0 {
		t.build(0, len(boxes))
	}
	return t
}

func boxTreeNodeCount(n int) int {
	if n <= 0 {
		return 0
	}
	if n <= boxTreeLeaf {
		return 1
	}
	left := n / 2
	right := n - left
	return 1 + boxTreeNodeCount(left) + boxTreeNodeCount(right)
}

// build adds the node for order[lo:hi] and returns its index. Each half of an
// inner node holds the boxes a sort by centre, then index, would put there, so
// the nodes do not depend on how selectNth orders the boxes inside a half.
func (t *boxTree) build(lo, hi int) int {
	at := len(t.nodes)
	t.nodes = append(t.nodes, boxTreeNode{lo: lo, hi: hi, left: -1, right: -1})
	if hi-lo <= boxTreeLeaf {
		box := t.boxes[t.order[lo]]
		for _, i := range t.order[lo+1 : hi] {
			box.grow(&t.boxes[i])
		}
		t.nodes[at].box = box
		return at
	}
	cmin := t.centres[t.order[lo]]
	cmax := cmin
	for _, i := range t.order[lo+1 : hi] {
		for axis, c := range t.centres[i] {
			cmin[axis], cmax[axis] = min(cmin[axis], c), max(cmax[axis], c)
		}
	}
	axis := 0
	for a := 1; a < 3; a++ {
		if cmax[a]-cmin[a] > cmax[axis]-cmin[axis] {
			axis = a
		}
	}
	mid := (lo + hi) / 2
	t.selectNth(t.order[lo:hi], mid-lo, axis)
	left := t.build(lo, mid)
	right := t.build(mid, hi)
	node := &t.nodes[at]
	node.left, node.right, node.box = left, right, t.nodes[left].box
	node.box.grow(&t.nodes[right].box)
	return at
}

// grow widens b to hold o. It leaves b.tight alone: nothing reads a node
// box's tight.
func (b *floatBox) grow(o *floatBox) {
	for axis := range 3 {
		b.lo[axis] = minFloat(b.lo[axis], o.lo[axis])
		b.hi[axis] = maxFloat(b.hi[axis], o.hi[axis])
	}
}

// boxSelectRounds is the number of partition rounds selectNth runs before it
// sorts the rest, and boxNintherMin the range size from which it takes the
// median of three medians of three as its pivot.
const (
	boxSelectRounds = 64
	boxNintherMin   = 128
)

// selectNth rearranges idx so that idx[:k] holds the k indices that come first
// by centre on axis, ties by index. Centres are finite and indices distinct, so
// that order is strict and both sides are fixed as sets. It is quickselect; what
// is left after boxSelectRounds rounds is sorted, so the worst case is
// O(n log n). It reports whether it sorted.
func (t *boxTree) selectNth(idx []int, k, axis int) bool {
	compare := func(x, y int) int {
		cx, cy := t.centres[x][axis], t.centres[y][axis]
		switch {
		case cx < cy:
			return -1
		case cx > cy:
			return 1
		}
		return x - y
	}
	median := func(a, b, c int) int {
		if compare(b, a) < 0 {
			a, b = b, a
		}
		if compare(c, a) < 0 {
			return a
		}
		if compare(c, b) < 0 {
			return c
		}
		return b
	}
	for round := 0; len(idx) > 1; round++ {
		if round == boxSelectRounds {
			slices.SortFunc(idx, compare)
			return true
		}
		m, last := len(idx)/2, len(idx)-1
		pivot := median(idx[0], idx[m], idx[last])
		if len(idx) >= boxNintherMin {
			s := len(idx) / 8
			pivot = median(median(idx[0], idx[s], idx[2*s]),
				median(idx[m-s], idx[m], idx[m+s]),
				median(idx[last-2*s], idx[last-s], idx[last]))
		}
		i, j := 0, last
		for i <= j {
			for compare(idx[i], pivot) < 0 {
				i++
			}
			for compare(pivot, idx[j]) < 0 {
				j--
			}
			if i <= j {
				idx[i], idx[j] = idx[j], idx[i]
				i++
				j--
			}
		}
		// idx[:j+1] come at or before the pivot and idx[i:] at or after it.
		switch {
		case k <= j:
			idx = idx[:j+1]
		case k >= i:
			idx, k = idx[i:], k-i
		default:
			return false
		}
	}
	return false
}

// boxCentre is the box's midpoint on axis; a box with a non-finite side sorts
// as zero. It only steers the split, never the answer.
func boxCentre(b floatBox, axis int) float64 {
	c := (b.lo[axis] + b.hi[axis]) / 2
	if math.IsNaN(c) || math.IsInf(c, 0) {
		return 0
	}
	return c
}

// query appends to out, in ascending order, every index whose box is not
// floatApart from q. A node box holds its boxes, so a node apart from q holds
// none that is not.
func (t *boxTree) query(q floatBox, out []int) []int {
	out = out[:0]
	if len(t.nodes) == 0 {
		return out
	}
	var stack [64]int
	top := 1
	for top > 0 {
		top--
		n := &t.nodes[stack[top]]
		if floatApart(n.box, q) {
			continue
		}
		if n.left < 0 {
			for _, at := range t.order[n.lo:n.hi] {
				if !floatApart(t.boxes[at], q) {
					out = append(out, at)
				}
			}
			continue
		}
		stack[top], stack[top+1] = n.left, n.right
		top += 2
	}
	slices.Sort(out)
	return out
}

// queryWithin appends to out, in ascending order, every index whose box the
// float pre-test of the distance scan (gapSquaredBelowLimit) does not put past
// limit from q. A node box holds its boxes and the gap only grows as a box
// shrinks, so a node past limit holds none that is not.
func (t *boxTree) queryWithin(q floatBox, limit float64, out []int) []int {
	if limit == 0 {
		return t.queryZero(q, out)
	}
	out = out[:0]
	if len(t.nodes) == 0 {
		return out
	}
	var stack [64]int
	top := 1
	for top > 0 {
		top--
		n := &t.nodes[stack[top]]
		if gapSquaredBelowLimit(q, n.box, limit) > limit {
			continue
		}
		if n.left < 0 {
			for _, at := range t.order[n.lo:n.hi] {
				if !(gapSquaredBelowLimit(q, t.boxes[at], limit) > limit) {
					out = append(out, at)
				}
			}
			continue
		}
		stack[top], stack[top+1] = n.left, n.right
		top += 2
	}
	slices.Sort(out)
	return out
}

// gapPastZero agrees with gapSquaredBelowLimit(a, b, 0) > 0. A rounded
// gap above 2^-500 stays at least 2^-500 after subDown; its square is normal
// and remains positive after mulDown and addDown. An infinite gap follows the
// same path through NextDown(+Inf), and comparisons skip NaN axes in both
// predicates. Smaller gaps need the original calculation because squared gaps
// and their sums can underflow.
func gapPastZero(a, b floatBox) bool {
	smallGap := false
	for axis := range 3 {
		var gap float64
		switch {
		case a.hi[axis] < b.lo[axis]:
			gap = b.lo[axis] - a.hi[axis]
		case b.hi[axis] < a.lo[axis]:
			gap = a.lo[axis] - b.hi[axis]
		default:
			continue
		}
		if gap > 0x1p-500 {
			return true
		}
		smallGap = true
	}
	return smallGap && gapSquaredBelowLimit(a, b, 0) > 0
}

func (t *boxTree) queryZero(q floatBox, out []int) []int {
	out = out[:0]
	if len(t.nodes) == 0 {
		return out
	}
	var stack [64]int
	top := 1
	for top > 0 {
		top--
		n := &t.nodes[stack[top]]
		if gapPastZero(q, n.box) {
			continue
		}
		if n.left < 0 {
			for _, at := range t.order[n.lo:n.hi] {
				if !gapPastZero(q, t.boxes[at]) {
					out = append(out, at)
				}
			}
			continue
		}
		stack[top], stack[top+1] = n.left, n.right
		top += 2
	}
	slices.Sort(out)
	return out
}

// anyWithin reports whether queryWithin would return an index, stopping at the first.
func (t *boxTree) anyWithin(q floatBox, limit float64) bool {
	if len(t.nodes) == 0 {
		return false
	}
	var stack [64]int
	top := 1
	for top > 0 {
		top--
		n := &t.nodes[stack[top]]
		if gapSquaredBelowLimit(q, n.box, limit) > limit {
			continue
		}
		if n.left < 0 {
			for _, at := range t.order[n.lo:n.hi] {
				if !(gapSquaredBelowLimit(q, t.boxes[at], limit) > limit) {
					return true
				}
			}
			continue
		}
		stack[top], stack[top+1] = n.left, n.right
		top += 2
	}
	return false
}
