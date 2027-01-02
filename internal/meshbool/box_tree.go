package meshbool

import (
	"cmp"
	"context"
	"math"
	"sync"
	"sync/atomic"

	"github.com/lestrrat-3d/decad/internal/orderedwork"
	"github.com/lestrrat-3d/r3"
)

// BoxTree indexes closed boxes, each its lower and upper corner, for overlap
// queries. It is the area-split tree the held self-pair scan reads
// (newScanBoxTree), so boxes of long thin facets stay apart in it. It leaves
// out a box with a NaN coordinate, which overlaps nothing. A tree does not
// change once built. It keeps the boxes, so the caller must not write them.
type BoxTree struct{ tree heldBoxTree }

// NewBoxTree indexes boxes.
func NewBoxTree(boxes [][2]r3.Vec) BoxTree { return BoxTree{tree: newScanBoxTree(boxes)} }

// layout is t without its boxes, for a holder that can make them again (filled). It is nil for a nil t.
func (t *BoxTree) layout() *BoxTree {
	if t == nil {
		return nil
	}
	return &BoxTree{tree: heldBoxTree{nodes: t.tree.nodes, facets: t.tree.facets}}
}

// filled is the tree t is the layout of, over boxes. It is nil for a nil t, and where some leaf does not hold just its
// facets' boxes, so that t is a layout of others.
func (t *BoxTree) filled(boxes [][2]r3.Vec) *BoxTree {
	if t == nil || len(t.tree.facets) != len(boxes) {
		return nil
	}
	tree := t.tree
	for _, node := range tree.nodes {
		if node.leafStart >= 0 && heldBoxUnion(boxes, tree.facets[node.leafStart:node.leafStart+node.leafCount]) != node.box {
			return nil
		}
	}
	tree.boxes, tree.slotBoxes = boxes, make([][2]r3.Vec, len(boxes))
	for slot, facet := range tree.facets {
		tree.slotBoxes[slot] = boxes[facet]
	}
	return &BoxTree{tree: tree}
}

// newBoxTreeContext is NewBoxTree that stops when ctx ends, with ctx's error and no tree.
func newBoxTreeContext(ctx context.Context, boxes [][2]r3.Vec) (BoxTree, error) {
	workers := orderedwork.Workers(ctx, orderedwork.EachWorkers(len(boxes), heldBoxHaltSize+1))
	tree, ok := buildScanBoxTreeShared(boxes, workers, func() bool { return ctx.Err() != nil })
	if !ok {
		return BoxTree{}, cmp.Or(ctx.Err(), context.Canceled)
	}
	return BoxTree{tree: tree}, nil
}

// lazyBoxTree is the BoxTree over one tessellation's facet boxes. The first
// pair scan of any BoolMesh that shares it builds it.
type lazyBoxTree struct {
	once sync.Once
	tree BoxTree
	// cover is the facets' cover index (BoolMesh.pairCover).
	cover atomic.Pointer[facetCoverIndex]
}

// pairTree is NewBoxTree(bm.Boxes), built once per tessellation that
// PrepContext prepared.
func (bm *BoolMesh) pairTree() BoxTree {
	t := bm.boxTree
	if t == nil {
		return NewBoxTree(bm.Boxes)
	}
	t.once.Do(func() { t.tree = NewBoxTree(bm.Boxes) })
	return t.tree
}

// AppendOverlaps appends to dst, once each and in tree order, the index of every
// box that overlaps box (BoxesOverlap). It returns dst and stack, which it uses as
// scratch. A node's box contains every box below it, so a node whose own box
// misses holds no box to report.
func (t BoxTree) AppendOverlaps(dst, stack []int, box [2]r3.Vec) ([]int, []int) {
	nodes := t.tree.nodes
	if len(nodes) == 0 {
		return dst, stack
	}
	stack = append(stack[:0], 0)
	for len(stack) > 0 {
		last := len(stack) - 1
		node := &nodes[stack[last]]
		stack = stack[:last]
		if !BoxesOverlap(box, node.box) {
			continue
		}
		if node.leafStart < 0 {
			stack = append(stack, node.right, node.left)
			continue
		}
		from, to := node.leafStart, node.leafStart+node.leafCount
		facets := t.tree.facets[from:to]
		for k, other := range t.tree.slotBoxes[from:to] {
			if BoxesOverlap(box, other) {
				dst = append(dst, facets[k])
			}
		}
	}
	return dst, stack
}

// overlapPoll is how many nodes appendOverlapsWork visits for one charge.
const overlapPoll = 64

// appendOverlapsWork is AppendOverlaps that charges the nodes it visits, some at a time and before it visits them, and
// the facets it finds before it appends them. It stops at the first refusal and then finds nothing.
func (t BoxTree) appendOverlapsWork(dst []int, box [2]r3.Vec, charge func(int) error) ([]int, error) {
	return t.appendOverlapsPaid(dst, box, 0, charge)
}

// appendOverlapsPaid is appendOverlapsWork for a caller that has charged the first paid nodes.
func (t BoxTree) appendOverlapsPaid(dst []int, box [2]r3.Vec, paid int, charge func(int) error) ([]int, error) {
	return t.appendWithinPaid(dst, box, nil, paid, charge)
}

// slabBox is a box askew to the axes: the points v with |axes[k]·(v-mid)| <= half[k] for each k. The axes need not be
// square to one another, nor of length 1.
type slabBox struct {
	mid  r3.Vec
	axes [3]r3.Vec
	half [3]float64
	// abs holds the axes' absolute values and far the largest of mid's, both for misses.
	abs [3]r3.Vec
	far float64
}

func newSlabBox(mid r3.Vec, axes [3]r3.Vec, half [3]float64) *slabBox {
	s := &slabBox{mid: mid, axes: axes, half: half, far: largestCoordinate(mid)}
	for k, u := range axes {
		s.abs[k] = r3.Vec{X: math.Abs(u.X), Y: math.Abs(u.Y), Z: math.Abs(u.Z)}
	}
	return s
}

// misses reports that box and s share no point: along one of s's axes the two lie apart. It rounds toward false. It is
// asked for every node a search visits, so it reads no sign bit through math.Abs, which a race build checks at each call.
func (s *slabBox) misses(box *[2]r3.Vec) bool {
	// The sums below round by far less than round times their terms, and where a term is too small for that, a halving or
	// a product that loses its last bits, by far less than tiny.
	const (
		round = 0x1p-40
		tiny  = 0x1p-1000
	)
	c := r3.Vec{X: (box[0].X+box[1].X)/2 - s.mid.X, Y: (box[0].Y+box[1].Y)/2 - s.mid.Y, Z: (box[0].Z+box[1].Z)/2 - s.mid.Z}
	h := r3.Vec{X: (box[1].X - box[0].X) / 2, Y: (box[1].Y - box[0].Y) / 2, Z: (box[1].Z - box[0].Z) / 2}
	// No coordinate of the box or of mid is larger than this.
	size := 2*s.far + plainAbs(c.X) + plainAbs(c.Y) + plainAbs(c.Z) + h.X + h.Y + h.Z
	for k := range s.axes {
		u, a := &s.axes[k], &s.abs[k]
		spread := h.X*a.X + h.Y*a.Y + h.Z*a.Z
		if plainAbs(u.X*c.X+u.Y*c.Y+u.Z*c.Z) > (s.half[k]+spread+round*size*(a.X+a.Y+a.Z)+tiny)*(1+round) {
			return true
		}
	}
	return false
}

// plainAbs is |x| by a comparison. A NaN stays one.
func plainAbs(x float64) float64 {
	if x < 0 {
		return -x
	}
	return x
}

// appendWithinPaid is appendOverlapsPaid that, where within is not nil, also leaves out the boxes that within misses.
func (t BoxTree) appendWithinPaid(dst []int, box [2]r3.Vec, within *slabBox, paid int, charge func(int) error) ([]int, error) {
	return appendWithinNodes(&t.tree, nil, dst, box, within, paid, charge)
}

// appendWithinNodes is appendWithinPaid over tree. Where split is not nil, tree is its tree, and an unsplit node is split
// when it is reached.
func appendWithinNodes(tree *heldBoxTree, split *splitTree, dst []int, box [2]r3.Vec, within *slabBox, paid int,
	charge func(int) error) ([]int, error) {
	from := len(dst)
	if len(tree.nodes) == 0 {
		return dst, charge(1)
	}
	var room [128]int
	stack := append(room[:0], 0)
	for left := paid; len(stack) > 0; left-- {
		if left == 0 {
			if err := charge(overlapPoll); err != nil {
				return dst[:from], err
			}
			left = overlapPoll
		}
		last := len(stack) - 1
		index := stack[last]
		node := &tree.nodes[index]
		stack = stack[:last]
		if !BoxesOverlap(box, node.box) || within != nil && within.misses(&node.box) {
			continue
		}
		if split != nil && node.leafStart == unsplitNode {
			split.split(index)
			node = &tree.nodes[index] // The split may have moved the nodes.
		}
		if node.leafStart < 0 {
			stack = append(stack, node.right, node.left)
			continue
		}
		start, end := node.leafStart, node.leafStart+node.leafCount
		facets, boxes, hits := tree.facets[start:end], tree.slotBoxes[start:end], 0
		// The matches are held here until their charge passes, so each box is tested once and a refusal writes none
		// of this leaf into dst's backing array.
		var found [heldBoxLeafSize]int
		for k := range boxes {
			if BoxesOverlap(box, boxes[k]) && (within == nil || !within.misses(&boxes[k])) {
				found[hits] = facets[k]
				hits++
			}
		}
		if hits == 0 {
			continue
		}
		if err := charge(hits); err != nil {
			return dst[:from], err
		}
		dst = append(dst, found[:hits]...)
	}
	return dst, nil
}

// anyOverlap reports whether hit accepts a facet whose box shares a point with box, and stops at the first. It asks stop
// before every overlapPoll nodes, and an error of stop ends it.
func (t BoxTree) anyOverlap(box [2]r3.Vec, stop func() error, hit func(facet int) bool) (bool, error) {
	nodes := t.tree.nodes
	if len(nodes) == 0 {
		return false, stop()
	}
	var room [128]int
	stack := append(room[:0], 0)
	for read := 0; len(stack) > 0; read++ {
		if read%overlapPoll == 0 {
			if err := stop(); err != nil {
				return false, err
			}
		}
		last := len(stack) - 1
		node := &nodes[stack[last]]
		stack = stack[:last]
		if !BoxesOverlap(box, node.box) {
			continue
		}
		if node.leafStart < 0 {
			stack = append(stack, node.right, node.left)
			continue
		}
		start, end := node.leafStart, node.leafStart+node.leafCount
		for k, other := range t.tree.slotBoxes[start:end] {
			if BoxesOverlap(box, other) && hit(t.tree.facets[start+k]) {
				return true, nil
			}
		}
	}
	return false, nil
}

// OverlapsContext reports whether any indexed box overlaps box, stopping on cancellation.
func (t BoxTree) OverlapsContext(ctx context.Context, box [2]r3.Vec) (bool, error) {
	return t.anyOverlap(box, ctx.Err, func(int) bool { return true })
}

// Overlaps reports whether any indexed box overlaps box (BoxesOverlap), and returns stack, which it uses as scratch.
func (t BoxTree) Overlaps(stack []int, box [2]r3.Vec) (bool, []int) {
	nodes := t.tree.nodes
	if len(nodes) == 0 {
		return false, stack
	}
	stack = append(stack[:0], 0)
	for len(stack) > 0 {
		last := len(stack) - 1
		node := &nodes[stack[last]]
		stack = stack[:last]
		if !BoxesOverlap(box, node.box) {
			continue
		}
		if node.leafStart < 0 {
			stack = append(stack, node.right, node.left)
			continue
		}
		for _, other := range t.tree.slotBoxes[node.leafStart : node.leafStart+node.leafCount] {
			if BoxesOverlap(box, other) {
				return true, stack
			}
		}
	}
	return false, stack
}
