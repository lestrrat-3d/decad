package meshbool

import (
	"context"
	"sync"

	"github.com/lestrrat-3d/decad/internal/orderedwork"
	"github.com/lestrrat-3d/r3"
)

// unsplitNode marks a node of a splitTree that no search has reached: its facets are facets[left : left+leafCount].
const unsplitNode = -2

// splitTree is newScanBoxTree over boxes, with each node split when a search first reaches it. A rim reading asks a few
// boxes of a large operand, and builds only the branches they meet. A node's split reads only its own facets, in the
// order the splits above it left them, so every node and leaf is the one the whole build makes, and a search lists the
// same facets in the same order. Only the numbering of the nodes differs, until whole renumbers them.
type splitTree struct {
	mu   sync.Mutex
	tree heldBoxTree
	keys *heldBoxKeys
}

func newSplitTree(boxes [][2]r3.Vec) *splitTree {
	facets := make([]int, 0, len(boxes))
	for i, box := range boxes {
		// BoxesOverlap is false for a box with a NaN coordinate.
		if !heldBoxHasNaN(box) {
			facets = append(facets, i)
		}
	}
	t := &splitTree{tree: heldBoxTree{boxes: boxes, facets: facets, slotBoxes: make([][2]r3.Vec, len(facets))}}
	if len(facets) > 0 {
		t.keys = newHeldBoxKeys(boxes, facets)
		t.tree.nodes = []heldBoxNode{{box: heldBoxUnion(boxes, facets), leafStart: unsplitNode, leafCount: len(facets)}}
	}
	return t
}

// split makes node i a leaf, or splits it in two unsplit nodes.
func (t *splitTree) split(i int) {
	node := t.tree.nodes[i]
	from, count := node.left, node.leafCount
	facets := t.tree.facets[from : from+count]
	if count <= heldBoxLeafSize {
		for k, facet := range facets {
			t.tree.slotBoxes[from+k] = t.tree.boxes[facet]
		}
		t.tree.nodes[i] = heldBoxNode{box: node.box, leafStart: from, leafCount: count}
		return
	}
	middle := count / 2
	halves := splitHeldBox(t.tree.boxes, facets, t.keys, node.box)
	left := len(t.tree.nodes)
	t.tree.nodes = append(t.tree.nodes,
		heldBoxNode{box: halves[0], left: from, leafStart: unsplitNode, leafCount: middle},
		heldBoxNode{box: halves[1], left: from + middle, leafStart: unsplitNode, leafCount: count - middle})
	t.tree.nodes[i] = heldBoxNode{box: node.box, left: left, right: left + 1, leafStart: -1}
}

// appendWithin is BoxTree.appendWithinPaid, which splits the nodes it reaches first.
func (t *splitTree) appendWithin(dst []int, box [2]r3.Vec, within *slabBox, paid int, charge func(int) error) ([]int, error) {
	t.mu.Lock()
	defer t.mu.Unlock()
	return appendWithinNodes(&t.tree, t, dst, box, within, paid, charge)
}

// whole builds the branches no search has reached and returns the finished tree, which is newScanBoxTree over the
// boxes, on the goroutines newBoxTreeContext would take. It stops when ctx ends, with ctx's error; the branches it had not built stay unsplit.
func (t *splitTree) whole(ctx context.Context) (*BoxTree, error) {
	t.mu.Lock()
	defer t.mu.Unlock()
	workers, reserved := orderedwork.ReserveWorkers(orderedwork.Workers(ctx, orderedwork.EachWorkers(len(t.tree.facets), heldBoxHaltSize+1)))
	defer orderedwork.ReleaseWorkers(reserved)
	var mu sync.Mutex
	halt := func() bool {
		mu.Lock()
		defer mu.Unlock()
		return ctx.Err() != nil
	}
	// The nodes appended below are whole, so the loop meets no unsplit one among them.
	for i := range len(t.tree.nodes) {
		node := t.tree.nodes[i]
		if node.leafStart != unsplitNode {
			continue
		}
		from, count := node.left, node.leafCount
		sub := heldBoxTree{facets: make([]int, 0, count)}
		if sub.forkIn(t.tree.boxes, t.tree.facets[from:from+count], t.keys, node.box, halt, workers) < 0 {
			return nil, ctx.Err()
		}
		for slot, facet := range sub.facets {
			t.tree.slotBoxes[from+slot] = t.tree.boxes[facet]
		}
		// sub's root takes node i, and the rest follow the nodes already there.
		at := len(t.tree.nodes) - 1
		for k, n := range sub.nodes {
			if n.leafStart < 0 {
				n.left, n.right = n.left+at, n.right+at
			} else {
				n.leafStart += from
			}
			if k == 0 {
				t.tree.nodes[i] = n
				continue
			}
			t.tree.nodes = append(t.tree.nodes, n)
		}
	}
	t.keys = nil
	t.tree.nodes = preorderNodes(t.tree.nodes)
	return &BoxTree{tree: t.tree}, nil
}

// preorderNodes lists the nodes as buildIn lays them: each before its left branch, and that before its right one.
func preorderNodes(nodes []heldBoxNode) []heldBoxNode {
	if len(nodes) == 0 {
		return nodes
	}
	out := make([]heldBoxNode, 0, len(nodes))
	var lay func(i int) int
	lay = func(i int) int {
		at := len(out)
		out = append(out, nodes[i])
		if nodes[i].leafStart < 0 {
			left := lay(nodes[i].left)
			out[at].left, out[at].right = left, lay(nodes[i].right)
		}
		return at
	}
	lay(0)
	return out
}
