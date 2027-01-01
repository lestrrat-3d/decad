package meshbool

import (
	"context"
	"fmt"
	"math"
	"math/bits"
	"slices"
	"sort"
	"sync"
	"unsafe"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/orderedwork"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

const minWideFoldFacets = 64

// heldWideFold indexes the unpadded boxes of facets that were too wide for the
// grid. Tree indices are positions in facets, so sorting hits restores the
// original wide-list order and lets firstFoldAmong charge each skipped entry.
type heldWideFold struct {
	tree        heldBoxTree
	facets      []int32
	hits, stack []int
}

// indexWideFoldFacets is for a read-only first-fold scan with cached boxes.
// The grid lists no wide facet in a cell, so their original positions after
// the grid candidates do not depend on which of the wide facets overlap.
func (e *heldEmbedding) indexWideFoldFacets() *heldWideFold {
	if !e.memoOn || len(e.wide) < minWideFoldFacets {
		return nil
	}
	// The original disjointness comparisons can keep a NaN box. The
	// tree cannot reproduce that rule, so keep the original scan.
	if slices.ContainsFunc(e.box, heldBoxHasNaN) {
		return nil
	}
	boxes := make([][2]r3.Vec, len(e.wide))
	for at, facet := range e.wide {
		boxes[at] = e.box[facet]
	}
	wide := &heldWideFold{tree: newQueryBoxTree(boxes), facets: e.wide}
	e.wide = nil
	return wide
}

// heldBoxTree indexes the unchanged facet boxes for the first read-only scan.
// Repair indexes boxes padded by the largest move (heldEmbedding.rtree), or
// uses the padded grid, because a moved vertex changes its box.
type heldBoxTree struct {
	nodes  []heldBoxNode
	boxes  [][2]r3.Vec
	facets []int
	// slotBoxes is boxes in leaf order: slotBoxes[s] is boxes[facets[s]].
	// The self-pair scan reads a leaf's boxes in order, not through facets.
	slotBoxes [][2]r3.Vec
	// slotWorld is, for an oriented tree, each facet's world box in leaf
	// order. Only parallelClean fills it, before its workers share the tree.
	slotWorld [][2]r3.Vec
	// queryCeiling is the highest queried facet index in each node, or the
	// facet count if it contains any non-query facet. Only cleanPairs uses it.
	queryCeiling []int
	oriented     bool
}

// A build polls for cancellation on entry and at nodes larger than heldBoxHaltSize.
const heldBoxHaltSize = 4096

type heldBoxNode struct {
	box                  [2]r3.Vec
	left, right          int
	leafStart, leafCount int
}

// heldBoxLeafSize reduces tree traversal work while keeping leaf checks exact.
const heldBoxLeafSize = 16

func newHeldBoxTree(e *heldEmbedding) heldBoxTree {
	boxes := make([][2]r3.Vec, len(e.h.Tris))
	for i := range boxes {
		boxes[i] = e.triBox(i)
	}
	return newScanBoxTree(boxes)
}

// newHeldScanTree can index three other linear projections of the same held
// triangles. Their exact dot products lie in the interval hull of the three
// corners, so disjoint closed boxes omit only disjoint triangles. Any nonfinite
// endpoint abandons the entire alternate coordinate system, including earlier
// projections, and builds the world tree instead.
func newHeldScanTree(ctx context.Context, e *heldEmbedding) (heldBoxTree, error) {
	if !orientedScanAxes(e.h.ScanAxes) {
		return newHeldBoxTree(e), nil
	}
	tree, ok, err := newOrientedScanTree(ctx, e.h)
	if err != nil || ok {
		return tree, err
	}
	return newHeldBoxTree(e), nil
}

// orientedScanAxes reports whether axes select an alternate projection, as
// opposed to none or a signed permutation of the world axes, which keep the
// world boxes.
func orientedScanAxes(axes [3]r3.Vec) bool {
	return axes != [3]r3.Vec{} && !coordinateScanAxes(axes)
}

// newOrientedScanTree is newHeldScanTree's alternate-axes tree. It reads only
// h's vertices, facets and axes, never the heldEmbedding caches, so it may run
// beside work that fills them. A false result, with a nil error, means some
// projected endpoint is not finite and the caller builds the world tree.
func newOrientedScanTree(ctx context.Context, h HeldRounding) (heldBoxTree, bool, error) {
	axes := h.ScanAxes
	projected := make([][2]r3.Vec, len(h.Verts))
	for i, vertex := range h.Verts {
		if i%proofbound.WorkPollInterval == 0 {
			if err := ctx.Err(); err != nil {
				return heldBoxTree{}, false, err
			}
		}
		var lo, hi [3]float64
		for k, axis := range axes {
			iv := FivDot(FivVecOf(vertex), FivVecOf(axis))
			if proofbound.IsNonFinite(iv.Lo) || proofbound.IsNonFinite(iv.Hi) {
				return heldBoxTree{}, false, nil
			}
			lo[k], hi[k] = iv.Lo, iv.Hi
		}
		projected[i] = [2]r3.Vec{r3.NewVec(lo[0], lo[1], lo[2]), r3.NewVec(hi[0], hi[1], hi[2])}
	}
	boxes := make([][2]r3.Vec, len(h.Tris))
	for i, tri := range h.Tris {
		if i%proofbound.WorkPollInterval == 0 {
			if err := ctx.Err(); err != nil {
				return heldBoxTree{}, false, err
			}
		}
		box := projected[tri[0]]
		// Every endpoint is finite, so the builtin min and max agree with
		// math.Min and math.Max bit for bit, signed zeros included.
		for _, v := range tri[1:] {
			p := projected[v]
			box[0] = r3.NewVec(min(box[0].X, p[0].X), min(box[0].Y, p[0].Y), min(box[0].Z, p[0].Z))
			box[1] = r3.NewVec(max(box[1].X, p[1].X), max(box[1].Y, p[1].Y), max(box[1].Z, p[1].Z))
		}
		boxes[i] = box
	}
	tree := newScanBoxTree(boxes)
	tree.oriented = true
	return tree, true, ctx.Err()
}

func coordinateScanAxes(axes [3]r3.Vec) bool {
	for _, axis := range axes {
		nonzero := 0
		for _, c := range [...]float64{axis.X, axis.Y, axis.Z} {
			if c == 0 {
				continue
			}
			if c != 1 && c != -1 {
				return false
			}
			nonzero++
		}
		if nonzero != 1 {
			return false
		}
	}
	return true
}

// prepareQueryCeilings lets the read-only scan discard whole nodes containing
// only query facets already paired from their lower index. A non-query facet
// must still be compared with every query, whatever its own index.
func (tree *heldBoxTree) prepareQueryCeilings(ctx context.Context, queryFacet []bool) error {
	tree.queryCeiling = make([]int, len(tree.nodes))
	// Children follow their parent in nodes, so reverse order reads completed
	// child ceilings without another traversal or a recursive stack.
	for i, node := range slices.Backward(tree.nodes) {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return err
			}
		}
		if node.leafStart < 0 {
			tree.queryCeiling[i] = max(tree.queryCeiling[node.left], tree.queryCeiling[node.right])
			continue
		}
		ceiling := -1
		for _, j := range tree.facets[node.leafStart : node.leafStart+node.leafCount] {
			if !queryFacet[j] {
				ceiling = len(queryFacet)
				break
			}
			ceiling = max(ceiling, j)
		}
		tree.queryCeiling[i] = ceiling
	}
	return ctx.Err()
}

func newBoxTree(boxes [][2]r3.Vec) heldBoxTree {
	return buildBoxTree(boxes, true)
}

// newScanBoxTree is newBoxTree with each node split on the axis whose halves
// have the smaller total surface area, ordered by box centre. A held mesh of
// long thin facets leaves the longest-axis, lower-corner split with sibling
// nodes whose boxes overlap although few of their facets do; the area rule
// keeps siblings apart, so the self-pair scan reaches far fewer node and
// facet pairs. The tree holds the same facets, balanced by count, and its
// node boxes still contain everything below them, so every scan answer is
// the same (agent-docs/tessellation-design.md §1, the Embedding row).
func newScanBoxTree(boxes [][2]r3.Vec) heldBoxTree {
	return buildBoxTreeSplit(boxes, true, true)
}

// newQueryBoxTree builds a tree for read-only facet queries without keeping
// the leaf-order box copy used only by held self-pair scans.
func newQueryBoxTree(boxes [][2]r3.Vec) heldBoxTree {
	return buildBoxTree(boxes, false)
}

func buildBoxTree(boxes [][2]r3.Vec, keepSlotBoxes bool) heldBoxTree {
	return buildBoxTreeSplit(boxes, keepSlotBoxes, false)
}

func buildBoxTreeSplit(boxes [][2]r3.Vec, keepSlotBoxes, byArea bool) heldBoxTree {
	tree, _ := buildBoxTreeHalting(boxes, keepSlotBoxes, byArea, nil)
	return tree
}

// buildBoxTreeHalting is buildBoxTreeSplit that stops once halt reports true, and then reports false with no tree.
func buildBoxTreeHalting(boxes [][2]r3.Vec, keepSlotBoxes, byArea bool, halt func() bool) (heldBoxTree, bool) {
	return buildBoxTreeForked(boxes, keepSlotBoxes, byArea, halt, 1)
}

// buildScanBoxTreeShared is an area-split buildBoxTreeHalting, with slot boxes, on up to workers goroutines, of which
// orderedwork.ReserveWorkers grants the extra ones. The tree is the same on any count, and so is the number of times
// halt is asked while it reports false. halt is never asked by two goroutines at once, nor again once it reports true.
func buildScanBoxTreeShared(boxes [][2]r3.Vec, workers int, halt func() bool) (heldBoxTree, bool) {
	if len(boxes) <= heldBoxHaltSize || workers < 2 {
		return buildBoxTreeForked(boxes, true, true, halt, 1)
	}
	workers, reserved := orderedwork.ReserveWorkers(workers)
	defer orderedwork.ReleaseWorkers(reserved)
	if workers > 1 && halt != nil {
		var mu sync.Mutex
		stopped, ask := false, halt
		halt = func() bool {
			mu.Lock()
			defer mu.Unlock()
			stopped = stopped || ask()
			return stopped
		}
	}
	return buildBoxTreeForked(boxes, true, true, halt, workers)
}

// buildBoxTreeForked builds buildBoxTreeHalting's tree on up to workers goroutines (forkIn).
func buildBoxTreeForked(boxes [][2]r3.Vec, keepSlotBoxes, byArea bool, halt func() bool, workers int) (heldBoxTree, bool) {
	facets := make([]int, 0, len(boxes))
	for i, box := range boxes {
		// BoxesOverlap is false for a box with a NaN coordinate.
		if heldBoxHasNaN(box) {
			continue
		}
		facets = append(facets, i)
	}
	tree := heldBoxTree{nodes: make([]heldBoxNode, 0, heldBoxNodeCount(len(facets))), boxes: boxes,
		facets: make([]int, 0, len(facets))}
	if halt != nil && halt() {
		return heldBoxTree{}, false
	}
	if len(facets) > 0 {
		var keys *heldBoxKeys
		if byArea {
			keys = newHeldBoxKeys(boxes, facets)
		}
		if tree.forkIn(boxes, facets, keys, heldBoxUnion(boxes, facets), halt, workers) < 0 {
			return heldBoxTree{}, false
		}
	}
	if keepSlotBoxes {
		tree.slotBoxes = make([][2]r3.Vec, len(tree.facets))
		for s, facet := range tree.facets {
			tree.slotBoxes[s] = boxes[facet]
		}
	}
	return tree, true
}

func heldBoxNodeCount(facets int) int {
	if facets == 0 {
		return 0
	}
	if facets <= heldBoxLeafSize {
		return 1
	}
	partitions := 1 << (bits.Len(uint((facets-1)/heldBoxLeafSize)) - 1)
	leaves := partitions + min(partitions, facets-heldBoxLeafSize*partitions)
	return 2*leaves - 1
}

func (tree *heldBoxTree) visitOverlaps(box [2]r3.Vec, poll func() error,
	visit func(int) error) error {
	if poll != nil {
		if err := poll(); err != nil {
			return err
		}
	}
	if len(tree.nodes) == 0 {
		return nil
	}
	stack := make([]int, 1, 64)
	work := 0
	for len(stack) > 0 {
		work++
		if work%256 == 0 && poll != nil {
			if err := poll(); err != nil {
				return err
			}
		}
		last := len(stack) - 1
		nodeIndex := stack[last]
		stack = stack[:last]
		node := &tree.nodes[nodeIndex]
		if !boxesOverlapByRef(&box, &node.box) {
			continue
		}
		if node.leafStart >= 0 {
			for _, facet := range tree.facets[node.leafStart : node.leafStart+node.leafCount] {
				work++
				if work%256 == 0 && poll != nil {
					if err := poll(); err != nil {
						return err
					}
				}
				if !boxesOverlapByRef(&box, &tree.boxes[facet]) {
					continue
				}
				if err := visit(facet); err != nil {
					return err
				}
			}
			continue
		}
		stack = append(stack, node.right, node.left)
	}
	if poll != nil {
		return poll()
	}
	return nil
}

// appendWithin appends to dst every indexed box b with BoxesWithin(box, b, slack), in tree order, and returns dst
// and stack, which it uses as scratch. A node's box contains every box below it, and BoxesWithin never turns false
// as its second box grows: each side compares a corner of one box with a corner of the other moved by the same
// slack, through comparisons and one rounded subtraction, both monotone. So a node it rejects holds no box it keeps.
// A box with a NaN coordinate, which the tree leaves out, fails BoxesWithin too.
func (tree *heldBoxTree) appendWithin(dst, stack []int, box [2]r3.Vec, slack float64) ([]int, []int) {
	if len(tree.nodes) == 0 {
		return dst, stack
	}
	stack = append(stack[:0], 0)
	for len(stack) > 0 {
		last := len(stack) - 1
		node := tree.nodes[stack[last]]
		stack = stack[:last]
		if !BoxesWithin(box, node.box, slack) {
			continue
		}
		if node.leafStart < 0 {
			stack = append(stack, node.right, node.left)
			continue
		}
		for _, facet := range tree.facets[node.leafStart : node.leafStart+node.leafCount] {
			if BoxesWithin(box, tree.boxes[facet], slack) {
				dst = append(dst, facet)
			}
		}
	}
	return dst, stack
}

func heldBoxHasNaN(box [2]r3.Vec) bool {
	for _, point := range box {
		if math.IsNaN(point.X) || math.IsNaN(point.Y) || math.IsNaN(point.Z) {
			return true
		}
	}
	return false
}

// heldBoxKeys holds, per axis and facet, the centre order key heldBoxOrderKey(boxes[facet], axis, true). An
// area-split build selects medians on all three axes at every level, so it reads each key many times; computing
// each once leaves every key, and so every comparison and the tree, exactly as before.
type heldBoxKeys [3][]float64

// newHeldBoxKeys fills the keys of facets. Entries of facets left out of the tree stay zero and are never read.
func newHeldBoxKeys(boxes [][2]r3.Vec, facets []int) *heldBoxKeys {
	var keys heldBoxKeys
	all := make([]float64, 3*len(boxes))
	for axis := range keys {
		keys[axis] = all[axis*len(boxes) : (axis+1)*len(boxes) : (axis+1)*len(boxes)]
	}
	for _, facet := range facets {
		for axis := range keys {
			keys[axis][facet] = heldBoxOrderKey(boxes[facet], axis, true)
		}
	}
	return &keys
}

// buildIn adds the node for facets and its descendants. keys is nil for a longest-axis, lower-corner split.
// A canceled build returns -1. The callback stays on the build stack so the completed tree holds only index data.
func (tree *heldBoxTree) buildIn(boxes [][2]r3.Vec, facets []int, keys *heldBoxKeys, box [2]r3.Vec, halt func() bool) int {
	if halt != nil && len(facets) > heldBoxHaltSize && halt() {
		return -1
	}
	index := len(tree.nodes)
	tree.nodes = append(tree.nodes, heldBoxNode{box: box, leafStart: -1})
	if len(facets) <= heldBoxLeafSize {
		tree.nodes[index].leafStart = len(tree.facets)
		tree.nodes[index].leafCount = len(facets)
		tree.facets = append(tree.facets, facets...)
		return index
	}
	middle := len(facets) / 2
	halves := splitHeldBox(boxes, facets, keys, box)
	left := tree.buildIn(boxes, facets[:middle], keys, halves[0], halt)
	if left < 0 {
		return -1
	}
	right := tree.buildIn(boxes, facets[middle:], keys, halves[1], halt)
	if right < 0 {
		return -1
	}
	tree.nodes[index].left, tree.nodes[index].right = left, right
	return index
}

// splitHeldBox partitions facets about their median for a node of box, and returns the boxes of the two halves.
func splitHeldBox(boxes [][2]r3.Vec, facets []int, keys *heldBoxKeys, box [2]r3.Vec) [2][2]r3.Vec {
	middle := len(facets) / 2
	if keys == nil {
		axis := 0
		extent := [3]float64{box[1].X - box[0].X, box[1].Y - box[0].Y, box[1].Z - box[0].Z}
		if extent[1] > extent[axis] {
			axis = 1
		}
		if extent[2] > extent[axis] {
			axis = 2
		}
		selectHeldBoxMedian(facets, boxes, axis, middle)
		return [2][2]r3.Vec{heldBoxUnion(boxes, facets[:middle]), heldBoxUnion(boxes, facets[middle:])}
	}
	axis, halves := bestAreaSplitAxis(facets, boxes, keys, middle)
	// The order is total, so this gives each half the facets that its box was read from.
	selectHeldBoxKeyMedian(facets, keys[axis], middle)
	return halves
}

// forkIn is buildIn with the two halves of a large node built on up to workers goroutines. The halves partition
// disjoint parts of facets and only read boxes and keys. The second half builds its own tree, which is then appended
// after the first, so the nodes and facets lie as buildIn lays them.
func (tree *heldBoxTree) forkIn(boxes [][2]r3.Vec, facets []int, keys *heldBoxKeys, box [2]r3.Vec, halt func() bool,
	workers int) int {
	if workers < 2 || len(facets) <= heldBoxHaltSize {
		return tree.buildIn(boxes, facets, keys, box, halt)
	}
	if halt != nil && halt() {
		return -1
	}
	index := len(tree.nodes)
	tree.nodes = append(tree.nodes, heldBoxNode{box: box, leafStart: -1})
	middle := len(facets) / 2
	halves := splitHeldBox(boxes, facets, keys, box)
	var second heldBoxTree
	var root int
	var done sync.WaitGroup
	done.Go(func() {
		second.nodes = make([]heldBoxNode, 0, heldBoxNodeCount(len(facets)-middle))
		second.facets = make([]int, 0, len(facets)-middle)
		root = second.forkIn(boxes, facets[middle:], keys, halves[1], halt, workers/2)
	})
	left := tree.forkIn(boxes, facets[:middle], keys, halves[0], halt, workers-workers/2)
	done.Wait()
	if left < 0 || root < 0 {
		return -1
	}
	at, from := len(tree.nodes), len(tree.facets)
	for _, node := range second.nodes {
		if node.leafStart < 0 {
			node.left, node.right = node.left+at, node.right+at
		} else {
			node.leafStart += from
		}
		tree.nodes = append(tree.nodes, node)
	}
	tree.facets = append(tree.facets, second.facets...)
	tree.nodes[index].left, tree.nodes[index].right = left, at+root
	return index
}

// bestAreaSplitAxis returns the axis whose centre-ordered median split of
// facets has the smaller total surface area of its two halves' boxes, the
// lowest axis on a tie or a non-finite area. Any axis yields a correct tree;
// this one only makes the scan cheaper. It leaves facets partitioned on the
// last axis it tried. It also returns the boxes of the two halves on the
// chosen axis.
func bestAreaSplitAxis(facets []int, boxes [][2]r3.Vec, keys *heldBoxKeys, middle int) (int, [2][2]r3.Vec) {
	best, bestCost := 0, math.Inf(1)
	var bestHalves [2][2]r3.Vec
	for axis := range 3 {
		selectHeldBoxKeyMedian(facets, keys[axis], middle)
		halves := [2][2]r3.Vec{heldBoxUnion(boxes, facets[:middle]), heldBoxUnion(boxes, facets[middle:])}
		cost := heldBoxArea(halves[0]) + heldBoxArea(halves[1])
		switch {
		case cost < bestCost:
			best, bestCost, bestHalves = axis, cost, halves
		case axis == 0:
			bestHalves = halves
		}
	}
	return best, bestHalves
}

// heldBoxArea is half the surface area of box.
func heldBoxArea(box [2]r3.Vec) float64 {
	dx, dy, dz := box[1].X-box[0].X, box[1].Y-box[0].Y, box[1].Z-box[0].Z
	// Explicit float64 conversions block FMA fusion, so near-ties split the same way on every architecture.
	return float64(dx*dy) + float64(dy*dz) + float64(dz*dx)
}

// heldBoxUnion is the smallest box that holds the boxes of facets. The result
// does not depend on the order of facets: the tree admits no NaN box, and the
// builtin min and max agree with math.Min and math.Max bit for bit, signed
// zeros and infinities included.
func heldBoxUnion(boxes [][2]r3.Vec, facets []int) [2]r3.Vec {
	box := boxes[facets[0]]
	for _, facet := range facets[1:] {
		o := boxes[facet] // one copy costs less than six reads, most of all under the race detector
		box[0].X, box[0].Y, box[0].Z = min(box[0].X, o[0].X), min(box[0].Y, o[0].Y), min(box[0].Z, o[0].Z)
		box[1].X, box[1].Y, box[1].Z = max(box[1].X, o[1].X), max(box[1].Y, o[1].Y), max(box[1].Z, o[1].Z)
	}
	return box
}

// heldBoxOrderKey is the coordinate on axis that a median selection orders
// a box by: its lower corner, or with byCentre the sum of its corners, which
// orders as the centre does. A sum that is NaN (opposite infinities) falls
// back to the lower corner.
func heldBoxOrderKey(box [2]r3.Vec, axis int, byCentre bool) float64 {
	lo := heldBoxAxis(box[0], axis)
	if !byCentre {
		return lo
	}
	if sum := lo + heldBoxAxis(box[1], axis); sum == sum {
		return sum
	}
	return lo
}

// selectHeldBoxMedian puts the facet of rank middle, in lower-corner order on axis with ties broken by index, at
// facets[middle], the lower ranks before it and the higher after it.
func selectHeldBoxMedian(facets []int, boxes [][2]r3.Vec, axis, middle int) {
	selectHeldMedian(facets, middle, func(a, b int) bool {
		x := heldBoxOrderKey(boxes[a], axis, false)
		y := heldBoxOrderKey(boxes[b], axis, false)
		return x < y || x == y && a < b
	})
}

// selectHeldBoxKeyMedian is selectHeldMedian ordered by stored keys, key[facet], with ties broken by index. It
// takes the same steps as selectHeldMedian with that order, comparison for comparison and swap for swap, so it
// leaves the same permutation; it compares inline because the partition loop dominates an area-split build.
func selectHeldBoxKeyMedian(facets []int, key []float64, middle int) {
	maxSteps := 2 * bits.Len(uint(len(facets)))
	for lo, hi, steps := 0, len(facets)-1, 0; lo < hi; steps++ {
		if steps == maxSteps {
			sort.Slice(facets[lo:hi+1], func(i, j int) bool {
				return heldKeyLess(key, facets[lo+i], facets[lo+j])
			})
			return
		}
		mid := lo + (hi-lo)/2
		a, b, c := facets[lo], facets[mid], facets[hi]
		pivot := mid
		switch {
		case heldKeyLess(key, a, b):
			if !heldKeyLess(key, b, c) {
				pivot = lo
				if heldKeyLess(key, a, c) {
					pivot = hi
				}
			}
		case heldKeyLess(key, a, c):
			pivot = lo
		case heldKeyLess(key, b, c):
			pivot = hi
		}
		facets[pivot], facets[hi] = facets[hi], facets[pivot]
		pf := facets[hi]
		pk := key[pf]
		store := lo
		for scan := lo; scan < hi; scan++ {
			f := facets[scan]
			if k := key[f]; k < pk || k == pk && f < pf {
				if store != scan {
					facets[store], facets[scan] = f, facets[store]
				}
				store++
			}
		}
		facets[store], facets[hi] = facets[hi], facets[store]
		switch {
		case store == middle:
			return
		case store < middle:
			lo = store + 1
		default:
			hi = store - 1
		}
	}
}

// heldKeyLess orders facets a and b by key, then by index.
func heldKeyLess(key []float64, a, b int) bool {
	x, y := key[a], key[b]
	return x < y || x == y && a < b
}

// selectHeldMedian partitions facets about rank middle under the strict total order less.
func selectHeldMedian(facets []int, middle int, less func(int, int) bool) {
	maxSteps := 2 * bits.Len(uint(len(facets)))
	for lo, hi, steps := 0, len(facets)-1, 0; lo < hi; steps++ {
		if steps == maxSteps {
			sort.Slice(facets[lo:hi+1], func(i, j int) bool {
				return less(facets[lo+i], facets[lo+j])
			})
			return
		}
		mid := lo + (hi-lo)/2
		pivot := medianHeldBoxFacet(facets, lo, mid, hi, less)
		facets[pivot], facets[hi] = facets[hi], facets[pivot]
		store := lo
		for scan := lo; scan < hi; scan++ {
			if less(facets[scan], facets[hi]) {
				facets[store], facets[scan] = facets[scan], facets[store]
				store++
			}
		}
		facets[store], facets[hi] = facets[hi], facets[store]
		switch {
		case store == middle:
			return
		case store < middle:
			lo = store + 1
		default:
			hi = store - 1
		}
	}
}

func medianHeldBoxFacet(facets []int, lo, mid, hi int, less func(int, int) bool) int {
	a, b, c := facets[lo], facets[mid], facets[hi]
	switch {
	case less(a, b):
		if less(b, c) {
			return mid
		}
		if less(a, c) {
			return hi
		}
		return lo
	default:
		if less(a, c) {
			return lo
		}
		if less(b, c) {
			return hi
		}
		return mid
	}
}

func heldBoxAxis(point r3.Vec, axis int) float64 {
	switch axis {
	case 0:
		return point.X
	case 1:
		return point.Y
	default:
		return point.Z
	}
}

// visitOverlapsWork charges each node and leaf candidate before inspecting it.
// The caller supplies a reusable stack with room for every tree node.
func (tree *heldBoxTree) visitOverlapsWork(box [2]r3.Vec, step func() error, stack []int,
	visit func(int) error) error {
	if len(tree.nodes) == 0 {
		return step()
	}
	if cap(stack) < len(tree.nodes) {
		return fmt.Errorf("%w: bounded box tree stack is too small", decaderr.ErrUnsupported)
	}
	stack = append(stack[:0], 0)
	for len(stack) > 0 {
		if err := step(); err != nil {
			return err
		}
		last := len(stack) - 1
		node := tree.nodes[stack[last]]
		stack = stack[:last]
		if !BoxesOverlap(box, node.box) {
			continue
		}
		if node.leafStart >= 0 {
			for _, facet := range tree.facets[node.leafStart : node.leafStart+node.leafCount] {
				if err := step(); err != nil {
					return err
				}
				if BoxesOverlap(box, tree.boxes[facet]) {
					if err := visit(facet); err != nil {
						return err
					}
				}
			}
			continue
		}
		stack = append(stack, node.right, node.left)
	}
	return nil
}

// newBoxTreeWork builds an order-preserving balanced tree while charging each
// box inspection. The caller has reserved five records per source box.
func newBoxTreeWork(boxes [][2]r3.Vec, budget *proofbound.WorkBudget) (heldBoxTree, error) {
	return buildBoxTreeWork(boxes, budget, false)
}

// newSpatialBoxTreeWork partitions each node on its longest axis. Conform
// queries restore vertex-index order before running their exact predicates.
func newSpatialBoxTreeWork(boxes [][2]r3.Vec, budget *proofbound.WorkBudget) (heldBoxTree, error) {
	return buildBoxTreeWork(boxes, budget, true)
}

func buildBoxTreeWork(boxes [][2]r3.Vec, budget *proofbound.WorkBudget, spatial bool) (heldBoxTree, error) {
	n := uint64(len(boxes))
	if n > ^uint64(0)/2 {
		return heldBoxTree{}, fmt.Errorf("%w: box tree size overflow", decaderr.ErrUnsupported)
	}
	for _, reservation := range [][2]uint64{{n, uint64(unsafe.Sizeof(int(0)))}, {n, uint64(unsafe.Sizeof(int(0)))}, {2 * n, uint64(unsafe.Sizeof(heldBoxNode{}))}, {n, uint64(unsafe.Sizeof([2]r3.Vec{}))}} {
		if err := budget.ReserveBytesMul(reservation[0], reservation[1]); err != nil {
			return heldBoxTree{}, err
		}
	}
	ids := make([]int, 0, len(boxes))
	for i, b := range boxes {
		if err := budget.Step(); err != nil {
			return heldBoxTree{}, err
		}
		if !heldBoxHasNaN(b) {
			ids = append(ids, i)
		}
	}
	tree := heldBoxTree{boxes: boxes, nodes: make([]heldBoxNode, 0, 2*len(ids)), facets: make([]int, 0, len(ids))}
	var build func([]int) (int, error)
	build = func(part []int) (int, error) {
		if err := budget.Step(); err != nil {
			return 0, err
		}
		idx := len(tree.nodes)
		tree.nodes = append(tree.nodes, heldBoxNode{leafStart: -1})
		bound := boxes[part[0]]
		for _, id := range part[1:] {
			if err := budget.Step(); err != nil {
				return 0, err
			}
			other := boxes[id]
			bound[0].X = min(bound[0].X, other[0].X)
			bound[0].Y = min(bound[0].Y, other[0].Y)
			bound[0].Z = min(bound[0].Z, other[0].Z)
			bound[1].X = max(bound[1].X, other[1].X)
			bound[1].Y = max(bound[1].Y, other[1].Y)
			bound[1].Z = max(bound[1].Z, other[1].Z)
		}
		tree.nodes[idx].box = bound
		if len(part) <= heldBoxLeafSize {
			if spatial {
				if _, err := budget.StepN(uint64(len(part))); err != nil {
					return 0, err
				}
			}
			tree.nodes[idx].leafStart = len(tree.facets)
			tree.nodes[idx].leafCount = len(part)
			tree.facets = append(tree.facets, part...)
			return idx, nil
		}
		if spatial {
			if _, err := budget.StepN(8); err != nil {
				return 0, err
			}
			axis := 0
			extent := [3]float64{bound[1].X - bound[0].X, bound[1].Y - bound[0].Y, bound[1].Z - bound[0].Z}
			if extent[1] > extent[axis] {
				axis = 1
			}
			if extent[2] > extent[axis] {
				axis = 2
			}
			if err := sortHeldBoxFacetsWork(part, boxes, axis, budget); err != nil {
				return 0, err
			}
		}
		mid := len(part) / 2
		left, err := build(part[:mid])
		if err != nil {
			return 0, err
		}
		right, err := build(part[mid:])
		if err != nil {
			return 0, err
		}
		tree.nodes[idx].left, tree.nodes[idx].right = left, right
		return idx, nil
	}
	if len(ids) > 0 {
		if _, err := build(ids); err != nil {
			return heldBoxTree{}, err
		}
	}
	tree.slotBoxes = make([][2]r3.Vec, len(tree.facets))
	for i, id := range tree.facets {
		if err := budget.Step(); err != nil {
			return heldBoxTree{}, err
		}
		tree.slotBoxes[i] = boxes[id]
	}
	return tree, nil
}

// treeCandidates lists the facets whose padded box, at the time buildGrid ran,
// overlaps facet i's current box padded the same way. A move never takes a
// facet's box farther than pad from where it was, so two facets whose current
// boxes overlap each list the other, as the grid's cells do. The facets it
// leaves out have disjoint boxes, which pairOK answers as embedded. The list
// is in tree order and is reused by the next call.
func (e *heldEmbedding) treeCandidates(i int) ([]int, error) {
	tree := e.rtree
	b := e.triBox(i)
	pad := r3.NewVec(e.pad, e.pad, e.pad)
	box := [2]r3.Vec{b[0].Sub(pad), b[1].Add(pad)}
	out := e.cands[:0]
	if len(tree.nodes) == 0 {
		e.cands = out
		return out, nil
	}
	nodes, facets, boxes := tree.nodes, tree.facets, tree.boxes
	stack := append(e.rstack[:0], 0)
	for len(stack) > 0 {
		last := len(stack) - 1
		node := nodes[stack[last]]
		stack = stack[:last]
		if err := e.scanStep(); err != nil {
			e.rstack = stack
			return nil, err
		}
		if !BoxesOverlap(box, node.box) {
			continue
		}
		if node.leafStart < 0 {
			stack = append(stack, node.right, node.left)
			continue
		}
		for _, f := range facets[node.leafStart : node.leafStart+node.leafCount] {
			if BoxesOverlap(box, boxes[f]) {
				out = append(out, f)
			}
		}
	}
	e.rstack = stack
	e.cands = out
	return out, nil
}
