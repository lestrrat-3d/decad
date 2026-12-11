package explodeplan

import (
	"cmp"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// BoxIndex is a balanced tree of enclosing boxes. Moves refit the original
// partition, so searches remain conservative even when the partition spreads.
type BoxIndex struct {
	nodes  []boxIndexNode
	leaves []int
}

type boxIndexNode struct {
	box                       Box
	left, right, parent, part int
}

// NewBoxIndex builds an index, or returns nil for boxes the index cannot bound.
func NewBoxIndex(boxes []Box) *BoxIndex {
	if len(boxes) == 0 {
		return nil
	}
	indices := make([]int, len(boxes))
	for i, box := range boxes {
		if !indexable(box) {
			return nil
		}
		indices[i] = i
	}
	tree := &BoxIndex{nodes: make([]boxIndexNode, 0, 2*len(boxes)-1), leaves: make([]int, len(boxes))}
	tree.build(boxes, indices, -1)
	return tree
}

func indexable(b Box) bool {
	return proofbound.FiniteVec(b.Min) && proofbound.FiniteVec(b.Max) &&
		b.Min.X <= b.Max.X && b.Min.Y <= b.Max.Y && b.Min.Z <= b.Max.Z
}

func enclose(a, b Box) Box {
	return Box{
		Min: r3.Vec{X: min(a.Min.X, b.Min.X), Y: min(a.Min.Y, b.Min.Y), Z: min(a.Min.Z, b.Min.Z)},
		Max: r3.Vec{X: max(a.Max.X, b.Max.X), Y: max(a.Max.Y, b.Max.Y), Z: max(a.Max.Z, b.Max.Z)},
	}
}

func (t *BoxIndex) build(boxes []Box, partIDs []int, parent int) int {
	node := len(t.nodes)
	first := partIDs[0]
	if len(partIDs) == 1 {
		t.nodes = append(t.nodes, boxIndexNode{box: boxes[first], parent: parent, part: first})
		t.leaves[first] = node
		return node
	}
	bound := boxes[first]
	for _, part := range partIDs[1:] {
		bound = enclose(bound, boxes[part])
	}
	extent := bound.Max.Sub(bound.Min)
	key := func(b Box) float64 { return b.Min.X }
	if extent.Y > extent.X && extent.Y >= extent.Z {
		key = func(b Box) float64 { return b.Min.Y }
	} else if extent.Z > extent.X {
		key = func(b Box) float64 { return b.Min.Z }
	}
	slices.SortFunc(partIDs, func(a, b int) int { return cmp.Compare(key(boxes[a]), key(boxes[b])) })
	t.nodes = append(t.nodes, boxIndexNode{box: bound, parent: parent, part: -1})
	mid := len(partIDs) / 2
	left := t.build(boxes, partIDs[:mid], node)
	right := t.build(boxes, partIDs[mid:], node)
	t.nodes[node].left, t.nodes[node].right = left, right
	return node
}

// Update replaces a box and refits its ancestors. False leaves the tree as it was.
func (t *BoxIndex) Update(part int, box Box) bool {
	if !indexable(box) {
		return false
	}
	node := t.leaves[part]
	t.nodes[node].box = box
	for n := t.nodes[node].parent; n >= 0; n = t.nodes[n].parent {
		entry := &t.nodes[n]
		entry.box = enclose(t.nodes[entry.left].box, t.nodes[entry.right].box)
	}
	return true
}

// VisitOverlaps visits every part whose box meets query, including touching boxes.
func (t *BoxIndex) VisitOverlaps(query Box, visit func(int)) {
	t.visitOverlaps(0, query, visit)
}

func (t *BoxIndex) visitOverlaps(n int, query Box, visit func(int)) {
	entry := t.nodes[n]
	if !Meet(query, entry.box) {
		return
	}
	if entry.part >= 0 {
		visit(entry.part)
		return
	}
	t.visitOverlaps(entry.left, query, visit)
	t.visitOverlaps(entry.right, query, visit)
}

// Nearest returns the closest eligible part, breaking equal distances by part index.
func (t *BoxIndex) Nearest(query Box, ignore func(int) bool) (int, float64) {
	bestPart, bestDist := -1, math.Inf(1)
	var visit func(int, float64)
	visit = func(n int, lower float64) {
		if lower > bestDist {
			return
		}
		entry := t.nodes[n]
		if entry.part >= 0 {
			if !ignore(entry.part) && (lower < bestDist || lower == bestDist && entry.part < bestPart) {
				bestPart, bestDist = entry.part, lower
			}
			return
		}
		left, right := entry.left, entry.right
		ld, rd := BoxDistance(query, t.nodes[left].box), BoxDistance(query, t.nodes[right].box)
		if rd < ld {
			left, right, ld, rd = right, left, rd, ld
		}
		visit(left, ld)
		visit(right, rd)
	}
	visit(0, BoxDistance(query, t.nodes[0].box))
	return bestPart, bestDist
}
