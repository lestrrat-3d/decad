package revolvemesh

import (
	"errors"
	"slices"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// The unordered pair search lists the same candidate pairs as the searches that query the tree once per box, or sweep one
// axis, but walks the tree against itself and visits each pair of nodes once. It charges about half the work on a long
// curved band, so it reads meshes the other two refuse at the work ceiling. PairWork and Audit take it only for a mesh
// marked Unordered.

// Unordered returns a with its candidate pairs found by the unordered pair search.
func (a RevolveFacetAudit) Unordered() RevolveFacetAudit {
	a.unordered = true
	return a
}

// IsPairWorkLimit reports whether err is a refusal at the facet-pair work ceiling.
func IsPairWorkLimit(err error) bool {
	limit, ok := errors.AsType[*proofbound.WorkLimitError](err)
	return ok && limit.Resource == "facet_pairs"
}

// walkPairs calls emit once for each pair of boxes the gap does not separate, the lower index first. It charges one step
// for each pair of nodes, one for each box of a leaf it tries against the other leaf's box, and one for each box test
// that follows.
func (t revolveBoxTree) walkPairs(budget *revolveCandidateBudget, boxes [][2]r3.Vec, gap revolveBoxGap,
	emit func(i, j int32)) error {
	// A step splits one node of a pair, so the stack holds at most two pairs more for each level of either node.
	stack := make([][2]int, 1, 128)
	for len(stack) > 0 {
		pair := stack[len(stack)-1]
		stack = stack[:len(stack)-1]
		a, b := &t.nodes[pair[0]], &t.nodes[pair[1]]
		if err := budget.stepN(1); err != nil {
			return err
		}
		self := pair[0] == pair[1]
		if !self && gap.separates(a.box[0], a.box[1], &b.box) {
			continue
		}
		switch {
		case self && a.left >= 0:
			stack = append(stack, [2]int{a.left, a.left}, [2]int{a.left, a.right}, [2]int{a.right, a.right})
		case !self && a.left >= 0 && (b.left < 0 || a.end-a.start >= b.end-b.start):
			stack = append(stack, [2]int{a.left, pair[1]}, [2]int{a.right, pair[1]})
		case !self && b.left >= 0:
			stack = append(stack, [2]int{pair[0], b.left}, [2]int{pair[0], b.right})
		default:
			tests := uint64(0)
			for s := a.start; s < a.end; s++ {
				i := t.order[s]
				lo, hi := boxes[i][0], boxes[i][1]
				first := b.start
				if self {
					first = s + 1
				}
				tests++
				if gap.separates(lo, hi, &b.box) {
					continue
				}
				for q := first; q < b.end; q++ {
					tests++
					if j := t.order[q]; !gap.separates(lo, hi, &boxes[j]) {
						emit(min(i, j), max(i, j))
					}
				}
			}
			if err := budget.stepN(tests); err != nil {
				return err
			}
		}
	}
	return nil
}

// unorderedContactCandidates lists what revolveContactCandidates lists, by the unordered pair search.
func unorderedContactCandidates(budget *revolveCandidateBudget, boxes [][2]r3.Vec, tris [][3]int, margin float64) ([][]int32, error) {
	if len(boxes) == 0 {
		return make([][]int32, 0), nil
	}
	tree, err := newRevolveBoxTree(budget, boxes)
	if err != nil {
		return nil, err
	}
	rows := make([][]int32, len(boxes))
	err = tree.walkPairs(budget, boxes, newRevolveBoxGap(margin), func(i, j int32) { rows[i] = append(rows[i], j) })
	if err != nil {
		return nil, err
	}
	if err := addIncidentCandidates(budget, rows, tris); err != nil {
		return nil, err
	}
	for i, row := range rows {
		slices.Sort(row)
		rows[i] = slices.Compact(row)
	}
	return rows, nil
}

// countUnorderedCandidates counts what unorderedContactCandidates lists, and charges the same work.
func countUnorderedCandidates(budget *revolveCandidateBudget, boxes [][2]r3.Vec, tris [][3]int, verts int,
	margin float64) (uint64, error) {
	if len(boxes) == 0 {
		return 0, nil
	}
	tree, err := newRevolveBoxTree(budget, boxes)
	if err != nil {
		return 0, err
	}
	var pairs uint64
	if err := tree.walkPairs(budget, boxes, newRevolveBoxGap(margin), func(int32, int32) { pairs++ }); err != nil {
		return 0, err
	}
	return pairs, chargeIncidentCandidates(budget, tris, verts)
}
