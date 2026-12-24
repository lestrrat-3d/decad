package revolvemesh

import (
	"cmp"
	"slices"

	"github.com/lestrrat-3d/r3"
)

// countContactCandidates returns how many pairs adaptiveContactCandidates
// lists for the same input, and charges the budget the same work. It keeps no
// pair.
//
// It needs no separate test for the pairs that share a vertex. Each box holds
// its own facet's vertices, so the boxes of such a pair meet, and the box test
// keeps every pair whose boxes meet because the margin is not negative.
func countContactCandidates(budget *revolveCandidateBudget, boxes [][2]r3.Vec, tris [][3]int, verts int, margin float64) (uint64, error) {
	sweep, err := preferContactSweep(budget, boxes, margin)
	if err != nil {
		return 0, err
	}
	count := countTreeCandidates
	if sweep {
		count = countSweepCandidates
	}
	pairs, err := count(budget, boxes, margin)
	if err != nil {
		return 0, err
	}
	return pairs, chargeIncidentCandidates(budget, tris, verts)
}

// countSweepCandidates counts what sweepContactCandidates lists. The visits of
// one box are charged together, so a refused scan runs at most one box past
// the ceiling and still charges exactly the ceiling.
func countSweepCandidates(budget *revolveCandidateBudget, boxes [][2]r3.Vec, margin float64) (uint64, error) {
	axis := revolveBoxSweepAxis(boxes)
	gap := newRevolveBoxGap(margin)
	sorted := slices.Clone(boxes)
	slices.SortStableFunc(sorted, func(a, b [2]r3.Vec) int {
		return cmp.Compare(boxCoord(a[0], axis), boxCoord(b[0], axis))
	})
	var pairs uint64
	for p := range sorted {
		lo, hi := sorted[p][0], sorted[p][1]
		end := boxCoord(hi, axis)
		visits := uint64(0)
		for q := p + 1; q < len(sorted); q++ {
			visits++
			if gap.exceeds(boxCoord(sorted[q][0], axis) - end) {
				break
			}
			if !gap.separates(lo, hi, &sorted[q]) {
				pairs++
			}
		}
		if err := budget.stepN(visits); err != nil {
			return 0, err
		}
	}
	return pairs, nil
}

// countTreeCandidates counts what revolveContactCandidates lists. It charges
// the visits of one box together, as countSweepCandidates does.
func countTreeCandidates(budget *revolveCandidateBudget, boxes [][2]r3.Vec, margin float64) (uint64, error) {
	if len(boxes) == 0 {
		return 0, nil
	}
	tree, err := newRevolveBoxTree(budget, boxes)
	if err != nil {
		return 0, err
	}
	gap := newRevolveBoxGap(margin)
	nodes, order := tree.nodes, tree.order
	var pairs uint64
	// The same bound on pending siblings as in revolveContactCandidates.
	var pending [64]int
	for i := range boxes {
		lo, hi := boxes[i][0], boxes[i][1]
		visits := uint64(0)
		pending[0] = 0
		for top := 1; top > 0; {
			top--
			n := &nodes[pending[top]]
			visits++
			if gap.separates(lo, hi, &n.box) {
				continue
			}
			if n.left >= 0 {
				pending[top], pending[top+1] = n.left, n.right
				top += 2
				continue
			}
			leaf := order[n.start:n.end]
			visits += uint64(len(leaf))
			for _, j := range leaf {
				if int(j) > i && !gap.separates(lo, hi, &boxes[j]) {
					pairs++
				}
			}
		}
		if err := budget.stepN(visits); err != nil {
			return 0, err
		}
	}
	return pairs, nil
}

// chargeIncidentCandidates charges the visits of addIncidentCandidates: each
// corner of each facet visits every facet corner at the same vertex.
func chargeIncidentCandidates(budget *revolveCandidateBudget, tris [][3]int, verts int) error {
	corners := make([]uint64, verts)
	for _, tri := range tris {
		for _, v := range tri {
			corners[v]++
		}
	}
	var visits uint64
	for _, n := range corners {
		visits += n * n
	}
	return budget.stepN(visits)
}
