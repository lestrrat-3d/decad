package revolvemesh

import (
	"cmp"
	"math/bits"
	"slices"
	"sort"

	"github.com/lestrrat-3d/decad/internal/proofbound"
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

// countSweepCandidates counts what sweepContactCandidates lists. A box visits
// each later box in the sorted order up to the first one past its end, so the
// sorted starts alone give the visits, and a scan past the ceiling is refused
// before any pair test. Otherwise the visits are charged just before they run,
// at most one poll interval at a time, so a cancellation stops the scan inside
// a long row.
func countSweepCandidates(budget *revolveCandidateBudget, boxes [][2]r3.Vec, margin float64) (uint64, error) {
	gap := newRevolveBoxGap(margin)
	order, ends, visits, err := planSweepVisits(budget, boxes, gap)
	if err != nil {
		return 0, err
	}
	if visits > budget.remaining {
		return 0, budget.stepN(visits)
	}
	var pairs uint64
	for p, id := range order {
		lo, hi := boxes[id][0], boxes[id][1]
		// One visit more than the scanned boxes when a box past the end stops it.
		stop := min(ends[p]+1, len(order))
		for q := p + 1; q < stop; {
			next := min(q+proofbound.WorkPollInterval, stop)
			if err := budget.stepN(uint64(next - q)); err != nil {
				return 0, err
			}
			for _, other := range order[q:min(next, ends[p])] {
				if !gap.separates(lo, hi, &boxes[other]) {
					pairs++
				}
			}
			q = next
		}
	}
	return pairs, nil
}

// planSweepVisits sorts the boxes by their starts on the sweep's axis. It
// returns that order, the first place in it past each box's end, and how many
// visits the sweep makes. It charges nothing.
func planSweepVisits(budget *revolveCandidateBudget, boxes [][2]r3.Vec, gap revolveBoxGap) ([]int32, []int, uint64, error) {
	axis := revolveBoxSweepAxis(boxes)
	order := make([]int32, len(boxes))
	for i := range order {
		order[i] = int32(i)
	}
	low := make([]float64, len(boxes))
	for i := range boxes {
		low[i] = boxCoord(boxes[i][0], axis)
	}
	slices.SortStableFunc(order, func(a, b int32) int { return cmp.Compare(low[a], low[b]) })
	starts := make([]float64, len(boxes))
	for p, id := range order {
		starts[p] = low[id]
	}
	ends := make([]int, len(boxes))
	var visits uint64
	for p, id := range order {
		if p%proofbound.WorkPollInterval == 0 {
			if err := budget.parent.Err(); err != nil {
				return nil, nil, 0, err
			}
		}
		end := boxCoord(boxes[id][1], axis)
		later := starts[p+1:]
		// The starts ascend, so once one lies past the end every later one does.
		n := sort.Search(len(later), func(q int) bool { return gap.exceeds(later[q] - end) })
		ends[p] = p + 1 + n
		visits += uint64(n)
		if n < len(later) {
			visits++ // the scan reads the box that stops it
		}
	}
	return order, ends, visits, nil
}

// countTreeCandidates counts what revolveContactCandidates lists.
func countTreeCandidates(budget *revolveCandidateBudget, boxes [][2]r3.Vec, margin float64) (uint64, error) {
	if len(boxes) == 0 {
		return 0, nil
	}
	tree, err := newRevolveBoxTree(budget, boxes)
	if err != nil {
		return 0, err
	}
	return tree.count(budget, boxes, newRevolveBoxGap(margin))
}

// count walks the tree against itself. It returns how many pairs of boxes the
// gap does not separate, and charges the visits revolveContactCandidates makes
// when it walks the tree once per box: one for each node the walk of a box
// reaches, and one for each box of a leaf it opens.
//
// A walk for each box repeats the same answers for boxes that lie together, so
// the boxes of one node walk as a group. Separation from the group's box
// separates each of its members, and a node whose box holds the group's box is
// separated from none, because the margin is not negative. Either answer
// charges every member at once. Only then does the group split.
func (t revolveBoxTree) count(budget *revolveCandidateBudget, boxes [][2]r3.Vec, gap revolveBoxGap) (uint64, error) {
	if len(boxes) == 0 {
		return 0, nil
	}
	c := revolveBoxCounter{tree: t, boxes: boxes, gap: gap, budget: budget}
	c.group(0, 0)
	c.flush()
	return c.pairs, c.err
}

type revolveBoxCounter struct {
	tree   revolveBoxTree
	boxes  [][2]r3.Vec
	gap    revolveBoxGap
	budget *revolveCandidateBudget
	visits uint64 // not charged yet
	pairs  uint64
	err    error // the budget's refusal, which stops the walk
	// leavesOnly bounds the work of each leaf (leafBound) instead of counting
	// it, and leaves pairs at zero.
	leavesOnly bool
}

func (c *revolveBoxCounter) flush() {
	if c.err == nil {
		c.err = c.budget.stepN(c.visits)
	}
	c.visits = 0
}

// charge holds visits up to one poll interval, which bounds the work past a
// ceiling or a cancellation.
func (c *revolveBoxCounter) charge(n int) {
	c.visits += uint64(n)
	if c.visits >= proofbound.WorkPollInterval {
		c.flush()
	}
}

// group walks node ni with every box of node qi.
func (c *revolveBoxCounter) group(qi, ni int) {
	if c.err != nil {
		return
	}
	q, n := &c.tree.nodes[qi], &c.tree.nodes[ni]
	size := q.end - q.start
	switch {
	case c.gap.separates(q.box[0], q.box[1], &n.box):
		c.charge(size)
	case q.left < 0 && c.leavesOnly:
		c.leafBound(&q.box, size, ni)
	case q.left < 0:
		var members [revolveBoxLeaf][2]r3.Vec
		ids := c.tree.order[q.start:q.end]
		for k, id := range ids {
			members[k] = c.boxes[id]
		}
		c.leaf(q.box, ids, members[:size], 1<<size-1, ni)
	case boxHolds(&n.box, q.box) && n.left >= 0:
		c.charge(size)
		c.group(qi, n.left)
		c.group(qi, n.right)
	default:
		c.group(q.left, ni)
		c.group(q.right, ni)
	}
}

// leaf walks node ni with the boxes of one leaf that active names. box holds
// them all.
func (c *revolveBoxCounter) leaf(box [2]r3.Vec, ids []int32, members [][2]r3.Vec, active uint, ni int) {
	if c.err != nil {
		return
	}
	n := &c.tree.nodes[ni]
	c.charge(bits.OnesCount(active))
	if c.gap.separates(box[0], box[1], &n.box) {
		return
	}
	other := n.box
	if !boxHolds(&other, box) {
		for k := range members {
			if active&(1<<k) != 0 && c.gap.separates(members[k][0], members[k][1], &other) {
				active &^= 1 << k
			}
		}
		if active == 0 {
			return
		}
	}
	if n.left >= 0 {
		left, right := n.left, n.right
		c.leaf(box, ids, members, active, left)
		c.leaf(box, ids, members, active, right)
		return
	}
	found := c.tree.order[n.start:n.end]
	c.charge(bits.OnesCount(active) * len(found))
	for _, j := range found {
		b := c.boxes[j]
		for k, i := range ids {
			if active&(1<<k) != 0 && j > i && !c.gap.separates(members[k][0], members[k][1], &b) {
				c.pairs++
			}
		}
	}
}

// boxHolds reports whether outer holds inner.
func boxHolds(outer *[2]r3.Vec, inner [2]r3.Vec) bool {
	return outer[0].X <= inner[0].X && outer[0].Y <= inner[0].Y && outer[0].Z <= inner[0].Z &&
		outer[1].X >= inner[1].X && outer[1].Y >= inner[1].Y && outer[1].Z >= inner[1].Z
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
