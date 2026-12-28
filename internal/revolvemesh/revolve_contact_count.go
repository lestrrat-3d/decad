package revolvemesh

import (
	"cmp"
	"errors"
	"math"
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
	pairs, _, err := countPlannedSweep(budget, boxes, gap, order, ends, visits, math.MaxUint64)
	return pairs, err
}

// countPlannedSweep counts the pairs of a planned sweep. It stops, and returns
// false, once the visited boxes that make no pair number spare or more: a visit
// finds at most one pair, so the whole sweep then finds at most visits-spare.
func countPlannedSweep(budget *revolveCandidateBudget, boxes [][2]r3.Vec, gap revolveBoxGap,
	order []int32, ends []int, visits, spare uint64,
) (uint64, bool, error) {
	if visits > budget.remaining {
		return 0, false, budget.stepN(visits)
	}
	// For a box in p's row neither compare on the sweep's axis can pass: its start is within the margin of p's end,
	// and no earlier than p's start. So a fast gap reads the other two axes, held in sweep order.
	var sides []sweepSides
	if gap.fast {
		sides = sideBoxes(boxes, order)
	}
	var pairs, seen uint64
	for p, id := range order {
		if seen-pairs >= spare {
			return pairs, false, nil
		}
		lo, hi := boxes[id][0], boxes[id][1]
		// One visit more than the scanned boxes when a box past the end stops it.
		stop := min(ends[p]+1, len(order))
		seen += uint64(stop - p - 1)
		for q := p + 1; q < stop; {
			next := min(q+proofbound.WorkPollInterval, stop)
			if err := budget.stepN(uint64(next - q)); err != nil {
				return 0, false, err
			}
			end := min(next, ends[p])
			switch {
			case !gap.fast:
				for _, other := range order[q:end] {
					if !gap.separates(lo, hi, &boxes[other]) {
						pairs++
					}
				}
			case q < end:
				a := sides[p]
				for i := range sides[q:end] {
					b := &sides[q+i]
					if !(b.lo1-a.hi1 > gap.next || a.lo1-b.hi1 > gap.next ||
						b.lo2-a.hi2 > gap.next || a.lo2-b.hi2 > gap.next) {
						pairs++
					}
				}
			}
			q = next
		}
	}
	return pairs, true, nil
}

// sweepSides is a box's extent on the two axes the sweep does not sort by.
type sweepSides struct{ lo1, hi1, lo2, hi2 float64 }

// sideBoxes is the sweepSides of the boxes in order, which planSweepVisits sorted on revolveBoxSweepAxis.
func sideBoxes(boxes [][2]r3.Vec, order []int32) []sweepSides {
	axis := revolveBoxSweepAxis(boxes)
	first, second := (axis+1)%3, (axis+2)%3
	sides := make([]sweepSides, len(order))
	for p, id := range order {
		lo, hi := boxes[id][0], boxes[id][1]
		sides[p] = sweepSides{boxCoord(lo, first), boxCoord(hi, first), boxCoord(lo, second), boxCoord(hi, second)}
	}
	return sides
}

// sweepStart is a box's start on the sweep's axis and its index.
type sweepStart struct {
	low float64
	id  int32
}

// planSweepVisits sorts the boxes by their starts on the sweep's axis. It
// returns that order, the first place in it past each box's end, and how many
// visits the sweep makes. It charges nothing.
func planSweepVisits(budget *revolveCandidateBudget, boxes [][2]r3.Vec, gap revolveBoxGap) ([]int32, []int, uint64, error) {
	axis := revolveBoxSweepAxis(boxes)
	// Each key holds its own start, so a comparison reads no second slice. The
	// index settles a tie, which keeps boxes of one start in index order.
	keys := make([]sweepStart, len(boxes))
	for i := range boxes {
		keys[i] = sweepStart{low: boxCoord(boxes[i][0], axis), id: int32(i)}
	}
	slices.SortFunc(keys, func(a, b sweepStart) int {
		if c := cmp.Compare(a.low, b.low); c != 0 {
			return c
		}
		return cmp.Compare(a.id, b.id)
	})
	order := make([]int32, len(boxes))
	starts := make([]float64, len(boxes))
	for p, key := range keys {
		order[p], starts[p] = key.id, key.low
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
	c.group(0, 0, false)
	c.flush()
	return c.pairs, c.err
}

type revolveBoxCounter struct {
	tree    revolveBoxTree
	boxes   [][2]r3.Vec
	gap     revolveBoxGap
	budget  *revolveCandidateBudget
	visits  uint64 // not charged yet
	pairs   uint64
	err     error // the budget's refusal, which stops the walk
	charged uint64
	// bounding makes the walk bound each leaf's work (leafBound) instead of
	// counting it, append the bound to leaves, and leave pairs at zero.
	bounding bool
	// leaves holds the bounds in the order the walk meets the leaves, which
	// both walks share. A counting walk that has them stops once its leaves
	// cost at least spare less than their bounds.
	leaves []uint32
	next   int
	saved  uint64
	spare  uint64
	done   bool
	// low is the walk at a narrower margin that a counting walk makes on the way, nil where none is asked for.
	low *lowCount
}

// lowCount tallies, during a counting walk, the work the same walk does at a margin no wider. The boxes are the same at
// both margins, so what the walk's gap separates the narrower one separates too: the narrower walk opens no node and
// finds no pair that the walk does not.
type lowCount struct {
	gap       revolveBoxGap
	fixed     uint64 // the narrower count's work that no box test changes
	visits    uint64 // the narrower walk's visits so far
	pairs     uint64 // and its pairs, which a count charges only where they fit after the whole walk
	remaining uint64 // the work its walk may still do under the ceiling
	// over is set when the walk's own budget refuses. The walk then goes on at the narrower margin alone, uncharged,
	// until it ends or visits passes remaining.
	over bool
}

// refuses reports whether the narrower count passes the ceiling, once the walk has ended.
func (l *lowCount) refuses() bool {
	return l.visits > l.remaining || l.pairs > l.remaining-l.visits
}

// charged is the work a refused narrower count has charged: its visits, or all the work left where they do not fit.
func (l *lowCount) charged() uint64 {
	return l.fixed + min(l.visits, l.remaining)
}

func (c *revolveBoxCounter) lowCharge(n int) {
	c.low.visits += uint64(n)
	if c.low.over && c.low.visits > c.low.remaining {
		c.done = true
	}
}

func (c *revolveBoxCounter) flush() {
	switch {
	case c.err != nil:
	case c.low != nil && c.low.over:
		c.err = c.budget.parent.Err()
	default:
		c.err = c.budget.stepN(c.visits)
		if c.low != nil && errors.Is(c.err, proofbound.ErrWallWorkBudget) {
			c.err, c.low.over, c.gap, c.leaves = nil, true, c.low.gap, nil
			c.done = c.low.visits > c.low.remaining
		}
	}
	c.visits = 0
}

// charge holds visits up to one poll interval, which bounds the work past a
// ceiling or a cancellation.
func (c *revolveBoxCounter) charge(n int) {
	c.charged += uint64(n)
	if c.bounding {
		return // test charges the budget
	}
	c.visits += uint64(n)
	if c.visits >= proofbound.WorkPollInterval {
		c.flush()
	}
}

// test charges a bounding walk's budget for the box test that follows, and
// reports whether it may be made. A counting walk charges through charge.
func (c *revolveBoxCounter) test() bool {
	if !c.bounding {
		return true
	}
	c.visits++
	if c.visits > c.budget.remaining || c.visits >= proofbound.WorkPollInterval {
		c.flush()
	}
	return c.err == nil
}

// group walks node ni with every box of node qi. low is set while the narrower walk of c.low is still with it.
func (c *revolveBoxCounter) group(qi, ni int, low bool) {
	if c.err != nil || c.done || c.low != nil && c.low.over && !low || !c.test() {
		return
	}
	q, n := &c.tree.nodes[qi], &c.tree.nodes[ni]
	size := q.end - q.start
	apart := c.gap.separates(q.box[0], q.box[1], &n.box)
	if low && (apart || c.low.gap.separates(q.box[0], q.box[1], &n.box)) {
		c.lowCharge(size)
		low = false
	}
	switch {
	case apart:
		c.charge(size)
	case q.left < 0 && c.bounding:
		before := c.charged
		c.leafBound(&q.box, size, ni)
		c.leaves = append(c.leaves, uint32(c.charged-before))
	case q.left < 0:
		var members [revolveBoxLeaf][2]r3.Vec
		ids := c.tree.order[q.start:q.end]
		for k, id := range ids {
			members[k] = c.boxes[id]
		}
		before := c.charged + c.pairs
		lowActive := uint(0)
		if low {
			lowActive = 1<<size - 1
		}
		c.leaf(q.box, ids, members[:size], 1<<size-1, lowActive, ni)
		if c.leaves != nil {
			c.saved += uint64(c.leaves[c.next]) - (c.charged + c.pairs - before)
			c.next++
			c.done = c.saved >= c.spare
		}
	case boxHolds(&n.box, q.box) && n.left >= 0:
		c.charge(size)
		if low {
			c.lowCharge(size)
		}
		c.group(qi, n.left, low)
		c.group(qi, n.right, low)
	default:
		c.group(q.left, ni, low)
		c.group(q.right, ni, low)
	}
}

// leaf walks node ni with the boxes of one leaf that active names. box holds
// them all. lowActive names those of active that the narrower walk of c.low still has.
func (c *revolveBoxCounter) leaf(box [2]r3.Vec, ids []int32, members [][2]r3.Vec, active, lowActive uint, ni int) {
	if c.err != nil || c.low != nil && c.low.over && (c.done || lowActive == 0) {
		return
	}
	n := &c.tree.nodes[ni]
	c.charge(bits.OnesCount(active))
	if lowActive != 0 {
		c.lowCharge(bits.OnesCount(lowActive))
	}
	if c.gap.separates(box[0], box[1], &n.box) {
		return
	}
	if lowActive != 0 && c.low.gap.separates(box[0], box[1], &n.box) {
		lowActive = 0
	}
	other := n.box
	if !boxHolds(&other, box) {
		for k := range members {
			if active&(1<<k) != 0 && c.gap.separates(members[k][0], members[k][1], &other) {
				active &^= 1 << k
			}
		}
		lowActive &= active
		for k := range members {
			if lowActive&(1<<k) != 0 && c.low.gap.separates(members[k][0], members[k][1], &other) {
				lowActive &^= 1 << k
			}
		}
		if active == 0 {
			return
		}
	}
	if n.left >= 0 {
		left, right := n.left, n.right
		c.leaf(box, ids, members, active, lowActive, left)
		c.leaf(box, ids, members, active, lowActive, right)
		return
	}
	found := c.tree.order[n.start:n.end]
	c.charge(bits.OnesCount(active) * len(found))
	if lowActive != 0 {
		c.lowCharge(bits.OnesCount(lowActive) * len(found))
	}
	for _, j := range found {
		b := c.boxes[j]
		for k, i := range ids {
			if active&(1<<k) != 0 && j > i && !c.gap.separates(members[k][0], members[k][1], &b) {
				c.pairs++
				if lowActive&(1<<k) != 0 && !c.low.gap.separates(members[k][0], members[k][1], &b) {
					c.low.pairs++
				}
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
