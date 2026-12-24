package revolvemesh

import (
	"context"
	"errors"
	"math"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// PairWork holds a call's cumulative facet-pair work against
// proofbound.MaxFacetPairTestsPerCall. Its zero value has charged nothing. It
// refuses exactly where adding up CheckWork's counts refuses, but it counts a
// mesh only as far as it takes to show that the whole call fits the ceiling.
type PairWork struct {
	// exact is the counted work of the meshes no longer in pending.
	exact uint64
	// bound is at least exact plus the work of every pending mesh.
	bound   uint64
	pending []RevolveFacetAudit
}

// Check charges the work an audit of a would do, and returns CheckWork's
// refusal when the call's work passes the ceiling.
func (w *PairWork) Check(ctx context.Context, a RevolveFacetAudit) error {
	const ceiling = proofbound.MaxFacetPairTestsPerCall
	margin := proofbound.ProductUpper(2, a.delta)
	if w.exact > ceiling || !(margin >= 0) || proofbound.IsNonFinite(margin) {
		_, err := a.CheckWork(ctx, w.exact)
		return err
	}
	s, err := newPairSearch(ctx, a, margin)
	if err != nil {
		return err
	}
	if w.putOff(a, s.bound) {
		return nil
	}
	for _, p := range w.pending {
		work, err := p.CheckWork(ctx, w.exact)
		w.exact += work
		if err != nil {
			return err
		}
	}
	w.bound, w.pending = w.exact, nil
	if w.putOff(a, s.bound) {
		return nil
	}
	work, counted, err := s.count(ctx, ceiling-w.exact)
	if err == nil && !counted && w.putOff(a, work) {
		return nil
	}
	w.exact += work
	w.bound = w.exact
	return err
}

// putOff leaves a uncounted when bound, which its work cannot pass, fits what
// the ceiling still allows. It reports whether it did.
func (w *PairWork) putOff(a RevolveFacetAudit, bound uint64) bool {
	if w.bound > proofbound.MaxFacetPairTestsPerCall || bound > proofbound.MaxFacetPairTestsPerCall-w.bound {
		return false
	}
	w.bound += bound
	w.pending = append(w.pending, a)
	return true
}

// pairSearch is the search countContactCandidates makes for one mesh, set up
// once for a bound on its work and, where that is too loose, for the count.
type pairSearch struct {
	boxes  [][2]r3.Vec
	gap    revolveBoxGap
	sweep  bool
	fixed  uint64 // the work that depends on no box test
	bound  uint64 // at least all the work, the reserved pairs included
	order  []int32
	ends   []int
	visits uint64
	tree   revolveBoxTree
	leaves []uint32
}

// newPairSearch sets the search up and bounds its work. A sweep's visit finds
// at most one pair, so its visits count twice. A tree is walked with the box of
// each leaf standing for the boxes in it (leafBound).
func newPairSearch(ctx context.Context, a RevolveFacetAudit, margin float64) (*pairSearch, error) {
	budget := &revolveCandidateBudget{parent: proofbound.NewWorkBudget(ctx), remaining: math.MaxUint64}
	s := &pairSearch{boxes: a.boxes, gap: newRevolveBoxGap(margin)}
	var err error
	if s.sweep, err = preferContactSweep(budget, a.boxes, margin); err != nil {
		return nil, err
	}
	if s.sweep {
		s.order, s.ends, s.visits, err = planSweepVisits(budget, a.boxes, s.gap)
	} else {
		err = s.setTree(budget)
	}
	if err != nil {
		return nil, err
	}
	if err := chargeIncidentCandidates(budget, a.tris, len(a.verts)); err != nil {
		return nil, err
	}
	s.fixed = budget.used
	s.bound = s.fixed + 2*s.visits
	if !s.sweep {
		err = s.boundTree(budget)
	}
	return s, err
}

func (s *pairSearch) setTree(budget *revolveCandidateBudget) error {
	if len(s.boxes) == 0 {
		return nil
	}
	var err error
	s.tree, err = newRevolveBoxTree(budget, s.boxes)
	return err
}

// boundTree sets the bound to all that budget has charged and the bound of the
// walk, and keeps each leaf's share.
func (s *pairSearch) boundTree(budget *revolveCandidateBudget) error {
	if len(s.boxes) == 0 {
		return nil
	}
	c := revolveBoxCounter{tree: s.tree, boxes: s.boxes, gap: s.gap, budget: budget, bounding: true}
	c.group(0, 0)
	c.flush()
	s.bound, s.leaves = budget.used, c.leaves
	return c.err
}

// count returns the work CheckWork counts, and its refusal when that passes
// remaining. Once the work left cannot pass it, count stops and returns false
// with an upper bound that fits. The bound must not fit remaining.
func (s *pairSearch) count(ctx context.Context, remaining uint64) (uint64, bool, error) {
	budget := revolveCandidateBudget{parent: proofbound.NewWorkBudget(ctx), remaining: remaining}
	spare := s.bound - remaining
	var pairs uint64
	counted := true
	err := budget.stepN(s.fixed)
	switch {
	case err != nil || len(s.boxes) == 0:
	case s.sweep:
		pairs, counted, err = countPlannedSweep(&budget, s.boxes, s.gap, s.order, s.ends, s.visits, spare)
	default:
		c := revolveBoxCounter{tree: s.tree, boxes: s.boxes, gap: s.gap, budget: &budget, leaves: s.leaves, spare: spare}
		c.group(0, 0)
		c.flush()
		pairs, counted, err = c.pairs, !c.done, c.err
	}
	if errors.Is(err, proofbound.ErrWallWorkBudget) {
		return budget.used, true, revolveFacetPairWorkLimit()
	}
	if err != nil {
		return budget.used, true, err
	}
	if !counted {
		return remaining, false, nil
	}
	if pairs > budget.remaining {
		return budget.used, true, revolveFacetPairWorkLimit()
	}
	return budget.used + pairs, true, nil
}

// leafBound walks node ni with the box of one leaf, as if each of its size
// members had that box. The box holds its members, so a node separated from it
// is separated from each of them, and a member's own walk opens no node that
// this one does not. Each visit to a box can find one pair.
func (c *revolveBoxCounter) leafBound(box *[2]r3.Vec, size, ni int) {
	if c.err != nil {
		return
	}
	n := &c.tree.nodes[ni]
	c.charge(size)
	if c.gap.separates(box[0], box[1], &n.box) {
		return
	}
	if n.left < 0 {
		c.charge(2 * size * (n.end - n.start))
		return
	}
	c.leafBound(box, size, n.left)
	c.leafBound(box, size, n.right)
}
