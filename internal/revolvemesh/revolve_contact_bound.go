package revolvemesh

import (
	"context"
	"errors"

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
	// spent is the work of finding bounds, across the call. maxPairBoundWork
	// limits it.
	spent uint64
}

// maxPairBoundWork is the most work one call spends on bounds. A mesh that
// needs more is counted as CheckWork counts it.
const maxPairBoundWork = proofbound.MaxFacetPairTestsPerCall

// maxPairBoundWalk is the most box tests the bound of one tree makes, and the
// most leaf shares it keeps.
const maxPairBoundWalk = maxPairBoundWork / 4

// maxPairBound is the walk's charge past which boundTree gives up. A bound over
// the ceiling leaves no mesh uncounted, and one this far over it seldom ends a
// count early, so the rest of the walk is not worth its box tests.
const maxPairBound = 2 * proofbound.MaxFacetPairTestsPerCall

// Check charges the work an audit of a would do, and returns CheckWork's
// refusal when the call's work passes the ceiling.
func (w *PairWork) Check(ctx context.Context, a RevolveFacetAudit) error {
	_, err := w.check(ctx, a, -1)
	return err
}

// CheckRoom is Check of a, whose displacement is a room wider than the mesh's own displacement coord. Where it
// refuses, bothRefused reports that Check of the same mesh at coord, from the work w held before this call, refuses with
// the same error: the walk that counts a's work counts that one too. w then holds the counted work that Check at coord
// would leave, so a later mesh of the call is judged as after it. spent stays that of a's own bound, which changes how
// a later mesh is counted and not whether it is admitted. False says nothing about coord.
func (w *PairWork) CheckRoom(ctx context.Context, a RevolveFacetAudit, coord float64) (bothRefused bool, err error) {
	return w.check(ctx, a, proofbound.ProductUpper(2, coord))
}

// check is Check. narrow is CheckRoom's margin at coord, or negative where there is none to read.
func (w *PairWork) check(ctx context.Context, a RevolveFacetAudit, narrow float64) (bool, error) {
	const ceiling = proofbound.MaxFacetPairTestsPerCall
	margin := proofbound.ProductUpper(2, a.delta)
	if w.exact > ceiling || !(margin >= 0) || proofbound.IsNonFinite(margin) {
		_, err := a.CheckWork(ctx, w.exact)
		return false, err
	}
	// The bound below reads the other searches' walk, so an unordered mesh is counted.
	if a.unordered {
		return false, w.count(ctx, a)
	}
	budget := &revolveCandidateBudget{parent: proofbound.NewWorkBudget(ctx), remaining: maxPairBoundWork - w.spent}
	s, bounded, err := newPairSearch(budget, a, margin)
	w.spent += budget.used
	if err != nil {
		return false, err
	}
	if bounded && w.putOff(a, s.bound) {
		return false, nil
	}
	// A search whose bound ran out of budget still counts a, on the tree it has built, and reads the narrower count on
	// the way. One that has no tree yet starts over.
	if s == nil {
		return false, w.count(ctx, a)
	}
	if err := w.settle(ctx); err != nil {
		return false, err
	}
	if bounded && w.putOff(a, s.bound) {
		return false, nil
	}
	var low *lowCount // nil where the narrower count is not read on the way
	found, ok, err := s.lowCount(ctx, a, narrow, ceiling-w.exact)
	if err != nil {
		return false, err
	}
	if ok {
		low = &found
	}
	work, counted, err := s.count(ctx, ceiling-w.exact, low)
	if err == nil && !counted && w.putOff(a, work) {
		return false, nil
	}
	bothRefused := err != nil && ctx.Err() == nil && low != nil && low.over && low.refuses()
	if bothRefused {
		work = low.charged()
	}
	w.exact += work
	w.bound = w.exact
	return bothRefused, err
}

// settle counts the pending meshes.
func (w *PairWork) settle(ctx context.Context) error {
	for _, p := range w.pending {
		work, err := p.CheckWork(ctx, w.exact)
		w.exact += work
		if err != nil {
			return err
		}
	}
	w.bound, w.pending = w.exact, nil
	return nil
}

// count counts the pending meshes and then a.
func (w *PairWork) count(ctx context.Context, a RevolveFacetAudit) error {
	if err := w.settle(ctx); err != nil {
		return err
	}
	work, err := a.CheckWork(ctx, w.exact)
	w.exact += work
	w.bound = w.exact
	return err
}

// lowCount sets up the narrower walk that count makes on the way at margin narrow, under the same remaining work. It
// returns false where there is no such margin, or where the count at it would not walk the same tree.
func (s *pairSearch) lowCount(ctx context.Context, a RevolveFacetAudit, narrow float64, remaining uint64) (lowCount, bool, error) {
	// A work budget that ctx carries pays for the setup below and for each count, so it keeps the two counts apart.
	if proofbound.CarriedWork(ctx) != nil || s.sweep || !(narrow >= 0 && narrow <= s.gap.margin) {
		return lowCount{}, false, nil
	}
	budget := revolveCandidateBudget{parent: proofbound.NewWorkBudget(ctx), remaining: remaining}
	sweep, err := preferContactSweep(&budget, a.boxes, narrow)
	if errors.Is(err, proofbound.ErrWallWorkBudget) {
		return lowCount{}, false, nil
	}
	if err != nil || sweep {
		return lowCount{}, false, err
	}
	// The count at narrow differs in the work of choosing its search. The rest of the fixed work reads no margin.
	fixed := s.fixed - s.chose + budget.used
	if fixed > remaining {
		return lowCount{}, false, nil
	}
	return lowCount{gap: newRevolveBoxGap(narrow), fixed: fixed, remaining: remaining - fixed}, true, nil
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
	ready  bool // the search can count; only its bound may be missing
	leaves []uint32
	chose  uint64 // the part of fixed that chose between the sweep and the tree
}

// newPairSearch sets the search up and bounds its work. A sweep's visit finds
// at most one pair, so its visits count twice. A tree is walked with the box of
// each leaf standing for the boxes in it (leafBound). It returns false when the
// budget runs out first, which says nothing about the mesh. The search it then
// returns is nil, or one that can still count the mesh (ready).
func newPairSearch(budget *revolveCandidateBudget, a RevolveFacetAudit, margin float64) (*pairSearch, bool, error) {
	s := &pairSearch{}
	err := s.prepare(budget, a, margin)
	if errors.Is(err, proofbound.ErrWallWorkBudget) {
		if !s.ready {
			return nil, false, nil
		}
		s.leaves = nil // the walk that stopped holds only some of them
		return s, false, nil
	}
	return s, err == nil, err
}

func (s *pairSearch) prepare(budget *revolveCandidateBudget, a RevolveFacetAudit, margin float64) error {
	*s = pairSearch{boxes: a.boxes, gap: newRevolveBoxGap(margin)}
	var err error
	before := budget.used
	if s.sweep, err = preferContactSweep(budget, a.boxes, margin); err != nil {
		return err
	}
	s.chose = budget.used - before
	if s.sweep {
		s.order, s.ends, s.visits, err = planSweepVisits(budget, a.boxes, s.gap)
	} else {
		err = s.setTree(budget)
	}
	if err != nil {
		return err
	}
	if err := chargeIncidentCandidates(budget, a.tris, len(a.verts)); err != nil {
		return err
	}
	s.fixed = budget.used
	s.bound = s.fixed + 2*s.visits
	s.ready = true
	if !s.sweep {
		return s.boundTree(budget)
	}
	return nil
}

func (s *pairSearch) setTree(budget *revolveCandidateBudget) error {
	if len(s.boxes) == 0 {
		return nil
	}
	var err error
	s.tree, err = newRevolveBoxTree(budget, s.boxes)
	return err
}

// boundTree adds the bound of the walk to the bound, and keeps each leaf's
// share. It charges one step for each box test, and makes maxPairBoundWalk at
// most. It gives up, as on a spent budget, once the walk charges more than
// maxPairBound.
func (s *pairSearch) boundTree(budget *revolveCandidateBudget) error {
	if len(s.boxes) == 0 {
		return nil
	}
	walk := revolveCandidateBudget{parent: budget.parent, remaining: min(budget.remaining, maxPairBoundWalk)}
	c := revolveBoxCounter{tree: s.tree, boxes: s.boxes, gap: s.gap, budget: &walk, bounding: true}
	c.group(0, 0, false)
	c.flush()
	budget.remaining -= walk.used
	budget.used += walk.used
	s.bound += c.charged
	s.leaves = c.leaves
	return c.err
}

// count returns the work CheckWork counts, and its refusal when that passes
// remaining. Where low is not nil, a tree's walk also tallies the work at low's
// narrower margin, and low.over reports that both pass remaining. Once the work left cannot pass it, count stops and returns false
// with an upper bound that fits. The bound must not fit remaining.
func (s *pairSearch) count(ctx context.Context, remaining uint64, low *lowCount) (uint64, bool, error) {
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
		c := revolveBoxCounter{tree: s.tree, boxes: s.boxes, gap: s.gap, budget: &budget, leaves: s.leaves, spare: spare, low: low}
		c.group(0, 0, low != nil)
		c.flush()
		pairs, counted, err = c.pairs, !c.done, c.err
		if low != nil && err == nil && (low.over || counted && pairs > budget.remaining) {
			// The walk's work passes remaining, whether its visits or its pairs do.
			low.over, counted = true, true
			err = proofbound.ErrWallWorkBudget
		}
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
	if c.err != nil || !c.test() {
		return
	}
	n := &c.tree.nodes[ni]
	c.charge(size)
	if c.charged > maxPairBound {
		c.err = proofbound.ErrWallWorkBudget
		return
	}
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
