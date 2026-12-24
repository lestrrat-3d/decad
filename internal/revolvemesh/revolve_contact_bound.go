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
// mesh only when cheap bounds cannot show that the whole call fits the ceiling.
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
	if w.bound <= ceiling {
		bound, fits, err := a.workBound(ctx, ceiling-w.bound)
		if err != nil {
			return err
		}
		if fits {
			w.bound += bound
			w.pending = append(w.pending, a)
			return nil
		}
	}
	for _, p := range append(w.pending, a) {
		work, err := p.CheckWork(ctx, w.exact)
		w.exact += work
		if err != nil {
			w.bound, w.pending = w.exact, nil
			return err
		}
	}
	w.bound, w.pending = w.exact, nil
	return nil
}

// workBound returns an upper bound on the work CheckWork counts for a, or false
// when it finds none within limit.
func (a RevolveFacetAudit) workBound(ctx context.Context, limit uint64) (uint64, bool, error) {
	margin := proofbound.ProductUpper(2, a.delta)
	if !(margin >= 0) || proofbound.IsNonFinite(margin) {
		return 0, false, nil
	}
	scan := revolveCandidateBudget{parent: proofbound.NewWorkBudget(ctx), remaining: limit}
	err := boundContactCandidates(&scan, a.boxes, a.tris, len(a.verts), margin)
	if errors.Is(err, proofbound.ErrWallWorkBudget) {
		return 0, false, nil
	}
	return scan.used, err == nil, err
}

// boundContactCandidates charges the budget at least what
// countContactCandidates charges and the pairs it counts. Both take the same
// search.
func boundContactCandidates(budget *revolveCandidateBudget, boxes [][2]r3.Vec, tris [][3]int, verts int, margin float64) error {
	sweep, err := preferContactSweep(budget, boxes, margin)
	if err != nil {
		return err
	}
	bound := boundTreeCandidates
	if sweep {
		bound = boundSweepCandidates
	}
	if err := bound(budget, boxes, margin); err != nil {
		return err
	}
	return chargeIncidentCandidates(budget, tris, verts)
}

// boundSweepCandidates charges each visit of the sweep twice: once for the
// visit, and once for the one pair it can find.
func boundSweepCandidates(budget *revolveCandidateBudget, boxes [][2]r3.Vec, margin float64) error {
	_, _, visits, err := planSweepVisits(budget, boxes, newRevolveBoxGap(margin))
	if err != nil {
		return err
	}
	return budget.stepN(2 * visits)
}

// boundTreeCandidates charges what countTreeCandidates charges, with the box of
// a leaf standing for each box in it. A leaf's box holds its members, so a node
// separated from it is separated from each of them, and a member's walk opens
// no node that the leaf's walk does not. Each visit to a box can find one pair.
func boundTreeCandidates(budget *revolveCandidateBudget, boxes [][2]r3.Vec, margin float64) error {
	if len(boxes) == 0 {
		return nil
	}
	tree, err := newRevolveBoxTree(budget, boxes)
	if err != nil {
		return err
	}
	c := revolveBoxCounter{tree: tree, boxes: boxes, gap: newRevolveBoxGap(margin), budget: budget, leavesOnly: true}
	c.group(0, 0)
	c.flush()
	return c.err
}

// leafBound walks node ni with the box of one leaf, as if each of its size
// members had that box.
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
