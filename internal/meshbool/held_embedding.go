package meshbool

import (
	"context"
	"encoding/binary"
	"fmt"
	"math"
	"math/big"
	"runtime"
	"slices"
	"sync"
	"sync/atomic"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/orderedwork"
	"github.com/lestrrat-3d/decad/internal/polynomial"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// This file keeps a held faceted mesh embedded through its float rounding
// (agent-docs/evaluator-design.md §9, "The final rounding to float64 keeps the mesh
// embedded"). The exact mesh a boolean stitches, or the exact affine image a
// placement moves, is embedded. Rounding each exact vertex to binary64 moves it
// by up to an ulp, and where a vertex sits closer than that to an edge or facet
// it does not touch, the rounded mesh can fold through itself. Only a facet
// with a vertex that moved can meet anything differently from the exact mesh,
// so only those facets are checked, against every held facet near them, with
// the exact predicates over the held binary64 values. A vertex on a failing
// pair may move to another float of its exact point's float box; a mesh still
// failing afterwards is refused.

// HeldRounding is one held mesh under the embedding check: the rounded float
// vertices it holds, its facets, and per held vertex the exact point it stands
// for. Moved marks a held vertex that differs from what it stands for — rounded
// off its exact point, or welded from several exact points — and Movable marks
// one the search may place at another corner of its exact point's float box.
// A Movable vertex must stand for exactly one exact point, Exact[v], and be
// Moved.
type HeldRounding struct {
	Verts   []r3.Vec
	Tris    [][3]int
	Exact   []proof.Xpt
	Moved   []bool
	Movable []bool
	// Welded optionally lists, per held vertex, the exact points a welded
	// vertex stands for: two or more, Exact[v] among them, with the vertex
	// Moved and not Movable. Every other entry is nil. Once the float-box
	// search leaves a fold, such a vertex may take any float that lies in the
	// float box of one of its exact points (weldedFloatCorners), so each stays
	// within two ulps per coordinate. The caller measures every exact point's
	// gap again after a move. It never takes a reach move: no single exact
	// point measures its displacement.
	Welded [][]proof.Xpt
	// Reach is how far a Movable vertex may sit from its exact point once the
	// float-box corners have failed to clear it, in millimetres. Zero keeps
	// the search to the float box.
	Reach float64
	// ScanAxes optionally selects linear projections for the first read-only
	// box-tree scan. Outward interval dot products bound every held corner;
	// disjoint projected boxes prove separation without orthogonality.
	// Zero axes keep world boxes. Repair always uses the original world grid.
	ScanAxes [3]r3.Vec
}

// HeldFoldError says a held mesh passes through itself after its float rounding
// and the bounded search. It unwraps to ErrUnsupported: the rounding folds the
// held mesh, and says nothing about the exact one.
type HeldFoldError struct{}

func (*HeldFoldError) Error() string {
	return fmt.Sprintf(`%v: the result's float rounding folds its held mesh through itself, so the held mesh is not embedded`, decaderr.ErrUnsupported)
}

func (*HeldFoldError) Unwrap() error { return decaderr.ErrUnsupported }

// heldEmbeddingSweeps caps the passes over the offending vertices. A pass that
// moves nothing ends the search early; the cap only bounds the work.
const heldEmbeddingSweeps = 16

// heldGridCellSpan is the most grid cells one facet registers in. A facet
// spanning more (a long trunk side, a large cap) joins the list every query
// scans, so one huge facet cannot cost a cell per unit of its length.
const heldGridCellSpan = 512

// heldParallelPairs is the product of query facets and facets from which
// repair runs its first scan on several goroutines.
const heldParallelPairs = 1 << 20

// EnforceHeldEmbedding proves the held mesh embedded wherever rounding moved
// it, moving offending vertices to other float-box corners when that is what
// it takes, and refuses (ErrUnsupported) a mesh still folded after that search. It
// updates h.Verts in place and returns how many vertices it moved off their
// first rounding.
//
// The rule is deterministic. Each pass visits the movable vertices of the
// failing pairs in ascending held index, and each moves to the corner of its
// float box that leaves the fewest failing pairs among its own facets, when
// that is fewer than where it sits (improve). Passes repeat over the facets
// that failed or that a move touched until one moves nothing; the facets
// that are still failing then are refused.
func EnforceHeldEmbedding(ctx context.Context, h HeldRounding) (int, error) {
	return enforceHeldEmbedding(ctx, h, true)
}

// enforceHeldEmbedding is EnforceHeldEmbedding with the per-facet box cache
// and the pair memo switched by memo. Both only replay answers the same
// positions already gave, so the result is the same either way; the tests
// run both paths and compare them.
func enforceHeldEmbedding(ctx context.Context, h HeldRounding, memo bool) (int, error) {
	moved, _, err := enforceHeldEmbeddingWithSummary(ctx, h, memo)
	return moved, err
}

func enforceHeldEmbeddingWithSummary(ctx context.Context, h HeldRounding, memo bool) (int, *EmbeddingReach, error) {
	var summary EmbeddingReach
	moved, failing, err := repairHeldEmbeddingSummary(ctx, h, memo, &summary)
	if err != nil {
		return 0, nil, err
	}
	if len(failing) > 0 {
		return 0, nil, &HeldFoldError{}
	}
	if summary.DisplacementBound == 0 {
		return moved, nil, nil
	}
	return moved, &summary, nil
}

// EnforceHeldEmbeddingReplay applies the bounded serial repair on a shared counter.
func EnforceHeldEmbeddingReplay(ctx context.Context, h HeldRounding, budget *proofbound.WorkBudget) (int, *EmbeddingReach, error) {
	if budget == nil {
		return 0, nil, fmt.Errorf("%w: bounded embedding requires a work budget", decaderr.ErrUnsupported)
	}
	if budget.Replay {
		found, err := replayEmbeddingPrecheck(ctx, h, budget.ReplayID)
		if err != nil {
			return 0, nil, err
		}
		if found {
			moved, err := replayRepairHeldEmbedding(ctx, h, budget.ReplayID)
			return moved, nil, err
		}
		return 0, nil, nil
	}
	var summary EmbeddingReach
	moved, failing, err := repairHeldEmbeddingShared(ctx, h, false, &summary, budget)
	if err != nil {
		return 0, nil, err
	}
	if len(failing) > 0 {
		return 0, nil, &HeldFoldError{}
	}
	if summary.DisplacementBound == 0 {
		return moved, nil, nil
	}
	return moved, &summary, nil
}

// RepairHeldEmbedding runs the float-box search of EnforceHeldEmbedding and
// returns, instead of refusing, the facets still folded after it, in ascending
// order, with the number of vertices it moved. A caller that can still change
// the mesh uses them to find what to change.
func RepairHeldEmbedding(ctx context.Context, h HeldRounding) (int, []int, error) {
	return repairHeldEmbedding(ctx, h, true)
}

func repairHeldEmbedding(ctx context.Context, h HeldRounding, memo bool) (int, []int, error) {
	return repairHeldEmbeddingSummary(ctx, h, memo, nil)
}

func repairHeldEmbeddingSummary(ctx context.Context, h HeldRounding, memo bool, summary *EmbeddingReach) (int, []int, error) {
	return repairHeldEmbeddingShared(ctx, h, memo, summary, proofbound.NewWorkBudget(ctx))
}

// heldRepairUsesTree reports whether repair indexes its candidates with a box
// tree. A budget with a step or record limit counts each candidate against
// that limit, and the grid's candidate lists define the count, so it keeps the
// grid; every other budget takes the tree.
func heldRepairUsesTree(budget *proofbound.WorkBudget) bool {
	return budget.StepFn == nil && budget.ReserveFn == nil
}

// repairHeldEmbeddingShared uses the caller's work budget. Its record
// allocations are not yet fully precharged, so it is not an admission proof.
func repairHeldEmbeddingShared(ctx context.Context, h HeldRounding, memo bool, summary *EmbeddingReach,
	budget *proofbound.WorkBudget) (int, []int, error) {
	if err := budget.Err(); err != nil {
		return 0, nil, err
	}
	// The bounded path keeps no pair or side-sign memo; all pair decisions
	// are recomputed and every candidate is charged to the shared budget.
	if budget.ReserveFn != nil {
		memo = false
	}
	if err := budget.Reserve(uint64(len(h.Tris))); err != nil {
		return 0, nil, err
	}
	var query []int
	for i, t := range h.Tris {
		if err := budget.Step(); err != nil {
			return 0, nil, err
		}
		if h.Moved[t[0]] || h.Moved[t[1]] || h.Moved[t[2]] {
			query = append(query, i)
		}
	}
	if len(query) == 0 {
		return 0, nil, nil
	}
	if err := budget.ReserveMul(uint64(len(h.Verts)), 2); err != nil {
		return 0, nil, err
	}
	if err := budget.ReserveMul(uint64(len(h.Tris)), 15); err != nil {
		return 0, nil, err
	}
	e := newHeldEmbeddingScan(h, budget, memo)
	e.useTree = heldRepairUsesTree(budget)
	// The tree reads fixed facet boxes. Only a failed first scan needs the
	// padded grid that keeps covering facets while repair moves vertices.
	// A query facet meets many candidates where facets are long and thin, so the scan also runs on several goroutines
	// when the product of the query and facet counts is large. The tree scan takes none of the grid's budget steps, so a
	// budget with a step limit, or one that pays from a budget ctx carries, keeps the 4096 threshold.
	large := len(query) >= 4096 ||
		e.useTree && proofbound.CarriedWork(ctx) == nil && len(query)*len(h.Tris) >= heldParallelPairs
	parallelFirst := memo && budget.ReserveFn == nil && large && runtime.GOMAXPROCS(0) > 1
	// World boxes of a turned mesh's long thin facets are wide. The tree along its own axes meets far fewer pairs, also on
	// one goroutine. A mesh of two leaves at most gains nothing.
	turnedFirst := !parallelFirst && memo && e.useTree && len(h.Tris) > 2*heldBoxLeafSize && orientedScanAxes(h.ScanAxes)
	if parallelFirst || turnedFirst {
		workers := 1
		if parallelFirst {
			e.collect, workers = true, heldScanWorkers()
		}
		clean, err := e.treeClean(ctx, query, workers)
		if err != nil {
			return 0, nil, err
		}
		if clean {
			return 0, nil, nil
		}
	}
	if err := e.buildGrid(); err != nil {
		return 0, nil, err
	}
	// Every facet outside check is known embedded against all its
	// neighbours; a move puts the facets around the moved vertex back in.
	check := query
	if err := budget.Reserve(uint64(len(h.Verts))); err != nil {
		return 0, nil, err
	}
	moved := map[int]struct{}{}
	// Stage 0 searches the float box of each exact point. A mesh it leaves
	// folded gets stage 1 when h lists a welded vertex, which may then take a
	// float in one of its exact points' float boxes. A mesh still folded
	// gets stage 2 when Reach allows, which also tries positions up to Reach
	// away (improveWithinReach) over a grid padded for them. A mesh stage 0
	// clears is never searched further, so its result does not change.
	welded := e.hasWelded()
	later := func(stage int) bool {
		return stage < 1 && welded || stage < 2 && e.h.Reach > 0
	}
	for stage := range 3 {
		switch {
		case stage == 1 && !welded, stage == 2 && e.h.Reach <= 0:
			continue
		case stage == 1:
			e.weldedOn = true
			if err := e.buildGrid(); err != nil {
				return 0, nil, err
			}
		case stage == 2:
			if budget.ReserveFn != nil {
				return 0, nil, fmt.Errorf("%w: bounded embedding declines reach repair", decaderr.ErrUnsupported)
			}
			e.reachOn = true
			if err := e.buildGrid(); err != nil {
				return 0, nil, err
			}
		}
		for sweep := range heldEmbeddingSweeps {
			if stage == 0 && sweep == 0 && memo && !parallelFirst && !turnedFirst {
				if err := budget.Reserve(uint64(len(e.h.Tris))); err != nil {
					return 0, nil, err
				}
				queryFacet := make([]bool, len(e.h.Tris))
				for _, i := range check {
					queryFacet[i] = true
				}
				// The scan counts its own steps: a discarded scan must not move
				// the repair path's step count or polling points.
				repairBudget := e.budget
				if budget.ReserveFn == nil {
					e.budget = proofbound.NewWorkBudget(ctx)
				}
				clean, err := e.serialClean(check, queryFacet)
				e.budget = repairBudget
				if err != nil {
					return 0, nil, err
				}
				if clean {
					return 0, nil, nil
				}
			}
			if e.inc == nil {
				if err := budget.ReserveMul(uint64(len(e.h.Verts)), 2); err != nil {
					return 0, nil, err
				}
				if err := budget.ReserveMul(uint64(len(e.h.Tris)), 3); err != nil {
					return 0, nil, err
				}
			}
			e.prepareRepair()
			if memo && e.pairs == nil {
				// Repair needs replayable pair answers; a clean first scan does
				// not. It grows as improve decides pairs: offenders stores only
				// the few the exact predicates decide.
				e.pairs = map[uint64]uint64{}
			}
			var offenders, failing []int
			var err error
			if stage == 0 && sweep == 0 && e.seed != nil {
				offenders, failing, err = e.seededOffenders(check)
			} else {
				// The memo was created empty for this pass, and the pass
				// decides each pair at most once, so no lookup in it can hit.
				e.skipLookup = stage == 0 && sweep == 0 && memo && len(e.pairs) == 0
				offenders, failing, err = e.offenders(check)
				e.skipLookup = false
			}
			e.seed = nil
			if err != nil {
				return 0, nil, err
			}
			if len(failing) == 0 {
				if err := e.summarizeReach(ctx, summary); err != nil {
					return 0, nil, err
				}
				return len(moved), nil, nil
			}
			if err := budget.ReserveMul(uint64(len(e.h.Tris)), 2); err != nil {
				return 0, nil, err
			}
			next := map[int]struct{}{}
			for _, f := range failing {
				next[f] = struct{}{}
			}
			changed := false
			for _, v := range offenders {
				placed, err := e.improve(v)
				if err != nil {
					return 0, nil, err
				}
				if !placed {
					continue
				}
				moved[v] = struct{}{}
				changed = true
				for _, f := range e.inc[v] {
					next[f] = struct{}{}
				}
			}
			check = make([]int, 0, len(next))
			for f := range next {
				check = append(check, f)
			}
			if err := heldSortInts(budget, check); err != nil {
				return 0, nil, err
			}
			if !changed {
				break
			}
		}
		_, failing, err := e.offenders(check)
		if err != nil {
			return 0, nil, err
		}
		if err := heldSortInts(budget, failing); err != nil {
			return 0, nil, err
		}
		if len(failing) == 0 || !later(stage) {
			if len(failing) == 0 {
				if err := e.summarizeReach(ctx, summary); err != nil {
					return 0, nil, err
				}
			}
			return len(moved), failing, nil
		}
		check = failing
	}
	if err := e.summarizeReach(ctx, summary); err != nil {
		return 0, nil, err
	}
	return len(moved), nil, nil
}

// HeldFolds returns the facets of the held mesh that meet a facet other than
// their neighbours, among those that touch a Moved vertex, each with the
// facets it meets, in ascending order of the first. It moves nothing; Movable
// is ignored. A mesh with no Moved vertex has none.
func HeldFolds(ctx context.Context, h HeldRounding) ([][2]int, error) {
	folds, _, err := scanHeldFolds(ctx, h, false)
	return folds, err
}

// HasHeldFold reports whether the held mesh has any improper facet contact
// among facets that touch a Moved vertex. It moves nothing; Movable is ignored.
func HasHeldFold(ctx context.Context, h HeldRounding) (bool, error) {
	_, found, err := scanHeldFolds(ctx, h, true)
	if err != nil {
		return false, err
	}
	if found {
		if err := ctx.Err(); err != nil {
			return false, err
		}
	}
	return found, nil
}

func scanHeldFolds(ctx context.Context, h HeldRounding, firstOnly bool) ([][2]int, bool, error) {
	return scanHeldFoldsShared(ctx, h, firstOnly, proofbound.NewWorkBudget(ctx), false)
}

// HasHeldFoldReplay checks shifted facets without allocating an unmetered pair cache.
func HasHeldFoldReplay(ctx context.Context, h HeldRounding, budget *proofbound.WorkBudget) (bool, error) {
	if budget == nil {
		return false, fmt.Errorf("%w: bounded fold check requires a work budget", decaderr.ErrUnsupported)
	}
	if budget.Replay {
		return replayEmbeddingPrecheck(ctx, h, budget.ReplayID)
	}
	_, found, err := scanHeldFoldsShared(ctx, h, true, budget, true)
	return found, err
}

func scanHeldFoldsShared(ctx context.Context, h HeldRounding, firstOnly bool, budget *proofbound.WorkBudget, bounded bool) ([][2]int, bool, error) {
	if err := ctx.Err(); err != nil {
		return nil, false, err
	}
	if err := budget.Err(); err != nil {
		return nil, false, err
	}
	if bounded {
		if err := budget.Reserve(uint64(len(h.Tris))); err != nil {
			return nil, false, err
		}
	}
	var query []int
	for i, t := range h.Tris {
		if err := budget.Step(); err != nil {
			return nil, false, err
		}
		if h.Moved[t[0]] || h.Moved[t[1]] || h.Moved[t[2]] {
			query = append(query, i)
		}
	}
	if len(query) == 0 {
		return nil, false, nil
	}
	if bounded {
		if err := budget.ReserveMul(uint64(len(h.Verts)), 2); err != nil {
			return nil, false, err
		}
		if err := budget.ReserveMul(uint64(len(h.Tris)), 15); err != nil {
			return nil, false, err
		}
	}
	e := newHeldEmbeddingScan(h, budget, !bounded)
	if err := e.buildGrid(); err != nil {
		return nil, false, err
	}
	// A first-fold scan goes on only past a facet with no failing pair, so done
	// answers for the pair memo: a pair met again from its other facet was
	// embedded, and the skip follows the candidate's Step. The skip also passes
	// over that pair's Reserve calls, so a budget with a record limit keeps the
	// full scan.
	var done []bool
	var wide *heldWideFold
	if firstOnly && !bounded && budget.ReserveFn == nil {
		done = make([]bool, len(h.Tris))
		if len(query) >= minWideFoldFacets {
			wide = e.indexWideFoldFacets()
		}
	} else if !bounded {
		e.pairs = make(map[uint64]uint64, 32*len(query))
	}
	var out [][2]int
	for _, f := range query {
		bad, collapsed, found, err := e.scanFacetFailures(f, done, nil, firstOnly, wide)
		if err != nil {
			return nil, false, err
		}
		if collapsed {
			if bounded {
				if err := budget.Reserve(1); err != nil {
					return nil, false, err
				}
			}
			out = append(out, [2]int{f, f})
			if firstOnly {
				return out, true, nil
			}
		}
		for _, g := range bad {
			if bounded {
				if err := budget.Reserve(1); err != nil {
					return nil, false, err
				}
			}
			out = append(out, [2]int{f, g})
		}
		if firstOnly && found {
			return out, true, nil
		}
		if done != nil {
			done[f] = true
		}
	}
	return out, false, nil
}

// heldPrepareParallelMin is the facet count from which parallelClean prepares
// its per-facet caches on several goroutines, and heldPrepareGrain the facets
// one block of that work holds.
const (
	heldPrepareParallelMin = 4096
	heldPrepareGrain       = 512
	// heldConePrepareShare is the part of the facets, one in this many, from
	// which parallelClean prepares every cone box ahead of the scan.
	heldConePrepareShare = 4
)

// parallelClean tests each box-overlapping pair involving a query facet once. A
// failing pair sends the caller through the original ordered repair scan.
// When e.collect is set and the scan is neither a self scan nor an oriented
// one, it does not stop at the first failing pair: it decides every pair and
// leaves the failing pairs and the collapsed query facets in e.seed, which
// seededOffenders turns into the first sweep's result.
// Each worker polls after at most 256/workers operations, so their combined
// unchecked work stays below one polling interval.
func (e *heldEmbedding) parallelClean(ctx context.Context, query []int) (bool, error) {
	return e.treeClean(ctx, query, heldScanWorkers())
}

// heldScanWorkers is how many goroutines parallelClean scans on.
func heldScanWorkers() int { return min(runtime.GOMAXPROCS(0), 4) }

// treeClean is parallelClean on the given number of goroutines.
func (e *heldEmbedding) treeClean(ctx context.Context, query []int, workers int) (bool, error) {
	wantCollect := e.collect
	e.collect = false
	e.seed = nil
	if err := e.budget.Err(); err != nil {
		return false, err
	}
	queryFacet := make([]bool, len(e.h.Tris))
	queryCount := 0
	for _, i := range query {
		if !queryFacet[i] {
			queryCount++
		}
		queryFacet[i] = true
	}
	allQuery := queryCount == len(e.h.Tris) && queryCount != 0
	// Most facets of a scan that queries many of them meet a one-corner
	// neighbour, whose pair reads these cones. Preparing them all once costs
	// less than a guard on every read.
	allCones := allQuery || queryCount >= len(e.h.Tris)/heldConePrepareShare
	// The first scan cannot move vertices. Build its projected certificates
	// once before workers share them; repair invalidates incident facets only
	// after every worker has joined. Alternate scan axes do not populate the
	// world boxes. Workers also read those boxes, so prepare them before
	// sharing their cache.
	//
	// Each facet's projection, world box and float openness read only the held
	// vertices and facets and write only that facet's own cache slots, so
	// orderedwork.Each prepares them on several goroutines. Each cache holds
	// the value of a pure function of the facet's held positions, which no one
	// moves before the workers join, so a slot filled here holds what the serial
	// loop would have filled; a slot past the facet the serial loop stopped at
	// is one repair would fill with the same value. An oriented scan tree reads
	// only the held vertices and facets, not these caches, so it is built on
	// its own goroutine meanwhile. A world tree, including the fallback of an
	// oriented one with a non-finite endpoint, reads the world boxes and is
	// built after them; newHeldScanTree builds the same tree either way.
	n := len(e.h.Tris)
	var open []bool
	if allQuery {
		open = make([]bool, n)
	}
	var tree heldBoxTree
	var treeErr error
	var treeDone sync.WaitGroup
	oriented := false
	if orientedScanAxes(e.h.ScanAxes) {
		treeDone.Go(func() { tree, oriented, treeErr = newOrientedScanTree(ctx, e.h) })
	}
	_, prepErr := orderedwork.Each(n, orderedwork.EachWorkers(n, heldPrepareParallelMin), heldPrepareGrain,
		ctx.Err, func(i int) error {
			e.projection(i)
			e.triBox(i)
			if allQuery {
				open[i] = e.facetOpenFloat(i)
			}
			if allCones {
				for k := range 3 {
					e.coneBox(i, k)
				}
			}
			return nil
		})
	treeDone.Wait()
	if treeErr != nil {
		return false, treeErr
	}
	if prepErr != nil {
		return false, prepErr
	}
	if !oriented {
		tree = newHeldBoxTree(e)
	}
	collect := wantCollect && !allQuery && !oriented
	var seed heldSeed
	if collect {
		// offenders never scans a collapsed query facet's own pairs, and every
		// other query facet decides its pair with it. Scanning it as a
		// non-query facet gives the same pair set.
		for _, i := range query {
			if e.facetOpenFloat(i) || !zeroXpt(e.normal(i)) {
				continue
			}
			if queryFacet[i] {
				seed.collapsed = append(seed.collapsed, i)
			}
			queryFacet[i] = false
		}
	}
	if !allQuery {
		if err := tree.prepareQueryCeilings(ctx, queryFacet); err != nil {
			return false, err
		}
	}
	for i := range n {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return false, err
			}
		}
		if allQuery && !open[i] {
			if zeroXpt(e.normal(i)) {
				return false, nil
			}
		}
	}
	var tasks []heldNodePair
	if allQuery {
		if tree.oriented {
			tree.slotWorld = make([][2]r3.Vec, len(tree.facets))
			for s, facet := range tree.facets {
				tree.slotWorld[s] = e.triBox(facet)
			}
		}
		var err error
		tasks, err = tree.selfPairTasks(ctx, 16*workers)
		if err != nil {
			return false, err
		}
	}
	clean := make([]bool, workers)
	errors := make([]error, workers)
	fails := make([][][2]int, workers)
	e.pollErr = ctx.Err
	e.pollInterval = proofbound.WorkPollInterval / workers
	e.pollRemaining = e.pollInterval
	if workers > 1 {
		// Read-only scan workers share lazy exact and rounded-float caches.
		e.xvOnce = make([]sync.Once, len(e.xv))
		e.normOnce = make([]sync.Once, len(e.norm))
		e.fnormOnce = make([]sync.Once, len(e.fnorm))
		if !allCones {
			e.coneOnce = make([][3]sync.Once, len(e.cone))
		}
	}
	// Worker 0 scans with e itself and writes its caches and countdown, so the
	// other workers copy a snapshot taken before any worker starts. Each copy
	// is made on its own worker; base is only read while they run.
	base := *e
	var group sync.WaitGroup
	// Nearby facets can have very different candidate counts. Small shared
	// chunks keep one dense patch from occupying a worker for the whole scan.
	var next atomic.Int64
	chunkSize, count := 32, len(query)
	if allQuery {
		chunkSize, count = 1, len(tasks)
	}
	group.Add(workers)
	for worker := range workers {
		go func() {
			defer group.Done()
			local := e
			if worker > 0 {
				// The cones are prepared above or guarded by coneOnce, and
				// nothing else writes them until every worker has joined.
				local = base.readOnlyScanCopy(ctx, workers, true)
			}
			clean[worker] = true
			local.collect = collect
			local.failOut = &fails[worker]
			for {
				start := int(next.Add(int64(chunkSize))) - chunkSize
				if start >= count {
					return
				}
				end := min(start+chunkSize, count)
				if allQuery {
					clean[worker], errors[worker] = local.cleanSelfPairs(tasks[start:end], &tree)
				} else {
					clean[worker], errors[worker] = local.cleanPairs(query[start:end], queryFacet, &tree)
				}
				if !clean[worker] || errors[worker] != nil {
					return
				}
			}
		}()
	}
	group.Wait()
	e.pollErr = nil
	e.collect = false
	e.failOut = nil
	if workers > 1 {
		// Repair may move vertices and invalidate their cached exact lifts.
		// The shared once guards are only valid for the read-only scan.
		e.xvOnce = nil
		e.normOnce = nil
		e.fnormOnce = nil
		e.coneOnce = nil
	}
	if err := e.budget.Err(); err != nil {
		return false, err
	}
	for worker := range workers {
		if errors[worker] != nil {
			return false, errors[worker]
		}
		if !clean[worker] {
			return false, nil
		}
	}
	if collect {
		for _, f := range fails {
			seed.pairs = append(seed.pairs, f...)
		}
		if len(seed.pairs) > 0 || len(seed.collapsed) > 0 {
			e.seed = &seed
			return false, nil
		}
	}
	return true, nil
}

// facetOpenFloat reports whether facet i's held corners are proven not
// collinear by floats alone, so its exact normal is non-zero.
func (e *heldEmbedding) facetOpenFloat(i int) bool {
	t := e.h.Tris[i]
	return proof.TriangleOpenFloat(e.h.Verts[t[0]], e.h.Verts[t[1]], e.h.Verts[t[2]])
}

// pairApartFloat proves, from certain float orientation signs alone, the
// answers pairSeparated would give as (true, true) for one shared edge or one
// shared vertex. False decides nothing.
func (e *heldEmbedding) pairApartFloat(i, j int, sharedI, sharedJ []int) bool {
	ti, tj, vs := e.h.Tris[i], e.h.Tris[j], e.h.Verts
	switch len(sharedI) {
	case 2:
		c := ti[3-sharedI[0]-sharedI[1]]
		d := tj[3-sharedJ[0]-sharedJ[1]]
		s, ok := proof.OrientSignFloat(vs[ti[sharedI[0]]], vs[ti[sharedI[1]]], vs[c], vs[d])
		return ok && s != 0
	case 1:
		// sideI reads j's unshared corners against i's plane, sideJ the
		// reverse. A certain non-zero reading also proves the plane's own
		// facet is not collinear.
		sideI, openI := e.strictSideFloat(ti, tj, sharedJ[0])
		sideJ, openJ := e.strictSideFloat(tj, ti, sharedI[0])
		openI = openI || e.facetOpenFloat(i)
		openJ = openJ || e.facetOpenFloat(j)
		return openI && openJ && (sideI || sideJ)
	}
	return false
}

// strictSideFloat reports whether the two corners of u other than slot skip
// lie strictly on one side of t's plane by certain float signs, and whether
// any certain non-zero sign was read (so t's corners are not collinear).
func (e *heldEmbedding) strictSideFloat(t, u [3]int, skip int) (bool, bool) {
	vs := e.h.Verts
	side, open, strict := 0, false, true
	for k, q := range u {
		if k == skip {
			continue
		}
		s, ok := proof.OrientSignFloat(vs[t[0]], vs[t[1]], vs[t[2]], vs[q])
		if ok && s != 0 {
			open = true
		}
		if !ok || s == 0 || side != 0 && s != side {
			strict = false
		}
		side = s
	}
	return strict, open
}

func (e *heldEmbedding) cleanPairs(query []int, queryFacet []bool, tree *heldBoxTree) (bool, error) {
	// This scan runs only on a parallel worker. Keep its polling countdown on
	// the worker's stack rather than writing the predicate-cache object on
	// every node and candidate. Save it across chunks, including early exits.
	remaining, interval, poll := e.pollRemaining, e.pollInterval, e.pollErr
	defer func() { e.pollRemaining = remaining }()
	step := func() error {
		remaining--
		if remaining != 0 {
			return nil
		}
		remaining = interval
		return poll()
	}
	stack := make([]int, 0, 64)
	// The tree's fields are read into locals once: under the race detector
	// every read through tree is a checked shared read, and the loops below
	// would repeat them per node and candidate.
	oriented, nodes, boxes, facets, ceiling := tree.oriented, tree.nodes, tree.boxes, tree.facets, tree.queryCeiling
	slotBoxes := tree.slotBoxes
	collect, failOut := e.collect, e.failOut
	var leafFacets [heldBoxLeafSize]int
	var leafBoxes [heldBoxLeafSize][2]r3.Vec
	for _, i := range query {
		if !e.facetOpenFloat(i) {
			if zeroXpt(e.normal(i)) {
				if collect {
					continue
				}
				return false, nil
			}
		}
		box := boxes[i]
		if len(nodes) == 0 {
			continue
		}
		row := e.scanRow(i)
		stack = append(stack[:0], 0)
		for len(stack) > 0 {
			last := len(stack) - 1
			nodeIndex := stack[last]
			node := nodes[nodeIndex]
			stack = stack[:last]
			if err := step(); err != nil {
				return false, err
			}
			if len(ceiling) > 0 && ceiling[nodeIndex] <= i {
				continue
			}
			if !BoxesOverlap(box, node.box) {
				continue
			}
			if node.leafStart >= 0 {
				// A leaf's facets and their boxes are copied to the stack in
				// two block reads; slotBoxes[s] is boxes[facets[s]].
				n := copy(leafFacets[:], facets[node.leafStart:node.leafStart+node.leafCount])
				if len(slotBoxes) == len(facets) {
					copy(leafBoxes[:], slotBoxes[node.leafStart:node.leafStart+n])
				} else {
					for k := range n {
						leafBoxes[k] = boxes[leafFacets[k]]
					}
				}
				for k := range n {
					j := leafFacets[k]
					if err := step(); err != nil {
						return false, err
					}
					if j == i || j < i && queryFacet[j] || !BoxesOverlap(box, leafBoxes[k]) {
						continue
					}
					if oriented && !BoxesOverlap(e.triBox(i), e.triBox(j)) {
						continue
					}
					if !e.rowEmbedded(row, j) {
						if collect {
							*failOut = append(*failOut, [2]int{i, j})
							continue
						}
						return false, nil
					}
				}
				continue
			}
			stack = append(stack, node.right, node.left)
		}
	}
	return true, nil
}

// scanStep preserves the parallel scan's per-worker polling interval without
// an indirect callback for every candidate in its innermost loop.
func (e *heldEmbedding) scanStep() error {
	if e.pollErr == nil {
		return e.budget.Step()
	}
	e.pollRemaining--
	if e.pollRemaining != 0 {
		return nil
	}
	e.pollRemaining = e.pollInterval
	return e.pollErr()
}

// readOnlyScanCopy shares immutable facet data and guarded predicate caches.
// Each worker keeps its own exact-plane interning and pair-sign caches.
func (e *heldEmbedding) readOnlyScanCopy(ctx context.Context, workers int, shareCaches bool) *heldEmbedding {
	local := *e
	local.pollErr = ctx.Err
	local.pollInterval = proofbound.WorkPollInterval / workers
	local.pollRemaining = local.pollInterval
	if shareCaches {
		local.xv = e.xv
		local.xvOK = e.xvOK
		local.xvOnce = e.xvOnce
		local.norm = e.norm
		local.normOK = e.normOK
		local.normOnce = e.normOnce
		local.fnorm = e.fnorm
		local.fnormOK = e.fnormOK
		local.fnormOnce = e.fnormOnce
		local.cone = e.cone
		local.coneOK = e.coneOK
		local.coneOnce = e.coneOnce
	} else {
		local.xv = make([]proof.Xpt, len(e.xv))
		local.xvOK = make([]bool, len(e.xvOK))
		local.norm = make([]proof.Xpt, len(e.norm))
		local.normOK = make([]bool, len(e.normOK))
		local.fnorm = make([]r3.Vec, len(e.fnorm))
		local.fnormOK = make([]bool, len(e.fnormOK))
		local.cone = make([][3]heldConeBox, len(e.cone))
		local.coneOK = make([][3]bool, len(e.coneOK))
		local.xvOnce = nil
		local.normOnce = nil
		local.fnormOnce = nil
		local.coneOnce = nil
	}
	local.plane = make([]int, len(e.plane))
	local.planeSense = make([]int8, len(e.planeSense))
	for i := range local.plane {
		local.plane[i] = -1
	}
	local.planes = map[string]int{}
	local.sideSigns = make(map[[2]int]int)
	local.stamp = nil
	local.cands = nil
	// parallelClean filled every box before starting its workers. Repair
	// starts only after all workers have joined.
	local.box = e.box
	local.boxOK = e.boxOK
	local.pairs = nil
	return &local
}

type heldEmbedding struct {
	h      HeldRounding
	budget *proofbound.WorkBudget
	// pollErr is set only during the read-only parallel first scan. Each
	// worker has its own countdown; later repair uses budget again.
	pollErr       func() error
	pollInterval  int
	pollRemaining int
	// collect makes cleanPairs record each failing pair in *failOut and go
	// on, instead of stopping at the first. Only parallelClean's workers set
	// them. seed is what the collecting scan found, for the first sweep.
	collect bool
	failOut *[][2]int
	seed    *heldSeed
	// useTree makes buildGrid index repair candidates with rtree, a box tree
	// over the padded boxes, instead of the grid. rstack is its traversal
	// stack, reused across queries.
	useTree bool
	rtree   *heldBoxTree
	rstack  []int
	// skipLookup makes pairOK decide a pair without reading the pair memo
	// (it still stores what the exact predicates decide). Only the first
	// sweep sets it, over a memo that starts empty.
	skipLookup bool
	// inc and taken are needed only when the ordered repair may move vertices.
	inc   [][]int
	taken map[r3.Vec]int

	// Exact lifts of the held float vertices and facets, invalidated when a
	// vertex moves.
	xv       []proof.Xpt
	xvOK     []bool
	xvOnce   []sync.Once
	norm     []proof.Xpt
	normOK   []bool
	normOnce []sync.Once
	// plane is each facet's exact plane, interned so two facets are coplanar
	// exactly when their ids match; -1 is not yet computed, -2 no plane.
	plane      []int
	planeSense []int8
	planes     map[string]int
	fnorm      []r3.Vec
	// fnormOK marks fnorm[i] as the float rounding of norm[i], computed on demand.
	fnormOK   []bool
	fnormOnce []sync.Once
	// cone caches, per facet and corner, a box around the unit directions
	// the facet leaves that corner in (coneBox).
	cone     [][3]heldConeBox
	coneOK   [][3]bool
	coneOnce [][3]sync.Once
	// projected holds each facet's directed-edge signs and stability flags.
	// The first scan shares these caches and the indexed vertices read-only.
	projected   []heldProjectedFacet
	projectedOK []bool
	// sideSigns stores a vertex's sign against the canonical normal of an
	// exact plane. Read-only scan copies can share one reading across facets
	// in that plane; repair keeps this nil because vertices can move.
	sideSigns map[[2]int]int
	stamp     []int
	stampID   int
	cands     []int
	// weldedOn lets the vertices h.Welded lists move within their common
	// float box. The search sets it once the float box of the other vertices
	// has done what it can.
	weldedOn bool
	// reachOn turns on the reach moves of improveWithinReach. The search sets
	// it once the float box has done what it can.
	reachOn bool
	// reachUsed names vertices whose final accepted position came from the
	// positive-reach stage, never positions visited only by a trial.
	reachUsed map[int]struct{}

	// memoOn enables the two caches below. box is each facet's float box
	// (TriBox), invalidated when a vertex moves. pairs replays pairEmbedded
	// for an unordered pair of facets: gen stamps each facet's current
	// vertex positions, a move gives every incident facet a fresh stamp, and
	// an entry holds only while both facets carry the stamps it was stored
	// under (heldPairStampLimit packs them). pairEmbedded is symmetric in its
	// facets and depends on nothing but their six vertex positions, so a
	// replayed answer is the answer.
	memoOn  bool
	box     [][2]r3.Vec
	boxOK   []bool
	gen     []uint64
	nextGen uint64
	pairs   map[uint64]uint64

	// The grid every query reads, built over facet boxes padded by pad so a
	// vertex's move inside its float box never leaves its facets' cells.
	pad    float64
	origin r3.Vec
	cell   float64
	dims   [3]int
	cells  [][]int32
	wide   []int32
}

// heldConeBox stores outward-rounded float32 bounds for one cone box.
// Outward rounding preserves the computed box; extra width only makes this
// reject-only separation check more conservative.
type heldConeBox [2][3]float32

// heldPairStampLimit bounds the stamps a pair memo entry packs. An entry is
// one word: the lower facet's stamp in bits 32 to 62, the higher facet's in
// bits 1 to 31, and whether the pair was embedded in bit 0. Distinct stamp
// pairs below the limit give distinct words. A pair with a stamp at or above
// it is decided afresh and not stored.
const heldPairStampLimit = 1 << 31

func newHeldEmbedding(h HeldRounding, budget *proofbound.WorkBudget, memo bool) *heldEmbedding {
	e := newHeldEmbeddingScan(h, budget, memo)
	e.prepareRepair()
	return e
}

// newHeldEmbeddingScan allocates predicate caches without the vertex incidence
// lists and occupied-position map used only by repair.
func newHeldEmbeddingScan(h HeldRounding, budget *proofbound.WorkBudget, memo bool) *heldEmbedding {
	e := &heldEmbedding{
		h:           h,
		budget:      budget,
		memoOn:      memo,
		xv:          make([]proof.Xpt, len(h.Verts)),
		xvOK:        make([]bool, len(h.Verts)),
		norm:        make([]proof.Xpt, len(h.Tris)),
		normOK:      make([]bool, len(h.Tris)),
		plane:       make([]int, len(h.Tris)),
		planeSense:  make([]int8, len(h.Tris)),
		fnorm:       make([]r3.Vec, len(h.Tris)),
		fnormOK:     make([]bool, len(h.Tris)),
		cone:        make([][3]heldConeBox, len(h.Tris)),
		coneOK:      make([][3]bool, len(h.Tris)),
		projected:   make([]heldProjectedFacet, len(h.Tris)),
		projectedOK: make([]bool, len(h.Tris)),
		planes:      map[string]int{},
	}
	for i := range e.plane {
		e.plane[i] = -1
	}
	if memo {
		e.box = make([][2]r3.Vec, len(h.Tris))
		e.boxOK = make([]bool, len(h.Tris))
		e.gen = make([]uint64, len(h.Tris))
		e.nextGen = 1
	}
	return e
}

func (e *heldEmbedding) prepareRepair() {
	if e.inc != nil {
		return
	}
	e.inc = make([][]int, len(e.h.Verts))
	e.taken = make(map[r3.Vec]int, len(e.h.Verts))
	for i, t := range e.h.Tris {
		for _, v := range t {
			e.inc[v] = append(e.inc[v], i)
		}
	}
	for v, p := range e.h.Verts {
		e.taken[p] = v
	}
}

// triBox is facet i's float box, TriBox over the held vertices.
func (e *heldEmbedding) triBox(i int) [2]r3.Vec {
	if !e.memoOn {
		return TriBox(e.h.Verts, e.h.Tris[i])
	}
	if !e.boxOK[i] {
		e.box[i] = TriBox(e.h.Verts, e.h.Tris[i])
		e.boxOK[i] = true
	}
	return e.box[i]
}

// pairOK is pairEmbedded, replayed from the pair memo when neither facet has
// changed since the pair was last decided. A pair it decides is stored when
// the exact predicates decided it, or when keepFloat is set. A nil memo stores
// nothing.
func (e *heldEmbedding) pairOK(i, j int, keepFloat bool) bool {
	if !e.memoOn {
		return e.pairEmbedded(i, j)
	}
	if !BoxesOverlap(e.triBox(i), e.triBox(j)) {
		return true
	}
	lo, hi := min(i, j), max(i, j)
	gLo, gHi := e.gen[lo], e.gen[hi]
	if gLo >= heldPairStampLimit || gHi >= heldPairStampLimit {
		return e.pairEmbeddedOverlapping(i, j)
	}
	key := uint64(lo)<<32 | uint64(hi)
	stamp := gLo<<32 | gHi<<1
	if !e.skipLookup {
		if p, ok := e.pairs[key]; ok && p&^1 == stamp {
			return p&1 == 1
		}
	}
	ok, exact := e.pairEmbeddedPath(i, j)
	if e.pairs == nil || !exact && !keepFloat {
		return ok
	}
	if ok {
		stamp |= 1
	}
	e.pairs[key] = stamp
	return ok
}

// stamps copies the current stamps of v's incident facets.
func (e *heldEmbedding) stamps(v int) []uint64 {
	out := make([]uint64, len(e.inc[v]))
	for k, f := range e.inc[v] {
		out[k] = e.gen[f]
	}
	return out
}

// restamp gives v's incident facets back the stamps saved by stamps, which
// is sound only while every vertex of those facets is where it was then.
func (e *heldEmbedding) restamp(v int, saved []uint64) {
	for k, f := range e.inc[v] {
		e.gen[f] = saved[k]
	}
}

func (e *heldEmbedding) lift(v int) proof.Xpt {
	if e.xvOnce != nil {
		e.xvOnce[v].Do(func() {
			if !e.xvOK[v] {
				e.xv[v] = proof.XptOf(e.h.Verts[v])
				e.xvOK[v] = true
			}
		})
		return e.xv[v]
	}
	if !e.xvOK[v] {
		e.xv[v] = proof.XptOf(e.h.Verts[v])
		e.xvOK[v] = true
	}
	return e.xv[v]
}

func (e *heldEmbedding) facet(i int) ([3]r3.Vec, [3]proof.Xpt, proof.Xpt) {
	t := e.h.Tris[i]
	f := [3]r3.Vec{e.h.Verts[t[0]], e.h.Verts[t[1]], e.h.Verts[t[2]]}
	x := [3]proof.Xpt{e.lift(t[0]), e.lift(t[1]), e.lift(t[2])}
	return f, x, e.normal(i)
}

// normal computes the held facet's exact normal without materializing
// homogeneous vertex lifts.
func (e *heldEmbedding) normal(i int) proof.Xpt {
	if e.normOnce != nil {
		e.normOnce[i].Do(func() {
			if !e.normOK[i] {
				t, v := e.h.Tris[i], e.h.Verts
				a, b, c := proof.DyVec(v[t[0]]), proof.DyVec(v[t[1]]), proof.DyVec(v[t[2]])
				n := proof.DvCross(proof.DvSub(b, a), proof.DvSub(c, a))
				e.norm[i] = proof.Xpt(proof.XhpStripTwosOwned(proof.XhpOfDyadics(n[0], n[1], n[2])))
				e.normOK[i] = true
			}
		})
		return e.norm[i]
	}
	if !e.normOK[i] {
		t, v := e.h.Tris[i], e.h.Verts
		a, b, c := proof.DyVec(v[t[0]]), proof.DyVec(v[t[1]]), proof.DyVec(v[t[2]])
		n := proof.DvCross(proof.DvSub(b, a), proof.DvSub(c, a))
		// A stripped power-of-two weight gives the same unique integer
		// representation as the homogeneous subtraction and cross-product path.
		e.norm[i] = proof.Xpt(proof.XhpStripTwosOwned(proof.XhpOfDyadics(n[0], n[1], n[2])))
		e.normOK[i] = true
	}
	return e.norm[i]
}

// floatNorm is facet i's exact normal rounded to float64, computed on first
// use: only the triangle-pair classifier reads it.
func (e *heldEmbedding) floatNorm(i int) r3.Vec {
	if e.fnormOnce != nil {
		e.fnormOnce[i].Do(func() {
			if !e.fnormOK[i] {
				e.fnorm[i] = e.normal(i).Vec()
				e.fnormOK[i] = true
			}
		})
		return e.fnorm[i]
	}
	if !e.fnormOK[i] {
		e.fnorm[i] = e.normal(i).Vec()
		e.fnormOK[i] = true
	}
	return e.fnorm[i]
}

func (e *heldEmbedding) setVert(v int, p r3.Vec) {
	delete(e.taken, e.h.Verts[v])
	e.h.Verts[v] = p
	e.taken[p] = v
	e.xvOK[v] = false
	for _, f := range e.inc[v] {
		e.normOK[f] = false
		e.fnormOK[f] = false
		e.plane[f] = -1
		e.coneOK[f] = [3]bool{}
		e.projectedOK[f] = false
		if e.memoOn {
			e.boxOK[f] = false
			e.gen[f] = e.nextGen
			e.nextGen++
		}
	}
}

func zeroXpt(n proof.Xpt) bool {
	return n.X.Sign() == 0 && n.Y.Sign() == 0 && n.Z.Sign() == 0
}

// pairEmbedded decides, exactly, whether facets i and j meet only along what
// their indices share: nothing, the one shared vertex, or the one shared edge
// (agent-docs/tessellation-design.md §1, the Embedding row). An unclassifiable pair
// fails, the refusing direction.
func (e *heldEmbedding) pairEmbedded(i, j int) bool {
	if !BoxesOverlap(e.triBox(i), e.triBox(j)) {
		return true
	}
	return e.pairEmbeddedOverlapping(i, j)
}

// pairEmbeddedOverlapping classifies a pair whose facet boxes are already
// known to overlap. Callers must establish that precondition before entry.
func (e *heldEmbedding) pairEmbeddedOverlapping(i, j int) bool {
	ok, _ := e.pairEmbeddedPath(i, j)
	return ok
}

// pairEmbeddedPath is pairEmbeddedOverlapping, and reports whether the exact
// predicates decided the pair rather than the shared corners or a float sign.
func (e *heldEmbedding) pairEmbeddedPath(i, j int) (bool, bool) {
	ti, tj := e.h.Tris[i], e.h.Tris[j]
	shares := sharesCorner(ti, tj)
	if !shares && e.projectionsSeparated(i, j) {
		return true, false
	}
	return e.pairEmbeddedUnseparated(i, j, ti, tj, shares)
}

// heldScanRow is one query facet as cleanPairs reads it for each candidate. It
// is passed by value: the race detector checks no read of an argument.
type heldScanRow struct {
	facet     int
	tri       [3]int
	projected heldProjectedFacet
	points    [3][3]float64
}

func (e *heldEmbedding) scanRow(i int) heldScanRow {
	return heldScanRow{facet: i, tri: e.h.Tris[i], projected: *e.projection(i), points: e.heldCoordinates(i)}
}

// rowEmbedded is pairEmbeddedOverlapping of the row's facet and facet j.
func (e *heldEmbedding) rowEmbedded(row heldScanRow, j int) bool {
	tj := e.h.Tris[j]
	shares := sharesCorner(row.tri, tj)
	if !shares && projectionsApart(row.projected, *e.projection(j), row.points, e.triCoordinates(tj)) {
		return true
	}
	ok, _ := e.pairEmbeddedUnseparated(row.facet, j, row.tri, tj, shares)
	return ok
}

// pairEmbeddedUnseparated is pairEmbeddedPath for facets i and j with corners
// ti and tj that share a corner exactly when shares is set, and that no
// projection separates when they share none.
func (e *heldEmbedding) pairEmbeddedUnseparated(i, j int, ti, tj [3]int, shares bool) (bool, bool) {
	var bufI, bufJ [3]int
	sharedI, sharedJ := bufI[:0], bufJ[:0]
	if shares {
		for a, va := range ti {
			for b, vb := range tj {
				if va == vb {
					sharedI = append(sharedI, a)
					sharedJ = append(sharedJ, b)
				}
			}
		}
	}
	if len(sharedI) == 3 {
		return false, false
	}
	if len(sharedI) == 1 && !BoxesOverlap(e.coneBox(i, sharedI[0]), e.coneBox(j, sharedJ[0])) {
		return true, false
	}
	if e.pairApartFloat(i, j, sharedI, sharedJ) {
		return true, false
	}
	return e.pairEmbeddedExact(i, j, sharedI, sharedJ), true
}

// sharesCorner reports whether facets t and u name a common vertex. Most
// box-overlapping pairs share none; nine comparisons decide those without
// the slot loop that lists what a sharing pair shares.
func sharesCorner(t, u [3]int) bool {
	return t[0] == u[0] || t[0] == u[1] || t[0] == u[2] ||
		t[1] == u[0] || t[1] == u[1] || t[1] == u[2] ||
		t[2] == u[0] || t[2] == u[1] || t[2] == u[2]
}

// pairEmbeddedExact is pairEmbedded's exact path, for a pair that passed the
// box, projection and cone tests and that no float certificate decided.
func (e *heldEmbedding) pairEmbeddedExact(i, j int, sharedI, sharedJ []int) bool {
	ok, decided, signs := e.pairSeparated(i, j, sharedI, sharedJ)
	if decided {
		return ok
	}
	fa, xa, na := e.facet(i)
	fb, xb, nb := e.facet(j)
	if zeroXpt(na) || zeroXpt(nb) {
		return false
	}
	c, err := TriTriClassifyCore(fa, fb, xa, xb, na, nb, nil, nil,
		&signs.a, &signs.b, true, e.floatNorm(i), e.floatNorm(j), true)
	if err != nil {
		return false
	}
	switch len(sharedI) {
	case 0:
		return c.Kind == ContactNone
	case 1:
		switch c.Kind {
		case ContactPoint:
			return true
		case ContactRegion:
			// Coplanar facets sharing one vertex: embedded exactly when
			// they share no positive-length piece of boundary or area.
			return !CoplanarOverlap(xa, xb, na)
		default:
			return false
		}
	default:
		switch c.Kind {
		case ContactSegment:
			return true
		case ContactRegion:
			// Coplanar facets sharing an edge: embedded exactly when their
			// apexes lie strictly on opposite sides of it.
			a, b := xa[sharedI[0]], xa[sharedI[1]]
			apexI := xa[3-sharedI[0]-sharedI[1]]
			apexJ := xb[3-sharedJ[0]-sharedJ[1]]
			return PlaneSide(a, b, apexI, na)*PlaneSide(a, b, apexJ, na) < 0
		default:
			return false
		}
	}
}

type heldProjectedFacet struct {
	signs  [3][3]int8
	stable [3]bool
	// points holds the facet's corners, so a pair test reads one record per facet.
	points [3][3]float64
}

func (e *heldEmbedding) heldCoordinates(i int) [3][3]float64 {
	return e.triCoordinates(e.h.Tris[i])
}

func (e *heldEmbedding) triCoordinates(tri [3]int) [3][3]float64 {
	verts := e.h.Verts
	a, b, c := verts[tri[0]], verts[tri[1]], verts[tri[2]]
	return [3][3]float64{{a.X, a.Y, a.Z}, {b.X, b.Y, b.Z}, {c.X, c.Y, c.Z}}
}

// projection builds each directed edge sign once for this facet. A vertex
// move invalidates its incident facets; the first parallel scan prepares all
// projections before sharing them, so its workers only read these caches.
func (e *heldEmbedding) projection(i int) *heldProjectedFacet {
	if e.projectedOK[i] {
		return &e.projected[i]
	}
	p := &e.projected[i]
	points := e.heldCoordinates(i)
	p.points = points
	for axis, axes := range [...][2]int{{0, 1}, {2, 0}, {1, 2}} {
		p.stable[axis] = true
		for k := range 3 {
			for _, coord := range [2]float64{points[k][axes[0]], points[k][axes[1]]} {
				magnitude := proof.Abs(coord)
				if !(magnitude == 0 || magnitude >= 1e-100 && magnitude <= 1e100) {
					p.stable[axis] = false
				}
			}
		}
		// Keep every subtraction and product in Orient2Float away from
		// overflow and underflow; other scales use the exact pair checks.
		if !p.stable[axis] {
			continue
		}
		for k := range 3 {
			u, v := axes[0], axes[1]
			a, b, c := points[k], points[(k+1)%3], points[(k+2)%3]
			p.signs[axis][k] = int8(Orient2Float([2]float64{a[u], a[v]},
				[2]float64{b[u], b[v]}, [2]float64{c[u], c[v]}))
		}
	}
	e.projectedOK[i] = true
	return p
}

// heldProjectionAxes is the coordinate pair of axis's plane: (x, y), (z, x) or
// (y, z). A switch, not a lookup table, so its callers read no shared data.
func heldProjectionAxes(axis int) (int, int) {
	switch axis {
	case 1:
		return 2, 0
	case 2:
		return 1, 2
	}
	return 0, 1
}

// projectionsSeparated proves two triangles disjoint when one coordinate
// projection has a strict separating edge. A projected contact is necessary
// for a 3D contact, and Orient2Float abstains near rounding uncertainty.
//
// Copy both certificates, with the corners they hold, before the edge
// tests. The scan keeps the vertices fixed until all parallel readers join.
func (e *heldEmbedding) projectionsSeparated(i, j int) bool {
	a, b := *e.projection(i), *e.projection(j)
	return projectionsApart(a, b, a.points, b.points)
}

// projectionsApart is projectionsSeparated for the certificates a and b and the
// corners pointsA and pointsB of two facets.
func projectionsApart(a, b heldProjectedFacet, pointsA, pointsB [3][3]float64) bool {
	for axis := range 3 {
		if !a.stable[axis] || !b.stable[axis] {
			continue
		}
		// Indexing the copies directly, not through a pointer, keeps these
		// reads off the race detector: they are reads of this frame.
		u, v := heldProjectionAxes(axis)
		pa := [3][2]float64{{pointsA[0][u], pointsA[0][v]}, {pointsA[1][u], pointsA[1][v]},
			{pointsA[2][u], pointsA[2][v]}}
		pb := [3][2]float64{{pointsB[0][u], pointsB[0][v]}, {pointsB[1][u], pointsB[1][v]},
			{pointsB[2][u], pointsB[2][v]}}
		for k := range 3 {
			n := (k + 1) % 3
			if heldEdgeSeparates(a.signs[axis][k], pa[k][0], pa[k][1], pa[n][0], pa[n][1],
				pb[0][0], pb[0][1], pb[1][0], pb[1][1], pb[2][0], pb[2][1]) ||
				heldEdgeSeparates(b.signs[axis][k], pb[k][0], pb[k][1], pb[n][0], pb[n][1],
					pa[0][0], pa[0][1], pa[1][0], pa[1][1], pa[2][0], pa[2][1]) {
				return true
			}
		}
	}
	return false
}

// projectedEdgeSeparates reports whether edge (edge, edge+1) of triangle a,
// whose cached orientation sign is sign8, leaves every corner of b strictly
// on the side away from a's third corner, both read in one coordinate plane.
func projectedEdgeSeparates(sign8 int8, a, b [3][2]float64, edge int) bool {
	start, end := a[edge], a[(edge+1)%3]
	return heldEdgeSeparates(sign8, start[0], start[1], end[0], end[1],
		b[0][0], b[0][1], b[1][0], b[1][1], b[2][0], b[2][1])
}

// heldEdgeSeparates is projectedEdgeSeparates for the edge from (sx, sy) to
// (ex, ey) and the corners (p0x, p0y), (p1x, p1y) and (p2x, p2y). Every input
// is a scalar argument, so the test reads no memory.
func heldEdgeSeparates(sign8 int8, sx, sy, ex, ey, p0x, p0y, p1x, p1y, p2x, p2y float64) bool {
	sign := int(sign8)
	if sign == 0 {
		return false
	}
	bx, by := ex-sx, ey-sy
	mxEdge, myEdge := proof.Abs(bx), proof.Abs(by)
	// A nonzero cached sign means Orient2Float admitted both edge
	// differences. Compute them once for all three queried points and check
	// only each point's new differences, with the same error bound.
	// Indexed, not ranged over values: a range over the array reads it
	// through a moving pointer, which the race detector instruments; an
	// index into a local array it does not.
	corners := [3][2]float64{{p0x, p0y}, {p1x, p1y}, {p2x, p2y}}
	for k := range corners {
		cx, cy := corners[k][0]-sx, corners[k][1]-sy
		mx, my := proof.Abs(cx), proof.Abs(cy)
		if !(cx == 0 || mx >= 0x1p-300 && mx <= 0x1p250) ||
			!(cy == 0 || my >= 0x1p-300 && my <= 0x1p250) {
			return false
		}
		det := bx*cy - by*cx
		perm := mxEdge*my + myEdge*mx
		err := 1e-12 * perm
		if sign > 0 && !(det < -err) || sign < 0 && !(det > err) {
			return false
		}
	}
	return true
}

// heldConeCosLimit is cos(85°), the half-angle cosine below which coneBox
// gives up on a corner's directions.
var heldConeCosLimit = math.Cos(85 * math.Pi / 180)

// coneBox bounds the unit directions in which facet i leaves its corner k:
// the arc of the unit sphere between its two edge directions there. Two facets
// sharing only that corner meet beyond it exactly when they leave it in a
// common direction — their intersection is convex and holds the corner — so
// boxes that do not overlap prove the pair meets only at the corner.
//
// The box is conservative. Each edge direction is a float normalisation good
// to a few ulps, the arc bulges past the box of its endpoints by at most the
// factor 1/cos(θ/2) for the angle θ between them, and a margin of 1e-9 covers
// every float error in that with room to spare. An edge shorter than 2⁻²⁰ of
// the coordinates' own scale, or an angle past 170°, gets the whole cube: its
// direction is not worth trusting to floats.
func (e *heldEmbedding) coneBox(i, k int) [2]r3.Vec {
	if e.coneOnce != nil {
		e.coneOnce[i][k].Do(func() {
			if !e.coneOK[i][k] {
				e.cone[i][k] = storeHeldConeBox(e.computeConeBox(i, k))
				e.coneOK[i][k] = true
			}
		})
		return loadHeldConeBox(e.cone[i][k])
	}
	if e.coneOK[i][k] {
		return loadHeldConeBox(e.cone[i][k])
	}
	e.cone[i][k] = storeHeldConeBox(e.computeConeBox(i, k))
	e.coneOK[i][k] = true
	return loadHeldConeBox(e.cone[i][k])
}

func storeHeldConeBox(box [2]r3.Vec) heldConeBox {
	return heldConeBox{
		{roundHeldConeDown(box[0].X), roundHeldConeDown(box[0].Y), roundHeldConeDown(box[0].Z)},
		{roundHeldConeUp(box[1].X), roundHeldConeUp(box[1].Y), roundHeldConeUp(box[1].Z)},
	}
}

func loadHeldConeBox(box heldConeBox) [2]r3.Vec {
	return [2]r3.Vec{
		r3.NewVec(float64(box[0][0]), float64(box[0][1]), float64(box[0][2])),
		r3.NewVec(float64(box[1][0]), float64(box[1][1]), float64(box[1][2])),
	}
}

func roundHeldConeDown(value float64) float32 {
	rounded := float32(value)
	if float64(rounded) > value {
		return math.Nextafter32(rounded, float32(math.Inf(-1)))
	}
	return rounded
}

func roundHeldConeUp(value float64) float32 {
	rounded := float32(value)
	if float64(rounded) < value {
		return math.Nextafter32(rounded, float32(math.Inf(1)))
	}
	return rounded
}

func (e *heldEmbedding) computeConeBox(i, k int) [2]r3.Vec {
	whole := [2]r3.Vec{r3.NewVec(-2, -2, -2), r3.NewVec(2, 2, 2)}
	t := e.h.Tris[i]
	v, a, b := e.h.Verts[t[k]], e.h.Verts[t[(k+1)%3]], e.h.Verts[t[(k+2)%3]]
	scale := math.Max(proof.Abs(v.X), math.Max(proof.Abs(v.Y), proof.Abs(v.Z)))
	s := math.Max(scale, math.SmallestNonzeroFloat64)
	var floor float64
	if s >= 0x1p-1000 {
		// A normal power of two times a value this large is exact, so the
		// product equals Ldexp(s, -20).
		floor = s * 0x1p-20
	} else {
		floor = math.Ldexp(s, -20)
	}
	da, db := a.Sub(v), b.Sub(v)
	la, lb := da.Len(), db.Len()
	box := whole
	if la > floor && lb > floor {
		ua, ub := da.Scale(1/la), db.Scale(1/lb)
		cosHalf := math.Sqrt(math.Max(0, (1+ua.Dot(ub))/2))
		if cosHalf > heldConeCosLimit {
			grow := 1 / cosHalf
			lo := r3.NewVec(math.Min(ua.X, ub.X), math.Min(ua.Y, ub.Y), math.Min(ua.Z, ub.Z))
			hi := r3.NewVec(math.Max(ua.X, ub.X), math.Max(ua.Y, ub.Y), math.Max(ua.Z, ub.Z))
			ext := func(l, h float64) (float64, float64) {
				return math.Min(l, l*grow) - 1e-9, math.Max(h, h*grow) + 1e-9
			}
			lx, hx := ext(lo.X, hi.X)
			ly, hy := ext(lo.Y, hi.Y)
			lz, hz := ext(lo.Z, hi.Z)
			box = [2]r3.Vec{r3.NewVec(lx, ly, lz), r3.NewVec(hx, hy, hz)}
		}
	}
	return box
}

// pairSeparated decides the common pairs without the full classifier, by
// exact plane membership and adaptive orientation signs over the held floats:
//
//   - a facet with no plane fails;
//   - one shared edge, two planes: the planes meet only in the edge's line,
//     which each facet meets only in that edge;
//   - no shared vertex or one, two planes, and the unshared corners of one
//     facet strictly on one side of the other's plane: that facet meets the
//     plane, and so the other facet, only at what they share;
//   - one plane, decided in it: a shared edge is embedded exactly when the
//     apexes lie strictly on opposite sides of it, and otherwise an edge line
//     of one facet, through every shared vertex, that leaves every unshared
//     corner of the other strictly outside separates them.
//
// Anything else is left undecided, for the classifier.
// pairSideSigns stores each triangle's exact side against the other plane.
// The same signs feed the full contact classifier when separation is undecided.
type pairSideSigns struct{ a, b [3]int }

func (e *heldEmbedding) pairSeparated(i, j int, sharedI, sharedJ []int) (bool, bool, pairSideSigns) {
	var sideScratch [3]big.Int
	ti, tj := e.h.Tris[i], e.h.Tris[j]
	otherI, otherJ := unshared(ti, sharedI), unshared(tj, sharedJ)
	// A side is -1, 0 or 1. Two marks a reading not needed yet.
	signs := pairSideSigns{a: [3]int{2, 2, 2}, b: [3]int{2, 2, 2}}
	for k, a := range sharedI {
		signs.a[a], signs.b[sharedJ[k]] = 0, 0
	}
	// strictSide reports whether the unshared corners lie strictly on one
	// side of facet f's plane, retaining every sign it reads.
	strictSide := func(f int, tri [3]int, shared []int, values *[3]int) bool {
		s0 := 0
		for k, p := range tri {
			if slices.Contains(shared, k) {
				continue
			}
			if values[k] == 2 {
				values[k] = e.planeSignScratch(f, p, &sideScratch)
			}
			s := values[k]
			if s == 0 || (s0 != 0 && s != s0) {
				return false
			}
			s0 = s
		}
		return true
	}
	if len(sharedI) == 2 && e.sideSigns == nil {
		// A nondegenerate facet sharing this edge is coplanar exactly when
		// its other corner lies on i's plane. The repair and serial scans
		// need no canonical plane key for this decision.
		ni, nj := e.normal(i), e.normal(j)
		if zeroXpt(ni) || zeroXpt(nj) {
			return false, true, pairSideSigns{}
		}
		if e.planeSignScratch(i, otherJ.verts[0], &sideScratch) != 0 {
			return true, true, pairSideSigns{}
		}
		a, b := ti[sharedI[0]], ti[sharedI[1]]
		u, v, _ := e.planeAxes(i)
		return e.orient2(a, b, otherI.verts[0], u, v)*e.orient2(a, b, otherJ.verts[0], u, v) < 0,
			true, pairSideSigns{}
	}
	pi, pj := e.planeOf(i), e.planeOf(j)
	if pi == -2 || pj == -2 {
		return false, true, pairSideSigns{}
	}
	coplanar := pi == pj
	if len(sharedI) == 2 {
		a, b := ti[sharedI[0]], ti[sharedI[1]]
		if !coplanar {
			return true, true, pairSideSigns{}
		}
		u, v, _ := e.planeAxes(i)
		return e.orient2(a, b, otherI.verts[0], u, v)*e.orient2(a, b, otherJ.verts[0], u, v) < 0,
			true, pairSideSigns{}
	}
	if !coplanar {
		if strictSide(i, tj, sharedJ, &signs.b) || strictSide(j, ti, sharedI, &signs.a) {
			return true, true, pairSideSigns{}
		}
		for k, p := range ti {
			if signs.a[k] == 2 {
				signs.a[k] = e.planeSignScratch(j, p, &sideScratch)
			}
		}
		for k, p := range tj {
			if signs.b[k] == 2 {
				signs.b[k] = e.planeSignScratch(i, p, &sideScratch)
			}
		}
		return false, false, signs
	}
	u, v, ok := e.planeAxes(i)
	if !ok {
		return false, true, pairSideSigns{}
	}
	var shared []int
	for _, k := range sharedI {
		shared = append(shared, ti[k])
	}
	if e.edgeSeparates(ti, otherJ.verts[:otherJ.n], shared, u, v) ||
		e.edgeSeparates(tj, otherI.verts[:otherI.n], shared, u, v) {
		return true, true, pairSideSigns{}
	}
	// Equal exact planes put every corner on both planes.
	return false, false, pairSideSigns{}
}

// unsharedCorners keeps the at most three unshared vertices in the caller's
// stack frame. Pair separation checks this for every candidate facet pair.
type unsharedCorners struct {
	verts [3]int
	n     int
}

// unshared lists the corners of t whose positions are not in shared.
func unshared(t [3]int, shared []int) unsharedCorners {
	var out unsharedCorners
	for k, x := range t {
		if !slices.Contains(shared, k) {
			out.verts[out.n] = x
			out.n++
		}
	}
	return out
}

// planeOf interns facet i's exact plane: its normal reduced to the primitive
// integer direction with a positive leading component, and that direction's
// exact offset at one corner. Two facets share an id exactly when they lie in
// one plane, whichever way each is wound. A facet with no plane answers -2.
func (e *heldEmbedding) planeOf(i int) int {
	if e.plane[i] != -1 {
		return e.plane[i]
	}
	n := e.normal(i)
	if zeroXpt(n) {
		e.plane[i] = -2
		return -2
	}
	g := new(big.Int).GCD(nil, nil, n.X, n.Y)
	g.GCD(nil, nil, g, n.Z)
	d := [3]*big.Int{new(big.Int).Quo(n.X, g), new(big.Int).Quo(n.Y, g), new(big.Int).Quo(n.Z, g)}
	lead := d[0].Sign()
	if lead == 0 {
		lead = d[1].Sign()
	}
	if lead == 0 {
		lead = d[2].Sign()
	}
	if lead < 0 {
		e.planeSense[i] = -1
		for k := range d {
			d[k].Neg(d[k])
		}
	} else {
		e.planeSense[i] = 1
	}
	x := e.lift(e.h.Tris[i][0])
	off := new(big.Int).Mul(d[0], x.X)
	off.Add(off, new(big.Int).Mul(d[1], x.Y))
	off.Add(off, new(big.Int).Mul(d[2], x.Z))
	key := planeKey(d, off, x.W)
	id, ok := e.planes[string(key)]
	if !ok {
		id = len(e.planes)
		e.planes[string(key)] = id
	}
	e.plane[i] = id
	return id
}

// planeKey encodes a plane's primitive direction d and its offset off/w in
// lowest terms as bytes. Each of the five integers is a sign byte, a uvarint
// length and the magnitude, so equal keys mean equal reduced pairs.
func planeKey(d [3]*big.Int, off, w *big.Int) []byte {
	var num, den *big.Int
	switch {
	case off.Sign() == 0:
		num, den = new(big.Int), big.NewInt(1)
	case w.Sign() > 0 && w.BitLen() == int(w.TrailingZeroBits())+1:
		tz := min(off.TrailingZeroBits(), w.TrailingZeroBits())
		num, den = new(big.Int).Rsh(off, tz), new(big.Int).Rsh(w, tz)
	default:
		r := new(big.Rat).SetFrac(off, w)
		num, den = new(big.Int).Set(r.Num()), new(big.Int).Set(r.Denom())
	}
	buf := make([]byte, 0, 96)
	for _, v := range [5]*big.Int{d[0], d[1], d[2], num, den} {
		buf = append(buf, byte(v.Sign()+1))
		n := (v.BitLen() + 7) / 8
		buf = binary.AppendUvarint(buf, uint64(n))
		buf = slices.Grow(buf, n)[:len(buf)+n]
		v.FillBytes(buf[len(buf)-n:])
	}
	return buf
}

// planeAxes is the projection that keeps facet i's plane non-degenerate, or
// false for a facet with no plane.
func (e *heldEmbedding) planeAxes(i int) (int, int, bool) {
	n := e.normal(i)
	if zeroXpt(n) {
		return 0, 0, false
	}
	u, v := ProjAxes(n)
	return u, v, true
}

// edgeSeparates reports whether some edge line of t through every shared
// vertex leaves every point of pts strictly on the side away from t's third
// corner, in the (u, v) projection. The other facet then lies, apart from the
// shared vertices on the line, strictly outside t.
func (e *heldEmbedding) edgeSeparates(t [3]int, pts, shared []int, u, v int) bool {
	for k := range 3 {
		a, b, c := t[k], t[(k+1)%3], t[(k+2)%3]
		if len(shared) == 1 && shared[0] != a && shared[0] != b {
			continue
		}
		inner := e.orient2(a, b, c, u, v)
		if inner == 0 {
			return false
		}
		out := true
		for _, p := range pts {
			if e.orient2(a, b, p, u, v) != -inner {
				out = false
				break
			}
		}
		if out {
			return true
		}
	}
	return false
}

// orient2 is the exact orientation of held vertices a, b, c projected on axes
// (u, v): a float evaluation whose error bound decides it, else integer signs.
func (e *heldEmbedding) orient2(a, b, c, u, v int) int {
	vs := e.h.Verts
	pa := [2]float64{AxisCoord(vs[a], u), AxisCoord(vs[a], v)}
	pb := [2]float64{AxisCoord(vs[b], u), AxisCoord(vs[b], v)}
	pc := [2]float64{AxisCoord(vs[c], u), AxisCoord(vs[c], v)}
	if s := Orient2Float(pa, pb, pc); s != 0 {
		return s
	}
	project := func(p proof.Xpt) Xp2 {
		return Xp2{Hu: XIntCoordOf(p, u), Hv: XIntCoordOf(p, v), Hw: p.W}
	}
	return cross2xHomNumerator(project(e.lift(a)), project(e.lift(b)), project(e.lift(c))).Sign()
}

// planeSign is the exact side of held vertex p against facet f's plane: the
// float filter first, then f's cached exact normal.
func (e *heldEmbedding) planeSign(f, p int) int {
	var scratch [3]big.Int
	return e.planeSignScratch(f, p, &scratch)
}

func (e *heldEmbedding) planeSignScratch(f, p int, scratch *[3]big.Int) int {
	var key [2]int
	cache := false
	if e.sideSigns != nil {
		if plane := e.planeOf(f); plane >= 0 {
			key, cache = [2]int{plane, p}, true
			if sign, ok := e.sideSigns[key]; ok {
				return int(e.planeSense[f]) * sign
			}
		}
	}
	t, v := e.h.Tris[f], e.h.Verts
	if s, certain := proof.OrientSignFloat(v[t[0]], v[t[1]], v[t[2]], v[p]); certain {
		if cache {
			e.sideSigns[key] = int(e.planeSense[f]) * s
		}
		return s
	}
	n := e.normal(f)
	sign := proof.XdotDiffSignScratch(scratch, n, e.lift(p), e.lift(t[0]))
	if cache {
		e.sideSigns[key] = int(e.planeSense[f]) * sign
	}
	return sign
}

// facetFailures returns the facets j that facet i meets improperly, and
// whether i itself has collapsed to no plane.
func (e *heldEmbedding) facetFailures(i int) ([]int, bool, error) {
	return e.facetFailuresAfter(i, nil, nil)
}

// facetFailuresAfter is facetFailures inside one offenders pass, which moves
// no vertex. done marks the facets whose full scan this pass has finished,
// and earlier lists those of them that found their pair with i failing. Such
// a scan decided its pair with i whenever the two boxes overlap, because the
// grid lists each of two overlapping facets among the other's candidates
// (serialClean); a pair whose boxes do not overlap is embedded. So the pair's
// answer is whether earlier names j: it is the answer the pair memo would
// replay, read without the memo. done is nil outside such a pass.
func (e *heldEmbedding) facetFailuresAfter(i int, done []bool, earlier []int) ([]int, bool, error) {
	bad, collapsed, _, err := e.scanFacetFailures(i, done, earlier, false, nil)
	return bad, collapsed, err
}

// firstFoldAmong is scanFacetFailures' loop for a first-fold scan with the box
// memo and no record limit. It passes over i itself, the facets done names and
// those whose box misses i's without a call for each, and charges them together
// with the next pair it decides. So every pair is decided at the step count the
// general loop would decide it at.
func (e *heldEmbedding) firstFoldAmong(i int, cands []int, done []bool, wide *heldWideFold) ([]int, bool, bool, error) {
	budget, own, box, boxOK := e.budget, e.triBox(i), e.box, e.boxOK
	charged := 0
	for at, j := range cands {
		if j == i || done[j] {
			continue
		}
		if !boxOK[j] {
			e.triBox(j)
		}
		b := &box[j]
		if own[0].X > b[1].X || b[0].X > own[1].X ||
			own[0].Y > b[1].Y || b[0].Y > own[1].Y ||
			own[0].Z > b[1].Z || b[0].Z > own[1].Z {
			continue
		}
		if _, err := budget.StepN(uint64(at + 1 - charged)); err != nil {
			return nil, false, false, err
		}
		charged = at + 1
		if !e.pairOK(i, j, false) {
			return []int{j}, false, true, nil
		}
	}
	total := len(cands)
	if wide != nil {
		wide.hits, wide.stack = wide.tree.appendWithin(wide.hits[:0], wide.stack, own, 0)
		slices.Sort(wide.hits)
		for _, at := range wide.hits {
			j := int(wide.facets[at])
			if j == i || done[j] {
				continue
			}
			// The full scan appends wide facets after the grid candidates.
			end := total + at + 1
			if _, err := budget.StepN(uint64(end - charged)); err != nil {
				return nil, false, false, err
			}
			charged = end
			if !e.pairOK(i, j, false) {
				return []int{j}, false, true, nil
			}
		}
		total += len(wide.facets)
	}
	if _, err := budget.StepN(uint64(total - charged)); err != nil {
		return nil, false, false, err
	}
	return nil, false, false, nil
}

func (e *heldEmbedding) scanFacetFailures(i int, done []bool, earlier []int,
	firstOnly bool, wide *heldWideFold) ([]int, bool, bool, error) {
	if zeroXpt(e.normal(i)) {
		return nil, true, true, nil
	}
	cands, err := e.candidates(i)
	if err != nil {
		return nil, false, false, err
	}
	if firstOnly && e.memoOn && done != nil && len(earlier) == 0 && e.budget.ReserveFn == nil {
		return e.firstFoldAmong(i, cands, done, wide)
	}
	var bad []int
	for _, j := range cands {
		if err := e.budget.Step(); err != nil {
			return nil, false, false, err
		}
		if j == i {
			continue
		}
		if done != nil && done[j] {
			if len(earlier) > 0 && slices.Contains(earlier, j) {
				if err := e.budget.Reserve(1); err != nil {
					return nil, false, false, err
				}
				bad = append(bad, j)
			}
			continue
		}
		// The pair predicate may retain up to three shared-vertex indices
		// from each facet while it decides the contact.
		if err := e.budget.Reserve(6); err != nil {
			return nil, false, false, err
		}
		if e.pairOK(i, j, done == nil) {
			continue
		}
		if err := e.budget.Reserve(1); err != nil {
			return nil, false, false, err
		}
		bad = append(bad, j)
		if firstOnly {
			return bad, false, true, nil
		}
	}
	return bad, false, len(bad) > 0, nil
}

// vertexFailures counts the failing pairs that involve a facet incident to v,
// each pair once, plus each incident facet that has collapsed to no plane.
func (e *heldEmbedding) vertexFailures(v int) (int, error) {
	n := 0
	for _, f := range e.inc[v] {
		bad, collapsed, err := e.facetFailures(f)
		if err != nil {
			return 0, err
		}
		if collapsed {
			n++
			continue
		}
		for _, j := range bad {
			if j < f && slices.Contains(e.inc[v], j) {
				continue
			}
			n++
		}
	}
	return n, nil
}

// offenders scans the query facets and returns, in ascending order, the
// movable vertices of every failing facet and of every facet it fails
// against, and the failing query facets themselves.
func (e *heldEmbedding) offenders(query []int) ([]int, []int, error) {
	if err := e.budget.ReserveMul(uint64(len(e.h.Verts)), 2); err != nil {
		return nil, nil, err
	}
	if err := e.budget.ReserveMul(uint64(len(e.h.Tris)), 2); err != nil {
		return nil, nil, err
	}
	movable := make([]bool, len(e.h.Verts))
	vertices := make([]int, 0)
	var failing []int
	// With the memo on, a pair two query facets share is decided once, by the
	// one scanned first (facetFailuresAfter), and only the pairs the exact
	// predicates decide are stored. Storing every box-overlapping pair of the
	// pass costs a lookup each in a large memo the search asks again for few
	// of them, and a float filter decides a pair in about that time. The
	// memo-free path recomputes every pair, the reference the memo tests
	// compare against.
	var done []bool
	var earlier map[int][]int
	if e.memoOn {
		done = make([]bool, len(e.h.Tris))
	}
	for _, i := range query {
		bad, collapsed, err := e.facetFailuresAfter(i, done, earlier[i])
		if err != nil {
			return nil, nil, err
		}
		if done != nil && !collapsed {
			done[i] = true
			for _, j := range bad {
				if earlier == nil {
					earlier = map[int][]int{}
				}
				earlier[j] = append(earlier[j], i)
			}
		}
		if !collapsed && len(bad) == 0 {
			continue
		}
		failing = append(failing, i)
		e.addMovable(movable, &vertices, i)
		for _, j := range bad {
			e.addMovable(movable, &vertices, j)
		}
	}
	if err := heldSortInts(e.budget, vertices); err != nil {
		return nil, nil, err
	}
	return vertices, failing, nil
}

func (e *heldEmbedding) addMovable(movable []bool, vertices *[]int, f int) {
	for _, v := range e.h.Tris[f] {
		if e.movable(v) && !movable[v] {
			movable[v] = true
			*vertices = append(*vertices, v)
		}
	}
}

// movable reports whether the search may move v now: a Movable vertex, or a
// welded one once weldedOn is set.
func (e *heldEmbedding) movable(v int) bool {
	return e.h.Movable[v] || e.weldedOn && e.welded(v)
}

// welded reports whether h.Welded lists v as standing for several exact
// points.
func (e *heldEmbedding) welded(v int) bool {
	return v < len(e.h.Welded) && len(e.h.Welded[v]) > 1
}

// hasWelded reports whether h.Welded lists any welded vertex.
func (e *heldEmbedding) hasWelded() bool {
	for v := range e.h.Welded {
		if e.welded(v) {
			return true
		}
	}
	return false
}

// corners returns the floats improve may try for v: the corners of its exact
// point's float box, or for a welded vertex weldedFloatCorners of its exact
// points.
func (e *heldEmbedding) corners(v int) []r3.Vec {
	if e.welded(v) {
		return weldedFloatCorners(e.h.Welded[v])
	}
	return FloatBoxCorners(e.h.Exact[v])
}

// improve moves v to the corner of its exact point's float box that leaves
// the fewest failing pairs among the facets incident to v, when that is fewer
// than where v sits now; ties go to the earlier corner. A welded vertex tries
// weldedFloatCorners of its exact points instead and takes no reach move. A
// corner another held vertex occupies is skipped. Each move
// strictly lowers the mesh's count of failing pairs — only pairs touching v's
// facets change — so the search cannot cycle.
func (e *heldEmbedding) improve(v int) (bool, error) {
	orig := e.h.Verts[v]
	best, err := e.vertexFailures(v)
	if err != nil || best == 0 {
		return false, err
	}
	bestAt := orig
	usesReach := false
	// Each trial moves only v, so putting v back restores every incident
	// facet's positions, and with them the stamps they carried.
	var origGen []uint64
	if e.memoOn {
		origGen = e.stamps(v)
	}
	corners := e.corners(v)
	if err := e.budget.Reserve(uint64(len(corners)) + 6); err != nil {
		return false, err
	}
	for _, c := range corners {
		if err := e.budget.Step(); err != nil {
			return false, err
		}
		if c == orig {
			continue
		}
		if _, ok := e.taken[c]; ok {
			continue
		}
		e.setVert(v, c)
		n, err := e.vertexFailures(v)
		e.setVert(v, orig)
		if e.memoOn {
			e.restamp(v, origGen)
		}
		if err != nil {
			return false, err
		}
		if n < best {
			best, bestAt = n, c
		}
	}
	if best > 0 && e.reachOn && !e.welded(v) {
		reachAt, reachBest, err := e.improveWithinReach(v, orig, best, origGen)
		if err != nil {
			return false, err
		}
		if reachBest < best {
			bestAt = reachAt
			usesReach = true
		}
	}
	if bestAt == orig {
		return false, nil
	}
	e.setVert(v, bestAt)
	if usesReach {
		if e.reachUsed == nil {
			e.reachUsed = make(map[int]struct{})
		}
		e.reachUsed[v] = struct{}{}
	} else {
		delete(e.reachUsed, v)
	}
	return true, nil
}

// reachSteps are the fractions of Reach a reach move tries, nearest first.
var reachSteps = [...]float64{1.0 / 64, 1.0 / 16, 1.0 / 4, 1}

// improveWithinReach tries positions up to Reach from v's exact point, moving
// along the unit normals of v's facets and of the facets they fail against and
// along the coordinate axes, both senses, nearest step first. It returns the position leaving the fewest
// failing pairs among v's facets when that is fewer than best, and best
// itself with orig otherwise. A step that clears every pair ends the search:
// the nearest clean position is the one the caller charges least for.
func (e *heldEmbedding) improveWithinReach(v int, orig r3.Vec, best int, origGen []uint64) (r3.Vec, int, error) {
	facets := slices.Clone(e.inc[v])
	for _, f := range e.inc[v] {
		bad, _, err := e.facetFailures(f)
		if err != nil {
			return orig, best, err
		}
		facets = append(facets, bad...)
	}
	slices.Sort(facets)
	facets = slices.Compact(facets)
	var dirs []r3.Vec
	for _, f := range facets {
		n, ok := e.floatNorm(f).Normalize()
		if !ok {
			continue
		}
		dirs = append(dirs, n, n.Scale(-1))
	}
	// A collapsed facet has no normal, so the axes are always tried too.
	for _, u := range [...]r3.Vec{{X: 1}, {Y: 1}, {Z: 1}} {
		dirs = append(dirs, u, u.Scale(-1))
	}
	// A vertex on a flat region tries, at each step, the moves that stay in
	// it before the others; the nearest step that clears still wins
	// (agent-docs/gap-tolerance-design.md §5.1 step 3a).
	flat, region, err := e.flatRegionDirs(v, dirs)
	if err != nil {
		return orig, best, err
	}
	if region {
		dirs = flatFirst(flat, dirs)
	}
	return e.reachAlong(v, orig, best, origGen, dirs)
}

// reachAlong tries the positions at each reach step along dirs, nearest step
// first and dirs in order within a step, as improveWithinReach describes.
func (e *heldEmbedding) reachAlong(v int, orig r3.Vec, best int, origGen []uint64, dirs []r3.Vec) (r3.Vec, int, error) {
	base := e.h.Exact[v].Vec()
	bestAt := orig
	for _, step := range reachSteps {
		for _, u := range dirs {
			if err := e.budget.Step(); err != nil {
				return orig, best, err
			}
			c := base.Add(u.Scale(step * e.h.Reach))
			if c == orig {
				continue
			}
			if _, ok := e.taken[c]; ok {
				continue
			}
			e.setVert(v, c)
			n, err := e.vertexFailures(v)
			e.setVert(v, orig)
			if e.memoOn {
				e.restamp(v, origGen)
			}
			if err != nil {
				return orig, best, err
			}
			if n < best {
				best, bestAt = n, c
			}
		}
		if best == 0 {
			break
		}
	}
	return bestAt, best, nil
}

// FloatBoxCorners lists the binary64 points within an ulp of p per coordinate
// that bracket it: per coordinate the float at or below and the float at or
// above, one value when the coordinate is itself a float. Order is fixed — x
// before y before z, the lower float before the upper — so the search that
// reads it is deterministic.
func FloatBoxCorners(p proof.Xpt) []r3.Vec {
	px, py, pz := proof.XhpRat(proof.Xhp(p))
	x, y, z := floatBracket(px), floatBracket(py), floatBracket(pz)
	out := make([]r3.Vec, 0, 8)
	for _, a := range x {
		for _, b := range y {
			for _, c := range z {
				out = append(out, r3.NewVec(a, b, c))
			}
		}
	}
	return out
}

// weldedFloatCorners lists the binary64 points a welded vertex standing for ps
// may take: per coordinate every float some point's bracket holds, ascending,
// x before y before z as in FloatBoxCorners. The points round to one float, so
// each lies within half an ulp of it and every listed coordinate is within an
// ulp of that float: each point stays within two ulps per coordinate.
func weldedFloatCorners(ps []proof.Xpt) []r3.Vec {
	var floats [3][]float64
	for _, p := range ps {
		px, py, pz := proof.XhpRat(proof.Xhp(p))
		for k, r := range [3]*big.Rat{px, py, pz} {
			floats[k] = append(floats[k], floatBracket(r)...)
		}
	}
	for k := range floats {
		slices.Sort(floats[k])
		floats[k] = slices.Compact(floats[k])
	}
	out := make([]r3.Vec, 0, len(floats[0])*len(floats[1])*len(floats[2]))
	for _, a := range floats[0] {
		for _, b := range floats[1] {
			for _, c := range floats[2] {
				out = append(out, r3.NewVec(a, b, c))
			}
		}
	}
	return out
}

func floatBracket(r *big.Rat) []float64 {
	f, _ := r.Float64()
	switch polynomial.MustRatOf(f).Cmp(r) {
	case 0:
		return []float64{f}
	case -1:
		return []float64{f, math.Nextafter(f, math.Inf(1))}
	default:
		return []float64{math.Nextafter(f, math.Inf(-1)), f}
	}
}

// buildGrid registers every facet's padded box in a uniform grid sized to
// about one cell per facet. With useTree it builds a box tree over the padded
// boxes instead (treeCandidates).
func (e *heldEmbedding) buildGrid() error {
	maxAbs, maxDev := 0.0, 0.0
	for v, p := range e.h.Verts {
		if err := e.budget.Step(); err != nil {
			return err
		}
		maxAbs = math.Max(maxAbs, math.Max(math.Abs(p.X), math.Max(math.Abs(p.Y), math.Abs(p.Z))))
		if !e.movable(v) {
			continue
		}
		q := e.h.Exact[v].Vec()
		maxDev = math.Max(maxDev, math.Max(math.Abs(p.X-q.X), math.Max(math.Abs(p.Y-q.Y), math.Abs(p.Z-q.Z))))
	}
	// A corner lies within an ulp of the exact point (two of Exact[v] for a
	// welded vertex), a reach move within
	// Reach of it, and the exact point within maxDev (plus that rounding's
	// own ulp) of the first rounding, so no move leaves this pad. The pad
	// doubles because two facets can each move. A search that has not
	// turned reach moves on pads for corners alone, so a mesh the float box
	// clears is checked exactly as it is with no Reach.
	reach := 0.0
	if e.reachOn {
		reach = e.h.Reach
	}
	e.pad = 2*(maxDev+reach) + 8*proofbound.UlpOf(maxAbs)

	lo := r3.NewVec(math.Inf(1), math.Inf(1), math.Inf(1))
	hi := r3.NewVec(math.Inf(-1), math.Inf(-1), math.Inf(-1))
	var padded [][2]r3.Vec
	if e.useTree {
		padded = make([][2]r3.Vec, len(e.h.Tris))
	}
	padVec := r3.NewVec(e.pad, e.pad, e.pad)
	for i, t := range e.h.Tris {
		if e.budget.ReserveFn != nil {
			if err := e.budget.Step(); err != nil {
				return err
			}
		}
		b := TriBox(e.h.Verts, t)
		if e.memoOn {
			e.box[i] = b
			e.boxOK[i] = true
		}
		if e.useTree {
			padded[i] = [2]r3.Vec{b[0].Sub(padVec), b[1].Add(padVec)}
			continue
		}
		lo = r3.NewVec(math.Min(lo.X, b[0].X), math.Min(lo.Y, b[0].Y), math.Min(lo.Z, b[0].Z))
		hi = r3.NewVec(math.Max(hi.X, b[1].X), math.Max(hi.Y, b[1].Y), math.Max(hi.Z, b[1].Z))
	}
	if e.useTree {
		// Area splits reduce branch overlap for long, thin facets.
		tree := buildBoxTreeSplit(padded, false, true)
		e.rtree, e.cells, e.wide = &tree, nil, nil
		return nil
	}
	e.rtree = nil
	lo = lo.Sub(r3.NewVec(e.pad, e.pad, e.pad))
	hi = hi.Add(r3.NewVec(e.pad, e.pad, e.pad))
	ext := hi.Sub(lo)
	n := float64(len(e.h.Tris))
	longest := math.Max(ext.X, math.Max(ext.Y, ext.Z))
	cell := math.Cbrt(ext.X * ext.Y * ext.Z / n)
	if !(cell > 0) || math.IsInf(cell, 0) {
		cell = longest / math.Cbrt(n)
	}
	if !(cell > 0) || math.IsInf(cell, 0) {
		cell = 1
	}
	cell = math.Max(cell, longest/1024)
	dims := [3]int{}
	for k, x := range [3]float64{ext.X, ext.Y, ext.Z} {
		dims[k] = max(1, min(1024, int(math.Ceil(x/cell))))
	}
	for dims[0]*dims[1]*dims[2] > 8*len(e.h.Tris)+64 {
		cell *= 2
		for k, x := range [3]float64{ext.X, ext.Y, ext.Z} {
			dims[k] = max(1, int(math.Ceil(x/cell)))
		}
	}
	e.origin, e.cell, e.dims = lo, cell, dims
	e.wide = nil
	if err := e.budget.Reserve(uint64(dims[0] * dims[1] * dims[2])); err != nil {
		return err
	}
	e.cells = make([][]int32, dims[0]*dims[1]*dims[2])
	for i := range e.h.Tris {
		if err := e.budget.Step(); err != nil {
			return err
		}
		c0, c1 := e.cellRange(e.triBox(i))
		span := (c1[0] - c0[0] + 1) * (c1[1] - c0[1] + 1) * (c1[2] - c0[2] + 1)
		if span > heldGridCellSpan {
			if err := e.budget.Reserve(1); err != nil {
				return err
			}
			e.wide = append(e.wide, int32(i))
			continue
		}
		if err := e.budget.Reserve(uint64(span)); err != nil {
			return err
		}
		for x := c0[0]; x <= c1[0]; x++ {
			for y := c0[1]; y <= c1[1]; y++ {
				for z := c0[2]; z <= c1[2]; z++ {
					k := (x*dims[1]+y)*dims[2] + z
					e.cells[k] = append(e.cells[k], int32(i))
				}
			}
		}
	}
	return nil
}

func (e *heldEmbedding) cellOf(x float64, axis int) int {
	o := [3]float64{e.origin.X, e.origin.Y, e.origin.Z}[axis]
	c := int(math.Floor((x - o) / e.cell))
	return max(0, min(e.dims[axis]-1, c))
}

func (e *heldEmbedding) cellRange(b [2]r3.Vec) ([3]int, [3]int) {
	lo := b[0].Sub(r3.NewVec(e.pad, e.pad, e.pad))
	hi := b[1].Add(r3.NewVec(e.pad, e.pad, e.pad))
	return [3]int{e.cellOf(lo.X, 0), e.cellOf(lo.Y, 1), e.cellOf(lo.Z, 2)},
		[3]int{e.cellOf(hi.X, 0), e.cellOf(hi.Y, 1), e.cellOf(hi.Z, 2)}
}

// candidates lists, once each, the facets registered in any cell facet i's
// padded box reaches, plus every wide facet.
func (e *heldEmbedding) candidates(i int) ([]int, error) {
	if e.rtree != nil {
		return e.treeCandidates(i)
	}
	if e.stamp == nil {
		e.stamp = make([]int, len(e.h.Tris))
	}
	e.stampID++
	id := e.stampID
	// The list is reused across calls: each caller is done with it before
	// the next query.
	out := e.cands[:0]
	addWide := func(j int32) error {
		if e.budget.ReserveFn != nil {
			if err := e.budget.Step(); err != nil {
				return err
			}
		}
		if e.stamp[j] == id {
			return nil
		}
		if err := e.budget.Reserve(1); err != nil {
			return err
		}
		e.stamp[j] = id
		out = append(out, int(j))
		return nil
	}
	// The budget, grid and stamps are read into locals once; under the race
	// detector each read through e is a checked shared read, repeated here
	// per candidate. Only a budget with a record limit steps and reserves per
	// candidate; Reserve is a no-op on any other.
	budget, stamp, cells, dimY, dimZ := e.budget, e.stamp, e.cells, e.dims[1], e.dims[2]
	bounded := budget.ReserveFn != nil
	c0, c1 := e.cellRange(e.triBox(i))
	for x := c0[0]; x <= c1[0]; x++ {
		for y := c0[1]; y <= c1[1]; y++ {
			for z := c0[2]; z <= c1[2]; z++ {
				if err := e.scanStep(); err != nil {
					return nil, err
				}
				for _, j := range cells[(x*dimY+y)*dimZ+z] {
					if bounded {
						if err := budget.Step(); err != nil {
							return nil, err
						}
					}
					if stamp[j] == id {
						continue
					}
					if bounded {
						if err := budget.Reserve(1); err != nil {
							return nil, err
						}
					}
					stamp[j] = id
					out = append(out, int(j))
				}
			}
		}
	}
	for _, j := range e.wide {
		if err := addWide(j); err != nil {
			return nil, err
		}
	}
	e.cands = out
	return out, nil
}

// ExactRigidImage is the exact image of p under the linear part b followed by
// the translation t, every product and sum taken in rationals: the point a
// float evaluation of the motion only approximates.
func ExactRigidImage(b r3.Basis, t, p r3.Vec) proof.Xpt {
	coord := func(ex, ey, ez, tc float64) *big.Rat {
		s := proof.MulRat(new(big.Rat), polynomial.MustRatOf(ex), polynomial.MustRatOf(p.X))
		proof.AddRat(s, s, proof.MulRat(new(big.Rat), polynomial.MustRatOf(ey), polynomial.MustRatOf(p.Y)))
		proof.AddRat(s, s, proof.MulRat(new(big.Rat), polynomial.MustRatOf(ez), polynomial.MustRatOf(p.Z)))
		return proof.AddRat(s, s, polynomial.MustRatOf(tc))
	}
	x := coord(b.EX.X, b.EY.X, b.EZ.X, t.X)
	y := coord(b.EX.Y, b.EY.Y, b.EZ.Y, t.Y)
	z := coord(b.EX.Z, b.EY.Z, b.EZ.Z, t.Z)
	return proof.XptFromRats(x, y, z)
}

// serialClean is parallelClean's first scan on the calling goroutine over the
// grid: each box-overlapping pair involving a query facet is decided once,
// without the pair memo. A pair of two query facets is decided when the lower
// index is scanned: whenever two facets' boxes meet, the grid lists each for
// the other (both register in and query the cells their padded boxes reach,
// and a wide facet is listed for every query), a pair whose boxes do not meet
// is embedded, and pairEmbedded is symmetric (HeldPairsAsymmetric is empty),
// so skipping it from the higher index misses nothing. A failing pair or a
// collapsed facet reports false and sends the caller through the ordered
// repair scan.
func (e *heldEmbedding) serialClean(query []int, queryFacet []bool) (bool, error) {
	for _, i := range query {
		if !e.facetOpenFloat(i) {
			if zeroXpt(e.normal(i)) {
				return false, nil
			}
		}
		cands, err := e.candidates(i)
		if err != nil {
			return false, err
		}
		// pairEmbedded with facet i's box read once: nothing moves during
		// this scan, so every call would read the same box.
		budget, box := e.budget, e.triBox(i)
		for _, j := range cands {
			if err := budget.Step(); err != nil {
				return false, err
			}
			if j == i || j < i && queryFacet[j] {
				continue
			}
			if !BoxesOverlap(box, e.triBox(j)) {
				continue
			}
			if !e.pairEmbeddedOverlapping(i, j) {
				return false, nil
			}
		}
	}
	return true, nil
}

// heldSeed is the outcome of a complete first scan that found failures: the
// pairs (i, j) that failed, with i a query facet, and the query facets that
// have collapsed to no plane.
type heldSeed struct {
	pairs     [][2]int
	collapsed []int
}

// seededOffenders returns what offenders(query) returns, built from e.seed
// instead of another scan of every query facet. The first scan decided every
// box-overlapping pair with a query facet once, at the positions offenders
// would read, and pairEmbedded is symmetric, so which side decided a pair does
// not matter. offenders sorts its vertices and lists failing facets in query
// order, so the order in which pairs were found does not matter either.
func (e *heldEmbedding) seededOffenders(query []int) ([]int, []int, error) {
	queryFacet := make([]bool, len(e.h.Tris))
	for _, i := range query {
		queryFacet[i] = true
	}
	fail := make([]bool, len(e.h.Tris))
	movable := make([]bool, len(e.h.Verts))
	vertices := make([]int, 0)
	for _, i := range e.seed.collapsed {
		fail[i] = true
	}
	for _, p := range e.seed.pairs {
		for k, f := range p {
			if queryFacet[f] {
				fail[f] = true
				e.addMovable(movable, &vertices, p[1-k])
			}
		}
	}
	var failing []int
	for _, i := range query {
		if fail[i] {
			failing = append(failing, i)
			e.addMovable(movable, &vertices, i)
		}
	}
	if err := heldSortInts(e.budget, vertices); err != nil {
		return nil, nil, err
	}
	return vertices, failing, nil
}

// heldSortInts counts every comparison on bounded paths and keeps the existing
// binary path's sorting unchanged.
func heldSortInts(budget *proofbound.WorkBudget, values []int) error {
	if budget.ReserveFn == nil {
		slices.Sort(values)
		return nil
	}
	for i := 1; i < len(values); i++ {
		for j := i; j > 0; j-- {
			if err := budget.Step(); err != nil {
				return err
			}
			if values[j] >= values[j-1] {
				break
			}
			values[j], values[j-1] = values[j-1], values[j]
		}
	}
	return nil
}
