package loftmesh

import (
	"errors"
	"sync/atomic"

	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/orderedwork"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// errAheadStop ends walkFreeformAhead's loop. No caller sees it.
var errAheadStop = errors.New("decad: free-form pairs walked ahead stopped")

// aheadCell is one free-form pair's station chain, walked before PairRecords
// reached the pair. spent and reconstruction are what the walk charged each
// record's counters.
type aheadCell struct {
	cell           FreeformCell
	spent          [2]uint64
	reconstruction [2]uint64
	ok             bool
}

// aheadPair names a pair by its loop and segment, with its two walks.
type aheadPair struct {
	loop, seg int
	w0, w1    survey2d.SegmentWalk
}

// walkFreeformAhead walks the free-form pairs of loops0 and loops1 on several
// goroutines and returns their cells by loop and segment, or nil when there is
// nothing to gain. It charges copies of the counters, never work0 or work1.
//
// A walk that succeeds does not depend on the allowance it was given, as long
// as its cells and its charges fit: maxCells and the ceilings only refuse. So
// PairRecords can take a cell here for the one it would have walked itself,
// after take has found that it fits. Every pair that failed, or was not
// reached, stays absent, and PairRecords walks it in record order.
//
// Pairs start in record order, and none starts once the finished ones have
// charged more than a counter had left or used more than the station
// allowance. A refused loft therefore costs at most one more walk per worker
// than its serial build.
func walkFreeformAhead(loops0, loops1 []sectionrecord.LoopRecord, offsets []int,
	walks0, walks1 [][]survey2d.SegmentWalk, target float64, maxExtra int,
	work0, work1 *freeform.FreeformWork) [][]aheadCell {
	if work0 == nil || work1 == nil || work0 == work1 {
		return nil
	}
	var todo []aheadPair
	for i := range loops0 {
		n := len(loops0[i].Segments)
		for j := range n {
			k := (j + offsets[i]) % n
			w0, w1 := walks0[i][j], walks1[i][k]
			// An identical pair is walked once for both records (selfFreeformCell).
			if w0.Kind != survey2d.WalkFreeform || w1.Kind != survey2d.WalkFreeform ||
				sectionrecord.IdenticalRecord(loops0[i].Segments[j], loops1[i].Segments[k]) {
				continue
			}
			todo = append(todo, aheadPair{loop: i, seg: j, w0: w0, w1: w1})
		}
	}
	workers := orderedwork.EachWorkers(len(todo), 2)
	if workers < 2 {
		return nil
	}
	cells := make([][]aheadCell, len(loops0))
	for i := range loops0 {
		cells[i] = make([]aheadCell, len(loops0[i].Segments))
	}
	start := [2]freeform.FreeformWork{*work0, *work1}
	var spent, reconstruction [2]atomic.Uint64
	var extra atomic.Int64
	// The loop's error only says where it stopped.
	_, _ = orderedwork.Each(len(todo), workers, 1, nil, func(n int) error {
		if extra.Load() > int64(maxExtra) {
			return errAheadStop
		}
		for side := range start {
			if start[side].Spent+spent[side].Load() > start[side].WorkLimit() ||
				start[side].ReconstructionSpent+reconstruction[side].Load() > start[side].ReconstructionBudget() {
				return errAheadStop
			}
		}
		pair := todo[n]
		trial := start
		cell, err := FreeformCellPoints(pair.w0, pair.w1, target, 1+maxExtra, &trial[0], &trial[1])
		if err != nil {
			return err
		}
		out := &cells[pair.loop][pair.seg]
		for side := range trial {
			out.spent[side] = trial[side].Spent - start[side].Spent
			out.reconstruction[side] = trial[side].ReconstructionSpent - start[side].ReconstructionSpent
			spent[side].Add(out.spent[side])
			reconstruction[side].Add(out.reconstruction[side])
		}
		extra.Add(int64(len(cell.Stations0) - 1))
		out.cell, out.ok = cell, true
		return nil
	})
	return cells
}

// take charges a's walk to work0 and work1 and returns its cell. It reports
// false, having charged nothing, when a holds no cell, or when the cell or its
// charges do not fit what is left; the caller then walks the pair itself and
// meets the refusal where a walk in record order does.
func (a *aheadCell) take(maxCells int, work0, work1 *freeform.FreeformWork) (FreeformCell, bool) {
	if !a.ok || len(a.cell.Stations0) > maxCells {
		return FreeformCell{}, false
	}
	trial := [2]freeform.FreeformWork{*work0, *work1}
	for side := range trial {
		if err := trial[side].Step(a.spent[side]); err != nil {
			return FreeformCell{}, false
		}
		if n := a.reconstruction[side]; n != 0 {
			if err := trial[side].ReconstructionStep(n); err != nil {
				return FreeformCell{}, false
			}
		}
	}
	*work0, *work1 = trial[0], trial[1]
	return a.cell, true
}
