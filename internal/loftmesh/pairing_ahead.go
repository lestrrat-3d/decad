package loftmesh

import (
	"reflect"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/orderedwork"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/splinebezier"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// aheadCell is one free-form pair's station chain, walked before PairRecords
// reached the pair. spent and reconstruction are what the walk charged each
// record's counters.
type aheadCell struct {
	cell           FreeformCell
	spent          [2]uint64
	reconstruction [2]uint64
	ok             bool
}

// aheadPair is one free-form pair, named by its loop and segment, with its two
// walks and, once its batch has run, its cell.
type aheadPair struct {
	loop, seg int
	w0, w1    survey2d.SegmentWalk
	// identical says both records hold the pair bit for bit, so one walk of w0
	// serves both, as in selfFreeformCell.
	identical bool
	cell      aheadCell
}

// aheadWalks walks the free-form pairs of two records on several goroutines,
// one batch at a time, while PairRecords goes through all pairs in record
// order.
//
// A batch starts only when PairRecords reaches the batch's first pair, so every
// earlier pair, of any kind, has been admitted by then. A batch holds at most
// one pair per worker. A refused loft therefore costs at most one more walk per
// worker than its serial build, and none when it refuses before the first
// batch.
//
// A walk that succeeds does not depend on the allowance it was given, as long
// as its cells and its charges fit: the allowance only refuses. So PairRecords
// can take a cell here for the one it would have walked itself, after
// aheadCell.take has found that it fits. Every pair that failed, or was not
// walked, holds no cell, and PairRecords walks it itself.
type aheadWalks struct {
	pairs   []aheadPair // the pairs worth walking ahead, in record order
	workers int
	at      int          // the first of pairs that PairRecords has not reached
	walked  int          // the first of pairs that no batch has covered
	poll    func() error // reports a cancelled build; nil when it cannot be
	stopped bool         // poll has failed, so no further batch starts
}

// newAheadWalks collects the pairs of loops0 and loops1 to walk ahead. It walks
// none of them, and returns nil when there is nothing to gain.
func newAheadWalks(loops0, loops1 []sectionrecord.LoopRecord, offsets []int,
	walks0, walks1 [][]survey2d.SegmentWalk, work0, work1 *freeform.FreeformWork, poll func() error) *aheadWalks {
	if work0 == nil || work1 == nil || work0 == work1 {
		return nil
	}
	var pairs []aheadPair
	for i := range loops0 {
		n := len(loops0[i].Segments)
		for j := range n {
			k := (j + offsets[i]) % n
			w0, w1 := walks0[i][j], walks1[i][k]
			if w0.Kind != survey2d.WalkFreeform || w1.Kind != survey2d.WalkFreeform {
				continue
			}
			pairs = append(pairs, aheadPair{loop: i, seg: j, w0: w0, w1: w1,
				identical: identicalPair(loops0[i].Segments[j], loops1[i].Segments[k], w0, w1)})
		}
	}
	workers := orderedwork.EachWorkers(len(pairs), 2)
	if workers < 2 {
		return nil
	}
	return &aheadWalks{pairs: pairs, workers: workers, poll: poll}
}

// take returns the cell of the pair at loop and seg and charges its walk to
// work0 and work1. It reports false, having charged nothing, when the pair has
// no cell that fits; the caller then walks the pair itself. The caller asks for
// its free-form pairs in record order.
func (a *aheadWalks) take(loop, seg int, target float64, maxCells int,
	work0, work1 *freeform.FreeformWork) (FreeformCell, bool) {
	if a == nil || a.at == len(a.pairs) || a.pairs[a.at].loop != loop || a.pairs[a.at].seg != seg {
		return FreeformCell{}, false
	}
	if a.at == a.walked {
		a.walkBatch(target, maxCells, *work0, *work1)
	}
	pair := &a.pairs[a.at]
	a.at++
	return pair.cell.take(maxCells, work0, work1)
}

// walkBatch walks the next pairs, at most one per worker, each on its own
// copies of the counters and under the whole of maxCells. It starts no walk
// once poll has failed, or once a pair before it in the batch has.
func (a *aheadWalks) walkBatch(target float64, maxCells int, work0, work1 freeform.FreeformWork) {
	batch := a.pairs[a.walked:min(a.walked+a.workers, len(a.pairs))]
	a.walked += len(batch)
	if !a.stopped && a.poll != nil {
		a.stopped = a.poll() != nil
	}
	// The caller walks a single pair just as fast.
	if a.stopped || len(batch) < 2 {
		return
	}
	// The error only says where the batch stopped. The caller walks that pair
	// again and meets its refusal in record order.
	_, _ = orderedwork.Each(len(batch), a.workers, 1, a.poll, func(n int) error {
		pair := &batch[n]
		trial := [2]freeform.FreeformWork{work0, work1}
		var cell FreeformCell
		var err error
		if pair.identical {
			cell, err = FreeformCellPointsSelf(pair.w0, target, maxCells, &trial[0])
		} else {
			cell, err = FreeformCellPoints(pair.w0, pair.w1, target, maxCells, &trial[0], &trial[1])
		}
		if err != nil {
			return err
		}
		spent := [2]uint64{trial[0].Spent - work0.Spent, trial[1].Spent - work1.Spent}
		reconstruction := [2]uint64{
			trial[0].ReconstructionSpent - work0.ReconstructionSpent,
			trial[1].ReconstructionSpent - work1.ReconstructionSpent,
		}
		if pair.identical {
			// The two records cost the same, so each is charged the one walk.
			spent[1], reconstruction[1] = spent[0], reconstruction[0]
		}
		pair.cell = aheadCell{cell: cell, spent: spent, reconstruction: reconstruction, ok: true}
		return nil
	})
}

// identicalPair reports whether one walk serves both sides of a free-form pair:
// the two records and the two walks are the same bit for bit.
func identicalPair(seg0, seg1 sectionrecord.CurveSegment, w0, w1 survey2d.SegmentWalk) bool {
	return sectionrecord.IdenticalRecord(seg0, seg1) && sectionrecord.IdenticalRecord(w0, w1)
}

// aheadLengths computes, on several goroutines, the arc-length brackets of the
// free-form segments ValidateRecordWalks is about to walk. Its walks are thrown
// away: a walk fills freeform's process-wide bracket cache, so the walk made in
// record order reads the bracket there; that cache locks itself and keys each
// bracket on the exact controls. Each runs on a copy of a counter, so
// ValidateRecordWalks charges and refuses as it does without this.
type aheadLengths struct {
	segments []sectionrecord.CurveSegment // the segments to walk, in walk order
	workers  int
	at       int          // how many of segments the caller has reached
	walked   int          // how many of segments a batch has covered
	poll     func() error // reports a cancelled build; nil when it cannot be
	stopped  bool         // poll has failed, so no further batch starts
}

// newAheadLengths collects the free-form segments that ValidateRecordWalks
// resolves, in its order: each of loops0, then its partner in loops1 unless the
// first walk serves it. It returns nil when there is nothing to gain.
func newAheadLengths(loops0, loops1 []sectionrecord.LoopRecord, offsets []int, work0, work1 *freeform.FreeformWork, poll func() error) *aheadLengths {
	if work0 == nil || work1 == nil || work0 == work1 {
		return nil
	}
	var segments []sectionrecord.CurveSegment
	for i := range loops0 {
		n := len(loops0[i].Segments)
		for j := range n {
			seg0, seg1 := loops0[i].Segments[j], loops1[i].Segments[(j+offsets[i])%n]
			if splinebezier.IsFreeformSegment(seg0) {
				segments = append(segments, seg0)
			}
			if splinebezier.IsFreeformSegment(seg1) && !reflect.DeepEqual(seg0, seg1) {
				segments = append(segments, seg1)
			}
		}
	}
	workers := orderedwork.EachWorkers(len(segments), 2)
	if workers < 2 {
		return nil
	}
	return &aheadLengths{segments: segments, workers: workers, poll: poll}
}

// reach is called before the walk of seg on work. At the first segment of a
// batch it walks the batch, at most one segment per worker, so a refused loft
// costs at most one batch of extra walks. It starts no walk once poll has
// failed.
func (a *aheadLengths) reach(seg sectionrecord.CurveSegment, work *freeform.FreeformWork) {
	if a == nil || !splinebezier.IsFreeformSegment(seg) {
		return
	}
	a.at++
	if a.at <= a.walked {
		return
	}
	batch := a.segments[a.walked:min(a.walked+a.workers, len(a.segments))]
	a.walked += len(batch)
	if !a.stopped && a.poll != nil {
		a.stopped = a.poll() != nil
	}
	// The caller walks a single segment just as fast.
	if a.stopped || len(batch) < 2 {
		return
	}
	start := *work
	_, _ = orderedwork.Each(len(batch), a.workers, 1, a.poll, func(n int) error {
		trial := start
		// A refusal is met again, and reported, by the walk in record order.
		_, _ = boundarywalk.WalkOf(batch[n], &trial)
		return nil
	})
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
