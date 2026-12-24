package meshbool

import (
	"context"
	"errors"
	"math"
	"runtime"
	"sync"
	"sync/atomic"

	"github.com/lestrrat-3d/decad/internal/orderedwork"
)

var ErrContactBatchStop = errors.New("decad: contact batch stopped")

type ContactWorkerContextKey struct{}

// WithContactWorkers sets how many workers each contact batch under ctx
// runs on. Keeping the worker count in the call context lets concurrent
// boolean calls choose different caps without mutating package state: tests
// and benchmarks pick a cap, and Verify's parallel pair pool runs every
// boolean inside its pairs on one worker. The count never changes a result.
func WithContactWorkers(ctx context.Context, workers int) context.Context {
	if workers < 1 {
		workers = 1
	}
	return context.WithValue(ctx, ContactWorkerContextKey{}, workers)
}

func ContactWorkers(ctx context.Context) int {
	if workers, ok := ctx.Value(ContactWorkerContextKey{}).(int); ok && workers > 0 {
		return workers
	}
	return defaultContactBatchWorkers()
}

// defaultContactBatchWorkers caps per-boolean contact classification at the
// measured saturation point. Verify uses DefaultContactWorkers for its outer
// pair pool and sets each nested boolean to one worker, so the two limits stay
// independent.
func defaultContactBatchWorkers() int {
	workers := runtime.GOMAXPROCS(0)
	if workers < 1 {
		return 1
	}
	if workers > 4 {
		return 4
	}
	return workers
}

// ContactPair names one facet pair in the order the producer discovered it.
// The pair order is part of the boolean evaluator's determinism contract: the
// batch executor may complete work out of order, but it never changes the
// order in which the caller observes contacts or errors.
type ContactPair struct {
	I int
	J int
}

// ContactBatchResult is one pair's slot. Measured and Far are set only by
// NearContactRunner(slack), for a ContactNone pair: Far is
// TriTriDistanceExceeds of the pair's two facets and slack, which proves the
// facets farther apart than slack. A memo hit reaches ConsumeResult with
// Measured false.
type ContactBatchResult struct {
	Contact  TriContact
	Err      error
	Measured bool
	Far      bool
}

// ContactBatchRunner is injectable so internal tests can force arbitrary
// completion order without changing the production executor. The runner must
// fill every result slot in input order; the production runner writes by slot
// while workers finish in any order.
type ContactBatchRunner func(context.Context, *BoolMesh, *BoolMesh, []ContactPair, []ContactBatchResult, int) error

// ContactBatchExecutor collects one ordered batch of candidate pairs. Memo
// reads happen while the producer adds candidates, and memo writes happen in
// flush after all worker results are complete. The production runner prepares
// cached float normals before starting workers. Workers therefore only read
// immutable mesh data and write their own result slot.
type ContactBatchExecutor struct {
	NoMemoStore  bool
	NoMemoLookup bool
	// SkipEmpty keeps Consume from being called for a pair that does not touch.
	// Replay budgets charge this struct's size, so it shares the flags' word.
	SkipEmpty bool
	Ctx       context.Context //nolint:containedctx // one call-scoped cancellation source for this short-lived executor.
	Ma        *BoolMesh
	Mb        *BoolMesh
	Memo      *ContactMemo
	Workers   int
	Limit     int
	Run       ContactBatchRunner
	Consume   func(ContactPair, TriContact) error
	// ConsumeResult, when set, replaces Consume and also receives the slot the
	// runner filled. A memo hit arrives as ContactBatchResult{Contact: c}.
	ConsumeResult   func(ContactPair, ContactBatchResult) error
	Batch           []ContactBatchEntry
	Misses          []ContactPair
	Results         []ContactBatchResult
	memoHits        []TriContact
	initialCapacity int
}

type ContactBatchEntry struct {
	Pair ContactPair
	// HitIndex selects the cached contact for a memo hit. Misses use -1.
	HitIndex int
}

func NewContactBatchExecutor(ctx context.Context, ma, mb *BoolMesh, memo *ContactMemo, workers int, consume func(ContactPair, TriContact) error) *ContactBatchExecutor {
	if workers < 1 {
		workers = 1
	}
	return &ContactBatchExecutor{
		Ctx:             ctx,
		Ma:              ma,
		Mb:              mb,
		Memo:            memo,
		Workers:         workers,
		Limit:           ContactBatchSize,
		Run:             RunContactBatch,
		Consume:         consume,
		initialCapacity: ContactBatchSize,
	}
}

// ContactBatchSize bounds both queued work and result storage. A single batch
// is in flight, so an ordered error can cause at most this many extra
// classifications after its position has been reached by a worker.
const ContactBatchSize = 256

const contactBatchInitialCapacity = 16

// contactPollInterval is how many pairs a scan adds, separates or reads back
// between two looks at its context. An executor without SkipEmpty looks at each
// pair it adds or reads back, which the narrowed near-contact gather mirrors.
const contactPollInterval = 32

// add records one candidate in discovery order. A memo hit remains in the
// ordered batch so a cached result cannot leapfrog an earlier uncached pair.
func (e *ContactBatchExecutor) Add(i, j int) error {
	if !e.SkipEmpty || len(e.Batch)%contactPollInterval == 0 {
		if err := e.Ctx.Err(); err != nil {
			return err
		}
	}
	pair := ContactPair{I: i, J: j}
	entry := ContactBatchEntry{Pair: pair, HitIndex: -1}
	if !e.NoMemoLookup {
		if contact, ok := e.Memo.Lookup(i, j); ok {
			entry.HitIndex = len(e.memoHits)
			e.memoHits = append(e.memoHits, contact)
		}
	}
	if e.Batch == nil {
		e.Batch = make([]ContactBatchEntry, 0, e.initialCapacity)
	}
	e.Batch = append(e.Batch, entry)
	if len(e.Batch) < e.Limit {
		return nil
	}
	return e.Flush()
}

func (e *ContactBatchExecutor) Flush() error {
	if len(e.Batch) == 0 {
		return nil
	}
	missCount := 0
	for _, entry := range e.Batch {
		if entry.HitIndex < 0 {
			missCount++
		}
	}
	if cap(e.Misses) < missCount {
		e.Misses = make([]ContactPair, 0, max(e.initialCapacity, missCount))
	} else {
		e.Misses = e.Misses[:0]
	}
	for _, entry := range e.Batch {
		if entry.HitIndex < 0 {
			e.Misses = append(e.Misses, entry.Pair)
		}
	}
	if cap(e.Results) < len(e.Misses) {
		e.Results = make([]ContactBatchResult, len(e.Misses), max(e.initialCapacity, len(e.Misses)))
	} else {
		e.Results = e.Results[:len(e.Misses)]
	}
	if err := e.Run(e.Ctx, e.Ma, e.Mb, e.Misses, e.Results, e.Workers); err != nil {
		e.resetBatch()
		return err
	}
	miss := 0
	// Most pairs do not touch. Where nobody reads such a pair, its result is not
	// copied out of its slot.
	skipEmpty := e.SkipEmpty && e.ConsumeResult == nil && (e.NoMemoStore || e.Memo.SkipEmpty)
	for i, entry := range e.Batch {
		if !e.SkipEmpty || i%contactPollInterval == 0 {
			if err := e.Ctx.Err(); err != nil {
				e.resetBatch()
				return err
			}
		}
		if skipEmpty && entry.HitIndex < 0 {
			if r := &e.Results[miss]; r.Contact.Kind == ContactNone && r.Err == nil {
				miss++
				continue
			}
		}
		var contact TriContact
		var result ContactBatchResult
		if entry.HitIndex >= 0 {
			contact = e.memoHits[entry.HitIndex]
			result = ContactBatchResult{Contact: contact}
		} else {
			result = e.Results[miss]
			miss++
			if result.Err != nil {
				e.resetBatch()
				return result.Err
			}
			contact = result.Contact
			if !e.NoMemoStore {
				e.Memo.Store(entry.Pair.I, entry.Pair.J, contact)
			}
		}
		if e.ConsumeResult != nil {
			if err := e.ConsumeResult(entry.Pair, result); err != nil {
				e.resetBatch()
				return err
			}
		} else if e.Consume != nil && (!e.SkipEmpty || contact.Kind != ContactNone) {
			if err := e.Consume(entry.Pair, contact); err != nil {
				e.resetBatch()
				return err
			}
		}
	}
	e.resetBatch()
	return e.Ctx.Err()
}

func (e *ContactBatchExecutor) resetBatch() {
	e.Batch = e.Batch[:0]
	clear(e.memoHits)
	e.memoHits = e.memoHits[:0]
}

func (e *ContactBatchExecutor) Done() error {
	if err := e.Flush(); err != nil {
		return err
	}
	return e.Ctx.Err()
}

// DefaultContactWorkers uses the process's measured parallelism and caps it
// at the largest worker count used by the evaluator's benchmark matrix. Verify
// uses this limit for its outer pair pool and keeps nested boolean batches
// serial, avoiding nested parallelism.
func DefaultContactWorkers() int {
	workers := runtime.GOMAXPROCS(0)
	if workers < 1 {
		return 1
	}
	if workers > 12 {
		return 12
	}
	return workers
}

// RunContactBatch executes one bounded batch. The producer never submits a
// second batch until this function returns, and each worker writes only its
// indexed result slot. The caller merges those slots in input order.
//
// Most pairs of a dense scan fall to the float axes of contactPairSeparated,
// which cost less than handing a pair to a worker. The calling goroutine tries
// them on every pair, and the workers classify only the pairs that remain.
func RunContactBatch(ctx context.Context, ma, mb *BoolMesh, pairs []ContactPair, results []ContactBatchResult, workers int) error {
	var axis separatingAxis
	var held [ContactBatchSize]int32
	left := held[:0]
	for slot, pair := range pairs {
		if slot%contactPollInterval == 0 {
			if err := ctx.Err(); err != nil {
				return err
			}
		}
		if contactPairSeparated(ma, mb, pair, &axis) {
			results[slot] = ContactBatchResult{Contact: TriContact{EdgeA: -1, EdgeB: -1}}
			continue
		}
		ma.PrepareFloatNormal(pair.I)
		mb.PrepareFloatNormal(pair.J)
		left = append(left, int32(slot))
	}
	return runContactSlots(ctx, len(left), workers, func(i int, _ *separatingAxis) {
		slot := left[i]
		results[slot] = classifyContactPair(ma, mb, pairs[slot])
	})
}

// NearContactRunner is RunContactBatch, except a worker that classifies a
// ContactNone pair also decides TriTriDistanceExceeds of its two facets and
// slack and stores that in the pair's slot, so GatherNearContacts does
// not measure on its single producer goroutine. The answer is the same
// function of the same facet corners and slack the producer would pass, and
// the slots are still read in order.
func NearContactRunner(slack float64) ContactBatchRunner { return nearRunner(slack, false) }

// nearRunner is NearContactRunner. kindOnly leaves the points and the angle of
// a touching pair out of its contact (ContactMemo.KindOnly).
func nearRunner(slack float64, kindOnly bool) ContactBatchRunner {
	classify := func(ma, mb *BoolMesh, pair ContactPair, axis *separatingAxis) ContactBatchResult {
		return classifyNearPair(ma, mb, pair, slack, axis, kindOnly)
	}
	return func(ctx context.Context, ma, mb *BoolMesh, pairs []ContactPair, results []ContactBatchResult, workers int) error {
		return runContactBatch(ctx, ma, mb, pairs, results, workers, classify)
	}
}

// contactClassifier fills one pair's slot from prepared, read-only meshes.
// axis is the calling goroutine's own, carried from its previous pair.
type contactClassifier func(ma, mb *BoolMesh, pair ContactPair, axis *separatingAxis) ContactBatchResult

func runContactBatch(ctx context.Context, ma, mb *BoolMesh, pairs []ContactPair, results []ContactBatchResult, workers int, classify contactClassifier) error {
	if len(pairs) == 0 {
		return ctx.Err()
	}
	for i, pair := range pairs {
		if i%64 == 0 {
			if err := ctx.Err(); err != nil {
				return err
			}
		}
		// The scan adds one facet's pairs together.
		if i == 0 || pair.I != pairs[i-1].I {
			ma.PrepareFloatNormal(pair.I)
		}
		mb.PrepareFloatNormal(pair.J)
	}
	return runContactSlots(ctx, len(pairs), workers, func(slot int, axis *separatingAxis) {
		results[slot] = classify(ma, mb, pairs[slot], axis)
	})
}

// contactChunk is how many slots a worker claims per atomic operation.
const contactChunk = 8

// runContactSlots calls fill once for each slot below n, on up to workers
// goroutines or on the calling one alone. axis is the goroutine's own, carried
// from its previous slot.
func runContactSlots(ctx context.Context, n, workers int, fill func(slot int, axis *separatingAxis)) error {
	// More workers than chunks would find nothing to claim.
	workers = min(workers, (n+contactChunk-1)/contactChunk)
	// Several booleans can classify contacts at once. Share the package-wide
	// worker budget so each call does not start its full cap independently.
	workers, reserved := orderedwork.ReserveWorkers(workers)
	if reserved != 0 {
		defer orderedwork.ReleaseWorkers(reserved)
	}
	if workers <= 1 {
		var axis separatingAxis
		for slot := range n {
			if slot%64 == 0 {
				if err := ctx.Err(); err != nil {
					return err
				}
			}
			fill(slot, &axis)
		}
		return ctx.Err()
	}
	// Workers check cancellation before each claim's slots.
	var next atomic.Int64
	var wg sync.WaitGroup
	wg.Add(workers)
	for range workers {
		go func() {
			defer wg.Done()
			var axis separatingAxis
			for {
				start := int(next.Add(contactChunk)) - contactChunk
				if start >= n || ctx.Err() != nil {
					return
				}
				for slot := start; slot < min(start+contactChunk, n); slot++ {
					fill(slot, &axis)
				}
			}
		}()
	}
	wg.Wait()
	return ctx.Err()
}

// contactPairSeparated reports whether float axes prove that a prepared facet
// pair does not touch. A true answer means the pair is ContactNone: a prepared
// operand holds only facets of nonzero area at their exact float corners
// (heldFloatLift), and axisGapExceeds proves a gap between the projections of
// the two closed facets for any finite direction, whichever pair it came from.
// A false answer decides nothing. last carries the edge axis that separated an
// earlier pair, since pairs classified in turn are usually separated by the
// same one.
func contactPairSeparated(ma, mb *BoolMesh, pair ContactPair, last *separatingAxis) bool {
	if !ma.heldFloatLift || !mb.heldFloatLift {
		return false
	}
	ta, tb := last.corners(ma, pair.I), TriCorners(mb, pair.J)
	m, ok := triPairScale(ta, tb)
	if !ok {
		return false
	}
	thr := m*0x1p-26 + 0x1p-199 // triTriDistanceFloatDecision's threshold at slack zero
	if axisGapExceeds(last.n, ta, tb, m, thr) {
		return true
	}
	na, nb := triNormal(ta), triNormal(tb)
	if axisGapExceeds(na, ta, tb, m, thr) || axisGapExceeds(nb, ta, tb, m, thr) {
		return true
	}
	n, ok := edgeAxisAbove(ta, tb, na, nb, m, thr)
	if ok {
		last.n = n
	}
	return ok
}

// classifyContactPair classifies one prepared facet pair, as
// TriTriClassifyPrepared does.
func classifyContactPair(ma, mb *BoolMesh, pair ContactPair) ContactBatchResult {
	contact, err := TriTriClassifyCore(
		TriCorners(ma, pair.I),
		TriCorners(mb, pair.J),
		XtriCorners(ma, pair.I),
		XtriCorners(mb, pair.J),
		ma.Norms[pair.I], mb.Norms[pair.J],
		nil, nil, nil, nil, true,
		ma.Fnorms[pair.I], mb.Fnorms[pair.J], true,
	)
	return ContactBatchResult{Contact: contact, Err: err}
}

// classifyContactKind is classifyContactPair's kind alone: the contact it
// returns has no points, boundary, edge or angle record.
func classifyContactKind(ma, mb *BoolMesh, pair ContactPair) ContactBatchResult {
	span, _, err := triTriSpanWithFilter(
		TriCorners(ma, pair.I),
		TriCorners(mb, pair.J),
		XtriCorners(ma, pair.I),
		XtriCorners(mb, pair.J),
		ma.Norms[pair.I], mb.Norms[pair.J],
		nil, nil, nil, nil, true,
		ma.Fnorms[pair.I], mb.Fnorms[pair.J], true, false, true,
	)
	return ContactBatchResult{Contact: TriContact{Kind: span.Kind, Coplanar: span.Coplanar, EdgeA: -1, EdgeB: -1}, Err: err}
}

// classifyNearContactPair measures a ContactNone pair against slack. A float
// certificate on the exact held corners can establish both answers at once.
// axis is triTriDistanceFloatDecision's carried direction; nil carries none.
func classifyNearContactPair(ma, mb *BoolMesh, pair ContactPair, slack float64, axis *separatingAxis) ContactBatchResult {
	return classifyNearPair(ma, mb, pair, slack, axis, false)
}

// classifyNearPair is classifyNearContactPair, reading a touching pair's kind
// alone (classifyContactKind) where kindOnly is set.
func classifyNearPair(ma, mb *BoolMesh, pair ContactPair, slack float64, axis *separatingAxis, kindOnly bool) ContactBatchResult {
	var floatDone, needsExact bool
	if ma.heldFloatLift && mb.heldFloatLift && slack >= 0 && slack <= math.MaxFloat64 {
		ta, tb := TriCorners(ma, pair.I), TriCorners(mb, pair.J)
		if m, ok := triPairScale(ta, tb); ok {
			far, exact := triTriDistanceFloatDecision(ta, tb, m, slack, axis)
			if far {
				// Strict separation gives the classifier's empty contact.
				return ContactBatchResult{Contact: TriContact{EdgeA: -1, EdgeB: -1}, Measured: true, Far: true}
			}
			floatDone, needsExact = true, exact
		}
	}
	classify := classifyContactPair
	if kindOnly {
		classify = classifyContactKind
	}
	result := classify(ma, mb, pair)
	if result.Err != nil || result.Contact.Kind != ContactNone {
		return result
	}
	result.Measured = true
	if !floatDone {
		result.Far = TriTriDistanceExceeds(TriCorners(ma, pair.I), TriCorners(mb, pair.J), slack)
	} else if needsExact {
		result.Far = triDistanceExactAbove(TriCorners(ma, pair.I), TriCorners(mb, pair.J), slack)
	}
	return result
}
