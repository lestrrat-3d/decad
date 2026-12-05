package topo

import (
	"context"
	"errors"
	"fmt"
	"math"
	"sync"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/denotation"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/r3"
)

type identityJournalKey struct{}

// ErrIdentityJournalCanceled signals cancellation observed under identity
// locks. The caller resolves the context error after releasing document locks.
var ErrIdentityJournalCanceled = errors.New("identity journal publication canceled")

// IdentityJournal owns publishable identities until a document operation
// commits them. Its caller holds the document's LiveMu when creating and
// publishing it, and must close it on every exit.
type IdentityJournal struct {
	mu         sync.Mutex
	queryGate  sync.RWMutex
	gateNotify sync.Mutex
	gateChange chan struct{}
	doc        *Document
	step       *Step
	checkpoint StepCheckpoint
	initial    Seeds
	current    Seeds
	err        error
	closed     bool
	released   bool
}

// BeginIdentityJournal starts a private identity source for d. The caller
// holds d.LiveMu and has already checked the operation's step gate.
func (d *Document) BeginIdentityJournal(ctx context.Context) (context.Context, *IdentityJournal, error) {
	if transientOf(ctx, d) != nil {
		return ctx, nil, fmt.Errorf("%w: query identities cannot be published", decaderr.ErrStepScope)
	}
	if identityJournalOf(ctx, d) != nil {
		return ctx, nil, fmt.Errorf("%w: nested identity journals are not supported", decaderr.ErrStepScope)
	}
	j := &IdentityJournal{doc: d, step: stepOf(ctx, d)}
	if j.step != nil {
		checkpoint, err := j.step.beginJournal()
		if err != nil {
			return ctx, nil, err
		}
		j.checkpoint = checkpoint
		if !j.checkpoint.Valid || j.checkpoint.Done || d.Run.Load() != j.step.run {
			if d.Run.Load() == j.step.run {
				j.step.run.Fail("a step changed while starting an identity journal")
			}
			j.step.EndMutation()
			return ctx, nil, fmt.Errorf("%w: the step changed while starting an identity journal", decaderr.ErrStepScope)
		}
		if j.checkpoint.Exhausted {
			j.step.EndMutation()
			return ctx, nil, fmt.Errorf("%w: the step's identity block is exhausted", decaderr.ErrStepIdentities)
		}
		j.initial = j.checkpoint.Seeds
	} else {
		if run := d.Run.Load(); run != nil {
			run.Fail("an identity journal started without its step's context")
			return ctx, nil, fmt.Errorf("%w: an identity journal needs its step's context", decaderr.ErrStepScope)
		}
		d.CounterMu.RLock()
		j.initial = Seeds{Producer: d.NextProducer, Level: d.NextLevel, Curve: d.NextCurve}
		d.CounterMu.RUnlock()
	}
	j.current = j.initial
	return context.WithValue(ctx, identityJournalKey{}, j), j, nil
}

func identityJournalOf(ctx context.Context, d *Document) *IdentityJournal {
	if ctx == nil {
		return nil
	}
	j, _ := ctx.Value(identityJournalKey{}).(*IdentityJournal)
	if j == nil || j.doc != d {
		return nil
	}
	return j
}

// Seeds returns the journal's current producer, level and curve cursors.
func (j *IdentityJournal) Seeds() Seeds {
	j.mu.Lock()
	defer j.mu.Unlock()
	return j.current
}

// Err returns the first identity failure. A stale or finished step is a
// scope failure, not an identity-block exhaustion.
func (j *IdentityJournal) Err() error {
	j.mu.Lock()
	err := j.err
	j.mu.Unlock()
	j.failActiveStepScope(err)
	return err
}

func (j *IdentityJournal) failActiveStepScope(err error) {
	if s := j.step; s != nil && errors.Is(err, decaderr.ErrStepScope) && s.run.doc.Run.Load() == s.run {
		s.run.Fail("a staged operation used an invalid step context")
	}
}

func (j *IdentityJournal) failLocked(err error) error {
	if j.err == nil {
		j.err = err
	}
	return j.err
}

// withStep locks step state before journal state. It prevents Finish or a
// competing real mint from racing a checked private mint.
func (j *IdentityJournal) withStep(ctx context.Context, fn func() error) error {
	if err := j.LockMutation(ctx); err != nil {
		return err
	}
	defer j.unlockQueryWriter()
	return j.withStepLocked(ctx, fn)
}

func (j *IdentityJournal) withStepLocked(ctx context.Context, fn func() error) error {
	if j.step != nil {
		j.step.mutationMu.Lock()
		defer j.step.mutationMu.Unlock()
	}
	j.mu.Lock()
	defer j.mu.Unlock()
	if j.err != nil {
		return j.err
	}
	if ctx != nil && ctx.Err() != nil {
		return j.failLocked(ctx.Err())
	}
	if j.closed {
		return j.failLocked(fmt.Errorf("%w: an identity journal is closed", decaderr.ErrStepScope))
	}
	if s := j.step; s != nil {
		if s.run.doc.Run.Load() != s.run || s.done.Load() {
			return j.failLocked(fmt.Errorf("%w: the step is no longer active", decaderr.ErrStepScope))
		}
		if s.generation != j.checkpoint.Generation || s.pending != 1 || s.exhausted.Load() {
			s.run.Fail("a step changed during an identity journal")
			return j.failLocked(fmt.Errorf("%w: the step changed during an identity journal", decaderr.ErrStepScope))
		}
	}
	return fn()
}

func (j *IdentityJournal) exhaustLocked() error {
	if s := j.step; s != nil {
		if !s.bumpGenerationLocked() {
			return j.failLocked(fmt.Errorf("%w: a step's mutation generation is exhausted", decaderr.ErrStepScope))
		}
		s.markExhausted()
	}
	return j.failLocked(fmt.Errorf("%w: an identity journal used up its block", decaderr.ErrStepIdentities))
}

func (j *IdentityJournal) mintLevel(ctx context.Context, origin, normal r3.Vec) denotation.LevelToken {
	var token denotation.LevelToken
	_ = j.withStep(ctx, func() error {
		if int64(j.current.Level) == math.MaxInt64 || j.step != nil && int64(j.current.Level) >= j.step.levelEnd {
			return j.exhaustLocked()
		}
		j.current.Level++
		token = denotation.NewLevel(j.current.Level, origin, normal)
		return nil
	})
	return token
}

func (j *IdentityJournal) mintCurve(ctx context.Context) denotation.CurveToken {
	var token denotation.CurveToken
	_ = j.withStep(ctx, func() error {
		if int64(j.current.Curve) == math.MaxInt64 || j.step != nil && int64(j.current.Curve) >= j.step.curveEnd {
			return j.exhaustLocked()
		}
		j.current.Curve++
		token = denotation.NewCurve(j.current.Curve)
		return nil
	})
	return token
}

// AdvanceProducer reserves n producer identities in the private journal.
func (j *IdentityJournal) AdvanceProducer(ctx context.Context, n provenance.Producer) error {
	return j.withStep(ctx, func() error { return j.advanceProducerLocked(n) })
}

// LockMutation holds the staged identity and view gate for one journal
// update. UnlockMutation must follow it after all view changes are recorded.
func (j *IdentityJournal) LockMutation(ctx context.Context) error {
	if transientOf(ctx, j.doc) != nil {
		return j.recordFailure(fmt.Errorf("%w: query identities cannot enter a journal", decaderr.ErrStepScope))
	}
	if !j.lockGate(ctx.Done(), false) {
		return j.recordFailure(ctx.Err())
	}
	if err := ctx.Err(); err != nil {
		j.unlockQueryWriter()
		return j.recordFailure(err)
	}
	j.mu.Lock()
	closed := j.closed
	j.mu.Unlock()
	if closed {
		j.unlockQueryWriter()
		return j.recordFailure(fmt.Errorf("%w: an identity journal is closed", decaderr.ErrStepScope))
	}
	return nil
}

func (j *IdentityJournal) recordFailure(err error) error {
	j.mu.Lock()
	defer j.mu.Unlock()
	return j.failLocked(err)
}

// UnlockMutation releases the gate held by LockMutation.
func (j *IdentityJournal) UnlockMutation() { j.unlockQueryWriter() }

// AdvanceProducerLocked reserves producers while the caller holds the staged
// view gate acquired by LockMutation.
func (j *IdentityJournal) AdvanceProducerLocked(ctx context.Context, n provenance.Producer) error {
	return j.withStepLocked(ctx, func() error { return j.advanceProducerLocked(n) })
}

func (j *IdentityJournal) advanceProducerLocked(n provenance.Producer) error {
	cur := int64(j.current.Producer)
	if n < 0 || int64(n) > math.MaxInt64-cur || j.step != nil && int64(n) > j.step.producerEnd-cur {
		return j.exhaustLocked()
	}
	j.current.Producer += n
	return nil
}

// LockPublication waits for staged queries without holding LiveMu. False
// means done closed before the publication lock was acquired.
func (j *IdentityJournal) LockPublication(done <-chan struct{}) bool {
	return j.lockGate(done, false)
}

// lockGate waits without holding any document or identity lock. A notification
// accompanies every release, so checking again under gateNotify avoids lost wakes.
func (j *IdentityJournal) lockGate(done <-chan struct{}, read bool) bool {
	try := j.queryGate.TryLock
	if read {
		try = j.queryGate.TryRLock
	}
	for {
		if identityJournalCanceled(done) {
			return false
		}
		if try() {
			return true
		}
		j.gateNotify.Lock()
		if try() {
			j.gateNotify.Unlock()
			return true
		}
		if j.gateChange == nil {
			j.gateChange = make(chan struct{})
		}
		changed := j.gateChange
		j.gateNotify.Unlock()
		select {
		case <-done:
			return false
		case <-changed:
		}
	}
}

// UnlockPublication releases a publication lock.
func (j *IdentityJournal) UnlockPublication() { j.unlockQueryWriter() }

func (j *IdentityJournal) unlockQueryWriter() {
	j.queryGate.Unlock()
	j.notifyGateChange()
}

func (j *IdentityJournal) releaseQuery() {
	j.queryGate.RUnlock()
	j.notifyGateChange()
}

func (j *IdentityJournal) notifyGateChange() {
	j.gateNotify.Lock()
	if j.gateChange != nil {
		close(j.gateChange)
		j.gateChange = nil
	}
	j.gateNotify.Unlock()
}

// Publish applies a prepared, infallible document journal and its identities
// under the identity lock. The caller holds the publication lock and LiveMu
// and has completed every other fallible check before invoking Publish.
func (j *IdentityJournal) Publish(done <-chan struct{}, apply func()) error {
	if j.step == nil {
		j.doc.CounterMu.Lock()
		defer j.doc.CounterMu.Unlock()
		j.mu.Lock()
		defer j.mu.Unlock()
		if j.err != nil {
			return j.err
		}
		if run := j.doc.Run.Load(); run != nil {
			run.Fail("an identity journal published without its step's context")
			return j.failLocked(fmt.Errorf("%w: an identity journal needs its step's context", decaderr.ErrStepScope))
		}
		if j.closed || j.initial != (Seeds{
			Producer: j.doc.NextProducer, Level: j.doc.NextLevel, Curve: j.doc.NextCurve,
		}) {
			return j.failLocked(fmt.Errorf("%w: document identity state changed", decaderr.ErrStepScope))
		}
		if identityJournalCanceled(done) {
			return ErrIdentityJournalCanceled
		}
		apply()
		j.doc.publishJournalSeeds(j.current)
		j.closed = true
		return nil
	}
	// Publication polls done inside the step lock; it has no context value.
	err := j.withStepLocked(context.TODO(), func() error {
		s := j.step
		if identityJournalCanceled(done) {
			return ErrIdentityJournalCanceled
		}
		if s.generation >= math.MaxUint64-1 {
			s.run.Fail("a step's mutation generation is exhausted")
			return j.failLocked(fmt.Errorf("%w: a step's mutation generation is exhausted", decaderr.ErrStepScope))
		}
		if !s.bumpGenerationLocked() {
			return j.failLocked(fmt.Errorf("%w: a step's mutation generation is exhausted", decaderr.ErrStepScope))
		}
		apply()
		s.producer.Store(int64(j.current.Producer))
		s.level.Store(int64(j.current.Level))
		s.curve.Store(int64(j.current.Curve))
		j.closed = true
		return nil
	})
	j.failActiveStepScope(err)
	return err
}

func identityJournalCanceled(done <-chan struct{}) bool {
	select {
	case <-done:
		return true
	default:
		return false
	}
}

// Close discards an unpublished journal and releases its step reservation.
func (j *IdentityJournal) Close() {
	j.mu.Lock()
	if j.released {
		j.mu.Unlock()
		return
	}
	j.closed = true
	j.released = true
	j.mu.Unlock()
	if j.step != nil {
		j.step.EndMutation()
	}
}
