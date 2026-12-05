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
		if err := j.step.BeginMutation(); err != nil {
			return ctx, nil, err
		}
		j.checkpoint = j.step.Checkpoint()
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
	defer j.mu.Unlock()
	return j.err
}

func (j *IdentityJournal) failLocked(err error) error {
	if j.err == nil {
		j.err = err
	}
	return j.err
}

// withStep locks step state before journal state. It prevents Finish or a
// competing real mint from racing a checked private mint.
func (j *IdentityJournal) withStep(fn func() error) error {
	if j.step != nil {
		j.step.mutationMu.Lock()
		defer j.step.mutationMu.Unlock()
	}
	j.mu.Lock()
	defer j.mu.Unlock()
	if j.err != nil {
		return j.err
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

func (j *IdentityJournal) mintLevel(origin, normal r3.Vec) denotation.LevelToken {
	var token denotation.LevelToken
	_ = j.withStep(func() error {
		if int64(j.current.Level) == math.MaxInt64 || j.step != nil && int64(j.current.Level) >= j.step.levelEnd {
			return j.exhaustLocked()
		}
		j.current.Level++
		token = denotation.NewLevel(j.current.Level, origin, normal)
		return nil
	})
	return token
}

func (j *IdentityJournal) mintCurve() denotation.CurveToken {
	var token denotation.CurveToken
	_ = j.withStep(func() error {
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
func (j *IdentityJournal) AdvanceProducer(n provenance.Producer) error {
	return j.withStep(func() error {
		cur := int64(j.current.Producer)
		if n < 0 || int64(n) > math.MaxInt64-cur || j.step != nil && int64(n) > j.step.producerEnd-cur {
			return j.exhaustLocked()
		}
		j.current.Producer += n
		return nil
	})
}

// Publish applies a prepared, infallible document journal and its identities
// under the identity lock. The caller holds LiveMu and has completed every
// other fallible check before invoking Publish.
func (j *IdentityJournal) Publish(done <-chan struct{}, apply func()) error {
	if j.step == nil {
		j.doc.CounterMu.Lock()
		defer j.doc.CounterMu.Unlock()
		j.mu.Lock()
		defer j.mu.Unlock()
		if j.err != nil {
			return j.err
		}
		if j.closed || j.doc.Run.Load() != nil || j.initial != (Seeds{
			Producer: j.doc.NextProducer, Level: j.doc.NextLevel, Curve: j.doc.NextCurve,
		}) {
			return j.failLocked(fmt.Errorf("%w: document identity state changed", decaderr.ErrStepScope))
		}
		if identityJournalCanceled(done) {
			return ErrIdentityJournalCanceled
		}
		apply()
		j.doc.NextProducer, j.doc.NextLevel, j.doc.NextCurve = j.current.Producer, j.current.Level, j.current.Curve
		j.closed = true
		return nil
	}
	return j.withStep(func() error {
		s := j.step
		if identityJournalCanceled(done) {
			return ErrIdentityJournalCanceled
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
