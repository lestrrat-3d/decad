package topo

import (
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/denotation"
	"github.com/lestrrat-3d/decad/internal/provenance"
)

// StepCheckpoint records the step state against which an unpublished
// operation can check for intervening mutations. Generation never rewinds.
type StepCheckpoint struct {
	Generation uint64
	Pending    uint64
	Seeds      Seeds
	Done       bool
	Exhausted  bool
	Valid      bool
}

// Checkpoint reads one consistent identity and lifecycle state of s.
func (s *Step) Checkpoint() StepCheckpoint {
	s.mutationMu.Lock()
	defer s.mutationMu.Unlock()
	return s.checkpointLocked()
}

func (s *Step) checkpointLocked() StepCheckpoint {
	return StepCheckpoint{
		Generation: s.generation,
		Pending:    s.pending,
		Seeds: Seeds{
			Producer: provenance.Producer(s.producer.Load()),
			Level:    denotation.LevelID(s.level.Load()),
			Curve:    denotation.CurveID(s.curve.Load()),
		},
		Done:      s.done.Load(),
		Exhausted: s.exhausted.Load(),
		Valid:     s.generation < math.MaxUint64,
	}
}

// BeginMutation marks an operation before it advances an identity or waits
// to publish. Same-step operations must not overlap.
func (s *Step) BeginMutation() error {
	return s.beginMutation(true)
}

// BeginRestore reserves a rollback before it waits for the document lock.
// A restore from an ended run is a silent no-op.
func (s *Step) BeginRestore() bool {
	return s.beginMutation(false) == nil
}

func (s *Step) beginMutation(failStale bool) error {
	s.mutationMu.Lock()
	defer s.mutationMu.Unlock()
	return s.beginMutationLocked(failStale)
}

// beginJournal snapshots the generation in the same critical section as its
// reservation, so a competing start cannot be absorbed into the checkpoint.
func (s *Step) beginJournal() (StepCheckpoint, error) {
	s.mutationMu.Lock()
	defer s.mutationMu.Unlock()
	if err := s.beginMutationLocked(false); err != nil {
		return StepCheckpoint{}, err
	}
	return s.checkpointLocked(), nil
}

func (s *Step) beginMutationLocked(failStale bool) error {
	if s.run.doc.Run.Load() != s.run {
		if failStale {
			s.run.Fail("a step's context was used after its step finished")
		}
		return fmt.Errorf("%w: the step is no longer active", decaderr.ErrStepScope)
	}
	if s.done.Load() {
		s.run.Fail("a step's context was used after its step finished")
		return fmt.Errorf("%w: the step is no longer active", decaderr.ErrStepScope)
	}
	if s.pending != 0 {
		s.bumpGenerationLocked()
		s.run.Fail("two operations of one step overlapped")
		return fmt.Errorf("%w: two operations of one step overlapped", decaderr.ErrStepScope)
	}
	if !s.bumpGenerationLocked() {
		return fmt.Errorf("%w: a step's mutation generation is exhausted", decaderr.ErrStepScope)
	}
	s.pending++
	return nil
}

// EndMutation closes a successful BeginMutation after publication or failure.
func (s *Step) EndMutation() {
	s.mutationMu.Lock()
	defer s.mutationMu.Unlock()
	if s.pending == 0 {
		s.run.Fail("a step mutation ended without starting")
		return
	}
	s.bumpGenerationLocked()
	s.pending--
}

// bumpGenerationLocked keeps an exhausted generation invalid forever.
func (s *Step) bumpGenerationLocked() bool {
	if s.generation == math.MaxUint64 {
		s.run.Fail("a step's mutation generation is exhausted")
		return false
	}
	s.generation++
	return true
}
