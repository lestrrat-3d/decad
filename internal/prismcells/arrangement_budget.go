package prismcells

import (
	"context"
	"errors"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/sketch"
)

// MaxBudgetedArrangementSegments is BudgetedSceneLimit's segment cap, 256
// whole circles. It bounds building the scene; the arrangement's own cost is
// ArrangementBudget's to bound.
const MaxBudgetedArrangementSegments = 16 * MaxArrangementSegments

// The totals one ArrangementBudget allows, as sketch charges them
// (agent-docs/prism-boolean-design.md §10 states what they cost).
const (
	maxArrangementWork    = 1 << 34
	maxArrangementRecords = 1 << 25
	maxArrangementBytes   = 1 << 31
)

// ArrangementBudget bounds the arrangements of every scene of one build that
// CircleSceneLimit would refuse. The scenes share it, so many large ones stop
// where one too large would. It must not be used from two goroutines.
type ArrangementBudget struct {
	work, records, bytes uint64 // what is left
}

// NewArrangementBudget is a budget with the whole allowance left.
func NewArrangementBudget() *ArrangementBudget {
	return &ArrangementBudget{work: maxArrangementWork, records: maxArrangementRecords, bytes: maxArrangementBytes}
}

// ProfileLimits states what is left as the limits of sketch's next call.
func (b *ArrangementBudget) ProfileLimits() (work, records, bytes uint64) {
	return b.work, b.records, b.bytes
}

// Charge takes one charge of sketch's off what is left.
func (b *ArrangementBudget) Charge(work, records, bytes uint64) error {
	if work > b.work || records > b.records || bytes > b.bytes {
		return sketch.ErrProfileBudgetExceeded
	}
	b.work, b.records, b.bytes = b.work-work, b.records-records, b.bytes-bytes
	return nil
}

// BatchProfileCharges lets sketch charge in fewer, larger steps: Charge only
// compares plain totals, whatever the size or order of the charges.
func (b *ArrangementBudget) BatchProfileCharges() bool { return true }

// Profiles arranges s. A scene within CircleSceneLimit is arranged by
// sketch's uncharged call, which returns the same regions in about half the
// time. A larger one is charged, stops soon after ctx is done, and refuses with a
// *WorkLimitError where the budget runs out. Where ctx carries a budget, any scene
// pays that one instead (ArrangeScene).
func (b *ArrangementBudget) Profiles(ctx context.Context, s *sketch.Sketch) ([]*sketch.Profile, error) {
	if proofbound.CarriedWork(ctx) != nil || CheckSceneWithinLimit(s, CircleSceneLimit) == nil {
		return ArrangeScene(ctx, s)
	}
	profiles, err := s.ProfilesContext(ctx, b)
	if err == nil {
		return profiles, nil
	}
	if ctxErr := ctx.Err(); ctxErr != nil {
		return nil, ctxErr
	}
	if !errors.Is(err, sketch.ErrProfileBudgetExceeded) {
		return nil, fmt.Errorf("%w: the scene's arrangement failed: %w", decaderr.ErrUnsupported, err)
	}
	return nil, WithWorkLimit(fmt.Errorf("%w: the scene's arrangement needs more than this evaluator's work budget: %w",
		decaderr.ErrUnsupported, err), SketchSceneSegments(s))
}

// CellProfiles is the package's CellProfiles under this budget.
func (b *ArrangementBudget) CellProfiles(ctx context.Context, budget *proofbound.WorkBudget, s *sketch.Sketch) ([]*sketch.Profile, error) {
	profiles, err := b.Profiles(ctx, s)
	if err != nil {
		return nil, err
	}
	return splitCells(budget, profiles)
}
