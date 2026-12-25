package prismcells

import (
	"context"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/sketch"
)

// CellProfiles reads arranged cells and restates split straight runs at the
// vertices that neighboring cells report on the same carrier. This gives a
// shared span the same edge key in every cell that walks it. An unresolved
// circular run declines the whole scene, returning no profiles for the caller
// to route to its mesh path.
func CellProfiles(ctx context.Context, budget *proofbound.WorkBudget, s *sketch.Sketch) ([]*sketch.Profile, error) {
	profiles, err := ArrangeScene(ctx, s)
	if err != nil {
		return nil, err
	}
	return splitCells(budget, profiles)
}

func splitCells(budget *proofbound.WorkBudget, profiles []*sketch.Profile) ([]*sketch.Profile, error) {
	split, resolved, err := SplitRuns(budget, profiles)
	if err != nil || !resolved {
		return nil, err
	}
	return split, nil
}

// ArrangeScene arranges s. Where ctx carries a budget (proofbound.WithWork), sketch's charged call pays that one before
// each part of its work, and stops soon after ctx is done or the budget is spent. It returns the same regions.
func ArrangeScene(ctx context.Context, s *sketch.Sketch) ([]*sketch.Profile, error) {
	work := proofbound.CarriedWork(ctx)
	if work == nil {
		return ProfilesContext(ctx, s.Profiles)
	}
	profiles, err := s.ProfilesContext(ctx, carriedArrangement{work})
	if err == nil {
		err = work.Err()
	}
	if ctxErr := ctx.Err(); ctxErr != nil {
		return nil, ctxErr
	}
	if err != nil {
		return nil, fmt.Errorf("%w: the scene's arrangement stopped: %w", decaderr.ErrUnsupported, err)
	}
	return profiles, nil
}

// carriedArrangement charges what sketch does to the budget of the caller.
type carriedArrangement struct{ work *proofbound.WorkBudget }

// ProfileLimits leaves the work and the records to that budget, which other passes share. It has no count of bytes.
func (carriedArrangement) ProfileLimits() (work, records, bytes uint64) {
	return math.MaxUint64, math.MaxUint64, maxArrangementBytes
}

func (c carriedArrangement) Charge(work, records, _ uint64) error {
	if err := c.work.Reserve(records); err != nil {
		return err
	}
	return c.work.SpendWork(work)
}

// BatchProfileCharges lets sketch charge in fewer, larger steps.
func (carriedArrangement) BatchProfileCharges() bool { return true }

// ProfilesContext waits for sketch's synchronous arrangement publication even
// after cancellation, so the worker cannot outlive this operation.
func ProfilesContext(ctx context.Context, profiles func() []*sketch.Profile) ([]*sketch.Profile, error) {
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	done := make(chan []*sketch.Profile)
	go func() {
		done <- profiles()
	}()
	select {
	case result := <-done:
		return result, nil
	case <-ctx.Done():
		<-done
		return nil, ctx.Err()
	}
}

// ChainsContext gives the chain publication the same cancellation rule.
func ChainsContext(ctx context.Context, chains func() []*sketch.Chain) ([]*sketch.Chain, error) {
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	done := make(chan []*sketch.Chain)
	go func() { done <- chains() }()
	select {
	case result := <-done:
		return result, nil
	case <-ctx.Done():
		<-done
		return nil, ctx.Err()
	}
}
