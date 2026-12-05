package proofbound

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/r3"
)

// PerturbedTriangleAreaAllowReplay computes the ordinary allowance under the
// caller's shared replay budget. ctx and budget must be non-nil.
func PerturbedTriangleAreaAllowReplay(ctx context.Context, budget *ReplayBudget, a, b, c r3.Vec, delta float64) (float64, error) {
	if budget == nil {
		return 0, decaderr.ErrUnsupported
	}
	if err := budget.SpendWork(ctx, 256); err != nil {
		return 0, err
	}
	return PerturbedTriangleAreaAllow(a, b, c, delta), nil
}
