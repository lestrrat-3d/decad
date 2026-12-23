// Package heldproof lets a sibling package (parts, dynamics) ask whether the
// checks a body carries have passed, without running one. The root package
// installs Reader and Gate when it loads. It adds no public API.
package heldproof

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
)

// Reader answers topo.HeldChecksPassed for a *decad.Body. Any other value
// reads as not passed. The root package sets it once at load time.
var Reader func(ctx context.Context, body any) (bool, error)

// Gate answers topo.RequireHeldChecksPassed for *decad.Body values, and refuses
// any other value. The root package sets it once at load time.
var Gate func(ctx context.Context, bodies ...any) error

// Require refuses until every check each body carries has passed: with the
// first refusal a verification has found, else with ErrUnsupported while a
// check is unrun. It runs none. A call that has no undecided form to return asks it
// about every body it reads, before it states anything about one. Before the root
// package has installed Gate it refuses.
func Require(ctx context.Context, bodies ...any) error {
	if Gate == nil {
		return fmt.Errorf("%w: no held-check gate is installed", decaderr.ErrUnsupported)
	}
	return Gate(ctx, bodies...)
}

// Passed reports whether every check body carries has passed. The error is the
// first refusal a verification has found; false with a nil error means that a
// check is unrun. It runs none. Before the root package has installed Reader it
// reports false, so no reader states a proof.
func Passed(ctx context.Context, body any) (bool, error) {
	if Reader == nil {
		return false, nil
	}
	return Reader(ctx, body)
}
