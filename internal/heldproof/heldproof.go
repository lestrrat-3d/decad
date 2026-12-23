// Package heldproof lets a sibling package (parts) ask whether the checks a
// body carries have passed, without running one. The root package installs
// Reader when it loads. It adds no public API.
package heldproof

import "context"

// Reader answers topo.HeldChecksPassed for a *decad.Body. Any other value
// reads as not passed. The root package sets it once at load time.
var Reader func(ctx context.Context, body any) (bool, error)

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
