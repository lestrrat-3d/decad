// Package closedstep bridges authenticated private source data to the STEP writer: complete surfaces, and the
// exact body that a mesh stands for.
package closedstep

import (
	"context"

	"github.com/lestrrat-3d/r3"
)

// Coverage contains call-local complete-surface data. It is exactly represented unless Placed, where a move
// rounded it and it lies within Gap millimetres of the exact surface.
type Coverage struct {
	Center          r3.Vec
	Radius          float64
	Axis, Reference r3.Vec
	Major, Minor    float64
	Ring            bool
	Placed          bool
	Gap             float64
}

// Reader is installed by the root package to authenticate private source data.
var Reader func(context.Context, any, any) (Coverage, bool, error)

// Read authenticates a complete surface, or declines when no reader is installed.
func Read(ctx context.Context, body, face any) (Coverage, bool, error) {
	if err := ctx.Err(); err != nil {
		return Coverage{}, false, err
	}
	if Reader == nil {
		return Coverage{}, false, nil
	}
	return Reader(ctx, body, face)
}

// StandInReader is installed by the root package. It gives the exact body that the writer writes in place of one
// whose own shape is a mesh, both as *decad.Body.
var StandInReader func(context.Context, any) (any, bool, error)

// StandIn gives the body to write in place of body, or declines.
func StandIn(ctx context.Context, body any) (any, bool, error) {
	if err := ctx.Err(); err != nil {
		return nil, false, err
	}
	if StandInReader == nil {
		return nil, false, nil
	}
	return StandInReader(ctx, body)
}
