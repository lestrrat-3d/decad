package boolshift

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// EarlierMove bounds how far earlier gap shifts moved the sources of a rebuilt Union's second operand, and the
// volume those moves swept (agent-docs/prism-boolean-design.md Part R, "Shifted-Union rebuild").
type EarlierMove struct{ Distance, Volume float64 }

type earlierMoveKey struct{}

// WithEarlierMove returns ctx carrying move for the one Union evaluated under it.
func WithEarlierMove(ctx context.Context, move EarlierMove) context.Context {
	return context.WithValue(ctx, earlierMoveKey{}, move)
}

// EarlierMoveOf returns the move ctx carries, zero when it carries none.
func EarlierMoveOf(ctx context.Context) EarlierMove {
	move, _ := ctx.Value(earlierMoveKey{}).(EarlierMove)
	return move
}

// Charge widens the bounds of charged, ShiftOperandMesh's own charged copy, by e. The wider mesh bound drops the
// copy's planar record (topo.Mesh.Planar), which does not cover e.
func (e EarlierMove) Charge(charged *topo.Mesh) {
	for i, b := range charged.VertexBound {
		charged.VertexBound[i] = proofbound.AbsSumUpper(b, e.Distance)
	}
	for f, b := range charged.FaceBound {
		charged.FaceBound[f] = proofbound.AbsSumUpper(b, e.Distance)
	}
	charged.Bound = proofbound.AbsSumUpper(charged.Bound, e.Distance)
	charged.CoordBound = proofbound.AbsSumUpper(charged.CoordBound, e.Distance)
	charged.VolSymDiff = proofbound.AbsSumUpper(charged.VolSymDiff, e.Volume)
}
