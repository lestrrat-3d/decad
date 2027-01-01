package booleaneval

import "context"

type chordCeilingKey struct{}

// WithChordCeiling makes a Boolean evaluated under ctx chord its operands at no more than mm, whatever its pair asks.
// It only ever makes a mesh finer. The held-mesh checks the Boolean leaves read it too, so they measure the same mesh.
func WithChordCeiling(ctx context.Context, mm float64) context.Context {
	return context.WithValue(ctx, chordCeilingKey{}, mm)
}

// underChordCeiling is tolMM, or ctx's ceiling where that is finer.
func underChordCeiling(ctx context.Context, tolMM float64) float64 {
	if mm, ok := ctx.Value(chordCeilingKey{}).(float64); ok && mm > 0 && mm < tolMM {
		return mm
	}
	return tolMM
}
