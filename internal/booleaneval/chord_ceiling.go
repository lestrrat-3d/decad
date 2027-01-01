package booleaneval

import "context"

type chordCeilingKey struct{}

// WithChordCeiling makes a Boolean evaluated under ctx ask its operands' meshes at no more than mm, whatever its pair
// asks. The root mesher refuses a request that a held floor would raise past mm (ChordCeiling). The held-mesh checks
// the Boolean leaves read it too, so they measure the same mesh.
func WithChordCeiling(ctx context.Context, mm float64) context.Context {
	return context.WithValue(ctx, chordCeilingKey{}, mm)
}

// ChordCeiling is the ceiling ctx states.
func ChordCeiling(ctx context.Context) (float64, bool) {
	mm, ok := ctx.Value(chordCeilingKey{}).(float64)
	return mm, ok
}

// underChordCeiling is tolMM, or ctx's ceiling where that is finer.
func underChordCeiling(ctx context.Context, tolMM float64) float64 {
	if mm, ok := ChordCeiling(ctx); ok && mm > 0 && mm < tolMM {
		return mm
	}
	return tolMM
}
