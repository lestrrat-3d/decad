package proofbound

import (
	"context"
	"sync"
)

type memoKey struct{}

// WithMemo returns a context that carries a new, empty memo of proof readings,
// for one operation. NewWorkBudget puts it on the budget. A reading that takes
// an answer from it compares its whole input first.
func WithMemo(ctx context.Context) context.Context {
	return context.WithValue(ctx, memoKey{}, &sync.Map{})
}

func carriedMemo(ctx context.Context) *sync.Map {
	m, _ := ctx.Value(memoKey{}).(*sync.Map)
	return m
}
