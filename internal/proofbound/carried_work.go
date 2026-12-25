package proofbound

import (
	"context"
	"slices"
)

type carriedWorkKey struct{}

// WithWork returns a context whose holder's own budget every pass below also counts on: NewWorkBudget pays its steps from
// it, and a pass that keeps no such counter reads it with CarriedWork. Its functions must be safe for use from several
// goroutines. A nil work ends what an outer call carries. What outlives the attempt, such as a kept answer or a build that
// is put off, must run without it.
func WithWork(ctx context.Context, work *WorkBudget) context.Context {
	if work == nil && CarriedWork(ctx) == nil {
		return ctx
	}
	return context.WithValue(ctx, carriedWorkKey{}, work)
}

// CarriedWork is the budget WithWork put in ctx, or nil.
func CarriedWork(ctx context.Context) *WorkBudget {
	work, _ := ctx.Value(carriedWorkKey{}).(*WorkBudget)
	return work
}

// SortWithin is slices.SortFunc that takes a step of budget before each comparison and stops at its first error, with s in
// any order. compare must not panic.
func SortWithin[E any](budget *WorkBudget, s []E, compare func(a, b E) int) (err error) {
	type stopped struct{}
	defer func() {
		if value := recover(); value != nil && value != (stopped{}) {
			panic(value)
		}
	}()
	slices.SortFunc(s, func(a, b E) int {
		if err = budget.Step(); err != nil {
			panic(stopped{})
		}
		return compare(a, b)
	})
	return nil
}
