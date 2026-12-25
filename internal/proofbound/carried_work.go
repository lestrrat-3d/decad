package proofbound

import "context"

type carriedWorkKey struct{}

// WithWork returns a context whose holder's own budget the passes below also count on. Only a pass whose work grows faster
// than its input reads it (CarriedWork); a caller charges the others by their size. Its functions must be safe for use from
// several goroutines.
func WithWork(ctx context.Context, work *WorkBudget) context.Context {
	return context.WithValue(ctx, carriedWorkKey{}, work)
}

// CarriedWork is the budget WithWork put in ctx, or nil.
func CarriedWork(ctx context.Context) *WorkBudget {
	work, _ := ctx.Value(carriedWorkKey{}).(*WorkBudget)
	return work
}
