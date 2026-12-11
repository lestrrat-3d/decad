package freeform

import "context"

type spanMemoKey struct{}
type spanMemo map[[2]*RatPoint]spanProof
type spanProof struct {
	sign  FreeformConvexitySign
	polls int
}

// WithSpanConvexityMemo shares only the given immutable controls within one
// serial evaluator. The first and last addresses identify the full slice.
func WithSpanConvexityMemo(ctx context.Context, spans []BezierSpan) context.Context {
	memo := make(spanMemo, len(spans))
	for _, span := range spans {
		if len(span) != 0 {
			memo[[2]*RatPoint{&span[0], &span[len(span)-1]}] = spanProof{}
		}
	}
	return context.WithValue(ctx, spanMemoKey{}, memo)
}

func (memo spanMemo) prove(ctx context.Context, key [2]*RatPoint, span BezierSpan, proof spanProof) (FreeformConvexitySign, error) {
	if proof.polls > 0 {
		for range proof.polls {
			if err := ctx.Err(); err != nil {
				return 0, err
			}
		}
		return proof.sign, nil
	}
	counted := spanProofPolls{Context: ctx}
	sign, err := proveSpanConvexity(&counted, span) //nolint:contextcheck // counted inherits ctx and forwards every poll.
	if err == nil {
		memo[key] = spanProof{sign, counted.calls}
	}
	return sign, err
}

type spanProofPolls struct {
	context.Context //nolint:containedctx // Delegate cancellation, deadlines and values to the active caller.
	calls           int
}

func (p *spanProofPolls) Err() error {
	p.calls++
	return p.Context.Err()
}
