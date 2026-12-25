package threadpart

import (
	"context"
	"sync/atomic"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// The most a direct attempt may do before the caller cuts the thread instead (agent-docs/thread-surface-design.md §4). A
// shell with the most facets fits in both.
const (
	maxWork    = 1 << 30 // facets, corners, sides, origins and comparisons read
	maxRecords = 1 << 26 // facets, corners and entries of lists stored, whether or not they are still held
	workPoll   = 1 << 12 // units of work between two looks at the context
)

const errWork = declined("the thread needs too much work")

// NewWork is the budget of one attempt, for the caller's own passes and for Build. Its work may be spent from several
// goroutines. It returns the context's error, or one that says the work ran out.
func NewWork(ctx context.Context) *proofbound.WorkBudget {
	var work, records atomic.Uint64
	spend := func(n uint64) error {
		if n > maxWork {
			n = maxWork + 1 // no sum wraps
		}
		sum := work.Add(n)
		if sum > maxWork {
			return errWork
		}
		if sum/workPoll == (sum-n)/workPoll {
			return nil
		}
		return ctx.Err()
	}
	return &proofbound.WorkBudget{StepFn: func() error { return spend(1) }, SpendWorkFn: spend,
		ErrFn: func() error {
			if work.Load() > maxWork {
				return errWork
			}
			return ctx.Err()
		},
		ReserveFn: func(n uint64) error {
			if n > maxRecords || records.Add(n) > maxRecords {
				return errWork
			}
			return ctx.Err()
		}}
}

// take reserves n records and charges the work of filling them.
func take(work *proofbound.WorkBudget, n int) error {
	if err := work.Reserve(uint64(n)); err != nil {
		return err
	}
	return work.SpendWork(uint64(n))
}
