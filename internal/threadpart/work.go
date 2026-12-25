package threadpart

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// The most a direct attempt may do before the caller cuts the thread instead (agent-docs/thread-surface-design.md §4). A
// shell with the most facets fits in both.
const (
	maxWork    = 1 << 28 // facets, corners, sides, origins and comparisons read
	maxRecords = 1 << 26 // facets, corners and entries of lists stored, whether or not they are still held
	workPoll   = 1 << 12 // units of work between two looks at the context
)

const errWork = declined("the thread needs too much work")

// NewWork is the budget of one attempt, for the caller's own passes and for Build. It is not safe for use from several
// goroutines. It returns the context's error, or one that says the work ran out.
func NewWork(ctx context.Context) *proofbound.WorkBudget {
	work, records, poll := uint64(maxWork), uint64(maxRecords), uint64(0)
	spend := func(n uint64) error {
		if n > work {
			return errWork
		}
		work -= n
		if poll += n; poll < workPoll {
			return nil
		}
		poll = 0
		return ctx.Err()
	}
	return &proofbound.WorkBudget{StepFn: func() error { return spend(1) }, SpendWorkFn: spend, ErrFn: ctx.Err,
		ReserveFn: func(n uint64) error {
			if n > records {
				return errWork
			}
			records -= n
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
