// Package ctxpoll looks at a context each time a stride of work has been
// counted, so that a long loop ends soon after its caller cancels and a short one pays almost
// nothing for that.
package ctxpoll

import "context"

// Stride is the units of work between two looks at the context. What one unit is
// belongs to the loop that counts it.
const Stride = 1 << 20

// Counter counts units of work down to the next look at a context. It is not
// safe for use from several goroutines.
type Counter struct {
	ctx         context.Context //nolint:containedctx // the counter lives inside one call that was given ctx
	every, left int
	stopped     error
}

// New returns a counter that looks at ctx once every units have been counted.
// ctx MUST NOT be nil and every MUST be positive.
func New(ctx context.Context, every int) *Counter {
	return &Counter{ctx: ctx, every: every, left: every}
}

// Add counts n units. Where they complete a stride it returns ctx.Err(), as it
// is, and otherwise nil. It looks once, however many strides n holds, and drops
// the units beyond the stride: the next look is a whole stride after this one.
// A look so comes at the first call that completes a stride, not once for every
// stride of units.
func (c *Counter) Add(n int) error {
	c.left -= n
	if c.left > 0 {
		return nil
	}
	c.left = c.every
	c.stopped = c.ctx.Err()
	return c.stopped
}

// Stopped returns the error an Add has returned, or nil. A caller that wraps
// the errors of work which counts here looks at it first, so that the context's
// error is not wrapped.
func (c *Counter) Stopped() error {
	return c.stopped
}
