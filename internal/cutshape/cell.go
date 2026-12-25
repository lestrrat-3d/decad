// Package cutshape holds what a body with two shapes needs beside them (agent-docs/thread-surface-design.md §2, §7). Such
// a body holds a mesh built directly. A second shape, its cut, is built by the first operation that reads it.
package cutshape

import (
	"context"
	"sync"
	"sync/atomic"
)

// Cell holds a value that the first caller to need it builds. The zero Cell is empty. It is safe for concurrent use.
type Cell[T any] struct {
	mu       sync.Mutex
	building chan struct{} // closed when the running build ends
	built    atomic.Pointer[T]
}

// Load is the value, or nil before a build has succeeded. It never waits.
func (c *Cell[T]) Load() *T { return c.built.Load() }

// Get is the value. One caller builds it under its own ctx, and the others wait for it or for theirs. A build that fails
// publishes nothing and gives that caller its error, and one of the others then builds again. build must return a value
// or an error, and must not call Get on the same Cell.
func (c *Cell[T]) Get(ctx context.Context, build func(context.Context) (*T, error)) (*T, error) {
	for {
		if v := c.built.Load(); v != nil {
			return v, nil
		}
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		c.mu.Lock()
		if c.built.Load() != nil {
			c.mu.Unlock()
			continue
		}
		if wait := c.building; wait != nil {
			c.mu.Unlock()
			select {
			case <-wait:
			case <-ctx.Done():
				return nil, ctx.Err()
			}
			continue
		}
		done := make(chan struct{})
		c.building = done
		c.mu.Unlock()
		return c.fill(ctx, done, build)
	}
}

// fill runs one build and wakes the callers that wait for it, also where build panics.
func (c *Cell[T]) fill(ctx context.Context, done chan struct{}, build func(context.Context) (*T, error)) (*T, error) {
	var v *T
	defer func() {
		c.mu.Lock()
		if v != nil {
			c.built.Store(v)
		}
		c.building = nil
		c.mu.Unlock()
		close(done)
	}()
	made, err := build(ctx)
	if err != nil {
		return nil, err
	}
	v = made
	return v, nil
}

// values is a context that ends as one context does and holds another's values.
type values struct {
	context.Context //nolint:containedctx // the caller's, for its end

	from context.Context //nolint:containedctx // the values
}

func (c values) Value(key any) any { return c.from.Value(key) }

// WithValuesOf is ctx with the values of from in place of its own. A build put off by one call runs with that call's
// values and ends with the caller that needs it.
func WithValuesOf(ctx, from context.Context) context.Context { return values{Context: ctx, from: from} }
