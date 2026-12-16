package meshslice

import (
	"cmp"
	"context"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/edgetable"
)

// edgeKey names a mesh edge by its vertex indices, smaller first, so both
// triangles that share the edge name it the same way.
type edgeKey [2]int

func keyOf(a, b int) edgeKey {
	if a > b {
		a, b = b, a
	}
	return edgeKey{a, b}
}

func compareKeys(a, b edgeKey) int {
	if c := cmp.Compare(a[0], b[0]); c != 0 {
		return c
	}
	return cmp.Compare(a[1], b[1])
}

type segment struct{ from, to edgeKey }

// chainer collects the segments of one cut in triangle order and joins them
// into closed loops. The zero value is ready to use.
type chainer struct {
	segments []segment
	// starts holds, for the first settled segments, each one's index by the
	// edge it starts on. Its hash differs from call to call; no answer reads
	// its order.
	starts  *edgetable.Table
	settled int
	// next holds, after chain, the index of the segment each segment runs into.
	next []int
}

// loop is one closed chain: the index of the segment with the smallest
// starting edge, and the number of segments.
type loop struct{ first, size int }

// settle enters the segments added since the last call into starts, and
// refuses an edge that starts two segments as ErrOpen. A slicer MUST call it
// before each poll of its context and after the last triangle: the refusal
// then comes after the same polls as one at the triangle itself.
func (c *chainer) settle() error {
	if c.settled == len(c.segments) {
		return nil
	}
	if c.starts == nil {
		c.starts = edgetable.New(len(c.segments))
	}
	for i, s := range c.segments[c.settled:] {
		at := c.settled + i
		c.starts.Set(s.from[0], s.from[1], at)
		if c.starts.Len() == at {
			return fmt.Errorf("%w: an edge starts two segments", ErrOpen)
		}
	}
	c.settled = len(c.segments)
	return nil
}

// chain joins the settled segments into closed loops. Each loop starts at its
// smallest edge key and the loops are sorted by that key, so the result does
// not depend on the order of the triangles. A segment that ends on an edge no
// segment leaves is ErrOpen. chain polls ctx once every 4096 segments.
func (c *chainer) chain(ctx context.Context) ([]loop, error) {
	c.next = make([]int, len(c.segments))
	// waiting marks the segments some other one runs into. If each is run into
	// once, every segment lies on a closed loop.
	waiting := make([]bool, len(c.segments))
	for i, s := range c.segments {
		to, ok := c.starts.Get(s.to[0], s.to[1])
		if !ok || waiting[to] {
			return nil, c.looseEnd(ctx)
		}
		c.next[i] = to
		waiting[to] = true
	}
	var loops []loop
	steps := 0
	for i := range c.segments {
		if !waiting[i] {
			continue
		}
		l := loop{first: i}
		for at := i; waiting[at]; at = c.next[at] {
			if steps%4096 == 0 {
				if err := ctx.Err(); err != nil {
					return nil, err
				}
			}
			steps++
			waiting[at] = false
			l.size++
			if compareKeys(c.segments[at].from, c.segments[l.first].from) < 0 {
				l.first = at
			}
		}
		loops = append(loops, l)
	}
	slices.SortFunc(loops, func(a, b loop) int {
		return compareKeys(c.segments[a.first].from, c.segments[b.first].from)
	})
	return loops, nil
}

// looseEnd reports a cut that does not close. It walks the segments from the
// smallest unused edge key on, as if joining them, so a canceled context and
// the open outline are found in an order that does not depend on the triangles.
func (c *chainer) looseEnd(ctx context.Context) error {
	order := make([]int, len(c.segments))
	for i := range order {
		order[i] = i
	}
	slices.SortFunc(order, func(a, b int) int {
		return compareKeys(c.segments[a].from, c.segments[b].from)
	})
	used := make([]bool, len(c.segments))
	steps := 0
walk:
	for _, start := range order {
		if used[start] {
			continue
		}
		at, ok := start, true
		for {
			if steps%4096 == 0 {
				if err := ctx.Err(); err != nil {
					return err
				}
			}
			steps++
			if !ok || used[at] {
				break walk
			}
			used[at] = true
			to := c.segments[at].to
			if at, ok = c.starts.Get(to[0], to[1]); ok && at == start {
				break
			}
		}
	}
	return fmt.Errorf("%w: an outline stops at an edge no segment leaves", ErrOpen)
}

// keys returns the edge keys of each loop in segment order.
func (c *chainer) keys(loops []loop) [][]edgeKey {
	out := make([][]edgeKey, len(loops))
	for i, l := range loops {
		out[i] = make([]edgeKey, l.size)
		at := l.first
		for j := range out[i] {
			out[i][j] = c.segments[at].from
			at = c.next[at]
		}
	}
	return out
}
