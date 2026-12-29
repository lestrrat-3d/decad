package topo

import (
	"context"
	"sync/atomic"
)

// A direct read is a mesh a caller asked for by Body.Tessellate. It may be admitted past the facet-pair and facet
// ceilings where a mesher proves it another way (agent-docs/tessellation-design.md §3). A modeling operation and a
// verification read their operands without the mark and keep the ceilings, which is what chords an operand coarser.

type directReadKey struct{}

// directRead records whether one build, or a build around it, took an admission only a direct read has.
type directRead struct {
	used  atomic.Bool
	outer *directRead
}

// WithDirectRead returns the context of a mesh a caller asked for.
func WithDirectRead(ctx context.Context) context.Context {
	return context.WithValue(ctx, directReadKey{}, new(directRead))
}

// DirectRead reports whether ctx reads a mesh a caller asked for, outside every modeling operation.
func DirectRead(ctx context.Context) bool {
	_, ok := ctx.Value(directReadKey{}).(*directRead)
	return ok && !AssumesChecks(ctx)
}

// WithDirectBuild returns the context one mesh is built under. used reports whether MarkDirectAdmission was called
// during that build.
func WithDirectBuild(ctx context.Context) (context.Context, func() bool) {
	outer, ok := ctx.Value(directReadKey{}).(*directRead)
	if !ok {
		return ctx, func() bool { return false }
	}
	own := &directRead{outer: outer}
	return context.WithValue(ctx, directReadKey{}, own), own.used.Load
}

// MarkDirectAdmission records that the mesh being built rests on an admission only a direct read has.
func MarkDirectAdmission(ctx context.Context) {
	d, _ := ctx.Value(directReadKey{}).(*directRead)
	for ; d != nil; d = d.outer {
		d.used.Store(true)
	}
}
