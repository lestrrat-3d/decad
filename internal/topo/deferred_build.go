package topo

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/provenance"
)

type producerPinKey struct{}

// WithProducer returns the context of a build that an operation put off. The build takes the identities the operation
// reserved, from next on, and none of the document's.
func WithProducer(ctx context.Context, next provenance.Producer) context.Context {
	return context.WithValue(ctx, producerPinKey{}, next)
}

// DefersBuild reports whether an operation under ctx may leave part of its build to a later reader. It may not in a
// private document or an identity journal, whose counters end with the call. Inside a build step it may: the build put
// off takes only the producers the step reserved for it, and mints no level or curve (agent-docs/steps-design.md).
func (d *Document) DefersBuild(ctx context.Context) bool {
	if transientOf(ctx, d) != nil || identityJournalOf(ctx, d) != nil {
		return false
	}
	s := stepOf(ctx, d)
	return d.Run.Load() == nil || s != nil && !s.Done()
}
