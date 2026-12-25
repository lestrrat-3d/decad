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

// DefersBuild reports whether an operation under ctx may leave part of its build to a later reader. It may not inside a
// build step, a private document or an identity journal, whose counters end with the call.
func (d *Document) DefersBuild(ctx context.Context) bool {
	return d.Run.Load() == nil && transientOf(ctx, d) == nil && identityJournalOf(ctx, d) == nil
}
