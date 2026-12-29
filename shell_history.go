package decad

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/boreshell"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// shellBoredBox builds the closed inward shell of a mesh Boolean result whose history is a box with cylinders cut
// through it (internal/boreshell). ok is false where that construction does not admit b. It stays in root because it
// reads Document.producers and mints and commits producer identities.
func shellBoredBox(ctx context.Context, b *Body, t float64) (*Body, bool, error) {
	if _, faceted := bodyNode(b).ReadPayload().(facetedrecord.Payload); !faceted {
		return nil, false, nil
	}
	d := documentHandle(b.n.Doc)
	base := d.producerAt(ctx)
	if base < 0 || base > producerID(math.MaxInt)-producerID(boreshell.MaxSpan) {
		return nil, false, nil
	}
	ectx, err := d.evalContext(ctx)
	if err != nil {
		return nil, false, err
	}
	n, span, ok, err := boreshell.Build(ectx, boreshell.Input{
		Body:    bodyNode(b),
		History: historySourceIn(ctx, d),
		T:       t,
		Env: func(i int) topo.Env {
			return envOf(documentNode(d), base+producerID(i))
		},
		Hooks:    booleanHooks(booleanConfig{}),
		Surfaces: regroupSurfaces,
	})
	if err != nil || !ok {
		return nil, false, err
	}
	body := bodyHandle(n)
	if err := d.requireLive(b); err != nil {
		return nil, false, err
	}
	err = d.commitOperationSpanIn(ctx, nil, OperationShell,
		[]OperationInput{{Body: b, Role: operationRoleSource, Use: InputConsumed}}, body, producerID(span), b)
	if err != nil {
		return nil, false, err
	}
	return body, true, nil
}
