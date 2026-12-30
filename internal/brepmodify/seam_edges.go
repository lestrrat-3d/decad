package brepmodify

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/modifyselect"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sweeprecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// withoutSeamEdges is modifyselect.DropSeamEdges over a receiver whose record is
// one prism; any other receiver keeps its selection.
func withoutSeamEdges(ctx context.Context, b *topo.Body, edges []*topo.Edge) ([]*topo.Edge, error) {
	pp, ok := b.Payload.(prismrecord.Payload)
	if reduction, admitted := sweeprecord.StraightPrismReduction(b.Payload); admitted {
		pp, ok = reduction, true
	}
	if !ok {
		return edges, nil
	}
	return modifyselect.DropSeamEdges(proofbound.NewWorkBudget(ctx), pp, edges)
}
