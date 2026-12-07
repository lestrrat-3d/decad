package booleandispatch

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/booleaneval"
	"github.com/lestrrat-3d/decad/internal/facetproof"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/occupancy"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/revolveseat"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// seatedUnion swaps a Revolve seated in a coaxial prism, in either order, for its clipped record (coplanar-contact
// §29.4). It returns the operands unchanged and a zero seat otherwise.
func seatedUnion(ctx context.Context, env topo.Env, a, b *topo.Body) (*topo.Body, *topo.Body, revolveseat.Seat, error) {
	for _, swap := range []bool{false, true} {
		host, prism := a, b
		if swap {
			host, prism = b, a
		}
		seat, ok, err := revolveseat.Prepare(ctx, host, prism)
		if err != nil {
			return nil, nil, revolveseat.Seat{}, err
		} else if !ok {
			continue
		}
		clipped, err := revolveplan.Build(ctx, env, seat.Clipped, freeform.NewFreeformWork())
		if err != nil {
			return nil, nil, revolveseat.Seat{}, err
		}
		if swap {
			return prism, clipped, seat, nil
		}
		return clipped, prism, seat, nil
	}
	return a, b, revolveseat.Seat{}, nil
}

// chargeSeat widens the Union on the clipped Revolve to the whole Revolve's: vertices and diameter take the overhang,
// volume and area the seat's charges, and no exact volume, source-plane or cap-side claim survives.
func chargeSeat(eval *booleaneval.Evaluation, seat revolveseat.Seat) {
	if seat.Overhang == 0 {
		return
	}
	p := &eval.Payload
	for i, bound := range p.VertexBound {
		p.VertexBound[i] = proofbound.AbsSumUpper(bound, seat.Overhang)
	}
	p.MeshBound = facetproof.FacetBoundMax(p.Tris, p.VertexBound)
	p.DPair = proofbound.AbsSumUpper(p.DPair, seat.Overhang, seat.Overhang)
	p.VolSymDiff = proofbound.AbsSumUpper(p.VolSymDiff, seat.VolumeCharge)
	p.AreaSlack = proofbound.AbsSumUpper(p.AreaSlack, seat.AreaCharge)
	p.ExactSourceVerts, p.ExactSourceTris = nil, nil
	p.CapSides, p.CapSideLocals, p.CapSideMesh = nil, nil, occupancy.Binding{}
	eval.VolumeBound = proofbound.AbsSumUpper(eval.VolumeBound, seat.VolumeCharge)
	eval.VolumeRat = nil
	eval.HasSimilarity = false
}
