package booleandispatch

import (
	"context"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/booleaneval"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/facetproof"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/occupancy"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/revolveseat"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// unproveWalls takes the one true plane from every group whose true patch may leave it
// (agent-docs/faceted-source-retention-design.md §3.7): the prism walls the removed part reaches beyond, and then the
// cap that closes the clip, which the Revolve's own side replaces outside the prism. Every other patch stays in the
// plane of its operand face.
func unproveWalls(eval *booleaneval.Evaluation, seat revolveseat.Seat, a, b *topo.Body) {
	if len(seat.Past) == 0 {
		return
	}
	groups := eval.Payload.Groups
	for _, operand := range []struct {
		body   *topo.Body
		groups []facetedrecord.Group
	}{{a, groups[:eval.OperandAGroups]}, {b, groups[eval.OperandAGroups:]}} {
		segments := seat.Past
		if _, ok := operand.body.Payload.(revolveplan.Payload); ok {
			segments = []int{seat.CapSegment()}
		}
		for _, segment := range segments {
			unproveWall(operand.groups, provenance.Ref{
				Producer: operand.body.Origin.Producer, Role: fmt.Sprintf("side(0,%d)", segment),
			})
		}
	}
}

// unproveWall marks the planar groups of wall, or all planar groups when none carries that name.
func unproveWall(groups []facetedrecord.Group, wall provenance.Ref) {
	named := slices.ContainsFunc(groups, func(g facetedrecord.Group) bool { return slices.Contains(g.Origins, wall) })
	for i := range groups {
		tag, ok := groups[i].Surface.(surfacegeom.Plane)
		if ok && (!named || slices.Contains(groups[i].Origins, wall)) {
			groups[i].TruePlane = topo.NoTruePlane(tag)
		}
	}
}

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
// volume and area the seat's charges, and no exact volume, source-plane or cap-side claim survives. a and b are the
// operands of the Union, the prism and the clipped Revolve in either order.
func chargeSeat(eval *booleaneval.Evaluation, seat revolveseat.Seat, a, b *topo.Body) {
	if seat.Overhang == 0 {
		return
	}
	unproveWalls(eval, seat, a, b)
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
