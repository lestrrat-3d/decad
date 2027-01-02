package decad

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/booleandispatch"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/gaptol"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/meshplane"
	"github.com/lestrrat-3d/decad/internal/orthoshell"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// orthogonalBoolean performs a Union, Cut or Intersect of two faceted solids every face of which squares to a
// world axis, held at no vertex bound and unplaced, such as mesh solids and the results of this route
// (agent-docs/orthogonal-design.md). The operands are read onto one grid of their coordinates and the
// result is built from its cells, so it is exact and a pair that touches or overlaps in a face is decided like any
// other. The result is not committed. ok is false when the route does not apply or refuses the pair, and the
// caller takes the general route: an operand outside the class, a result with no cell, a grid past its cells, or a
// result the solid proof refuses (kept cells that meet only along an edge).
func orthogonalBoolean(ctx context.Context, d *Document, op meshbool.OperationKind, a, b *Body) (*Body, bool) {
	return orthogonalBooleanAt(ctx, d, op, a, b, d.producerID(ctx))
}

// rectangularSourceCut supplies the document's Boolean history and producer
// identity to the source grid route and its solid mesh audit.
func rectangularSourceCut(ctx context.Context, d *Document, target, tool *Body) (*Body, bool) {
	ctx, err := d.evalContext(ctx)
	if err != nil {
		return nil, false
	}
	source, ok := booleandispatch.RectangularCut(bodyNode(target), bodyNode(tool), historySourceIn(ctx, d), gaptol.Reach(ctx))
	if !ok {
		return nil, false
	}
	return orthogonalSourceBody(ctx, d, d.producerAt(ctx), source, nil)
}

// rectangularSourceUnion unwraps Body.n and supplies the original producer
// identity for the audited replacement of a shifted chain.
func rectangularSourceUnion(ctx context.Context, d *Document, ref producerID, shifted *Body, operands []*Body) (*Body, bool) {
	source, faces, ok := booleandispatch.RectangularUnion(bodyNode(shifted), bodyNodes(operands), gaptol.Reach(ctx))
	if !ok {
		return nil, false
	}
	body, ok := orthogonalSourceBody(ctx, d, ref, source, faces)
	if !ok || len(bodyNode(body).ReadLumps()) > len(bodyNode(shifted).ReadLumps()) {
		return nil, false
	}
	return body, true
}

// orthogonalSourceBody binds an audited source-grid solid to a document and
// publishes any gap reach used to hold its boundary.
func orthogonalSourceBody(ctx context.Context, d *Document, ref producerID,
	source orthoshell.SourceBoundary, faces [][]*topo.Face) (*Body, bool) {
	mesh, err := NewMeshBody(ctx, source.Verts, source.Tris)
	if err != nil {
		return nil, false
	}
	body, err := solidFromMeshSourceBoundary(ctx, d, mesh, ref, source.Bound, faces)
	if err != nil {
		return nil, false
	}
	facetedrecord.MarkGridBoolean(bodyNode(body))
	if source.ReachUsed {
		summary := meshbool.EmbeddingReach{DisplacementBound: source.Bound, AllowedReach: gaptol.Reach(ctx)}
		body.n.OperationWarnings = summary.Diagnostics()
	}
	return body, true
}

// orthogonalBooleanAt unwraps Body.n for booleandispatch.OrthogonalPair and
// builds its proved result under ref. Root owns the body handles, mesh-body
// construction and solid proof; the internal route owns operand admission.
func orthogonalBooleanAt(ctx context.Context, d *Document, op meshbool.OperationKind, a, b *Body, ref producerID) (*Body, bool) {
	part, ok := booleandispatch.OrthogonalPair(ctx, op, bodyNode(a), bodyNode(b), verifyAllMesher{})
	if !ok {
		return nil, false
	}
	mesh, err := NewMeshBody(ctx, part.Verts, part.Tris)
	if err != nil {
		return nil, false
	}
	body, err := solidFromMeshBodyAt(ctx, d, mesh, ref)
	if err != nil {
		return nil, false
	}
	facetedrecord.MarkGridBoolean(bodyNode(body))
	return body, true
}

// orthogonalOperand reads the body payload for the generic admission check in
// orthoshell. Root owns the Body handle; orthoshell owns the mesh invariant.
func orthogonalOperand(b *Body) (facetedPayload, bool) {
	payload, ok := bodyNode(b).ReadPayload().(facetedPayload)
	if !ok {
		return facetedPayload{}, false
	}
	if _, ok := orthoshell.FacetedPart(payload); !ok {
		return facetedPayload{}, false
	}
	return payload, true
}

// orthogonalMeshOf returns the tessellation of a solid that is not itself faceted, such as an extruded
// rectilinear profile, as an operand when the mesh is the body exactly: it holds no displacement bound, so every
// vertex lies on the body's boundary, and every triangle is square to an axis. A Boolean asks it only beside a
// faceted operand; two bodies that are not faceted keep their own routes.
func orthogonalMeshOf(ctx context.Context, b *Body) (facetedPayload, bool) {
	if bodyNode(b).ReadPayload() == nil || b.Kind() != BodySolid {
		return facetedPayload{}, false
	}
	mesh, err := tessellateContext(ctx, b.operand(), units.Millimeters(0.1), VerifyAll)
	if err != nil || mesh.n.Bound != 0 || len(mesh.n.Triangles) == 0 {
		return facetedPayload{}, false
	}
	return facetedPayload{Verts: mesh.n.Vertices, Tris: mesh.n.Triangles}, true
}

// squareSidedMesh returns the mesh a faceted solid holds, or that of a prism orthogonalMeshOf takes. The mesh of a
// prism is built here, when an operation asks for it.
func squareSidedMesh(ctx context.Context, b *Body) (facetedPayload, bool) {
	switch payload := bodyNode(b).ReadPayload().(type) {
	case facetedPayload:
		return payload, len(payload.Tris) > 0
	case prismPayload:
		return orthogonalMeshOf(ctx, b)
	}
	return facetedPayload{}, false
}

// straightFaceCentroid passes a face's exact corner positions to the polygon
// centroid reader when the owning prism or line-only blind Cut proves its boundary.
func straightFaceCentroid(f *Face) (VecMeasurement, bool) {
	if f.n.Body == nil {
		return VecMeasurement{}, false
	}
	switch payload := f.n.Body.ReadPayload().(type) {
	case prismPayload:
		if payload.SectionDelta != 0 || payload.Z0Delta != 0 || payload.Z1Delta != 0 {
			return VecMeasurement{}, false
		}
	case brepPayload:
		// A line-only blind Cut records its exact source prisms here.
		if !payload.SlabCut || payload.PointQueryCut == nil || payload.InsetRim ||
			payload.SectionPair != nil || payload.CarrierCharge != 0 ||
			payload.SectionDelta() != 0 || payload.AxialDelta() != 0 || f.n.InsetPlane || f.wide() != nil {
			return VecMeasurement{}, false
		}
	default:
		return VecMeasurement{}, false
	}
	if _, ok := f.Surface().(Plane); !ok {
		return VecMeasurement{}, false
	}
	var loops [][]r3.Vec
	for _, loop := range f.Loops() {
		var corners []r3.Vec
		for _, use := range loop.CoEdges() {
			at := use.Start().Position()
			if _, ok := use.Edge().Curve().(Line3); !ok || at.Exactness != Exact {
				return VecMeasurement{}, false
			}
			corners = append(corners, at.Value)
		}
		loops = append(loops, corners)
	}
	return meshplane.PolygonCentroid(loops)
}

// orthogonalUnionMany is orthogonalBoolean for the union of three or more bodies, under producer identity ref: every
// operand is read onto one grid, and at least one is a faceted solid that meets orthogonalOperand (a set of prisms or
// breps keeps its own certified routes). The result is not committed. ok is false when the route does not apply or
// declines, and the caller keeps its refusal.
func orthogonalUnionMany(ctx context.Context, d *Document, ref producerID, operands []*Body) (*Body, bool) {
	parts := make([]orthoshell.Part, len(operands))
	faceted := 0
	for i, operand := range operands {
		payload, ok := orthogonalOperand(operand)
		if ok {
			faceted++
		} else if payload, ok = orthogonalMeshOf(ctx, operand); !ok {
			return nil, false
		}
		parts[i] = orthoshell.Part{Verts: payload.Verts, Tris: payload.Tris}
	}
	if faceted == 0 {
		return nil, false
	}
	verts, tris, err := orthoshell.UnionMany(parts)
	if err != nil {
		return nil, false
	}
	mesh, err := NewMeshBody(ctx, verts, tris)
	if err != nil {
		return nil, false
	}
	body, err := solidFromMeshBodyAt(ctx, d, mesh, ref)
	if err != nil {
		return nil, false
	}
	facetedrecord.MarkGridBoolean(bodyNode(body))
	return body, true
}
