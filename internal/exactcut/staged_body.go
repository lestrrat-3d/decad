package exactcut

import (
	"context"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/meshplane"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// ResultPayload holds the exact Cut certificate and the corresponding held
// body. A faceted operand reader must explicitly support this payload before
// using it in any further operation.
type ResultPayload struct {
	exact   *PreparedResult
	held    facetedrecord.Payload
	sources SourceProducers
}

// SourceProducers identifies the stock producer and both Extrude producers
// in the document that owns the staged result.
type SourceProducers struct {
	Stock, FirstTool, SecondTool provenance.Producer
}

// MatchesProducers binds the captured result to the caller's history check.
func (p ResultPayload) MatchesProducers(sources SourceProducers) bool {
	return p.exact != nil && p.sources == sources
}

func (ResultPayload) Transform() r3.Transform { return r3.Identity() }

// Placed refuses until a placement can transfer the exact shell and bounds.
func (ResultPayload) Placed(context.Context, topo.Env, r3.Transform) (*topo.Body, error) {
	return nil, fmt.Errorf("%w: placement of an exact Cut result", decaderr.ErrUnsupported)
}

// Restate returns the audited held mesh at a sufficient chord tolerance.
func (p ResultPayload) Restate(ctx context.Context, body *topo.Body, chord float64) (*topo.Mesh, error) {
	if p.exact == nil {
		return nil, fmt.Errorf("%w: missing exact Cut result", decaderr.ErrUnsupported)
	}
	return facetedrecord.Restate(ctx, body, p.held, chord)
}

// StageBody builds the unregistered node of a prepared Cut. The caller must
// establish the source proof of PrepareResult before using these bounds and
// must meet the reader and publication contracts before registering the body.
func (r *PreparedResult) StageBody(ctx context.Context, env topo.Env, sources SourceProducers) (*topo.Body, error) {
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	mesh := r.HeldGeometry()
	verts, tris := mesh.Vertices, mesh.Triangles
	minCorner, maxCorner := verts[0], verts[0]
	vertexBound := make([]float64, len(verts))
	for i, v := range verts {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		minCorner = r3.NewVec(math.Min(minCorner.X, v.X), math.Min(minCorner.Y, v.Y), math.Min(minCorner.Z, v.Z))
		maxCorner = r3.NewVec(math.Max(maxCorner.X, v.X), math.Max(maxCorner.Y, v.Y), math.Max(maxCorner.Z, v.Z))
		vertexBound[i] = mesh.Displacement
	}
	diameter := proofbound.DvLenUpper(proofbound.HeldDelta(maxCorner, minCorner))
	diameter = proofbound.AbsSumUpper(diameter, proofbound.ProductUpper(2, mesh.Displacement))

	// Bound the difference of the areas triangle by triangle, including the
	// exact triangles that collapse on rounding. A held planar group can lift
	// to noncoplanar exact facets, so a planar perimeter charge alone would
	// miss that group's change in area.
	_, allows, err := proofbound.PerturbedAreaUpperAllowsContext(ctx, verts, tris, mesh.Displacement)
	if err != nil {
		return nil, err
	}
	areaSlack := proofbound.AbsSumUpper(r.held.DroppedArea, proofbound.AbsSumUpper(allows...))
	if proofbound.IsNonFinite(areaSlack) || proofbound.IsNonFinite(diameter) || diameter <= 0 {
		return nil, fmt.Errorf("%w: nonfinite staged Cut bounds", decaderr.ErrUnsupported)
	}
	groups, planes := meshplane.Groups(verts, tris)
	faceGroups := make([]facetedrecord.Group, len(planes))
	for i, plane := range planes {
		// The held triangle winding identifies outer loops and holes.
		faceGroups[i].Planar = plane.Planar
	}
	body, err := facetedrecord.Build(ctx, env, facetedrecord.Payload{
		Verts: verts, Tris: tris, Src: groups, Groups: faceGroups,
		VertexBound: vertexBound, MeshBound: mesh.Displacement, VolSymDiff: mesh.SweptVolume,
		AreaSlack: areaSlack, DPair: diameter, ContactAudited: true, Xform: r3.Identity(),
	})
	if err != nil {
		return nil, err
	}
	if proofbound.IsNonFinite(body.Volume.Value.Base()) || proofbound.IsNonFinite(body.Volume.Bound.Base()) ||
		proofbound.IsNonFinite(body.Area.Value.Base()) || proofbound.IsNonFinite(body.Area.Bound.Base()) ||
		!proofbound.FiniteVec(body.Centroid.Value) || proofbound.IsNonFinite(body.Centroid.Bound.Base()) ||
		proofbound.IsNonFinite(body.Bounds.Bound.Base()) {
		return nil, fmt.Errorf("%w: nonfinite staged Cut measurements", decaderr.ErrUnsupported)
	}
	for _, edge := range topobuild.Edges(body) {
		edge.LengthUnbounded = true
		edge.RetainedCurve = false
		edge.Curve = surfacegeom.FacetedCurve{Bound: units.Millimeters(edge.ChainBound)}
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	held, ok := body.Payload.(facetedrecord.Payload)
	if !ok {
		return nil, decaderr.ErrBooleanFailed
	}
	// The planar grouping proved the topology of the held boundary only.
	// Later readers still need their own proof about the rational surface.
	for i := range held.Groups {
		held.Groups[i].Planar = false
	}
	for _, face := range topobuild.Faces(body) {
		face.HeldPlanar = false
	}
	body.Payload = ResultPayload{exact: r, held: held, sources: sources}
	return body, nil
}
