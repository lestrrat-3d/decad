package verifyrun

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/meshthick"
	"github.com/lestrrat-3d/decad/internal/orthoshell"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/verifiedmesh"
	"github.com/lestrrat-3d/r3"
)

// facetedWallSlack is the relative allowance, of the held mesh's diameter, for
// the float rounding of the ray casts.
const facetedWallSlack = 1e-9

// facetedWall reads the wall of a faceted body from rays cast through its held
// mesh (agent-docs/mesh-wall-survey-design.md). The rays find walls and cannot
// exclude them: the thinnest ray a ball spans is an upper bound on the thinnest
// wall, since the true minimum is at most the minimum over the sampled balls. The reading
// is therefore the interval from zero to that upper bound, widened by twice the
// mesh's displacement bound and the rounding allowance. An interval that ends
// below the tool proves a wall too thin; one that reaches the tool leaves the
// question undecided, as the survey never proves a wall thick enough.
func facetedWall(budget *proofbound.WorkBudget, b *topo.Body, pl facetedrecord.Payload, allow float64) (wallOutcome, error) {
	if out, ok := orthogonalWall(budget, pl); ok {
		return out, nil
	}
	faces := bodyFaces(b)
	face := func(i int) *topo.Face {
		if f := pl.FaceOf[i]; f >= 0 && f < len(faces) {
			return faces[f]
		}
		return nil
	}
	return rayWall(budget, pl.Verts, pl.Tris, pl.MeshBound, pl.Diameter,
		meshthick.Pairs{
			Normal:    facetNormals(pl.Verts, pl.Tris, face, pl.MeshBound, facetedWallSlack*pl.Diameter),
			Costly:    costlyNormals(face),
			Allowance: allow,
			Bound:     pl.MeshBound,
		})
}

// rayWall is facetedWall's ray reading over one closed mesh, whose facets lie
// within bound of the true boundary.
func rayWall(budget *proofbound.WorkBudget, verts []r3.Vec, tris [][3]int, bound, diameter float64,
	pairs meshthick.Pairs) (wallOutcome, error) {
	found, err := meshthick.Min(budget, verts, tris, pairs)
	if err != nil {
		return wallOutcome{}, err
	}
	if !found.Found {
		if found.Refused {
			return wallOutcome{reason: surveyUndecided}, nil // no ray's surfaces are proven a wall's two sides
		}
		return wallOutcome{reason: surveyFacetedUnsupported}, nil
	}
	upper := found.Thickness + 2*bound + facetedWallSlack*math.Max(diameter, found.Thickness)
	if proofbound.IsNonFinite(upper) {
		return wallOutcome{reason: surveyFacetedUnsupported}, nil
	}
	mid := upper / 2
	return wallOutcome{reading: &mid, bound: mid, ok: true}, nil
}

// recordedWall reads the wall of a BRep or a stacked prism from rays cast
// through a mesh built for the question, at half the tolerance a Boolean would mesh
// the body at (agent-docs/mesh-wall-survey-design.md §7). A body with no such mesh keeps
// the unsupported reading; only cancellation returns an error.
func recordedWall(ctx context.Context, budget *proofbound.WorkBudget, mesher verifiedmesh.Mesher, b *topo.Body,
	allow float64) (wallOutcome, error) {
	unread := wallOutcome{reason: surveyPayloadStaged}
	if mesher == nil {
		return unread, nil
	}
	mesh, diameter, err := surveyMesh(ctx, budget, mesher, b)
	if err != nil {
		return wallOutcome{}, err
	}
	if mesh == nil || len(mesh.Source) != len(mesh.Triangles) {
		return unread, nil
	}
	face := func(i int) *topo.Face { return mesh.Source[i] }
	out, err := rayWall(budget, mesh.Vertices, mesh.Triangles, mesh.Bound, diameter,
		meshthick.Pairs{
			Normal:    facetNormals(mesh.Vertices, mesh.Triangles, face, mesh.Bound, facetedWallSlack*diameter),
			Costly:    costlyNormals(face),
			Allowance: allow,
			Bound:     mesh.Bound,
		})
	if err != nil || out.ok || out.reason == surveyUndecided {
		return out, err
	}
	return unread, nil
}

// orthogonalWall reads the wall of a faceted body every face of which squares to a world axis, with no vertex bound,
// exactly (agent-docs/orthogonal-design.md): the thinnest wall is the shortest run of material along an axis on
// the solid's grid, a reading with a lower end as well as an upper one, so a wall thick enough is proven as well as one
// too thin. ok is false when the body is outside that class and the rays take it.
func orthogonalWall(budget *proofbound.WorkBudget, pl facetedrecord.Payload) (wallOutcome, bool) {
	if pl.MeshBound != 0 {
		return wallOutcome{}, false
	}
	for _, beta := range pl.VertexBound {
		if beta != 0 {
			return wallOutcome{}, false
		}
	}
	if budget.Err() != nil {
		return wallOutcome{}, false
	}
	thinnest, slack, err := orthoshell.MinWall(pl.Verts, pl.Tris)
	if err != nil || proofbound.IsNonFinite(thinnest) {
		return wallOutcome{}, false
	}
	return wallOutcome{reading: &thinnest, bound: slack, ok: true}, true
}

// orthogonalRadius reads the concave radius of a faceted body every face of which squares to a world axis, with no vertex
// bound (agent-docs/orthogonal-design.md, Wall survey §4): every edge is sharp, so a concave edge is a concave feature of radius
// zero, read exactly, and a body with none has no concave feature at all, which is a proven absence. ok is false when
// the body is outside that class.
func orthogonalRadius(pl facetedrecord.Payload) (radiusOutcome, bool) {
	for _, beta := range pl.VertexBound {
		if beta != 0 {
			return radiusOutcome{}, false
		}
	}
	concave, err := orthoshell.HasConcaveEdge(pl.Verts, pl.Tris)
	if err != nil {
		return radiusOutcome{}, false
	}
	if !concave {
		return radiusOutcome{ok: true}, true // a reading of nil is the proven absence of a concave feature
	}
	zero := 0.0
	return radiusOutcome{reading: &zero, bound: 0, ok: true}, true
}
