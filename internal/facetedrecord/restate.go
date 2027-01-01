package facetedrecord

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetproof"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// Restate restates body's held mesh, whose payload is fp, as a mesh node: the
// polygons ARE the boundary this evaluator holds (core §6.1), carrying their
// own proven bound. It cannot refine them — the analytic identity is gone — so
// a chord tolerance finer than the held bound is ErrUnsupported, never a mesh
// whose bound overstates its trust.
func Restate(ctx context.Context, body *topo.Body, fp Payload, chord float64) (*topo.Mesh, error) {
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	if chord < fp.MeshBound {
		if sigma := fp.SurfaceBounds(); sigma != nil {
			// Refine's bounds hold beside a crease too, so the mesh needs no surface checks.
			return restateSurface(ctx, body, fp, sigma, chord)
		}
		// A corner's vertex bound can overstate how far apart the surfaces lie
		// (agent-docs/faceted-vertex-bounds-design.md §3.2.3).
		bound := fp.BoundaryBound()
		if chord < bound {
			return nil, decaderr.NewMeshBoundError(chord, bound)
		}
		facets := make([]float64, len(fp.Tris))
		for t, tri := range fp.Tris {
			facets[t] = min(bound, max(fp.VertexBound[tri[0]], fp.VertexBound[tri[1]], fp.VertexBound[tri[2]]))
		}
		m, err := restateSurface(ctx, body, fp, facets, chord)
		if err != nil {
			return nil, err
		}
		stateSurface(m, body)
		return m, nil
	}
	src, err := facetproof.RestateSources(ctx, topobuild.Faces(body), fp.FaceOf,
		len(fp.Verts), len(fp.VertexBound), len(fp.Tris))
	if err != nil {
		return nil, err
	}
	m := &topo.Mesh{
		Vertices:   fp.Verts,
		Triangles:  fp.Tris,
		Settled:    fp.Settled.Of(fp.Verts, fp.Tris),
		AreaSlack:  fp.AreaSlack,
		VolSymDiff: fp.VolSymDiff,
		SymDiffOK:  true,
		Located:    fp.LocatedVolume(),
		Source:     src,
	}
	stateSurface(m, body)
	// The payload's own per-vertex record is restated unchanged, and each
	// face's bound is the largest δ(t) over its own facets
	// (agent-docs/faceted-vertex-bounds-design.md §4.4), so the next boolean's
	// pre-pass and rim composition read each face's and each facet's own
	// figure. Their maximum is the payload's MeshBound by construction.
	topobuild.SetVertexBounds(m, fp.VertexBound)
	if m.Bound != fp.MeshBound {
		return nil, fmt.Errorf(`%w: a faceted payload's mesh bound is not the largest of its facet bounds`, decaderr.ErrBooleanFailed)
	}
	m.SetFlatRecord(fp.Flat, fp.Src)
	m.LoftProof = fp.LoftProof
	return m, nil
}

// stateSurface gives m, the held mesh of body, the checks that say how far the true surface lies from it beside a crease.
// No bound of the mesh's own shows that, whatever the tolerance.
func stateSurface(m *topo.Mesh, body *topo.Body) {
	m.Surface = body.SurfaceChecks()
	if body.LateWide != nil {
		m.LateReach = body.LateWide.Reach
	}
}

// restateSurface restates a refined payload's held mesh under its surface
// bounds σ(f) (agent-docs/body-refine-design.md §3), for a chord below the
// crossing record's floor: every face's bound is the largest σ over its own
// facets, and the mesh publishes no per-vertex record, because σ is a
// facet-level claim. Requests at or above that floor, which every Boolean
// operand request is (booloperand.HeldFloor), keep the crossing restatement,
// so the choice is a function of the tolerance alone and the one-entry cache
// key, which carries the tolerance, never mixes the two.
func restateSurface(ctx context.Context, body *topo.Body, fp Payload, sigma []float64, chord float64) (*topo.Mesh, error) {
	held := 0.0
	for _, s := range sigma {
		held = max(held, s)
	}
	if chord < held {
		return nil, decaderr.NewMeshBoundError(chord, held)
	}
	src, err := facetproof.RestateSources(ctx, topobuild.Faces(body), fp.FaceOf,
		len(fp.Verts), len(fp.VertexBound), len(fp.Tris))
	if err != nil {
		return nil, err
	}
	m := &topo.Mesh{
		LoftProof:  fp.LoftProof,
		Vertices:   fp.Verts,
		Triangles:  fp.Tris,
		Settled:    fp.Settled.Of(fp.Verts, fp.Tris),
		AreaSlack:  fp.AreaSlack,
		VolSymDiff: fp.VolSymDiff,
		SymDiffOK:  true,
		Located:    fp.LocatedVolume(),
		Source:     src,
	}
	for t := range m.Triangles {
		topobuild.SetFaceBound(m, m.Source[t], sigma[t])
	}
	if m.Bound != held {
		return nil, fmt.Errorf(`%w: a refined payload's mesh bound is not the largest of its surface bounds`, decaderr.ErrBooleanFailed)
	}
	return m, nil
}
