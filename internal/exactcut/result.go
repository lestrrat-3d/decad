package exactcut

import (
	"context"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/sketch/geom"
)

// PreparedResult owns the audited exact candidate and its held images. Its
// geometry readers copy their outputs. The live source and publication proofs
// belong to the caller; this value cannot authenticate document history.
type PreparedResult struct {
	sources [2]Shell
	exact   *Candidate
	held    *HeldCandidate
}

// PrepareResult checks cell coverage, material sides, shell embedding and
// exact-to-held correspondence before retaining the two boundaries. As with
// BuildAuditedCandidate, the caller must authenticate both source shells,
// audit their solids and establish complete contacts and correct Sketch cells.
func PrepareResult(ctx context.Context, op *geom.ExactOperation, snapshot *Snapshot) (*PreparedResult, error) {
	exact, err := BuildAuditedCandidate(ctx, op, snapshot)
	if err != nil {
		return nil, err
	}
	snapshot.mu.RLock()
	if snapshot.closed {
		snapshot.mu.RUnlock()
		return nil, decaderr.ErrUnsupported
	}
	// Captured shells already own immutable copies. Close releases only the
	// snapshot's references. The result keeps the exact source facets that
	// its lineage addresses without retaining the snapshot or Sketch state.
	sources := snapshot.shells
	snapshot.mu.RUnlock()
	held, err := roundAuditedShell(ctx, Shell{Vertices: exact.Vertices, Triangles: exact.Triangles})
	if err != nil {
		return nil, err
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	return &PreparedResult{sources: sources, exact: exact, held: held}, nil
}

// HeldGeometry is a detached copy of the audited held mesh and its bounds
// relative to the exact candidate.
type HeldGeometry struct {
	Vertices     []r3.Vec
	Triangles    [][3]int
	Displacement float64
	SweptVolume  float64
}

// HeldGeometry returns the mesh and the bounds of its correspondence to the
// exact candidate, including exact facets that collapse to edges or points.
func (r *PreparedResult) HeldGeometry() HeldGeometry {
	mesh := r.held.Mesh
	return HeldGeometry{
		Vertices: slices.Clone(mesh.Verts), Triangles: slices.Clone(mesh.Tris),
		Displacement: mesh.Round, SweptVolume: r.held.SweptVolume,
	}
}

// ExactFacet returns one exact triangle and its source identity. The points
// are independent of the retained candidate and all previous reads.
func (r *PreparedResult) ExactFacet(index int) ([3]proof.Xpt, FacetSource, bool) {
	var points [3]proof.Xpt
	if index < 0 || index >= len(r.exact.Triangles) {
		return points, FacetSource{}, false
	}
	for i, vertex := range r.exact.Triangles[index] {
		points[i] = clonePoint(r.exact.Vertices[vertex])
	}
	return points, r.exact.Sources[index], true
}

// SourceFacet returns the exact source triangle named by the result lineage.
// The tool side addresses the authenticated union consumed by the exact Cut.
func (r *PreparedResult) SourceFacet(source FacetSource) ([3]proof.Xpt, bool) {
	var points [3]proof.Xpt
	if source.Side < 0 || source.Side >= len(r.sources) {
		return points, false
	}
	shell := r.sources[source.Side]
	if source.Triangle < 0 || source.Triangle >= len(shell.Triangles) {
		return points, false
	}
	for i, vertex := range shell.Triangles[source.Triangle] {
		points[i] = clonePoint(shell.Vertices[vertex])
	}
	return points, true
}
