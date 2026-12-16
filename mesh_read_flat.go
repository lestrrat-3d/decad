package decad

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/meshrepair"
	"github.com/lestrrat-3d/r3"
)

// newReadMeshBody builds the mesh body of a STEP or IGES reading
// (agent-docs/format-io-design.md, STEP import I21). It is in root because it
// builds with newOwnedMeshBody, which an internal package cannot call, and reads
// the mesh body's exact signed volume. The reading must have made both slices for
// this call. The two bodies built here can hold the same vertices, which neither
// changes, and only one of them is returned.
//
// A body that reads open and holds a triangle of no area has the split beside
// flat triangles run on it. That mesh is used only if no triangle with area was
// dropped, it has as many triangles as the reading, NewMeshBody takes it, and it
// is closed with a positive signed volume; in every other case the body of the
// reading is returned. The only errors it adds to NewMeshBody's are the
// context's.
func newReadMeshBody(ctx context.Context, vertices []r3.Vec, triangles [][3]int) (*MeshBody, error) {
	body, err := newOwnedMeshBody(ctx, vertices, triangles)
	if err != nil {
		return nil, err
	}
	if report := body.Report(); report.Closed || report.DegenerateTriangles == 0 {
		return body, nil
	}
	split, kept, err := meshrepair.SplitFlatOnly(ctx, vertices, triangles)
	if err != nil {
		return nil, err
	}
	// One flat can cut two triangles, so the count does not say that nothing was
	// lost; kept does. The count holds an assembly's triangle limit, which was
	// charged with the reading's.
	if !kept || len(split) != len(triangles) {
		return body, nil
	}
	other, err := newOwnedMeshBody(ctx, vertices, split)
	switch {
	case canceled(err):
		return nil, err
	case err != nil:
		return body, nil //nolint:nilerr // a split mesh that NewMeshBody refuses leaves the reading as it is
	}
	// A sum of zero can be a sheet lying on itself, or shells of equal and
	// opposite volume.
	if !other.report.Closed || other.signed.Sign() <= 0 {
		return body, nil
	}
	return other, nil
}
