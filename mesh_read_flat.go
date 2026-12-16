package decad

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/meshrepair"
	"github.com/lestrrat-3d/r3"
)

// newReadMeshBody builds the mesh body of a STEP or IGES reading
// (agent-docs/format-io-design.md, STEP import I21). It is in root because it
// builds with NewMeshBody, which an internal package cannot call.
//
// A body that reads open and holds a triangle of no area has the split beside
// flat triangles run on it. That mesh is used only if it has as many triangles
// as the reading, NewMeshBody takes it, and it is closed and not inverted; in
// every other case the body of the reading is returned. The only errors it adds
// to NewMeshBody's are the context's.
func newReadMeshBody(ctx context.Context, vertices []r3.Vec, triangles [][3]int) (*MeshBody, error) {
	body, err := NewMeshBody(ctx, vertices, triangles)
	if err != nil {
		return nil, err
	}
	if report := body.Report(); report.Closed || report.DegenerateTriangles == 0 {
		return body, nil
	}
	split, err := meshrepair.SplitFlatOnly(ctx, vertices, triangles)
	if err != nil {
		return nil, err
	}
	// Every flat dropped is replaced by one split. Another count means repeats
	// were dropped or a flat had no triangle to split, and it would change what
	// an assembly's triangle limit has been charged.
	if len(split) != len(triangles) {
		return body, nil
	}
	other, err := NewMeshBody(ctx, vertices, split)
	switch {
	case canceled(err):
		return nil, err
	case err != nil:
		return body, nil //nolint:nilerr // a split mesh that NewMeshBody refuses leaves the reading as it is
	}
	if report := other.Report(); !report.Closed || report.Inverted {
		return body, nil
	}
	return other, nil
}
