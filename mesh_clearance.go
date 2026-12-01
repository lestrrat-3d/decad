package decad

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/pointquery"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// MeshClearance is the least distance between the regions two closed mesh bodies enclose.
type MeshClearance struct {
	// Distance is zero when the regions share a point. Otherwise it is the exact least distance between their
	// triangles, published as the nearest float with the rounding of that float as its bound.
	Distance Measurement
	// A is a point of the receiver's region and B one of other's that attain Distance, in millimetres, rounded from
	// exact points. They are one point when Distance is zero.
	A, B r3.Vec
	// OffSurface is how far A or B can lie from its exact point: the rounding alone.
	OffSurface units.Value
}

// Clearance measures the least distance between the region m encloses and the region other encloses, read by ray
// parity as LocatePoint reads them. Both meshes must be closed (ErrNotSolid). Zero-area triangles are ignored.
// A nil context or mesh is ErrDegenerate. Work past the pair-test ceiling is ErrUnsupported.
//
// Among equal least distances the witness pair is the lexicographically smallest exact pair, so it does not depend on
// triangle or vertex order (agent-docs/mesh-import-design.md §16). A canceled context returns its error.
//
// Clearance reads the private report of both meshes and their cached prepared query data (pointQueryData), which
// only this package holds, and passes the prepared data to pointquery.MeshClearance.
func (m *MeshBody) Clearance(ctx context.Context, other *MeshBody) (MeshClearance, error) {
	if ctx == nil || m == nil || other == nil {
		return MeshClearance{}, fmt.Errorf(`%w: a mesh clearance needs two mesh bodies and a context`, ErrDegenerate)
	}
	if err := ctx.Err(); err != nil {
		return MeshClearance{}, err
	}
	if !m.report.Closed || !other.report.Closed {
		return MeshClearance{}, fmt.Errorf(`%w: both meshes must be closed and consistently wound`, ErrNotSolid)
	}
	c, err := pointquery.MeshClearance(ctx, m.pointQueryData(), other.pointQueryData())
	if err != nil {
		return MeshClearance{}, err
	}
	return MeshClearance{Distance: c.Distance, A: c.A, B: c.B, OffSurface: units.Millimeters(c.OffSurface)}, nil
}
