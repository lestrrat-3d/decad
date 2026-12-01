package facetedrecord

import (
	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/occupancy"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// ConvexChamferBevel is one bevel of a convex cap chamfer: End false for the start cap (Z0), true for the end
// cap (Z1); Seg the section segment; Dc across the cap and Ds down the wall, in millimetres.
type ConvexChamferBevel struct {
	End    bool
	Seg    int
	Dc, Ds float64
}

// ConvexChamferRecord keeps the immutable straight prism a convex cap chamfer was cut from and every bevel cut
// from it (agent-docs/modify-design.md Part R §8.3.3). Mesh binds it to the held mesh it was made for.
type ConvexChamferRecord struct {
	Source *topo.Body
	Bevels []ConvexChamferBevel
	Mesh   occupancy.Binding
}

// LiveConvexChamfer returns the record while it describes this payload: Mesh matches Verts and Tris and
// Xform is the identity. It returns nil otherwise.
func (fp Payload) LiveConvexChamfer() *ConvexChamferRecord {
	if fp.ConvexChamfer == nil || fp.Xform != r3.Identity() || !fp.ConvexChamfer.Mesh.Matches(fp.Verts, fp.Tris) {
		return nil
	}
	return fp.ConvexChamfer
}
