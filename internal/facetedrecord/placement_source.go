package facetedrecord

import (
	"github.com/lestrrat-3d/decad/internal/occupancy"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// PlacementSource is the immediate source of one float placement
// (agent-docs/interference-design.md §3.2): Body is the body the placement
// was applied to and Delta the float map it applied (PlacementDelta). The
// placed true solid is the exact reading of Delta applied to Body's true
// solid, so two placed bodies with bit-identical deltas are one invertible
// affine image of their two sources.
type PlacementSource struct {
	Body  *topo.Body
	Delta r3.Transform
}

// PlacementSourceRecord is fp's placement source while the record's mesh
// binding still matches Verts and Tris, or nil.
func (fp Payload) PlacementSourceRecord() *PlacementSource {
	if fp.PlacedSource == nil || !fp.PlacedSourceMesh.Matches(fp.Verts, fp.Tris) {
		return nil
	}
	return fp.PlacedSource
}

// placementSource is the record a float placement of fp, read from source, by
// delta leaves on its result: nil unless source holds fp's own held mesh.
func placementSource(fp Payload, source *topo.Body, delta r3.Transform) *PlacementSource {
	if source == nil {
		return nil
	}
	held, ok := source.Payload.(Payload)
	if !ok || held.Xform != fp.Xform || occupancy.Bind(held.Verts, held.Tris) != occupancy.Bind(fp.Verts, fp.Tris) {
		return nil
	}
	return &PlacementSource{Body: source, Delta: delta}
}
