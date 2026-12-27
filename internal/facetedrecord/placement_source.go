package facetedrecord

import (
	"slices"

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

// Unmoved is the mesh a moved record was placed from, with every vertex exact, and the moves since: each
// entry of Motions is the whole placement the body held after one of them. An operation that reads only exact
// vertices reads Source and places its result by the same moves. Triangle i of Source is triangle i of the record.
type Unmoved struct {
	Source  *Payload
	Motions []r3.Transform
	// Mesh binds the record to the moved mesh that holds it.
	Mesh occupancy.Binding
}

// UnmovedRecord is fp's unmoved record while its mesh binding still matches Verts and Tris, or nil.
func (fp Payload) UnmovedRecord() *Unmoved {
	if fp.Unmoved == nil || !fp.Unmoved.Mesh.Matches(fp.Verts, fp.Tris) {
		return nil
	}
	return fp.Unmoved
}

// unmovedAfter is the record a float placement of fp to composed leaves on its result, without its binding:
// nil unless fp holds such a record or is itself an unplaced mesh whose vertices have no bound.
func unmovedAfter(fp Payload, composed r3.Transform) *Unmoved {
	if held := fp.UnmovedRecord(); held != nil {
		return &Unmoved{Source: held.Source, Motions: append(slices.Clone(held.Motions), composed)}
	}
	if fp.Xform != r3.Identity() || slices.ContainsFunc(fp.VertexBound, func(beta float64) bool { return beta != 0 }) {
		return nil
	}
	return &Unmoved{Source: &fp, Motions: []r3.Transform{composed}}
}
