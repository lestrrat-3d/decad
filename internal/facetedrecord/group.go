// Package facetedrecord holds the faceted payload (Payload): the record of a
// mesh-built body, its source groups, the source records and support types
// that structural rewrites and copies read, and the builder that assembles a
// Faceted body over internal/topo nodes from a held mesh, with its placement
// (agent-docs/evaluator-design.md §8, §9). Root facetedPayload, facetGroup and the
// record names alias these types.
//
// BuildWithProof turns a stitched boolean mesh into a Faceted Body
// (agent-docs/evaluator-design.md §9, core §6.1): facets grouped into one Face per
// CONNECTED PATCH of a source analytic face — the source's origins ride onto
// every patch of it, so provenance survives the boolean, while a source the
// boolean cut into disconnected pieces reports each piece as the separate face
// it now is — real Face/Loop/Edge/Vertex topology chained along the face
// boundaries, shells and voids decided by exact signed volume and exact
// containment parity, and measurements integrated exactly over the held mesh,
// reported Approximate with the proven composed bounds. The mesh Boolean first
// relabels adjacent, exactly coplanar patches of its two operands to one
// appended group (internal/facemerge), so such patches are one face. An ordinary Boolean
// face is Faceted; a structural source with its own surface proof can retain
// that analytic tag while the polygons remain the held boundary.
package facetedrecord

import (
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/surfacenormal"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// Group is one source face's provenance, carried into the payload so a
// rebuild (Transform) reproduces the same origins.
type Group struct {
	// MeshSlab applies only to original raw input and verified subsets.
	MeshSlab   *topo.MeshPlaneSlab
	placedSlab *topo.PlacedSlab
	Origins    []provenance.Ref
	// Upstream is the operand roles an analytic Boolean proved the source
	// face lies inside (topo.Face.Upstream), carried apart from Origins so a
	// recognizer that matches a face by its own roles reads the same Origins
	// it did before any attribution. Every face assembled from the group
	// carries it as its Upstream.
	Upstream []provenance.Ref
	// Source traces the operand face or blend this group came from. It never
	// admits a plane or changes a bound (Source is read by tests and history
	// only), and a placement copies it with the struct.
	Source *SourcePatch
	// Centroid is available only when this entire source group has a separate
	// certificate. A disconnected group cannot give that reading to a patch.
	Centroid    measurement.VecMeasurement
	HasCentroid bool
	// Surface is set by a source whose authenticated surface is retained,
	// including structural trims and the smooth three-section loft. Ordinary
	// mesh booleans leave it nil.
	Surface surfacegeom.Surface
	// Retained marks a Surface that the generic mesh Boolean, or a sector join
	// under a ChargedSide certificate, copied from its operand face
	// (SourceTag), as opposed to one a structural builder authenticated. A
	// retained curved tag is dropped by a similarity scale instead of refusing
	// it, and AssembleBody derives the face's normal bound from NormalBound
	// (the tag's own departure) plus the held displacement.
	Retained bool
	// Structural marks a Retained Surface that the structural builder of the
	// group also authenticated. A face whose held displacement the retained tag
	// cannot bound (A4), such as a cone that reaches its apex, then keeps the
	// Surface as an unretained tag instead of reading Faceted.
	Structural bool
	// CapRecord, AxialDelta and HasAxialDelta carry the operand plane's exact
	// record onto a retained Plane group. A Boolean of unmoved operands keeps
	// each plane where it is, so the record transfers verbatim. A plane the
	// shifted retry translates, and every placement and similarity, drops it
	// (topo.CapRecord.Under) because the image is no longer that record. On a
	// retained Cylinder group, AxialDelta is the wall charge that
	// topo.Face.AxialDelta describes: a stacked view states it, and a retained
	// edge blend's result, every later Boolean, placement and similarity keep
	// it (scaled by |s| under a similarity).
	CapRecord *topo.CapRecord
	// PlaneRim is the plane-and-circle claim of the group's true patch
	// (topo.PlaneRim; agent-docs/faceted-source-retention-design.md §3.6). Each
	// face assembled from the group carries it as topo.Face.PlaneRim. A
	// carry keeps it only where the group's true patch lies inside the source
	// patch that stated it: an unshifted mesh Boolean copies it from its
	// operand face, and a retained blend keeps it for a group whose every
	// output facet is a bit-identical copy of an input facet of the group.
	// Every other builder, placement, similarity, face merge and replay leaves
	// it nil.
	PlaneRim *topo.PlaneRim
	// Split names the one true face the group is a part of (topo.FaceTruth.Split).
	// It holds for every part of the group, wherever it moves.
	Split         *topo.SplitFace
	AxialDelta    float64
	HasAxialDelta bool
	// ViewCharge marks a charged Cylinder group that the stacked view's charge
	// loop set (topo.Face.ViewCharge). Edge curves beside a marked wall admit
	// any finite AxialDelta. The retained edge blend clears it on publication,
	// and SourceTag never copies it.
	ViewCharge bool
	// ExtentDelta is topo.Face.ExtentDelta: on a retained Plane group, how far
	// the true patch lies from the tag over the face's own extent. The stacked
	// view sets it on an oblique swept wall, and SourceTag on the group of a
	// flat patch that states a tilt (FlatPatchExtent); both state the tilt
	// through NormalBound. SourceTag carries it. A placement, the shifted
	// retry, an exact rotation and a similarity drop it and keep the tag.
	ExtentDelta float64
	// PlacedPlane is the retained Plane tag a placement proved to be, as a point set, exactly the image of an exact
	// plane under the placement read as exact rationals (PlaneImageIsTag): the group's true piece lies in that plane
	// though NormalBound charges the tag's rounded frame (agent-docs/coplanar-contact-design.md §17). It holds only
	// while Surface equals it: every path that moves the tag without proving the image again voids it, and only a
	// placement sets it.
	PlacedPlane *surfacegeom.Plane
	// TruePlane states the one plane the true patch of a retained Plane group lies in, for a tag that states no departure,
	// or that none is proven (topo.TruePlane; agent-docs/faceted-source-retention-design.md §3.7). A mesh Boolean notes it
	// from the operand face, and a placement and a similarity map it. nil states nothing. A plane it states belongs to the
	// Surface it names alone.
	TruePlane *topo.TruePlane
	// AreaPlane states the true plane where TruePlane is nil because a placement rounded the tag of the operand's face: the
	// three corners that face showed. Only the area bound and the flat sheets of a shifted Boolean read it
	// (agent-docs/faceted-source-retention-design.md §3.7). A placement and a similarity map it as they map TruePlane.
	AreaPlane *topo.TruePlane
	// TrueCylinder states the drawn cylinder a retained Cylinder group's true patch lies on, where the tag's radius is a
	// rebuilt one (topo.TrueCylinder). A mesh Boolean of a stacked BRep states it for the BRep's walls, a later one copies it,
	// and a placement maps it where the image is exact. Every other move drops it. nil states nothing.
	TrueCylinder *topo.TrueCylinder
	// TrueWall states the exact curved surface the group's true patch lies on (topo.TrueWall), whether or not the group
	// keeps a tag. A mesh Boolean states it from the operand face's tag or copies it. Every move and scale drops it.
	TrueWall *topo.TrueWall
	// AreaWall states the cylinder under a retained Cylinder tag that a placement moved, where TrueWall is dropped: the true
	// patch lies within its Delta of the tag. Only the area bound reads it (PlacedAreaWall). A scale drops it.
	AreaWall *topo.TrueWall
	// FilletCarrier is the positional evidence of the source fillet.
	FilletCarrier *topo.FilletCarrier
	Denoted       *surfacenormal.Revolved
	// NormalBound covers the tag's normal departure from its denoted patch.
	// A placed planar tag conservatively uses the maximum distance of two
	// unit normals when its rounded frame has no tighter certificate.
	NormalBound float64
	// NormalRecord is topo.Face.NormalRecord of the operand face the tag came
	// from. It charges the tag as the operand held it, a charge no rigid motion
	// changes; NormalBound states what the motions of the tag add.
	NormalRecord topo.NormalRecord
	// Reversed records a retained analytic surface whose natural normal
	// points into the result, as on the cone exposed by a Cut.
	Reversed bool
	// Planar records whether the source analytic face is a plane: the rim
	// between two planar sources is a straight line, whose chord length is
	// exact; any curved source makes the rim's true length unboundable
	// without curvature knowledge, and Edge.Length must refuse.
	Planar bool
}

// RestrictMeshPlaneSlab drops a group claim if any source fragment is
// affected, or if the current source face lacks the same positional proof.
// Calling this for every fragment also covers disconnected source groups.
func (g *Group) RestrictMeshPlaneSlab(face *topo.Face, affected bool) {
	if affected || face.MeshPlaneSlab() != g.MeshSlab {
		g.MeshSlab = nil
	}
}

// InheritPlacedSlab copies a positional proof from the unchanged source
// face of an ordinary Boolean fragment.
func (g *Group) InheritPlacedSlab(face *topo.Face) {
	if g.Retained && g.Surface == face.Surface {
		g.placedSlab = face.PlacedSlab()
	}
}
