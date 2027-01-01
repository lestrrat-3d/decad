package topo

import (
	"sync"
	"sync/atomic"

	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/opdiagnostic"
	"github.com/lestrrat-3d/decad/internal/planarsnapshot"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/prooflineage"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/radiusmemo"
	"github.com/lestrrat-3d/r3"
)

// SizePoints are points within Allow of points of a body.
type SizePoints struct {
	Points []r3.Vec
	Allow  float64
}

// SplitPlane states that the true face Face lies within Delta of the plane of Frame, in millimetres.
type SplitPlane struct {
	Face  *SplitFace
	Frame r3.Frame
	Delta float64
}

// SplitPlaneOf returns the plane that b states for split, if any.
func (b *Body) SplitPlaneOf(split *SplitFace) (SplitPlane, bool) {
	if split == nil {
		return SplitPlane{}, false
	}
	for _, p := range b.SplitPlanes {
		if p.Face == split {
			return p, true
		}
	}
	return SplitPlane{}, false
}

// Body is the data of the root Body handle, which holds one by
// value. The handle keeps its contact cache, which names root types.
type Body struct {
	prismConstructionState uint8
	hasPlacedSlabs         bool

	// GeometryPending marks a placement whose topology and payload have yet to
	// be realized. Geometry readers must receive a completed node.
	GeometryPending bool
	// Solid reports whether the body is a valid solid, a decided answer
	// (agent-docs/api-design.md core §6).
	Solid bool
	// PlanarConvexity caches the exact planar convexity certificate and
	// PlanarSnapshot the exact held snapshot it is read off, each keyed by
	// the held chord when the snapshot depends on it
	// (root internal/planarpose/pose.go); like the tessellation cache neither
	// changes the body's logical geometry.
	PlanarConvexity atomic.Pointer[planarsnapshot.ConvexityEntry]
	PlanarSnapshot  atomic.Pointer[planarsnapshot.SnapshotEntry]
	// HeldSnapshot caches the held-mesh snapshot planarpose.HeldSolidAtPose
	// reads a prism off when PlanarSnapshot refuses it, keyed like it.
	HeldSnapshot atomic.Pointer[planarsnapshot.SnapshotEntry]
	// PlanarHints maps each partner body to the nearest candidate pair the
	// last exact planar relation with this body first found
	// (root internal/planarpose/pose.go). It only speeds the next relation's
	// distance scan, never changes its result.
	PlanarHints sync.Map
	// Tess caches the last tessellation (root Body.Tessellate); like the
	// planar caches it never changes the body's logical geometry.
	Tess atomic.Pointer[TessEntry]
	// PointReading holds pointquery's reading of Payload for point location, made by the first exact query; like the
	// other caches it never changes the body's logical geometry.
	PointReading atomic.Value
	// MassReading holds massdispatch's last mass answer, or the density-free moments of the body's mesh; like the other
	// caches it never changes the body's logical geometry.
	MassReading atomic.Value
	// KeptMesh is the Mesh.Kept of the body this one is a placement of, or nil. It is set before the body is published.
	KeptMesh any
	// SweepRadii caches recent rotational sweep radius readings; like the
	// other caches it never changes the body's logical geometry.
	SweepRadii radiusmemo.RadiusMemo
	// SizePoints keeps the points Verify reads the body's size from (internal/gatediameter), and ExactFaces the
	// *bodyGeom of internal/clearance/pairkernel. Both follow from the payload and the topology, which do not change once
	// the body is built.
	SizePoints proofbound.KeptRead[SizePoints]
	ExactFaces proofbound.KeptRead[any]

	// Origin is the producing feature's role. Root Body.Origin converts it to
	// the public FeatureRef form.
	Origin provenance.Ref
	// The evaluator computes measurements at build time; a Body never
	// recomputes (immutability is what makes it goroutine-safe to read).
	// Volume is the body's enclosed volume. Root Body.Volume converts it to
	// the public Measurement form.
	Volume measurement.Measurement
	// VolumeLineage is optional evaluator evidence for independently certified
	// volume and centroid readings. It contains plain values, not topology links.
	VolumeLineage *prooflineage.VolumeLineage
	// OperationWarnings are bounded summaries from the public call that built
	// this body. Root adapts them to public diagnostic values.
	OperationWarnings []opdiagnostic.Record
	// HeldChecks are the unrun checks of the held meshes this body was built
	// from. The operation that built it assumed they pass; Verify runs them
	// (HeldCheck). The body's own payload may add one: read UnrunChecks.
	HeldChecks []*HeldCheck
	// RecordSources, unless it is nil, are the bodies this body's record was built from where they are not the inputs of
	// its operation. InheritHeldChecks reads them in place of those inputs: no geometry of another input is in the body.
	RecordSources []*Body
	// SharpWall marks a body whose surface keeps a sharp corner where a shell's true wall is rounded. Every body
	// built from it keeps the mark (InheritHeldChecks), and Verify reports it. No reader refuses over it, and no
	// stated bound covers the rounding.
	SharpWall bool
	// SharpOuter is SharpWall's counterpart for an Outward or Centered shell whose wall keeps a sharp outer corner
	// where the true wall is rounded. It is inherited and reported the same way.
	SharpOuter bool
	// RoundOuter states that the shell that built this body rounded every convex corner of its outer wall. The shell
	// operation reads it; nothing inherits it.
	RoundOuter bool
	// LateWide is the WideBound b takes when a check that states patches (NewSurfaceCheck) refuses.
	LateWide *WideBound
	// Wide is set on a body whose bounds rest on a proof that nothing gave
	// (Unproven). Every public reading states it in place of the node's own
	// bound; an operation reads the node's.
	Wide *WideBound
	// PrivateShift holds evaluator-owned evidence, without inheritance through placement.
	PrivateShift any
	// UnionSources holds the prisms an analytic Boolean result was built from
	// (prismboolean.SourcePrisms), for a later Boolean to build from. It is plain
	// data in the payload's unplaced frame, so a placed copy of the same record
	// carries it, and a body any other operation builds has none. It does not
	// change what the body is.
	UnionSources any
	// HeldCorners lists the vertices that hold an operand's corner at another
	// float than the operand did, so a selector that names the operand's corner
	// still finds its edges. It does not change what the body is. A moved body
	// holds them for its own vertices (SettleCorners).
	HeldCorners []HeldCorner
	// SplitPlanes states the planes of flat split faces, for a later chamfer beside one to read. They hold for this
	// body's own vertices, so a placement, a scaling and a Boolean leave them out of the body they make.
	SplitPlanes []SplitPlane
	// Area is the body's total surface area. Root Body.Area converts it to
	// the public Measurement form.
	Area measurement.Measurement
	// ReadArea is a proven reading of the same area with a tighter bound, or nil. Only PublishedArea reads it: every
	// operation, every copy and every other verdict of the body starts from Area.
	ReadArea *measurement.Measurement
	// SolidRead holds readings of the true solid that do not come from the held mesh, or nil. Only the published
	// readings read them: every operation and copy starts from Volume, Area and Bounds, which state the held mesh.
	SolidRead *SolidReading
	// Centroid is the body's volume centroid. Root Body.Centroid converts it
	// to the public VecMeasurement form.
	Centroid measurement.VecMeasurement
	// Bounds is the body's axis-aligned bounding box. Root Body.Bounds
	// converts it to the public Box form.
	Bounds measurement.Box
	// Kind says whether the body is a solid or a sheet. Root Body.Kind
	// converts it to the public BodyKind form.
	Kind BodyKind
	// Doc is the node of the document that owns (or owned) the body, nil for
	// a body built outside any document. Root Body.Document maps it back to
	// its handle.
	Doc *Document
	// Lumps are the nodes of the body's disjoint pieces. Root Body.Lumps
	// maps them back to their handles.
	Lumps []*Lump
	// Owner is the root Body handle that holds this node by value. Root
	// sets it when the handle is born and maps a node back to its handle
	// through it; nothing else writes it.
	Owner any
	// prismBuildSeal retains bounded immutable native-prism face evidence.
	prismBuildSeal *prismBuildSeal

	// Payload is the evaluator's own record of how this body was built —
	// what Transform re-evaluates under a composed motion
	// (agent-docs/evaluator-design.md §8). Nil for a body this evaluator did not
	// build.
	Payload Payload
}

// RequireGeometry checks that a node can cross into a geometry reader.
func (b *Body) RequireGeometry() *Body {
	if b != nil && b.GeometryPending {
		panic("decad: unrealized body reached a geometry reader")
	}
	return b
}

// ReadPayload returns the evaluator record after checking that the shape is ready.
func (b *Body) ReadPayload() Payload { return b.RequireGeometry().Payload }

// ReadLumps returns the topology after checking that the shape is ready.
func (b *Body) ReadLumps() []*Lump { return b.RequireGeometry().Lumps }

// BodyKind is the root BodyKind's node form, with the same constant values:
// whether the body's boundary encloses a material region.
type BodyKind int

const (
	// BodySolid is root BodySolid.
	BodySolid BodyKind = iota
	// BodySheet is root BodySheet.
	BodySheet
)
