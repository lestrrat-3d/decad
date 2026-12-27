package decad

import (
	"context"
	"fmt"
	"math"
	"sync/atomic"

	"github.com/lestrrat-3d/decad/internal/cutshape"
	"github.com/lestrrat-3d/decad/internal/edgewedge"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/ringmemo"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// This file is the topology model of agent-docs/evaluator-design.md §3: concrete
// structs with unexported fields; the accessors of core §6/§6.1 are the whole
// public surface. Identity is the pointer, scoped to one body — never an
// index. A Body is immutable after construction, so it is safe to read from
// many goroutines (core §12).

// FeatureRef identifies the stable role that created a body, face, or edge.
// The producing operation is tracked privately so callers cannot forge or
// depend on document-local operation identities.
type FeatureRef struct {
	producer producerID
	// Role names the entity within the producing feature: "side(i,j)" (loop i, segment
	// j), "capStart", "capEnd", "body".
	Role string
}

// Surface is the sealed face-geometry set. A switch on it needs a default
// because later versions may add variants.
type Surface interface {
	Kind() SurfaceKind
	surface()
}

// SurfaceKind identifies a surface variant.
type SurfaceKind int

const (
	KindPlane SurfaceKind = iota
	KindCylinder
	KindCone
	KindSphere
	KindTorus
	KindNURBS
	KindFaceted
)

// BodyKind states what a body IS: whether its boundary encloses a material
// region. It is decided by the operation that built the body, never inferred
// from the boundary afterwards (agent-docs/surface-design.md §2.1, core §6).
type BodyKind int

const (
	// BodySolid is a body that encloses a material region. Its region
	// quantities are the question; Volume and Centroid answer once validity
	// proves the boundary closed.
	BodySolid BodyKind = iota
	// BodySheet is a body that encloses no material region. It is a boundary
	// on its own, and Volume and Centroid are ErrNotSolid for every sheet,
	// proven sound or not.
	BodySheet
)

// Plane is a planar face's geometry in the frame's UV plane.
type Plane struct{ Frame r3.Frame }

// Cylinder is a right circular cylinder. Origin lies on its axis, Axis is a
// unit direction, and Radius is its radius.
type Cylinder struct {
	Origin r3.Vec
	Axis   r3.Vec
	Radius units.Value
}

// Cone is a right circular cone. Axis points toward growing radius, and
// Radius is measured at Origin.
type Cone struct {
	Origin    r3.Vec
	Axis      r3.Vec
	Radius    units.Value
	HalfAngle units.Value
}

// Sphere is a spherical face with Center in millimetres.
type Sphere struct {
	Center r3.Vec
	Radius units.Value
}

// Torus is a toroidal face. Major measures from Center to the tube center;
// Minor is the tube radius. A spindle torus may have Major below Minor.
type Torus struct {
	Center r3.Vec
	Axis   r3.Vec
	Major  units.Value
	Minor  units.Value
}

// NURBSSurface marks a free-form face. Its control net remains private.
type NURBSSurface struct{}

// Faceted marks a polygonal face. Bound encloses the displacement from its
// held polygons to the boundary patches they represent.
type Faceted struct{ Bound units.Value }

// Kind reports KindPlane.
func (Plane) Kind() SurfaceKind { return KindPlane }

// Kind reports KindCylinder.
func (Cylinder) Kind() SurfaceKind { return KindCylinder }

// Kind reports KindCone.
func (Cone) Kind() SurfaceKind { return KindCone }

// Kind reports KindSphere.
func (Sphere) Kind() SurfaceKind { return KindSphere }

// Kind reports KindTorus.
func (Torus) Kind() SurfaceKind { return KindTorus }

// Kind reports KindNURBS.
func (NURBSSurface) Kind() SurfaceKind { return KindNURBS }

// Kind reports KindFaceted.
func (Faceted) Kind() SurfaceKind { return KindFaceted }

func (Plane) surface()        {}
func (Cylinder) surface()     {}
func (Cone) surface()         {}
func (Sphere) surface()       {}
func (Torus) surface()        {}
func (NURBSSurface) surface() {}
func (Faceted) surface()      {}

func publicSurface(s surfacegeom.Surface) Surface {
	if s == nil {
		return nil
	}
	switch v := s.(type) {
	case surfacegeom.Plane:
		return Plane(v)
	case surfacegeom.Cylinder:
		return Cylinder(v)
	case surfacegeom.Cone:
		return Cone(v)
	case surfacegeom.Sphere:
		return Sphere(v)
	case surfacegeom.Torus:
		return Torus(v)
	case surfacegeom.NURBSSurface:
		return NURBSSurface(v)
	case surfacegeom.Faceted:
		return Faceted(v)
	default:
		return borrowedSurface{inner: s}
	}
}

// borrowedSurface keeps a future private variant inspectable through Kind.
type borrowedSurface struct{ inner surfacegeom.Surface }

func (s borrowedSurface) Kind() SurfaceKind { return SurfaceKind(s.inner.Kind()) }
func (borrowedSurface) surface()            {}

// Curve is the sealed edge-geometry set. A switch on it needs a default
// because later versions may add variants.
type Curve interface{ curve() }

// Line3 is a straight edge between its vertices.
type Line3 struct{}

// Circle3 is a circular edge. Center is in millimetres, Axis is a unit
// normal to its plane, and Radius is the circle radius.
type Circle3 struct {
	Center r3.Vec
	Axis   r3.Vec
	Radius units.Value
}

// Arc3 is swept counter-clockwise about Axis from the start vertex to the end.
type Arc3 struct {
	Center r3.Vec
	Axis   r3.Vec
	Radius units.Value
}

// Ellipse3 is an elliptical arc edge. Major is the unit direction of its
// semi-major axis in the plane normal to Axis. An edge whose start and end
// vertex are one vertex is the whole ellipse.
type Ellipse3 struct {
	Center, Axis, Major  r3.Vec
	SemiMajor, SemiMinor units.Value
}

// FilletMiter3 is the intersection edge of two analytic fillet patches.
type FilletMiter3 struct{}

// CylinderCrossing is the closed edge where a round bore's wall passes a round
// shaft's wall. Shaft and Bore are the two cylinders, and Far is true for the
// mouth at which the bore's axis, followed along Bore.Axis, leaves the shaft.
// Bound encloses the distance between the curve those two cylinders define and
// the true edge.
type CylinderCrossing struct {
	Shaft, Bore Cylinder
	Far         bool
	Bound       units.Value
}

// NURBSCurve marks a free-form edge. Its control points remain private.
type NURBSCurve struct{}

// FacetedCurve is a polygonal edge. Bound encloses the displacement from its
// held chord chain to the curve it represents.
//
// Known gap: after a cut that only grazes a curved face, part of the true curve
// can lie farther than Bound from the chain. In one cut of a unit cylinder held as
// 16 facets, by the plane y = 1 - z/1000, Bound is about 0.197 mm while the true
// rim point (0, 1, 0) lies more than 4.815 mm from the chain.
type FacetedCurve struct{ Bound units.Value }

func (Line3) curve()            {}
func (Circle3) curve()          {}
func (Arc3) curve()             {}
func (Ellipse3) curve()         {}
func (FilletMiter3) curve()     {}
func (CylinderCrossing) curve() {}
func (NURBSCurve) curve()       {}
func (FacetedCurve) curve()     {}

func publicCurve(c surfacegeom.Curve) Curve {
	if c == nil {
		return nil
	}
	switch v := c.(type) {
	case surfacegeom.Line3:
		return Line3(v)
	case surfacegeom.Circle3:
		return Circle3(v)
	case surfacegeom.Arc3:
		return Arc3(v)
	case surfacegeom.Ellipse3:
		return Ellipse3(v)
	case surfacegeom.FilletMiter3:
		return FilletMiter3(v)
	case surfacegeom.CylinderCrossing3:
		return CylinderCrossing{Shaft: Cylinder(v.Shaft), Bore: Cylinder(v.Bore), Far: v.Far, Bound: v.Bound}
	case surfacegeom.NURBSCurve:
		return NURBSCurve(v)
	case surfacegeom.FacetedCurve:
		return FacetedCurve(v)
	default:
		return borrowedCurve{inner: c}
	}
}

type borrowedCurve struct{ inner surfacegeom.Curve }

func (borrowedCurve) curve() {}

// Vertex is a topological point.
type Vertex struct {
	_ noCopy
	// n is the node data internal packages read and build (internal/topo).
	n topo.Vertex
}

// Position returns the vertex position in millimetres — a computed
// coordinate, so it is bounded (core §6). A vertex read from a recorded
// coordinate is Exact with a zero bound. A vertex at a COMPUTED coordinate
// carries that computation's own proven displacement wherever the payload
// tracks one: a boolean-built vertex carries the tessellation's chord bound;
// a cap-loop chamfer's cap-level feet, which a float offset solve places
// (agent-docs/modify-design.md Part R §8.4), carry that solve's own displacement; and
// a PLACED loft's vertex, re-lifted from the record under a rigid motion,
// carries that motion's own rounding (agent-docs/loft-design.md §5) — a recorded
// coordinate the identity transform leaves alone is the zero-bound case of
// that same rule, not an exception to it. An analytic prism's, revolve's,
// cap-loop chamfer's, brep's or patch's own rim/junction/cap vertex carries
// the rounding its own lift through the payload's frame and accumulated
// placement committed, measured exactly for that vertex
// (proofbound.ExactFrameLiftRound, revolvemesh.RevolveLift.SweptPointGap;
// agent-docs/evaluator-design.md §8). A rim vertex where two recorded walks meet
// also carries the bound that reaches the points BOTH walks denote there —
// each walk's own end bound plus the gap between their held ends
// (boundarywalk.JunctionVertex; agent-docs/evaluator-design.md §3) — so a cut
// junction, a trimmed line end and a circle seam whose centre plus radius
// rounds are never Exact. A revolve's vertex is measured against its
// recorded plane point rotated about the recorded axis by the angle the
// record states, so the same bound also covers the float axis coordinates it
// was placed from, a radius snapped onto the axis, and the axis's own anchor
// and direction error (agent-docs/evaluator-design.md §6). The frame origin is
// part of that lift: a sketch plane whose axes are the world's own still
// rounds origin.X + u whenever the sum is not representable, and a body built
// far away and placed back keeps the far lift's rounding. A lift that is exact
// for the coordinates at hand — an integer origin and integer coordinates
// under the identity placement, for one — charges nothing.
// A swept vertex is read from two independent coordinates and carries what each
// was read from: its plane-local pair from the section, and its sweep level from
// the extent. A level a ToFace or ThroughAll stop resolved in float, a magnitude
// rescaled from a non-base unit, and a chamfered end's setback are all COMPUTED
// levels, and each carries its own proven displacement into the vertex
// (extrude.go's z0Delta/z1Delta). Being feature-built is not by itself a claim
// of exactness: what the coordinate was READ FROM is.
func (v *Vertex) Position() VecMeasurement {
	exactness := Exact
	if v.n.Bound.Mag() != 0 {
		exactness = Approximate
	}
	if w := v.n.WideBound(); w != nil {
		return VecMeasurement{Value: v.n.Position, Exactness: Approximate, Bound: w.Length(v.n.Bound)}
	}
	return VecMeasurement{Value: v.n.Position, Exactness: exactness, Bound: v.n.Bound}
}

// CoEdge is one directed use of an Edge by a Loop. Its Start and End follow
// the loop walk, which may oppose the underlying Edge's global Start-to-End
// orientation.
type CoEdge struct {
	// n is the node data internal packages read and build (internal/topo).
	n topo.CoEdge
}

// Edge returns the shared topological edge this loop use traverses.
func (ce CoEdge) Edge() *Edge { return edgeHandle(ce.n.Edge) }

// Start returns the vertex where this loop use starts. It returns nil for the
// zero CoEdge.
func (ce CoEdge) Start() *Vertex { return vertexHandle(topobuild.CoEdgeStart(ce.n)) }

// End returns the vertex where this loop use ends. It returns nil for the zero
// CoEdge.
func (ce CoEdge) End() *Vertex { return vertexHandle(topobuild.CoEdgeEnd(ce.n)) }

// IsForward reports whether this loop use walks from Edge.Start to Edge.End.
// False means it walks from Edge.End to Edge.Start.
func (ce CoEdge) IsForward() bool { return ce.n.Forward }

// Edge is a topological edge: a tagged curve between two vertices, with the
// faces adjacent to it.
type Edge struct {
	_ noCopy
	// n is the node data internal packages read and build (internal/topo).
	n topo.Edge
}

// Curve returns the edge's tagged geometry.
func (e *Edge) Curve() Curve {
	c := publicCurve(e.n.Curve)
	if f, ok := c.(FacetedCurve); ok {
		w := e.wide()
		if w == nil {
			// Its true points lie within its own bound of the chain, or within the corner's reach of the corner.
			w = topo.UnplacedWide(e.n.Start, e.n.End)
		}
		if w != nil {
			f.Bound = w.Length(f.Bound)
			return f
		}
	}
	return c
}

// wide is the wide bound of the edge's body, nil on a proven one.
func (e *Edge) wide() *topo.WideBound {
	if len(e.n.Faces) == 0 || e.n.Faces[0].Body == nil {
		return nil
	}
	return e.n.Faces[0].Body.SettledWide(context.Background())
}

// lengthWide is the wide bound the edge's length is read under: that of its body, or the body's late one where the edge
// ends at an unplaced corner. A corner's reach bounds where the edge ends and not how long it is, so the reach of the
// whole body stands in.
func (e *Edge) lengthWide() *topo.WideBound {
	if w := e.wide(); w != nil {
		return w
	}
	if topo.UnplacedWide(e.n.Start, e.n.End) == nil {
		return nil
	}
	return lateWide(e.n.Faces[0].Body)
}

// lateWide is the bound a reading of n takes that no proof covers: its late wide bound, or one that says nothing.
func lateWide(n *topo.Body) *topo.WideBound {
	if n.LateWide != nil {
		return n.LateWide
	}
	return &topo.WideBound{Reach: math.MaxFloat64, Area: math.MaxFloat64}
}

// Start returns the edge's start vertex.
func (e *Edge) Start() *Vertex { return vertexHandle(e.n.Start) }

// End returns the edge's end vertex.
func (e *Edge) End() *Vertex { return vertexHandle(e.n.End) }

// Faces returns the faces adjacent to this edge. What len(Faces()) means is
// read per body kind (agent-docs/surface-design.md §2.2, core §6.1): on a
// BodySolid, one adjacent face is non-manifold; on a BodySheet, one adjacent
// face is a FREE edge — the boundary of the sheet, and the expected shape —
// which IsFree reports and the Free() predicate selects. Two is an interior
// edge on either kind; three or more is non-manifold on either.
func (e *Edge) Faces() []*Face { return faceHandles(e.n.Faces) }

// IsConvex reports the edge's convexity under decad's WALKED-BOUNDARY
// convention — a decided answer, not an approximation of one (core §6). It is
// the sense of the 2D profile walk that produced the edge, NOT the 3D material
// angle across it; the two agree where two walls meet and part company at a
// rim.
//
// An edge whose [Edge.Wedge] reads reflex is never convex: a boss root, a notch
// floor or an inside corner reads concave. Every other edge reads the walk
// described below, which also answers an edge whose wedge is undecided.
//
// Every profile is walked with the material on the left: the outer loop
// counter-clockwise, every hole clockwise (internal/momentregion). Three classes of edge
// read that walk:
//
//   - A JUNCTION edge, where two walls meet, is convex when the walk turns
//     left there — the material wedge closes to less than a half turn — and
//     concave when it turns right. This one is also the material angle. A
//     tangent junction, one that turns by no more than a sine of 1e-9, turns
//     neither way: IsConvex is false there and neither Convex() nor Concave()
//     picks it.
//   - A RIM edge, a wall's own copy in a cap plane, takes the sense of the
//     wall it runs along: a CIRCULAR wall by its own turn — walked
//     counter-clockwise convex, clockwise concave — and a STRAIGHT wall, which
//     turns not at all, by the role of the loop it belongs to: outer convex,
//     hole concave.
//   - The on-axis edge shared by both caps of a partial revolve is convex when
//     the sweep is less than a half turn: there the two caps ARE the adjacent
//     faces, and the sweep is the angle between them.
//
// [Stitch] reads two kinds of edge anew: an edge it welded, and an edge
// between two faces of a sheet it turned over. A line or circular edge whose
// faces are proven to meet smoothly is a tangent junction. Otherwise, where the
// faces decide the material angle, such an edge is convex when that angle, on
// the side the body keeps, is under a half turn. Where they do not, a welded edge can keep the rim flag of its first sheet,
// and a straight edge of a turned sheet is convex only if it was concave
// before and its faces are proven to meet at an angle. On a body whose every face is a [Plane] with
// straight edges and a normal bound of zero, the two held normals decide a
// welded edge that its two faces walk in opposite directions. They do so
// without that proof, and two equal ones make a tangent junction.
//
// So a HOLE's rim edges are CONCAVE, and so are the rim edges of a concave
// round bitten out of the outer boundary — even though the material across
// such a rim is a plain quarter-turn wedge a chamfer could take. Convexity
// here is the walk's answer, not the wedge's: Concave() picks a hole's rim,
// Convex() never does.
//
// A free-form rim edge whose wall is not proven to turn one way throughout,
// as where a spline has an inflection, is neither: IsConvex is false,
// ConvexityUndecided is true, and Convex() and Concave() both skip it.
func (e *Edge) IsConvex() bool { return edgewedge.Convex(edgeNode(e)) }

// ConvexityUndecided reports a free-form rim edge that IsConvex decides neither
// way: its wall turns both ways, or is not proven to turn one way throughout.
func (e *Edge) ConvexityUndecided() bool { return e.n.ConvexityUndecided }

// EdgeWedge is the material wedge across an edge, which Edge.Wedge reads.
type EdgeWedge int

const (
	// WedgeUndecided is an edge whose wedge this evaluator does not read, or
	// whose reading its proven normal bounds do not decide.
	WedgeUndecided EdgeWedge = iota
	// WedgeSalient is an edge whose material angle is under a half turn: a
	// box's outer edge, a boss's top rim, a hole's rim.
	WedgeSalient
	// WedgeReflex is an edge whose material angle is over a half turn: a boss
	// root, an inside corner.
	WedgeReflex
)

// String returns "undecided", "salient" or "reflex".
func (w EdgeWedge) String() string {
	switch w {
	case WedgeSalient:
		return "salient"
	case WedgeReflex:
		return "reflex"
	default:
		return "undecided"
	}
}

// Wedge reads the MATERIAL wedge across the edge: whether the solid's material
// angle there is reflex or salient. A WedgeReflex edge is never IsConvex. A
// salient edge can still read concave by IsConvex, which keeps a walked
// boundary's sense there: a hole's rim is concave by IsConvex but
// WedgeSalient.
//
// It answers only where the two faces' outward normals (Face.NormalAt) decide
// the sign of their turn beyond their proven bounds at every end of the edge,
// and only for an edge whose angle cannot change along it: a line between two
// planes, a line between a plane and a cylinder parallel to it, and a circle
// or arc on a plane normal to its axis meeting a coaxial cylinder, cone,
// sphere or torus. Every other edge is WedgeUndecided: a tangent junction, an
// edge of a Faceted face, a FacetedCurve edge, a line between two cylinders,
// and a free or non-manifold edge.
func (e *Edge) Wedge() EdgeWedge {
	switch edgewedge.Of(edgeNode(e)) {
	case edgewedge.Salient:
		return WedgeSalient
	case edgewedge.Reflex:
		return WedgeReflex
	default:
		return WedgeUndecided
	}
}

// IsFree reports whether exactly one face is adjacent to this edge — a
// sheet's boundary, and the expected shape there (agent-docs/surface-design.md
// §2.2). On a BodySolid the same count of one is non-manifold rather than
// free; IsFree only names the count Faces reports, and Faces's own doc comment
// states the per-kind reading in full.
func (e *Edge) IsFree() bool { return len(e.n.Faces) == 1 }

// Length returns the edge's length: Exact only when the analytic result is
// proved exactly representable, otherwise Approximate with its evaluation
// bound. A boolean-built straight rim (two planar sources) carries its proven
// chord bound. A boolean rim on a curved source has a true length the chord
// chain provably understates by an amount this evaluator cannot bound, so it
// is ErrUnsupported — an honest refusal, never an understated Bound. A
// cap-loop chamfer's miter ruling is the same refusal one construction over:
// where either carrier meeting at the corner is circular, the ruling's tagged
// chord understates the curved locus the exact offset family denotes
// (agent-docs/modify-design.md Part R §8.3), and a corner whose locus enclosure this
// evaluator cannot build refuses the same way rather than publish an
// understated Bound. A rim of a Loft that was built from straight chords is
// that chord, and reads its length. A CylinderCrossing edge reads the length
// of the curve its two cylinders define, computed on the first call, where
// both are proven round under one map, and refuses otherwise.
//
// Known gap: a cut that only grazes a curved face can leave a kept straight
// edge's length too large, because it does not cover a part removed between the
// round cutter's flat facets and its true surface. In one such cut the true cutter
// splits the edge into two pieces of about 5.87357 mm in total, while Length reads
// 6 mm with a bound below 3e-15 mm.
func (e *Edge) Length() (Measurement, error) {
	if later := e.n.LengthLater; later != nil {
		if length, ok := later(); ok {
			return Measurement{Value: units.Millimeters(length.Value), Exactness: Approximate, Bound: units.Millimeters(length.Bound)}, nil
		}
	}
	if e.n.LengthUnbounded {
		return Measurement{}, fmt.Errorf(`%w: this edge's true length has no proven bound this evaluator can publish`, ErrUnsupported)
	}
	if w := e.lengthWide(); w != nil {
		bound, ok := e.n.WideLengthBound(w)
		if !ok {
			return Measurement{}, fmt.Errorf(`%w: this edge's true length has no proven bound this evaluator can publish`, ErrUnsupported)
		}
		return Measurement{Value: units.Millimeters(e.n.Length), Exactness: Approximate, Bound: units.Millimeters(bound)}, nil
	}
	return Measurement{
		Value:     units.Millimeters(e.n.Length),
		Exactness: measurement.ExactnessOf(e.n.LengthBound),
		Bound:     units.Millimeters(e.n.LengthBound),
	}, nil
}

// Loop is one boundary loop of a face.
type Loop struct {
	_ noCopy
	// n is the node data internal packages read and build (internal/topo).
	n topo.Loop
}

// IsOuter reports whether this is the face's outer boundary; false for a
// hole.
func (l *Loop) IsOuter() bool { return l.n.Outer }

// CoEdges returns the loop's directed edge uses in walk order. The returned
// slice is a copy; each CoEdge is an immutable view of the loop's stored use.
func (l *Loop) CoEdges() []CoEdge { return coedgeHandles(l.n.CoEdges) }

// Edges returns the loop's edges in walk order. It is the compatibility view
// of CoEdges: the same edge identities in the same order, without direction.
func (l *Loop) Edges() []*Edge { return loopEdges(&l.n) }

// Face is a topological face: a tagged surface bounded by loops.
type Face struct {
	_ noCopy
	// n is the node data internal packages read and build (internal/topo).
	n topo.Face
}

// NormalAt returns the face's outward normal at p. A planar wall or cap of a
// straight prism's own build has its bound proven against the direction the
// prism's record gives it. Where that record's direction has no provable
// length, and for every other face unless said below, the bound combines the
// arithmetic proof for the normal of the face's tagged surface
// (normal_bound.go) and any proven departure of the surface actually carried
// from that tag (normalBound). A revolve wall's or cap's bound is instead
// proven against the surface its record denotes (topo.Face.Denoted), which covers
// its tag's departure and the arm's arithmetic at once. It is Exact only when the
// whole bound is zero. A point that gives the surface no direction is
// ErrDegenerate. A reading whose own enclosure cannot separate the direction
// from zero is ErrUnsupported.
//
// The five analytic variants — Plane, Cylinder, Cone, Sphere and Torus — are
// the whole set this answers for. Any other tagged surface is ErrUnsupported:
// a NURBSSurface for the reason agent-docs/spline-design.md §7 owns, and a Faceted
// face — the tag every boolean-produced face carries — because its answer
// waits on the faceted certificate stage
// (agent-docs/payload-verification-design.md §5.4, §13).
func (f *Face) NormalAt(p r3.Vec) (VecMeasurement, error) {
	m, err := topobuild.NormalAt(&f.n, p)
	return m, err
}

// wide is the wide bound of the face's body, nil on a proven one.
func (f *Face) wide() *topo.WideBound {
	if f.n.Body == nil {
		return nil
	}
	return f.n.Body.SettledWide(context.Background())
}

// Surface returns the face's tagged geometry.
func (f *Face) Surface() Surface {
	s := publicSurface(f.n.Surface)
	if faceted, ok := s.(Faceted); ok {
		wide := f.wide()
		if wide == nil {
			// Its true points lie within its own bound of the held ones, or within a corner's reach of that corner.
			wide = f.n.CornerWide()
		}
		if wide != nil {
			faceted.Bound = wide.Length(faceted.Bound)
			return faceted
		}
	}
	return s
}

// Loops returns the face's boundary loops, the outer loop first.
func (f *Face) Loops() []*Loop { return loopHandles(f.n.Loops) }

// Edges returns the face's edges across all loops.
func (f *Face) Edges() []*Edge {
	var out []*Edge
	for _, l := range f.n.Loops {
		out = append(out, loopEdges(l)...)
	}
	return out
}

// Area returns the face's area: Exact only when the result is proved exactly
// representable. Analytic float evaluation and boolean-built Faceted faces
// return Approximate with their proven bounds. A wall face of a Loft that was
// built from straight chords reads that straight piece; a Loft's cap bound
// covers the curve its profile records.
func (f *Face) Area() (Measurement, error) {
	held := f.heldArea()
	if exact, ok := f.writtenArea(); ok {
		return measurement.Narrower(held, exact), nil
	}
	return held, nil
}

// heldArea is the area f's own body states for it. The root owns the handle that reads the body's wide bound.
func (f *Face) heldArea() Measurement {
	// The patches bound the area the operands have near them, which holds for each face (topo.Body.StatedWide).
	if f.n.Body != nil {
		if wide := f.n.Body.StatedWide(context.Background()); wide != nil {
			return wide.AreaReading(f.n.Area, f.n.AreaBound)
		}
	}
	bound := f.n.AreaBound
	if f.n.Body != nil {
		if more := f.n.Body.SurfaceArea(context.Background()); more > 0 {
			bound = proofbound.AbsSumUpper(bound, more)
		}
	}
	return Measurement{
		Value:     units.SquareMillimeters(f.n.Area),
		Exactness: measurement.ExactnessOf(bound),
		Bound:     units.SquareMillimeters(bound),
	}
}

// Centroid returns the area centroid of a face with a proved certificate.
// Point-loft far caps, their planar Split caps, the planar faces of a
// SolidFromMesh body and the flat faces with straight edges of a prism or a
// line-only blind Cut whose corners are exact floats provide one.
// Other faces currently return ErrUnsupported.
func (f *Face) Centroid() (VecMeasurement, error) {
	if !f.n.HasCentroid {
		if m, ok := straightFaceCentroid(f); ok {
			return m, nil
		}
		return VecMeasurement{}, fmt.Errorf("%w: this face has no bounded area centroid", ErrUnsupported)
	}
	if wide := f.wide(); wide != nil {
		return widerPoint(f.n.Centroid, wide), nil
	}
	if f.n.Body != nil && f.n.CornerWide() != nil {
		// No proof says how far the centroid follows a corner that slides.
		return widerPoint(f.n.Centroid, lateWide(f.n.Body)), nil
	}
	return f.n.Centroid, nil
}

// widerPoint widens the bound of a point of an unproven body's hull.
func widerPoint(m VecMeasurement, w *topo.WideBound) VecMeasurement {
	return VecMeasurement{Value: m.Value, Exactness: Approximate, Bound: w.Length(m.Bound)}
}

// isPlanar reports whether the face this evaluator holds is FLAT: an analytic
// Plane is by construction, and a Faceted face is when every source it descends
// from was. It is not the same question as the surface tag.
func (f *Face) isPlanar() bool {
	return f.n.Surface.Kind() == surfacegeom.KindPlane || f.n.HeldPlanar
}

// Origins returns every feature role that created this face —
// canonicalization may merge coplanar faces, and a merged face carries ALL
// contributing roles (core §6.1). A mesh Boolean merges adjacent exactly coplanar faces of its two
// operands (agent-docs/union-face-merge-design.md), so such a face lists both operands' roles. A face of an analytic Boolean result also
// carries the roles of the operand face it lies inside or, where it is flat and several operand faces
// merged into it, of each one that provably shares area with it (agent-docs/prism-boolean-design.md §11).
func (f *Face) Origins() []FeatureRef { return featureRefsOf(f.n.AllOrigins()) }

// FaceShell is a connected set of faces.
type FaceShell struct {
	_ noCopy
	// n is the node data internal packages read and build (internal/topo).
	n topo.FaceShell
}

// IsVoid reports whether the shell bounds an internal cavity. IsVoid and
// IsOpen are independent questions and neither implies the other
// (agent-docs/surface-design.md §2.2): a void solid shell and an open sheet shell
// are both ordinary states, and nothing rules out either combination.
func (s *FaceShell) IsVoid() bool { return s.n.Void }

// IsOpen reports whether the shell has at least one free edge
// (agent-docs/surface-design.md §2.2). IsOpen and IsVoid are independent questions
// and neither implies the other. A solid's shell is never open; a
// surface-result feature's sheet shell reports true wherever its build
// omitted a closing face and left a rim with no second face to pair it with
// (extrude.go, internal/revolveplan/build.go), and false for a closed sheet that mints no
// such rim — a full revolution (agent-docs/surface-design.md Table W).
func (s *FaceShell) IsOpen() bool { return s.n.Open }

// Faces returns the shell's faces.
func (s *FaceShell) Faces() []*Face { return faceHandles(s.n.Faces) }

// Lump is a connected solid piece of a body.
type Lump struct {
	_ noCopy
	// n is the node data internal packages read and build (internal/topo).
	n topo.Lump
}

// Shells returns the lump's shells, the outer shell first.
func (l *Lump) Shells() []*FaceShell { return faceShellHandles(l.n.Shells) }

// Body is an immutable solid: every operation returns a new one, and the
// input body is retired from its document (core §6).
type Body struct {
	// n is the node data internal packages read and build (internal/topo).
	n         topo.Body
	placement *prismPlacement
	cut       *cutShape // a thread built directly: today's cut, for operations
	cutOf     *Body     // on that cut's private handle: the thread
	// spare is the recipe of the ordinary Boolean result of a body with an exact record (mesh_retry.go).
	spare *cutShape
	// readView is the faceted view of an exact run chamfer that its readers take (run_chamfer.go).
	readView cutshape.Cell[Body]
	// written is the recipe of the exact record that the STEP writer writes of this mesh (keepWritten). Nothing else
	// reads it, and no image or later result takes it.
	written *cutShape
	// onFaces is the last mesh of a cut and the same mesh on this body's faces (onOwnFaces).
	onFaces atomic.Pointer[[2]*Mesh]
	// faces is a second recipe of a turned bore's mesh, of its moved faces, for a run on meshes that spare refused.
	faces *cutShape
	// fromMeshes notes that the run which made the body read the meshes of the bodies with a recipe.
	fromMeshes bool
	// facesRun is the run that made the body where it read faces meshes: it says which shape each operand was read as.
	facesRun *facesRun
	// blindProof binds the private blind Cut to its source history and ledger.
	blindProof    *blindGroupProof
	upperRimProof *upperRimProof

	// pairReports keeps the recent ContactPair reports this body is the
	// first operand of; it changes no outcome either. ContactPair stores each
	// report once and hands out copies.
	pairReports ringmemo.Memo[pairReportKey, *nodeContactReport]
	// digest memoizes Digest (body_digest.go). It is a cache the digest
	// itself leaves out.
	digest atomic.Pointer[bodyDigestMemo]
}

// Document returns the document that owns (or owned) this body.
func (b *Body) Document() *Document { return documentHandle(b.n.Doc) }

// Origin returns the feature that created this body.
func (b *Body) Origin() FeatureRef { return featureRefOf(b.n.Origin) }

// Lumps returns the body's disjoint pieces; more than one means the body is
// disconnected.
func (b *Body) Lumps() []*Lump { return lumpHandles(ownNode(b).ReadLumps()) }

// Shells returns the body's shells across all lumps.
func (b *Body) Shells() []*FaceShell {
	var out []*FaceShell
	for _, l := range ownNode(b).ReadLumps() {
		for _, s := range l.Shells {
			out = append(out, faceShellHandle(s))
		}
	}
	return out
}

// Faces returns the body's faces across all shells.
func (b *Body) Faces() []*Face {
	var out []*Face
	for _, l := range ownNode(b).ReadLumps() {
		for _, s := range l.Shells {
			for _, f := range s.Faces {
				out = append(out, faceHandle(f))
			}
		}
	}
	return out
}

// Edges returns the body's edges, deduplicated.
func (b *Body) Edges() []*Edge {
	nodes := topobuild.Edges(ownNode(b))
	if len(nodes) == 0 {
		return nil
	}
	out := make([]*Edge, len(nodes))
	for i, n := range nodes {
		out[i] = edgeHandle(n)
	}
	return out
}

// Vertices returns the body's vertices, deduplicated.
func (b *Body) Vertices() []*Vertex {
	nodes := topobuild.Vertices(ownNode(b))
	if len(nodes) == 0 {
		return nil
	}
	out := make([]*Vertex, len(nodes))
	for i, n := range nodes {
		out[i] = vertexHandle(n)
	}
	return out
}

// Kind reports what the body IS: BodySolid or BodySheet
// (agent-docs/surface-design.md §2.1). Kind says what the body is; IsSolid says
// whether its operation built a closed solid. A BodySheet with IsSolid() == true is never produced —
// a sheet encloses no material region, so no evaluator may prove one a solid.
func (b *Body) Kind() BodyKind { return BodyKind(b.n.Kind) }

// IsSolid reports whether the body's operation built a closed solid (core §6).
// It does not claim the boundary is free of contact with itself.
// [Document.Verify] judges that and reports a body that fails as invalid or
// undecided, while IsSolid stays true.
func (b *Body) IsSolid() bool { return b.n.Solid }

// Bounds returns the body's axis-aligned bounding box, as tight as the
// evaluator can prove, reporting its own exactness (core §6). Where a corner of
// a mesh Boolean has no proven position, its Bound reaches past the whole body
// (agent-docs/faceted-vertex-bounds-design.md §3.2.2).
func (b *Body) Bounds() (Box, error) {
	n := ownNode(b)
	if _, err := heldBoundsOf(n); err != nil {
		return Box{}, err
	}
	return n.PublishedBounds(context.Background()), nil
}

// heldBounds is the box an operation of this package reads to size its tools and place bodies. On a body with an
// unproven corner its bound assumes the missing proof, as the operation's own result does.
func (b *Body) heldBounds() (Box, error) { return heldBoundsOf(bodyNode(b)) }

func heldBoundsOf(n *topo.Body) (Box, error) {
	if topo.UnprovenSheet(n) {
		return Box{}, fmt.Errorf(`%w: a face of this sheet chords a curve with no proven allowance`, ErrUnsupported)
	}
	return n.Bounds, nil
}

// Volume returns the volume its operation built the body to enclose. A body that
// is not a solid encloses none: ErrNotSolid, never zero (core §4/§6). The value
// and its bound describe an enclosed region only when [Document.Verify] reports
// the body valid.
func (b *Body) Volume() (Measurement, error) {
	n := ownNode(b)
	if !n.Solid {
		return Measurement{}, ErrNotSolid
	}
	if wide := derivedWide(n); wide != nil {
		// The true body lies within Reach of any one held point.
		ball := min(math.MaxFloat64, proofbound.ProductUpper(4.2*wide.Reach, proofbound.ProductUpper(wide.Reach, wide.Reach)))
		return measurement.CubicMillimeters(n.Volume.Value.Base(), max(n.Volume.Bound.Base(), n.Volume.Value.Base(), ball)), nil
	}
	return n.PublishedVolume(context.Background()), nil
}

// derivedWide is the wide bound of a body whose volume and centroid proofs read an unproven boundary
// (topo.WideBound.Derived), nil for any other.
func derivedWide(n *topo.Body) *topo.WideBound {
	if (n.Wide == nil || !n.Wide.Derived) && (n.LateWide == nil || !n.LateWide.Derived) {
		return nil
	}
	if wide := n.SettledWide(context.Background()); wide != nil && wide.Derived {
		return wide
	}
	return nil
}

// Area returns the total surface area of the body's boundary. A body whose Cut left a
// round cavity reads it from the exact record of that Cut where that is narrower.
func (b *Body) Area() (Measurement, error) {
	held := ownNode(b).PublishedArea(context.Background())
	if record := b.writtenRecord(); record != nil {
		exact := ownNode(record).PublishedArea(context.Background())
		return measurement.Narrower(held, exact), nil
	}
	return held, nil
}

// Centroid returns the centroid of the region [Body.Volume] measures, on the
// same condition. A body that is not a solid has none: ErrNotSolid.
func (b *Body) Centroid() (VecMeasurement, error) {
	n := ownNode(b)
	if !n.Solid {
		return VecMeasurement{}, ErrNotSolid
	}
	if wide := derivedWide(n); wide != nil {
		return widerPoint(n.Centroid, wide), nil
	}
	return n.Centroid, nil
}

// originRefs returns a copy of the face's own origin roles in their internal
// form, nil when it has none. Origins publishes them followed by the
// operand roles an analytic Boolean proved the face lies inside (prism-boolean
// §11).
func (f *Face) originRefs() []provenance.Ref { return append([]provenance.Ref(nil), f.n.Origins...) }

// featureRefOf is the public form of an internal provenance reference.
func featureRefOf(r provenance.Ref) FeatureRef { return FeatureRef{producer: r.Producer, Role: r.Role} }

// refOf is the internal form of a public FeatureRef.
func refOf(f FeatureRef) provenance.Ref { return provenance.Ref{Producer: f.producer, Role: f.Role} }

// featureRefsOf copies rs into their public form. It returns nil for an empty
// input, as append([]FeatureRef(nil), ...) does.
func featureRefsOf(rs []provenance.Ref) []FeatureRef {
	if len(rs) == 0 {
		return nil
	}
	out := make([]FeatureRef, len(rs))
	for i, r := range rs {
		out[i] = featureRefOf(r)
	}
	return out
}
