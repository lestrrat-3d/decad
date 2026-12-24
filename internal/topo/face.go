package topo

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/surfacenormal"
	"github.com/lestrrat-3d/r3"
)

// CapRecord is the record a planar cap face denotes: the plane-local level Z
// carried through Frame and Xform, every held value read as an exact rational.
// The face lies on {Xform(O + u*U + v*V + Z*N) : u, v real}, displaced from it
// along its normal by at most the face's AxialDelta. It is immutable once a
// producer sets it.
//
// ZDenoted is the exact level Z denotes, where the producer records one
// (agent-docs/prism-boolean-design.md Part S §2.1): the face then lies on the same
// plane taken at ZDenoted. nil records nothing, and a reader falls back to Z
// and AxialDelta.
type CapRecord struct {
	Frame    r3.Frame
	Xform    r3.Transform
	Z        float64
	ZDenoted *big.Rat
}

// Under is the plane record of a copy placed by xform: r itself under the
// identity placement, and nil under any other, since the copy then denotes
// the exact image of r's plane under xform and a held composition of the two
// transforms is not that image. A nil r answers nil.
func (r *CapRecord) Under(xform r3.Transform) *CapRecord {
	if r == nil || xform != r3.Identity() {
		return nil
	}
	return r
}

// SplitFace is one true face that a mesh holds as several faces, such as a flat
// bevel whose triangles rounding leaves off one plane. The faces share the
// pointer (agent-docs/faceted-vertex-bounds-design.md §3.2.1). Trimming, moving
// or scaling a body keeps what it states.
type SplitFace struct {
	// Part is the producer's number for the face.
	Part int
}

// PlaneRim states that a face's true patch meets a plane in exactly one circle
// and lies on one side of that plane (agent-docs/faceted-source-retention-design.md
// §3.6). O, N, C and R are floats read as exact rationals.
//
// Claim P: every point the true patch shares with the plane
// P = {x : (x - O)·N = 0} lies on the circle in P with centre C and radius R.
// C lies in P exactly and N is not zero. The claim holds for every subset of
// the true patch, so a face that is part of the patch keeps it.
//
// Claim S: Side is +1 or -1, the sign of (x - O)·N on the half-space that holds
// the whole true patch (closed), or 0 when the record states no side. It is a
// property of the true patch too, so every subset keeps it.
//
// Bound is a distance in millimetres, at least zero, that loosens both circle claims: Claim P reads "every point the
// true patch shares with P lies within Bound of the circle (C, R)", and Claim C reads "every point at depth
// 0 <= t <= H lies within Bound, radially, of the cone rho = R + K*t". Zero is the exact claim.
//
// Claim C: H is a depth in millimetres and K a slope, both zero when the
// record states none. When H > 0 and Side is not zero, every point of the true
// patch at depth 0 <= t <= H from P on side Side, t = Side*(x - O)·N/|N|, lies
// on the cone rho = R + K*t, rho the distance from the axis through C along N.
// N is a unit vector exactly when a record states Claim C. It is a property of
// the true patch too, so every subset keeps it. A record with Side 0 reads no
// Claim C.
//
// Nothing reads a held edge, a neighbour or a curve bound to decide any
// claim: they are stated by the producer and carried only by rules that keep
// the receiving patch inside the source patch.
type PlaneRim struct {
	O, N, C r3.Vec
	R       float64
	Side    int8
	K, H    float64
	Bound   float64
}

// FilletCarrier bounds the distance of a retained fillet's true patch
// from Surface, in millimeters. Its source constructor accounts for the
// rounding of its center and radii. A stale surface does not match.
type FilletCarrier struct {
	Surface  surfacegeom.Surface
	Distance float64
}

// Face is the data of the root Face handle, which holds one by value.
type Face struct {
	// prismFaceToken is behind a pointer because only a prism's faces have one, and it is larger than the
	// rest of a mesh face. nil stands for the zero token. A stored token is never written again.
	prismFaceToken  *PrismFaceToken
	meshSlab        *MeshPlaneSlab
	meshSlabOwner   *Face
	placedSlab      *PlacedSlab
	placedSlabOwner *Face
	// Area is the held surface area in millimetres².
	Area float64
	// AreaBound is the proven error bound on Area: analytic float evaluation
	// or the composed chord bound for a boolean-built Faceted face.
	AreaBound float64
	// AxialDelta is the proven displacement of this planar face along its own
	// normal. A body-relative ToFace stop carries this selected face's bound
	// into the level it computes; HasAxialDelta distinguishes an exact zero
	// from a face whose payload does not state an axial bound. On a retained
	// Cylinder tag it is the wall charge: it bounds the sum of the true wall's
	// axis offset and radius difference from the tag, the axes parallel. A
	// stacked brep's faceted view states it, and a retained edge blend's result,
	// every later Boolean, placement and similarity keep it (scaled by |s| under
	// a similarity; agent-docs/modify-design.md Part E §6.1).
	AxialDelta float64
	// HasAxialDelta reports whether the face's payload states an axial bound.
	HasAxialDelta bool
	// HasCentroid reports whether the face has its own proved area-centroid certificate.
	HasCentroid bool
	// InsetPlane marks a cavity wall whose held plane can differ in
	// position even when its normal is exact. Copies keep the marker.
	InsetPlane bool
	// ViewCharge marks a charged Cylinder wall that the stacked brep's faceted
	// view set. Only that view's charge loop sets it. An edge curve beside a
	// marked wall admits any finite AxialDelta (facetedrecord.RetainedEdgeCurve);
	// beside an unmarked one it admits only a displacement within the chain's
	// arithmetic allowance. The retained edge blend clears it on publication.
	ViewCharge bool
	// RetainedTag marks a face of a mesh Boolean result whose Surface is the
	// recorded surface of the operand face it descends from, while its loops
	// and area stay the held polygons (agent-docs/faceted-source-retention-design.md
	// §2). The tag is a bounded stand-in: NormalBound covers both the tag's
	// own departure (TagDeparture) and the held displacement of this face.
	RetainedTag bool
	// ExtentDelta is how far the true patch of a retained Plane tag lies from
	// the tag plane over this face's own extent: every point of the true patch
	// is within it of the tag. It does not hold away from the face, so it is
	// not an AxialDelta: a parallel offset everywhere. The stacked brep's
	// faceted view sets it on an oblique swept wall (agent-docs/
	// charged-window-chamfer-design.md §2), and a mesh Boolean on the face it
	// keeps of a flat patch that states a tilt (FlatPatch); both also state the
	// tilt as NormalBound and TagDeparture. A mesh Boolean carries it with the tag; a
	// placement, the shifted retry, an exact rotation and a similarity drop it
	// and keep the departed tag. Zero for every other face.
	ExtentDelta float64
	// PlacedPlane is facetedrecord.Group.PlacedPlane on a retained Plane face: the face's true piece lies in it
	// exactly while Surface equals it (agent-docs/coplanar-contact-design.md §17). nil for every other face.
	PlacedPlane *surfacegeom.Plane
	// TruePlane is facetedrecord.Group.TruePlane on a face of a mesh Boolean. A prism's straight wall carries the exact
	// statement when its recorded line proves it (prismrecord.Payload.StateWallPlane). It is nil for every other face.
	TruePlane *TruePlane
	// TrueCylinder is facetedrecord.Group.TrueCylinder on a face of a mesh Boolean, nil for every other face.
	TrueCylinder *TrueCylinder
	// TrueWall is facetedrecord.Group.TrueWall on a face of a mesh Boolean, nil for every other face.
	TrueWall *TrueWall
	// FilletCarrier applies only to this retained torus surface.
	FilletCarrier *FilletCarrier
	// FlatPatch marks a built Plane face whose true patch is a planar region
	// bounded by one loop, the true counterpart of its own loop: each true
	// vertex within its vertex's Bound, each true edge no longer than its
	// edge's Length plus LengthBound, and the true plane's unit normal within
	// NormalBound of the tag's. A route-L chamfer band's flat patch states it
	// (internal/capblend). A mesh Boolean reads it to keep the tag of such a
	// face that states a tilt (agent-docs/faceted-source-retention-design.md
	// §3.2, A2). It says nothing about a face it is not set on.
	FlatPatch bool
	// HeldPlanar records that a Faceted face descends only from PLANAR source
	// faces, so the face it stands for in the true result is flat — and a rim
	// between two such faces is a straight line, whose chord length is honest.
	// The surface TAG cannot say this for an ordinary mesh boolean: its faces
	// all read Faceted, including the ones that are plainly flat. A structural
	// boolean may instead retain a certified source Plane.
	HeldPlanar bool
	// Reversed is true when the OUTWARD (material-leaving) normal is the
	// surface's geometric normal negated — a hole's cylinder wall, whose
	// material lies outside the cylinder.
	Reversed bool
	// DenotationMayDiffer is true when the surface this face denotes may differ
	// from the surface it holds, as a flat triangle of a curved Loft wall does,
	// whatever departure is stored. A copy of the face keeps it.
	DenotationMayDiffer bool
	// ChordAllow is how far the true face may lie from the held one, in millimetres, for a face that chords a curve
	// of its Loft: every point of either is within it of the other. Its vertices' own bounds come on top. Zero for a
	// face that states no such allowance, ChordAllowUnproven for one that chords a curve with no proof. It fills the padding the four bools above leave.
	ChordAllow float32
	// NormalBound is the proven DIMENSIONLESS bound on NormalAt's own answer:
	// how far the surface this face really carries can tilt away from the
	// tagged variant the normal is computed from. It is zero for every face
	// whose own geometry IS its tag, and for a revolve wall, whose departure
	// rides in Denoted instead. It is nonzero for a revolve's cap (its
	// angular displacement, which NormalAt reads only where the cap carries
	// no denoted plane) and for a cap-loop chamfer's band patch: the
	// patch is RULED between two built directrices, and the `Cone` or `Plane`
	// it publishes is that ruled surface only to within a bound measured from
	// the numbers the body publishes for it
	// (root capblend_departure.go, agent-docs/modify-design.md Part R §8.3). The bound is a
	// world-space one, so it covers both a mitered corner's own angular skew and
	// the placement's independent rounding of every coordinate the build emits —
	// which leaves the tag even on a flat patch, and on a circular one whose two
	// windows coincide exactly. A zero term there would omit a direction
	// difference the built surface has. A band patch's bound also carries the
	// turn between that ruled surface and the wall its records denote, since
	// the cap contour it rules to is a solved offset held within a proven
	// displacement (capband.DenotedNormalAllow). NormalAt separately composes
	// its arithmetic proof (root normal_bound.go).
	NormalBound float64
	// NormalRecord is what the record of a side wall says about its tag,
	// beside NormalBound: how far a rounded tag or a displaced section leaves
	// the tag from the wall the record denotes. NormalAt alone adds it, so a
	// nonzero charge refuses nothing. A mesh Boolean carries it with the tag.
	// nil for every other face, whose reading then states no such charge.
	NormalRecord *NormalRef
	// HeldNormalBound is the normal bound a retained denoted face adds, on top
	// of its denoted proof, for facets that sit up to the face's displacement
	// from the true patch. A retained face without a denoted patch folds the
	// same term into NormalBound instead. Zero for every other face.
	HeldNormalBound float64
	// TagDeparture is the part of NormalBound that states how far the
	// retained tag itself tilts from the true surface, as a placement or
	// similarity leaves it; zero for a tag that is its operand's own
	// geometry. A later Boolean reads it back so the held-displacement term is
	// recomputed against the new face, not accumulated.
	TagDeparture float64
	// Denoted is the surface a revolve wall or cap DENOTES — a wall's
	// recorded meridian segment swept about its recorded axis, or a cap's
	// plane through that axis at its end's recorded angle, enclosed exactly
	// (surfacenormal.Revolved) — where the tag is only a float re-expression
	// of it. NormalAt judges such a face's normal against it rather than
	// against the tag, so the bound covers the tag's whole departure; nil
	// for every face whose tag is its own denotation. It is not
	// NormalBound: no dimensionless term states the departure for every p.
	// Stitch's flux arms integrate the tag, so they admit a revolve wall only
	// where its tag is exactly this surface (internal/stitchrecord/flux.go's
	// fluxTagsDenoted). The retained-plane slab reads a Plane face's tag the
	// same way (internal/booleaneval/retained_plane.go).
	Denoted *surfacenormal.Revolved
	// Surface is the face's tagged geometry in its internal variant. Root
	// Face.Surface converts it to the public variant with publicSurface.
	Surface surfacegeom.Surface
	// CapRecord is the plane this planar face denotes, nil where the producer
	// states none. A ToFace stop reads it; a face without it is not a stop.
	CapRecord *CapRecord
	// PlaneRim is the plane-and-circle claim of the face's true patch, nil
	// where no producer or carry states one (agent-docs/
	// faceted-source-retention-design.md §3.6). Nothing reads it yet.
	PlaneRim *PlaneRim
	// Split names the one true face this held face is a part of, nil where the
	// face stands for a true face of its own. An edge between two faces with
	// the same Split is a line of the mesh, and no edge of the true boundary.
	Split *SplitFace

	// Origins is every feature role that created the face, in the order they
	// were merged. A merged face carries all contributing roles. Root
	// Face.Origins converts it to the public FeatureRef form.
	Origins []provenance.Ref
	// Upstream is every operand role an analytic Boolean proved this face
	// lies inside (agent-docs/prism-boolean-design.md §11): the origins of
	// the one operand face on the same exact plane and side. A mesh Boolean,
	// a placement, a scale and the sheet operations copy it from the face
	// they descend from. It is separate from Origins, which tessellators,
	// modify ops and Boolean recognizers key on. Root Face.Origins and the
	// provenance selectors read both (AllOrigins). nil for every face no such
	// proof names.
	Upstream []provenance.Ref
	// Source is the record of the faceted group this face was assembled from,
	// nil for any other face. It only traces origin and admits nothing.
	Source *provenance.SourcePatch
	// Centroid is present only for a face with its own proved area-centroid
	// certificate; whole-group readings are not copied onto split patches.
	// Root Face.Centroid converts it to the public VecMeasurement form.
	Centroid measurement.VecMeasurement
	// Loops are the nodes of the face's boundary loops, the outer loop
	// first. Root Face.Loops maps them back to their handles.
	Loops []*Loop
	// Body is the node of the body that holds this face, nil for a face no
	// body holds. Root maps it back to its handle through Body.Owner.
	Body *Body
	// Owner is the root Face handle that holds this node by value. Root
	// sets it when the handle is born and maps a node back to its handle
	// through it; nothing else writes it.
	Owner any
}

// DenotedUnder carries a face's denoted surface onto a copy placed by xform:
// the exact image of the source face's own, never a re-reading of the copy's
// rounded tag.
func (f *Face) DenotedUnder(xform r3.Transform) *surfacenormal.Revolved {
	if f.Denoted == nil || xform == r3.Identity() {
		return f.Denoted
	}
	out := f.Denoted.Transformed(xform)
	return &out
}

// CoEdgeDirection returns f's own forward flag for its use of e, and whether f
// actually uses e at all.
func (f *Face) CoEdgeDirection(e *Edge) (bool, bool) {
	for _, l := range f.Loops {
		for _, ce := range l.CoEdges {
			if ce.Edge == e {
				return ce.Forward, true
			}
		}
	}
	return false, false
}
