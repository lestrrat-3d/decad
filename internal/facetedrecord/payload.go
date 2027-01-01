package facetedrecord

import (
	"context"
	"fmt"
	"math"
	"math/big"
	"slices"
	"unsafe"

	"github.com/lestrrat-3d/decad/internal/occupancy"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/equalbars"
	"github.com/lestrrat-3d/decad/internal/facetproof"
	"github.com/lestrrat-3d/decad/internal/flushface"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/smoothloft"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// AreaTerms holds the geometric area term of each face of the body one build made, in Faces() order, with the held
// mesh, vertex bounds, face numbering and AreaByBorder it read them from. The zero value holds none. It holds no pointer
// to the body's topology, so the payloads of two equal builds compare equal.
type AreaTerms struct {
	mesh     occupancy.Binding
	bounds   *float64
	nbounds  int
	faceOf   *int
	nfaceOf  int
	byBorder bool
	terms    []float64
}

// areaTermsOf holds terms as the ones read from fp.
func areaTermsOf(fp Payload, terms []float64) AreaTerms {
	return AreaTerms{mesh: occupancy.Bind(fp.Verts, fp.Tris), bounds: unsafe.SliceData(fp.VertexBound),
		nbounds: len(fp.VertexBound), faceOf: unsafe.SliceData(fp.FaceOf), nfaceOf: len(fp.FaceOf),
		byBorder: fp.AreaByBorder, terms: terms}
}

// Payload is the evaluator's own record of a mesh-built body: the
// held mesh, its per-facet source grouping, and the proven error terms the
// measurements compose from. It is what Transform re-evaluates under a composed
// motion (agent-docs/evaluator-design.md §8).
type Payload struct {
	SectionWalls *SectionWalls
	// Settled is what the stitch that built Verts and Tris proved of them, or
	// nil. Its reader checks that it names the slices at hand.
	Settled *topo.Settled
	// InsetRim retains the trim restriction of a rectangular tube fillet
	// through a faceted view or a disjoint mesh Boolean.
	InsetRim bool
	// SmoothRectSection is the immutable exact height curve of an original
	// rectangular LoftSections result. Placement and similarity drop it.
	SmoothRectSection *smoothloft.RectangularSection
	// SmoothHomotheticSection retains the exact base walk and height scale of
	// an original three-section whole-line LoftSections result.
	SmoothHomotheticSection *smoothloft.HomotheticSection
	// BordersInSlack says that AreaSlack already holds the area a face gains or loses along its border, so the area
	// readings leave out their own term for it (agent-docs/faceted-vertex-bounds-design.md §4.2). Only the builder of a
	// whole body can prove it. Placement, scaling and every operation that changes the mesh drop it.
	BordersInSlack bool
	// AreaByBorder says that the area bounds of the body with this payload read BorderAreaTerms. The builders set it.
	AreaByBorder bool
	// AreaTerms keeps the geometric area term the build gave each face, for AreaTerm. It is a cache: the builders set it.
	AreaTerms AreaTerms
	// AxialSectionJoin marks a proven XY section swept through one axial
	// interval. Its held vertical boundary chains retain a Z direction for
	// selectors even though their curve type remains bounded FacetedCurve.
	AxialSectionJoin bool
	// PrismPatternJoin retains immutable source and shell records for a later
	// certified local corner rewrite. Placement drops this source relation.
	PrismPatternJoin *PrismPatternJoinRecord
	// SimilaritySource marks a certified similar image of a prism, full
	// Revolve, or exact line-only stack/BRep. Rigid copies retain it;
	// booleans and modify rewrites do not.
	SimilaritySource bool
	// BooleanSimilaritySource marks the certified held mesh and source groups
	// produced by the generic mesh Boolean after its topology and volume audit.
	// Rigid placement and positive similarity retain this certificate.
	BooleanSimilaritySource bool
	// LoftProof marks a result with an operand whose mesh carries a loft's proof (topo.Mesh.LoftProof).
	// Body.Tessellate then states BoundaryBound where that is under the held mesh's bound.
	LoftProof bool
	// GridBoolean marks a Boolean result built on the grid of its operands'
	// coordinates (agent-docs/orthogonal-design.md, the Boolean part). Shell reads
	// it to tell such a body from a mesh a caller made a solid. Placement,
	// similarity and the operations that rebuild the grid retain it.
	GridBoolean bool
	// ObliqueBoss retains the two authenticated prism sources for one complete
	// plate-to-cylinder junction. A later Fillet rebuilds from these records.
	ObliqueBoss      *ObliqueBossRecord
	PrismUnionFillet *PrismUnionFilletRecord
	// ConvexChamfer rebuilds a convex cap chamfer from its prism with every bevel (Part R §8.3.3).
	// Placement, scaling, Booleans and rewrites drop it; read it through LiveConvexChamfer.
	ConvexChamfer     *ConvexChamferRecord
	CrossCylinderBore *CrossCylinderBoreRecord
	LoftCylinderJoin  *LoftCylinderJoinRecord
	LoftCylinderBore  *LoftCylinderBoreRecord
	LoftMirrorJoin    *LoftMirrorJoinRecord
	LoftMirrorCopy    *LoftMirrorPlacementRecord
	// MirrorCapGroups names the two outer-cap groups of a loft mirror join.
	// It is provenance only: every placement keeps it, so each copy mints the
	// cap roles under its own identity, whether or not the LoftMirrorCopy
	// proof survives the placement.
	MirrorCapGroups        *[2]int
	LoftMirrorCylinderJoin *LoftMirrorCylinderJoinRecord
	LoftMirrorCylinderBore *LoftMirrorCylinderBoreRecord
	// Tee is the record of a tee of one radius, which the next union or cut meshes again from the bars. Read it
	// through its Describes: a rebuilt mesh leaves it behind.
	Tee *equalbars.Tee
	// ContactAudited records a whole-mesh exact contact audit at construction.
	// PlaceMesh preserves it by checking every rounded facet after placement.
	ContactAudited bool
	// PointQueryRim describes a blend of a bored shaft's end rim for point queries. A body other than its owner
	// reads nothing from it.
	PointQueryRim *RimShaft
	// ChamferArea is the record of a prism whose corners cone cuts took off (chamfer_area.go).
	ChamferArea *ChamferAreaRecord
	// PointSection retains the authenticated Sketch source of a point loft.
	// Boolean results have nil here; ordinary placement keeps it only for an
	// exactly identity delta, and exact rotation copies drop it.
	PointSection *PointSectionRecord
	PointCone    *PointConeTrimRecord
	PointPlane   *PointPlaneSliceRecord
	// PointSimilarity records ordered images of the immutable Split source.
	PointSimilarity *PointPlaneSimilarityRecord
	// PointPlaneCapDisplacement bounds the true source cap contour against
	// each held cap ring, including every placed-basis stretch and rounding.
	PointPlaneCapDisplacement float64
	// PointPlaneSourceEligible belongs only to an original point loft or
	// freshly built Split slab. Rigid copies retain PointPlane for queries,
	// but even a round-trip copy cannot become a new structural Split source.
	PointPlaneSourceEligible bool
	// LoftFacesPrimitive identifies one certified LoftFaces held mesh. Rigid
	// placement preserves this source; a Boolean result starts a new chain.
	LoftFacesPrimitive bool
	// CircularFitPrimitive identifies a certified circular-to-fitted loft.
	// Rigid placement preserves it; scaling and Boolean results clear it.
	CircularFitPrimitive bool
	// LoftFacesCap records the authenticated final cap map of an original
	// LoftFaces body. A Cut result receives only the one-use cone trim record.
	LoftFacesCap  *LoftFacesCapRecord
	LoftFacesToe  *LoftFacesToeRecord
	LoftFacesTrim *LoftFacesTrimRecord
	// ExactPlaced marks a body whose current true solid is the image of an
	// exact-rotation placement (PlacedWith with a record), at any angle and
	// whether the copy was direct or not. The pose model of
	// motionbound.PoseDeviation does not describe re-placing such a solid by
	// a float transform, so motionRun.place refuses it. Every later placement,
	// Copy, Transform and ScaledAt builds its payload from the receiver's and
	// MUST keep the mark, whatever happens to CopyLineage or to the source's
	// liveness. A future placement path that does not start from the
	// receiver's payload must carry it over by hand. Only an exact placement
	// sets it; a fresh payload never has it.
	ExactPlaced bool
	// CopyLineage names the live faceted source and its recorded rigid image.
	// A Boolean result has no copy lineage; Copy and placement issue it.
	CopyLineage *FacetedCopyLineage
	// ExactCopyMoments stores contained-Cut moments only for a direct public
	// Copy made with CopyRotation. Later placements and rewrites drop it.
	ExactCopyMoments *ExactCopyMomentRecord
	// RevolveLoftJoin retains a geometry-certified section/sector source.
	RevolveLoftJoin *RevolveLoftJoinRecord
	// RevolveLoftSector identifies one rigid copy of a trimmed point loft.
	RevolveLoftSector *RevolveLoftSectorPlacement
	// HeldChecks are the unrun checks of Verts and Tris (topo.HeldCheck). Every
	// body built from this payload takes them, a placed one included.
	HeldChecks []*topo.HeldCheck
	Verts      []r3.Vec
	// VertexBound is β(v) per held vertex (agent-docs/faceted-vertex-bounds-design.md
	// §2, §4.1), composed by the boolean that built the payload (§3) and
	// carried through every placement. The boolean always writes it; a nil
	// record is an invariant failure, never a fallback.
	VertexBound []float64
	// Lower is the second, lower figure per vertex that only the put-off contact check of Verify reads, with the
	// mesh it was stated for (LowerBound, SetLowerBound).
	Lower  LowerFigures
	Tris   [][3]int
	Src    []int // per-facet source-group id
	Groups []Group

	// FaceOf maps each facet to its face's index in the built body's
	// Faces() order; BuildWithProof sets it, Tessellate reads it.
	FaceOf []int

	// ExactSourceVerts and ExactSourceTris name the zero-bound Boolean mesh
	// before translation-only placement rounded its held coordinates. They
	// certify its true occupied boundary under Xform; ordinary positive-bound
	// Boolean results and non-translation placements carry neither record.
	ExactSourceVerts []r3.Vec
	ExactSourceTris  [][3]int
	// LowerSupport survives one mesh Union only when an exact source box owns
	// the lower face and the other operand is certified strictly above it.
	// Placement drops this proof until source-frame transfer is certified.
	LowerSupport *facetproof.LowerSupport

	// MeshBound is the proven vertex-level bound (mm): no point of the true
	// result boundary is farther than this from the held mesh's
	// corresponding piece. It is the largest facet bound δ(t) over the held
	// facets, each the largest of its corners' VertexBound. VolSymDiff bounds the volume of the symmetric
	// difference between the held solid and the true result. AreaSlack
	// bounds the area the held mesh cannot report: the chord-length deficit
	// the operand tessellations carry, plus the area of any facet the final
	// weld collapsed out of the mesh.
	// DPair bounds the held and true result diameter for the centroid
	// allowance. Some sources supply the broader operand-pair diameter.
	MeshBound  float64
	VolSymDiff float64
	AreaSlack  float64
	DPair      float64
	// Located says where the error VolSymDiff bounds lies, or is nil. Read it
	// through LocatedVolume.
	Located *topo.LocatedError
	// Enclosure is a box proven to contain the true result without reading
	// the held mesh, or nil. The build reads it for the centroid bound and
	// stores the payload without it, so no derived payload carries one.
	Enclosure *Enclosure

	// Diameter is the held Faceted body's own diameter for Verify's
	// tolerance gate. It is computed from every payload vertex, including
	// interior tessellation vertices that have no B-rep Vertex, and rebuilt
	// after every placement. It is read through the one witness-maximum reader
	// every gate diameter is published through (diameter.PointsWithBudget,
	// verify.go), so it sits at or below the held boundary's own diameter.
	Diameter float64

	Xform r3.Transform

	// Wide is the body's topo.WideBound, stated by a mesh Boolean, a placement or
	// a scale of an unproven body. It is read only while WideMesh matches Verts and
	// Tris, so a rewrite of the mesh drops it and the body derives a wider one.
	Wide     *topo.WideBound
	WideMesh occupancy.Binding
	// LateWide is the body's topo.Body.LateWide, bound to the mesh as Wide is.
	LateWide     *topo.WideBound
	LateWideMesh occupancy.Binding
	// Operands are the boxes the two true operands of the Union that made the mesh lie in (OperandBoxes), bound to the
	// mesh as Wide is.
	Operands     [2]measurement.Box
	OperandsMesh occupancy.Binding
	// SettledRims is the mesh BindSettledRims stated.
	SettledRims occupancy.Binding
	// Unplaced marks the vertices whose place nothing proves, by index in Verts.
	Unplaced     []bool
	UnplacedMesh occupancy.Binding
	// UnplacedReach bounds how far the true corner of an unplaced vertex lies from the held one, by index in Verts. Zero
	// states nothing, and the vertex takes the late wide bound.
	UnplacedReach []float64

	// Boundary bounds how far apart the held mesh and the true boundary lie, where a corner's vertex bound overstates that
	// (agent-docs/faceted-vertex-bounds-design.md §3.2.3). It is read only while BoundaryMesh matches Verts and Tris.
	Boundary     float64
	BoundaryMesh occupancy.Binding
	// LateBoundary, when set, may state a smaller Boundary. Only a request that Boundary refuses reads it
	// (agent-docs/faceted-vertex-bounds-design.md §3.2.6). It is bound to the mesh as Boundary is.
	LateBoundary     *meshbool.LateSurface
	LateBoundaryMesh occupancy.Binding

	// FacetSlab bounds, per facet, how far its true piece lies from its plane and from the facet, where a corner's vertex bound
	// overstates that (agent-docs/faceted-vertex-bounds-design.md §3.2.4). It is read only while SlabMesh matches Verts and
	// Tris.
	FacetSlab []meshbool.FacetSlab
	SlabMesh  occupancy.Binding

	// Flat states the planar facets apart from their faces' curved trims, read only while it Holds.
	Flat *topo.FlatRecord

	// Occupancy is the convex-leaf Union record of
	// agent-docs/body-refine-design.md §5, set only by a mesh Union whose two
	// operands each carry one. It is read only while its Mesh binding matches
	// Verts and Tris (OccupancyRecord).
	Occupancy *occupancy.Record
	// SurfaceBound is σ(f) per facet (agent-docs/body-refine-design.md §3), set
	// only by Refine and read only while SurfaceMesh matches Verts and Tris
	// (SurfaceBounds). A public Tessellate restates it in place of the corner
	// maximum; every other reader keeps VertexBound.
	SurfaceBound []float64
	SurfaceMesh  occupancy.Binding
	// CapSides stores global records first, followed by one record per local certificate (§28).
	CapSides      []CapSideRecord
	CapSideLocals []LocalCapSide
	CapSideMesh   occupancy.Binding
	// PlacedSource names the immediate source of the float placement that
	// produced this payload (PlacementSource). It is read only while
	// PlacedSourceMesh matches Verts and Tris (PlacementSourceRecord).
	PlacedSource     *PlacementSource
	PlacedSourceMesh occupancy.Binding
	// Unmoved names the exact mesh this record was moved from, while its binding matches Verts and Tris
	// (UnmovedRecord). Float placement writes it; an exact rotation and a bounded replay do not.
	Unmoved *Unmoved
}

// BuiltFromRecords reports whether the held mesh was built from fp's own records alone, so that no check of an operand's
// mesh speaks about it.
func (fp Payload) BuiltFromRecords() bool {
	return fp.Tee != nil && fp.Tee.Direct && fp.Tee.Describes(fp.Verts, len(fp.Tris))
}

// BindWide states w for the payload's own held mesh.
func (fp *Payload) BindWide(w *topo.WideBound) {
	fp.Wide, fp.WideMesh = w, occupancy.Binding{}
	if w != nil {
		fp.WideMesh = occupancy.Bind(fp.Verts, fp.Tris)
	}
}

// BindSettledRims states that every corner where two rims of the held mesh meet has a bound that reaches the true corner,
// or is marked unplaced (agent-docs/faceted-vertex-bounds-design.md §3.2.1).
func (fp *Payload) BindSettledRims() { fp.SettledRims = occupancy.Bind(fp.Verts, fp.Tris) }

// AreaTerm is the geometric area term the build of this held mesh gave face i of its body, in Faces() order, before any
// BordersInSlack left it out: the smaller of FaceAreaGeom and, where AreaByBorder is set, the face's entry of
// BorderAreaTerms. It is false for a face that build did not make, and for a payload whose mesh, vertex bounds, FaceOf
// or AreaByBorder changed since.
func (fp Payload) AreaTerm(i int) (float64, bool) {
	kept := fp.AreaTerms
	if !kept.mesh.Matches(fp.Verts, fp.Tris) || kept.byBorder != fp.AreaByBorder ||
		kept.bounds != unsafe.SliceData(fp.VertexBound) || kept.nbounds != len(fp.VertexBound) ||
		kept.faceOf != unsafe.SliceData(fp.FaceOf) || kept.nfaceOf != len(fp.FaceOf) ||
		i < 0 || i >= len(kept.terms) {
		return 0, false
	}
	return kept.terms[i], true
}

// RimsSettled reports that BindSettledRims stated this held mesh.
func (fp Payload) RimsSettled() bool {
	return len(fp.Tris) > 0 && fp.SettledRims.Matches(fp.Verts, fp.Tris)
}

// BindUnplaced marks the vertices whose place nothing proves (topo.VertexNote.Wide), nil for none.
func (fp *Payload) BindUnplaced(marks []bool) {
	fp.Unplaced, fp.UnplacedMesh, fp.UnplacedReach = nil, occupancy.Binding{}, nil
	if slices.Contains(marks, true) {
		fp.Unplaced, fp.UnplacedMesh = marks, occupancy.Bind(fp.Verts, fp.Tris)
	}
}

// UnplacedVertices is the marks BindUnplaced stated for this held mesh, or nil.
func (fp Payload) UnplacedVertices() []bool {
	if len(fp.Unplaced) != len(fp.Verts) || !fp.UnplacedMesh.Matches(fp.Verts, fp.Tris) {
		return nil
	}
	return fp.Unplaced
}

// UnplacedReaches is what BindUnplacedReach stated for the marks of this held mesh, or nil.
func (fp Payload) UnplacedReaches() []float64 {
	if marks := fp.UnplacedVertices(); marks == nil || len(fp.UnplacedReach) != len(marks) {
		return nil
	}
	return fp.UnplacedReach
}

// placedReach is reach under a map that stretches a length by at most stretch, whose held vertices are rounded by at
// most round (topo.WideBound.Placed).
func placedReach(reach []float64, stretch, round float64) []float64 {
	out := make([]float64, len(reach))
	for v, far := range reach {
		if far > 0 {
			out[v] = proofbound.AbsSumUpper(proofbound.ProductUpper(far, stretch), round)
		}
	}
	return out
}

// BindUnplacedReach states how far each marked vertex's true corner lies from it, zero for no statement. It follows
// BindUnplaced.
func (fp *Payload) BindUnplacedReach(reach []float64) {
	if fp.Unplaced != nil && len(reach) == len(fp.Unplaced) {
		fp.UnplacedReach = reach
	}
}

// Settled is body's faceted payload for a reader of distances between surfaces: its MeshBound takes in the patches of
// body's surface checks, which it reads on their first use, or the late WideBound's reach where they have no bound.
func Settled(ctx context.Context, body *topo.Body) (Payload, bool, error) {
	fp, ok := body.Payload.(Payload)
	if !ok || len(body.SurfaceChecks()) == 0 {
		return fp, ok, nil
	}
	bound, err := body.SurfaceBound(ctx)
	if err != nil {
		if ctx.Err() != nil {
			return fp, ok, ctx.Err()
		}
		bound = math.MaxFloat64 / 4
		if stated, ok := topo.StatedSurface(ctx, body.SurfaceChecks()); ok {
			bound = stated
		} else if body.LateWide != nil {
			bound = body.LateWide.Reach
		}
	}
	fp.MeshBound = max(fp.MeshBound, bound)
	return fp, ok, nil
}

// SurfaceDelta bounds how far apart the held and the true boundary of body lie, both ways: the smaller of BoundaryBound
// and the late bound, which this reads where it is capped (meshbool.LateSurface.Capped, agent-docs/faceted-vertex-bounds-design.md §3.2.6), and at least what body's
// surface checks state. It reports false where body has no faceted payload, its patches have no bound, or the answer is
// no less than whole. Its only error is that of ctx. The late reading assumes that each held operand mesh is closed, does
// not cross itself and faces outward, so the caller must have passed topo.RequireHeldChecksStated on body.
func SurfaceDelta(ctx context.Context, body *topo.Body, whole float64) (float64, bool, error) {
	fp, ok := body.Payload.(Payload)
	if !ok {
		return whole, false, nil
	}
	bound := fp.BoundaryBound()
	if late := fp.LateBoundaryOf(); late.Capped() {
		least, err := late.Bound(ctx)
		if err != nil {
			return whole, false, err
		}
		bound = min(bound, least)
	}
	if bound >= whole {
		return whole, false, nil
	}
	if len(body.SurfaceChecks()) > 0 {
		patches, err := body.SurfaceBound(ctx)
		if err != nil {
			return whole, false, ctx.Err()
		}
		bound = max(bound, patches)
	}
	return bound, bound < whole, nil
}

// BindLateWide states w as LateWide for the payload's own held mesh.
func (fp *Payload) BindLateWide(w *topo.WideBound) {
	fp.LateWide, fp.LateWideMesh = w, occupancy.Binding{}
	if w != nil {
		fp.LateWideMesh = occupancy.Bind(fp.Verts, fp.Tris)
	}
}

// LateWideBound is the bound BindLateWide stated for this held mesh, or nil.
func (fp Payload) LateWideBound() *topo.WideBound {
	if fp.LateWide == nil || !fp.LateWideMesh.Matches(fp.Verts, fp.Tris) {
		return nil
	}
	return fp.LateWide
}

// BindOperands states boxes as Operands for the payload's own held mesh.
func (fp *Payload) BindOperands(boxes [2]measurement.Box) {
	fp.Operands, fp.OperandsMesh = boxes, occupancy.Bind(fp.Verts, fp.Tris)
}

// OperandBoxes is what BindOperands stated for this held mesh (topo.UnionPayload).
func (fp Payload) OperandBoxes() ([2]measurement.Box, bool) {
	return fp.Operands, fp.OperandsMesh.Matches(fp.Verts, fp.Tris)
}

// BindBoundary states bound as Boundary for the payload's own held mesh, or drops the one it had when bound is no
// smaller than MeshBound.
func (fp *Payload) BindBoundary(bound float64) {
	fp.Boundary, fp.BoundaryMesh = 0, occupancy.Binding{}
	if bound < fp.MeshBound {
		fp.Boundary, fp.BoundaryMesh = bound, occupancy.Bind(fp.Verts, fp.Tris)
	}
}

// BoundaryBound bounds how far apart the held mesh and the true boundary lie: Boundary where it is stated for this held
// mesh, and MeshBound otherwise.
func (fp Payload) BoundaryBound() float64 {
	if !fp.BoundaryMesh.Matches(fp.Verts, fp.Tris) {
		return fp.MeshBound
	}
	return min(fp.Boundary, fp.MeshBound)
}

// BindLateBoundary states late as LateBoundary for the payload's own held mesh, or drops the one it had when late is nil.
func (fp *Payload) BindLateBoundary(late *meshbool.LateSurface) {
	fp.LateBoundary, fp.LateBoundaryMesh = late, occupancy.Binding{}
	if late != nil {
		fp.LateBoundaryMesh = occupancy.Bind(fp.Verts, fp.Tris)
	}
}

// LateBoundaryOf is LateBoundary where it is stated for this held mesh, or nil.
func (fp Payload) LateBoundaryOf() *meshbool.LateSurface {
	if !fp.LateBoundaryMesh.Matches(fp.Verts, fp.Tris) {
		return nil
	}
	return fp.LateBoundary
}

// BindFacetSlabs states slabs as FacetSlab for the payload's own held mesh, or drops the one it had when slabs is nil.
func (fp *Payload) BindFacetSlabs(slabs []meshbool.FacetSlab) {
	fp.FacetSlab, fp.SlabMesh = slabs, occupancy.Binding{}
	if slabs != nil {
		fp.SlabMesh = occupancy.Bind(fp.Verts, fp.Tris)
	}
}

// FacetSlabs returns FacetSlab where it is stated for this held mesh, or nil.
func (fp Payload) FacetSlabs() []meshbool.FacetSlab {
	if len(fp.FacetSlab) != len(fp.Tris) || !fp.SlabMesh.Matches(fp.Verts, fp.Tris) {
		return nil
	}
	return fp.FacetSlab
}

// carriedSlabs is FacetSlabs on the image of the held mesh under a map that stretches a length by at most stretch. The
// image is verts and tris, with the vertex bounds beta, and round gives how far a facet's corners were rounded at most.
// It is nil where the payload states none, or where a facet's corners changed.
func (fp Payload) carriedSlabs(verts []r3.Vec, tris [][3]int, beta []float64, stretch float64, round func(tri [3]int) float64) []meshbool.FacetSlab {
	held := fp.FacetSlabs()
	if held == nil || len(tris) != len(held) || len(verts) != len(fp.Verts) || len(beta) != len(verts) {
		return nil
	}
	out := make([]meshbool.FacetSlab, len(held))
	for t, tri := range tris {
		if tri != fp.Tris[t] {
			return nil
		}
		out[t] = held[t].Carried([3]r3.Vec{verts[tri[0]], verts[tri[1]], verts[tri[2]]}, stretch, round(tri))
		// The facet's own bound holds the piece as well.
		out[t].Half = min(out[t].Half, max(beta[tri[0]], beta[tri[1]], beta[tri[2]]))
		if proofbound.IsNonFinite(out[t].Reach) {
			return nil
		}
	}
	return out
}

// MoveTruth raises every bound on the held mesh by by, for a true solid whose surface lies up to by away from the one the
// payload was proved against.
func (fp *Payload) MoveTruth(by float64) {
	boundary, slabs := fp.BoundaryBound(), slices.Clone(fp.FacetSlabs())
	for i, bound := range fp.VertexBound {
		fp.VertexBound[i] = proofbound.AbsSumUpper(bound, by)
	}
	fp.MeshBound = facetproof.FacetBoundMax(fp.Tris, fp.VertexBound)
	fp.Operands, fp.OperandsMesh = [2]measurement.Box{}, occupancy.Binding{}
	fp.BindBoundary(proofbound.AbsSumUpper(boundary, by))
	fp.BindLateBoundary(nil)
	for t, slab := range slabs {
		slabs[t] = slab.Moved(by)
	}
	fp.BindFacetSlabs(slabs)
}

// LocatedVolume is Located where it is stated for this held mesh and
// VolSymDiff, or nil.
func (fp Payload) LocatedVolume() *topo.LocatedError {
	return fp.Located.Of(fp.Verts, fp.Tris, fp.VolSymDiff)
}

// WideBound is the bound BindWide stated for this held mesh, or nil.
func (fp Payload) WideBound() *topo.WideBound {
	if fp.Wide == nil || !fp.WideMesh.Matches(fp.Verts, fp.Tris) {
		return nil
	}
	return fp.Wide
}

// CapSideRecord is one carried side of a mesh Boolean result (agent-docs/coplanar-contact-design.md §28): the true solid
// lies in the closed half-space {x : N·(x − O) ≤ 0} and meets its boundary plane only in the closure of the true
// patch of group Group, which lies in that plane. O and N are exact.
//
// KeptOutline records that the group's held facets are the cap operand face's own, vertex for vertex, from an operand
// whose vertex bounds are agent-docs/faceted-vertex-bounds-design.md §2.1's reading, each vertex's bound no smaller
// than it was there. Each outline vertex then stands for its true point within its own bound
// (agent-docs/flush-contact-design.md §4.2), as it did in the operand.
type CapSideRecord struct {
	Group       int
	O, N        [3]*big.Rat
	Local       uint32 // one-based index into Payload.CapSideLocals, zero for a global side
	KeptOutline bool
}

type LocalCapSide struct {
	Excluded   []flushface.ContactRegion
	PeerGroups []int
	Outline    *flushface.Outline
	SweptWall  bool
}

// CapSideRecords returns the payload's cap sides bound to its own held mesh.
func (fp Payload) CapSideRecords() []CapSideRecord {
	if len(fp.CapSides) == 0 || !fp.CapSideMesh.Matches(fp.Verts, fp.Tris) {
		return nil
	}
	return fp.CapSides
}

// RemapCapSideGroups follows retained local sides through planar face merges.
func (fp *Payload) RemapCapSideGroups(src []int) {
	if len(fp.CapSideLocals) == 0 {
		return
	}
	groups := map[int][]int{}
	for i, old := range fp.Src {
		if next := src[i]; !slices.Contains(groups[old], next) {
			groups[old] = append(groups[old], next)
		}
	}
	n := len(fp.CapSides) - len(fp.CapSideLocals)
	sides := slices.Clone(fp.CapSides[:n])
	var locals []LocalCapSide
	for _, side := range fp.CapSides[n:] {
		local := fp.CapSideLocals[side.Local-1]
		peers := slices.Clone(groups[side.Group])
		for _, old := range local.PeerGroups {
			peers = append(peers, groups[old]...)
		}
		for _, group := range groups[side.Group] {
			next := side
			next.Group, next.KeptOutline = group, side.KeptOutline && group == side.Group
			local.PeerGroups = slices.DeleteFunc(slices.Clone(peers), func(peer int) bool { return peer == group })
			next.Local = uint32(len(locals) + 1)
			sides, locals = append(sides, next), append(locals, local)
		}
	}
	fp.CapSides, fp.CapSideLocals = sides, locals
}

// SurfaceBounds returns σ(f) per facet when Refine proved them for this
// payload's own held mesh, and nil otherwise.
func (fp Payload) SurfaceBounds() []float64 {
	if len(fp.SurfaceBound) != len(fp.Tris) || !fp.SurfaceMesh.Matches(fp.Verts, fp.Tris) {
		return nil
	}
	return fp.SurfaceBound
}

// OccupancyRecord returns the payload's occupancy record when it was proven
// for this payload's own held mesh.
func (fp Payload) OccupancyRecord() *occupancy.Record {
	if fp.Occupancy == nil || !fp.Occupancy.Mesh.Matches(fp.Verts, fp.Tris) {
		return nil
	}
	return fp.Occupancy
}

// Transform is the accumulated rigid placement.
func (fp Payload) Transform() r3.Transform { return fp.Xform }

// Enclosure is an axis-aligned box a true result lies in.
type Enclosure struct{ Lo, Hi r3.Vec }

// SurveyClass names the payload class a staged survey diagnostic and the
// tessellate refusal report: the root type name this payload replaced.
func (Payload) SurveyClass() string { return "facetedPayload" }

// CertifiedFacetedSimilaritySource checks a faceted solid's geometry field
// shapes, proof terms, and source-group mapping before ScaleMesh consumes it.
// It holds for a marked Boolean result and for an unmarked faceted solid; the
// latter also needs a fresh mesh audit (ScaleImage). Each vertex bound, facet,
// source entry and group read charges budget one step; the error is the budget's.
func CertifiedFacetedSimilaritySource(budget *proofbound.WorkBudget, fp Payload, faceCount int) (bool, error) {
	if len(fp.Tris) == 0 || len(fp.Tris) != len(fp.Src) ||
		len(fp.Tris) != len(fp.FaceOf) || len(fp.Groups) == 0 || faceCount == 0 ||
		fp.MeshBound < 0 || fp.VolSymDiff < 0 || fp.AreaSlack < 0 || fp.DPair <= 0 ||
		proofbound.IsNonFinite(fp.MeshBound) || proofbound.IsNonFinite(fp.VolSymDiff) ||
		proofbound.IsNonFinite(fp.AreaSlack) || proofbound.IsNonFinite(fp.DPair) {
		return false, nil
	}
	for _, beta := range fp.VertexBound {
		if err := budget.Step(); err != nil {
			return false, err
		}
		if beta < 0 || proofbound.IsNonFinite(beta) {
			return false, nil
		}
	}
	for _, tri := range fp.Tris {
		if err := budget.Step(); err != nil {
			return false, err
		}
		if fp.MeshBound < max(fp.VertexBound[tri[0]], fp.VertexBound[tri[1]], fp.VertexBound[tri[2]]) {
			return false, nil
		}
	}
	for _, source := range fp.Src {
		if err := budget.Step(); err != nil {
			return false, err
		}
		if source < 0 || source >= len(fp.Groups) {
			return false, nil
		}
	}
	for _, face := range fp.FaceOf {
		if err := budget.Step(); err != nil {
			return false, err
		}
		if face < 0 || face >= faceCount {
			return false, nil
		}
	}
	for _, group := range fp.Groups {
		if err := budget.Step(); err != nil {
			return false, err
		}
		if len(group.Origins) == 0 {
			return false, nil
		}
	}
	return true, nil
}

// ExtentAlong is the through-all stop's reading of a held mesh whose vertices carry no bound: the least and greatest
// projection of a vertex on g, beside the rounding of that projection (three products and two sums, charged at four
// units in the last place of their absolute sum). A mesh with a vertex bound has no proven interval and is refused,
// as is an empty one (agent-docs/mesh-solid-design.md §6).
func (fp Payload) ExtentAlong(g r3.Vec) (float64, float64, float64, error) {
	if len(fp.Verts) == 0 {
		return 0, 0, 0, fmt.Errorf("%w: a through-all stop cannot use a body with no vertex", decaderr.ErrUnsupported)
	}
	for _, beta := range fp.VertexBound {
		if beta != 0 {
			return 0, 0, 0, fmt.Errorf("%w: a through-all stop cannot use a faceted body whose vertices carry a bound", decaderr.ErrUnsupported)
		}
	}
	lo, hi, mag := math.Inf(1), math.Inf(-1), 0.0
	for _, v := range fp.Verts {
		d := g.X*v.X + g.Y*v.Y + g.Z*v.Z
		lo, hi = math.Min(lo, d), math.Max(hi, d)
		mag = math.Max(mag, math.Abs(g.X*v.X)+math.Abs(g.Y*v.Y)+math.Abs(g.Z*v.Z))
	}
	const unit = 1.0 / (1 << 52)
	return lo, hi, 4 * unit * mag, nil
}
