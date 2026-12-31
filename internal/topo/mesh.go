package topo

import (
	"context"
	"reflect"
	"unsafe"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// Mesh is the data of the root Mesh handle, which holds one by
// value.
type Mesh struct {
	// Vertices are the mesh vertex positions in millimetres.
	Vertices []r3.Vec
	// Triangles are the facets, as index triples into Vertices.
	Triangles [][3]int
	// Settled is what the stitch that built Vertices and Triangles proved of
	// them, or nil.
	Settled *Settled
	// Bound is the proven displacement of the mesh from the true boundary, in millimetres. Where a late surface bound lowered it
	// (agent-docs/faceted-vertex-bounds-design.md §3.2.6), it says nothing of one face or vertex.
	Bound float64
	// Surface is the checks of the body m is the held mesh of that state patches, and LateReach the reach of its LateWide
	// (SurfaceBound).
	Surface   []*HeldCheck
	LateReach float64
	// Refused is set where the mesh has a check of its own that its reader did not ask for. It returns the refusal that the
	// check has given since, or nil, and runs nothing. No modeling operation may take such a mesh from a cache, because the
	// operation's result has to inherit that check.
	Refused func() error
	// CoordBound is the largest stored-vertex displacement from construction
	// and placement, excluding curve chording. Composite sweep contact proofs
	// read it when they reuse prism and revolve span meshes.
	CoordBound float64
	// VertexBound is agent-docs/faceted-vertex-bounds-design.md §2's per-vertex
	// record β(v), one entry per vertex in millimetres: a point of the true
	// boundary lies within VertexBound[v] of Vertices[v], and every facet's
	// true piece lies within the largest of its three corners' entries of the
	// facet. nil means the payload publishes no record; topobuild.VertexBounds
	// then derives one from the face bounds (§2.1). When present, every face-bound entry
	// is the corner maximum over that face's own triangles.
	VertexBound []float64
	// AreaSlack is a proven bound (mm²) on how far the mesh's total facet
	// area falls short of — or, over a hole, overshoots — the body's true
	// boundary area: the chord-versus-arc deficit, closed form per walk, plus
	// the per-facet allowance every coordinate the build itself computed costs.
	// The mesh boolean's area bounds compose from it.
	AreaSlack float64
	// Runs says which facets hold which part of AreaSlack, or is nil (SlackRuns.Charge).
	Runs *SlackRuns
	// VolSymDiff bounds volume(TrueBody △ MeshSolid) — occupied volume, never
	// signed volume, so no term of it may cancel another
	// (agent-docs/tessellation-design.md §2). It is meaningful ONLY when SymDiffOK:
	// a payload class whose occupied-volume proof has not landed publishes a
	// mesh for export with SymDiffOK false, and the mesh boolean refuses that
	// operand rather than substituting bound × held area, which
	// agent-docs/tessellation-design.md §11 forbids outright. A [BodySheet] mesh is a
	// DIFFERENT reason for the same false: it is a body KIND that encloses no
	// region, not a staged payload class waiting on a proof — there is no
	// occupied volume for any future increment to bound
	// (agent-docs/surface-design.md §10), so SymDiffOK stays false permanently and
	// VolSymDiff stays zero.
	VolSymDiff float64
	// Summed is the plain sum of operand errors behind VolSymDiff where a Boolean stated less (SummedSymDiff).
	Summed SummedError
	// Located says where the error VolSymDiff bounds lies, or is nil. Read it
	// through LocatedError.Of.
	Located *LocatedError
	// SymDiffOK reports whether VolSymDiff is meaningful.
	SymDiffOK bool
	// BoundaryOK is agent-docs/tessellation-design.md §1's Embedding row: every
	// boundary audit this body's payload supports ran and passed, the
	// facet-contact audit included. It is false exactly when VerifyNone was
	// asked of a payload that carries such an audit — revolve and its curved
	// stitched reuse today
	// (root payloadAuditsFacetContact) — and true everywhere else, since every
	// other boundary audit is linear and runs at every level.
	// [Mesh.BoundaryVerified] publishes it; root tessellateContext is the one
	// writer.
	BoundaryOK bool
	// DirectOnly and Admit limit who a cache may hand a mesh to that rests on an admission only a direct read has
	// (MarkDirectAdmission). DirectOnly keeps it to direct reads. Admit, set where the mesher left a ceiling's count
	// unread, reads that count: any other reader takes the mesh only where it reports true.
	DirectOnly bool
	Admit      func(context.Context) (bool, error)
	// Source holds, parallel to Triangles, the node of the face each facet
	// approximates. Root Mesh.SourceFaces maps them back to their handles.
	Source []*Face
	// FaceBound is agent-docs/tessellation-design.md §2's sourceBound(face): the
	// two-sided displacement between the true trimmed face patch and the facets
	// held for it, one entry for EVERY face appearing in Source, keyed by the
	// face node. Bound is the maximum over it, or a late surface bound below that, so a mesh never publishes a
	// global figure no face accounts for, and the boolean's hidden-tangency
	// pre-pass charges each face what its own construction cost rather than
	// inferring a displacement from the surface kind. A source face missing
	// from this map is an evaluator invariant failure, never a zero: zero is
	// the CLAIM that the held polygon is the true trimmed patch and that its
	// stored coordinates add nothing.
	FaceBound map[*Face]float64
	// ReplayFaceBounds stores bounded private face bounds without a runtime map.
	ReplayFaceBounds *FaceBoundTable
	// Kept is what the mesh of the same record under another placement can take from this one, or nil. The mesher that made
	// it alone reads it. It holds no face and no body.
	Kept any
	// Owner is the root Mesh handle that holds this node by value. Root sets
	// it when the handle is born and maps a node back to its handle through
	// it; nothing else writes it.
	Owner any

	// planar is an optional record of the mesh's planar facets
	// (PlanarRecord); planarKey ties it to the mesh it was proven for.
	planar    *PlanarRecord
	planarKey facetBoundKey
	// flat is true where planar is a held mesh's (SetFlatRecord), whose own vertex bounds stand.
	flat bool
}

// SetUniformBound makes bound every bound m states. It replaces the bound
// records, which other holders of the mesh share.
func (m *Mesh) SetUniformBound(bound float64) {
	m.Bound = bound
	bounds := make([]float64, len(m.Vertices))
	for i := range bounds {
		bounds[i] = m.Bound
	}
	m.VertexBound = bounds
	faces := make(map[*Face]float64, len(m.FaceBound))
	for _, f := range m.Source {
		faces[f] = m.Bound
	}
	m.FaceBound, m.ReplayFaceBounds = faces, nil
}

// facetBoundKey identifies the data a facet record was proven against: the
// vertex and triangle arrays, the global bounds and the face-bound map. A
// shallow copy that moves a vertex array, widens a bound or swaps the
// face-bound map no longer matches it, so FacetBounds drops the record
// rather than carry it past a change it never saw.
type facetBoundKey struct {
	verts, tris       uintptr
	nVerts, nTris     int
	bound, coordBound float64
	faceBound         uintptr
}

func (m *Mesh) facetBoundKey() facetBoundKey {
	k := facetBoundKey{nVerts: len(m.Vertices), nTris: len(m.Triangles), bound: m.Bound, coordBound: m.CoordBound}
	if len(m.Vertices) > 0 {
		k.verts = uintptr(unsafe.Pointer(&m.Vertices[0]))
	}
	if len(m.Triangles) > 0 {
		k.tris = uintptr(unsafe.Pointer(&m.Triangles[0]))
	}
	if m.FaceBound != nil {
		k.faceBound = reflect.ValueOf(m.FaceBound).Pointer()
	}
	return k
}

// PlanarRecord bounds a planar face's facets apart from its trim chording.
// On a planar face the chording moves only the region between each chord of
// a curved trim and its arc, which lies within Reach[face] of the chord. Own
// is parallel to the triangles: a facet of a planar face lies, away from that
// region, within Own[t] of its true piece, which is the triangle of its
// corners' true points; any other facet carries +Inf. Chords lists each
// planar face's chords as segment end points.
type PlanarRecord struct {
	Own    []float64
	Chords map[*Face][][2]r3.Vec
	Reach  map[*Face]float64
}

// SetPlanarRecord records rec for the mesh as it now stands. The caller
// proves every entry and calls it after the mesh's vertices, triangles,
// global bounds and face-bound map are final. A nil rec leaves the mesh
// without a record.
func (m *Mesh) SetPlanarRecord(rec *PlanarRecord) {
	m.flat = false
	if rec == nil || len(rec.Own) != len(m.Triangles) {
		m.planar, m.planarKey = nil, facetBoundKey{}
		return
	}
	m.planar = rec
	m.planarKey = m.facetBoundKey()
}

// HoldsFlatRecord reports whether SetFlatRecord stated m's planar record.
func (m *Mesh) HoldsFlatRecord() bool { return m.flat }

// Planar returns the planar record when the mesh is still the one it was
// proven for, and nil otherwise. It is shared; callers never write it.
func (m *Mesh) Planar() *PlanarRecord {
	if m.planar == nil || len(m.planar.Own) != len(m.Triangles) || m.planarKey != m.facetBoundKey() {
		return nil
	}
	return m.planar
}

// TessEntry is one cached tessellation of a body (root Body.Tessellate): the
// mesh node built at the chord tolerance whose float64 bits are ChordBits,
// at verification level Verify (root Verification's value). Root maps Mesh
// back to its handle on a hit, so a second Tessellate returns the same *Mesh.
type TessEntry struct {
	ChordBits uint64
	// Blind marks entries that require the blind Cut source replay on every hit.
	Blind bool
	// Verify is the level the cached mesh was BUILT at, and half of the entry's
	// key (agent-docs/tessellation-design.md §1.1). Keying on the tolerance alone
	// would hand a VerifyNone mesh back to a boolean whose own internal
	// tolerance happened to match, and the boolean's gates are stated over a
	// mesh it believes was proven.
	Verify int
	Mesh   *Mesh
	// Checks are the checks of this mesh apart from the body's own
	// (WithMeshChecks). Every hit settles them.
	Checks []*HeldCheck
}

// SummedError is the plain sum of the operands' volume errors, kept beside the smaller figure a Boolean states where less
// of them can reach its result. Its zero value says that there is no larger sum.
type SummedError struct {
	sum float64
	of  float64 // the figure sum was stated beside
}

// NewSummedError is sum beside the stated figure of.
func NewSummedError(sum, of float64) SummedError {
	if !(sum > of) {
		return SummedError{}
	}
	return SummedError{sum: sum, of: of}
}

// Beside is the plain sum for a mesh that states volSymDiff: the sum itself for the figure it was stated beside. What an
// operation has added to that figure since joins the sum too.
func (s SummedError) Beside(volSymDiff float64) float64 {
	switch {
	case !(s.sum > s.of) || volSymDiff < s.of:
		return volSymDiff
	case volSymDiff == s.of:
		return s.sum
	default:
		return proofbound.AbsSumUpper(s.sum, proofbound.UpRound(volSymDiff-s.of))
	}
}

// Unnarrowed is at least the volume bound of a body that states volSymDiff had it stated the plain sum. bound is its
// bound. A reading that is skipped where the volume gains nothing compares with this, so that a smaller volSymDiff does
// not also skip the centroid read with it.
func (s SummedError) Unnarrowed(bound, volSymDiff float64) float64 {
	sum := s.Beside(volSymDiff)
	if !(sum > volSymDiff) {
		return bound
	}
	// The factor covers the last places in which the sums were rounded.
	return proofbound.ProductUpper(1+0x1p-48, proofbound.AbsSumUpper(bound, proofbound.UpRound(sum-volSymDiff)))
}

// SummedSymDiff is VolSymDiff as a plain sum of the operands' errors states it. The shared-cone join weighs its move
// against this figure, so the smaller one declines no join.
func (m *Mesh) SummedSymDiff() float64 { return m.Summed.Beside(m.VolSymDiff) }
