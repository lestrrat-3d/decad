package meshbool

import (
	"context"
	"errors"
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/edgetable"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// CutFacetBound covers the registered true patch. Preserve retains the old
// facet assignment as well wherever the two correspondences can overlap.
type CutFacetBound struct {
	Distance float64
	Preserve bool
}

// BoolMesh is one operand's tessellation prepared for exact work: float
// vertices lifted to rationals, exact facet normals and their lazy rounded-
// float cache, facet boxes for pair pruning, and the global source-face id
// each facet remembers.
type BoolMesh struct {
	replayOwner *replayTable[[2]int, int]
	Verts       []r3.Vec
	Xverts      []proof.Xpt
	Tris        [][3]int
	Norms       []proof.Xpt
	Fnorms      []r3.Vec
	FnormsReady []bool
	Boxes       [][2]r3.Vec
	Src         []int
	// VertKeys, when set, holds the canonical key of Xverts[v] or the empty
	// string.
	VertKeys []string
	// TrueFace numbers the true face of each source face that is only a part of one: the source faces with one number
	// are parts of one true face, and the edges between them are no creases (settleRimCorners). A source face it does
	// not hold stands for a true face of its own.
	TrueFace map[int]int
	// VertexBound is β(v) per vertex and FacetBound δ(t) per facet, the
	// largest of its three corners' β (agent-docs/faceted-vertex-bounds-design.md
	// §2): a true boundary point lies within VertexBound[v] of vertex v, and
	// facet t's true piece within FacetBound[t] of the facet. The rim, the
	// cutter and the stitch compose every result vertex's own bound from them
	// (§3).
	VertexBound []float64
	// VertexNear and FacetNear are the lower figures an earlier Boolean recorded for this operand (SetVertexNear),
	// and Lower, set on the first operand, asks this Boolean to record its own (near_bound.go).
	VertexNear, FacetNear []float64
	Lower                 bool
	FacetBound            []float64
	// SlabBound is how far facet t's true piece lies from the facet's own
	// plane, the half-width RimBound and the held-mesh gate read. It equals
	// FacetBound except for a facet of a retained plane, whose true piece lies
	// in that exact plane (SetSlabBounds). Read it through Slab, which applies
	// the plane and cylinder tightenings that lazy still holds.
	SlabBound []float64
	// CornerSlab, when set, is SlabBound for the corners of an earlier rim: how far the true corners of facet t lie from
	// its plane (FacetSlabs). A corner may still have slid along that plane, so only a rim's own bound reads it (rimSlab):
	// the held-mesh gate has to see the slide.
	CornerSlab       []float64
	lazy             *lazySlabs
	placedSlabMesh   *topo.Mesh
	placedSlabBounds map[int]float64
	// CutGateBounds applies only to coarse-contact tests for one prepared pair.
	CutGateBounds map[int]float64
	// PlanarOwn, when set, is facet t's bound away from its face's trim
	// chording (topo.PlanarRecord): +Inf off a planar face. PlanarChords[t]
	// are the chords of t's face and PlanarReach[t] how far from them the
	// chording can move the true face. The proximity gate reads them where
	// a contact stays clear of every chord (localSlackFromContacts), and the
	// rim of a contact that does not reads PlanarFull[t], the whole bound of
	// t's face (trimClearRim).
	PlanarOwn    []float64
	PlanarChords [][][2]r3.Vec
	PlanarReach  []float64
	PlanarFull   []float64
	// HeldRecord marks the planar record of an earlier Boolean's mesh (topo.FlatRecord). PlanarFull[t] is then facet t's
	// bound without the record. SlabBound[t] is read from that bound too, so it holds beside a curved trim.
	HeldRecord bool
	// RimLimit, when set on the first operand of a Union, is the rim bound the caller refuses the result at
	// (RefuseRimPastPair). The pair pass then refuses as soon as that is certain.
	RimLimit float64
	// FaceSurface, when set, is a source face's surface bound: every true
	// point of that face lies within it of the face's held facets, and every
	// held point within it of the true face. Refine records it
	// (agent-docs/body-refine-design.md §3); the proximity gate reads the
	// smaller of it and the mesh's FaceBound.
	FaceSurface map[*topo.Face]float64
	// Bulge is λ(t) per facet when the caller tracks an occupancy record
	// (agent-docs/body-refine-design.md §5): every point of this operand's held
	// solid outside its true solid lies within Bulge[t] of some facet t. nil
	// when untracked; Stats.DeepTerm then reads +Inf.
	Bulge []float64
	// Exact[t] reports that facet t is exact: its FacetBound and the gate
	// reading of its source face are both zero, so the held facet IS its true
	// piece (agent-docs/coplanar-contact-design.md §3.1). SetExactFacets fills
	// it; nil reads as all false.
	Exact []bool
	// Flush, when set, is the flush-pair memo this operand shares with its partner for one unshifted, unfixed live
	// attempt (agent-docs/flush-contact-design.md §4.5, AttachFlushFaces); nil reads every pair as not flush.
	Flush *FlushFaces
	// SharedCones, set on the first operand, names the face pairs on one cone that the caller moved apart
	// (AttachSharedCones). Only the proximity gate reads it.
	SharedCones *SharedCones
	// Carrier, RimEdge and Seats are an unshifted Intersect's seat readings (agent-docs/coplanar-contact-design.md
	// §16, SetSeats): Carrier[t] reports that facet t's true piece lies in its own plane, RimEdge[t][k] that edge k of
	// facet t is a wall's rim in a carrier-exact neighbour's plane, and Seats lists each wall's seat planes by source
	// id. nil when the boolean reads no seats.
	Carrier []bool
	RimEdge [][3]bool
	// RimVert holds the vertices of RimEdge's edges.
	RimVert map[int]bool
	// AcrossFlat, set on an Intersect's second operand, has the proximity gate read a contact between a curved face of
	// the first operand and a flat face of this one along the flat face's normal (flatAcross,
	// agent-docs/gap-tolerance-design.md §5.2 item 8).
	AcrossFlat bool
	// ChainAllowanceUsed records a touched bound above the pair chord limit
	// that fit the caller's chain allowance.
	ChainAllowanceUsed bool
	// The next four sit here to share one word with the flags above: replay budgets charge the size of a BoolMesh.
	// heldFloatLift marks ordinary preparation of the held corners and their
	// exact lifts with nonzero normals. These fields are read-only in the batch.
	heldFloatLift bool
	// SourcePlanes has the proximity gate read whether two faces' source planes separate them (separatedSourcePlanes).
	// Only the gate a Verify call runs for a Boolean already built sets it, on the first operand.
	SourcePlanes bool
	// UnprovenCorner is set by the mesh pass on the first operand when a corner of the rim has no proven bound
	// (settleRimCorners). The evaluator leaves it to verification, which cannot decide such a result.
	UnprovenCorner bool
	// raised records that RaiseFacets ran with a positive figure, so a facet's vertex bounds no longer say how far each
	// of its points moves (cornerDrop).
	raised bool
	// NoExactCylinder records that ExactSurfaceOf answers no facet of this mesh with a cylinder, so besideWall
	// reads no surface where this mesh would hold the wall. False states nothing.
	NoExactCylinder bool
	Seats           map[int][]rimSeat
	// Gate is the pair's chord tolerance when this operand restates a held
	// mesh (a boolean result or a mitred sweep), and zero for every other
	// operand. A gated operand's facets that meet the other operand, or come
	// within the pre-pass slack of it, must carry a FacetBound no larger than
	// Gate (agent-docs/faceted-vertex-bounds-design.md §5, RefuseCoarseHeldContact).
	Gate float64
	// PairChordLimit and ChainAllowance preserve the inputs to the local
	// chain-depth gate. ChainAllowance is zero unless it raises the gate.
	PairChordLimit    float64
	ChainAllowance    float64
	ChainTouchedBound float64
	// SourcePlaneOf names the plane a facet comes from where the slab planes name none: a face its feature built, and
	// every face of an operand the gap tolerance moved. Only truePlane reads it.
	SourcePlaneOf func(facet int) (SourcePlane, bool)
	// SheetOf names a plane parallel to the one the true piece of a facet lies in, and the flat face the facet belongs
	// to, where no plane is named without a distance: a flat face that states a departure along its normal. The facets
	// of one face share one true plane. Only flatSheet reads it.
	SheetOf func(facet int) (SourcePlane, *topo.Face, bool)
	// TrueSurfaceOf names the exact surface a facet's true piece lies on, where one is known. Only the
	// corners of the rim read it (TrueSurface.near).
	TrueSurfaceOf func(facet int) TrueSurface
	// ExactSurfaceOf names the plane or the cylinder that holds a facet's true piece, only where that is proven without
	// any rounding, which a tag's zero departure is not. It is nil on a moved operand. Only besideWall and
	// provenPlane read it.
	ExactSurfaceOf func(facet int) TrueSurface
	// StatedSurfaceOf is TrueSurfaceOf on an attempt that moves no operand, and nil on any other. Only restsOn reads it.
	StatedSurfaceOf func(facet int) TrueSurface
	// CreaseLiesIn reports that the true crease between the faces of facets f and g is proven to lie in plane, from the
	// record of the operand that built it. It is set with StatedSurfaceOf. Only restsOn reads it.
	CreaseLiesIn func(f, g int, plane SourcePlane) bool
	// LoadSurfaces reads the surfaces TrueSurfaceOf cannot answer without a walk of the operand's record. The first
	// corner that asks for a surface runs it, once; step meters the walk and its error ends the Boolean.
	LoadSurfaces func(step func(int) error) error
	// SourceBound bounds, for each facet, how far a point of its true piece lies from the held face. It may be smaller
	// than FacetBound, which takes the bound of a curved face from a corner beside it, and on an operand the gap
	// tolerance moved it leaves out the move. A nil one is not stated. Only truePlane and separatedSourcePlanes call it,
	// so the owner builds its data on the first call.
	SourceBound func(facet int) float64
	// DecidedBound, set on an operand the gap tolerance moved, is VertexBound without the move: how far a held vertex lies
	// from the moved solid the result states (agent-docs/gap-tolerance-design.md §5.2). Only settleRimCorners reads it.
	DecidedBound []float64
	// LeaveChainGate has the mesh pass keep the chain-depth gate's refusal in ChainRefusal and go on, for a modeling
	// operation that leaves the gate to verification (agent-docs/command-api-design.md §3.1).
	LeaveChainGate bool
	ChainRefusal   error
	// Along is set by the mesh pass on the first operand where a corner lies on a crease that runs along the other
	// operand. Its answer bounds the result's surface there. The corners' own places stay unproven.
	Along *AlongRead
	// SkippedCorner reports a point where rims may meet that settleRimCorners did not settle: it kept the bound of a native
	// rim record, or an accepted graze runs there. That bound need not cover a slide along the rim.
	SkippedCorner bool
	// Unplaced marks the vertices of an operand whose place nothing proves, nil for none.
	Unplaced []bool
	// UnplacedReach bounds, for each marked vertex, how far its true corner lies from it, zero or nil for no statement.
	UnplacedReach []float64
	patches       []SurfacePatch // what ApplyPatches raised
	// Corners is set by the mesh pass on the first operand: how close the two surfaces are where the rim has corners.
	Corners CornerSurface
	// Surface, when positive, is how far apart the operand's held and true boundary lie at most, for one whose vertex
	// bounds overstate that (facetedrecord.Payload.BoundaryBound). Only surfaceBound and graphWithin
	// read it.
	Surface float64
	// Late, when set, is a smaller Surface that is read only when the result's own late bound is.
	Late *LateSurface
	// owner maps each directed mesh edge to the facet that walks it, so the
	// twin across a facet edge is one lookup. The graze-or-crossing call
	// needs it: whether an in-plane edge grazes the other operand or crosses
	// it is a property of the edge's TWO adjacent facets, which no facet pair
	// can see (agent-docs/evaluator-design.md §9).
	Owner *edgetable.Table
	// parity caches this operand's vertex projections for the exact ray-parity
	// kernel, which every uncut-component seed, unanchored region probe and
	// near-miss depth witness of one operation asks about THIS operand. The
	// cache is empty until a query sweeps an axis, and it lives exactly as long
	// as the prepared operand does.
	Parity *ParityMesh
	// boxTree is the tree pairTree builds. It is nil for a mesh that no
	// PrepContext prepared.
	boxTree *lazyBoxTree
	// cornerTree is the last whole tree an unmetered cornerMesh of this mesh built, and cornerSplit the last one such
	// a mesh built only where its searches reached.
	cornerTree  *BoxTree
	cornerSplit *splitTree
	// depth builds the depth fields below on the first depth search
	// (prepareDepth). It is nil for a mesh that no PrepContext prepared.
	depth *depthTables
	// depthLevels are setDepthBlocks' summaries of Boxes, which let
	// depthBeyond pass over runs of facets its prune would skip.
	depthLevels [][][2]r3.Vec
	// depthKappa holds fillDepthKappa's per-facet κ bounds and their block
	// maxima, which depthBeyond's threshold prune reads.
	depthKappa [][]float64
	// depthNorms and depthReach are setDepthNormals' per-facet normals and
	// largest vertex coordinate magnitude, which depthFacetDistance and
	// depthCertificate read.
	depthNorms []r3.Vec
	depthReach float64
	// witness holds the bounds witnessClears reads (setWitnessBounds).
	witness *witnessBounds
}

// TwinFacet returns the facet across edge k of facet f — the neighbour a
// watertight mesh's reversed directed edge names.
func (bm *BoolMesh) TwinFacet(f, k int) (int, bool) {
	tri := bm.Tris[f]
	t, ok := bm.Owner.Get(tri[(k+1)%3], tri[k])
	return t, ok && t != f
}

// PrepareFloatNormal computes the correctly rounded float value of one exact
// facet normal. RunContactBatch calls it before starting workers, so workers
// only read the cache; ContactMemo's serial path does the same before use.
func (bm *BoolMesh) PrepareFloatNormal(i int) {
	if bm.FnormsReady[i] {
		return
	}
	bm.Fnorms[i] = bm.Norms[i].Vec()
	bm.FnormsReady[i] = true
}

// TriBox is the facet's float bounding box — float min/max are exact, so the
// box is a true bound.
func TriBox(verts []r3.Vec, tri [3]int) [2]r3.Vec {
	lo, hi := verts[tri[0]], verts[tri[0]]
	for _, vi := range tri[1:] {
		v := verts[vi]
		lo = r3.Vec{X: math.Min(lo.X, v.X), Y: math.Min(lo.Y, v.Y), Z: math.Min(lo.Z, v.Z)}
		hi = r3.Vec{X: math.Max(hi.X, v.X), Y: math.Max(hi.Y, v.Y), Z: math.Max(hi.Z, v.Z)}
	}
	return [2]r3.Vec{lo, hi}
}

func BoxesOverlap(a, b [2]r3.Vec) bool {
	return boxesOverlapByRef(&a, &b)
}

func boxesOverlapByRef(a, b *[2]r3.Vec) bool {
	return a[0].X <= b[1].X && b[0].X <= a[1].X &&
		a[0].Y <= b[1].Y && b[0].Y <= a[1].Y &&
		a[0].Z <= b[1].Z && b[0].Z <= a[1].Z
}

// KeptFacet is one facet of the boolean result, still exact: its corners,
// the global source-face id it approximates, and which operand it came from.
type KeptFacet struct {
	V   [3]proof.Xpt
	Src int
	// Beta is each corner's pre-weld bound (agent-docs/faceted-vertex-bounds-
	// design.md §3.1–§3.3): an operand vertex's own β, a rim vertex's
	// RimBound, or, for a point the cutter placed on the operand facet, that
	// facet's δ. Each is a two-sided claim the corner carries into the stitch.
	Beta [3]float64
	// Near is each corner's lower figure and NearDelta the facet's, set when the Boolean records them.
	Near      [3]float64
	NearDelta float64
	// Keys is each corner's canonical identity, V[k].Key(), when the producer
	// has already read it; the stitch welds by it and reads Key itself for an
	// empty entry. A producer that fills an entry must fill exactly
	// V[k].Key(): the stitch never checks it.
	Keys [3]string
	// Delta is δ of the operand facet this piece lies on, the bound a point of
	// that facet that is no rim point takes (§3.3). Second is set for a piece of
	// the second operand.
	Delta  float64
	Second bool
	// Whole is set for an uncut facet of its operand: corner k is that
	// operand's vertex Tris[Facet][k], with corners 1 and 2 exchanged when
	// Flipped is set.
	Whole, Flipped bool
	// Facet is the index in its operand of the facet this piece lies on.
	Facet int
}

// BooleanKeep is the classification table of §9: which side of the other
// solid each operand's boundary keeps, and whether the kept B side flips
// orientation (a cut turns the tool's skin inside out).
func BooleanKeep(op OperationKind) (bool, bool, bool, error) {
	switch op {
	case OpUnion:
		return false, false, false, nil
	case OpIntersect:
		return true, true, false, nil
	case OpCut:
		return false, true, true, nil
	default:
		return false, false, false, fmt.Errorf(`%w: %q is not a boolean op`, decaderr.ErrBooleanFailed, op)
	}
}

// PairContact is one classified facet pair, kept whole so the decisions the
// PAIR cannot make are made later with the mesh in hand.
type PairContact struct {
	I, J   int // the facet in ma, the facet in mb
	Ta, Tb [3]r3.Vec
	C      TriContact
}

// RimBound is agent-docs/faceted-vertex-bounds-design.md §3.2's pre-weld bound of
// a rim vertex one facet pair creates: the true pieces of the two facets lie
// within deltaA and deltaB of their planes, the two slabs meet in a tube of
// half-width (deltaA + deltaB)/sin θ about the exact crossing line, and the
// true rim point lies in that tube. sin2 is THIS pair's exact squared sine.
// Two exactly held facets amplify nothing and answer 0 at any angle; a
// crossing with no proven positive sine answers +Inf, which the caller
// refuses.
func RimBound(deltaA, deltaB float64, sin2 *SinSquare) float64 {
	d := proofbound.AbsSumUpper(deltaA, deltaB)
	if d <= 0 {
		return 0
	}
	if sin2 == nil {
		return math.Inf(1)
	}
	return proofbound.DivUpper(d, SinLowerBound(sin2))
}

// rimBoundFromSin is RimBound with the sine bound already in hand: sin is
// SinLowerBound of the pair's square when hasSin, and ignored otherwise. A
// caller that also needs the sine computes it once and passes it here.
// RimBound reads the sine only when the slabs are nonzero, so a caller with
// no other use for the sine calls RimBound instead.
func rimBoundFromSin(deltaA, deltaB, sin float64, hasSin bool) float64 {
	d := proofbound.AbsSumUpper(deltaA, deltaB)
	if d <= 0 {
		return 0
	}
	if !hasSin {
		return math.Inf(1)
	}
	return proofbound.DivUpper(d, sin)
}

// MeshBoolean runs the exact-predicate boolean over two prepared operand
// tessellations. It returns the kept, still-exact facets, each corner carrying
// its pre-weld bound, and the largest RimBound any contact segment it used
// gives a rim vertex — the figure the caller refuses at the pair diameter
// (agent-docs/faceted-vertex-bounds-design.md §3.2).
func MeshBoolean(ctx context.Context, op OperationKind, ma, mb *BoolMesh, memo *ContactMemo) ([]KeptFacet, float64, error) {
	return meshBoolean(ctx, op, ma, mb, memo, newKeyMemo)
}

// Stats are the contact figures one MeshBooleanStats call proves beside its
// kept facets. MaxRim is MeshBoolean's rim figure. MinSin is the smallest
// proven crossing sine over every contact segment, +Inf when no segment
// crosses and 0 when one has no proven positive sine; the occupancy record
// reads it (agent-docs/body-refine-design.md §5).
type Stats struct {
	MaxRim float64
	// Lower says the kept facets carry lower figures (near_bound.go).
	Lower bool
	// Surface is BoolMesh.surfaceBound.
	Surface float64
	// Late is BoolMesh.lateSurface.
	Late   *LateSurface
	MinSin float64
	// DeepTerm is the largest, over every contact segment of facets t and u,
	// of 2·max(Bulge_a[t], Bulge_b[u])/sin θ(t, u): +Inf when either operand
	// tracks no bulge or a segment has no proven positive sine.
	DeepTerm float64
	// Contacts lists every contact segment, its facet pair, proven sine and
	// a float box holding it; nil when either operand tracks no bulge.
	Contacts []ContactSite
	// Coplanar is non-nil if and only if the coplanar pass accepted a point
	// (agent-docs/coplanar-contact-design.md §5).
	Coplanar *ContactKeys
	// Flat holds the kept corners' bounds on their planar faces, nil where none is below its vertex bound.
	Flat FlatBounds
}

// ContactSite is one contact segment of facet I of the first operand and J of
// the second: Sin its proven crossing sine (0 when none) and Box a float box
// holding the exact segment.
type ContactSite struct {
	I, J int
	Sin  float64
	Box  [2]r3.Vec
}

// MeshBooleanStats is MeshBoolean that also returns Stats.
func MeshBooleanStats(ctx context.Context, op OperationKind, ma, mb *BoolMesh, memo *ContactMemo) ([]KeptFacet, Stats, error) {
	return meshBooleanStats(ctx, op, ma, mb, memo, newKeyMemo)
}

// maxTouchContacts is how many facet pairs a refusal records in scan order.
// Past it a coplanar scan records only the first pair of each further face
// pair (coplanarFacePairs).
const maxTouchContacts = 64

// FirstContacts is e with its first maxTouchContacts contacts in scan order,
// without the further face pairs a coplanar scan adds. It is e when e has no more.
func (e *TouchContactError) FirstContacts() *TouchContactError {
	if len(e.Contacts) <= maxTouchContacts {
		return e
	}
	first := *e
	first.Contacts = e.Contacts[:maxTouchContacts:maxTouchContacts]
	return &first
}

// coplanarFacePairs holds the source-face pairs whose coplanar facets a scan
// has recorded. A refusal must name every one of them: a caller that moves an
// operand to open the contacts it is told of leaves a skin over a flush face it
// never hears about, such as a through tool's second cap
// (agent-docs/gap-tolerance-design.md §5.2).
type coplanarFacePairs map[[2]int]struct{}

func (p coplanarFacePairs) holds(ma, mb *BoolMesh, i, j int) bool {
	_, ok := p[[2]int{ma.Src[i], mb.Src[j]}]
	return ok
}

func (p coplanarFacePairs) add(ma, mb *BoolMesh, i, j int) {
	p[[2]int{ma.Src[i], mb.Src[j]}] = struct{}{}
}

// coplanarContactOf reads the first operand's outward unit normal at facet i
// and whether facet j of the second faces the other way. The exact normals are
// rounded to float64 only here, for the direction a caller picks.
func coplanarContactOf(ma, mb *BoolMesh, i, j int) TouchContact {
	ma.PrepareFloatNormal(i)
	mb.PrepareFloatNormal(j)
	na, _ := ma.Fnorms[i].Normalize()
	nb, _ := mb.Fnorms[j].Normalize()
	return TouchContact{NormalA: na, Decisive: na.Dot(nb) < 0, FacetsB: []int{j}, Slack: leftSlack(ma, mb, i, j)}
}

// touchOf is the always-decisive contact at facet i of the first operand: an
// edge grazing along a facet, or a point touch.
func touchOf(ma, mb *BoolMesh, i, j int) TouchContact {
	c := contactAt(ma, i, j)
	c.Slack = leftSlack(ma, mb, i, j)
	return c
}

// contactAt is a decisive contact at facet i of the first operand that names
// facet j of the second and no slack.
func contactAt(ma *BoolMesh, i, j int) TouchContact {
	ma.PrepareFloatNormal(i)
	na, _ := ma.Fnorms[i].Normalize()
	return TouchContact{NormalA: na, Decisive: true, FacetsB: []int{j}}
}

// leftSlack is the chord slack of a contact between facet i of ma and facet j of
// mb that the exact predicates found in a modeling operation. No gate has read
// that pair, so its two true pieces may still lie as far apart as their distances
// from the facets' planes add up to. It is zero everywhere else.
func leftSlack(ma, mb *BoolMesh, i, j int) float64 {
	if !ma.LeaveChainGate {
		return 0
	}
	return proofbound.AbsSumUpper(ma.Slab(i), mb.Slab(j))
}

// meshBoolean is MeshBoolean with the exact-point key function supplied, so a
// test can hold the memoized keys to Xpt.Key. One key function serves the
// whole call — the rim map, the point-touch check and both KeepSide passes —
// and its keys travel on the kept facets into the stitch, so a point the two
// operands share is canonicalized once.
func meshBoolean(ctx context.Context, op OperationKind, ma, mb *BoolMesh, memo *ContactMemo, newKeyOf func() func(proof.Xpt) string) ([]KeptFacet, float64, error) {
	kept, stats, err := meshBooleanStats(ctx, op, ma, mb, memo, newKeyOf)
	return kept, stats.MaxRim, err
}

type cornerCheckKey struct{}

// WithCornerCheck returns a context under which the mesh pass calls check once its first operand's Corners are complete,
// and ends with the error check returns.
func WithCornerCheck(ctx context.Context, check func() error) context.Context {
	return context.WithValue(ctx, cornerCheckKey{}, check)
}

func meshBooleanStats(ctx context.Context, op OperationKind, ma, mb *BoolMesh, memo *ContactMemo, newKeyOf func() func(proof.Xpt) string) ([]KeptFacet, Stats, error) {
	wantA, wantB, flipB, err := BooleanKeep(op)
	if err != nil {
		return nil, Stats{}, err
	}
	keyOf := newKeyOf()

	// A Cut can leave a cavity touching the target along the graze, so it
	// retains the refusal instead of applying the contained-wedge rule.
	cuts, err := pairCutsForOperation(ctx, ma, mb, memo, keyOf, op)
	if err != nil {
		return nil, Stats{}, err
	}
	// The pairs' cuts have read every rim corner, so a caller that would give up on one can do so here.
	if check, ok := ctx.Value(cornerCheckKey{}).(func() error); ok {
		if err := check(); err != nil {
			return nil, Stats{}, err
		}
	}

	if err := refuseNonManifoldSharedEdges(cuts.SharedEdges, wantA, wantB); err != nil {
		return nil, Stats{}, err
	}
	if err := ctx.Err(); err != nil {
		return nil, Stats{}, err
	}
	// Each rim point splits facets of both operands. This many pieces is what two closed operands keep when every
	// crossing is simple, so the list seldom grows.
	kept := make([]KeptFacet, 0, len(ma.Tris)+len(mb.Tris)+2*len(cuts.Rims))
	var flat FlatBounds // none beside a zone, as for stats.Lower below
	if len(cuts.Zones) == 0 && (ma.PlanarOwn != nil || mb.PlanarOwn != nil) {
		flat = make(FlatBounds, 2*len(cuts.Rims))
	}
	kept, err = keepSideWith(ctx, kept, ma, mb, cuts.CutsA, cuts.BlockedA, cuts.Rims, wantA, false, keyOf,
		keepOptions{Lower: ma.Lower, NearRims: cuts.NearRims, Coplanar: cuts.CoplanarA, Op: op, Bounds: cuts.CoplanarBounds, Band: cuts.BandA, Flat: flat})
	if err != nil {
		return nil, Stats{}, coplanarRefusal(cuts, err)
	}
	kept, err = keepSideWith(ctx, kept, mb, ma, cuts.CutsB, cuts.BlockedB, cuts.Rims, wantB, flipB, keyOf,
		keepOptions{Lower: ma.Lower, NearRims: cuts.NearRims, Coplanar: cuts.CoplanarB, Op: op, Second: true, Bounds: cuts.CoplanarBounds, Band: cuts.BandB, Flat: flat})
	if err != nil {
		return nil, Stats{}, coplanarRefusal(cuts, err)
	}
	// The crossings of circle intervals charge the pieces of both operands together, so after both passes.
	if err := chargeZones(cuts.Zones, kept); err != nil {
		return nil, Stats{}, coplanarRefusal(cuts, err)
	}
	// A zone's charge raises bounds after the pieces are kept, so no lower figure is stated beside one.
	stats := Stats{Flat: flat, Lower: ma.Lower && len(cuts.Zones) == 0, MaxRim: cuts.MaxRim, MinSin: cuts.MinSin, DeepTerm: cuts.DeepTerm, Contacts: cuts.Contacts}
	if len(cuts.Zones) == 0 {
		// A zone's charge is not told apart from the bounds surfaceBound replaces.
		stats.Surface = ma.surfaceBound(mb, kept, cuts.Rims)
		stats.Late = ma.lateSurface(mb, kept, cuts.Rims, cuts.FixedRim, len(cuts.CoplanarA) > 0)
	}
	if len(cuts.Owned) > 0 {
		stats.Coplanar = &ContactKeys{Owned: cuts.Owned, Legacy: cuts.Legacy}
	}
	return kept, stats, nil
}

// coplanarRefusal maps a side-pass refusal of a pair the coplanar pass admitted
// to the refusal the pair gave before the pass existed, so the gap-tolerance
// retry reads the contacts it always read. A refusal of a pair the pass admitted
// nothing of, and any error that is no expected contact, return as they are.
func coplanarRefusal(cuts pairCutsResult, err error) error {
	if cuts.Legacy == nil || !errors.Is(err, decaderr.ErrUnsupported) {
		return err
	}
	return cuts.Legacy
}

// EdgeOutcome is EdgeSide's reading of an in-plane facet edge.
type EdgeOutcome int

const (
	// EdgeCrossing: the edge's two adjacent facets straddle the partner's plane.
	EdgeCrossing EdgeOutcome = iota
	// EdgeGraze: both adjacent apexes lie strictly on one side of the plane.
	EdgeGraze
	// EdgeCoplanarBounded: the adjacent facet across the edge lies IN the
	// plane, so the edge is the rim of a coplanar patch
	// (agent-docs/coplanar-contact-design.md §3.3).
	EdgeCoplanarBounded
)

// EdgeSide decides whether edge k of facet f — which lies exactly in the
// partner facet's plane — CROSSES that plane, GRAZES it, or bounds a coplanar
// patch, and returns the undirected mesh-edge key in every case. The verdict
// is read off the edge's two adjacent facets: their apex vertices strictly on
// opposite sides is a crossing, strictly on one side is a graze, and an apex
// exactly ON the plane means that facet lies in it. inPlane is then the index
// of the facet that lies in the plane, and -1 otherwise. Both apexes on the
// plane is impossible for a facet that is not itself coplanar with the
// partner, and returns ErrBooleanFailed.
func EdgeSide(m *BoolMesh, f, k int, partner [3]r3.Vec) ([2]int, EdgeOutcome, int, error) {
	tri := m.Tris[f]
	u, v := tri[k], tri[(k+1)%3]
	key := [2]int{min(u, v), max(u, v)}
	twin, ok := m.TwinFacet(f, k)
	if !ok {
		return key, EdgeGraze, -1, fmt.Errorf(`%w: an in-plane facet edge has no twin facet`, decaderr.ErrBooleanFailed)
	}
	tt := m.Tris[twin]
	apex := m.Verts[tri[0]+tri[1]+tri[2]-u-v]
	apexTwin := m.Verts[tt[0]+tt[1]+tt[2]-u-v]
	s0 := proof.OrientSign(partner[0], partner[1], partner[2], apex)
	s1 := proof.OrientSign(partner[0], partner[1], partner[2], apexTwin)
	switch {
	case s0 == 0 && s1 == 0:
		return key, EdgeGraze, -1, fmt.Errorf(`%w: an in-plane facet edge has both adjacent facets in the plane`, decaderr.ErrBooleanFailed)
	case s0 == 0:
		return key, EdgeCoplanarBounded, f, nil
	case s1 == 0:
		return key, EdgeCoplanarBounded, twin, nil
	case s0*s1 < 0:
		return key, EdgeCrossing, -1, nil
	default:
		return key, EdgeGraze, -1, nil
	}
}

// BlockedBetween reports whether the mesh edge two adjacent facets share
// carries an in-plane CROSSING contact. The other operand's boundary passes
// exactly along that edge, so the two facets sit on opposite sides of it: they
// must not flood-fill into one classification, or one of them inherits the
// other's answer.
func BlockedBetween(m *BoolMesh, a, b int, blocked map[[2]int]struct{}) bool {
	if len(blocked) == 0 {
		return false
	}
	ta, tb := m.Tris[a], m.Tris[b]
	for k := range 3 {
		u, v := ta[k], ta[(k+1)%3]
		if _, ok := blocked[[2]int{min(u, v), max(u, v)}]; !ok {
			continue
		}
		if SharesVertices(tb, u, v) {
			return true
		}
	}
	return false
}

func SharesVertices(t [3]int, u, v int) bool {
	hasU, hasV := false, false
	for _, x := range t {
		switch x {
		case u:
			hasU = true
		case v:
			hasV = true
		}
	}
	return hasU && hasV
}

func TriCorners(m *BoolMesh, i int) [3]r3.Vec {
	t, verts := m.Tris[i], m.Verts
	return [3]r3.Vec{verts[t[0]], verts[t[1]], verts[t[2]]}
}

func XtriCorners(m *BoolMesh, i int) [3]proof.Xpt {
	t, verts := m.Tris[i], m.Xverts
	return [3]proof.Xpt{verts[t[0]], verts[t[1]], verts[t[2]]}
}

// newKeyMemo returns a function that reads an exact point's canonical Key
// (a GCD) once per distinct integer pointer set. Cut pieces share corners, and
// an exact point is immutable once built, so the same four pointers always
// give the same key. The memo lives for one MeshBoolean call and holds every
// pointer it was asked about, so no address it keys can be freed and reused
// for another point while it lives.
//
// The two facets on an edge compute the same cut point apart, in the same four
// integers at different addresses. A point whose key needs a GCD is therefore
// also looked up by its integers' lowest words. The full integers decide, and
// one entry per word set bounds the comparisons to one: a point that differs
// takes its own GCD.
func newKeyMemo() func(proof.Xpt) string {
	keys := map[[4]*big.Int]string{}
	type keyed struct {
		point proof.Xpt
		key   string
	}
	var values map[[4]big.Word]keyed
	return func(p proof.Xpt) string {
		raw := [4]*big.Int{p.X, p.Y, p.Z, p.W}
		k, ok := keys[raw]
		if ok {
			return k
		}
		if p.W.BitLen() == int(p.W.TrailingZeroBits())+1 {
			k = p.Key()
			keys[raw] = k
			return k
		}
		words := [4]big.Word{lowWord(p.X), lowWord(p.Y), lowWord(p.Z), lowWord(p.W)}
		if v, ok := values[words]; ok && sameSpelling(v.point, p) {
			k = v.key
		} else {
			k = p.Key()
			if values == nil {
				values = map[[4]big.Word]keyed{}
			}
			values[words] = keyed{point: p, key: k}
		}
		keys[raw] = k
		return k
	}
}

// lowWord is the lowest word of |x|.
func lowWord(x *big.Int) big.Word {
	if w := x.Bits(); len(w) > 0 {
		return w[0]
	}
	return 0
}

// sameSpelling reports whether p and q are spelled with the same four integers.
func sameSpelling(p, q proof.Xpt) bool {
	return p.X.Cmp(q.X) == 0 && p.Y.Cmp(q.Y) == 0 && p.Z.Cmp(q.Z) == 0 && p.W.Cmp(q.W) == 0
}

// keepSide is KeepSide with the exact-point key function supplied.
func keepSide(ctx context.Context, m, other *BoolMesh, cuts map[int][]Xseg, blocked map[[2]int]struct{}, rims map[string]float64, wantInside, flip bool, keyOf func(proof.Xpt) string) ([]KeptFacet, error) {
	return keepSideWith(ctx, nil, m, other, cuts, blocked, rims, wantInside, flip, keyOf, keepOptions{})
}

// keepSideWith is keepSide that also reads coplanar side evidence
// (agent-docs/coplanar-contact-design.md §3.4). Every facet with a coplanar
// partner takes the cut path, even with no surviving segment, and counts as cut
// for the uncut-component flood fill; a region it covers by a partner is kept
// or dropped by coplanarKeep, never by parity or anchor.
// It appends to kept, allocating an independent slice when kept is nil.
func keepSideWith(ctx context.Context, kept []KeptFacet, m, other *BoolMesh, cuts map[int][]Xseg,
	blocked map[[2]int]struct{}, rims map[string]float64, wantInside, flip bool,
	keyOf func(proof.Xpt) string, opts keepOptions,
) ([]KeptFacet, error) {
	var coverBounds roundedCoverBoundsCache
	isCut := func(i int) bool {
		if _, ok := cuts[i]; ok {
			return true
		}
		return len(opts.Coplanar[i]) > 0
	}
	if kept == nil {
		kept = make([]KeptFacet, 0, len(m.Tris))
	}
	emit := func(tri [3]proof.Xpt, beta, near [3]float64, keys [3]string, src int, facet int, whole bool) {
		if flip {
			tri[1], tri[2] = tri[2], tri[1]
			beta[1], beta[2] = beta[2], beta[1]
			near[1], near[2] = near[2], near[1]
			keys[1], keys[2] = keys[2], keys[1]
		}
		kept = append(kept, KeptFacet{
			V: tri, Src: src, Beta: beta, Keys: keys, Delta: m.FacetBound[facet], Facet: facet, Second: opts.Second,
			Whole: whole, Flipped: whole && flip, Near: near, NearDelta: m.nearFacet(facet),
		})
	}

	var flatAt []flatEntry // by vertex of an uncut facet
	if opts.Flat != nil && m.PlanarOwn != nil {
		flatAt = make([]flatEntry, len(m.Verts))
	}
	emitRegion := func(reg CutRegion, i int, cornerKeys [3]string) {
		for _, tri := range reg.Tris {
			var beta [3]float64
			var keys [3]string
			for k, p := range tri {
				keys[k] = keyOf(p)
				beta[k] = CutCornerBound(m, i, cornerKeys, keys[k], rims)
				// A point a flush pair's clip placed keeps that pair's bound (agent-docs/flush-contact-design.md §4.8).
				if b, ok := opts.Bounds[keys[k]]; ok && !slices.Contains(cornerKeys[:], keys[k]) {
					beta[k] = max(beta[k], b)
				}
			}
			// A piece of a separated cap pair near the pair's outlines takes the pair's reach at its corners near
			// them, or at every corner when none is (agent-docs/coplanar-contact-design.md §19.5).
			var near [3]float64
			if opts.Lower {
				for k := range tri {
					near[k] = nearCornerBound(m, i, cornerKeys, keys[k], opts.NearRims)
					if b, ok := opts.Bounds[keys[k]]; ok && !slices.Contains(cornerKeys[:], keys[k]) {
						near[k] = max(near[k], b)
					}
				}
			}
			for _, band := range opts.Band[i] {
				band.raise(tri, &beta)
				if opts.Lower {
					band.raise(tri, &near)
				}
			}
			// Where no corner's bound is above the facet's own, none gains.
			if own := m.flatOwn(i); flatAt != nil && (own < max(beta[0], beta[1], beta[2]) || len(opts.Band[i]) > 0) {
				var flat [3]float64
				for k := range tri {
					rim, known := rims[keys[k]]
					flat[k] = max(own, rim)
					corner := slices.Contains(cornerKeys[:], keys[k])
					if b, ok := opts.Bounds[keys[k]]; ok && !corner {
						flat[k] = max(flat[k], b)
					} else if !ok && !known && !corner {
						flat[k] = math.Inf(1) // a split line's corner may lie inside a rim, whose bound it does not hold
					}
				}
				for _, band := range opts.Band[i] {
					band.raise(tri, &flat)
				}
				for k, p := range tri {
					// A corner that gains nothing takes its vertex bound. A band charges the piece, so its figure is kept.
					if flat[k] < beta[k] || len(opts.Band[i]) > 0 {
						opts.Flat.add(m.Src[i], p.Vec(), flat[k])
					}
				}
			}
			emit(tri, beta, near, keys, m.Src[i], i, false)
		}
	}

	// The cut facets: exact subdivision along the contact chains, then the
	// exact local side-of-contact classification per region.
	var cutFacets []int
	for i := range m.Tris {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		if isCut(i) {
			cutFacets = append(cutFacets, i)
		}
	}
	// Limit live subdivision output while independent facets use separate
	// workers. Consume each batch in the original facet and region order.
	const cutBatchSize = 128
	for start := 0; start < len(cutFacets); start += cutBatchSize {
		facets := cutFacets[start:min(start+cutBatchSize, len(cutFacets))]
		results, err := subdivideBatch(ctx, m, cuts, facets)
		if err != nil {
			return nil, err
		}
		for slot, i := range facets {
			result := results[slot]
			if result.err != nil {
				return nil, result.err
			}
			corners := m.Tris[i]
			cornerKeys := [3]string{keyOf(m.Xverts[corners[0]]), keyOf(m.Xverts[corners[1]]), keyOf(m.Xverts[corners[2]])}
			for _, reg := range result.regions {
				if partners := opts.Coplanar[i]; len(partners) > 0 {
					if coverBounds == nil {
						coverBounds = make(roundedCoverBoundsCache)
					}
					cover, err := coverOfWithBounds(other, partners, reg.probe(), nil, coverBounds)
					if err != nil {
						return nil, err
					}
					if len(cover) > 0 {
						same, err := coverFacing(m, i, other, cover)
						if err != nil {
							return nil, err
						}
						if coplanarKeep(opts.Op, opts.Second, same) {
							emitRegion(reg, i, cornerKeys)
						}
						continue
					}
				}
				inside, err := ClassifyRegion(ctx, reg, other)
				if err != nil {
					return nil, err
				}
				if inside != wantInside {
					continue
				}
				emitRegion(reg, i, cornerKeys)
			}
		}
	}

	// The uncut facets: constant classification per connected uncut
	// component, one exact parity seed each.
	comp := make([]int, len(m.Tris))
	for i := range comp {
		comp[i] = -1
	}
	var adj [][]int
	var err error
	if m.Owner.DescribesSource(m.Tris) {
		// PrepContext built Owner over this very slice, so it holds the
		// table FacetAdjacencyContext would build.
		adj, err = facetAdjacencyFromOwner(ctx, m.Tris, m.Owner)
	} else {
		adj, err = FacetAdjacencyContext(ctx, m.Tris)
	}
	if err != nil {
		return nil, err
	}
	next := 0
	// vertexKeys holds the key of each vertex an uncut facet has emitted.
	var vertexKeys []string
	queue := make([]int, 0, len(m.Tris)-len(cutFacets))
	componentWork := 0
	for i := range m.Tris {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		if isCut(i) || comp[i] != -1 {
			continue
		}
		id := next
		next++
		// Every facet joins one component, so the components share one queue.
		first := len(queue)
		queue = append(queue, i)
		comp[i] = id
		for head := first; head < len(queue); head++ {
			componentWork++
			if componentWork%256 == 0 {
				if err := ctx.Err(); err != nil {
					return nil, err
				}
			}
			f := queue[head]
			for _, nb := range adj[f] {
				if isCut(nb) || comp[nb] != -1 {
					continue
				}
				if BlockedBetween(m, f, nb, blocked) {
					continue
				}
				comp[nb] = id
				queue = append(queue, nb)
			}
		}
		members := queue[first:]
		// Every facet has a real interior to probe: prepBoolMesh refused the
		// operand outright if any facet collapsed.
		seed := XtriCorners(m, members[0])
		probe := XCentroid(seed[0], seed[1], seed[2])
		inside, onBoundary, err := MeshParityAllContext(ctx, probe, other.Parity)
		if err != nil {
			return nil, err
		}
		if onBoundary {
			return nil, ErrUnclassifiableContact(`an operand facet touches the other operand's boundary`)
		}
		if inside != wantInside {
			continue
		}
		kept = slices.Grow(kept, len(members))
		if vertexKeys == nil {
			vertexKeys = make([]string, len(m.Xverts))
		}
		for _, f := range members {
			t := m.Tris[f]
			x := XtriCorners(m, f)
			var keys [3]string
			for k, v := range t {
				if vertexKeys[v] == "" {
					if m.VertKeys != nil && m.VertKeys[v] != "" {
						vertexKeys[v] = m.VertKeys[v]
					} else {
						vertexKeys[v] = keyOf(x[k])
					}
				}
				keys[k] = vertexKeys[v]
			}
			var near [3]float64
			if opts.Lower {
				near = [3]float64{m.nearVertex(t[0]), m.nearVertex(t[1]), m.nearVertex(t[2])}
			}
			if flatAt != nil {
				own, group := m.flatOwn(f), m.Src[f]+1
				for k, v := range t {
					if m.VertexBound[v] <= own || flatAt[v].group == group && flatAt[v].bound >= own {
						continue
					}
					// An operand edge the other solid crosses is a rim even where it cuts no facet.
					flatAt[v] = flatEntry{group: group, bound: max(own, rims[keys[k]])}
					opts.Flat.add(m.Src[f], m.Verts[v], flatAt[v].bound)
				}
			}
			emit(x, [3]float64{m.VertexBound[t[0]], m.VertexBound[t[1]], m.VertexBound[t[2]]}, near, keys, m.Src[f], f, true)
		}
	}
	return kept, nil
}

// CutCornerBound is the pre-weld bound of one corner of a piece CutTriangle
// cut from facet i (agent-docs/faceted-vertex-bounds-design.md §3.1–§3.3), the
// corner named by its exact key: one of the facet's own corners keeps that
// vertex's β, a rim vertex takes the largest RimBound recorded for it, a
// point that is both takes the larger, and any other point — a split-line or
// edge point the cutter placed on the held facet — lies on the facet and
// takes its δ.
func CutCornerBound(m *BoolMesh, i int, cornerKeys [3]string, key string, rims map[string]float64) float64 {
	beta, known := 0.0, false
	for k, ck := range cornerKeys {
		if ck == key {
			beta, known = max(beta, m.VertexBound[m.Tris[i][k]]), true
		}
	}
	if rim, ok := rims[key]; ok {
		beta, known = max(beta, rim), true
	}
	if !known {
		return m.FacetBound[i]
	}
	return beta
}

// ClassifyRegion decides whether a subdivision region lies inside the other
// solid. A region anchored to a contact chain is decided by the exact side
// of the partner facet's plane — the other solid's boundary IS that facet
// along the shared chain edge, so the side is the answer; an unanchored
// region (an artifact of the loop-opening split lines) falls back to exact
// parity.
func ClassifyRegion(ctx context.Context, reg CutRegion, other *BoolMesh) (bool, error) {
	if reg.HasAnchor {
		switch s := reg.probeSide(); {
		case s < 0:
			return true, nil
		case s > 0:
			return false, nil
		default:
			return false, fmt.Errorf(`%w: a region probe landed on its contact plane`, decaderr.ErrBooleanFailed)
		}
	}
	inside, onBoundary, err := MeshParityAllContext(ctx, reg.Probe, other.Parity)
	if err != nil {
		return false, err
	}
	if onBoundary {
		return false, ErrUnclassifiableContact(`a subdivision region touches the other operand's boundary`)
	}
	return inside, nil
}

func AllFacets(m *BoolMesh) []int {
	out := make([]int, len(m.Tris))
	for i := range out {
		out[i] = i
	}
	return out
}

// FacetAdjacencyContext maps each facet to its edge neighbors through the
// watertight mesh's paired directed edges, with bounded cancellation checks.
func FacetAdjacencyContext(ctx context.Context, tris [][3]int) ([][]int, error) {
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	owner := edgetable.New(3 * len(tris))
	for i := range tris {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
			owner.SetFacets(tris[i:min(i+256, len(tris))], i)
		}
	}
	return facetAdjacencyFromOwner(ctx, tris, owner)
}

// facetAdjacencyFromOwner reads each facet's neighbors from owner, which must
// map every directed edge of tris to the last facet that walks it. Each
// facet's neighbors come in edge order k = 0, 1, 2.
func facetAdjacencyFromOwner(ctx context.Context, tris [][3]int, owner *edgetable.Table) ([][]int, error) {
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	adj := make([][]int, len(tris))
	var neighbors []int
	edges := owner.View()
	for i, tri := range tris {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		for k := range 3 {
			if twin, ok := edges.Get(tri[(k+1)%3], tri[k]); ok && twin != i {
				if adj[i] == nil {
					if neighbors == nil {
						if err := ctx.Err(); err != nil {
							return nil, err
						}
						neighbors = make([]int, 3*len(tris))
					}
					adj[i] = neighbors[3*i : 3*i : 3*i+3]
				}
				adj[i] = append(adj[i], twin)
			}
		}
	}
	return adj, nil
}

// XCentroid is (a+b+c)/3, exact. Dividing by 3 multiplies the shared
// denominator by 3 rather than dividing the numerators by it, since a
// numerator need not be a multiple of 3 — the same "multiply w, never divide
// the numerator" rule every homogeneous construction here follows.
func XCentroid(a, b, c proof.Xpt) proof.Xpt {
	bwcw := new(big.Int).Mul(b.W, c.W)
	awcw := new(big.Int).Mul(a.W, c.W)
	awbw := new(big.Int).Mul(a.W, b.W)
	var scratch big.Int
	axis := func(ax, bx, cx *big.Int) *big.Int {
		s := new(big.Int).Mul(ax, bwcw)
		scratch.Mul(bx, awcw)
		s.Add(s, &scratch)
		scratch.Mul(cx, awbw)
		s.Add(s, &scratch)
		return s
	}
	w := new(big.Int).Mul(awbw, c.W)
	w.Mul(w, big.NewInt(3))
	return proof.Xpt(proof.XhpStripTwosOwned(proof.Xhp{
		X: axis(a.X, b.X, c.X),
		Y: axis(a.Y, b.Y, c.Y),
		Z: axis(a.Z, b.Z, c.Z),
		W: w,
	}))
}

// errBoxesMeet stops FacetBoxesMeet's search at the first pair.
var errBoxesMeet = errors.New("facet boxes meet")

// FacetBoxesMeet reports whether some facet box of ma meets one of mb. Operands
// without such a pair have no contact to explain.
func FacetBoxesMeet(ctx context.Context, ma, mb *BoolMesh) (bool, error) {
	if len(ma.Boxes) < len(mb.Boxes) {
		ma, mb = mb, ma
	}
	tree := newQueryBoxTree(mb.Boxes)
	for i, box := range ma.Boxes {
		if i%proofbound.WorkPollInterval == 0 {
			if err := ctx.Err(); err != nil {
				return false, err
			}
		}
		err := tree.visitOverlaps(box, nil, func(int) error { return errBoxesMeet })
		if errors.Is(err, errBoxesMeet) {
			return true, nil
		}
		if err != nil {
			return false, err
		}
	}
	return false, nil
}
