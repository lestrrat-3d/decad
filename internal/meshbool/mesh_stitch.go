package meshbool

import (
	"context"
	"errors"
	"fmt"
	"math"
	"math/big"
	"math/bits"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/edgetable"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// StitchedMesh is the boolean output after welding, conforming and rounding:
// the held float mesh, its per-facet source-face ids, and the proven terms the
// rounding's own error composes from.
type StitchedMesh struct {
	Verts []r3.Vec
	Tris  [][3]int
	Src   []int
	// round is the proven displacement (mm) of one vertex under the final
	// float rounding: no held vertex is farther than this from the exact
	// point it stands for.
	Round float64
	// Move bounds how far the rounding and the splits of nearly flat facets after it (splitCollapsed) took any point of
	// the exact surface.
	Move float64
	// Merged holds the places where the rounding put more than one exact vertex or one that is not its own rounding, and
	// the split middles.
	Merged map[r3.Vec]struct{}
	// Inserted holds, for each vertex a conforming split put on a facet's edge, that facet's bound on its source face.
	Inserted FlatBounds
	// Settled is what this stitch proved of the facets its rounding left
	// alone, or nil (topo.Settled).
	Settled *topo.Settled
	// Held checks that the rounding folded no facet through another and dropped
	// none that the kept ones leave uncovered (CheckHeldRounding). The stitch
	// does not run it. It is nil when every held vertex is its exact point,
	// because the exact mesh is embedded.
	Held *topo.HeldCheck
	// preArea upper-bounds the area of the surface the rounding acted ON —
	// the stitched surface BEFORE any facet was dropped, and along the whole
	// motion from it to the held mesh. It is what the volume error is charged
	// against, NOT the held mesh's area: a facet the weld collapses is gone
	// from the held mesh, and charging the rounding against what survived
	// would leave that facet's own swept volume out of the bound.
	PreArea float64
	// dropArea upper-bounds the area of the facets the weld collapsed, which
	// the held mesh no longer carries. The reported surface area is short by
	// exactly this much, so the area bound must cover it.
	DropArea float64
	// MoveArea bounds how far the rounding changed the areas of the facets it
	// did not drop, taken before any split. The vertex bounds cover it for a
	// reader of those; a reader of the held area alone charges it.
	MoveArea float64
	// SplitArea and SplitVolume bound the change in surface area and in occupied
	// volume that splitting nearly flat facets made after the rounding
	// (splitCollapsed). Round and PreArea do not cover them.
	SplitArea, SplitVolume float64
	// VertexBound is β(v) per held vertex (agent-docs/faceted-vertex-bounds-design.md
	// §3.4): the largest, over the exact vertices the held one stands for, of
	// that exact vertex's pre-weld bound plus its own rounding distance to the
	// held float, rounded up. An exact vertex held at its own float adds
	// nothing, so an operand vertex keeps its operand β to the bit.
	VertexBound []float64
	// LowerBound, set when StitchOptions.Lower asks and some vertex has a lower figure, is VertexBound over the
	// kept corners' lower figures (near_bound.go). gaps and splits are what it reads of the rounding.
	LowerBound []float64
	gaps       []heldGap
	splits     []facetSplit
	// split lists the middle corners splitCollapsed used. The facets around one
	// are no exact facets even where none of their corners moved.
	split []int
	// moved marks the held vertices that differ from an exact vertex they
	// stand for or weld several. It is nil when none does. scanned holds the
	// facets as the edge scan left them, in exact vertex numbers, and flips
	// how many the needle flip rewrote after it.
	moved []bool
	// from and heldFrom relate the held vertices to the first operand's
	// (stitchFrom) until settle reads them.
	from     *stitchFrom
	heldFrom []int32
	// remap gives each exact vertex's held vertex.
	remap []int
	// area holds the area term of each facet of Tris, or nil.
	area    []proofbound.AreaTerm
	scanned [][3]int
	flips   int
	// dropped is what Held reads of the facets the weld collapsed.
	dropped DroppedFacets
}

// RoundingVolumeBound bounds the occupied-volume change of the final rounding,
// including facets the weld collapsed and nearly flat facets split after it.
func (m *StitchedMesh) RoundingVolumeBound() float64 {
	swept := proofbound.SweptVolumeAllow(m.Round, m.PreArea)
	if m.SplitVolume == 0 {
		return swept
	}
	return proofbound.AbsSumUpper(swept, m.SplitVolume)
}

// RoundingAreaBound bounds the surface area the held mesh lost or gained by
// dropping the facets the weld collapsed and splitting nearly flat ones.
func (m *StitchedMesh) RoundingAreaBound() float64 {
	if m.SplitArea == 0 {
		return m.DropArea
	}
	return proofbound.AbsSumUpper(m.DropArea, m.SplitArea)
}

// stitchFacets welds the kept facets by shared exact vertices, makes the
// subdivision conforming (a vertex lying exactly on another facet's edge
// splits that facet — exact incidence, so nothing moves), audits closure,
// and rounds to float64. The audit is the §9 guarantee: every directed edge
// pairs with its reverse, or the boolean fails — never a cracked mesh.
func StitchFacetsContext(ctx context.Context, kept []KeptFacet) (*StitchedMesh, error) {
	return StitchFacetsWith(ctx, kept, StitchOptions{})
}

// StitchOptions are the optional stages of StitchFacetsWith. The zero value is
// StitchFacetsContext.
type StitchOptions struct {
	// Coplanar, when non-nil, adds the manifold audit of
	// agent-docs/coplanar-contact-design.md §5 after the conforming passes: a
	// result that meets itself along an edge or at a vertex the coplanar pass
	// accepted returns Coplanar.Legacy, the refusal the switch-off pass gives.
	Coplanar *ContactKeys
	// SimplifyPlanar re-triangulates the planar faces of the result on their
	// corners alone (agent-docs/coplanar-contact-design.md §7).
	SimplifyPlanar bool
	// Operands are the first and the second operand's held meshes with what
	// the stitches that built them proved (settledEdges). A kept facet marked
	// Whole is welded by its vertex numbers there. An empty entry welds every
	// corner by its key.
	Operands [2]StitchOperand
	// inject, set only by tests, replaces the result of the rest of the stitch
	// on a simplified mesh, to exercise the fallback.
	inject error
	// Lower asks for StitchedMesh.LowerBound.
	Lower bool
	// WeldUnwritable tries one more weld first, of the rounding-sized sides under
	// unwritableSide (agent-docs/faceted-vertex-bounds-design.md §3.4).
	WeldUnwritable bool
}

// StitchFacetsWith is StitchFacetsContext with the stages opts selects.
func StitchFacetsWith(ctx context.Context, kept []KeptFacet, opts StitchOptions) (*StitchedMesh, error) {
	if len(kept) == 0 {
		return nil, fmt.Errorf(`%w: the operation leaves no boundary at all`, decaderr.ErrBooleanFailed)
	}
	// Each kept facet contributes three corners before welding, so the facet
	// count is a useful estimate for the unique stitched vertices. The output
	// triangles, source ids and facet bounds retain one entry per kept facet
	// unless the conforming pass splits one.
	vertexCap := len(kept)
	xverts := make([]proof.Xpt, 0, vertexCap)
	// xbeta is each exact vertex's pre-weld bound: the largest claim any kept
	// facet corner makes for it, raised below by every conforming split that
	// inserts it into another facet's edge.
	xbeta := make([]float64, 0, vertexCap)
	index := make(map[string]int, vertexCap)
	// xkeys is each exact vertex's canonical key.
	xkeys := make([]string, 0, vertexCap)
	// Exact vertices are immutable after construction. Reuse the stitched
	// index when another incident facet carries the same four integer pointers.
	indexByRaw := make(map[[4]*big.Int]int)
	// addVert welds p by its canonical key: key when the kept facet carries
	// it (KeptFacet.Keys), else p.Key(), read once per pointer set.
	addVert := func(p proof.Xpt, key string) int {
		if key != "" {
			i, ok := index[key]
			if !ok {
				i = len(xverts)
				index[key] = i
				xverts = append(xverts, p)
				xbeta = append(xbeta, 0)
				xkeys = append(xkeys, key)
			}
			return i
		}
		raw := [4]*big.Int{p.X, p.Y, p.Z, p.W}
		if i, ok := indexByRaw[raw]; ok {
			return i
		}
		k := p.Key()
		i, ok := index[k]
		if !ok {
			i = len(xverts)
			index[k] = i
			xverts = append(xverts, p)
			xbeta = append(xbeta, 0)
			xkeys = append(xkeys, k)
		}
		indexByRaw[raw] = i
		return i
	}
	tris := make([][3]int, 0, len(kept))
	src := make([]int, 0, len(kept))
	// facetBound is each stitched triangle's δ: the largest corner claim of
	// the kept facet it descends from. A conforming split keeps its parent's
	// figure, since every sub-triangle lies on that held facet.
	facetBound := make([]float64, 0, len(kept))
	whole := newWholeWeld(opts.Operands)
	for i, f := range kept {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		var a, b, c int
		if side := operandSide(f.Second); f.Whole && opts.Operands[side].Tris != nil {
			a, b, c = whole.weld(side, f, len(tris), addVert)
		} else {
			a, b, c = addVert(f.V[0], f.Keys[0]), addVert(f.V[1], f.Keys[1]), addVert(f.V[2], f.Keys[2])
		}
		if a == b || b == c || c == a {
			return nil, fmt.Errorf(`%w: a kept facet collapsed`, decaderr.ErrBooleanFailed)
		}
		tris = append(tris, [3]int{a, b, c})
		src = append(src, f.Src)
		for k, vi := range [3]int{a, b, c} {
			xbeta[vi] = max(xbeta[vi], f.Beta[k])
		}
		facetBound = append(facetBound, max(f.Beta[0], f.Beta[1], f.Beta[2]))
	}

	// The conforming passes, the needle flip and the final rounding read the
	// same exact vertices (a split inserts existing vertices into edges,
	// never new ones), so they are rounded once here.
	approx := make([]r3.Vec, len(xverts))
	for i, p := range xverts {
		approx[i] = p.Vec()
	}
	newBudget := func() *proofbound.WorkBudget { return proofbound.NewWorkBudget(ctx) }
	var low *lowerClaims
	if opts.Lower {
		low = lowerClaimsOf(kept, tris, len(xverts))
	}
	inserted := FlatBounds{}
	if err := conformRoundsLow(ctx, newBudget, xverts, approx, &tris, &src, &facetBound, xbeta, low, whole.settledEdges(approx, len(tris)), inserted); err != nil {
		return nil, err
	}
	if opts.Coplanar != nil {
		if err := auditContactManifold(tris, xverts, opts.Coplanar); err != nil {
			return nil, err
		}
	}
	if opts.SimplifyPlanar {
		in := PlanarMesh{Xverts: xverts, Approx: approx, Xbeta: xbeta, Tris: tris, Src: src, FacetBound: facetBound}
		if low != nil {
			in.XLow = low.x
		}
		simplified, changed, err := SimplifyPlanarFaces(ctx, in)
		if err != nil {
			return nil, err
		}
		if changed {
			out, err := finishStitchFrom(ctx, simplified.Xverts, simplified.Approx, simplified.Xbeta,
				simplified.Tris, simplified.Src, simplified.FacetBound, nil, opts.WeldUnwritable)
			if opts.inject != nil {
				out, err = nil, opts.inject
			}
			if err == nil {
				out.Inserted = inserted
				if low != nil {
					out.LowerBound, err = out.lowerBounds(ctx, simplified.XLow)
				}
				out.gaps, out.splits = nil, nil
				return out, err
			}
			// A closure refusal on the simplified mesh runs
			// the rest of the stitch on the unsimplified one. The context and
			// every other error return as they are.
			if ctx.Err() != nil || !simplifyFallbackError(err) {
				return nil, err
			}
		}
	}
	out, err := finishStitchFrom(ctx, xverts, approx, xbeta, tris, src, facetBound, whole.from(), opts.WeldUnwritable)
	if err != nil {
		return nil, err
	}
	out.Inserted = inserted
	// Before settle, which releases the map from the exact vertices.
	if low != nil {
		if out.LowerBound, err = out.lowerBounds(ctx, low.x); err != nil {
			return nil, err
		}
	}
	out.gaps, out.splits = nil, nil
	out.settle(len(xverts), tris, xkeys)
	return out, nil
}

// simplifyFallbackError reports whether err is a refusal the unsimplified mesh
// may not share, such as the closure audit's.
func simplifyFallbackError(err error) bool {
	return errors.Is(err, decaderr.ErrBooleanFailed) || errors.Is(err, decaderr.ErrUnsupported)
}

var errRoundedBoundary = fmt.Errorf(`%w: the rounded boundary does not close`, decaderr.ErrBooleanFailed)

// finishStitch is the rest of the stitch for a conformed exact mesh: the needle
// flip, the closure audit and the rounding. It edits tris,
// src and facetBound in place.
func finishStitch(ctx context.Context, xverts []proof.Xpt, approx []r3.Vec, xbeta []float64,
	tris [][3]int, src []int, facetBound []float64) (*StitchedMesh, error) {
	return finishStitchFrom(ctx, xverts, approx, xbeta, tris, src, facetBound, nil, false)
}

// finishStitchFrom is finishStitch that reuses what the first operand's
// record holds of the facets the result copies (stitchFrom); from may be nil.
func finishStitchFrom(ctx context.Context, xverts []proof.Xpt, approx []r3.Vec, xbeta []float64,
	tris [][3]int, src []int, facetBound []float64, from *stitchFrom, unwritable bool) (*StitchedMesh, error) {
	// A needle's apex can round across its longest edge, which no float-box
	// move clears; flipping that edge where the exact surface allows it keeps
	// the surface and leaves no such facet to round (mesh_needle.go).
	scanned := slices.Clone(tris)
	flips, err := flipNeedlesHeld(ctx, xverts, approx, tris, src, facetBound)
	if err != nil {
		return nil, err
	}

	// Closure audit: each directed edge exactly once, each with its reverse.
	// A closed boundary has three edge uses per triangle and two per key.
	// Open boundaries may grow the table; this hint admits no geometry.
	edges := edgetable.New(len(tris) + len(tris)/2)
	if !stitchEdgesPaired(tris, edges) {
		// Two facets on one set of corners with opposite windings enclose
		// nothing, yet put four uses on an edge (cancelOpposedFacets).
		tris, src, _ = cancelOpposedFacets(tris, src, facetBound)
		edges = edgetable.New(len(tris) + len(tris)/2)
		if len(tris) == 0 || !stitchEdgesPaired(tris, edges) {
			return nil, fmt.Errorf(`%w: the stitched boundary does not close`, decaderr.ErrBooleanFailed)
		}
	}
	// Retain only a small table for the rounded audit. Release a large one
	// before the rounding and embedding work allocates its own geometry.
	if len(tris) > 4096 {
		edges = nil
	}
	out, err := roundStitchedFrom(ctx, xverts, approx, xbeta, tris, src, edges, true, from, unwritable)
	if err == errRoundedBoundary {
		var alternate []r3.Vec
		alternate, err = separateRoundedVertices(ctx, xverts, approx)
		if err == nil {
			out, err = roundStitchedFrom(ctx, xverts, alternate, xbeta, tris, src, edges, false, from, unwritable)
		}
		if err == nil {
			for i, v := range alternate {
				if v != approx[i] {
					out.Merged[approx[i]], out.Merged[v] = struct{}{}, struct{}{}
				}
			}
		}
	}
	if err != nil {
		return nil, err
	}
	// The facets the edge scan left, for settle. A cancelled pair renumbers them.
	if len(scanned) == len(tris) {
		out.scanned, out.flips = scanned, flips
	}
	return out, nil
}

// cancelOpposedFacets returns the facets without the pairs that have the same
// three corners and opposite windings. Such a pair bounds no volume, and its
// two uses of each directed edge cancel, so the surface around it is the same
// solid's boundary. Conforming two operands whose corners differ by less than
// their rounding leaves such pairs. The slices returned are new when a pair
// goes.
func cancelOpposedFacets(tris [][3]int, src []int, facetBound []float64) ([][3]int, []int, []float64) {
	// canonical starts a facet at its lowest corner, which keeps the winding.
	canonical := func(t [3]int) [3]int {
		switch min(t[0], t[1], t[2]) {
		case t[1]:
			return [3]int{t[1], t[2], t[0]}
		case t[2]:
			return [3]int{t[2], t[0], t[1]}
		}
		return t
	}
	waiting := make(map[[3]int][]int, len(tris))
	gone := make([]bool, len(tris))
	found := false
	for i, t := range tris {
		c := canonical(t)
		opposite := [3]int{c[0], c[2], c[1]}
		if held := waiting[opposite]; len(held) > 0 {
			gone[i], gone[held[len(held)-1]], found = true, true, true
			waiting[opposite] = held[:len(held)-1]
			continue
		}
		waiting[c] = append(waiting[c], i)
	}
	if !found {
		return tris, src, facetBound
	}
	var keptTris [][3]int
	var keptSrc []int
	var keptBound []float64
	for i := range tris {
		if !gone[i] {
			keptTris = append(keptTris, tris[i])
			keptSrc = append(keptSrc, src[i])
			keptBound = append(keptBound, facetBound[i])
		}
	}
	return keptTris, keptSrc, keptBound
}

// roundStitched rounds the exact stitched mesh to float64 and proves the
// held mesh closed. Whether the rounding keeps it embedded is out.Held, unrun. edges is a table the rounded audit may
// clear and reuse, or nil. exactClosed certifies tris after the current
// finishStitch call's needle flips and before any rounding retry.
//
// Corners the rounding left at most weldUlps float steps apart along an edge
// become one vertex, as corners that round to one float do. The facets between
// them have no plane the held floats can state. Beside a facet that thin, corners
// further apart become one too (needleHosts); that weld is tried first and the
// one at weldUlps steps second. When a weld opens the boundary, joins two fans of
// facets at one vertex, removes a component or drops a facet no kept one covers
// (weldUncovers), or moves a corner that a weld at flatUlps steps leaves alone
// into another facet (weldFolds), the next one runs, down to flatUlps steps. When
// that one fails too, the rounding runs without a weld. With unwritable set, the
// weld of unwritableHosts runs before them all.
func roundStitched(ctx context.Context, xverts []proof.Xpt, approx []r3.Vec, xbeta []float64,
	tris [][3]int, src []int, edges *edgetable.Table, exactClosed bool) (*StitchedMesh, error) {
	return roundStitchedFrom(ctx, xverts, approx, xbeta, tris, src, edges, exactClosed, nil, false)
}

// roundStitchedFrom is roundStitched that reuses what the first operand's
// record holds of the facets the result copies; from may be nil.
func roundStitchedFrom(ctx context.Context, xverts []proof.Xpt, approx []r3.Vec, xbeta []float64,
	tris [][3]int, src []int, edges *edgetable.Table, exactClosed bool, from *stitchFrom,
	unwritable bool) (*StitchedMesh, error) {
	beside, needles, err := needleHosts(ctx, approx, tris)
	if err != nil {
		return nil, err
	}
	wide, short, err := roundedHosts(ctx, approx, tris, weldUlps)
	if err != nil {
		return nil, err
	}
	var tiny []int
	if unwritable {
		if tiny, err = unwritableHosts(ctx, approx, tris); err != nil {
			return nil, err
		}
	}
	if !needles && !short && tiny == nil {
		return roundStitchedAtFrom(ctx, xverts, approx, xbeta, tris, src, edges, exactClosed, nil, from)
	}
	narrow, narrowShort, err := roundedHosts(ctx, approx, tris, flatUlps)
	if err != nil {
		return nil, err
	}
	for _, hosts := range [][]int{tiny, beside, wide} {
		further := weldsFurther(approx, hosts, narrow)
		if len(further) == 0 {
			continue
		}
		out, err := roundStitchedAtFrom(ctx, xverts, approx, xbeta, tris, src, edges, false, hosts, from)
		if err == nil {
			folds, err := weldFolds(ctx, out, further)
			if err != nil {
				return nil, err
			}
			if !folds {
				return out, nil
			}
		}
		if err := ctx.Err(); err != nil {
			return nil, err
		}
	}
	if narrowShort {
		out, err := roundStitchedAtFrom(ctx, xverts, approx, xbeta, tris, src, edges, false, narrow, from)
		if err == nil {
			return out, nil
		}
		if err := ctx.Err(); err != nil {
			return nil, err
		}
	}
	return roundStitchedAtFrom(ctx, xverts, approx, xbeta, tris, src, edges, exactClosed, nil, from)
}

// weldsFurther returns the positions that take a corner under wide which narrow
// leaves elsewhere. A nil narrow moves no corner.
func weldsFurther(approx []r3.Vec, wide, narrow []int) map[r3.Vec]struct{} {
	var out map[r3.Vec]struct{}
	for i, host := range wide {
		other := i
		if narrow != nil {
			other = narrow[i]
		}
		if approx[host] == approx[other] {
			continue
		}
		if out == nil {
			out = make(map[r3.Vec]struct{})
		}
		out[approx[host]] = struct{}{}
	}
	return out
}

// weldFolds reports whether a facet around one of the corners at the positions
// at meets another facet improperly. It picks between two welds of one mesh, and
// reads only the facets the wider one moved. The whole mesh is out.Held's to
// check.
func weldFolds(ctx context.Context, out *StitchedMesh, at map[r3.Vec]struct{}) (bool, error) {
	h := HeldRounding{Verts: out.Verts, Tris: out.Tris, Moved: make([]bool, len(out.Verts)), Movable: make([]bool, len(out.Verts))}
	for v, p := range out.Verts {
		_, h.Moved[v] = at[p]
	}
	return HasHeldFold(ctx, h)
}

// roundStitchedAt is roundStitched with each vertex placed at the rounding of
// its host, or at its own when hosts is nil.
func roundStitchedAt(ctx context.Context, xverts []proof.Xpt, approx []r3.Vec, xbeta []float64,
	tris [][3]int, src []int, edges *edgetable.Table, exactClosed bool, hosts []int) (*StitchedMesh, error) {
	return roundStitchedAtFrom(ctx, xverts, approx, xbeta, tris, src, edges, exactClosed, hosts, nil)
}

// roundStitchedAtFrom is roundStitchedAt that reuses what the first operand's
// record holds of the facets the result copies; from may be nil.
func roundStitchedAtFrom(ctx context.Context, xverts []proof.Xpt, approx []r3.Vec, xbeta []float64,
	tris [][3]int, src []int, edges *edgetable.Table, exactClosed bool, hosts []int, from *stitchFrom) (*StitchedMesh, error) {
	// Round to float64, welding vertices whose roundings coincide — two exact
	// points closer than an ulp become one held vertex — and drop the facets
	// that collapse under the weld: a collapsed facet's two real directed
	// edges cancel each other, so closure survives, and the final audit
	// re-proves it. A collapsed facet is a zero-area triangle, so it moves
	// neither the volume integral nor the area sum of the HELD mesh — but the
	// facet it stands for was not zero-area before the weld, and what it did
	// carry has to be answered for. Two answers, below: the swept volume and
	// the missing area are charged against the PRE-ROUND surface (preArea,
	// dropArea), and a whole component welded out of existence is REFUSED —
	// there no bound would help, because a lump would be gone from the body
	// (its volume, its place in the lump count, its share of the bounds) while
	// the closure audit, which the surviving components still pass, reports
	// nothing wrong.
	out := &StitchedMesh{
		Verts:  make([]r3.Vec, 0, len(xverts)),
		Merged: map[r3.Vec]struct{}{},
		Tris:   make([][3]int, 0, len(tris)),
		Src:    make([]int, 0, len(tris)),
	}
	floatIdx := make(map[r3.Vec]int, len(xverts))
	remap := make([]int, len(xverts))
	for i := range xverts {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		v := approx[i]
		if hosts != nil {
			v = approx[hosts[i]]
		}
		fi, ok := floatIdx[v]
		if !ok {
			fi = len(out.Verts)
			floatIdx[v] = fi
			out.Verts = append(out.Verts, v)
		}
		if ok || v != approx[i] {
			out.Merged[v], out.Merged[approx[i]] = struct{}{}, struct{}{}
		}
		remap[i] = fi
	}

	dropped := make([]bool, len(tris))
	welded := make([][3]int, len(tris))
	for ti, tri := range tris {
		a, b, c := remap[tri[0]], remap[tri[1]], remap[tri[2]]
		welded[ti] = [3]int{a, b, c}
		if a == b || b == c || c == a {
			dropped[ti] = true
			continue
		}
		out.Tris = append(out.Tris, [3]int{a, b, c})
		out.Src = append(out.Src, src[ti])
	}
	if len(out.Tris) == 0 {
		return nil, fmt.Errorf(`%w: the whole result collapsed under rounding`, decaderr.ErrBooleanFailed)
	}
	if err := RefuseWeldedAwayComponent(ctx, tris, dropped); err != nil {
		return nil, err
	}
	if hosts != nil {
		if bare, err := weldUncovers(uncharged, welded, dropped); err != nil {
			return nil, err
		} else if bare {
			return nil, errRoundedBoundary
		}
		links := make(map[int]map[int][]int)
		for i, host := range hosts {
			if approx[i] != approx[host] {
				links[remap[i]] = map[int][]int{}
			}
		}
		if pinched, err := weldPinches(uncharged, out.Tris, links); err != nil {
			return nil, err
		} else if pinched {
			return nil, errRoundedBoundary
		}
	}
	split, err := splitCollapsed(ctx, uncharged, out, roundedFrom{exact: xverts, remap: remap})
	if err != nil {
		return nil, err
	}
	out.SplitArea, out.SplitVolume = splitCharges(split)
	for _, s := range split {
		out.split = append(out.split, s.middle)
		out.Merged[out.Verts[s.middle]] = struct{}{}
	}
	gaps, worst, err := heldGaps(ctx, xverts, remap, out.Verts)
	if err != nil {
		return nil, err
	}
	out.recordHeldCheck(func(i int) bool { return gaps[i].apart }, remap)
	// worst is the max PER-COORDINATE distance from an exact vertex to the
	// held float that stands for it. The consumers read a 3D distance bound, and all three
	// coordinates can round at once (internal/proofbound/bounds.go,
	// proofbound.Radius3D). A positive rational error can round to zero as
	// float64, so preserve that proof before widening it to a 3D radius.
	if worst.apart {
		out.Round = proofbound.Radius3D(proofbound.ProvenUpRound(worst.dist))
	}
	vertexBound, err := heldVertexBounds(ctx, gaps, xbeta, remap, len(out.Verts))
	if err != nil {
		return nil, err
	}
	chargeSplits(split, vertexBound)
	out.Move = out.Round
	for _, s := range split {
		out.Move = proofbound.AbsSumUpper(out.Move, s.lift)
	}
	out.VertexBound, out.gaps, out.splits = vertexBound, gaps, split
	// The pre-round surface: every facet the exact stitch produced, dropped
	// ones included, measured on the held vertices and inflated by the
	// rounding they may each have travelled (internal/proofbound/bounds.go, proofbound.PerturbedAreaUpper).
	out.remap = remap
	out.PreArea, out.area = from.preArea(out, remap, welded, len(split) == 0 && !slices.Contains(dropped, true))
	var droppedTris [][3]int
	for ti := range tris {
		if dropped[ti] {
			droppedTris = append(droppedTris, welded[ti])
		}
	}
	out.DropArea = proofbound.PerturbedAreaUpper(out.Verts, droppedTris, out.Round)
	if worst.apart {
		for ti, tri := range tris {
			if ti%256 == 0 {
				if err := ctx.Err(); err != nil {
					return nil, err
				}
			}
			if w := welded[ti]; !dropped[ti] && (gaps[tri[0]].apart || gaps[tri[1]].apart || gaps[tri[2]].apart) {
				out.MoveArea = proofbound.AbsSumUpper(out.MoveArea,
					proofbound.PerturbedTriangleAreaAllow(out.Verts[w[0]], out.Verts[w[1]], out.Verts[w[2]], out.Round))
			}
		}
	}
	out.dropped = DroppedFacets{Tris: droppedTris, splits: split}

	// Every exact vertex kept its index and every triangle survived in order.
	// Rounding changes coordinates only, so the exact census still holds.
	if exactClosed && len(out.Verts) == len(xverts) && len(out.Tris) == len(tris) {
		return out, nil
	}
	if edges == nil {
		edges = edgetable.New(len(out.Tris) + len(out.Tris)/2)
	} else {
		edges.Clear()
	}
	if !stitchEdgesPaired(out.Tris, edges) {
		return nil, errRoundedBoundary
	}
	return out, nil
}

// separateRoundedVertices retries a failed weld using unused corners of each
// exact point's float box. All other rounded points reserve their locations.
func separateRoundedVertices(ctx context.Context, exact []proof.Xpt, approx []r3.Vec) ([]r3.Vec, error) {
	result := slices.Clone(approx)
	owners := make(map[r3.Vec]int, len(approx))
	for i, p := range approx {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		owners[p]++
	}
	changed := false
	for i, p := range approx {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		if owners[p] < 2 {
			continue
		}
		for _, candidate := range FloatBoxCorners(exact[i]) {
			if owners[candidate] != 0 {
				continue
			}
			result[i] = candidate
			owners[candidate] = 1
			owners[p]--
			changed = true
			break
		}
	}
	if !changed {
		return nil, errRoundedBoundary
	}
	return result, nil
}

// stitchEdgesPaired proves that every directed edge appears once and has its
// reverse. edges must be empty.
func stitchEdgesPaired(tris [][3]int, edges *edgetable.Table) bool { return edges.Paired(tris) }

// stitchEdgesPairedStep is stitchEdgesPaired that calls step before each facet.
// Each undirected key records the two directions as bits; a repeated bit fails
// immediately, so a third use cannot cancel a duplicate in the opposite
// direction. No reverse-key lookup is needed.
func stitchEdgesPairedStep(step func() error, tris [][3]int, edges *edgetable.Table) (bool, error) {
	// open counts the keys whose direction bits are not yet both set. Bits only
	// grow, so the final all-keys-are-3 check is open == 0, with no iteration.
	open := 0
	for _, tri := range tris {
		if err := step(); err != nil {
			return false, err
		}
		for k, a := range tri {
			b := tri[(k+1)%3]
			var direction uint8 = 1
			if a > b {
				a, b = b, a
				direction = 2
			} else if a == b {
				// A self-edge is its own reverse in the directed census.
				direction = 3
			}
			v, found := edges.Get(a, b)
			seen := uint8(v)
			if seen&direction != 0 {
				return false, nil
			}
			now := seen | direction
			edges.Set(a, b, int(now))
			if !found && now != 3 {
				open++
			} else if found && now == 3 {
				open--
			}
		}
	}
	return open == 0, nil
}

// maxGap is the largest of gaps, polling ctx every 256 vertices.
func maxGap(ctx context.Context, gaps []*big.Rat) (*big.Rat, error) {
	worst := new(big.Rat)
	for i, d := range gaps {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		if d.Cmp(worst) > 0 {
			worst = d
		}
	}
	return worst, nil
}

// HeldVertexBounds is agent-docs/faceted-vertex-bounds-design.md §3.4's weld, per
// vertex: each exact vertex's own rounding distance to the held float that
// stands for it, read exactly and widened to a 3D radius, is added to that
// exact vertex's pre-weld bound, and a held vertex takes the largest sum over
// the exact vertices welded into it. An exact vertex its float holds exactly
// adds nothing and is not rounded up, so its bound passes through unchanged.
func HeldVertexBounds(ctx context.Context, xverts []proof.Xpt, xbeta []float64, remap []int, held []r3.Vec) ([]float64, error) {
	gaps, _, err := heldGaps(ctx, xverts, remap, held)
	if err != nil {
		return nil, err
	}
	return heldVertexBounds(ctx, gaps, xbeta, remap, len(held))
}

// heldGap is how far an exact vertex lies from the held float that stands for
// it: CoordDistance rounded to the nearest float, and whether the exact
// distance is not zero, which its rounding alone can hide.
type heldGap struct {
	dist  float64
	apart bool
}

// heldGaps returns each exact vertex's heldGap to the float remap gives it, and
// the largest of them.
func heldGaps(ctx context.Context, xverts []proof.Xpt, remap []int, held []r3.Vec) ([]heldGap, heldGap, error) {
	gaps := make([]heldGap, len(xverts))
	var worst heldGap
	for i, p := range xverts {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, heldGap{}, err
			}
		}
		v := held[remap[i]]
		if dyadicVertexDenotes(p, v) {
			continue
		}
		dist, apart := proof.XptFloatGap(p, v)
		gaps[i] = heldGap{dist: dist, apart: apart}
		worst = heldGap{dist: max(worst.dist, dist), apart: worst.apart || apart}
	}
	return gaps, worst, nil
}

// roundedGap is the heldGap of an exact distance.
func roundedGap(gap *big.Rat) heldGap {
	if gap.Sign() == 0 {
		return heldGap{}
	}
	dist, _ := gap.Float64()
	return heldGap{dist: dist, apart: true}
}

// heldVertexBoundsFromGaps is HeldVertexBounds over gaps already computed:
// gaps[i] is CoordDistance from exact vertex i to the held float remap[i], and
// n is the number of held vertices.
func heldVertexBoundsFromGaps(ctx context.Context, gaps []*big.Rat, xbeta []float64, remap []int, n int) ([]float64, error) {
	return heldVertexBoundsOf(ctx, len(gaps), func(i int) heldGap { return roundedGap(gaps[i]) }, xbeta, remap, n)
}

// heldVertexBounds is heldVertexBoundsFromGaps over rounded gaps.
func heldVertexBounds(ctx context.Context, gaps []heldGap, xbeta []float64, remap []int, n int) ([]float64, error) {
	return heldVertexBoundsOf(ctx, len(gaps), func(i int) heldGap { return gaps[i] }, xbeta, remap, n)
}

// heldVertexBoundsOf is heldVertexBounds over the gaps that gapOf gives exact
// vertices 0 to count-1.
func heldVertexBoundsOf(ctx context.Context, count int, gapOf func(int) heldGap, xbeta []float64, remap []int, n int) ([]float64, error) {
	out := make([]float64, n)
	for i := range count {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		fi := remap[i]
		beta := xbeta[i]
		if gap := gapOf(i); gap.apart {
			beta = proofbound.AbsSumUpper(beta, proofbound.Radius3D(proofbound.ProvenUpRound(gap.dist)))
		}
		if proofbound.IsNonFinite(beta) {
			return nil, fmt.Errorf(`%w: a result vertex's displacement bound is not finite`, decaderr.ErrUnsupported)
		}
		out[fi] = max(out[fi], beta)
	}
	return out, nil
}

// CoordDistance is the exact largest per-coordinate distance from p to v.
//
// A p of positive power-of-two weight that is exactly v takes a shortcut that
// forms no difference and no rational: the distance is then exactly zero, which
// is what the full computation returns. Every other input, including a
// nonpositive or other weight and a non-finite v, takes the full computation,
// so the result and any panic are those of coordDistanceFull.
func CoordDistance(p proof.Xpt, v r3.Vec) *big.Rat {
	if dyadicVertexDenotes(p, v) {
		return new(big.Rat)
	}
	return coordDistanceFull(p, v)
}

// coordDistanceFull is CoordDistance without the exact-vertex shortcut.
func coordDistanceFull(p proof.Xpt, v r3.Vec) *big.Rat {
	// All three exact differences share one denominator. Compare their
	// absolute numerators, then reduce only the largest distance. Xsub owns
	// its result, so taking absolute values cannot mutate p or its aliases.
	d := proof.Xsub(p, proof.XptOf(v))
	d.X.Abs(d.X)
	d.Y.Abs(d.Y)
	d.Z.Abs(d.Z)
	d.W.Abs(d.W)
	n := d.X
	if d.Y.Cmp(n) > 0 {
		n = d.Y
	}
	if d.Z.Cmp(n) > 0 {
		n = d.Z
	}
	return proof.RatFrac(new(big.Rat), n, d.W)
}

// roundingGaps returns, per exact vertex, its largest coordinate distance to
// the held float that stands for it, and records out.Held.
func roundingGaps(ctx context.Context, xverts []proof.Xpt, remap []int, out *StitchedMesh) ([]*big.Rat, error) {
	gaps := make([]*big.Rat, len(xverts))
	for i, p := range xverts {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		gaps[i] = CoordDistance(p, out.Verts[remap[i]])
	}
	out.recordHeldCheck(func(i int) bool { return gaps[i].Sign() != 0 }, remap)
	return gaps, nil
}

// recordHeldCheck sets m.Held to the scan of every facet around a held vertex
// that differs from an exact vertex it stands for: one the rounding moved, or
// one that welds several, and of every facet splitCollapsed made. The check also
// reads the facets the weld collapsed; a weld always marks its vertex. apart
// reports whether exact vertex i differs from its held float. It answers from
// what the caller holds and converts nothing: the replay path charges no work
// for it.
func (m *StitchedMesh) recordHeldCheck(apart func(i int) bool, remap []int) {
	moved := make([]bool, len(m.Verts))
	seen := make([]bool, len(m.Verts))
	differs := false
	for i, fi := range remap {
		if apart(i) || seen[fi] {
			moved[fi], differs = true, true
		}
		seen[fi] = true
	}
	for _, b := range m.split {
		moved[b], differs = true, true
	}
	if !differs {
		return
	}
	m.moved = moved
	h := HeldRounding{Verts: m.Verts, Tris: m.Tris, Moved: moved, Movable: make([]bool, len(m.Verts))}
	// The stitch sets m.VertexBound and m.dropped after this call, and the check
	// runs later.
	m.Held = topo.NewHeldCheck(func(ctx context.Context) error {
		return CheckHeldRounding(ctx, h, m.VertexBound, m.dropped)
	})
}

// RefuseWeldedAwayComponent refuses the one class of weld collapse no bound can
// answer for: a connected component of the stitched surface EVERY facet of
// which the weld collapses. That component is a shell — a lump of the result,
// or a cavity inside one — and dropping all of it removes the lump from the
// body entirely: its volume, its place in Lumps(), its reach in the bounds box.
// The closure audit does not catch it, because the components that remain still
// close; nothing else in the pipeline would report it either. Every other
// collapse is an edge contraction WITHIN a component that survives, and the
// rounding bounds account for it: the swept volume is charged against the
// pre-round surface (preArea) and the missing facet area against dropArea, both
// of which count the dropped facets.
//
// A component is refused only when none of its facets is alive, so with no
// dropped facet at all every component is alive and the answer is nil. That
// case is returned before the facet adjacency is built, which is the cost of
// the call; the adjacency never fails except on context cancellation, which the
// entry check still reports.
func RefuseWeldedAwayComponent(ctx context.Context, tris [][3]int, dropped []bool) error {
	whole, err := weldsAwayComponent(ctx, uncharged, tris, dropped)
	if err != nil {
		return err
	}
	if whole {
		return fmt.Errorf(`%w: a whole component of the result welds away under float rounding — the lump would vanish from the body, and no volume, lump count or bound could then be trusted; this evaluator refuses rather than drop it`, decaderr.ErrUnsupported)
	}
	return nil
}

// weldsAwayComponent reports whether a component of tris has no facet left. step
// is called before each facet is read, on every pass; the adjacency's own pass
// over the facets is charged before it runs, and polls ctx.
func weldsAwayComponent(ctx context.Context, step func() error, tris [][3]int, dropped []bool) (bool, error) {
	if err := ctx.Err(); err != nil {
		return false, err
	}
	anyDropped := false
	for _, d := range dropped {
		if err := step(); err != nil {
			return false, err
		}
		if d {
			anyDropped = true
			break
		}
	}
	if !anyDropped {
		return false, nil
	}
	comp := make([]int, len(tris))
	for i := range comp {
		if err := step(); err != nil {
			return false, err
		}
		comp[i] = -1
	}
	// The adjacency reads every facet twice.
	for range 2 * len(tris) {
		if err := step(); err != nil {
			return false, err
		}
	}
	adj, err := FacetAdjacencyContext(ctx, tris)
	if err != nil {
		return false, err
	}
	work := 0
	for i := range tris {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return false, err
			}
		}
		if err := step(); err != nil {
			return false, err
		}
		if comp[i] != -1 {
			continue
		}
		queue := []int{i}
		comp[i] = i
		alive := false
		for len(queue) > 0 {
			work++
			if work%256 == 0 {
				if err := ctx.Err(); err != nil {
					return false, err
				}
			}
			if err := step(); err != nil {
				return false, err
			}
			f := queue[0]
			queue = queue[1:]
			alive = alive || !dropped[f]
			for _, nb := range adj[f] {
				if comp[nb] != -1 {
					continue
				}
				comp[nb] = i
				queue = append(queue, nb)
			}
		}
		if !alive {
			return true, nil
		}
	}
	return false, nil
}

// dyadicVertexDenotes reports whether p is exactly the float vertex v, from
// machine words alone: it forms no big.Int, no big.Rat and allocates nothing.
// It answers true only when it has proved equality, and false when the
// weight is not a power of two, v is not finite, or p and v differ, so a false
// answer decides nothing. A coordinate is equal exactly when numerator =
// v * 2^k for the weight 2^k, and v = sign * m * 2^e with m the integer
// significand of the float, so the numerator must be sign * m * 2^(e+k).
func dyadicVertexDenotes(p proof.Xpt, v r3.Vec) bool {
	if p.W.Sign() <= 0 {
		return false
	}
	k := p.W.BitLen() - 1
	if p.W.TrailingZeroBits() != uint(k) {
		return false
	}
	return dyadicCoordDenotes(p.X, v.X, k) && dyadicCoordDenotes(p.Y, v.Y, k) && dyadicCoordDenotes(p.Z, v.Z, k)
}

// dyadicCoordDenotes reports whether n == f * 2^k exactly, for a finite f.
func dyadicCoordDenotes(n *big.Int, f float64, k int) bool {
	b := math.Float64bits(f)
	biased := int(b >> 52 & 0x7ff)
	frac := b & (1<<52 - 1)
	if biased == 0x7ff {
		return false
	}
	if biased == 0 && frac == 0 {
		return n.Sign() == 0
	}
	m, e := frac|1<<52, biased-1075
	if biased == 0 {
		m, e = frac, -1074
	}
	if (n.Sign() < 0) != (b>>63 != 0) || n.Sign() == 0 {
		return false
	}
	// n must equal m * 2^s. A negative s needs m divisible by 2^-s.
	s := e + k
	if s < 0 {
		if s <= -64 || bits.TrailingZeros64(m) < -s {
			return false
		}
		m >>= uint(-s)
		s = 0
	}
	if n.BitLen() != bits.Len64(m)+s || int(n.TrailingZeroBits()) < s {
		return false
	}
	words := n.Bits()
	var got uint64
	for i := 0; i < 64; {
		pos := s + i
		wi, off := pos/bits.UintSize, pos%bits.UintSize
		if wi >= len(words) {
			break
		}
		got |= uint64(words[wi]) >> uint(off) << uint(i)
		i += bits.UintSize - off
	}
	return got == m
}
