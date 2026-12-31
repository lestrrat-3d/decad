package triangulation

import (
	"cmp"
	"context"
	"errors"
	"fmt"
	"math"
	"unsafe"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/tessellation"
)

// Point2 is a plane-local coordinate in millimetres.
type Point2 = sectionrecord.Point2

// WrapLoftError re-sentinels a cap refusal as ErrUnsupported (design O8):
// sketch authenticated each source profile before the record reached the
// builder, so a triangulation refusal is this evaluator failing to state the
// body, never a claim that the body does not exist. Cancellation is unchanged.
func WrapLoftError(err error) error {
	if err == nil || errors.Is(err, context.Canceled) || errors.Is(err, context.DeadlineExceeded) {
		return err
	}
	return fmt.Errorf(`%w: the loft cap triangulator could not state this profile: %s`, decaderr.ErrUnsupported, err)
}

// This is the cap triangulator behind Body.Tessellate: a plane region
// given as a chorded outer boundary plus hole boundaries becomes triangles by
// hole bridging (Eberly's max-u visibility construction) followed by ear
// clipping — correct for non-convex outlines with holes, and deterministic.

// isBridgeStub identifies a zero-area corner created by hole bridging.
// Distinct collinear vertices remain part of the boundary.
func isBridgeStub(ia, ib, ic int) bool {
	return ia == ic || ia == ib || ib == ic
}

// Cross2 returns the z-component of (b − a) × (c − a): positive when a, b, c
// turn counter-clockwise.
func Cross2(a, b, c Point2) float64 {
	return (b.U-a.U)*(c.V-a.V) - (b.V-a.V)*(c.U-a.U)
}

// SignedLoopArea returns twice the signed area of an indexed loop. A positive
// result means the loop winds counter-clockwise.
func SignedLoopArea(points []Point2, loop []int) float64 {
	var sum float64
	for i, id := range loop {
		a, b := points[id], points[loop[(i+1)%len(loop)]]
		sum += a.U*b.V - a.V*b.U
	}
	return sum
}

// pointInTri reports whether p lies inside or on the triangle a, b, c,
// whichever way the triangle is wound.
func pointInTri(p, a, b, c Point2) bool {
	d1 := Cross2(a, b, p)
	d2 := Cross2(b, c, p)
	d3 := Cross2(c, a, p)
	hasNeg := d1 < 0 || d2 < 0 || d3 < 0
	hasPos := d1 > 0 || d2 > 0 || d3 > 0
	return !hasNeg || !hasPos
}

// Triangulate triangulates the plane region bounded by loops of
// indices into pts — loops[0] the outer boundary, counter-clockwise; the rest
// holes, clockwise — and returns counter-clockwise triangles as index triples.
// Each hole is bridged into the outer boundary at its vertex of maximum u,
// turning the region into one weakly-simple polygon, which ear clipping then
// reduces; zero-area corners are dropped without emitting a facet. The caller
// context reaches every quadratic bridge and ear-clipping walk, and so does the
// budget it carries (proofbound.WithWork).
func Triangulate(ctx context.Context, pts []Point2, loops [][]int) ([][3]int, error) {
	return triangulate(ctx, pts, loops, nil)
}

// TriangulateReplay keeps the ordinary bridge order and shares one finite
// meter with the patch caller through bridge setup and ear clipping.
func TriangulateReplay(ctx context.Context, pts []Point2, loops [][]int,
	replay *proofbound.ReplayBudget) ([][3]int, error) {
	if replay == nil {
		return nil, decaderr.ErrUnsupported
	}
	return triangulate(ctx, pts, loops, replay)
}

func triangulate(ctx context.Context, pts []Point2, loops [][]int,
	replay *proofbound.ReplayBudget) ([][3]int, error) {
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	if len(loops) == 0 || len(loops[0]) < 3 {
		return nil, fmt.Errorf(`%w: a cap needs at least three boundary samples`, decaderr.ErrDegenerate)
	}
	if replay != nil {
		if len(loops) > 4096 {
			return nil, decaderr.ErrUnsupported
		}
		var total uint64
		for _, loop := range loops {
			if err := replay.SpendWork(ctx, 1); err != nil {
				return nil, err
			}
			if len(loop) < 3 || total+uint64(len(loop)) > 4096 {
				return nil, decaderr.ErrUnsupported
			}
			total += uint64(len(loop))
		}
		n := uint64(len(loops[0]))
		h := uint64(len(loops) - 1)
		for _, loop := range loops {
			for _, index := range loop {
				if err := replay.SpendWork(ctx, 16); err != nil {
					return nil, err
				}
				if index < 0 || index >= len(pts) ||
					proofbound.IsNonFinite(pts[index].U) || proofbound.IsNonFinite(pts[index].V) {
					return nil, decaderr.ErrUnsupported
				}
			}
		}
		if err := replay.ReserveArray(ctx, n, uint64(unsafe.Sizeof(int(0)))); err != nil {
			return nil, err
		}
		if err := replay.ReserveArray(ctx, h, uint64(unsafe.Sizeof([]int{}))); err != nil {
			return nil, err
		}
		if err := replay.ReserveArray(ctx, h, uint64(unsafe.Sizeof(float64(0)))); err != nil {
			return nil, err
		}
		if err := replay.ReserveArray(ctx, h, uint64(unsafe.Sizeof(int(0)))); err != nil {
			return nil, err
		}
		if err := replay.ReserveRecords(ctx, n+3*h); err != nil {
			return nil, err
		}
		if err := replay.SpendWork(ctx, 32*(n+h)); err != nil {
			return nil, err
		}
	}
	budget := proofbound.NewWorkBudget(ctx)
	if work := proofbound.CarriedWork(ctx); work != nil {
		budget = work // the bridges and the ears below read it from ctx
		if err := work.SpendWork(uint64(len(loops[0]) + 3*len(loops))); err != nil {
			return nil, err
		}
	}
	merged := append([]int(nil), loops[0]...)
	holes := append([][]int(nil), loops[1:]...)
	// Bridge right-to-left so each hole's visibility ray meets geometry that
	// is already part of the merged polygon. Each key is read once, under the
	// budget: the comparison is a leaf, and rescanning a hole's samples inside
	// it would put a walk of every hole behind every comparison.
	keys := make([]float64, len(holes))
	for i, hole := range holes {
		if replay != nil {
			if err := replay.SpendWork(ctx, 32*uint64(len(hole))); err != nil {
				return nil, err
			}
		}
		var err error
		if keys[i], err = maxU(budget, pts, hole); err != nil {
			return nil, err
		}
	}
	order := make([]int, len(holes))
	for i := range order {
		order[i] = i
	}
	if replay == nil {
		// The index breaks a tie, so the order is that of a stable sort.
		if err := proofbound.SortWithin(budget, order, func(i, j int) int { return cmp.Or(cmp.Compare(keys[j], keys[i]), i-j) }); err != nil {
			return nil, err
		}
	} else {
		// Stable insertion gives the same descending key order as SliceStable.
		// Every comparison and moved index is charged before it is reached.
		for i := 1; i < len(order); i++ {
			key, j := order[i], i
			for j > 0 {
				if err := replay.SpendWork(ctx, 32); err != nil {
					return nil, err
				}
				if keys[order[j-1]] >= keys[key] {
					break
				}
				if err := replay.SpendWork(ctx, 16); err != nil {
					return nil, err
				}
				order[j] = order[j-1]
				j--
			}
			order[j] = key
		}
	}
	for _, h := range order {
		hole := holes[h]
		if err := budget.Step(); err != nil {
			return nil, err
		}
		if replay != nil {
			// One ray scan, one reflex scan, two occurrence scans, one splice
			// copy, and the hole's maximum-u scan are bounded by these lengths.
			n, k := uint64(len(merged)), uint64(len(hole))
			if err := replay.SpendWork(ctx, 128*(5*n+2*k+64)); err != nil {
				return nil, err
			}
			if err := replay.ReserveRecords(ctx, n+k+2); err != nil {
				return nil, err
			}
			if err := replay.ReserveArray(ctx, n+k+2, uint64(unsafe.Sizeof(int(0)))); err != nil {
				return nil, err
			}
		}
		var err error
		merged, err = BridgeHole(ctx, pts, merged, hole)
		if err != nil {
			return nil, err
		}
	}
	if replay != nil {
		return EarClipReplay(ctx, pts, merged, replay)
	}
	return EarClip(ctx, pts, merged)
}

// maxU returns the largest u-coordinate over the loop's vertices.
func maxU(budget *proofbound.WorkBudget, pts []Point2, loop []int) (float64, error) {
	u := math.Inf(-1)
	for _, i := range loop {
		if err := budget.Step(); err != nil {
			return 0, err
		}
		u = math.Max(u, pts[i].U)
	}
	return u, nil
}

// BridgeHole splices a hole loop into the merged polygon along a bridge
// between two mutually visible vertices — Eberly's construction: from the
// hole vertex M of maximum u, cast a ray in +u to the closest boundary
// crossing I on edge (a, b); bridge to the edge endpoint P of maximum u
// unless a reflex vertex inside triangle (M, I, P) is closer to the ray, in
// which case bridge to that vertex.
func BridgeHole(ctx context.Context, pts []Point2, merged, hole []int) ([]int, error) {
	if len(hole) < 3 {
		return nil, fmt.Errorf(`%w: a hole needs at least three boundary samples`, decaderr.ErrDegenerate)
	}
	budget := proofbound.NewWorkBudget(ctx)
	if work := proofbound.CarriedWork(ctx); work != nil {
		budget = work
		// The choice of the occurrence reads merged twice, and the splice copies both loops.
		if err := work.SpendWork(3*uint64(len(merged)) + uint64(len(hole)) + 2); err != nil {
			return nil, err
		}
	}
	mi := 0
	for i := 1; i < len(hole); i++ {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		if pts[hole[i]].U > pts[hole[mi]].U {
			mi = i
		}
	}
	m := pts[hole[mi]]

	// The closest crossing of the ray m + t·(1, 0) with the merged boundary.
	// The half-open rule counts a crossing at a shared vertex exactly once
	// and skips horizontal edges.
	n := len(merged)
	bestU := math.Inf(1)
	bestEdge := -1
	for i := range n {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		a, b := pts[merged[i]], pts[merged[(i+1)%n]]
		if (a.V <= m.V) == (b.V <= m.V) {
			continue
		}
		u := a.U + (m.V-a.V)*(b.U-a.U)/(b.V-a.V)
		if u < m.U || u >= bestU {
			continue
		}
		bestU = u
		bestEdge = i
	}
	if bestEdge < 0 {
		// A hole with no boundary crossing anywhere along its +u ray is not
		// inside the region at all. That is the operand's own geometry, which
		// no tolerance changes, so it stays an untyped ErrDegenerate that
		// Verify returns (agent-docs/interference-design.md §7.1).
		return nil, fmt.Errorf(`%w: a hole lies outside its cap boundary`, decaderr.ErrDegenerate)
	}
	if bestU == m.U {
		// The nearest crossing IS the hole vertex: the chorded hole touches the
		// chorded boundary it is being bridged into, and a zero-length bridge
		// would emit duplicate directed edges — a cracked mesh. Each chording
		// lies within its own sagitta of the true curve, so a pinch between
		// them is a property of where the chords fell, the same class
		// tessellation.RequireLoopClearance refuses: an expected undecided outcome
		// (agent-docs/interference-design.md §7.1), never a wrong mesh.
		return nil, tessellation.NewExpectedError(fmt.Errorf(`%w: a hole touches its cap boundary`, decaderr.ErrDegenerate))
	}
	hit := Point2{U: bestU, V: m.V}
	ai, bi := bestEdge, (bestEdge+1)%n
	a, b := pts[merged[ai]], pts[merged[bi]]

	// P: the intersected edge's endpoint of maximum u (a vertical edge ties;
	// take the upper endpoint). Bridging to the edge's far endpoint — even when
	// the ray's hit point I lands exactly on the near endpoint — is what keeps
	// the bridge off a hole edge collinear with the +u ray: an axis-aligned
	// tunnel whose corner shares the ray's v would otherwise get a bridge
	// running along its own edge, a zero-area sliver ear clipping dissolves and
	// leaves cracked. The far endpoint's visibility is proven by the reflex
	// search below, so this is Eberly's construction as stated, never a nearer
	// short-circuit that trades a proof for a coincidence.
	bridge := ai
	if b.U > a.U || (b.U == a.U && b.V > a.V) {
		bridge = bi
	}
	p := pts[merged[bridge]]
	if p == m {
		// The bridge target coincides with the hole vertex: the same chord-
		// placed pinch as above, and the same expected undecided outcome.
		return nil, tessellation.NewExpectedError(fmt.Errorf(`%w: a hole touches its cap boundary`, decaderr.ErrDegenerate))
	}
	// A reflex vertex inside triangle (M, I, P) would block the bridge; of
	// those, the one whose direction from M lies closest to the ray (nearest
	// first on ties) is visible instead.
	bestCos, bestDist := math.Inf(-1), math.Inf(1)
	for j := range n {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		if j == bridge {
			continue
		}
		r := pts[merged[j]]
		prev, next := pts[merged[(j-1+n)%n]], pts[merged[(j+1)%n]]
		if Cross2(prev, r, next) >= 0 {
			continue
		}
		if !pointInTri(r, m, hit, p) {
			continue
		}
		d := math.Hypot(r.U-m.U, r.V-m.V)
		if d == 0 {
			continue
		}
		cos := (r.U - m.U) / d
		if cos > bestCos || (cos == bestCos && d < bestDist) {
			bestCos, bestDist = cos, d
			bridge = j
		}
	}

	// The chosen bridge VERTEX is proven visible from M, but a vertex two
	// earlier bridges already landed on appears at several positions in merged,
	// and only one of them can take this bridge without crossing the channels
	// already cut there. Pick that position by the wedge each occurrence owns.
	occ, ok := bridgeOccurrence(pts, merged, bridge, m)
	if !ok {
		// No occurrence's interior wedge admits the bridge: the anchor is already
		// so densely bridged that this hole's channel has nowhere consistent to
		// go. That is a property of where the chords fell, the same class
		// tessellation.RequireLoopClearance refuses — an expected undecided outcome, never a
		// wrong mesh.
		return nil, tessellation.NewExpectedError(fmt.Errorf(`%w: no occurrence of a hole's bridge anchor admits the bridge`, decaderr.ErrDegenerate))
	}
	bridge = occ

	// Splice: …, bridge, M, the hole walked once around, M, bridge, … — the
	// bridge edge appears twice, once in each direction, keeping the merged
	// polygon weakly simple and counter-clockwise.
	out := make([]int, 0, n+len(hole)+2)
	out = append(out, merged[:bridge+1]...)
	for k := 0; k <= len(hole); k++ {
		out = append(out, hole[(mi+k)%len(hole)])
	}
	out = append(out, merged[bridge:]...)
	return out, nil
}

type earVertex struct {
	point Point2
	turn  float64
	index int
}

type earSide struct {
	origin Point2
	du, dv float64
}

func newEarSide(a, b Point2) earSide {
	return earSide{origin: a, du: b.U - a.U, dv: b.V - a.V}
}

func (e earSide) cross(p Point2) float64 {
	return e.du*(p.V-e.origin.V) - e.dv*(p.U-e.origin.U)
}

// EarClip triangulates a counter-clockwise weakly-simple polygon by ear
// clipping: a strictly convex corner whose triangle contains no reflex vertex
// is emitted and removed. A zero-area (collinear) corner is removed WITHOUT
// emitting only when it is a bridge stub — the tip of a bridge's zero-width
// there-and-back channel, recognised by an index coincidence among the corner's
// three vertices (the spike apex has the SAME anchor index on both sides, and
// the residual doubled anchor an adjacent identical index). Removing such a
// stub drops only a bridge edge and its exact reverse, no boundary. A collinear
// corner whose three vertices are DISTINCT indices is a genuine boundary corner
// — its two edges are real boundary edges (possibly one from each of two holes
// sharing a horizontal v-line) — so it is deferred, never collapsed, since
// merging its edges would drop a boundary edge and crack the shared band. The
// deferred vertex turns strictly convex once an adjacent corner is clipped.
//
// Both ends of a bridge stand in the polygon twice, and the reflex copy of an
// ear's own corner lies on the ear without entering it: the interior angles at the
// two copies do not overlap. Once a pass clips nothing, the passes after it no
// longer let such a copy block. A pass that still clips nothing means the boundary
// self-intersects, which is an error, never a wrong mesh.
func EarClip(ctx context.Context, pts []Point2, poly []int) ([][3]int, error) {
	return earClip(ctx, pts, poly, earGridMin)
}

// earClip is EarClip with the fewest corners it reads through an earGrid. Every gridMin gives the same result.
func earClip(ctx context.Context, pts []Point2, poly []int, gridMin int) ([][3]int, error) {
	tris := make([][3]int, 0, len(poly))
	if len(poly) < 3 {
		return tris, nil
	}
	// Each corner is read in blocks of up to 256, which a carried budget is charged for ahead of the block.
	work := proofbound.CarriedWork(ctx)
	charge := func(n int) error {
		if work == nil {
			return nil
		}
		return work.SpendWork(uint64(n))
	}
	if err := charge(2 * len(poly)); err != nil {
		return nil, err
	}
	idx := make([]earVertex, len(poly))
	for i, id := range poly {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		p := pts[id]
		prev, next := poly[(i-1+len(poly))%len(poly)], poly[(i+1)%len(poly)]
		idx[i] = earVertex{point: p, turn: Cross2(pts[prev], p, pts[next]), index: id}
	}
	// A carried budget is charged by how far the scan gets before a blocking corner, so it keeps the scan.
	var grid *earGrid
	if work == nil && len(idx) >= gridMin {
		grid = newEarGrid(idx)
	}
	passCopies := false
	for len(idx) > 2 {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		n := len(idx)
		clipped := false
		for i := range n {
			if i%256 == 0 {
				if err := charge(min(256, n-i)); err != nil {
					return nil, err
				}
			}
			ip, in := (i-1+n)%n, (i+1)%n
			ia, ib, ic := idx[ip].index, idx[i].index, idx[in].index
			cr := idx[i].turn
			if cr < 0 {
				continue
			}
			if cr == 0 {
				// A zero-area corner is removed only when it is a bridge stub, and
				// never emits a triangle — so the reflex-blocking scan, whose
				// result is discarded for such a corner, is skipped entirely.
				if !isBridgeStub(ia, ib, ic) {
					continue
				}
			} else {
				var blocked bool
				var err error
				if grid == nil {
					blocked, err = earBlocked(ctx, charge, idx, ip, i, in, passCopies)
				} else {
					blocked, err = grid.blocked(ctx, charge, idx, ip, i, in, passCopies)
				}
				if err != nil {
					return nil, err
				}
				if blocked {
					continue
				}
				tris = append(tris, [3]int{ia, ib, ic})
			}
			if err := charge(n - i); err != nil { // the corners behind it move up
				return nil, err
			}
			// Only the two neighbors change their turn when this corner leaves.
			idx[ip].turn = Cross2(idx[(ip-1+n)%n].point, idx[ip].point, idx[in].point)
			idx[in].turn = Cross2(idx[ip].point, idx[in].point, idx[(in+1)%n].point)
			if grid != nil {
				grid.clip(idx, ip, i, in)
			}
			idx = append(idx[:i], idx[i+1:]...)
			clipped = true
			break
		}
		if !clipped && !passCopies {
			passCopies = true
			continue
		}
		if !clipped {
			// The operand is valid; its CHORDING is too coarse to prove the
			// region's topology. tessellation.RequireLoopClearance proves distinct loops
			// apart, but a single loop's own chords can still cross over a
			// narrow concave feature, and that lands here. So this is an
			// expected undecided outcome, not an evaluator failure
			// (agent-docs/interference-design.md §7.1): read-only interference takes
			// it as an undecided pair, while public Tessellate still sees
			// ErrDegenerate through Unwrap.
			return nil, tessellation.NewExpectedError(fmt.Errorf(`%w: the chorded cap boundary self-intersects; tessellate at a finer tolerance`, decaderr.ErrDegenerate))
		}
	}
	return tris, nil
}

// earBlocked reports whether the candidate ear at position i is cut off from
// the region by another boundary vertex. Only a reflex vertex can block an
// ear of a simple polygon, and that rule also handles the duplicate vertices
// a hole bridge introduces. A collinear vertex — a zero turn between two
// boundary edges on one line, which a T-shaped face has at its stem's root
// — blocks an ear too when it lies on the ear's edge: clipping that ear would
// span the boundary edge beside it, and the fan would then miss that edge. A
// collinear vertex coincident with one of the ear's own corners is a hole
// bridge's duplicate and blocks nothing.
func earBlocked(ctx context.Context, charge func(int) error, idx []earVertex, ip, i, in int, passCopies bool) (bool, error) {
	a, b, c := idx[ip].point, idx[i].point, idx[in].point
	ab, bc, ca := newEarSide(a, b), newEarSide(b, c), newEarSide(c, a)
	lowU, highU := min(a.U, b.U, c.U), max(a.U, b.U, c.U)
	lowV, highV := min(a.V, b.V, c.V), max(a.V, b.V, c.V)
	for j, vertex := range idx {
		if j%256 == 0 {
			if err := ctx.Err(); err != nil {
				return false, err
			}
			if err := charge(min(256, len(idx)-j)); err != nil {
				return false, err
			}
		}
		if j == ip || j == i || j == in {
			continue
		}
		p, turn := vertex.point, vertex.turn
		if turn > 0 || (turn == 0 && (p == a || p == b || p == c)) {
			continue
		}
		if passCopies && (vertex.index == idx[ip].index || vertex.index == idx[i].index || vertex.index == idx[in].index) {
			continue
		}
		// No corner outside the ear's box lies in the ear. Most corners of a face with many holes end here.
		if p.U < lowU || p.U > highU || p.V < lowV || p.V > highV {
			continue
		}
		first, second := ab.cross(p), bc.cross(p)
		// A strict first sign only needs a search for the opposite sign.
		// Zero and unordered first determinants keep the full predicate.
		switch {
		case first < 0:
			if !(second > 0) && !(ca.cross(p) > 0) {
				return true, nil
			}
		case first > 0:
			if !(second < 0) && !(ca.cross(p) < 0) {
				return true, nil
			}
		default:
			if pointInTri(p, a, b, c) {
				return true, nil
			}
		}
	}
	return false, nil
}

// wedgeContains reports whether the direction from p to m lies strictly inside
// the interior wedge the counter-clockwise corner (q, p, r) spans. q is the
// corner's predecessor and r its successor, so the wedge runs counter-clockwise
// from the direction of r round to the direction of q; a corner turning left
// spans less than half a turn and a corner turning right spans more, which is
// why the two branches differ.
func wedgeContains(q, p, r, m Point2) bool {
	ax, ay := q.U-p.U, q.V-p.V
	bx, by := r.U-p.U, r.V-p.V
	dx, dy := m.U-p.U, m.V-p.V
	crossBA := bx*ay - by*ax
	crossBD := bx*dy - by*dx
	crossDA := dx*ay - dy*ax
	if crossBA > 0 {
		return crossBD > 0 && crossDA > 0
	}
	return crossBD > 0 || crossDA > 0
}

// bridgeOccurrence picks WHICH occurrence of the chosen bridge vertex the hole
// splices into. A vertex two earlier bridges already landed on appears several
// times in merged, each occurrence owning its own share of the interior
// directions at that point; those shares are disjoint and cover the interior
// between them, so the occurrence whose wedge holds the direction to m is the
// only one that keeps the merged polygon from crossing itself there. Splicing
// at any other occurrence leaves two bridge channels interleaved at the shared
// point — a boundary EarClip then, correctly, cannot reduce.
//
// A vertex that appears once is left exactly as the caller chose it: there is no
// second occurrence to prefer, so this makes no judgement about it and cannot
// refuse a bridge the construction already proved visible.
func bridgeOccurrence(pts []Point2, merged []int, bridge int, m Point2) (int, bool) {
	n := len(merged)
	v := merged[bridge]
	occurrences := 0
	for k := range n {
		if merged[k] == v {
			occurrences++
		}
	}
	if occurrences < 2 {
		return bridge, true
	}
	for k := range n {
		if merged[k] != v {
			continue
		}
		q, p, r := pts[merged[(k-1+n)%n]], pts[merged[k]], pts[merged[(k+1)%n]]
		if wedgeContains(q, p, r, m) {
			return k, true
		}
	}
	return 0, false
}
