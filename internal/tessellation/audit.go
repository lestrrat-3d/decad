// Package tessellation contains mesh audits and exact restatements over
// neutral triangle data. The root package owns Mesh, the cache, verification
// levels and the mapping from face numbers back to live faces.
package tessellation

import (
	"context"
	"fmt"
	"math"
	"math/rand/v2"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/orderedwork"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// This file is agent-docs/tessellation-design.md §1.2's manifold-with-boundary
// audit for a sheet mesh, and the closed-mesh audit a solid mesh takes in its
// place. The sheet audit leans on agent-docs/surface-design.md §2.3's own
// consistent-orientation claim for a sheet shell rather than re-proving it.
// Every check here is purely COMBINATORIAL, over the mesh's own directed-edge
// structure and the body's own recorded free-edge topology, supplied by the
// caller as face numbers — no coordinate is compared against another, so
// nothing here can admit a claim it did not already hold by construction
// (CLAUDE.md's reject-only rule). OrientationSign is the one coordinate
// reader, and it computes an exact sign over dyadics.

// pollInterval is how many counted steps may pass between context polls.
const pollInterval = 256

// AuditBudget shares one bounded cancellation counter across a counted loop. It
// holds closures rather than a stored context, so no geometry state holds a
// context.
type AuditBudget struct {
	stepFn func() error
	errFn  func() error
}

func NewAuditBudget(ctx context.Context) *AuditBudget {
	work := 0
	return &AuditBudget{
		stepFn: func() error {
			work++
			if work%pollInterval == 0 {
				return ctx.Err()
			}
			return nil
		},
		errFn: ctx.Err,
	}
}

// Step counts one candidate operation and returns ctx.Err() on the polling
// interval.
func (b *AuditBudget) Step() error { return b.stepFn() }

// Err polls the context unconditionally, the phase-boundary check.
func (b *AuditBudget) Err() error { return b.errFn() }

// SharedVertexIndices returns the vertex indices two triangles hold in common
// and their count. A shared vertex is a shared table index, so this needs no
// coordinate comparison or allocation.
func SharedVertexIndices(a, b [3]int) ([3]int, int) {
	var shared [3]int
	count := 0
	for _, va := range a {
		for _, vb := range b {
			if va == vb {
				shared[count] = va
				count++
				break
			}
		}
	}
	return shared, count
}

// TriangleApexIndex returns the vertex outside the named edge.
func TriangleApexIndex(tri [3]int, edgeA, edgeB int) int {
	for _, vertex := range tri {
		if vertex != edgeA && vertex != edgeB {
			return vertex
		}
	}
	return -1
}

// RequireClosedMesh proves the mesh is a closed 2-manifold — every directed
// edge is matched by its reverse — refusing a mesh the cap triangulator could
// not close.
func RequireClosedMesh(triangles [][3]int) error {
	for _, tri := range triangles {
		for _, v := range tri {
			if uint64(v) >= closedEdgeVertexLimit {
				return requireClosedMeshWide(triangles)
			}
		}
	}

	// Each unordered edge stores two saturated two-bit directed counts, in a flat table with linear probing. A slot
	// packs the edge's two vertices above its counts, so a used slot is never zero. The slots outnumber the edges of
	// any input, at most 3 a triangle, and the hash is seeded so that vertex numbers cannot be chosen to collide.
	bits := uint(2)
	for 1<<bits < 4*len(triangles) {
		bits++
	}
	edges := make([]uint64, 1<<bits)
	mask := uint64(len(edges) - 1)
	seed := rand.Uint64() | 1
	for _, tri := range triangles {
		for k := range 3 {
			a, b := tri[k], tri[(k+1)%3]
			shift := uint(0)
			if a > b {
				a, b = b, a
				shift = 2
			}
			edge := uint64(a)<<34 | uint64(b)<<4
			h := edge * seed
			i := ((h ^ h>>32) * 0x9E3779B97F4A7C15) >> (64 - bits)
			for edges[i] != 0 && edges[i]&^0xf != edge {
				i = (i + 1) & mask
			}
			count := edges[i] & 0xf
			if count>>shift&3 < 2 {
				count += 1 << shift
			}
			edges[i] = edge | count
		}
	}
	for _, slot := range edges {
		if slot == 0 {
			continue
		}
		valid := slot&0xf == 5
		if slot>>34 == slot>>4&(closedEdgeVertexLimit-1) {
			// A self-edge is its own reverse in the original directed check.
			valid = slot&0xf == 1
		}
		if !valid {
			return degenerate(`the chorded boundary could not be triangulated into a watertight mesh`)
		}
	}
	return nil
}

// closedEdgeVertexLimit is the first vertex number that does not fit a packed edge of RequireClosedMesh.
const closedEdgeVertexLimit = 1 << 30

func requireClosedMeshWide(triangles [][3]int) error {
	directed := make(map[[2]int]int, 3*len(triangles))
	for _, tri := range triangles {
		for k := range 3 {
			directed[[2]int{tri[k], tri[(k+1)%3]}]++
		}
	}
	for e := range directed {
		if directed[e] != 1 || directed[[2]int{e[1], e[0]}] != 1 {
			return degenerate(`the chorded boundary could not be triangulated into a watertight mesh`)
		}
	}
	return nil
}

// SheetBoundary is the free-boundary attribution audit's complete input.
type SheetBoundary struct {
	Triangles [][3]int
	// SourceFaces names, per triangle, the face it belongs to, as the number
	// the caller assigned that face. Two triangles of one face share a number.
	SourceFaces []int
	// FreeChainCounts is the body's own recorded free boundary: per face
	// number, how many connected chains its free edges form. A face with no
	// free edge is absent.
	FreeChainCounts map[int]int
}

// RequireSheetBoundary runs agent-docs/tessellation-design.md §1.2's audit in place
// of the closed-mesh audit a solid mesh takes:
//
//   - no directed edge occurs more than once;
//   - an edge whose reverse is present occurs exactly once (an interior
//     edge shared by two facets, wound in opposite directions);
//   - every free directed edge of the mesh — grouped by the face
//     SourceFaces attributes it to — matches the body's own recorded free
//     edges: the same set of faces, and, for each of them, the same count of
//     boundary chains.
//
// Orientation across every interior edge is proven by CONSTRUCTION
// (agent-docs/surface-design.md §2.3): the mesh is built from the walls with the
// payload's own winding, so a facet and its neighbor already traverse their
// shared edge in opposite senses, and the tests assert this directly rather
// than this audit re-deriving it from a per-triangle sign test against a
// bounded face normal — a geometric admission gate CLAUDE.md's reject-only
// rule forbids, where construction already proves the answer.
func RequireSheetBoundary(ctx context.Context, in SheetBoundary) error {
	if err := ctx.Err(); err != nil {
		return err
	}
	meshFree, err := freeEdgesByFace(in.Triangles, in.SourceFaces)
	if err != nil {
		return err
	}
	if err := ctx.Err(); err != nil {
		return err
	}
	return requireMatchingFreeAttribution(meshFree, in.FreeChainCounts)
}

// freeEdgesByFace walks every triangle's three directed edges, refusing a
// directed edge that occurs more than once, then groups every remaining FREE
// directed edge — one whose reverse is absent — by the face number the
// triangle it belongs to carries. An edge whose reverse IS present therefore
// occurs exactly once in each direction, because the count of every directed
// edge this function admits is already at most one.
func freeEdgesByFace(triangles [][3]int, source []int) (map[int][][2]int, error) {
	directed := make(map[[2]int]int, 3*len(triangles))
	for _, tri := range triangles {
		for k := range 3 {
			directed[[2]int{tri[k], tri[(k+1)%3]}]++
		}
	}
	for e, n := range directed {
		if n > 1 {
			return nil, degenerate(`the sheet mesh's directed edge %v occurs %d times, so it is not a manifold-with-boundary skin`, e, n)
		}
	}
	out := map[int][][2]int{}
	for i, tri := range triangles {
		face := source[i]
		for k := range 3 {
			e := [2]int{tri[k], tri[(k+1)%3]}
			rev := [2]int{e[1], e[0]}
			if directed[rev] != 0 {
				continue // an interior edge, shared with the facet across it
			}
			out[face] = append(out[face], e)
		}
	}
	return out, nil
}

// requireMatchingFreeAttribution is the combinatorial admission decision
// itself: the mesh's free-edge face set and the body's own must agree
// exactly, and every face they share must carry the same number of boundary
// chains on both sides — countChains' connected-component reading of the
// mesh's own free vertex graph against the caller's own connected-component
// reading of the body's recorded free edges.
func requireMatchingFreeAttribution(mesh map[int][][2]int, body map[int]int) error {
	if len(mesh) != len(body) {
		return degenerate(`the sheet mesh's free boundary names %d face(s) but the body's own recorded free edges name %d`, len(mesh), len(body))
	}
	for face, edges := range mesh {
		want, ok := body[face]
		if !ok {
			return degenerate(`the sheet mesh's free boundary names a face the body carries no recorded free edge for`)
		}
		got := countChains(edges)
		if got != want {
			return degenerate(`one face carries %d free boundary chain(s) in the mesh but %d recorded free edge(s) on the body`, got, want)
		}
	}
	return nil
}

// countChains counts the connected components of the undirected graph one
// face's free directed edges form over the mesh's vertex indices — the
// number of boundary CHAINS (open polylines, or closed cycles for a whole
// coalesced loop built as one face) that face's free boundary decomposes
// into.
func countChains(edges [][2]int) int {
	parent := map[int]int{}
	for _, e := range edges {
		ra, rb := chainRoot(parent, e[0]), chainRoot(parent, e[1])
		if ra != rb {
			parent[ra] = rb
		}
	}
	roots := map[int]struct{}{}
	for v := range parent {
		roots[chainRoot(parent, v)] = struct{}{}
	}
	return len(roots)
}

// chainRoot is countChains's own path-compressing find, a top-level function
// rather than a closure over parent: a self-referential closure cannot be
// declared and assigned in one statement (staticcheck S1021 does not account
// for the recursion). It lazily seeds an unseen vertex as its own root.
func chainRoot(parent map[int]int, v int) int {
	if _, ok := parent[v]; !ok {
		parent[v] = v
	}
	for parent[v] != v {
		parent[v] = parent[parent[v]]
		v = parent[v]
	}
	return v
}

// RequireSheetVertexLinks is agent-docs/tessellation-design.md §1.2's own vertex-
// link safety net for a sheet mesh. The root's closed-mesh vertex-link audit
// demands one connected CYCLE at every degree-two vertex, which is right for
// a closed mesh but wrong for a boundary vertex: a free edge's two endpoints
// each have a link that is an open PATH terminated by the two free edges
// meeting there, not a cycle, so a cycle-only rule would refuse every sound
// open sheet. This audit keeps that rule unweakened and instead admits either
// shape: at every stored vertex, the combinatorial link — the edge each
// incident triangle contributes between its other two corners — must be ONE
// connected component that is either a cycle, every link vertex at degree
// two, or a path, exactly two link vertices at degree one and the rest at
// degree two. More than one component, a fork (a link vertex at degree three
// or more), or any other shape is a pinched or forked vertex and is refused
// as Unsupported, the same sentinel the closed-mesh audit uses. Like it, this
// audit visits vertices in index order and returns on the first failure, so
// two runs over the same mesh report the same one.
//
// vertexCount is the length of the mesh's vertex table; only indices are read.
func RequireSheetVertexLinks(ctx context.Context, vertexCount int, triangles [][3]int) error {
	budget := NewAuditBudget(ctx)
	links := make(map[int]map[int][]int, vertexCount)
	add := func(center, from, to int) {
		l, ok := links[center]
		if !ok {
			l = map[int][]int{}
			links[center] = l
		}
		l[from] = append(l[from], to)
		l[to] = append(l[to], from)
	}
	for _, tri := range triangles {
		if err := budget.Step(); err != nil {
			return err
		}
		add(tri[0], tri[1], tri[2])
		add(tri[1], tri[2], tri[0])
		add(tri[2], tri[0], tri[1])
	}
	// Vertex index order, never map order: a refusal names the FIRST vertex
	// that fails, so two runs over the same mesh report the same one.
	for center := range vertexCount {
		link, ok := links[center]
		if !ok {
			continue
		}
		if err := budget.Step(); err != nil {
			return err
		}
		if err := requireCycleOrPathLink(center, link); err != nil {
			return err
		}
	}
	return budget.Err()
}

// requireCycleOrPathLink checks one vertex's own link graph — center's own
// degree-tagged neighbour lists, keyed by link vertex — against
// RequireSheetVertexLinks' cycle-or-path rule.
func requireCycleOrPathLink(center int, link map[int][]int) error {
	ends, cycleStart, pathStart := 0, -1, -1
	for v, nbrs := range link {
		switch len(nbrs) {
		case 1:
			ends++
			if pathStart < 0 || v < pathStart {
				pathStart = v
			}
		case 2:
			// an interior link vertex either shape admits
		default:
			return unsupported(`the mesh vertex at index %d has a forked link: its neighbour %d meets %d link edges rather than one or two`, center, v, len(nbrs))
		}
		if cycleStart < 0 || v < cycleStart {
			cycleStart = v
		}
	}
	if cycleStart < 0 {
		return nil
	}
	if ends != 0 && ends != 2 {
		return unsupported(`the mesh vertex at index %d has a link with %d degree-one end(s) rather than zero (a cycle) or two (a path)`, center, ends)
	}
	// A cycle (ends == 0) can start anywhere, so it starts at its
	// lowest-indexed vertex; a path (ends == 2) MUST start at one of its two
	// degree-one ends — starting mid-path would only walk one branch and
	// miss the other — so it starts at the lower-indexed end.
	start := cycleStart
	if ends == 2 {
		start = pathStart
	}
	seen := map[int]struct{}{start: {}}
	prev, cur := -1, start
	for {
		next := -1
		for _, n := range link[cur] {
			if n != prev {
				next = n
				break
			}
		}
		if next < 0 {
			break // a path's far end: its only neighbour was where we came from
		}
		if next == start {
			break // a cycle closing back on its own start
		}
		if _, done := seen[next]; done {
			return unsupported(`the mesh vertex at index %d has a pinched link`, center)
		}
		seen[next] = struct{}{}
		prev, cur = cur, next
	}
	if len(seen) != len(link) {
		return unsupported(`the mesh vertex at index %d has a link of more than one connected component`, center)
	}
	return nil
}

// OrientationSign is the sign of the signed tetrahedron sum
// agent-docs/loft-design.md §8 defines, over the complete triangle set anchored at
// anchor — the same identity §5's whole-shell orientation rule reads, computed
// once directly over exact dyadics rather than through the full
// loftMassAccumulator (which also folds in the area/bounds bookkeeping this
// sign check does not need). It reads nothing loft-specific, so
// agent-docs/tessellation-design.md §4's signed-volume audit runs on it too, for
// every payload class that assembles its own triangle set.
func OrientationSign(vertices []r3.Vec, triangles [][3]int, anchor r3.Vec) int {
	sign, _ := SixfoldVolume(vertices, triangles, anchor)
	return sign
}

// OrientationSignContext is OrientationSign that stops with the error of ctx, which it reads between blocks of
// orientationBlock facets.
func OrientationSignContext(ctx context.Context, vertices []r3.Vec, triangles [][3]int, anchor r3.Vec) (int, error) {
	sum, off, ok := roundedSumStopping(vertices, triangles, anchor, ctx.Err)
	if err := ctx.Err(); err != nil {
		return 0, err
	}
	if ok && math.Abs(sum) > off {
		if sum < 0 {
			return -1, nil
		}
		return 1, nil
	}
	exact, err := orientationSumStopping(vertices, triangles, anchor,
		orderedwork.EachWorkers(len(triangles), orientationParallelMin), ctx.Err)
	if err != nil {
		return 0, err
	}
	return exact.Sign(), nil
}

// ClosedOrientationSignFilteredReplay is OrientationSignContext on a replay's meter, for a mesh whose closure was
// already proved. The caller charges the facets the rounded sum reads; that sum allocates nothing. Where it leaves the
// sign in doubt, ClosedOrientationSignReplay sums exactly and reserves each step on b.
func ClosedOrientationSignFilteredReplay(ctx context.Context, vertices []r3.Vec, triangles [][3]int, anchor r3.Vec,
	b *proofbound.ReplayBudget) (int, error) {
	sum, off, ok := roundedSumStopping(vertices, triangles, anchor, ctx.Err)
	if err := ctx.Err(); err != nil {
		return 0, err
	}
	if ok && math.Abs(sum) > off {
		if sum < 0 {
			return -1, nil
		}
		return 1, nil
	}
	return ClosedOrientationSignReplay(ctx, vertices, triangles, b)
}

// SixfoldVolume is the sign of the sum OrientationSign reads, six times the signed
// volume a closed mesh encloses, and a lower bound on the size of that sum. The
// rounded sum answers where its error bound leaves the sign no doubt, and the exact
// sum answers otherwise.
func SixfoldVolume(vertices []r3.Vec, triangles [][3]int, anchor r3.Vec) (sign int, size float64) {
	if sum, off, ok := roundedOrientationSum(vertices, triangles, anchor); ok && math.Abs(sum) > off {
		// off is far above the smallest normal float, so one step down covers the subtraction.
		size = math.Nextafter(math.Abs(sum)-off, 0)
		if sum < 0 {
			return -1, size
		}
		return 1, size
	}
	exact := orientationSum(vertices, triangles, anchor, orderedwork.EachWorkers(len(triangles), orientationParallelMin))
	if f, ok := exact.Float64(); ok {
		size = math.Abs(f)
	} else {
		size = math.Nextafter(math.Abs(f), 0)
	}
	return exact.Sign(), size
}

// roundedOrientationSum is orientationSum in floats, and a bound on its distance
// from the exact sum. ok is false where a coordinate passes 2^300 from the anchor or
// is not finite.
//
// Let e = 2^-53, and n the triangle count. Each of the six triple products of a
// triangle passes at most eight roundings (three differences, two products and
// three sums) and at most n more while the triangles are summed. So the sum is off
// by at most ((1+e)^(n+8) - 1) times the sum of the absolute products. weight is
// that sum in floats, all of its terms positive, so it is low by at most the same
// factor. For n of at most 2^30, twice (n+8)e covers both, and the later rounding of the
// bound. A product that underflows loses at most 2^-1075, times a coordinate of at
// most 2^300, so all of them together stay under the added 2^-700.
func roundedOrientationSum(vertices []r3.Vec, triangles [][3]int, anchor r3.Vec) (sum, off float64, ok bool) {
	return roundedSumStopping(vertices, triangles, anchor, nil)
}

// roundedSumStopping is roundedOrientationSum, with ok false too once stop, where it is not nil, returns an error.
func roundedSumStopping(vertices []r3.Vec, triangles [][3]int, anchor r3.Vec, stop func() error) (sum, off float64, ok bool) {
	if len(triangles) > 1<<30 {
		return 0, 0, false
	}
	weight, reach := 0.0, 0.0
	for i, t := range triangles {
		if stop != nil && i%orientationBlock == 0 && stop() != nil {
			return 0, 0, false
		}
		a, b, c := vertices[t[0]].Sub(anchor), vertices[t[1]].Sub(anchor), vertices[t[2]].Sub(anchor)
		ax, ay, az := math.Abs(a.X), math.Abs(a.Y), math.Abs(a.Z)
		yz, zy := float64(b.Y*c.Z), float64(b.Z*c.Y)
		zx, xz := float64(b.Z*c.X), float64(b.X*c.Z)
		xy, yx := float64(b.X*c.Y), float64(b.Y*c.X)
		sum += float64(a.X*(yz-zy)) + float64(a.Y*(zx-xz)) + float64(a.Z*(xy-yx))
		weight += float64(ax*(math.Abs(yz)+math.Abs(zy))) + float64(ay*(math.Abs(zx)+math.Abs(xz))) + float64(az*(math.Abs(xy)+math.Abs(yx)))
		reach = max(reach, ax, ay, az, math.Abs(b.X), math.Abs(b.Y), math.Abs(b.Z), math.Abs(c.X), math.Abs(c.Y), math.Abs(c.Z))
	}
	// Written so that a NaN is refused too.
	if !(reach <= 0x1p300) {
		return 0, 0, false
	}
	return sum, float64(2*float64(len(triangles)+8)*proofbound.UnitRoundoff*weight) + 0x1p-700, true
}

const (
	// orientationParallelMin is the triangle count from which OrientationSign
	// sums its blocks on several goroutines.
	orientationParallelMin = 2048
	// orientationBlock is the triangle count of one exact partial sum.
	orientationBlock = 512
)

// orientationSum is the exact signed tetrahedron sum behind OrientationSign.
// Each block of orientationBlock triangles is summed exactly into its own
// accumulator, and the block sums are added in block order. An exact sum does
// not depend on how its terms are grouped, so the result is the same for every
// workers value. Workers run no context or budget call. A non-finite vertex
// makes the sum run on the calling goroutine alone, so the panic of a lift of
// that vertex happens where the first triangle reading it is reached.
func orientationSum(vertices []r3.Vec, triangles [][3]int, anchor r3.Vec, workers int) proof.Dyadic {
	// With no stop the sum never fails.
	sum, _ := orientationSumStopping(vertices, triangles, anchor, workers, nil)
	return sum
}

// orientationSumStopping is orientationSum that gives up with the error of stop, where it is not nil. Each block asks it
// before it reads its facets.
func orientationSumStopping(vertices []r3.Vec, triangles [][3]int, anchor r3.Vec, workers int, stop func() error) (proof.Dyadic, error) {
	xa := proof.DyVec(anchor)
	if !proofbound.AllFinite(vertices) {
		workers = 1
	}
	if stop != nil {
		if err := stop(); err != nil {
			return proof.Dyadic{}, err
		}
	}
	blocks := (len(triangles) + orientationBlock - 1) / orientationBlock
	parts := make([]proof.DyAcc, blocks)
	_, err := orderedwork.Each(blocks, workers, 1, stop, func(k int) error {
		if stop != nil {
			if err := stop(); err != nil {
				return err
			}
		}
		lo := k * orientationBlock
		hi := min(lo+orientationBlock, len(triangles))
		// A zero anchor lets the native determinant read the held coordinates.
		// Other anchors need exact dyadic differences before multiplication.
		if anchor == (r3.Vec{}) {
			for _, t := range triangles[lo:hi] {
				parts[k].Add(proof.FloatDeterminant(vertices[t[0]], vertices[t[1]], vertices[t[2]]))
			}
			return nil
		}
		for _, t := range triangles[lo:hi] {
			a := proof.DvSub(proof.DyVec(vertices[t[0]]), xa)
			b := proof.DvSub(proof.DyVec(vertices[t[1]]), xa)
			c := proof.DvSub(proof.DyVec(vertices[t[2]]), xa)
			parts[k].Add(proof.DvDot(a, proof.DvCross(b, c)))
		}
		return nil
	})
	var sum proof.DyAcc
	if err != nil {
		return sum.Dyadic(), err
	}
	for k := range parts {
		sum.Add(parts[k].Dyadic())
		// A stop that arrives while the last block or this reduction runs still gives no sum.
		if stop != nil {
			if err := stop(); err != nil {
				return proof.Dyadic{}, err
			}
		}
	}
	return sum.Dyadic(), nil
}

// RequireVertexLinks is agent-docs/tessellation-design.md §9's construction safety
// net: the combinatorial link of every stored vertex — the edge each incident
// triangle contributes between its other two corners — must be ONE connected
// cycle with every vertex of degree two. A pinched pole passes the
// directed-edge audit and fails here, which is the whole reason the link audit
// exists beside it.
func RequireVertexLinks(ctx context.Context, vertexCount int, triangles [][3]int) error {
	budget := proofbound.NewWorkBudget(ctx)
	// Store incident triangle corners in one linked index, then reuse one
	// neighbour table for each vertex. A valid link needs only two neighbours
	// per entry; retain higher degrees as counts for the original diagnostics.
	heads := make([]int, vertexCount)
	for i := range heads {
		heads[i] = -1
	}
	const indexedVertexLimit = 1 << 16
	useIndexed := vertexCount <= indexedVertexLimit
	next := make([][3]int, len(triangles))
	for i, tri := range triangles {
		if err := budget.Step(); err != nil {
			return err
		}
		for k, center := range tri {
			if center < 0 || center >= vertexCount {
				useIndexed = false
				continue
			}
			next[i][k], heads[center] = heads[center], 3*i+k
		}
	}
	type neighbours struct {
		vertices [2]int
		count    int
	}
	type indexedNeighbour struct {
		neighbours
		seen bool
	}
	var indexed []indexedNeighbour
	var touched []int
	if useIndexed {
		indexed = make([]indexedNeighbour, vertexCount)
	}
	addIndexed := func(from, to int) {
		n := &indexed[from]
		if n.count == 0 {
			touched = append(touched, from)
		}
		if n.count < len(n.vertices) {
			n.vertices[n.count] = to
		}
		n.count++
	}
	indexedCycle := func() bool {
		start := vertexCount
		for _, vertex := range touched {
			if indexed[vertex].count != 2 {
				return false
			}
			start = min(start, vertex)
		}
		prev, cur, visited := -1, start, 1
		indexed[start].seen = true
		for {
			nbrs := indexed[cur].vertices
			next := nbrs[0]
			if next == prev {
				next = nbrs[1]
			}
			if next == start {
				return visited == len(touched)
			}
			if indexed[next].seen {
				return false
			}
			indexed[next].seen = true
			visited++
			prev, cur = cur, next
		}
	}
	const maxRetainedLinkVertices = 256
	link := make(map[int]neighbours)
	seen := make(map[int]struct{})
	add := func(from, to int) {
		n := link[from]
		if n.count < len(n.vertices) {
			n.vertices[n.count] = to
		}
		n.count++
		link[from] = n
	}
	// Vertex index order, never map order: a refusal names the FIRST vertex
	// that fails, so two runs over the same mesh report the same one.
	linkWork := 0
	for center := range vertexCount {
		if heads[center] < 0 {
			continue
		}
		if err := budget.Step(); err != nil {
			return err
		}
		// Clearing a large map scans its capacity. Drop an unusually large
		// link rather than clearing that capacity for every later small link.
		if len(link) > maxRetainedLinkVertices {
			link = make(map[int]neighbours)
		} else {
			clear(link)
		}
		for corner := heads[center]; corner >= 0; {
			linkWork++
			if linkWork%pollInterval == 0 {
				if err := ctx.Err(); err != nil {
					return err
				}
			}
			i, k := corner/3, corner%3
			tri := triangles[i]
			a, b := tri[(k+1)%3], tri[(k+2)%3]
			if useIndexed {
				addIndexed(a, b)
				addIndexed(b, a)
			} else {
				add(a, b)
				add(b, a)
			}
			corner = next[i][k]
		}
		if useIndexed {
			if indexedCycle() {
				for _, vertex := range touched {
					indexed[vertex] = indexedNeighbour{}
				}
				touched = touched[:0]
				continue
			}
			// Reconstruct the old diagnostic without repeating its polling.
			for corner := heads[center]; corner >= 0; {
				i, k := corner/3, corner%3
				tri := triangles[i]
				a, b := tri[(k+1)%3], tri[(k+2)%3]
				add(a, b)
				add(b, a)
				corner = next[i][k]
			}
		}
		start := -1
		for v, nbrs := range link {
			if nbrs.count != 2 {
				return fmt.Errorf(`%w: the mesh vertex at index %d has a pinched link: its neighbour %d meets %d link edges rather than two`, decaderr.ErrUnsupported, center, v, nbrs.count)
			}
			if start < 0 || v < start {
				start = v
			}
		}
		if start < 0 {
			continue
		}
		if len(seen) > maxRetainedLinkVertices {
			seen = make(map[int]struct{})
		} else {
			clear(seen)
		}
		seen[start] = struct{}{}
		prev, cur := -1, start
		for {
			nbrs := link[cur].vertices
			next := nbrs[0]
			if next == prev {
				next = nbrs[1]
			}
			if next == start {
				break
			}
			if _, done := seen[next]; done {
				return fmt.Errorf(`%w: the mesh vertex at index %d has a pinched link`, decaderr.ErrUnsupported, center)
			}
			seen[next] = struct{}{}
			prev, cur = cur, next
		}
		if len(seen) != len(link) {
			return fmt.Errorf(`%w: the mesh vertex at index %d has a link of %d cycles rather than one`, decaderr.ErrUnsupported, center, 1+len(link)-len(seen))
		}
	}
	return budget.Err()
}
