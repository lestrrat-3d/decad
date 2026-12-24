package meshbool

import (
	"cmp"
	"context"
	"errors"
	"math"
	"slices"
	"sync"
	"sync/atomic"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/orderedwork"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
)

const (
	maxAlongEdges = 4096
	// maxAlongWork bounds the work newAlongRead does to follow the creases of one operation, and maxCreaseWork the work
	// creaseBound does for one edge. Past either there is no bound, as where no window gives one. Neither draws on the
	// budget of the pass that built the operands: a build is not refused over a bound that nobody may read. Each edge
	// counts alone, so the answer does not depend on how many workers share the edges or on which edges are asked for.
	maxAlongWork  = 1 << 28
	maxCreaseWork = 1 << 28
)

var errAlongWork = errors.New("surface bound work limit")

// workLimit is a charge that refuses past limit, and answers ctx.
func workLimit(ctx context.Context, limit int) func(int) error {
	return func(n int) error {
		if limit -= n; limit < 0 {
			return errAlongWork
		}
		return ctx.Err()
	}
}

// ownTwins gives m an edge table of its own where the operand's is metered by the budget of the pass that built it: that
// budget may be spent by the time the surface is read.
func (m *cornerMesh) ownTwins() {
	if m.bm.Owner != nil {
		return
	}
	m.twins = make(map[[2]int]int, 3*len(m.bm.Tris))
	for t, tri := range m.bm.Tris {
		for k := range 3 {
			m.twins[[2]int{tri[k], tri[(k+1)%3]}] = t
		}
	}
}

// AlongPoint is a corner on a crease that runs along the other operand, with its segments' own bound.
type AlongPoint struct {
	At  r3.Vec
	Rim float64
	// Rests says that the bound is proven (restsOn).
	Rests bool
}

// AlongRead is what bounds the surface near such corners needs: the two held operands as the operation met them. Its
// answer depends on nothing else, so it is the same whenever Patches is called.
type AlongRead struct {
	a, b   *BoolMesh // compact copies (compact)
	op     OperationKind
	Points []AlongPoint
	// edges are the crease edges the answer covers, found while the operands were whole.
	edges  []creaseAsk
	bounds []SurfacePatch // of the edges read so far
	known  []bool
	open   bool // an edge could not be followed, so there is no answer
}

// newAlongRead finds the edges that hang together with points and keeps what reading the bounds near them needs.
func newAlongRead(ctx context.Context, a, b *BoolMesh, op OperationKind, points []AlongPoint) (*AlongRead, error) {
	charge := workLimit(ctx, maxAlongWork)
	pair := [2]*cornerMesh{{ctx: ctx, bm: a, charge: charge, op: op}, {ctx: ctx, bm: b, charge: charge, op: op}}
	pair[0].ownTwins()
	pair[1].ownTwins()
	r := &AlongRead{a: a.compact(), b: b.compact(), op: op, Points: points}
	seen := map[[3]int]struct{}{}
	for _, p := range points {
		found, ok := alongCreases(pair, p, seen)
		err := cmp.Or(ctx.Err(), pair[0].err, pair[1].err)
		refused := errors.Is(err, errAlongWork)
		if err != nil && !refused {
			return nil, err
		}
		if refused || !ok || len(seen) > maxAlongEdges {
			r.open = true
			return r, nil
		}
		if len(found) > 0 {
			r.edges = append(r.edges, found...)
		}
	}
	return r, nil
}

// Edges lists the edges the answer covers, with no bound yet. It reports false where there is no answer.
func (r *AlongRead) Edges() ([]SurfacePatch, bool) {
	var out []SurfacePatch
	for _, e := range r.edges {
		out = append(out, SurfacePatch{A: e.s[0], B: e.s[1], Radius: e.radius})
	}
	return out, !r.open
}

// compact returns what the read of a surface bound needs of bm, without the exact coordinates and the tables that whole
// builds again. The slices are shared, and nothing writes to them after the operation.
func (bm *BoolMesh) compact() *BoolMesh {
	return &BoolMesh{Verts: bm.Verts, Tris: bm.Tris, Src: bm.Src, VertexBound: bm.VertexBound, FacetBound: bm.FacetBound,
		SlabBound: bm.SlabBound, lazy: bm.lazy, TrueFace: bm.TrueFace, TrueSurfaceOf: bm.TrueSurfaceOf, SourcePlaneOf: bm.SourcePlaneOf,
		SourceBound: bm.SourceBound, SourcePlanes: bm.SourcePlanes, DecidedBound: bm.DecidedBound,
		PlanarFull: bm.PlanarFull, Unplaced: bm.Unplaced, Surface: bm.Surface, LoadSurfaces: bm.LoadSurfaces}
}

// whole builds the operand a compact copy stands for. The exact coordinates follow from the held ones, so every call gives
// the same.
func (bm *BoolMesh) whole(ctx context.Context) (*BoolMesh, error) {
	out, err := PrepContext(ctx, bm.Verts, bm.Tris, bm.Src)
	if err != nil {
		return nil, err
	}
	out.SetVertexBounds(bm.VertexBound)
	out.FacetBound, out.SlabBound, out.lazy = bm.FacetBound, bm.SlabBound, bm.lazy
	out.TrueFace, out.TrueSurfaceOf, out.SourcePlaneOf = bm.TrueFace, bm.TrueSurfaceOf, bm.SourcePlaneOf
	out.SourceBound, out.SourcePlanes, out.DecidedBound = bm.SourceBound, bm.SourcePlanes, bm.DecidedBound
	out.PlanarFull, out.Unplaced, out.Surface, out.LoadSurfaces = bm.PlanarFull, bm.Unplaced, bm.Surface, bm.LoadSurfaces
	return out, nil
}

// CornerReach is how far around the point At the reading of a corner looked.
type CornerReach struct {
	At    r3.Vec
	Reach float64
}

// Near reports whether e comes within times the reach of c, past e's radius and margin.
func (c CornerReach) Near(e SurfacePatch, times, margin float64) bool {
	return !(pointSegDist3(c.At, e.A, e.B) > proofbound.AbsSumUpper(e.Radius, margin, times*c.Reach))
}

// Clear reports as apart that no window of a corner comes near edges, none of which lies within margin of both operands. A window
// under a quarter of margin does not. The others are wide, and stay margin and 4 times their reach away. window is the
// largest of the first kind.
func (c CornerSurface) Clear(edges []SurfacePatch, margin float64) (window float64, wide []CornerReach, apart bool) {
	apart = true
	for _, w := range c.reaches {
		if 4*w.Reach < margin {
			window = max(window, w.Reach)
			continue
		}
		wide = append(wide, w)
		apart = apart && !slices.ContainsFunc(edges, func(e SurfacePatch) bool { return w.Near(e, 4, margin) })
	}
	return window, wide, apart
}

// NearEdges tells which of edges bm comes within margin of, past the edge's own radius.
func (bm *BoolMesh) NearEdges(ctx context.Context, edges []SurfacePatch, margin float64) []bool {
	m := &cornerMesh{ctx: ctx, bm: bm, charge: func(int) error { return ctx.Err() }}
	out := make([]bool, len(edges))
	for i, e := range edges {
		out[i] = m.anyNear([2]r3.Vec{e.A, e.B}, proofbound.AbsSumUpper(e.Radius, margin)) || m.err != nil
	}
	return out
}

// SurfacePatch is topo.SurfacePatch.
type SurfacePatch = topo.SurfacePatch

// Patches bounds how far apart the held and the true boundary lie near the edges. It reports false where it finds no bound.
// Each edge is read once: the window is the whole stretch, so the answer does not depend on the corner that led to it. own
// holds the operands' own patches, which raise their bounds near them: the operation may not have read them. want names
// the edges to read, all where it is nil: the bounds of the others stay unset until a later call reads them. Calls must not
// overlap.
func (r *AlongRead) Patches(ctx context.Context, own [2][]SurfacePatch, want []bool) ([]SurfacePatch, bool, error) {
	if r.open {
		return nil, false, ctx.Err()
	}
	if r.known == nil {
		r.known, r.bounds = make([]bool, len(r.edges)), make([]SurfacePatch, len(r.edges))
	}
	var asks []creaseAsk
	var at []int
	for i, e := range r.edges {
		if !r.known[i] && (want == nil || want[i]) {
			asks, at = append(asks, e), append(at, i)
		}
	}
	if len(asks) == 0 {
		return r.bounds, true, ctx.Err()
	}
	free := func(int) error { return ctx.Err() }
	var pair [2]*cornerMesh
	// raised is pair with the patches in the facets' bounds. A long facet carries the bound of a patch at its one end to the
	// other, so an edge whose windows meet no patch is read without them.
	var raised [2]*cornerMesh
	for k, c := range [2]*BoolMesh{r.a, r.b} {
		bm, err := c.whole(ctx)
		if err != nil {
			return nil, false, ctx.Err()
		}
		pair[k] = &cornerMesh{ctx: ctx, bm: bm, charge: free, op: r.op}
		raised[k] = pair[k]
		if len(own[k]) > 0 {
			high := *bm
			high.ApplyPatches(own[k])
			raised[k] = &cornerMesh{ctx: ctx, bm: &high, charge: free, op: r.op}
		}
	}
	patches, ok := creaseBounds(pair, raised, slices.Concat(own[0], own[1]), asks, maxCreaseWork)
	if err := ctx.Err(); err != nil || !ok {
		return nil, false, err
	}
	for i, p := range patches {
		r.bounds[at[i]], r.known[at[i]] = p, true
	}
	return r.bounds, true, nil
}

// alongCreases lists the crease edges that hang together with p and come near the other operand, but for those in seen.
func alongCreases(pair [2]*cornerMesh, p AlongPoint, seen map[[3]int]struct{}) ([]creaseAsk, bool) {
	var found []creaseAsk
	// The same crease comes up from many stretches, and the places on it do not depend on the stretch.
	type edgePlace struct {
		facet     int
		known, ok bool
		place     meetPlace
	}
	places := map[[3]int][]edgePlace{}
	placesOf := func(side int, e creaseEdge) []edgePlace {
		key := [3]int{side, e.facets[0], e.facets[1]}
		list, ok := places[key]
		if !ok {
			for _, z := range pair[1-side].aroundEdge(pair[side], e.verts) {
				if e.touches(pair[1-side].bm, z) {
					list = append(list, edgePlace{facet: z})
				}
			}
			places[key] = list
		}
		return list
	}
	var beside [2][]int // the last stretch that comes near each facet
	for k, m := range pair {
		beside[k] = make([]int, len(m.bm.Tris))
	}
	from := []meetPlace{{radius: p.Rim}}
	for i := 0; i < len(from) && len(seen) <= maxAlongEdges; i++ {
		var facets [2][]int
		for k, m := range pair {
			facets[k] = m.nearPlace(nil, p.At, from[i])
			if m.err != nil || m.openNear(facets[k], p.At, from[i]) {
				return nil, false
			}
			for _, f := range facets[k] {
				beside[k][f] = i + 1
			}
		}
		for side, m := range pair {
			for _, f := range facets[side] {
				for _, e := range m.creaseEdges(f) {
					key := [3]int{side, e.facets[0], e.facets[1]}
					if _, ok := seen[key]; ok {
						continue
					}
					list := placesOf(side, e)
					for j := range list {
						q := &list[j]
						if beside[1-side][q.facet] != i+1 {
							continue
						}
						if !q.known {
							q.known = true
							q.place, q.ok = readPlace(pair, placeKey{side, [3]int{e.facets[0], e.facets[1], q.facet}}, e.verts, p.At)
						}
						l := q.place
						if !q.ok || segSegDistanceExceeds([2]r3.Vec{l.a, l.b}, [2]r3.Vec{from[i].a, from[i].b},
							proofbound.AbsSumUpper(l.radius, from[i].radius)) {
							continue
						}
						seen[key] = struct{}{}
						a, b := m.bm.Verts[e.verts[0]], m.bm.Verts[e.verts[1]]
						l.a, l.b, l.radius = a.Sub(p.At), b.Sub(p.At), l.whole
						from = append(from, l)
						found = append(found, creaseAsk{[2]r3.Vec{a, b}, l.radius, p.Rim})
						break
					}
				}
			}
		}
	}
	return found, true
}

// aroundEdge lists the facets of m whose grown box meets that of the edge verts of other.
func (m *cornerMesh) aroundEdge(other *cornerMesh, verts [2]int) []int {
	m.plant()
	a, b := other.bm.Verts[verts[0]], other.bm.Verts[verts[1]]
	box := [2]r3.Vec{{X: min(a.X, b.X), Y: min(a.Y, b.Y), Z: min(a.Z, b.Z)}, {X: max(a.X, b.X), Y: max(a.Y, b.Y), Z: max(a.Z, b.Z)}}
	by := decidedReading
	found, _ := m.tree.AppendOverlaps(nil, nil, growBox(box, max(by.vert(other.bm, verts[0]), by.vert(other.bm, verts[1]))))
	m.spend(rimCornerWork + len(found))
	return found
}

type creaseAsk struct {
	s      [2]r3.Vec
	radius float64
	guess  float64 // the bound of the corner that led to the edge
}

// creaseBounds is the creaseBound of each edge, or false where one has none. The edges do not depend on one another, so
// workers share them. limit bounds the work each edge may take.
func creaseBounds(pair, raised [2]*cornerMesh, patches []SurfacePatch, found []creaseAsk, limit int) ([]SurfacePatch, bool) {
	workers, reserved := orderedwork.ReserveWorkers(min(8, len(found)))
	if reserved != 0 {
		defer orderedwork.ReleaseWorkers(reserved)
	}
	for _, m := range [4]*cornerMesh{pair[0], pair[1], raised[0], raised[1]} {
		m.plant()
		m.loadSurfaces() // Once, before the workers share what it fills.
		if m.err != nil {
			return nil, false
		}
	}
	if workers > 1 {
		// Workers ask both operands' parity at once.
		var wg sync.WaitGroup
		for _, m := range pair {
			for axis := range 3 {
				wg.Go(func() { m.bm.Parity.fillAxis(axis) })
			}
		}
		wg.Wait()
	}
	var gate sync.Mutex
	var next atomic.Int64
	var failed atomic.Bool
	out := make([]SurfacePatch, len(found))
	run := func() {
		var own [2][2]*cornerMesh
		for i, meshes := range [2][2]*cornerMesh{pair, raised} {
			for k, m := range meshes {
				own[i][k] = &cornerMesh{ctx: m.ctx, bm: m.bm, tree: m.tree, op: m.op, twins: m.twins, gate: &gate, loaded: true}
			}
		}
		for !failed.Load() {
			i := int(next.Add(1)) - 1
			if i >= len(found) {
				return
			}
			// The bound without the patches serves where no window read for it met one.
			charge := workLimit(pair[0].ctx, limit)
			for _, meshes := range own {
				for _, m := range meshes {
					// What one edge costs must not depend on the one read before it.
					m.charge, m.beside.s, m.beside.reach = charge, [2]r3.Vec{}, math.Inf(-1)
				}
			}
			unmet := func(reach float64) bool {
				return !meetsPatch(patches, found[i].s, proofbound.AbsSumUpper(reach, found[i].radius))
			}
			e := math.Inf(1)
			by := own[0]
			if unmet(0) {
				by[0].reach, by[1].reach = 0, 0
				e = creaseBound(by, found[i].s, found[i].radius, found[i].guess)
			}
			if len(patches) > 0 && !unmet(max(by[0].reach, by[1].reach)) {
				by = own[1]
				e = creaseBound(by, found[i].s, found[i].radius, found[i].guess)
			}
			out[i] = SurfacePatch{A: found[i].s[0], B: found[i].s[1], Radius: found[i].radius, Bound: e, Area: windowArea(by, found[i])}
			if math.IsInf(e, 1) || by[0].err != nil || by[1].err != nil {
				failed.Store(true)
			}
		}
	}
	if workers <= 1 {
		run()
		return out, !failed.Load()
	}
	var wg sync.WaitGroup
	for range workers {
		wg.Go(run)
	}
	wg.Wait()
	return out, !failed.Load()
}

// windowArea bounds the area either operand's boundary has within e's window. There the held and the true result part, and
// each is made of pieces of the operands, so their areas differ by no more (agent-docs/faceted-vertex-bounds-design.md
// §3.2.5). How far the area of a facet's true piece is from the facet's own is in the operands' area bounds.
func windowArea(pair [2]*cornerMesh, e creaseAsk) float64 {
	mid := e.s[0].Add(e.s[1]).Scale(0.5)
	way := e.s[1].Sub(e.s[0])
	along, ok := way.Normalize()
	if !ok {
		along = r3.Vec{X: 1}
	}
	sum := 0.0
	for _, m := range pair {
		for _, f := range m.nearSegment(e.s, e.radius) {
			tri := TriCorners(m.bm, f)
			for c := range tri {
				tri[c] = tri[c].Sub(mid)
			}
			reach := proofbound.AbsSumUpper(e.radius, m.bm.FacetBound[f], cornerSlack*(largestCoordinate(mid)+way.Len()))
			part := clipAlong(tri, along, way.Len()/2+reach, reach)
			var normal r3.Vec
			for c := 1; c+1 < len(part); c++ {
				normal = normal.Add(part[c].Sub(part[0]).Cross(part[c+1].Sub(part[0])))
			}
			sum = proofbound.AbsSumUpper(sum, normal.Len()/2*(1+0x1p-20))
		}
	}
	return sum
}

// maxCreaseHalves bounds how often creaseBound halves a crease.
const maxCreaseHalves = 14

// creaseBound is segmentBound for the segment, or, where faces far apart along it spoil that, for its halves. The windows
// of the halves cover the window of the whole, so the larger of their bounds serves.
func creaseBound(pair [2]*cornerMesh, s [2]r3.Vec, around, guess float64) float64 {
	parts := maxCreaseParts
	return creasePart(pair, s, around, guess, 0, &parts)
}

// maxCellLength is how many window widths long a segment may be for cellBound to read it before its halves.
const maxCellLength = 32

// maxCreaseParts bounds how many parts of one crease creaseBound reads.
const maxCreaseParts = 200

func creasePart(pair [2]*cornerMesh, s [2]r3.Vec, around, guess float64, depth int, parts *int) float64 {
	if pair[0].spend(1); pair[0].err != nil {
		return math.Inf(1)
	}
	*parts--
	last := *parts <= 0 || depth == maxCreaseHalves || s[1].Sub(s[0]).Len() <= around+min(guess, 0.001*pair[0].bm.diagonal())
	e, thick := segmentBound(pair, s, around, guess, last)
	if !math.IsInf(e, 1) && e <= 4*thick {
		return e
	}
	length := s[1].Sub(s[0]).Len()
	halves := func() float64 {
		mid := s[0].Add(s[1]).Scale(0.5)
		a := creasePart(pair, [2]r3.Vec{s[0], mid}, around, guess, depth+1, parts)
		if a >= e {
			return e
		}
		b := creasePart(pair, [2]r3.Vec{mid, s[1]}, around, guess, depth+1, parts)
		return min(e, max(a, b))
	}
	// Along a segment much longer than its window is wide the faces seldom stay the same, so its halves go first.
	long := math.IsInf(e, 1) && !last && length > maxCellLength*(around+4*thick)
	if long {
		if h := halves(); h <= 8*thick {
			return h
		} else {
			e = min(e, h)
		}
	}
	if math.IsInf(e, 1) || long {
		for _, room := range [4]float64{4, 16, 32, 64} {
			c := cellBound(pair, s, around, room*thick)
			if c <= 8*thick {
				return c
			}
			e = min(e, c)
			if !last {
				break
			}
		}
	}
	if last || long {
		return e
	}
	return halves()
}

// segmentBound is graphBound for a window around a segment.
func segmentBound(pair [2]*cornerMesh, s [2]r3.Vec, around, guess float64, last bool) (float64, float64) {
	thick := 0.0
	for _, m := range pair {
		near := m.nearSegment(s, around)
		if len(near) == 0 {
			return 0, 0 // The boundaries do not come near one another here.
		}
		for _, f := range near {
			thick = max(thick, m.bm.FacetBound[f])
		}
	}
	// Below this the rounding of the planes over the operands' size hides which side a point lies on.
	floor := 64 * cornerSlack * max(pair[0].bm.diagonal(), pair[1].bm.diagonal(), largestCoordinate(s[0]))
	// The points that tell the inside from the outside lie farther than two facet bounds from every facet, so the smallest
	// window has room for them.
	best := math.Inf(1)
	own := min(guess, 16*max(thick, floor))
	guess = max(thick, floor)
	rooms := []float64{4 * guess, 12 * guess, 2 * guess, 36 * guess, 108 * guess, 7 * guess, 24 * guess, 2 * max(own, floor)}
	if !last {
		rooms = rooms[:3] // Its halves see fewer faces.
	}
	for _, room := range rooms {
		// A move ends within the window it was read in.
		best = min(best, segmentWithin(pair, s, proofbound.AbsSumUpper(around, room), room))
		if best <= 4*guess {
			break
		}
	}
	return best, max(thick, floor)
}

// anyNear reports that nearSegment lists a facet, and stops at the first.
func (m *cornerMesh) anyNear(s [2]r3.Vec, reach float64) bool {
	m.plant()
	lo := r3.Vec{X: min(s[0].X, s[1].X), Y: min(s[0].Y, s[1].Y), Z: min(s[0].Z, s[1].Z)}
	hi := r3.Vec{X: max(s[0].X, s[1].X), Y: max(s[0].Y, s[1].Y), Z: max(s[0].Z, s[1].Z)}
	found, _ := m.tree.AppendOverlaps(m.beside.found[:0], nil, growBox([2]r3.Vec{lo, hi}, reach))
	m.beside.found = found
	m.spend(rimCornerWork + len(found))
	slack := cornerSlack * (largestCoordinate(s[0]) + largestCoordinate(s[1]))
	return slices.ContainsFunc(found, func(t int) bool {
		return !(segTriApart(s, TriCorners(m.bm, t), m.unitNormal(t)) > proofbound.AbsSumUpper(reach, m.bm.FacetBound[t], slack))
	})
}

func (m *cornerMesh) nearSegment(s [2]r3.Vec, reach float64) []int {
	m.reach = max(m.reach, reach)
	if m.beside.s != s || !(reach <= m.beside.reach) {
		m.besideSegment(s, reach)
	}
	slack := cornerSlack * (largestCoordinate(s[0]) + largestCoordinate(s[1]))
	var out []int
	for _, f := range m.beside.facets {
		if !(f.apart > proofbound.AbsSumUpper(reach, m.bm.FacetBound[f.facet], slack)) {
			out = append(out, f.facet)
		}
	}
	return out
}

// segFacets lists the facets whose boxes come within reach of the segment s, each with a distance the two are proven to
// keep. The readings of one segment differ in their reach only.
type segFacets struct {
	s      [2]r3.Vec
	reach  float64
	facets []segFacet
	found  []int
}

type segFacet struct {
	facet int
	apart float64
}

func (m *cornerMesh) besideSegment(s [2]r3.Vec, reach float64) {
	m.plant()
	lo := r3.Vec{X: min(s[0].X, s[1].X), Y: min(s[0].Y, s[1].Y), Z: min(s[0].Z, s[1].Z)}
	hi := r3.Vec{X: max(s[0].X, s[1].X), Y: max(s[0].Y, s[1].Y), Z: max(s[0].Z, s[1].Z)}
	b := &m.beside
	b.found, _ = m.tree.AppendOverlaps(b.found[:0], nil, growBox([2]r3.Vec{lo, hi}, reach))
	m.spend(rimCornerWork + len(b.found))
	b.s, b.reach, b.facets = s, reach, b.facets[:0]
	for _, t := range b.found {
		b.facets = append(b.facets, segFacet{t, segTriApart(s, TriCorners(m.bm, t), m.unitNormal(t))})
	}
}

// segTriApart is a distance the segment s and the triangle t are proven to keep, or 0. Every direction in which the two
// do not overlap proves one, whatever led to it: the triangle's normal n, and the way from its nearest edge to s.
func segTriApart(s [2]r3.Vec, t [3]r3.Vec, n r3.Vec) float64 {
	size := max(largestCoordinate(s[0]), largestCoordinate(s[1]), largestCoordinate(t[0]), largestCoordinate(t[1]), largestCoordinate(t[2]))
	gap := func(u r3.Vec) float64 {
		// Taken from one corner, so that rounding goes with the size of the figure and not with its place.
		a, b := u.Dot(s[0].Sub(t[0])), u.Dot(s[1].Sub(t[0]))
		c, d := u.Dot(t[1].Sub(t[0])), u.Dot(t[2].Sub(t[0]))
		return max(min(a, b)-max(0, c, d), min(0, c, d)-max(a, b))
	}
	best := gap(n)
	way, least := r3.Vec{}, math.Inf(1)
	for k := range 3 {
		off := segSegOffset(s[0], s[1], t[k], t[(k+1)%3])
		if l := off.Dot(off); l < least {
			way, least = off, l
		}
	}
	if u, ok := way.Normalize(); ok {
		best = max(best, gap(u))
	}
	if best -= 16 * cornerSlack * size; !(best > 0) {
		return 0
	}
	return best
}

// segSide is one of the two sets near the segment. Each true face there has a plane, and the facets of the face lie
// within [-under, over] of it.
type segSide struct {
	normals []r3.Vec
	delta   float64
	// planes describes the faces, bulge that the set is what some plane leaves out (any one of them), and hollow that it is
	// what they all hold.
	planes        []segPlane
	union, common bool
}

type segPlane struct {
	normal      r3.Vec
	face, facet int
	facets      []int // the face's held facets near the segment
	height      float64
	// over and under are how far the face's own held facets leave the plane out of the set and into it, and overAll and
	// underAll how far those of all the faces do.
	over, under, overAll, underAll float64
}

func segmentWithin(pair [2]*cornerMesh, s [2]r3.Vec, reach, room float64) float64 {
	var sides [2]segSide
	for k, m := range pair {
		without := m.op == OpUnion || m.op == OpCut && k == 1
		facets := m.nearSegment(s, reach)
		if len(facets) == 0 {
			return 0 // The boundaries do not come near one another here.
		}
		m.spend(rimCornerWork + len(facets))
		side := &sides[k]
		for _, f := range facets {
			n := m.unitNormal(f)
			if n == (r3.Vec{}) {
				return math.Inf(1)
			}
			if without {
				n = n.Scale(-1)
			}
			side.normals, side.delta = append(side.normals, n), max(side.delta, m.bm.FacetBound[f])
		}
		if own := m.bm.surfaceMost(); own > 0 {
			side.delta = min(side.delta, own)
		}
		m.segPlanes(side, s, reach, without, facets)
	}
	bound := math.Inf(1)
	for _, mode := range [4][2]bool{{false, false}, {true, false}, {false, true}, {true, true}} {
		if !math.IsInf(bound, 1) {
			break // The faces' planes answered, and every normal says no more.
		}
		a, b := sides[0].options(mode[0]), sides[1].options(mode[1])
		if len(a) == 0 || len(b) == 0 {
			continue
		}
		far := 0.0
		for _, x := range a {
			for _, y := range b {
				if pair[0].spend(rimCornerWork + len(x.moves) + len(y.moves)); pair[0].err != nil {
					return math.Inf(1)
				}
				if noFilm(pair, x.planes, y.planes) {
					continue
				}
				far = max(far, shortestMove(x.moves, y.moves))
			}
		}
		// A move read from the faces' planes ends within the window when it is no longer than room. One against every normal
		// also needs room for the operand's own bound around its end.
		if need := map[bool]float64{true: 2, false: 1}[mode[0] && !sides[0].common || mode[1] && !sides[1].common]; need*far <= room {
			bound = min(bound, far)
		}
	}
	return proofbound.AbsSumUpper(bound, cornerSlack*(largestCoordinate(s[0])+largestCoordinate(s[1])))
}

type segOption struct {
	moves  []surfaceMove
	planes []segPlane
}

func (s *segSide) options(whole bool) []segOption {
	if whole {
		o := segOption{}
		if s.common {
			// A point of the set is at most overAll above each plane, and one deeper than under below all of them is in it.
			for _, p := range s.planes {
				o.moves = append(o.moves, surfaceMove{p.normal, proofbound.AbsSumUpper(p.overAll, p.under, s.delta)})
			}
			return []segOption{o}
		}
		for i, n := range s.normals {
			if !slices.Contains(s.normals[:i], n) {
				o.moves = append(o.moves, surfaceMove{n, s.delta})
			}
		}
		return []segOption{o}
	}
	if !s.union {
		return nil
	}
	var out []segOption
	for _, p := range s.planes {
		out = append(out, segOption{[]surfaceMove{{p.normal, proofbound.AbsSumUpper(p.over, p.underAll, s.delta)}}, []segPlane{p}})
	}
	return out
}

// noFilm reports that no point lies below a plane of each set at once, held or true: the two are one exact plane, held by
// both meshes without error, and face each other. It holds only for a reading that puts the point below that one plane.
func noFilm(pair [2]*cornerMesh, a, b []segPlane) bool {
	for _, x := range a {
		for _, y := range b {
			if x.normal.Dot(y.normal) < 0 && samePlaneHeld(pair, x, y) {
				return true
			}
		}
	}
	return false
}

func samePlaneHeld(pair [2]*cornerMesh, x, y segPlane) bool {
	s, t := pair[0].surfaceOf(x.facet), pair[1].surfaceOf(y.facet)
	if s.Plane == nil || t.Plane == nil {
		return false
	}
	if !s.same(t) {
		return false
	}
	// The held facets must lie on one plane too: held apart, they leave a film of the held set between them.
	at := TriCorners(pair[0].bm, x.facet)
	for k, facets := range [2][]int{x.facets, y.facets} {
		for _, f := range facets {
			for _, v := range TriCorners(pair[k].bm, f) {
				if proof.OrientSign(at[0], at[1], at[2], v) != 0 {
					return false
				}
			}
		}
	}
	return true
}

// segPlanes reads the true faces near the segment, and whether the set is what they hold together or what any of them holds.
func (m *cornerMesh) segPlanes(side *segSide, s [2]r3.Vec, reach float64, without bool, facets []int) {
	mid := s[0].Add(s[1]).Scale(0.5)
	e, ok := s[1].Sub(s[0]).Normalize()
	if !ok {
		return
	}
	half := s[1].Sub(s[0]).Len() / 2
	size := largestCoordinate(mid) + half + reach
	index := map[int]int{}
	var parts [][][]r3.Vec
	for i, f := range facets {
		tri := TriCorners(m.bm, f)
		for c := range tri {
			tri[c] = tri[c].Sub(mid)
			size = max(size, largestCoordinate(tri[c]))
		}
		k, ok := index[m.bm.trueFace(f)]
		if !ok {
			if len(side.planes) == maxHollowFaces {
				side.planes = nil
				return
			}
			k = len(side.planes)
			index[m.bm.trueFace(f)] = k
			n := side.normals[i]
			side.planes = append(side.planes, segPlane{normal: n, face: m.bm.trueFace(f), facet: f, height: n.Dot(tri[0])})
			parts = append(parts, nil)
		}
		side.planes[k].facets = append(side.planes[k].facets, f)
		parts[k] = append(parts[k], clipAlong(tri, e, half+reach+side.delta, reach+side.delta))
	}
	slack := 4 * cornerSlack * size
	for k := range side.planes {
		f := &side.planes[k]
		for g := range side.planes {
			for _, part := range parts[g] {
				for _, v := range part {
					up := f.normal.Dot(v) - f.height
					f.overAll, f.underAll = max(f.overAll, up), max(f.underAll, -up)
					if g == k {
						f.over, f.under = max(f.over, up), max(f.under, -up)
					}
				}
			}
		}
		f.over, f.under, f.overAll, f.underAll = f.over+slack, f.under+slack, f.overAll+slack, f.underAll+slack
	}
	asks := make([]surfaceMove, len(side.planes))
	for k, f := range side.planes {
		asks[k] = surfaceMove{f.normal, 1}
	}
	out, ok := moveDirection(asks, asks)
	if !ok {
		return
	}
	// probe reports that the point 0.9·reach along way from the end of the segment that lies farther that way is farther
	// than past beyond every plane it is asked about, and in the set or outside it.
	probe := func(u r3.Vec, planes []segPlane, sign float64, past func(segPlane) float64, in bool) bool {
		u = u.Scale(0.9 * reach).Add(e.Scale(math.Copysign(half, u.Dot(e))))
		for _, f := range planes {
			if sign*(f.normal.Dot(u)-f.height) <= past(f)+2*side.delta+slack {
				return false
			}
		}
		return m.holds(mid.Add(u), in == without)
	}
	// Past all the planes by more than each face's own height the set holds no boundary, and past one plane on its other
	// side by more than any face's height neither. One point then answers for each of these parts of the window.
	side.union = probe(out, side.planes, 1, func(f segPlane) float64 { return f.over }, false)
	side.common = probe(out.Scale(-1), side.planes, -1, func(f segPlane) float64 { return f.under }, true)
	for k, f := range side.planes {
		one := side.planes[k : k+1]
		side.union = side.union && probe(f.normal.Scale(-1), one, -1, func(f segPlane) float64 { return f.underAll }, true)
		side.common = side.common && probe(f.normal, one, 1, func(f segPlane) float64 { return f.overAll }, false)
	}
}

// clipAlong returns the corners of the part of t within length of the origin along e and within width across it.
func clipAlong(t [3]r3.Vec, e r3.Vec, length, width float64) []r3.Vec {
	u := e.Cross(r3.Vec{X: 1})
	if math.Abs(e.X) > 0.7 {
		u = e.Cross(r3.Vec{Y: 1})
	}
	u, _ = u.Normalize()
	v := e.Cross(u)
	var room [2][9]r3.Vec // each plane adds a corner at most
	part := append(room[0][:0], t[:]...)
	for turn, c := range [6]struct {
		out  r3.Vec
		half float64
	}{{e, length}, {e.Scale(-1), length}, {u, width}, {u.Scale(-1), width}, {v, width}, {v.Scale(-1), width}} {
		next := room[(turn+1)%2][:0]
		for i, p := range part {
			w := part[(i+1)%len(part)]
			a, b := c.out.Dot(p)-c.half, c.out.Dot(w)-c.half
			if a <= 0 {
				next = append(next, p)
			}
			if a < 0 && b > 0 || a > 0 && b < 0 {
				next = append(next, p.Add(w.Sub(p).Scale(a/(a-b))))
			}
		}
		part = next
	}
	return slices.Clone(part)
}

// nearPatch reports that a window reaching reach around p meets a patch of one operand's own surface that ApplyPatches
// raised. A crease may end anywhere along such a patch (Unplaced), so its held ends say nothing there. Outside all the
// patches the creases stay within their ends' bounds.
func nearPatch(pair [2]*cornerMesh, p *rimPoint, reach float64) bool {
	for _, m := range pair {
		if m.bm.Unplaced == nil {
			continue
		}
		if meetsPatch(m.bm.patches, [2]r3.Vec{p.at, p.at}, reach) {
			return true
		}
	}
	return false
}

// meetsPatch reports that a window reaching reach around s meets a patch.
func meetsPatch(patches []SurfacePatch, s [2]r3.Vec, reach float64) bool {
	for _, p := range patches {
		size := largestCoordinate(s[0]) + largestCoordinate(s[1]) + largestCoordinate(p.A) + largestCoordinate(p.B)
		by := proofbound.AbsSumUpper(p.Radius, p.Bound, reach, cornerSlack*size)
		if !segSegDistanceExceeds(s, [2]r3.Vec{p.A, p.B}, by) {
			return true
		}
	}
	return false
}

// surfaceMost is Surface with the patches ApplyPatches applied, which Surface leaves out.
func (bm *BoolMesh) surfaceMost() float64 {
	most := bm.Surface
	for _, p := range bm.patches {
		if most > 0 {
			most = max(most, p.Bound)
		}
	}
	return most
}

// ApplyPatches raises the bounds of the facets that come near a patch of the operand's own surface: the true boundary there
// lies within the patch's bound of some held facet, and no farther from the patch than its radius.
func (bm *BoolMesh) ApplyPatches(patches []SurfacePatch) {
	if len(patches) == 0 {
		return
	}
	m := &cornerMesh{ctx: context.Background(), bm: bm, charge: func(int) error { return nil }}
	raised := slices.Clone(bm.FacetBound)
	for _, p := range patches {
		for _, f := range m.nearSegment([2]r3.Vec{p.A, p.B}, proofbound.AbsSumUpper(p.Radius, p.Bound)) {
			raised[f] = max(raised[f], p.Bound)
		}
	}
	bm.FacetBound, bm.patches = raised, append(bm.patches, patches...)
}
