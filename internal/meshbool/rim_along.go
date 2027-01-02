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
	// maxAlongWork bounds the work newAlongRead does to follow the creases of one operation, and maxReadWork the work
	// creaseBound does for all the edges one read asks for. Past either there is no bound, as where no window gives one.
	// Neither draws on the budget of the pass that built the operands: a build is not refused over a bound that nobody may
	// read. What an edge takes does not depend on the others, and the read is refused as a whole over their sum, so the
	// answer depends neither on the order of the edges nor on how many workers share them. An edge has no limit of its own:
	// one costly edge must not refuse a read that the total still holds. The total is about twice what the largest read
	// known to pass takes, so a read that cannot pass stops after a quarter of the steps a larger total would let it spend.
	maxAlongWork = 1 << 28
	maxReadWork  = 1 << 28
	// wholeWork is what building one facet of an operand again counts for.
	wholeWork = 64
)

var errAlongWork = errors.New("surface bound work limit")

// alongPoll is how many items a loop over a whole operand reads between two looks at its context.
const alongPoll = 4096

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
	// The table is paid for before it is built, and the build stops with the caller.
	if m.spend(3 * len(m.bm.Tris)); m.err != nil {
		return
	}
	m.twins = make(map[[2]int]int, 3*len(m.bm.Tris))
	for t, tri := range m.bm.Tris {
		if t%alongPoll == 0 {
			if m.err = m.ctx.Err(); m.err != nil {
				m.twins = nil
				return
			}
		}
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
	// Reach bounds, for each of Points, how far its true corner lies from At: the corner lies within its radius of one of
	// the edges that hang together with the point (agent-docs/faceted-vertex-bounds-design.md §3.2.5). It is nil where
	// Open.
	Reach []float64
	// edges are the crease edges the answer covers, found while the operands were whole.
	edges  []creaseAsk
	bounds []SurfacePatch // of the edges read so far
	known  []bool
	// refused names the edges a read found no bound for. It would find none again, so a later one that wants such an edge
	// answers at once.
	refused []bool
	// work is what each known edge took. A later read that wants the edge counts it again, or its answer would depend on
	// what was read before.
	work []int64
	// Open says that an edge could not be followed, so there is no answer, and edges lacks some.
	Open bool
	// pending holds the operands until Follow has found the edges, and nil after.
	pending *[2]*BoolMesh
	// built holds the two operands a failed Settle built again, for the Patches that follows it.
	built [2]*BoolMesh
}

// lateAlongRead is newAlongRead that leaves the search for the edges to Follow, so an operation that ends before anybody
// asks for them does not pay for it. Where ctx carries a budget that later steps draw on too (proofbound.WithWork), the
// search runs at once: it draws on that budget, so to skip it could change what those steps answer. Without one it can
// only fail with ctx.
func lateAlongRead(ctx context.Context, a, b *BoolMesh, op OperationKind, points []AlongPoint) (*AlongRead, error) {
	if proofbound.CarriedWork(ctx) != nil {
		return newAlongRead(ctx, a, b, op, points)
	}
	return &AlongRead{op: op, Points: points, pending: &[2]*BoolMesh{a, b}}, nil
}

// Follow finds the edges where that was left for later, under ctx, and lets go of the whole operands. Until then r has no
// answer. An error is not kept: the next call searches again. The operands must be as the mesh pass left them. It takes no
// lock: an operation's own goroutine calls it, before the result that hands r to others exists.
func (r *AlongRead) Follow(ctx context.Context) error {
	if r.pending == nil {
		return nil
	}
	found, err := newAlongRead(ctx, r.pending[0], r.pending[1], r.op, r.Points)
	if err != nil {
		return err
	}
	*r = *found
	return nil
}

// newAlongRead finds the edges that hang together with points and keeps what reading the bounds near them needs.
func newAlongRead(ctx context.Context, a, b *BoolMesh, op OperationKind, points []AlongPoint) (*AlongRead, error) {
	charge := workLimit(ctx, maxAlongWork)
	pair := [2]*cornerMesh{{ctx: ctx, bm: a, charge: charge, op: op}, {ctx: ctx, bm: b, charge: charge, op: op}}
	pair[0].ownTwins()
	pair[1].ownTwins()
	r := &AlongRead{a: a.compact(), b: b.compact(), op: op, Points: points}
	seen := map[[3]int]struct{}{}
	reach := make([]float64, 0, len(points))
	// spans are each point's own edges in r.edges, owner the point that found a crease, and after the earlier points whose
	// creases a point came to.
	spans, owner, after := make([][2]int, 0, len(points)), map[[3]int]int{}, make([][]int, len(points))
	// stopped answers for a step: an error of the caller ends the read, and a refused charge leaves it open.
	stopped := func() (open bool, err error) {
		err = cmp.Or(ctx.Err(), pair[0].err, pair[1].err)
		if errors.Is(err, errAlongWork) {
			return true, nil
		}
		return false, err
	}
	for i, p := range points {
		found, skipped, owned, ok := alongCreases(pair, p, seen)
		open, err := stopped()
		if err != nil {
			return nil, err
		}
		if open || !ok || len(seen) > maxAlongEdges {
			r.Open = true
			return r, nil
		}
		if len(found) > 0 {
			r.edges = append(r.edges, found...)
		}
		spans = append(spans, [2]int{len(r.edges) - len(found), len(r.edges)})
		for _, key := range owned {
			owner[key] = i
		}
		// Where the point came to a crease an earlier point found, what hangs together with it from there on is among
		// that point's edges, and so on.
		pair[0].spend(len(owned) + len(skipped))
		follows := map[int]struct{}{}
		for _, key := range skipped {
			j := owner[key]
			if _, ok := follows[j]; !ok {
				follows[j] = struct{}{}
				after[i] = append(after[i], j)
			}
		}
		// Many points may come to the same earlier ones, so the way through them is charged like the search.
		far, took := p.Rim, map[int]struct{}{}
		for todo := []int{i}; len(todo) > 0 && pair[0].err == nil; {
			j := todo[len(todo)-1]
			todo = todo[:len(todo)-1]
			if _, ok := took[j]; ok {
				continue
			}
			took[j] = struct{}{}
			todo = append(todo, after[j]...)
			if pair[0].spend(1 + len(after[j]) + spans[j][1] - spans[j][0]); pair[0].err != nil {
				break
			}
			for _, e := range r.edges[spans[j][0]:spans[j][1]] {
				far = max(far, proofbound.AbsSumUpper(max(e.s[0].Sub(p.At).Len(), e.s[1].Sub(p.At).Len())*(1+0x1p-40), e.radius))
			}
		}
		if open, err := stopped(); err != nil {
			return nil, err
		} else if open {
			r.Open = true
			return r, nil
		}
		reach = append(reach, far)
	}
	r.Reach = reach
	r.a.cornerTree, r.b.cornerTree = pair[0].searched().layout(), pair[1].searched().layout()
	return r, nil
}

// Edges lists the edges the answer covers, with no bound yet. It reports false where there is no answer.
func (r *AlongRead) Edges() ([]SurfacePatch, bool) {
	var out []SurfacePatch
	for _, e := range r.edges {
		out = append(out, SurfacePatch{A: e.s[0], B: e.s[1], Radius: e.radius})
	}
	return out, !r.Open && r.pending == nil
}

// compact returns what the read of a surface bound needs of bm, without the exact coordinates and the tables that whole
// builds again. The slices are shared, and nothing writes to them after the operation.
func (bm *BoolMesh) compact() *BoolMesh {
	return &BoolMesh{Verts: bm.Verts, Tris: bm.Tris, Src: bm.Src, VertexBound: bm.VertexBound, FacetBound: bm.FacetBound,
		SlabBound: bm.SlabBound, lazy: bm.lazy, TrueFace: bm.TrueFace, TrueSurfaceOf: bm.TrueSurfaceOf, SourcePlaneOf: bm.SourcePlaneOf,
		ExactSurfaceOf: bm.ExactSurfaceOf, NoExactCylinder: bm.NoExactCylinder,
		SourceBound: bm.SourceBound, SourcePlanes: bm.SourcePlanes, DecidedBound: bm.DecidedBound,
		PlanarFull: bm.PlanarFull, HeldRecord: bm.HeldRecord, Unplaced: bm.Unplaced, Surface: bm.Surface, LoadSurfaces: bm.LoadSurfaces}
}

// Kept is what a later reading of bm against an edge needs (KeptNearEdges), without the tables that reading builds again.
func (bm *BoolMesh) Kept() *BoolMesh { return bm.compact() }

// KeptNearEdges is NearEdges for a mesh that Kept returned.
func (bm *BoolMesh) KeptNearEdges(ctx context.Context, edges []SurfacePatch, margin float64) ([]bool, error) {
	w, err := bm.whole(ctx)
	if err != nil {
		return nil, err
	}
	return w.NearEdges(ctx, edges, margin)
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
	out.ExactSurfaceOf, out.NoExactCylinder = bm.ExactSurfaceOf, bm.NoExactCylinder
	out.SourceBound, out.SourcePlanes, out.DecidedBound = bm.SourceBound, bm.SourcePlanes, bm.DecidedBound
	out.PlanarFull, out.HeldRecord = bm.PlanarFull, bm.HeldRecord
	out.Unplaced, out.Surface, out.LoadSurfaces = bm.Unplaced, bm.Surface, bm.LoadSurfaces
	out.cornerTree = bm.cornerTree.filled(out.grownBoxes())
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
// largest of the first kind. Each wide window is read against every edge, so it stops with ctx, whose error is its only
// one.
func (c CornerSurface) Clear(ctx context.Context, edges []SurfacePatch, margin float64) (window float64, wide []CornerReach, apart bool, err error) {
	apart = true
	read := 0
	for _, w := range c.reaches {
		if 4*w.Reach < margin {
			window = max(window, w.Reach)
			continue
		}
		wide = append(wide, w)
		for from := 0; apart && from < len(edges); from += alongPoll {
			if err := ctx.Err(); err != nil {
				return 0, nil, false, err
			}
			part := edges[from:min(len(edges), from+alongPoll)]
			apart = !slices.ContainsFunc(part, func(e SurfacePatch) bool { return w.Near(e, 4, margin) })
		}
		if read++; read%alongPoll == 0 {
			if err := ctx.Err(); err != nil {
				return 0, nil, false, err
			}
		}
	}
	return window, wide, apart, ctx.Err()
}

// NearEdges tells which of edges bm comes within margin of, past the edge's own radius. Past the work limit it names every
// edge left: to read too many costs time only.
//
// The limit is this call's own, so what the search takes changes no other step. Where even the most that every edge can
// take stays under it, the answer cannot depend on the limit, and each edge's search ends at its first near facet.
func (bm *BoolMesh) NearEdges(ctx context.Context, edges []SurfacePatch, margin float64) ([]bool, error) {
	if len(edges) == 0 {
		return []bool{}, ctx.Err()
	}
	m := &cornerMesh{ctx: ctx, bm: bm, charge: func(int) error { return ctx.Err() }}
	if m.plant(); m.err != nil {
		return nil, m.err
	}
	if !nearEdgesFit(len(edges), len(bm.Tris), len(m.tree.tree.nodes), maxAlongWork) {
		return bm.nearEdges(ctx, edges, margin, workLimit(ctx, maxAlongWork))
	}
	out := make([]bool, len(edges))
	for i, e := range edges {
		s, reach := [2]r3.Vec{e.A, e.B}, proofbound.AbsSumUpper(e.Radius, margin)
		var err error
		if out[i], err = m.tree.anyOverlap(segmentBox(s, reach), ctx.Err, m.nearFacet(s, reach)); err != nil {
			return nil, err
		}
	}
	return out, ctx.Err()
}

// nearEdgesFit reports that nearEdges stays under limit whatever it finds: the tree (plant), and for each edge every node,
// the nodes a charge names ahead, every facet, and the pass over the facets found.
func nearEdgesFit(edges, facets, nodes, limit int) bool {
	each := rimCornerWork + overlapPoll + nodes + facets + scanWork(facets)
	left := limit - 16*facets
	return left >= 0 && edges <= left/each
}

func (bm *BoolMesh) nearEdges(ctx context.Context, edges []SurfacePatch, margin float64, charge func(int) error) ([]bool, error) {
	m := &cornerMesh{ctx: ctx, bm: bm, charge: charge}
	out := make([]bool, len(edges))
	for i, e := range edges {
		out[i] = m.err != nil || m.anyNear([2]r3.Vec{e.A, e.B}, proofbound.AbsSumUpper(e.Radius, margin)) || m.err != nil
		if err := ctx.Err(); err != nil {
			return nil, err
		}
	}
	return out, nil
}

// SurfacePatch is topo.SurfacePatch.
type SurfacePatch = topo.SurfacePatch

// Patches bounds how far apart the held and the true boundary lie near the edges. It reports false where it finds no bound.
// Each edge is read once: the window is the whole stretch, so the answer does not depend on the corner that led to it. own
// holds the operands' own patches, which raise their bounds near them: the operation may not have read them. want names
// the edges to read, all where it is nil: the bounds of the others stay unset until a later call reads them. Under
// topo.WithoutLoose a read of some edges ends at the first loose bound, with topo.ErrLoosePatch. Calls must not overlap.
func (r *AlongRead) Patches(ctx context.Context, own [2][]SurfacePatch, want []bool) ([]SurfacePatch, bool, error) {
	if r.Open || r.pending != nil {
		return nil, false, ctx.Err()
	}
	if r.known == nil {
		n := len(r.edges)
		r.known, r.refused, r.bounds, r.work = make([]bool, n), make([]bool, n), make([]SurfacePatch, n), make([]int64, n)
	}
	strict := want != nil && topo.RefusesLoose(ctx)
	var asks []creaseAsk
	var at []int
	taken := int64(0)
	for i, e := range r.edges {
		if want != nil && !want[i] {
			continue
		}
		if r.refused[i] {
			return nil, false, ctx.Err()
		}
		if strict && r.known[i] && r.bounds[i].Loose {
			return nil, false, cmp.Or(ctx.Err(), topo.ErrLoosePatch)
		}
		if !r.known[i] {
			e.many = len(r.edges) > maxCellEdges
			asks, at = append(asks, e), append(at, i)
		}
		taken += r.work[i]
	}
	if taken > maxReadWork {
		return nil, false, ctx.Err()
	}
	if len(asks) == 0 {
		return r.bounds, true, ctx.Err()
	}
	// The two operands are built again and take in their patches under one limit of their own.
	charge := workLimit(ctx, maxAlongWork)
	var pair [2]*cornerMesh
	// raised is pair with the patches in the facets' bounds. A long facet carries the bound of a patch at its one end to the
	// other, so an edge whose windows meet no patch is read without them.
	var raised [2]*cornerMesh
	for k, c := range [2]*BoolMesh{r.a, r.b} {
		if err := charge(wholeWork * len(c.Tris)); err != nil {
			return nil, false, ctx.Err()
		}
		bm := r.built[k]
		if r.built[k] = nil; bm == nil {
			var err error
			if bm, err = c.whole(ctx); err != nil {
				return nil, false, ctx.Err()
			}
		}
		pair[k] = &cornerMesh{ctx: ctx, bm: bm, charge: charge, op: r.op}
		raised[k] = pair[k]
		if len(own[k]) > 0 {
			high := *bm
			if err := high.applyPatches(ctx, own[k], charge); err != nil {
				return nil, false, err
			}
			raised[k] = &cornerMesh{ctx: ctx, bm: &high, charge: charge, op: r.op}
		}
	}
	limits := creaseLimits{all: maxReadWork - taken, strict: strict}
	patches, work, ok := creaseBounds(ctx, pair, raised, slices.Concat(own[0], own[1]), asks, limits)
	if err := ctx.Err(); err != nil {
		return nil, false, err // A canceled read says nothing about an edge.
	}
	loose := false
	for i, p := range patches {
		switch {
		case math.IsInf(p.Bound, 1):
			r.refused[at[i]] = true
		case p.Bound >= 0:
			r.bounds[at[i]], r.known[at[i]], r.work[at[i]] = p, true, work[i]
			loose = loose || p.Loose
		}
	}
	if strict && loose {
		return nil, false, topo.ErrLoosePatch
	}
	if !ok {
		return nil, false, nil
	}
	return r.bounds, true, nil
}

// alongCreases lists the crease edges that hang together with p and come near the other operand, but for those in seen.
// skipped lists those of them it came to, and owned the ones it added to seen. It reports false where it cannot follow
// them, and where a charge is refused or the caller stops (cornerMesh.err).
func alongCreases(pair [2]*cornerMesh, p AlongPoint, seen map[[3]int]struct{}) (found []creaseAsk, skipped, owned [][3]int, ok bool) {
	own := map[[3]int]struct{}{}
	came := map[[3]int]struct{}{}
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
			around := pair[1-side].aroundEdge(pair[side], e.verts)
			if pair[1-side].spend(len(around)); pair[1-side].err != nil {
				return nil
			}
			for _, z := range around {
				if e.touches(pair[1-side].bm, z) {
					list = append(list, edgePlace{facet: z})
				}
			}
			places[key] = list
		}
		return list
	}
	// beside is the last stretch that comes near each facet. It holds the facets met only: a table of every facet for
	// each corner would cost the size of the operand whatever the corner reads.
	beside := [2]map[int]int{{}, {}}
	stopped := func() bool { return pair[0].err != nil || pair[1].err != nil }
	from := []meetPlace{{radius: p.Rim}}
	for i := 0; i < len(from) && len(seen) <= maxAlongEdges; i++ {
		var facets [2][]int
		for k, m := range pair {
			facets[k] = m.nearPlace(nil, p.At, from[i])
			// Its facets are read below once for their edges and once for the mesh's end.
			if m.spend(2 * len(facets[k])); m.err != nil || m.openNear(facets[k], p.At, from[i]) {
				return nil, skipped, owned, false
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
						if _, mine := own[key]; !mine {
							if _, ok := came[key]; !ok {
								came[key] = struct{}{}
								skipped = append(skipped, key)
							}
						}
						continue
					}
					list := placesOf(side, e)
					if m.spend(1 + len(list)); stopped() {
						return nil, skipped, owned, false
					}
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
						if !q.ok || l.apart(from[i]) {
							continue
						}
						seen[key], own[key] = struct{}{}, struct{}{}
						owned = append(owned, key)
						// The walk goes on from the whole crease edge, and the patch covers it: the segment and the radius
						// that readPlace proved together (meetPlace.span). The held edge with the tube's radius would
						// leave out the stretch past the held ends that the true crease can reach.
						l.a, l.b, l.radius = l.span[0], l.span[1], l.whole
						from = append(from, l)
						// The patch is stated about the world's origin, and the sum rounds.
						a, b := p.At.Add(l.a), p.At.Add(l.b)
						round := cornerSlack * (largestCoordinate(p.At) + largestCoordinate(l.a) + largestCoordinate(l.b))
						found = append(found, creaseAsk{s: [2]r3.Vec{a, b}, radius: proofbound.AbsSumUpper(l.radius, round), guess: p.Rim})
						break
					}
				}
			}
		}
		if stopped() {
			return nil, skipped, owned, false
		}
	}
	return found, skipped, owned, true
}

// apart reports that l and o lie farther apart than their radii reach. The gap of their boxes, less its rounding, mostly
// answers.
func (l meetPlace) apart(o meetPlace) bool {
	reach := proofbound.AbsSumUpper(l.radius, o.radius)
	for _, x := range [3][4]float64{{l.a.X, l.b.X, o.a.X, o.b.X}, {l.a.Y, l.b.Y, o.a.Y, o.b.Y}, {l.a.Z, l.b.Z, o.a.Z, o.b.Z}} {
		if gap := max(min(x[0], x[1])-max(x[2], x[3]), min(x[2], x[3])-max(x[0], x[1])); gap*(1-0x1p-50) > reach {
			return true
		}
	}
	return segSegDistanceExceeds([2]r3.Vec{l.a, l.b}, [2]r3.Vec{o.a, o.b}, reach)
}

// aroundEdge lists the facets of m whose grown box meets that of the edge verts of other.
func (m *cornerMesh) aroundEdge(other *cornerMesh, verts [2]int) []int {
	a, b := other.bm.Verts[verts[0]], other.bm.Verts[verts[1]]
	box := [2]r3.Vec{{X: min(a.X, b.X), Y: min(a.Y, b.Y), Z: min(a.Z, b.Z)}, {X: max(a.X, b.X), Y: max(a.Y, b.Y), Z: max(a.Z, b.Z)}}
	by := decidedReading
	return m.overlaps(nil, growBox(box, max(by.vert(other.bm, verts[0]), by.vert(other.bm, verts[1]))))
}

type creaseAsk struct {
	s      [2]r3.Vec
	radius float64
	guess  float64 // the bound of the corner that led to the edge
	// many says that the edge is one of more than maxCellEdges of its operation.
	many bool
	// memo remembers witnessBound by the first operand it was read with, for the one worker that reads the edge.
	memo map[*cornerMesh]float64
}

// creaseLimits is what creaseBounds may do: the work all edges may take together. strict says that a loose bound ends the
// read like a missing one. exists asks only whether each edge has a bound that is not loose: the bounds then say nothing
// more, and the first edge without one ends the read.
type creaseLimits struct {
	all    int64
	strict bool
	exists bool
}

// creaseBounds is the creaseBound of each edge, or false where one has none. The edges do not depend on one another, so
// workers share them. work is what each took. An edge without a bound ends the read: its bound is +Inf. So does the sum of
// their work past limits.all. The bound of an edge nobody came to, or finished, is negative.
func creaseBounds(ctx context.Context, pair, raised [2]*cornerMesh, patches []SurfacePatch, found []creaseAsk, limits creaseLimits) (_ []SurfacePatch, work []int64, ok bool) {
	workers, reserved := orderedwork.ReserveWorkers(min(8, len(found)))
	if reserved != 0 {
		defer orderedwork.ReleaseWorkers(reserved)
	}
	for _, m := range [4]*cornerMesh{pair[0], pair[1], raised[0], raised[1]} {
		m.plant()
		m.loadSurfaces() // Once, before the workers share what it fills.
		m.spend(len(m.bm.Tris))
		if m.measure(); m.err != nil { // Once, for every edge asks for it.
			return nil, nil, false
		}
	}
	// Workers ask both operands' parity at once. An operand whose three indexes are known to build needs none: its side
	// tests cost what they do with an index, and ask the tree, which fills nothing (treeParity). Any other is filled before
	// them. One worker has it filled too: what a point test is charged depends on the index (contains), and must not depend
	// on the number of workers. The fill is paid for above and stops with the caller.
	var edgeOn [2]*[3]edgeOnLines
	var fill []*cornerMesh
	for k, m := range pair {
		if raised[k].bm.Parity == m.bm.Parity && m.bm.Parity.indexesAll() {
			edgeOn[k] = m.bm.Parity.edgeOn()
		} else {
			fill = append(fill, m)
		}
	}
	if workers > 1 {
		var wg sync.WaitGroup
		for _, m := range fill {
			for axis := range 3 {
				wg.Go(func() { m.bm.Parity.fillAxis(ctx, axis) })
			}
		}
		wg.Wait()
	} else {
		for _, m := range fill {
			for axis := range 3 {
				m.bm.Parity.fillAxis(ctx, axis)
			}
		}
	}
	if ctx.Err() != nil {
		return nil, nil, false // The fill is partial, and workers must not go on filling it at once.
	}
	var gate sync.Mutex
	var next atomic.Int64
	var failed atomic.Bool
	var sum atomic.Int64
	out, work := make([]SurfacePatch, len(found)), make([]int64, len(found))
	for i := range out {
		out[i].Bound = -1
	}
	run := func() {
		var own [2][2]*cornerMesh
		for i, meshes := range [2][2]*cornerMesh{pair, raised} {
			for k, m := range meshes {
				own[i][k] = &cornerMesh{ctx: m.ctx, bm: m.bm, tree: m.tree, op: m.op, twins: m.twins, gate: &gate, loaded: true, edgeOn: edgeOn[k],
					size: m.size, coarsest: m.coarsest, measured: true}
			}
		}
		for !failed.Load() {
			i := int(next.Add(1)) - 1
			if i >= len(found) {
				return
			}
			// The bound without the patches serves where no window read for it met one.
			over := false
			charge := func(n int) error {
				work[i] += int64(n)
				if sum.Add(int64(n)) > limits.all {
					over = true
					return errAlongWork
				}
				return pair[0].ctx.Err()
			}
			for _, meshes := range own {
				for _, m := range meshes {
					// What one edge costs must not depend on the one read before it.
					m.charge, m.beside.s, m.beside.reach = charge, [2]r3.Vec{}, math.Inf(-1)
				}
			}
			// The scan of the patches is exact and counts against the edge. Past the total the edge has no answer.
			unmet := func(reach float64) bool {
				if own[0][0].spend(len(patches)); own[0][0].err != nil {
					return false
				}
				return !meetsPatch(patches, found[i].s, proofbound.AbsSumUpper(reach, found[i].radius))
			}
			found[i].memo = map[*cornerMesh]float64{}
			e := math.Inf(1)
			by := own[0]
			if limits.exists {
				if hasCreaseBound(by, found[i]) {
					e = 0
				}
			} else if unmet(0) {
				by[0].reach, by[1].reach = 0, 0
				e = creaseBound(by, found[i])
			}
			if len(patches) > 0 && !unmet(max(by[0].reach, by[1].reach)) {
				by = own[1]
				e = creaseBound(by, found[i])
			}
			loose := false
			if !limits.exists && math.IsInf(e, 1) && by[0].err == nil && by[1].err == nil {
				// No reading of the faces answers. One point that both boundaries pass near still bounds the window, with
				// the patches in the facets' bounds, which hold wherever the point lies.
				by = own[1]
				e, loose = witnessBound(by, found[i]), true
				if math.IsInf(e, 1) && by[0].err == nil && by[1].err == nil {
					// No point near the edge serves. One farther off still does, and only here: the windows of the
					// readings above are sized by the near points alone (witnessRooms).
					e = farWitness(by, found[i])
				}
			}
			out[i] = SurfacePatch{A: found[i].s[0], B: found[i].s[1], Radius: found[i].radius, Bound: e, Area: windowArea(by, found[i]), Loose: loose}
			if math.IsInf(e, 1) || own[0][0].err != nil || own[0][1].err != nil || own[1][0].err != nil || own[1][1].err != nil {
				out[i].Bound = math.Inf(1)
				failed.Store(true)
			}
			if over {
				out[i].Bound = -1 // The others left it too little work, which says nothing about this edge.
			}
			if limits.strict && loose {
				failed.Store(true)
			}
		}
	}
	if workers <= 1 {
		run()
		return out, work, !failed.Load()
	}
	var wg sync.WaitGroup
	for range workers {
		wg.Go(run)
	}
	wg.Wait()
	return out, work, !failed.Load()
}

// windowArea bounds the area either operand's boundary has within e's window. There the held and the true result part, and
// each is made of pieces of the operands, so their areas differ by no more (agent-docs/faceted-vertex-bounds-design.md
// §3.2.5). How far the area of a facet's true piece is from the facet's own is in the operands' area bounds.
func windowArea(pair [2]*cornerMesh, e creaseAsk) float64 {
	return windowAreaOf(pair, e, func(m *cornerMesh) []int { return m.nearSegment(e.s, e.radius) })
}

// tubeArea is windowArea for an edge that is read once. It asks the tree for the tube around the edge and not for its whole
// box, which along a slanted edge holds far more facets. A facet it leaves out has no part in the window, so the sum is the
// same but for its rounding, which may be less.
func tubeArea(pair [2]*cornerMesh, e creaseAsk) float64 {
	return windowAreaOf(pair, e, func(m *cornerMesh) []int {
		found := m.overlapsWithin(m.beside.found[:0], segmentBox(e.s, e.radius), tubeOf(e.s, e.radius))
		m.beside.found = found
		if !m.pay(len(found)) {
			return nil
		}
		near := m.nearFacet(e.s, e.radius)
		return slices.DeleteFunc(found, func(f int) bool { return !near(f) })
	})
}

// tubeOf is the box along s that holds every point within reach of it, or nil where s has no direction.
func tubeOf(s [2]r3.Vec, reach float64) *slabBox {
	way := s[1].Sub(s[0])
	along, ok := way.Normalize()
	if !ok {
		return nil
	}
	u, v := squareTo(along)
	mid := s[0].Add(s[1]).Scale(0.5)
	wide := proofbound.AbsSumUpper(reach, 16*cornerSlack*(largestCoordinate(mid)+way.Len()))
	return newSlabBox(mid, [3]r3.Vec{along, u, v}, [3]float64{way.Len()/2 + wide, wide, wide})
}

// windowAreaOf is windowArea over the facets near lists.
func windowAreaOf(pair [2]*cornerMesh, e creaseAsk, near func(*cornerMesh) []int) float64 {
	// windowAreaWork is what clipping one facet to the window counts for.
	const windowAreaWork = 8
	mid := e.s[0].Add(e.s[1]).Scale(0.5)
	way := e.s[1].Sub(e.s[0])
	along, ok := way.Normalize()
	if !ok {
		along = r3.Vec{X: 1}
	}
	sum := 0.0
	for _, m := range pair {
		facets := near(m)
		if m.spend(windowAreaWork * len(facets)); m.err != nil {
			return math.Inf(1) // The caller reads the refusal.
		}
		for _, f := range facets {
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
func creaseBound(pair [2]*cornerMesh, ask creaseAsk) float64 {
	s, around, guess := ask.s, ask.radius, ask.guess
	for _, m := range pair {
		if m.measure(); m.err != nil {
			return math.Inf(1)
		}
	}
	least, e := leastPart(pair, ask), math.Inf(1)
	ordinary := func() float64 {
		r := creaseReader{pair: pair, ask: ask, around: around, guess: guess, parts: maxCreaseParts, least: least}
		return r.part(s, 0)
	}
	if !sharesSheet(pair, s, around) {
		return ordinary()
	}
	// The body states the bound of the corner that led here, and its coarsest facet bound, in any case. To read below them
	// gains nothing.
	thick := thickness(pair, s, around)
	goal := max(closeBound*thick, pair[0].coarsest, pair[1].coarsest)
	first := guess > goal
	if first {
		if e = ordinary(); e <= guess {
			return e
		}
	}
	r := creaseReader{pair: pair, ask: ask, around: around, guess: guess, parts: maxCreaseParts, least: least / 4, goal: goal, many: ask.many}
	if e = min(e, r.part(s, 0)); first || e <= max(goal, 4*thick) {
		return e
	}
	return min(e, ordinary())
}

// leastPart is the length no part of the edge is halved below.
func leastPart(pair [2]*cornerMesh, ask creaseAsk) float64 {
	return ask.radius + min(ask.guess, 0.001*pair[0].size)
}

// hasCreaseBound reports whether creaseBound bounds the edge. It goes down the halves as creaseReader.part does, and takes
// the first window that bounds a part instead of a small one. Where part might read on and run out of parts, or this
// reading finds no answer, creaseBound itself decides.
func hasCreaseBound(pair [2]*cornerMesh, ask creaseAsk) bool {
	for _, m := range pair {
		if m.measure(); m.err != nil {
			return false
		}
	}
	r := creaseReader{pair: pair, ask: ask, around: ask.radius, guess: ask.guess, parts: maxCreaseParts, least: leastPart(pair, ask)}
	r.halvesOnly = sharesSheet(pair, ask.s, ask.radius)
	return r.bounded(ask.s, 0) || !math.IsInf(creaseBound(pair, ask), 1)
}

// bounded reports that part, asked for the whole edge, comes to this segment with parts left and has a bound for it. It
// takes only a bound that part stops at, so part reads the same segments, or stops at a longer one that has a bound.
func (r *creaseReader) bounded(s [2]r3.Vec, depth int) bool {
	pair, around := r.pair, r.around
	if pair[0].spend(1); pair[0].err != nil {
		return false
	}
	r.parts--
	length := s[1].Sub(s[0]).Len()
	last := r.parts <= 0 || depth == maxCreaseHalves || length <= r.least
	if len(pair[0].nearSegment(s, around)) == 0 || len(pair[1].nearSegment(s, around)) == 0 {
		return true
	}
	thick, _ := leastRoom(pair, s, around)
	room := firstRooms[0] * thick
	if segmentWithin(pair, s, proofbound.AbsSumUpper(around, room), room, false) <= 4*thick {
		return true
	}
	if last {
		return false
	}
	if !r.halvesOnly && length <= maxCellLength*(around+4*thick) && !math.IsInf(cellReading(pair, s, around, 4*thick, true), 1) {
		// part reads the cells too, unless the next window of segmentBound has a bound. It then goes down the halves for a
		// smaller one, and must have parts left after that.
		if below := partsBelow(s, depth, r.least); r.parts > below {
			r.parts -= below
			return true
		}
		room = firstRooms[1] * thick
		return math.IsInf(segmentWithin(pair, s, proofbound.AbsSumUpper(around, room), room, false), 1)
	}
	mid := s[0].Add(s[1]).Scale(0.5)
	return r.bounded([2]r3.Vec{s[0], mid}, depth+1) && r.bounded([2]r3.Vec{mid, s[1]}, depth+1)
}

// partsBelow is the most parts creaseReader.part can read below this segment. A half may be longer than half its whole by the
// rounding of its middle and of the lengths, so each step allows for that. The halves lie between the ends, and so do
// their coordinates.
func partsBelow(s [2]r3.Vec, depth int, least float64) int {
	slack := cornerSlack * (largestCoordinate(s[0]) + largestCoordinate(s[1]))
	below := 0
	for l := proofbound.AbsSumUpper(s[1].Sub(s[0]).Len(), slack); depth < maxCreaseHalves && l > least; depth++ {
		below = 2*below + 2
		l = proofbound.AbsSumUpper(l/2, slack)
	}
	return below
}

// maxCellLength is how many window widths long a segment may be for cellBound to read it before its halves.
const maxCellLength = 32

// maxCellEdges is how many edges an operation may have for a closer reading to use cellBound, and segmentBound in more
// than the first closeParts parts of an edge. Both cost far more than coverBound. The count is that of all edges, for an
// answer not to depend on which of them a reader asks for.
const (
	maxCellEdges = 128
	closeParts   = 8
)

// maxCreaseParts bounds how many parts of one crease creaseBound reads.
const maxCreaseParts = 200

// creaseReader reads one crease, half by half.
type creaseReader struct {
	pair [2]*cornerMesh
	// ask is the whole edge.
	ask           creaseAsk
	around, guess float64
	parts         int     // how many more it may read
	least         float64 // no shorter part is halved
	// goal, where it is not 0, asks for a bound near the facets' own: two meshes hold one curved face there, and
	// segmentBound charges the coarser one more than once. many is creaseAsk.many.
	goal float64
	many bool
	// halvesOnly has bounded leave the cells out: between two meshes of one curved surface they are many, and the halves
	// answer.
	halvesOnly bool
}

func (r *creaseReader) halves(s [2]r3.Vec, depth int, e float64) float64 {
	mid := s[0].Add(s[1]).Scale(0.5)
	a := r.part([2]r3.Vec{s[0], mid}, depth+1)
	if a >= e {
		return e
	}
	return min(e, max(a, r.part([2]r3.Vec{mid, s[1]}, depth+1)))
}

func (r *creaseReader) part(s [2]r3.Vec, depth int) float64 {
	pair, around := r.pair, r.around
	if pair[0].spend(1); pair[0].err != nil {
		return math.Inf(1)
	}
	r.parts--
	length := s[1].Sub(s[0]).Len()
	last := r.parts <= 0 || depth == maxCreaseHalves || length <= r.least
	if r.goal > 0 {
		return r.near(s, depth, last)
	}
	e, thick := segmentBound(pair, s, around, r.guess, false, 0, 0)
	if !math.IsInf(e, 1) && e <= 4*thick {
		return e
	}
	// The windows a last part still tries are wide and cost the most. One far wider than the witness reading of the edge
	// could only give a bound that reading already beats.
	widest := math.Inf(1)
	if last {
		widest = witnessRooms * witnessBound(pair, r.ask)
		if pair[0].err != nil || pair[1].err != nil {
			return math.Inf(1)
		}
		if by, _ := segmentBound(pair, s, around, r.guess, true, 0, widest); by < e {
			e = by
		}
		if e <= 4*thick {
			return e
		}
	}
	// Along a segment much longer than its window is wide the faces seldom stay the same, so its halves go first.
	long := math.IsInf(e, 1) && !last && length > maxCellLength*(around+4*thick)
	if long {
		h := r.halves(s, depth, e)
		if h <= 8*thick {
			return h
		}
		e = min(e, h)
	}
	if math.IsInf(e, 1) || long {
		for _, room := range [4]float64{4, 16, 32, 64} {
			if room > 4 && room*thick > widest {
				break
			}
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
	return r.halves(s, depth, e)
}

// near is part for a reader with a goal.
func (r *creaseReader) near(s [2]r3.Vec, depth int, last bool) float64 {
	// The cheapest reading, and seldom beaten where it answers.
	e := coverBound(r.pair, s, r.around)
	if e <= r.goal {
		return e
	}
	if !r.many || r.parts >= maxCreaseParts-closeParts {
		by, thick := segmentBound(r.pair, s, r.around, r.guess, last, r.goal, 0)
		e = min(e, by)
		for _, room := range [2]float64{4, 16} {
			if e <= r.goal || r.many {
				break
			}
			e = min(e, cellBound(r.pair, s, r.around, room*thick))
		}
	}
	if e > r.goal && !last {
		return r.halves(s, depth, e)
	}
	return e
}

// closeBound times the coarsest facet bound near it is what a crease between equal curved faces is read down to, or the
// coarsest one of the operands.
const closeBound = 1.125

// sharesSheet reports that near the segment both operands hold what looks like one curved surface: a facet of each lies
// along the other's plane, and one of the two is known to be curved. It chooses how hard creaseBound tries and proves nothing.
func sharesSheet(pair [2]*cornerMesh, s [2]r3.Vec, around float64) bool {
	var near [2][]int
	curved := [2]map[int]bool{{}, {}}
	for k, m := range pair {
		for _, f := range m.nearSegment(s, around) {
			if on := m.surfaceOf(f); on.Plane == nil {
				near[k], curved[k][f] = append(near[k], f), on != (TrueSurface{})
			}
		}
	}
	if pair[0].spend(len(near[0]) * len(near[1])); pair[0].err != nil {
		return false
	}
	for _, f := range near[0] {
		n, at := pair[0].unitNormal(f), pair[0].bm.Verts[pair[0].bm.Tris[f][0]]
		for _, g := range near[1] {
			if !curved[0][f] && !curved[1][g] || math.Abs(n.Dot(pair[1].unitNormal(g))) < 0.999 {
				continue
			}
			by := 4 * (pair[0].bm.FacetBound[f] + pair[1].bm.FacetBound[g])
			if t := TriCorners(pair[1].bm, g); max(math.Abs(n.Dot(t[0].Sub(at))), math.Abs(n.Dot(t[1].Sub(at))), math.Abs(n.Dot(t[2].Sub(at)))) <= by {
				return true
			}
		}
	}
	return false
}

// coverBound bounds how far apart the held and the true boundary of a Union lie within around of the segment, where one
// operand fills the window up to a face and the other rises no higher. Take the lines along that face's normal. In the
// window all the held boundary lies between the lowest point of that face and the highest of either operand, and the true
// one leaves that slab by the facets' bounds at most. So each line passes from the solid out of it there, held and true
// (agent-docs/faceted-vertex-bounds-design.md §3.2.5).
func coverBound(pair [2]*cornerMesh, s [2]r3.Vec, around float64) float64 {
	if pair[0].op != OpUnion {
		return math.Inf(1)
	}
	e, ok := s[1].Sub(s[0]).Normalize()
	if !ok {
		return math.Inf(1)
	}
	best := math.Inf(1)
	for k, m := range pair {
		facets := m.nearSegment(s, around)
		if len(facets) == 0 {
			return 0
		}
		n := m.unitNormal(facets[0])
		if n == (r3.Vec{}) {
			continue
		}
		along, ok := e.Sub(n.Scale(e.Dot(n))).Normalize()
		if !ok || math.Abs(e.Dot(n)) > 0.999 {
			along, _ = n.Cross(r3.Vec{X: n.Y, Y: n.Z, Z: -n.X}).Normalize()
		}
		delta := m.bm.FacetBound[facets[0]]
		// A coarser facet in the slab read widens it, so it is read again.
		for range 4 {
			slab := slabAlong(pair, k, [3]r3.Vec{along, n.Cross(along), n}, s, around, delta)
			if slab.delta > delta {
				delta = slab.delta
				continue
			}
			best = min(best, slab.bound)
			break
		}
	}
	return best
}

// coverSlab is what slabAlong reads: the coarsest facet bound in the slab, and the bound, which holds if delta is no larger
// than the one asked for.
type coverSlab struct{ delta, bound float64 }

// slabAlong reads the slab of coverBound for pair[k]'s face, square to axes[2], with delta for the facets' bounds.
func slabAlong(pair [2]*cornerMesh, k int, axes [3]r3.Vec, s [2]r3.Vec, around, delta float64) coverSlab {
	none := coverSlab{delta, math.Inf(1)}
	mid := s[0].Add(s[1]).Scale(0.5)
	half, up := s[1].Sub(s[0]).Len()/2, axes[2]
	// The lines that meet the window are read from deep to high above it. A true point of a line comes from a held one no
	// farther than delta from it.
	deep := proofbound.AbsSumUpper(around, math.Abs(s[1].Sub(s[0]).Dot(up))/2, 8*delta)
	wide := proofbound.AbsSumUpper(around, delta)
	slack := 8 * cornerSlack * (largestCoordinate(mid) + half + deep)
	lowest, highest := math.Inf(1), math.Inf(-1)
	lo := r3.Vec{X: min(s[0].X, s[1].X), Y: min(s[0].Y, s[1].Y), Z: min(s[0].Z, s[1].Z)}
	hi := r3.Vec{X: max(s[0].X, s[1].X), Y: max(s[0].Y, s[1].Y), Z: max(s[0].Z, s[1].Z)}
	var found []int
	for side, x := range pair {
		// Only a facet with a point in the largest box clipped to below counts, and its grown box then meets that box.
		// The slab is deep and thin, so most facets within its depth of the segment lie outside it.
		x.reach = max(x.reach, 3*deep)
		most := proofbound.AbsSumUpper(max(wide, proofbound.AbsSumUpper(around, x.coarsest)), slack)
		within := newSlabBox(mid, axes, [3]float64{half + most, most, proofbound.AbsSumUpper(deep, x.coarsest, slack)})
		found = x.overlapsWithin(found[:0], growBox([2]r3.Vec{lo, hi}, 3*deep), within)
		for _, f := range found {
			if x.spend(rimCornerWork); x.err != nil {
				return none
			}
			tri := TriCorners(x.bm, f)
			for c := range tri {
				tri[c] = tri[c].Sub(mid)
			}
			if own := x.bm.FacetBound[f]; own > none.delta {
				// Its true piece may reach the lines from farther off than delta.
				if len(clipToBox(tri, axes, [3]float64{half + around + own + slack, around + own + slack, deep + own + slack})) > 0 {
					none.delta = own
				}
			}
			part := clipToBox(tri, axes, [3]float64{half + wide + slack, wide + slack, deep + slack})
			for _, v := range part {
				h := up.Dot(v)
				highest = max(highest, h)
				if side == k {
					lowest = min(lowest, h)
				}
			}
		}
	}
	if !(lowest <= highest) || none.delta > delta {
		return none
	}
	over, under := highest+2*delta+4*slack, lowest-2*delta-4*slack
	if !(max(over, -under) < deep-delta) || !pair[k].holds(mid.Add(up.Scale(under)), false) ||
		!pair[0].holds(mid.Add(up.Scale(over)), true) || !pair[1].holds(mid.Add(up.Scale(over)), true) {
		return none
	}
	return coverSlab{delta, proofbound.AbsSumUpper(highest-lowest, delta, 4*slack)}
}

// thickness is the coarsest facet bound of either operand near the segment.
func thickness(pair [2]*cornerMesh, s [2]r3.Vec, around float64) float64 {
	thick := 0.0
	for _, m := range pair {
		for _, f := range m.nearSegment(s, around) {
			thick = max(thick, m.bm.FacetBound[f])
		}
	}
	return thick
}

// witnessRooms times the witness reading of an edge is the widest window a last part of it is read in.
const witnessRooms = 4

// firstRooms are the windows of segmentBound that no last part is needed for, in leastRoom.
var firstRooms = [3]float64{4, 12, 2}

// leastRoom is the coarsest facet bound near the segment, or floor where that is more. Below floor the rounding of the
// planes over the operands' size hides which side a point lies on.
func leastRoom(pair [2]*cornerMesh, s [2]r3.Vec, around float64) (least, floor float64) {
	floor = 64 * cornerSlack * max(pair[0].size, pair[1].size, largestCoordinate(s[0]))
	return max(thickness(pair, s, around), floor), floor
}

// segmentBound is graphBound for a window around a segment. Where goal is not 0 it tries more windows before it takes a
// bound above that. Where widest is not 0, it tries only the windows a last part adds, and none wider than widest. Both
// operands must be measured.
func segmentBound(pair [2]*cornerMesh, s [2]r3.Vec, around, guess float64, last bool, goal, widest float64) (float64, float64) {
	if len(pair[0].nearSegment(s, around)) == 0 || len(pair[1].nearSegment(s, around)) == 0 {
		return 0, 0 // The boundaries do not come near one another here.
	}
	least, floor := leastRoom(pair, s, around)
	// The points that tell the inside from the outside lie farther than two facet bounds from every facet, so the smallest
	// window has room for them.
	best := math.Inf(1)
	own := min(guess, 16*least)
	guess = least
	rooms := []float64{firstRooms[0] * guess, firstRooms[1] * guess, firstRooms[2] * guess,
		36 * guess, 108 * guess, 7 * guess, 24 * guess, 2 * max(own, floor)}
	switch {
	case !last:
		rooms = rooms[:3] // Its halves see fewer faces.
	case widest > 0:
		rooms = slices.DeleteFunc(slices.Clone(rooms[3:]), func(room float64) bool { return room > widest })
	}
	enough := 4 * guess
	if goal > 0 {
		enough = goal
		rooms = append(slices.Clip(rooms), 2.5*guess, 3.3*guess)
	}
	for _, room := range rooms {
		// A move ends within the window it was read in.
		best = min(best, segmentWithin(pair, s, proofbound.AbsSumUpper(around, room), room, goal > 0))
		if best <= enough {
			break
		}
	}
	return best, least
}

// anyNear reports that nearSegment lists a facet, and stops at the first.
func (m *cornerMesh) anyNear(s [2]r3.Vec, reach float64) bool {
	found := m.overlaps(m.beside.found[:0], segmentBox(s, reach))
	m.beside.found = found
	if m.spend(scanWork(len(found))); m.err != nil {
		return false // The caller reads the refusal.
	}
	return slices.ContainsFunc(found, m.nearFacet(s, reach))
}

// segmentBox is the box of the segment s grown by reach.
func segmentBox(s [2]r3.Vec, reach float64) [2]r3.Vec {
	lo := r3.Vec{X: min(s[0].X, s[1].X), Y: min(s[0].Y, s[1].Y), Z: min(s[0].Z, s[1].Z)}
	hi := r3.Vec{X: max(s[0].X, s[1].X), Y: max(s[0].Y, s[1].Y), Z: max(s[0].Z, s[1].Z)}
	return growBox([2]r3.Vec{lo, hi}, reach)
}

// nearFacet tells whether a facet is not proven to stay farther than reach from the segment s.
func (m *cornerMesh) nearFacet(s [2]r3.Vec, reach float64) func(t int) bool {
	slack := cornerSlack * (largestCoordinate(s[0]) + largestCoordinate(s[1]))
	return func(t int) bool {
		return !(segTriApart(s, TriCorners(m.bm, t), m.unitNormal(t)) > proofbound.AbsSumUpper(reach, m.bm.FacetBound[t], slack))
	}
}

func (m *cornerMesh) nearSegment(s [2]r3.Vec, reach float64) []int {
	m.reach = max(m.reach, reach)
	if m.beside.s != s || !(reach <= m.beside.reach) {
		m.besideSegment(s, reach)
	}
	// Each reading of the remembered list is charged: an edge asks for it at many reaches. After a refusal it lists
	// nothing, which every caller's own look at the refusal covers.
	if m.spend(scanWork(len(m.beside.facets))); m.err != nil {
		return nil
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

// scanWork is what one pass over n remembered facets counts for: a comparison each, far less than the search that
// found them.
func scanWork(n int) int { return 1 + n/8 }

// segFacets lists the facets whose boxes come within reach of the segment s, each with a distance the two are proven to
// keep. The readings of one segment differ in their reach only.
type segFacets struct {
	s      [2]r3.Vec
	reach  float64
	facets []segFacet
	found  []int
	// before is the list of the reading before, which the next one of the same segment takes its distances from.
	before []segFacet
}

type segFacet struct {
	facet int
	apart float64
}

func (m *cornerMesh) besideSegment(s [2]r3.Vec, reach float64) {
	lo := r3.Vec{X: min(s[0].X, s[1].X), Y: min(s[0].Y, s[1].Y), Z: min(s[0].Z, s[1].Z)}
	hi := r3.Vec{X: max(s[0].X, s[1].X), Y: max(s[0].Y, s[1].Y), Z: max(s[0].Z, s[1].Z)}
	b := &m.beside
	// A wider reading of the same segment finds the facets of the last one again, in the same order among the new ones.
	// Their distances depend on the segment and the facet only.
	old := b.facets
	if b.s != s || math.IsInf(b.reach, -1) {
		old = nil
	}
	b.found = m.overlaps(b.found[:0], growBox([2]r3.Vec{lo, hi}, reach))
	b.s, b.reach, b.facets, b.before = s, reach, b.before[:0], b.facets
	for _, t := range b.found {
		if len(old) > 0 && old[0].facet == t {
			b.facets, old = append(b.facets, old[0]), old[1:]
			continue
		}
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
	planes []segPlane
	// readUnion and readCommon probe the window for union and common, which readsUnion and readsCommon ask on first use:
	// a reading that ends early asks for neither. Each is nil where its answer is held, false until it is asked.
	readUnion, readCommon func() bool
	union, common         bool
	// whole remembers options(true): segmentWithin asks for it in two of its modes.
	whole []segOption
}

type segPlane struct {
	normal r3.Vec
	// first is the normal of the face's first held facet, which normal is too unless a mean was asked for.
	first       r3.Vec
	face, facet int
	facets      []int // the face's held facets near the segment
	height      float64
	// over and under are how far the face's own held facets leave the plane out of the set and into it, and overAll and
	// underAll how far those of all the faces do.
	over, under, overAll, underAll float64
}

func segmentWithin(pair [2]*cornerMesh, s [2]r3.Vec, reach, room float64, mean bool) float64 {
	var sides [2]segSide
	var near [2][]int
	for k, m := range pair {
		without := m.op == OpUnion || m.op == OpCut && k == 1
		facets := m.nearSegment(s, reach)
		if len(facets) == 0 {
			return 0 // The boundaries do not come near one another here.
		}
		if m.spend(rimCornerWork + len(facets)); m.err != nil {
			return math.Inf(1)
		}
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
		m.segFaces(side, s, facets, mean)
		near[k] = facets
	}
	wide := proofbound.AbsSumUpper(s[1].Sub(s[0]).Len()/2, reach)
	// The shortcut does not know disjointBelow.
	if !pair[0].late && opposed(pair, sides, room) {
		return math.Inf(1)
	}
	for k, m := range pair {
		if m.segPlanes(&sides[k], s, reach, m.op == OpUnion || m.op == OpCut && k == 1, near[k]); m.err != nil {
			return math.Inf(1)
		}
	}
	// noFilm compares the planes of the moved solid of an operand the gap tolerance moved. A late bound counts from the
	// unmoved solid too, so it takes no such pair for one film (agent-docs/faceted-vertex-bounds-design.md §3.2.6).
	moved := pair[0].late && (pair[0].bm.DecidedBound != nil || pair[1].bm.DecidedBound != nil)
	bound := math.Inf(1)
	for _, mode := range [4][2]bool{{false, false}, {true, false}, {false, true}, {true, true}} {
		if !math.IsInf(bound, 1) {
			break // The faces' planes answered, and every normal says no more.
		}
		a, b := sides[0].options(mode[0], pair[0]), sides[1].options(mode[1], pair[0])
		if pair[0].err != nil || pair[1].err != nil {
			return math.Inf(1)
		}
		if len(a) == 0 || len(b) == 0 {
			continue
		}
		// A move read from the faces' planes ends within the window when it is no longer than room. One against every normal
		// also needs room for the operand's own bound around its end.
		most := room
		if mode[0] && !sides[0].readsCommon() || mode[1] && !sides[1].readsCommon() {
			most = room / 2
		}
		far := 0.0
	pairs:
		for _, x := range a {
			for _, y := range b {
				if pair[0].spend(rimCornerWork + len(x.moves) + len(y.moves)); pair[0].err != nil {
					return math.Inf(1)
				}
				if !moved && noFilm(pair, x.planes, y.planes) ||
					pair[0].late && disjointBelow(x.below, y.below, sides[0].delta+sides[1].delta, wide) {
					continue
				}
				move := shortestMoveWithin(x.moves, y.moves, most, pair[0].pay)
				if pair[0].err != nil {
					return math.Inf(1)
				}
				if far = max(far, move); far > most {
					break pairs // The longest one counts, and it does not end within the window.
				}
			}
		}
		if far <= most {
			bound = min(bound, far)
		}
	}
	return proofbound.AbsSumUpper(bound, cornerSlack*(largestCoordinate(s[0])+largestCoordinate(s[1])))
}

// pay is spend for a search that stops where it says no.
func (m *cornerMesh) pay(n int) bool {
	m.spend(n)
	return m.err == nil
}

type segOption struct {
	moves  []surfaceMove
	planes []segPlane
	below  []segPlane // planes a point of the set lies at most over above (disjointBelow)
}

// options lists the choices of moves that take a point out of the side: one against every plane or normal at once when
// whole, else one per plane of a side that is a union. It charges m for the normals it reads, and a refused charge
// gives no choice and leaves m.err set.
func (s *segSide) options(whole bool, m *cornerMesh) []segOption {
	if whole {
		if s.whole != nil {
			return s.whole
		}
		o := segOption{}
		if s.readsCommon() {
			// A point of the set is at most overAll above each plane, and one deeper than under below all of them is in it.
			for _, p := range s.planes {
				o.moves = append(o.moves, surfaceMove{p.normal, proofbound.AbsSumUpper(p.overAll, p.under, s.delta)})
				p.over = p.overAll
				o.below = append(o.below, p)
			}
		} else {
			// A curved patch may hold a normal of its own on every facet, so each is looked up, not searched for, and
			// charged as it is read. The first of equal normals keeps its place.
			seen := make(map[r3.Vec]struct{}, len(s.normals))
			for _, n := range s.normals {
				if m.spend(1); m.err != nil {
					return nil
				}
				if _, ok := seen[n]; !ok {
					seen[n] = struct{}{}
					o.moves = append(o.moves, surfaceMove{n, s.delta})
				}
			}
		}
		s.whole = []segOption{o}
		return s.whole
	}
	if !s.readsUnion() {
		return nil
	}
	var out []segOption
	for _, p := range s.planes {
		out = append(out, segOption{[]surfaceMove{{p.normal, proofbound.AbsSumUpper(p.over, p.underAll, s.delta)}}, []segPlane{p}, []segPlane{p}})
	}
	return out
}

func (s *segSide) readsUnion() bool {
	if s.readUnion != nil {
		s.union, s.readUnion = s.readUnion(), nil
	}
	return s.union
}

func (s *segSide) readsCommon() bool {
	if s.readCommon != nil {
		s.common, s.readCommon = s.readCommon(), nil
	}
	return s.common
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

// opposed proves that segmentWithin finds no bound for the sets a and b, from the normals alone: a face of each set lies in
// the window, and they face each other so squarely that no move of at most room leads out of both.
//
// Every choice of moves asks for one against the plane or the first facet of each of the two faces, n·x ≥ δ and m·x ≥ ε for
// their normals n and m, with δ and ε no less than the bounds of the two sides. So |x|·|n+m| ≥ (n+m)·x ≥ δ+ε for the move x.
// Only two faces held on one exact plane may need no move (noFilm).
func opposed(pair [2]*cornerMesh, sides [2]segSide, room float64) bool {
	least := (sides[0].delta + sides[1].delta) * (1 - 0x1p-20)
	apart := func(n, m r3.Vec) bool { return least > room*(n.Add(m).Len()+0x1p-40) }
	for _, a := range sides[0].planes {
		for _, b := range sides[1].planes {
			if !apart(a.normal, b.normal) || !apart(a.first, b.first) || !apart(a.normal, b.first) || !apart(a.first, b.normal) {
				continue
			}
			if s, t := pair[0].surfaceOf(a.facet), pair[1].surfaceOf(b.facet); s.Plane == nil || t.Plane == nil || !s.same(t) {
				return true
			}
		}
	}
	return false
}

// segFaces lists the true faces near the segment, each with a plane. Any plane serves a face: that of its first facet, or
// one square to its facets' mean normal. It lists none where they are more than maxHollowFaces.
func (m *cornerMesh) segFaces(side *segSide, s [2]r3.Vec, facets []int, mean bool) {
	if _, ok := s[1].Sub(s[0]).Normalize(); !ok {
		return
	}
	mid := s[0].Add(s[1]).Scale(0.5)
	index := map[int]int{}
	for i, f := range facets {
		face := m.bm.trueFace(f)
		k, ok := index[face]
		if !ok {
			if len(side.planes) == maxHollowFaces {
				side.planes = nil
				return
			}
			k = len(side.planes)
			index[face] = k
			n := side.normals[i]
			side.planes = append(side.planes, segPlane{normal: n, first: n, face: face, facet: f, height: n.Dot(TriCorners(m.bm, f)[0].Sub(mid))})
		}
		side.planes[k].facets = append(side.planes[k].facets, f)
	}
	for k := range side.planes {
		if f := &side.planes[k]; mean && len(f.facets) > 1 {
			sum := r3.Vec{}
			for i, g := range facets {
				if m.bm.trueFace(g) == f.face {
					sum = sum.Add(side.normals[i])
				}
			}
			if n, ok := sum.Normalize(); ok {
				f.normal, f.height = n, n.Dot(TriCorners(m.bm, f.facet)[0].Sub(mid))
			}
		}
	}
}

// segPlanes reads how the facets lie about the planes segFaces found, and whether the set is what the faces hold together
// or what any of them holds.
func (m *cornerMesh) segPlanes(side *segSide, s [2]r3.Vec, reach float64, without bool, facets []int) {
	if len(side.planes) == 0 {
		return
	}
	mid := s[0].Add(s[1]).Scale(0.5)
	e, ok := s[1].Sub(s[0]).Normalize()
	if !ok {
		return
	}
	half := s[1].Sub(s[0]).Len() / 2
	size := largestCoordinate(mid) + half + reach
	parts := make([][][]r3.Vec, len(side.planes))
	for k := range side.planes {
		for _, f := range side.planes[k].facets {
			tri := TriCorners(m.bm, f)
			for c := range tri {
				tri[c] = tri[c].Sub(mid)
				size = max(size, largestCoordinate(tri[c]))
			}
			parts[k] = append(parts[k], clipAlong(tri, e, half+reach+side.delta, reach+side.delta))
		}
	}
	// Every plane is read against every facet's part.
	if m.spend(len(side.planes) * len(facets)); m.err != nil {
		side.planes = nil
		return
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
	out, ok := moveDirection(asks, asks, math.Inf(1), m.pay)
	if !ok {
		return
	}
	// probe reports that the point 0.9·reach along way from the end of the segment that lies farther that way is farther
	// than past beyond every plane it is asked about, and in the set or outside it.
	probe := func(u r3.Vec, planes []segPlane, sign float64, past func(segPlane) float64, in bool, delta float64) bool {
		u = u.Scale(0.9 * reach).Add(e.Scale(math.Copysign(half, u.Dot(e))))
		for _, f := range planes {
			if sign*(f.normal.Dot(u)-f.height) <= past(f)+2*delta+slack {
				return false
			}
		}
		return m.holds(mid.Add(u), in == without)
	}
	// Past all the planes by more than each face's own height the set holds no boundary, and past one plane on its other
	// side by more than any face's height neither. One point then answers for each of these parts of the window.
	planes, delta := side.planes, side.delta
	side.readUnion = func() bool {
		union := probe(out, planes, 1, func(f segPlane) float64 { return f.over }, false, delta)
		for k, f := range planes {
			union = union && probe(f.normal.Scale(-1), planes[k:k+1], -1, func(f segPlane) float64 { return f.underAll }, true, delta)
		}
		return union
	}
	side.readCommon = func() bool {
		common := probe(out.Scale(-1), planes, -1, func(f segPlane) float64 { return f.under }, true, delta)
		for k, f := range planes {
			common = common && probe(f.normal, planes[k:k+1], 1, func(f segPlane) float64 { return f.overAll }, false, delta)
		}
		return common
	}
}

// clipAlong returns the corners of the part of t within length of the origin along e and within width across it.
func clipAlong(t [3]r3.Vec, e r3.Vec, length, width float64) []r3.Vec {
	u, v := squareTo(e)
	return clipToBox(t, [3]r3.Vec{e, u, v}, [3]float64{length, width, width})
}

// clipToBox returns the corners of the part of t in the box of these half sizes around the origin.
func clipToBox(t [3]r3.Vec, axes [3]r3.Vec, half [3]float64) []r3.Vec {
	var room [2][9]r3.Vec // each plane adds a corner at most
	part := append(room[0][:0], t[:]...)
	for turn := range 6 {
		out, limit := axes[turn/2], half[turn/2]
		if turn%2 == 1 {
			out = out.Scale(-1)
		}
		next := room[(turn+1)%2][:0]
		for i, p := range part {
			w := part[(i+1)%len(part)]
			a, b := out.Dot(p)-limit, out.Dot(w)-limit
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
		if m.bm.Unplaced == nil || len(m.bm.patches) == 0 {
			continue
		}
		// The scan of the patches is exact. After a refusal the pass ends with it (cornerMesh.err), whatever this says.
		if m.spend(len(m.bm.patches)); m.err != nil {
			return true
		}
		if meetsPatch(m.bm.patches, [2]r3.Vec{p.at, p.at}, reach) {
			return true
		}
	}
	return false
}

// meetsPatch reports that a window reaching reach around s meets a patch.
func meetsPatch(patches []SurfacePatch, s [2]r3.Vec, reach float64) bool {
	// Every edge scans all the patches, and nearly all of them lie far off: the gap of the boxes then answers, by plain
	// comparisons, before anything is copied or rounded upward.
	lo := r3.Vec{X: min(s[0].X, s[1].X), Y: min(s[0].Y, s[1].Y), Z: min(s[0].Z, s[1].Z)}
	hi := r3.Vec{X: max(s[0].X, s[1].X), Y: max(s[0].Y, s[1].Y), Z: max(s[0].Z, s[1].Z)}
	own := plainLargest(&s[0]) + plainLargest(&s[1])
	for i := range patches {
		p := &patches[i]
		size := own + plainLargest(&p.A) + plainLargest(&p.B)
		// No smaller than the sum rounded upward below: the last term covers the numbers too small for the factor to raise.
		most := (plainAbs(p.Radius) + plainAbs(p.Bound) + plainAbs(reach) + cornerSlack*size + 0x1p-1000) * (1 + 0x1p-40)
		gap := max(min(p.A.X, p.B.X)-hi.X, lo.X-max(p.A.X, p.B.X), min(p.A.Y, p.B.Y)-hi.Y, lo.Y-max(p.A.Y, p.B.Y),
			min(p.A.Z, p.B.Z)-hi.Z, lo.Z-max(p.A.Z, p.B.Z))
		if gap*(1-0x1p-50) > most {
			continue
		}
		by := proofbound.AbsSumUpper(p.Radius, p.Bound, reach, cornerSlack*size)
		if !segSegDistanceExceeds(s, [2]r3.Vec{p.A, p.B}, by) {
			return true
		}
	}
	return false
}

// plainLargest is largestCoordinate by comparisons.
func plainLargest(v *r3.Vec) float64 { return max(plainAbs(v.X), plainAbs(v.Y), plainAbs(v.Z)) }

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
// lies within the patch's bound of some held facet, and no farther from the patch than its radius. Past the work limit
// every facet takes the largest bound, which holds as well. Its only error is that of ctx, and it then changes nothing.
func (bm *BoolMesh) ApplyPatches(ctx context.Context, patches []SurfacePatch) error {
	return bm.applyPatches(ctx, patches, workLimit(ctx, maxAlongWork))
}

func (bm *BoolMesh) applyPatches(ctx context.Context, patches []SurfacePatch, charge func(int) error) error {
	if len(patches) == 0 {
		return ctx.Err()
	}
	m := &cornerMesh{ctx: ctx, bm: bm, charge: charge}
	raised, most := make([]float64, len(bm.FacetBound)), 0.0
	for _, p := range patches {
		most = max(most, p.Bound)
		if m.err != nil {
			continue
		}
		for _, f := range m.nearSegment([2]r3.Vec{p.A, p.B}, proofbound.AbsSumUpper(p.Radius, p.Bound)) {
			raised[f] = max(raised[f], p.Bound)
		}
	}
	if err := ctx.Err(); err != nil {
		return err
	}
	if m.err != nil {
		for f := range raised {
			raised[f] = max(raised[f], most)
		}
	}
	bm.RaiseFacets(func(f int) float64 { return raised[f] })
	bm.patches = append(bm.patches, patches...)
	return nil
}
