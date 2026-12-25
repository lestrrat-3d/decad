package meshbool

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// This file removes the cut points an operand mesh does not need
// (agent-docs/evaluator-design.md §9, "Cut points on flat patches"). The rim of a
// cut gets one wherever it crosses an edge between two facets of one flat piece,
// and each leaves long slivers that the next cut's rim crosses again, so a chain
// of cuts would grow its mesh with the square of its length.

const (
	// MinThinFacets is the least size of a mesh worth thinning, and thinGain the
	// least share of its facets, as one part in thinGain, that must go.
	MinThinFacets = 1024
	thinGain      = 8
	// maxThinRing is the most facets a cut point may have and still be removed.
	maxThinRing = 64
	// thinSteps is how far a corner may stand from its patch's plane, or a cut
	// point from its seam, in float steps of the mesh's largest coordinate. The
	// rounding of an earlier Boolean moves each by about one.
	thinSteps = 16
	// thinHeight is the least height a new facet may have, in the same steps.
	thinHeight = 1024
	// thinShare is the least ratio of a facet's bound to a lift charged to it.
	thinShare = 0x1p20
)

// thinWedge is one facet around a cut point: its index and its other two
// corners, in the facet's winding.
type thinWedge struct{ facet, a, b int }

// thinPatch is a run of consecutive wedges of one source face whose corners all
// lie near the plane through the cut point with the given unit normal.
type thinPatch struct {
	from, count int
	normal      r3.Vec
	// height bounds how far a corner lies from that plane.
	height float64
	// claim is the largest vertex bound of the wedges, and least the smallest
	// bound a wedge states: the largest of its three corners.
	claim, least float64
}

type thinner struct {
	verts []r3.Vec
	tris  [][3]int
	src   []*topo.Face
	// measured is ThinOperand's.
	measured func(facet int) bool
	// beta is each vertex's bound.
	beta []float64
	gone []bool
	// incident lists the facets around each vertex, removed ones included.
	incident [][]int
	// step is the float spacing at the mesh's largest coordinate.
	step float64
	ring []thinWedge
	// area and volume bound what the removals changed, lift how far they moved
	// any point of the surface, and removed counts facets.
	area, volume, lift float64
	removed            int
	// hubs marks the vertices the new facets share.
	hubs []bool
	// near holds a ring's vertices while linked reads a neighbour's facets.
	near map[int]bool
}

// ThinOperand returns m without each vertex whose facets make one flat patch of a
// source face, or two that meet along a straight seam through it. Such a vertex
// moves along the surface to a neighbour, which takes the remaining facets. The
// result states bounds against the same body: it charges the area and volume the
// moves changed. It shares no changed slice with m, and is m itself when m is
// small, when too few facets would go, when a new facet would cross another, or
// when m states no vertex bounds. Every vertex visit, every facet a visit
// reads and every entry the crossing scan reads charges budget one step.
//
// A vertex stays where a new facet would claim less than the ones it replaces, or
// where the move is not negligible beside that claim. A facet held exactly
// therefore keeps its vertices. measured, nil for no facet, names the facets of m
// whose distance from their surface a gate measures. A gate reads any other facet
// by its claim, so there a vertex also stays where the facets around it claim
// different bounds: none of the new ones then claims more than it replaces.
func ThinOperand(ctx context.Context, budget *proofbound.WorkBudget, m *topo.Mesh, measured func(facet int) bool) (*topo.Mesh, error) {
	if len(m.Triangles) < MinThinFacets || len(m.VertexBound) != len(m.Vertices) ||
		len(m.Source) != len(m.Triangles) || !m.SymDiffOK || m.ReplayFaceBounds != nil {
		return m, nil
	}
	t := &thinner{verts: m.Vertices, tris: make([][3]int, len(m.Triangles)), src: m.Source, beta: make([]float64, len(m.Vertices)),
		gone: make([]bool, len(m.Triangles)), incident: make([][]int, len(m.Vertices)), hubs: make([]bool, len(m.Vertices)), near: make(map[int]bool, maxThinRing), measured: measured}
	uses := make([]int, len(m.Vertices))
	for f, tri := range m.Triangles {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		t.tris[f] = tri
		for _, v := range tri {
			uses[v]++
		}
	}
	size := 0.0
	backing := make([]int, 3*len(m.Triangles))
	for v, n := range uses {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		p := m.Vertices[v]
		t.beta[v] = m.VertexBound[v]
		size = max(size, math.Abs(p.X), math.Abs(p.Y), math.Abs(p.Z))
		t.incident[v], backing = backing[:0:n], backing[n:]
	}
	for f, tri := range m.Triangles {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		for _, v := range tri {
			t.incident[v] = append(t.incident[v], f)
		}
	}
	t.step = proofbound.UlpOf(size)
	// A removal can free the vertex beside it.
	for again := true; again; {
		again = false
		for v := range m.Vertices {
			if v%256 == 0 {
				if err := ctx.Err(); err != nil {
					return nil, err
				}
			}
			ok, err := t.remove(budget, v)
			if err != nil {
				return nil, err
			}
			again = again || ok
		}
	}
	if t.removed*thinGain < len(m.Triangles) {
		return m, nil
	}
	out, moved, err := t.mesh(budget, m)
	if err != nil {
		return nil, err
	}
	// A patch may close on another sheet that stood within the patch's height.
	folds, err := thinnedFolds(ctx, budget, HeldRounding{Verts: out.Vertices, Tris: out.Triangles, Moved: moved})
	if err != nil {
		return nil, err
	}
	if folds {
		return m, nil
	}
	return out, nil
}

// thinnedFolds reports whether a facet with a moved corner has collapsed or
// meets another facet of h improperly. The scan charges a facet's box and a grid
// candidate only to a budget with a record limit, and what it keeps only as
// records, so here a record is a step as well.
func thinnedFolds(ctx context.Context, budget *proofbound.WorkBudget, h HeldRounding) (bool, error) {
	metered := *budget
	metered.ReserveFn = func(n uint64) error {
		if err := budget.Reserve(n); err != nil {
			return err
		}
		_, err := budget.StepN(n)
		return err
	}
	h.Movable = make([]bool, len(h.Verts))
	return HasHeldFoldReplay(ctx, h, &metered)
}

// remove removes vertex v if it can go, and reports whether it did.
func (t *thinner) remove(budget *proofbound.WorkBudget, v int) (bool, error) {
	if err := budget.Step(); err != nil {
		return false, err
	}
	if len(t.incident[v]) == 0 {
		return false, nil
	}
	if ok, err := t.readRing(budget, v); err != nil || !ok {
		return false, err
	}
	n := len(t.ring)
	first, ok, err := t.patch(budget, v, 0, n)
	if err != nil || !ok {
		return false, err
	}
	patches := []thinPatch{first}
	if first.count < n {
		// The best wedge may have been one whose patch runs past the ring's start.
		if first, ok, err = t.patch(budget, v, first.from+first.count, n); err != nil || !ok {
			return false, err
		}
		patches[0] = first
	}
	var seam [2]int
	if first.count < n {
		second, ok, err := t.patch(budget, v, first.from+first.count, n-first.count)
		if err != nil {
			return false, err
		}
		if !ok || first.count+second.count != n {
			return false, nil
		}
		patches = append(patches, second)
		seam = [2]int{t.ring[first.from%n].a, t.ring[second.from%n].a}
		if !t.straight(v, seam, patches) {
			return false, nil
		}
	}
	hub, best := -1, thinHeight*t.step
	try := func(u int) error {
		if _, err := budget.StepN(uint64(n)); err != nil {
			return err
		}
		h := t.leastHeight(u, patches)
		if !(h > best) {
			return nil
		}
		ok, err := t.linked(budget, u)
		if ok {
			hub, best = u, h
		}
		return err
	}
	if len(patches) == 2 {
		for _, u := range seam {
			if err := try(u); err != nil {
				return false, err
			}
		}
	} else {
		for i := range n {
			if err := try(t.ring[i].a); err != nil {
				return false, err
			}
		}
	}
	if hub < 0 {
		return false, nil
	}
	// The move reads each wedge three times.
	if _, err := budget.StepN(uint64(3 * n)); err != nil {
		return false, err
	}
	t.move(v, hub, patches)
	return true, nil
}

// readRing sets t.ring to the wedges around v in order. It reports false unless
// they make one closed fan of a size that can be thinned. Each of
// v's facets charges budget one step, and so does each wedge made and each one read
// to order the ring.
func (t *thinner) readRing(budget *proofbound.WorkBudget, v int) (bool, error) {
	live := t.incident[v][:0]
	for _, f := range t.incident[v] {
		if err := budget.Step(); err != nil {
			return false, err
		}
		if !t.gone[f] {
			live = append(live, f)
		}
	}
	t.incident[v] = live
	if len(live) < 3 || len(live) > maxThinRing {
		return false, nil
	}
	if _, err := budget.StepN(uint64(len(live))); err != nil {
		return false, err
	}
	t.ring = t.ring[:0]
	for _, f := range live {
		tri := t.tris[f]
		for k := range 3 {
			if tri[k] == v {
				t.ring = append(t.ring, thinWedge{f, tri[(k+1)%3], tri[(k+2)%3]})
			}
		}
	}
	for i := 0; i+1 < len(t.ring); i++ {
		j := i + 1
		for j < len(t.ring) && t.ring[j].a != t.ring[i].b {
			j++
		}
		if _, err := budget.StepN(uint64(j - i)); err != nil {
			return false, err
		}
		if j == len(t.ring) {
			return false, nil
		}
		t.ring[i+1], t.ring[j] = t.ring[j], t.ring[i+1]
	}
	return len(t.ring) == len(live) && t.ring[len(t.ring)-1].b == t.ring[0].a, nil
}

// patch grows a patch from the tallest of the count wedges at from on, in both
// directions within them. It reports false for an unmeasured patch whose
// wedges claim different bounds. Each wedge read charges budget one step.
func (t *thinner) patch(budget *proofbound.WorkBudget, v, from, count int) (thinPatch, bool, error) {
	// The search for the tallest reads each wedge, and the growth each once more
	// but for one that stops it at either end.
	if _, err := budget.StepN(uint64(2*count + 2)); err != nil {
		return thinPatch{}, false, err
	}
	n, p := len(t.ring), t.verts[v]
	best, tall := -1, thinHeight*t.step
	var normal r3.Vec
	for i := from; i < from+count; i++ {
		w := t.ring[i%n]
		if x, h := facetHeight(p, t.verts[w.a], t.verts[w.b]); h > tall {
			best, tall, normal = i, h, x
		}
	}
	if best < 0 {
		return thinPatch{}, false, nil
	}
	out := thinPatch{from: best, normal: normal.Scale(1 / normal.Len())}
	src := t.src[t.ring[best%n].facet]
	add := func(i int) bool {
		w := t.ring[i%n]
		if t.src[w.facet] != src {
			return false
		}
		a, b := t.verts[w.a], t.verts[w.b]
		h := max(offPlane(out.normal, a, p), offPlane(out.normal, b, p))
		// A wedge turned against the patch would fold it.
		if h > thinSteps*t.step || !(a.Sub(p).Cross(b.Sub(p)).Dot(out.normal) > 0) {
			return false
		}
		out.count++
		out.height = max(out.height, h)
		claim := max(t.beta[v], t.beta[w.a], t.beta[w.b])
		if out.count == 1 {
			out.least = claim
		}
		out.claim, out.least = max(out.claim, claim), min(out.least, claim)
		return true
	}
	if !add(best) {
		return thinPatch{}, false, nil
	}
	for hi := best + 1; hi < from+count; hi++ {
		if !add(hi) {
			break
		}
	}
	for out.count < count && out.from > from && add(out.from-1) {
		out.from--
	}
	if out.claim-out.least > out.least/thinShare && (t.measured == nil || !t.measured(t.ring[best%n].facet)) {
		return thinPatch{}, false, nil
	}
	return out, true, nil
}

// facetHeight returns the cross product of a facet's edges and its height over
// its longest edge.
func facetHeight(a, b, c r3.Vec) (r3.Vec, float64) {
	u, v := b.Sub(a), c.Sub(a)
	x := u.Cross(v)
	return x, x.Len() / max(u.Len(), v.Len(), c.Sub(b).Len())
}

// offPlane bounds how far q lies from the plane through p with normal n, which
// is within 2^-50 of a unit vector. The rounded difference, products and sums and
// n's own length lose under 2^-49 of the terms.
func offPlane(n, q, p r3.Vec) float64 {
	d := q.Sub(p)
	return proofbound.AbsSumUpper(d.Dot(n), 0x1p-49*(math.Abs(d.X)+math.Abs(d.Y)+math.Abs(d.Z)))
}

// straight reports whether v lies between the ends of the seam, on it but for a
// few float steps, and adds that distance to the patches' heights.
func (t *thinner) straight(v int, seam [2]int, patches []thinPatch) bool {
	if seam[0] == seam[1] {
		return false
	}
	p, a, b := t.verts[v], t.verts[seam[0]], t.verts[seam[1]]
	d, e := b.Sub(a), p.Sub(a)
	if along := e.Dot(d); !(along > 0) || !(along < d.Dot(d)) {
		return false
	}
	off := proofbound.AbsSumUpper(d.Cross(e).Len()/d.Len(), 0x1p-48*d.Len())
	if off > thinSteps*t.step {
		return false
	}
	for i := range patches {
		patches[i].height = proofbound.AbsSumUpper(patches[i].height, off)
	}
	return true
}

// newFacets calls f with each wedge that keeps a facet when u takes the fan, and
// its patch, until f returns false.
func (t *thinner) newFacets(u int, patches []thinPatch, f func(w thinWedge, p *thinPatch) bool) bool {
	for i := range patches {
		p := &patches[i]
		for k := p.from; k < p.from+p.count; k++ {
			w := t.ring[k%len(t.ring)]
			if w.a != u && w.b != u && !f(w, p) {
				return false
			}
		}
	}
	return true
}

// lift bounds how far the surface moves when a patch's fan is replaced. Both
// fans lie within height of the patch's plane and cover the same part of it, but
// for a strip along the seam no wider than height.
func (p *thinPatch) lift() float64 { return proofbound.ProductUpper(4, p.height) }

// leastHeight returns the least height of the facets u would take, or zero when
// one turns over or its corners claim less than the facets it replaces did, by
// more than a lift may add.
func (t *thinner) leastHeight(u int, patches []thinPatch) float64 {
	least := math.Inf(1)
	if !t.newFacets(u, patches, func(w thinWedge, p *thinPatch) bool {
		x, h := facetHeight(t.verts[u], t.verts[w.a], t.verts[w.b])
		claim := max(t.beta[u], t.beta[w.a], t.beta[w.b])
		if !(x.Dot(p.normal) > 0) || p.claim-claim > claim/thinShare || claim < thinShare*p.lift() {
			return false
		}
		least = min(least, h)
		return true
	}) || math.IsInf(least, 1) {
		return 0
	}
	return least
}

// linked reports whether u shares only its two neighbours in the ring with the
// removed vertex, so that the move joins no two sheets of the surface. It reads
// each of u's facets once and charges budget one step for it.
func (t *thinner) linked(budget *proofbound.WorkBudget, u int) (bool, error) {
	if _, err := budget.StepN(uint64(len(t.near) + len(t.ring))); err != nil {
		return false, err
	}
	clear(t.near)
	for _, w := range t.ring {
		if w.a != u {
			t.near[w.a] = false
		}
	}
	shared := 0
	for _, f := range t.incident[u] {
		if err := budget.Step(); err != nil {
			return false, err
		}
		if t.gone[f] {
			continue
		}
		for _, c := range t.tris[f] {
			if seen, ring := t.near[c]; ring && !seen {
				t.near[c] = true
				shared++
			}
		}
	}
	return shared == 2, nil
}

// move gives v's facets to u and charges the change. With h the patch's height,
// a triangle whose corners stand within h of a plane has at most h times two of
// its sides more area than its shadow on it, and the shadows of both fans agree
// but for the seam's strip. The volume between the fans is the tetrahedra on v
// and each new facet. One lies in a slab 2h wide and its shadow is at most half
// its surface, so its volume is at most h times that surface.
func (t *thinner) move(v, u int, patches []thinPatch) {
	at := t.verts
	area := func(a, b, c int) float64 { return proofbound.PerturbedTriangleAreaUpper(at[a], at[b], at[c], 0) }
	length := func(a, b int) float64 { return proofbound.DvLenUpper(proofbound.HeldDelta(at[b], at[a])) }
	for i := range patches {
		p, lift, around := &patches[i], patches[i].lift(), 0.0
		for k := p.from; k < p.from+p.count; k++ {
			w := t.ring[k%len(t.ring)]
			around = proofbound.AbsSumUpper(around, length(v, w.a), length(v, w.b), length(u, w.a), length(u, w.b))
		}
		t.lift = proofbound.AbsSumUpper(t.lift, lift)
		t.area = proofbound.AbsSumUpper(t.area, proofbound.ProductUpper(p.height, around))
		t.newFacets(u, patches[i:i+1], func(w thinWedge, _ *thinPatch) bool {
			surface := proofbound.AbsSumUpper(area(v, w.a, w.b), area(u, w.a, w.b), area(v, u, w.a), area(v, u, w.b))
			t.volume = proofbound.AbsSumUpper(t.volume, proofbound.ProductUpper(p.height, surface))
			// The corner that gives the facet its bound takes the lift, unless it
			// already claims that much more than the old facets.
			top := u
			for _, c := range [2]int{w.a, w.b} {
				if t.beta[c] > t.beta[top] {
					top = c
				}
			}
			t.beta[top] = max(t.beta[top], proofbound.AbsSumUpper(p.claim, lift))
			t.tris[w.facet] = [3]int{u, w.a, w.b}
			t.incident[u] = append(t.incident[u], w.facet)
			return true
		})
	}
	for _, w := range t.ring {
		if w.a == u || w.b == u {
			t.gone[w.facet] = true
			t.removed++
		}
	}
	t.incident[v] = nil
	t.hubs[u] = true
}

// mesh returns the thinned copy of m and marks its hubs. Each vertex and facet
// of m charges budget one step.
func (t *thinner) mesh(budget *proofbound.WorkBudget, m *topo.Mesh) (*topo.Mesh, []bool, error) {
	out := &topo.Mesh{Bound: 0, CoordBound: m.CoordBound, SymDiffOK: true, BoundaryOK: m.BoundaryOK,
		VolSymDiff: proofbound.AbsSumUpper(m.VolSymDiff, t.volume), AreaSlack: proofbound.AbsSumUpper(m.AreaSlack, t.area),
		FaceBound: make(map[*topo.Face]float64, len(m.FaceBound))}
	remap := make([]int, len(m.Vertices))
	for i := range remap {
		if err := budget.Step(); err != nil {
			return nil, nil, err
		}
		remap[i] = -1
	}
	var moved []bool
	for f, tri := range t.tris {
		if err := budget.Step(); err != nil {
			return nil, nil, err
		}
		if t.gone[f] {
			continue
		}
		face := t.src[f]
		for k, v := range tri {
			if remap[v] < 0 {
				remap[v] = len(out.Vertices)
				out.Vertices = append(out.Vertices, t.verts[v])
				out.VertexBound = append(out.VertexBound, t.beta[v])
				moved = append(moved, t.hubs[v])
				out.Bound = max(out.Bound, t.beta[v])
			}
			tri[k] = remap[v]
			out.FaceBound[face] = max(out.FaceBound[face], t.beta[v])
		}
		out.Triangles = append(out.Triangles, tri)
		out.Source = append(out.Source, face)
	}
	out.Located = m.Located.Of(m.Vertices, m.Triangles, m.VolSymDiff).Moved(out.Vertices, out.Triangles, out.VolSymDiff, t.volume)
	out.ThinMove = t.lift
	return out, moved, nil
}

// OneShell reports whether the facets of m make one piece: every facet reaches every other across edges that two
// facets share, read by the positions of their ends. A mesh of several closed parts is not one. Each facet charges
// budget four steps.
func OneShell(budget *proofbound.WorkBudget, m *topo.Mesh) (bool, error) {
	if len(m.Triangles) == 0 {
		return false, nil
	}
	parent := make([]int, len(m.Triangles))
	find := func(i int) int {
		for parent[i] != i {
			parent[i] = parent[parent[i]]
			i = parent[i]
		}
		return i
	}
	pieces := len(m.Triangles)
	first := make(map[[2]r3.Vec]int, 3*len(m.Triangles)/2)
	for f, tri := range m.Triangles {
		if _, err := budget.StepN(4); err != nil {
			return false, err
		}
		parent[f] = f
		for k := range 3 {
			a, b := m.Vertices[tri[k]], m.Vertices[tri[(k+1)%3]]
			if b.X < a.X || b.X == a.X && (b.Y < a.Y || b.Y == a.Y && b.Z < a.Z) {
				a, b = b, a
			}
			g, seen := first[[2]r3.Vec{a, b}]
			if !seen {
				first[[2]r3.Vec{a, b}] = f
				continue
			}
			if x, y := find(f), find(g); x != y {
				parent[x] = y
				pieces--
			}
		}
	}
	return pieces == 1, nil
}
