package retainedblend

import (
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// The windows of a sphere chain (agent-docs/modify-design.md Part E §4.11, D6.2-D6.4): each curved face the chain
// blends, the base sphere and every cylinder wall, is cut out of a window, a chain of planes a margin outside its
// contact curve, by exact linear clips of its held facets; a band of triangles then joins the held cut ring to the
// exact ring of contact points.

// sidePlane is a plane n·(x − o) = 0. A window side's plane is negative on the window's inside, toward the chain's
// edge; a sector plane is positive past its corner in station order.
type sidePlane struct{ n, o r3.Vec }

func (p sidePlane) at(x r3.Vec) float64 { return p.n.Dot(x.Sub(p.o)) }

// near reports whether x lies within clipTol of the plane.
func (p sidePlane) near(x r3.Vec) bool { return math.Abs(p.at(x)) <= clipTol*p.n.Len() }

// chainWindow is a window on one curved face: its corners in station order, the side plane between each two
// consecutive corners and the sector plane through each corner. A closed window (the base's) has one side per
// corner, the last joining the last corner to the first; an open window (a cylinder wall's) has one side fewer, and
// its two end corners lie on the face's boundary, on the junctions' seams.
type chainWindow struct {
	face    int
	corners []r3.Vec
	sides   []sidePlane
	sectors []sidePlane
	closed  bool
	// inner holds, per corner, the contact point of its station: the window's inside, for the nearest-corner
	// lookup and the orientation.
	inner []r3.Vec
	// ends are the vertices of an open window's end corners, made once per junction and shared with the plane
	// wall's loop.
	ends [2]int
	// leftIn is set when the inside lies to the left of the corners' order, seen from outside the solid.
	leftIn bool
	// centre, axis and cylinder are the surface's: directions from them key the sector search.
	centre, axis r3.Vec
	cylinder     bool
	keys         []r3.Vec
	// cpos holds each corner's position among the stations: the band zips the cut ring against the exact one by it.
	cpos []float64
	// hasClose is set for a wall window that an end plane shuts: side close is that plane, from the corner beyond
	// T2 ∩ G on G ∩ wall to the end corner closeV, the held corner vertex V_e, which is the window's end on the
	// face's boundary. onClose holds the face's other held boundary vertices on the plane, along G ∩ wall beyond
	// V_e: they lie outside the window, and an edge from V_e out of it leaves it at V_e. closing collects, once the
	// face is clipped, the cut ring's vertices on the closing side, from V_e (not included) toward the corner.
	hasClose bool
	close    int
	closeV   int
	onClose  map[int]bool
	closing  []int
}

// stationPos maps a position along the window, side index plus the fraction along it, to a position among the
// stations.
func (win *chainWindow) stationPos(p float64) float64 {
	g := math.Floor(p)
	f := p - g
	k := int(g)
	n := len(win.cpos)
	a := win.cpos[((k%n)+n)%n]
	b := a
	switch {
	case k+1 < n:
		b = win.cpos[k+1]
	case win.closed:
		b = win.cpos[(k+1)%n] + float64(win.span())
	}
	if k >= n {
		return win.cpos[n-1]
	}
	return a + f*(b-a)
}

// span is the number of sides.
func (win *chainWindow) span() int { return len(win.sides) }

// side and sector wrap a closed window's indices.
func (win *chainWindow) side(g int) sidePlane {
	m := win.span()
	return win.sides[((g%m)+m)%m]
}

func (win *chainWindow) sector(c int) sidePlane {
	n := len(win.sectors)
	return win.sectors[((c%n)+n)%n]
}

// sectorOf is the side whose sector holds p: between the sector planes of its two corners. An open window's
// first and last sides also hold what lies before its first corner and past its last. It searches the sides
// beside the corner whose station's direction from the surface's centre or axis lies nearest p's, then every side,
// and is false when none holds it.
func (win *chainWindow) sectorOf(p r3.Vec) (int, bool) {
	key := win.dirOf(p)
	nearest, best := 0, math.Inf(1)
	for c, q := range win.keys {
		if d := q.Sub(key).Len(); d < best {
			nearest, best = c, d
		}
	}
	m := win.span()
	for d := range 4 {
		for _, g := range []int{nearest - 1 - d, nearest + d} {
			if !win.closed && (g < 0 || g >= m) {
				continue
			}
			if win.holds(g, p) {
				return ((g % m) + m) % m, true
			}
		}
	}
	for g := range m {
		if win.holds(g, p) {
			return g, true
		}
	}
	return 0, false
}

// dirOf is p's unit direction from the surface's centre, or from its axis on a cylinder.
func (win *chainWindow) dirOf(p r3.Vec) r3.Vec {
	d := p.Sub(win.centre)
	if win.cylinder {
		d = d.Sub(win.axis.Scale(d.Dot(win.axis)))
	}
	u, _ := d.Normalize()
	return u
}

// setInner sets the window's contact points and their directions for the sector search.
func (win *chainWindow) setInner(inner []r3.Vec) {
	win.inner = inner
	win.keys = make([]r3.Vec, len(inner))
	for i, q := range inner {
		win.keys[i] = win.dirOf(q)
	}
}

// holds reports whether side g's sector holds p.
func (win *chainWindow) holds(g int, p r3.Vec) bool {
	m := win.span()
	after := win.sector(g).at(p) >= 0
	before := win.sector(g+1).at(p) < 0
	if !win.closed {
		after = after || g == 0
		before = before || g == m-1
	}
	return after && before
}

// inside decides whether p lies inside the window. The second result is false when p lies within clipTol of the side its
// sector reads, or near a sector plane where the two sides there disagree: a cut there would make a piece of nearly
// zero size, and the window must move (D6.2). The third is false when no sector holds p.
func (win *chainWindow) inside(p r3.Vec) (bool, bool, bool) {
	g, ok := win.sectorOf(p)
	if !ok {
		return false, true, false
	}
	s := win.side(g)
	in, clean := s.at(p) < 0, !s.near(p)
	m := win.span()
	// Near a sector plane the side beyond it must read p the same way.
	for _, c := range []int{g, g + 1} {
		if !win.sector(c).near(p) {
			continue
		}
		other := g + 1
		if c == g {
			other = g - 1
		}
		if !win.closed && (other < 0 || other >= m) {
			continue
		}
		o := win.side(other)
		if (o.at(p) < 0) != in || o.near(p) {
			clean = false
		}
	}
	return in, clean, true
}

// windowCrossing is a held edge's crossing of a window side: its parameter along the edge, its position along the
// window (side index plus the fraction along the side), and its vertex once made.
type windowCrossing struct {
	t, pos float64
	side   int
	at     r3.Vec
	idx    int
}

// edgeCrossings lists the crossings of segment pa → pb with the window's sides, ordered along the segment. A
// crossing of side g counts only where side g's sector holds it (D6.3).
//
// skip is a side not to read (an end plane an edge's end lies on), or −1.
func (win *chainWindow) edgeCrossings(pa, pb r3.Vec, ga, gb, skip int) []windowCrossing {
	m := win.span()
	lo, hi := min(ga, gb), max(ga, gb)
	var gs []int
	if win.closed && hi-lo > m/2 {
		// The segment's ends sit on either side of the window's first corner.
		for g := hi - 1; g <= lo+m+1; g++ {
			gs = append(gs, ((g%m)+m)%m)
		}
	} else {
		for g := lo - 1; g <= hi+1; g++ {
			if win.closed {
				gs = append(gs, ((g%m)+m)%m)
				continue
			}
			if g >= 0 && g < m {
				gs = append(gs, g)
			}
		}
	}
	slices.Sort(gs)
	gs = slices.Compact(gs)
	var out []windowCrossing
	for _, g := range gs {
		if g == skip {
			continue
		}
		s := win.side(g)
		sa, sb := s.at(pa), s.at(pb)
		if !(sa < 0 && sb > 0) && !(sa > 0 && sb < 0) {
			continue
		}
		t := sa / (sa - sb)
		x := pa.Add(pb.Sub(pa).Scale(t))
		if !win.holds(g, x) {
			continue
		}
		q0, q1 := win.corners[g], win.corners[(g+1)%len(win.corners)]
		d := q1.Sub(q0)
		frac := min(max(x.Sub(q0).Dot(d)/d.Dot(d), 0), math.Nextafter(1, 0))
		out = append(out, windowCrossing{t: t, pos: float64(g) + frac, side: g, at: x, idx: -1})
	}
	slices.SortFunc(out, func(a, b windowCrossing) int {
		switch {
		case a.t < b.t:
			return -1
		case a.t > b.t:
			return 1
		}
		return a.side - b.side
	})
	return out
}

// cornerIn is the point where corner c's line, the meeting of the two side planes at it, meets the plane of the
// facet with vertices a, b, d. ok is false when the line nearly lies along the facet's plane.
func (win *chainWindow) cornerIn(c int, a, b, d r3.Vec) (r3.Vec, bool) {
	q := win.corners[c]
	if !win.closed && (c == 0 || c == len(win.corners)-1) {
		return q, true
	}
	dir := win.side(c - 1).n.Cross(win.side(c).n)
	nu := b.Sub(a).Cross(d.Sub(a))
	den := nu.Dot(dir)
	if !(math.Abs(den) > minSine*nu.Len()*dir.Len()) {
		return r3.Vec{}, false
	}
	return q.Add(dir.Scale(nu.Dot(a.Sub(q)) / den)), true
}

// facetFrame is a facet's own plane frame: its points' coordinates along two axes normal to its winding normal, so
// the facet runs counter-clockwise in it.
type facetFrame struct{ o, u, v r3.Vec }

func newFacetFrame(a, b, c r3.Vec) (facetFrame, bool) {
	n, ok := b.Sub(a).Cross(c.Sub(a)).Normalize()
	if !ok {
		return facetFrame{}, false
	}
	u, ok := perpendicular(n)
	if !ok {
		return facetFrame{}, false
	}
	return facetFrame{o: a, u: u, v: n.Cross(u)}, true
}

func (f facetFrame) at(p r3.Vec) pt2 {
	q := p.Sub(f.o)
	return pt2{q.Dot(f.u), q.Dot(f.v)}
}

// windowClip is one face's clip in progress.
type windowClip struct {
	w     *work
	win   *chainWindow
	slack float64
	// inside holds each read vertex's side; edges each held edge's crossings.
	inside map[int]bool
	edges  map[undirected][]windowCrossing
	// bySide holds the vertices of the crossings made on each side, for merging close crossings.
	bySide map[int][]int
	// corner holds each interior corner's vertex and the facet it lies in.
	corner      map[int]int
	cornerFacet map[int]int
	// boundary holds the face's boundary edges, on which an open window's end crossings sit.
	boundary map[undirected]bool
	// arcs holds, per entry crossing's vertex, the window's run inside one facet to the next exit.
	arcs map[int][]int
	pos  map[int]float64
}

// errWindow refuses a window whose margin cannot be proven or that no held vertex clears (D7 row 21).
func errWindow(face int) error {
	return fmt.Errorf("%w: the sphere chain's window on face %d leaves no margin", decaderr.ErrUnsupported, face)
}

// errReach refuses a rewrite that another face or boundary comes within reach of (D7 row 22).
func errReach() error {
	return fmt.Errorf("%w: another face of the body comes within the sphere chain's reach", decaderr.ErrUnsupported)
}

// errWindowMoves is the clearance failure that makes the caller move the window's corners and try again.
var errWindowMoves = fmt.Errorf("%w: the sphere chain's window runs through a held vertex", decaderr.ErrUnsupported)

// windowFacets lists the face's facets whose box meets the window's box grown by grow: only they can cross the
// window or lie inside it.
func (w *work) windowFacets(facets []int, win *chainWindow, extra []r3.Vec, grow float64) []int {
	pts := append(slices.Clone(win.corners), extra...)
	box := facetBox{lo: pts[0], hi: pts[0]}
	for _, p := range pts[1:] {
		box = box.join(facetBox{lo: p, hi: p})
	}
	g := r3.Vec{X: grow, Y: grow, Z: grow}
	box = facetBox{lo: box.lo.Sub(g), hi: box.hi.Add(g)}
	var out []int
	for _, t := range facets {
		if boxOf(w.verts, w.fp.Tris[t]).meets(box) {
			out = append(out, t)
		}
	}
	return out
}

// checkClear reports whether every held vertex of facets clears the window's sides and sector meetings, and every
// interior corner clears the held edges of the facet it falls in, by clipTol (D6.2's held-vertex clearance). It
// returns errWindowMoves when either fails, and errWindow when a vertex near the window has no sector.
func (w *work) checkClear(win *chainWindow, facets []int, reach float64) error {
	seen := map[int]struct{}{}
	for _, t := range facets {
		for _, v := range w.fp.Tris[t] {
			if _, ok := seen[v]; ok {
				continue
			}
			seen[v] = struct{}{}
			if win.hasClose && (v == win.closeV || win.onClose[v]) {
				// On the end plane by the tags: the end corner, or the boundary beyond it.
				continue
			}
			_, clean, found := win.inside(w.verts[v])
			if !found {
				if win.distance(w.verts[v]) <= reach {
					return errWindow(win.face)
				}
				continue
			}
			if !clean {
				return errWindowMoves
			}
		}
	}
	last := len(win.corners)
	first := 0
	if !win.closed {
		first, last = 1, len(win.corners)-1
	}
	for c := first; c < last; c++ {
		q := win.corners[c]
		for _, t := range facets {
			tri := w.fp.Tris[t]
			a, b, d := w.verts[tri[0]], w.verts[tri[1]], w.verts[tri[2]]
			bx := boxOf(w.verts, tri)
			pad := r3.Vec{X: reach, Y: reach, Z: reach}
			if !(facetBox{lo: q.Sub(pad), hi: q.Add(pad)}).meets(bx) {
				continue
			}
			x, ok := win.cornerIn(c, a, b, d)
			if !ok {
				return errWindowMoves
			}
			fr, ok := newFacetFrame(a, b, d)
			if !ok {
				continue
			}
			p, pa, pb, pd := fr.at(x), fr.at(a), fr.at(b), fr.at(d)
			if pointSegment2(p, pa, pb) <= clipTol || pointSegment2(p, pb, pd) <= clipTol ||
				pointSegment2(p, pd, pa) <= clipTol {
				return errWindowMoves
			}
		}
	}
	return nil
}

// distance is p's distance from the nearest window corner.
func (win *chainWindow) distance(p r3.Vec) float64 {
	best := math.Inf(1)
	for _, q := range win.corners {
		best = min(best, q.Sub(p).Len())
	}
	return best
}

// clipByWindow cuts the window out of facets, facets of face win.face, generalizing saddleFillet.clipShaft and
// traceFacet from a convex polygon to a chain of planes (D6.3). The part of each facet outside the window runs
// along the facet's boundary outside it and, from each point where that boundary enters the window, along the
// window's sides through the corners inside the facet to the next exit. Facets wholly inside are removed with
// their interior vertices. replaced holds the boundary-loop vertices the rewrite replaces (the chain's edge and
// the seams up to their corners); any other boundary-loop vertex inside the window refuses (D7 row 22). It returns
// the cut ring in window order, each point's ang its position along the window.
func (w *work) clipByWindow(win *chainWindow, facets []int, loops [][]int, replaced map[int]bool,
	slack float64) ([]ringPt, error) {
	c := &windowClip{
		w: w, win: win, slack: slack,
		inside: map[int]bool{}, edges: map[undirected][]windowCrossing{}, bySide: map[int][]int{},
		corner: map[int]int{}, cornerFacet: map[int]int{}, boundary: map[undirected]bool{},
		arcs: map[int][]int{}, pos: map[int]float64{},
	}
	onLoop := map[int]bool{}
	for _, loop := range loops {
		for i, v := range loop {
			onLoop[v] = true
			c.boundary[edgeKey(v, loop[(i+1)%len(loop)])] = true
		}
	}
	sectorOf := map[int]int{}
	for _, t := range facets {
		for _, v := range w.fp.Tris[t] {
			if _, ok := c.inside[v]; ok {
				continue
			}
			in, _, found := win.inside(w.verts[v])
			if win.hasClose && v == win.closeV {
				in, found = true, true
			} else if win.hasClose && win.onClose[v] {
				in, found = false, true
			}
			c.inside[v] = in && found
			g, _ := win.sectorOf(w.verts[v])
			sectorOf[v] = g
			if in && found && onLoop[v] && !replaced[v] {
				return nil, errReach()
			}
		}
	}
	for _, t := range facets {
		if err := c.facet(t, sectorOf); err != nil {
			return nil, err
		}
	}
	return c.ring()
}

// crossingsOf returns the crossings of held edge a–b, read from a to b, making their vertices once.
func (c *windowClip) crossingsOf(a, b int, g map[int]int, bound float64) ([]windowCrossing, error) {
	key := edgeKey(a, b)
	xs, ok := c.edges[key]
	if !ok {
		w, win := c.w, c.win
		pa, pb := w.verts[key.a], w.verts[key.b]
		skip := -1
		atClose := win.hasClose && (key.a == win.closeV || key.b == win.closeV)
		if win.hasClose && (atClose || win.onClose[key.a] || win.onClose[key.b]) {
			skip = win.close
		}
		xs = win.edgeCrossings(pa, pb, g[key.a], g[key.b], skip)
		if atClose && (len(xs)%2 == 1) != (c.inside[key.a] != c.inside[key.b]) {
			// The edge leaves the window at the end corner itself, through the end plane's end.
			x := windowCrossing{t: 0, side: win.close, at: w.verts[win.closeV], idx: win.closeV}
			if key.b == win.closeV {
				x.t = 1
				xs = append(xs, x)
			} else {
				xs = append([]windowCrossing{x}, xs...)
			}
			if win.close > 0 {
				xs[slices.IndexFunc(xs, func(y windowCrossing) bool { return y.idx == win.closeV })].pos =
					float64(win.span())
			}
		}
		if (len(xs)%2 == 1) != (c.inside[key.a] != c.inside[key.b]) {
			return nil, errWindowMoves
		}
		for i := range xs {
			x := &xs[i]
			if c.boundary[key] {
				// Only an open window's end corners may sit on the face's boundary: a crossing there is that
				// corner, on the seam the held edge follows.
				end := -1
				switch {
				case !win.closed && x.side == 0:
					end = 0
				case !win.closed && x.side == win.span()-1:
					end = 1
				}
				if end < 0 {
					return nil, errReach()
				}
				q := win.ends[end]
				if win.hasClose && x.idx == win.closeV && q != win.closeV {
					return nil, errReach()
				}
				d := distToSegment(w.verts[q], pa, pb)
				w.beta[q] = max(w.beta[q], proofbound.AbsSumUpper(bound, d))
				x.idx = q
				x.pos = 0
				if end == 1 {
					x.pos = float64(win.span())
				}
				continue
			}
			if x.idx >= 0 {
				continue
			}
			x.idx = c.place(x, bound)
		}
		c.edges[key] = xs
	}
	for _, x := range xs {
		// A crossing on an edge a later facet reads takes that facet's bound too.
		if x.idx >= len(c.w.fp.Verts) && c.win.ends[0] != x.idx && c.win.ends[1] != x.idx {
			c.w.beta[x.idx] = max(c.w.beta[x.idx], bound)
		}
	}
	if a == key.a {
		return xs, nil
	}
	rev := slices.Clone(xs)
	slices.Reverse(rev)
	return rev, nil
}

// place makes the vertex of a crossing; two crossings of one side within slack of each other are one vertex.
func (c *windowClip) place(x *windowCrossing, bound float64) int {
	w := c.w
	for _, v := range c.bySide[x.side] {
		if d := w.verts[v].Sub(x.at).Len(); d <= c.slack {
			w.beta[v] = max(w.beta[v], proofbound.AbsSumUpper(bound, d))
			return v
		}
	}
	v := w.vertex(x.at, bound)
	c.bySide[x.side] = append(c.bySide[x.side], v)
	c.pos[v] = x.pos
	return v
}

// cornerVertex is interior corner k's vertex in facet t: the corner's line met with the facet's plane.
func (c *windowClip) cornerVertex(k, t int, bound float64) (int, error) {
	win := c.win
	k = ((k % len(win.corners)) + len(win.corners)) % len(win.corners)
	if !win.closed && (k == 0 || k == len(win.corners)-1) {
		return 0, errWindowMoves
	}
	if v, ok := c.corner[k]; ok {
		if c.cornerFacet[k] != t {
			return 0, fmt.Errorf("%w: a corner of the sphere chain's window lies on two facets", decaderr.ErrUnsupported)
		}
		return v, nil
	}
	tri := c.w.fp.Tris[t]
	a, b, d := c.w.verts[tri[0]], c.w.verts[tri[1]], c.w.verts[tri[2]]
	x, ok := win.cornerIn(k, a, b, d)
	if !ok {
		return 0, errWindowMoves
	}
	v := c.w.vertex(x, bound)
	c.corner[k], c.cornerFacet[k] = v, t
	c.pos[v] = float64(k)
	return v, nil
}

// facet clips one held facet. Its pieces outside the window are emitted under the facet's source group.
func (c *windowClip) facet(t int, g map[int]int) error {
	w := c.w
	tri := w.fp.Tris[t]
	bound := proofbound.AbsSumUpper(w.facetBound(tri), c.slack)
	var walk []walkItem
	crossings := 0
	nIn := 0
	for k := range 3 {
		a, b := tri[k], tri[(k+1)%3]
		if c.inside[a] {
			nIn++
		} else {
			walk = append(walk, walkItem{idx: a})
		}
		xs, err := c.crossingsOf(a, b, g, bound)
		if err != nil {
			return err
		}
		in := c.inside[a]
		for _, x := range xs {
			p := x.pos
			if v, ok := c.pos[x.idx]; ok {
				p = v
			}
			walk = append(walk, walkItem{idx: x.idx, pos: p, cross: true, entry: !in})
			in = !in
			crossings++
		}
	}
	if crossings == 0 {
		switch nIn {
		case 3:
			w.removed = append(w.removed, t)
		case 0:
		default:
			return errWindowMoves
		}
		return nil
	}
	return c.trace(t, walk, bound)
}

// trace emits the part of facet t outside the window from its boundary walk, as saddleFillet.traceFacet does:
// from each entry it follows the window to the next crossing in the direction that keeps the outside on its left,
// through the corners between. Each such run is recorded by its entry for the cut ring.
func (c *windowClip) trace(t int, walk []walkItem, bound float64) error {
	win := c.win
	m := float64(win.span())
	dir := 1.0
	if win.leftIn {
		dir = -1
	}
	// ahead is how far the window runs from position from to position to in direction dir.
	ahead := func(from, to float64) float64 {
		d := (to - from) * dir
		if win.closed {
			d = math.Mod(d+m, m)
		}
		return d
	}
	exitOf := func(e int) int {
		best, bestD := -1, math.Inf(1)
		for i, it := range walk {
			if !it.cross || i == e {
				continue
			}
			d := ahead(walk[e].pos, it.pos)
			if d < 0 {
				continue
			}
			if d < bestD || (d == bestD && !it.entry) {
				best, bestD = i, d
			}
		}
		return best
	}
	used := map[int]bool{}
	var loops [][]int
	for s := range walk {
		if used[s] || walk[s].entry {
			continue
		}
		var loop []int
		add := func(v int) {
			if len(loop) == 0 || loop[len(loop)-1] != v {
				loop = append(loop, v)
			}
		}
		for i := s; ; {
			if used[i] {
				if i != s {
					return errWindowMoves
				}
				break
			}
			used[i] = true
			it := walk[i]
			add(it.idx)
			if !it.entry {
				i = (i + 1) % len(walk)
				continue
			}
			x := exitOf(i)
			if x < 0 || walk[x].entry {
				return errWindowMoves
			}
			arc := []int{it.idx}
			end := it.pos + dir*ahead(it.pos, walk[x].pos)
			for _, k := range cornersBetween(it.pos, end, dir) {
				v, err := c.cornerVertex(k, t, bound)
				if err != nil {
					return err
				}
				add(v)
				arc = append(arc, v)
			}
			arc = append(arc, walk[x].idx)
			if len(arc) > 2 || arc[0] != arc[1] {
				if _, dup := c.arcs[it.idx]; dup {
					return fmt.Errorf("%w: two facets enter the sphere chain's window at one point",
						decaderr.ErrUnsupported)
				}
				c.arcs[it.idx] = arc
			}
			i = x
		}
		if len(loop) > 1 && loop[0] == loop[len(loop)-1] {
			loop = loop[:len(loop)-1]
		}
		if len(loop) >= 3 {
			loops = append(loops, loop)
		}
	}
	for i := range walk {
		if !used[i] {
			return errWindowMoves
		}
	}
	return c.emitPieces(t, loops)
}

// cornersBetween lists the integer positions strictly between from and to, in direction dir.
func cornersBetween(from, to, dir float64) []int {
	var out []int
	if dir > 0 {
		for k := math.Floor(from) + 1; k < to; k++ {
			out = append(out, int(k))
		}
		return out
	}
	for k := math.Ceil(from) - 1; k > to; k-- {
		out = append(out, int(k))
	}
	return out
}

// emitPieces triangulates each traced loop of facet t in the facet's own plane and emits it with the facet's
// winding; the facet is replaced.
func (c *windowClip) emitPieces(t int, loops [][]int) error {
	w := c.w
	tri := w.fp.Tris[t]
	fr, ok := newFacetFrame(w.verts[tri[0]], w.verts[tri[1]], w.verts[tri[2]])
	if !ok {
		return errWindowMoves
	}
	for _, loop := range loops {
		ps := make([]pt2, len(loop))
		ids := make([]int, len(loop))
		for i, v := range loop {
			ps[i], ids[i] = fr.at(w.verts[v]), i
		}
		tris, err := earClip(ps, ids)
		if err != nil {
			return fmt.Errorf("%w: a piece of a held facet outside the sphere chain's window: %w",
				decaderr.ErrUnsupported, err)
		}
		for _, tr := range flipSlivers(ps, tris) {
			w.emit([3]int{loop[tr[0]], loop[tr[1]], loop[tr[2]]}, w.fp.Src[t])
		}
	}
	w.removed = append(w.removed, t)
	return nil
}

// ring chains the window's runs inside the facets into the cut ring, in increasing position: each run's exit is
// the next facet's entry. An open window's ring runs from its first end corner to its last.
func (c *windowClip) ring() ([]ringPt, error) {
	win := c.win
	if len(c.arcs) == 0 {
		return nil, errWindow(win.face)
	}
	start := -1
	if win.closed {
		for e := range c.arcs {
			if start < 0 || e < start {
				start = e
			}
		}
	} else {
		// The run that leaves an end corner, in the walk's direction.
		from := win.ends[0]
		if win.leftIn {
			from = win.ends[1]
		}
		if _, ok := c.arcs[from]; !ok {
			return nil, errWindow(win.face)
		}
		start = from
	}
	var seq []int
	used := 0
	for at := start; ; {
		arc, ok := c.arcs[at]
		if !ok {
			if !win.closed {
				seq = append(seq, at)
				break
			}
			return nil, fmt.Errorf("%w: the sphere chain's cut does not close around its window", decaderr.ErrUnsupported)
		}
		used++
		seq = append(seq, arc[:len(arc)-1]...)
		at = arc[len(arc)-1]
		if win.closed && at == start {
			break
		}
		if used > len(c.arcs) {
			return nil, fmt.Errorf("%w: the sphere chain's cut runs around its window more than once",
				decaderr.ErrUnsupported)
		}
	}
	if used != len(c.arcs) {
		return nil, fmt.Errorf("%w: the sphere chain's cut is more than one run", decaderr.ErrUnsupported)
	}
	if win.leftIn {
		slices.Reverse(seq)
	}
	out := make([]ringPt, 0, len(seq))
	win.closing = nil
	for _, v := range seq {
		p, ok := c.pos[v]
		switch {
		case !win.closed && v == win.ends[0]:
			p = 0
		case !win.closed && v == win.ends[1]:
			p = float64(win.span())
		case !ok:
			return nil, errWindow(win.face)
		}
		if win.hasClose {
			// The closing side's vertices, and its end corner, leave the band's ring: the end plane's
			// rebuild and the band's last edge take them (sphere_chain_end.go).
			onSide := (win.close == 0 && p < 1) || (win.close > 0 && p > float64(win.close))
			if onSide {
				if v != win.closeV {
					win.closing = append(win.closing, v)
				}
				continue
			}
		}
		sp := win.stationPos(p)
		if win.closed {
			sp = math.Mod(sp, float64(win.span()))
		}
		out = append(out, ringPt{idx: v, ang: sp})
	}
	if win.hasClose && win.close > 0 {
		// Listed from V_e toward the corner.
		slices.Reverse(win.closing)
	}
	if win.closed {
		// Start at the least position.
		k := 0
		for i, p := range out {
			if p.ang < out[k].ang {
				k = i
			}
		}
		out = append(out[k:], out[:k]...)
	}
	for i := 1; i < len(out); i++ {
		if !(out[i].ang >= out[i-1].ang) {
			return nil, fmt.Errorf("%w: the sphere chain's cut does not run once along its window", decaderr.ErrUnsupported)
		}
	}
	return out, nil
}

// bandSurface is the exact surface a band lies on: a sphere about centre, or a cylinder about the axis through
// centre along axis, of the given radius.
type bandSurface struct {
	centre, axis r3.Vec
	radius       float64
	cylinder     bool
}

// radial is the outward radial direction of the surface at p: from the centre, or from the axis.
func (s bandSurface) radial(p r3.Vec) r3.Vec {
	d := p.Sub(s.centre)
	if s.cylinder {
		d = d.Sub(s.axis.Scale(d.Dot(s.axis)))
	}
	return d
}

// facing decides in exact rationals on the held floats that facet t's normal has a positive component along the
// surface's outward radial direction at each of its vertices (D6.4's bandFacing): the facet's radial projection
// onto the surface then keeps its orientation, so the band is embedded.
func (s bandSurface) facing(verts []r3.Vec, t [3]int) bool {
	a, b, c := ratVecOf(verts[t[0]]), ratVecOf(verts[t[1]]), ratVecOf(verts[t[2]])
	n := b.sub(a).cross(c.sub(a))
	o := ratVecOf(s.centre)
	ax := ratVecOf(s.axis)
	aa := ax.dot(ax)
	for _, v := range t {
		d := ratVecOf(verts[v]).sub(o)
		if s.cylinder {
			d = d.sub(ax.scale(quoRat(d.dot(ax), aa)))
		}
		if n.dot(d).Sign() <= 0 {
			return false
		}
	}
	return true
}

// quoRat is a/b in rationals.
func quoRat(a, b *big.Rat) *big.Rat { return proofarith.QuoRat(new(big.Rat), a, b) }

// maxBandSpread is the largest angle about a sphere's centre a band facet may span (D6.4): the factor 1.01 of the
// band bound covers the spherical excess only below it.
const maxBandSpread = 0.1

// bandBound is a band facet's distance bound from its surface, d the largest bound of its vertices (D6.4). On a
// cylinder it is d + R·Δ²/8 with Δ the facet's angular spread about the axis widened by 2d/(R − d). On a sphere it
// is d + R·ρ²/2 with ρ = 1.01·(Δ + 2d/(R − d))/√3, Δ the largest angle about the centre between two of its
// vertices: a planar triangle whose largest side is a lies in a disc of radius a/√3, and a flat facet over a cap of
// angular radius ρ lies within R(1 − cos ρ) ≤ Rρ²/2 of the sphere. ok is false for a sphere facet wider than
// maxBandSpread.
func (s bandSurface) bandBound(ps [3]r3.Vec, d float64) (float64, bool) {
	R := s.radius
	if !(R > d) {
		return 0, false
	}
	widen := proofbound.DivUpper(2*d, R-d)
	spread := 0.0
	for i := range 3 {
		for j := i + 1; j < 3; j++ {
			a, b := s.radial(ps[i]), s.radial(ps[j])
			spread = max(spread, math.Atan2(a.Cross(b).Len(), a.Dot(b)))
		}
	}
	spread = proofbound.AbsSumUpper(spread, 1e-12)
	if s.cylinder {
		sp := proofbound.AbsSumUpper(spread, widen)
		return proofbound.AbsSumUpper(d, proofbound.DivUpper(proofbound.ProductUpper(R, proofbound.ProductUpper(sp, sp)), 8)), true
	}
	if spread > maxBandSpread {
		return 0, false
	}
	rho := proofbound.DivUpper(proofbound.ProductUpper(1.01, proofbound.AbsSumUpper(spread, widen)), math.Sqrt(3)*(1-0x1p-50))
	return proofbound.AbsSumUpper(d, proofbound.DivUpper(proofbound.ProductUpper(R, proofbound.ProductUpper(rho, rho)), 2)), true
}

// zipBand joins the held cut ring to the exact ring of contact points on surface s, emitting the band under group
// (D6.4). Both rings are in window order with their positions as ang: a closed band (the base's) zips around, an
// open one runs from its first points to its last over [0, span]. Each facet is wound toward the surface's outward
// side and must face it at every vertex (bandFacing), else D7 row 23. exactBound holds the bound of each exact ring
// point, its strip's sample. It returns the band's bound and an upper bound on its held area.
func (w *work) zipBand(cut, exact []ringPt, s bandSurface, group, face int, closed bool, span int,
	exactBound map[int]float64) (float64, float64, error) {
	var tris [][3]int
	if closed {
		scale := 2 * math.Pi / float64(span)
		a, b := make([]ringPt, len(cut)), make([]ringPt, len(exact))
		for i, p := range cut {
			a[i] = ringPt{idx: p.idx, ang: p.ang * scale}
		}
		for i, p := range exact {
			b[i] = ringPt{idx: p.idx, ang: p.ang * scale}
		}
		tris = zipper(a, b)
	} else {
		a, b := make([]colPt, len(cut)), make([]colPt, len(exact))
		for i, p := range cut {
			a[i] = colPt{idx: p.idx, t: p.ang / float64(span)}
		}
		for i, p := range exact {
			b[i] = colPt{idx: p.idx, t: p.ang / float64(span)}
		}
		tris = zipOpen(a, b)
	}
	from := len(w.out)
	eps := 0.0
	for _, t := range tris {
		if t[0] == t[1] || t[1] == t[2] || t[2] == t[0] {
			continue
		}
		ps := [3]r3.Vec{w.verts[t[0]], w.verts[t[1]], w.verts[t[2]]}
		out := s.radial(ps[0]).Add(s.radial(ps[1])).Add(s.radial(ps[2]))
		if ps[1].Sub(ps[0]).Cross(ps[2].Sub(ps[0])).Dot(out) < 0 {
			t[1], t[2] = t[2], t[1]
		}
		if !s.facing(w.verts, t) {
			return 0, 0, fmt.Errorf("%w: the sphere chain's band on face %d folds", decaderr.ErrUnsupported, face)
		}
		d := 0.0
		for _, v := range t {
			b, ok := exactBound[v]
			if !ok {
				b = w.beta[v]
			}
			d = max(d, b)
		}
		e, ok := s.bandBound([3]r3.Vec{w.verts[t[0]], w.verts[t[1]], w.verts[t[2]]}, d)
		if !ok {
			return 0, 0, fmt.Errorf("%w: the sphere chain's band on face %d folds", decaderr.ErrUnsupported, face)
		}
		eps = max(eps, e)
		w.emit(t, group)
	}
	held, slop := heldArea(w.verts, w.out[from:])
	return eps, proofbound.AbsSumUpper(held, slop), nil
}
