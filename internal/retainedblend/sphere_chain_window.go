package retainedblend

import (
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/r3"
)

// The windows of a sphere chain (agent-docs/modify-design.md Part E §4.11, D6.2-D6.4): each curved face the chain
// blends is cut out of a window, a chain of planes a margin outside its
// contact curve, by exact linear clips of its held facets (sphere_chain_clip.go); a band of triangles then joins the
// held cut ring to the exact ring of contact points (sphere_chain_band.go). This file holds the window itself: its
// side and sector planes and where a point or a held edge falls against them.

// sidePlane is a plane n·(x − o) = 0. A window side's plane is negative on the window's inside, toward the chain's
// edge; a sector plane is positive past its corner in station order.
type sidePlane struct{ n, o r3.Vec }

func (p sidePlane) at(x r3.Vec) float64 { return p.n.Dot(x.Sub(p.o)) }

// near reports whether x lies within clipTol of the plane.
func (p sidePlane) near(x r3.Vec) bool { return math.Abs(p.at(x)) <= clipTol*p.n.Len() }

// chainWindow is a window on one curved face: its corners in station order, the side plane between each two
// consecutive corners and the sector plane through each corner. A closed window (the base's) has one side per
// corner, the last joining the last corner to the first. An open window has one side fewer, and
// its two end corners lie on the face's boundary, on the junctions' seams.
type chainWindow struct {
	face    int
	corners []r3.Vec
	sides   []sidePlane
	sectors []sidePlane
	closed  bool
	// strict makes the cap window check every side for crossings and require all holders to read a point cleanly.
	strict bool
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
	// face's boundary. onClose holds the face's other held vertices on G ∩ wall that keep the path of the boundary
	// beyond V_e: they lie outside the window, and an edge from V_e out of it leaves it at V_e. onSpan holds the
	// held vertices on the closing side's plane strictly inside its span, more than clipTol from both corners: window
	// boundary vertices like closeV, each at its window position close + f, f the fraction from corners[close] to
	// corners[close+1]; splitClosing sets both maps. closeN and closeO are G's record plane, exact. closing collects,
	// once the face is clipped, the cut ring's vertices on the closing side, from V_e (not included) toward the
	// corner.
	hasClose bool
	close    int
	closeV   int
	onClose  map[int]bool
	onSpan   map[int]float64
	closeN   r3.Vec
	closeO   r3.Vec
	closing  []int
	// readIn holds the held vertices clipByWindow read inside the window, closeV and the span vertices included.
	// The reach gate reads them as points the rewrite builds the changed mesh from.
	readIn []int
	// crossed holds the face's boundary edges that clipByWindow split at an end corner: a crossing of the window on
	// a boundary edge, which only an open window's end corner may make. The reach gate's end-circle run stops at one.
	crossed map[undirected]bool
}

// splitClosing partitions win.onClose for a window with hasClose, before any clearance check or clip. For each
// vertex, with a its distance along the closing side from corners[close], aV the position of V_e and aF that of the
// far corner:
//
//  1. Within clipTol of the far corner, the vertex leaves onClose and goes to neither set: the ordinary test reads
//     it, and checkClear moves the window when it is unclean.
//  2. Within clipTol of V_e, beyond V_e or beyond the far corner, it stays in onClose.
//  3. Strictly inside the span and within clipTol of the side's plane, it goes to onSpan.
//  4. Otherwise it goes to neither set, and the ordinary test reads it.
//
// It sets win.onClose to a new map and never mutates the one it was handed, which is endCut.onLine, shared across
// placements and read by checkReach and closeWall. The split decides topology only; it admits nothing a later
// gate does not check.
func (win *chainWindow) splitClosing(verts []r3.Vec) {
	q0, q1 := win.corners[win.close], win.corners[win.close+1]
	d := q1.Sub(q0)
	l := d.Len()
	aF := l
	if win.close > 0 {
		aF = 0
	}
	keep := map[int]bool{}
	span := map[int]float64{}
	for v := range win.onClose {
		p := verts[v]
		a := p.Sub(q0).Dot(d) / l
		switch {
		case math.Abs(a-aF) <= clipTol:
		case !(a > clipTol && a < l-clipTol):
			keep[v] = true
		case win.sides[win.close].near(p):
			span[v] = float64(win.close) + a/l
		}
	}
	win.onClose = keep
	win.onSpan = span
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
// and is false when none holds it. A fan window searches by fanSector instead, and is false unless that finds a side.
func (win *chainWindow) sectorOf(p r3.Vec) (int, bool) {
	if win.fan() {
		g, st := win.fanSector(p)
		return g, st == fanFound
	}
	nearest := win.nearestKey(p)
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

// nearestKey is the corner whose station's direction from the surface's centre or axis lies nearest p's.
func (win *chainWindow) nearestKey(p r3.Vec) int {
	key := win.dirOf(p)
	nearest, best := 0, math.Inf(1)
	for c, q := range win.keys {
		if d := q.Sub(key).Len(); d < best {
			nearest, best = c, d
		}
	}
	return nearest
}

// fan reports whether the window is a closed base window, a fan of great circles about the centre: baseWindow puts
// every side and sector plane of a closed window through the base's centre, and fanReady checks it (D6.3).
func (win *chainWindow) fan() bool { return win.closed && !win.cylinder }

// fanReach caps the centre's distance from the origin and a point's distance from the centre for the fan search:
// within it every rounding error of a plane value the search compares stays below 1/500 of the clipTol margin it is
// compared with (D6.3).
const fanReach = clipTol / (1 << 14 * ulp)

// fanReady checks what the fan search relies on (D6.3): at least three sides; every side and sector plane through the
// centre, itself within fanReach of the origin; every corner within fanReach of the centre and within twice the nearest
// corner's distance from it; consecutive corners less than a quarter turn apart about it, and each beyond the other's
// sector plane by more than clipTol on its own side's side; each end of each side's piece, where the side's plane meets
// a sector plane, within clipTol/8 of its corner; the inside of every side on the same hand of the corners' order; and
// no side's chord within clipTol of the piece of a side not beside it, so that the window does not cross itself.
func (win *chainWindow) fanReady() bool {
	m := win.span()
	if m < 3 || len(win.corners) != m || len(win.sectors) != m {
		return false
	}
	S := win.centre
	if !(S.Len() <= fanReach) {
		return false
	}
	near, far := math.Inf(1), 0.0
	for _, c := range win.corners {
		d := c.Sub(S).Len()
		near, far = min(near, d), max(far, d)
	}
	if !(far <= 2*near) {
		return false
	}
	hand := 0.0
	for g := range m {
		q0, q1 := win.corners[g], win.corners[(g+1)%m]
		a, b, s := win.sector(g), win.sector(g+1), win.sides[g]
		if a.o != S || s.o != S || !(q0.Sub(S).Len() <= fanReach) || !(q0.Sub(S).Dot(q1.Sub(S)) > 0) {
			return false
		}
		if !(a.at(q1) > clipTol*a.n.Len()) || !(b.at(q0) < -clipTol*b.n.Len()) {
			return false
		}
		if !meetsNear(s, a, S, q0) || !meetsNear(s, b, S, q1) {
			return false
		}
		// The side's normal is the corners' cross product or its negative, so the sign is exact.
		h := q0.Sub(S).Cross(q1.Sub(S)).Dot(s.n)
		if h == 0 || (g > 0 && (h > 0) != (hand > 0)) {
			return false
		}
		hand = h
	}
	for g := range m {
		for j := range m {
			if j == g || (j-g+m)%m == 1 || (g-j+m)%m == 1 {
				continue
			}
			if win.nearPiece(j, win.corners[g], win.corners[(g+1)%m]) {
				return false
			}
		}
	}
	return true
}

// meetsNear reports whether planes p and q, both through S, meet at more than minSine and along a line through S
// that passes within clipTol/8 of c.
func meetsNear(p, q sidePlane, S, c r3.Vec) bool {
	u := p.n.Cross(q.n)
	ul := u.Len()
	if !(ul > minSine*p.n.Len()*q.n.Len()) {
		return false
	}
	return c.Sub(S).Cross(u).Len() <= clipTol/8*ul
}

// fanState is the outcome of the fan search.
type fanState int

const (
	// fanFound: a side holds and faces the point.
	fanFound fanState = iota
	// fanNone: no side's sector holds the point.
	fanNone
	// fanUndecided: the search cannot decide the point's side.
	fanUndecided
)

// fanSector is the side of a fan window that holds p and faces it (D6.3). It searches every side outward from the
// nearest key, both ways at once. When two sides count at the first matching step and read p alike, it takes the
// side before the key. It returns fanNone when no side holds p. It returns fanUndecided when p lies farther from
// the centre than fanReach or than twice its nearest corner, when sides hold p but none faces it, or when two
// sides count at the same step and read p differently.
func (win *chainWindow) fanSector(p r3.Vec) (int, fanState) {
	S := win.centre
	near := math.Inf(1)
	for _, c := range win.corners {
		near = min(near, c.Sub(S).Len())
	}
	if d := p.Sub(S).Len(); !(d <= fanReach) || !(d <= 2*near) {
		return 0, fanUndecided
	}
	nearest := win.nearestKey(p)
	m := win.span()
	held := false
	for d := range (m + 1) / 2 {
		lo, hi := ((nearest-1-d)%m+m)%m, ((nearest+d)%m+m)%m
		hLo, hHi := win.holds(lo, p), lo != hi && win.holds(hi, p)
		held = held || hLo || hHi
		okLo, okHi := hLo && win.faces(lo, p), hHi && win.faces(hi, p)
		switch {
		case okLo && okHi:
			if (win.side(lo).at(p) < 0) == (win.side(hi).at(p) < 0) {
				return lo, fanFound
			}
			return 0, fanUndecided
		case okLo:
			return lo, fanFound
		case okHi:
			return hi, fanFound
		}
	}
	if !held {
		return 0, fanNone
	}
	return 0, fanUndecided
}

// faces reports whether p faces side g of a fan window (D6.3): the segment from p to the midpoint of the side's
// corners stays more than clipTol from every other side's piece of the window. The midpoint must lie inside side g's
// sector by more than clipTol.
func (win *chainWindow) faces(g int, p r3.Vec) bool {
	m := win.span()
	mid := win.corners[g].Add(win.corners[(g+1)%m]).Scale(0.5)
	if !win.holds(g, mid) || win.sector(g).near(mid) || win.sector(g+1).near(mid) {
		return false
	}
	for j := range m {
		if j != g && win.nearPiece(j, p, mid) {
			return false
		}
	}
	return true
}

// nearPiece reports whether the segment a → b comes within clipTol of side j's piece of the window: whether some
// point of it lies within clipTol of the side's plane and inside side j's sector grown by clipTol past both of its
// planes. Each plane's value is linear along the segment, so each of the four bounds narrows the segment's
// parameter interval to an interval.
func (win *chainWindow) nearPiece(j int, a, b r3.Vec) bool {
	s, e, f := win.side(j), win.sector(j), win.sector(j+1)
	tol := clipTol * s.n.Len()
	lo, hi := narrowLinear(0, 1, s.at(a), s.at(b), -tol, tol)
	lo, hi = narrowLinear(lo, hi, e.at(a), e.at(b), -clipTol*e.n.Len(), math.Inf(1))
	lo, hi = narrowLinear(lo, hi, f.at(a), f.at(b), math.Inf(-1), clipTol*f.n.Len())
	return lo <= hi
}

// narrowLinear narrows the interval [lo, hi] to the parameters t at which v0 + t·(v1 − v0) lies in [a, b]. The
// result is empty, lo > hi, when there are none.
func narrowLinear(lo, hi, v0, v1, a, b float64) (float64, float64) {
	d := v1 - v0
	if d == 0 {
		if v0 < a || v0 > b {
			return 1, 0
		}
		return lo, hi
	}
	ta, tb := (a-v0)/d, (b-v0)/d
	if d < 0 {
		ta, tb = tb, ta
	}
	return max(lo, ta), min(hi, tb)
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
// zero size, and the window must move (D6.2). The third is false when no sector holds p. On a fan window, two sides
// that count at the same step can decide p when they read it alike. An undecided point is unclean (D6.3). A strict
// window also requires every holding side to agree and p to lie more than clipTol off each holder's plane.
func (win *chainWindow) inside(p r3.Vec) (bool, bool, bool) {
	var g int
	if win.fan() {
		var st fanState
		g, st = win.fanSector(p)
		switch st {
		case fanNone:
			return false, true, false
		case fanUndecided:
			return false, false, true
		}
	} else {
		var ok bool
		g, ok = win.sectorOf(p)
		if !ok {
			return false, true, false
		}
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
	if win.strict {
		for h := range m {
			if win.holds(h, p) && ((win.side(h).at(p) < 0) != in || win.side(h).near(p)) {
				clean = false
				break
			}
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

// edgeCrossings lists the crossings of segment pa → pb with the window's sides, ordered along the segment. Fan
// and strict windows test every side because their sectors need not follow position along the window. A crossing
// of side g counts only where side g's sector holds it (D6.3).
//
// skip is a side not to read (an end plane an edge's end lies on), or −1.
func (win *chainWindow) edgeCrossings(pa, pb r3.Vec, ga, gb, skip int) []windowCrossing {
	m := win.span()
	lo, hi := min(ga, gb), max(ga, gb)
	var gs []int
	if win.fan() || win.strict {
		gs = make([]int, m)
		for g := range gs {
			gs[g] = g
		}
	} else if win.closed && hi-lo > m/2 {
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

// distance is p's distance from the nearest window corner.
func (win *chainWindow) distance(p r3.Vec) float64 {
	best := math.Inf(1)
	for _, q := range win.corners {
		best = min(best, q.Sub(p).Len())
	}
	return best
}
