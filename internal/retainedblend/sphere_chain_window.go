package retainedblend

import (
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/r3"
)

// The windows of a sphere chain (agent-docs/modify-design.md Part E §4.11, D6.2-D6.4): each curved face the chain
// blends, the base sphere and every cylinder wall, is cut out of a window, a chain of planes a margin outside its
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
