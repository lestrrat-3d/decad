package flatshaft

import (
	"cmp"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boredshaft"
)

// This file lists the corners and edges the flats add (agent-docs/flat-shaft-design.md §5). Build makes the topology from
// that list and internal/crossmesh the mesh, so the two have the same faces.

// FaceKind says which list a Face counts in.
type FaceKind int

const (
	// OnWall is a wall of the shaft, OnRing a flat face of it, and Added a face that a flat adds.
	OnWall FaceKind = iota
	OnRing
	Added
)

// Face names a face of the result.
type Face struct {
	Kind  FaceKind
	Index int
}

// EdgeKind is how an edge runs between its two corners.
type EdgeKind int

const (
	// Rail is where a side of a flat meets a wall. Its Piece says which, and it runs over the piece's open end where Over is set.
	Rail EdgeKind = iota
	// Straight is a line across the axis, and Arc the arc of a wall's circle on the flat's side of the axis.
	Straight
	Arc
	// Rim is what a flat leaves of a wall's rim, which goes round the far side of the axis.
	Rim
)

// Edge runs From one corner To another with the face Left on its left, seen from outside, and Right on its right.
type Edge struct {
	Kind        EdgeKind
	From, To    int
	Left, Right Face
	Piece       Piece
	Over        bool
	Convex      bool
	// Wall and End name the rim of a Rim, and the wall of an Arc.
	Wall, End int
	Flat      int
}

// Corner is where a flat's side or end leaves a wall: in the flat's own directions it is at Off, ±Half and the height Z.
type Corner struct {
	Off, Half, Z, Radius iv
	Right                bool // Half counts in the direction a quarter turn on from the flat's
	Flat                 int
}

// At is the corner in the frame's coordinates.
func (l *Layout) At(c Corner) [3]iv {
	half := c.Half
	if !c.Right {
		half = half.Neg()
	}
	return l.Place(c.Flat, c.Off, half, c.Z)
}

// Place turns a point from a flat's directions to the frame's.
func (l *Layout) Place(flat int, u, v, z iv) [3]iv {
	d := l.flats[flat].dir
	return [3]iv{u.Mul(d[0]).Sub(v.Mul(d[1])), u.Mul(d[1]).Add(v.Mul(d[0])), z}
}

// Dir is the direction of a flat, and Across the one a quarter turn on.
func (l *Layout) Dir(flat int) (dir, side [2]iv) { return l.flats[flat].dir, across(l.flats[flat].dir) }

// New is a face that a flat adds: a side of it, or where End is not −1 the plane at that end.
type New struct {
	Flat, Side, End int
	role            string
	area            iv
}

// Layout is the whole result in the frame's coordinates.
type Layout struct {
	Frame   boredshaft.Frame
	Walls   []Wall
	Rings   []Ring
	News    []New
	Corners []Corner
	Edges   []Edge
	flats   []flat
	shaft   shaft
	taken   []taken // of each flat
	walls   []iv    // the area each wall loses
	rings   []iv    // and each ring
}

// layout proves the class. The flats must be apart along the axis, so no two share a wall's rim.
func (p Payload) layout() (*Layout, bool) {
	s, ok := shaftOf(p.Shaft)
	if !ok || len(p.Tools) == 0 {
		return nil, false
	}
	l := &Layout{Frame: s.frame, Walls: s.walls, Rings: s.rings, shaft: s, walls: make([]iv, len(s.walls)), rings: make([]iv, len(s.rings))}
	for _, t := range p.Tools {
		f, ok := s.flatOf(t.Prism)
		if !ok {
			return nil, false
		}
		l.flats = append(l.flats, f)
	}
	order := make([]iv, len(l.flats))
	for i, f := range l.flats {
		order[i] = f.heights()
	}
	slices.SortFunc(order, func(a, b iv) int { return cmp.Compare(a.Lo, b.Lo) })
	for i := 1; i < len(order); i++ {
		if !(order[i-1].Hi < order[i].Lo) {
			return nil, false
		}
	}
	for i := range l.flats {
		if !l.trace(i) {
			return nil, false
		}
	}
	return l, true
}

// plain reports a shaft whose every flat is level and runs the whole length of one cylinder: the cut of a plain round bar,
// which other routes state.
func (l *Layout) plain() bool {
	for _, f := range l.flats {
		if len(l.Walls) != 1 || len(f.pieces) != 1 || l.Walls[0].Round.Slope != (iv{}) || f.pieces[0].Off.Slope != (iv{}) ||
			f.pieces[0].stops != [2]stop{atJoint, atJoint} {
			return false
		}
	}
	return true
}

// pair is the two corners of a flat at one height, the one on the right last.
type pair [2]int

func (l *Layout) pair(flat int, p Piece, end int) (pair, bool) {
	c := Corner{Off: p.Off.Value(p.Ends[end]), Z: p.Ends[end], Radius: p.Round.Value(p.Ends[end]), Flat: flat}
	var ok bool
	c.Half, ok = c.Radius.Sub(c.Off).Mul(c.Radius.Add(c.Off)).Sqrt()
	right := c
	right.Right = true
	l.Corners = append(l.Corners, c, right)
	return pair{len(l.Corners) - 2, len(l.Corners) - 1}, ok && c.Half.Lo > 0
}

// trace adds the faces, corners and edges of one flat.
func (l *Layout) trace(flat int) bool {
	f := l.flats[flat]
	var sum taken
	side := make([]Face, len(f.sides))
	areas := make([]iv, len(f.sides))
	used := make([]bool, len(f.sides))
	for _, p := range f.pieces {
		used[p.side] = true
	}
	first := len(l.News)
	for i, s := range f.sides {
		if used[i] {
			side[i] = Face{Added, len(l.News)}
			l.News = append(l.News, New{Flat: flat, Side: i, End: -1, role: s.role})
		}
	}
	var below *Piece
	var top pair
	for i := range f.pieces {
		p := &f.pieces[i]
		t, ok := p.taken()
		if !ok {
			return false
		}
		sum = taken{volume: sum.volume.Add(t.volume), moment: sum.moment.Add(t.moment), rise: sum.rise.Add(t.rise)}
		l.walls[p.Wall] = l.walls[p.Wall].Add(t.wall)
		areas[p.side] = areas[p.side].Add(t.side)
		wall := Face{OnWall, p.Wall}
		if below != nil && below.stops[1] != p.stops[0] && (below.stops[1] == atFold || p.stops[0] == atFold) {
			return false
		}
		// What lies under the piece.
		var low pair
		switch p.stops[0] {
		case runsOut:
			if below != nil && below.stops[1] == atJoint && !l.joint(flat, below, nil, top, pair{}, side) {
				return false
			}
		case atEnd:
			if low, ok = l.pair(flat, *p, 0); !ok || below != nil {
				return false
			}
			l.end(flat, *p, 0, low, side[p.side])
		case atFold:
			if below == nil || below.Wall != p.Wall || below.side+1 != p.side {
				return false
			}
			low = top
			turn := apart(below.Off.Slope, p.Off.Slope)
			if turn == 0 {
				return false
			}
			l.Edges = append(l.Edges, Edge{Kind: Straight, From: low[0], To: low[1], Left: side[p.side], Right: side[below.side], Convex: turn > 0})
		case atJoint:
			under := below
			if under != nil && under.stops[1] != atJoint {
				under = nil
			}
			if under != nil && below.Wall == p.Wall {
				return false
			}
			if under != nil && f.between(below.Wall).ring < 0 {
				low = top
			} else if low, ok = l.pair(flat, *p, 0); !ok {
				return false
			}
			if !l.joint(flat, under, p, top, low, side) {
				return false
			}
		}
		// The two rails.
		rail := Edge{Kind: Rail, Left: side[p.side], Right: wall, Piece: *p, Convex: true, Flat: flat}
		if p.stops[1] == runsOut {
			if p.stops[0] == runsOut {
				return false
			}
			rail.From, rail.To, rail.Over = low[1], low[0], true
			l.Edges = append(l.Edges, rail)
			below, top = p, pair{}
			continue
		}
		if top, ok = l.pair(flat, *p, 1); !ok {
			return false
		}
		if p.stops[0] == runsOut {
			rail.From, rail.To, rail.Over = top[0], top[1], true
			l.Edges = append(l.Edges, rail)
		} else {
			rail.From, rail.To = low[1], top[1]
			l.Edges = append(l.Edges, rail)
			rail.From, rail.To = top[0], low[0]
			l.Edges = append(l.Edges, rail)
		}
		if p.stops[1] == atEnd {
			if i != len(f.pieces)-1 {
				return false
			}
			l.end(flat, *p, 1, top, side[p.side])
		}
		below = p
		// A rim that the next piece does not reach is closed here.
		if p.stops[1] == atJoint && (i == len(f.pieces)-1) && !l.joint(flat, p, nil, top, pair{}, side) {
			return false
		}
		if p.stops[1] == atJoint && i < len(f.pieces)-1 && f.pieces[i+1].stops[0] != runsOut && f.pieces[i+1].stops[0] != atJoint {
			return false
		}
		if p.stops[1] == atFold && i == len(f.pieces)-1 {
			return false
		}
	}
	for i := first; i < len(l.News); i++ {
		if l.News[i].End < 0 {
			l.News[i].area = areas[l.News[i].Side]
		}
	}
	l.taken = append(l.taken, sum)
	return true
}

// between is the joint above wall w among f's.
func (f flat) between(w int) joint { return f.joints[slices.Index(f.walls, w)+1] }

// end adds the plane at an end of a flat, a segment of the circle there.
func (l *Layout) end(flat int, p Piece, at int, c pair, side Face) {
	r, off := p.Round.Value(p.Ends[at]), p.Off.Value(p.Ends[at])
	face := Face{Added, len(l.News)}
	l.News = append(l.News, New{Flat: flat, Side: -1, End: at, role: l.flats[flat].ends[at], area: segment(r, off)})
	from, to := c[0], c[1]
	if at == 1 {
		from, to = to, from
	}
	l.Edges = append(l.Edges,
		Edge{Kind: Arc, From: from, To: to, Left: face, Right: Face{OnWall, p.Wall}, Convex: true, Wall: p.Wall, Flat: flat},
		Edge{Kind: Straight, From: from, To: to, Left: side, Right: face, Flat: flat})
}

// joint adds the edges where the pieces below and above meet at the end of their walls. One of them may be missing, where the
// flat does not reach the other wall there. Their corners there are top and low.
func (l *Layout) joint(flat int, below, above *Piece, top, low pair, side []Face) bool {
	f := l.flats[flat]
	var j joint
	var under, over int
	switch {
	case below != nil:
		j, under = f.between(below.Wall), below.Wall
		over = j.next
	default:
		i := slices.Index(f.walls, above.Wall)
		j, over, under = f.joints[i], above.Wall, -1
		if i > 0 {
			under = f.walls[i-1]
		}
	}
	rim := func(wall, end int, c pair, left, right Face) {
		l.Edges = append(l.Edges, Edge{Kind: Rim, From: c[1], To: c[0], Left: left, Right: right, Wall: wall, End: end, Flat: flat})
	}
	if j.ring < 0 { // one rim between two walls
		if below == nil || above == nil {
			return false
		}
		rim(under, 1, top, Face{OnWall, over}, Face{OnWall, under})
		return true
	}
	ring := Face{OnRing, j.ring}
	line := func(from, to int, left Face) {
		l.Edges = append(l.Edges, Edge{Kind: Straight, From: from, To: to, Left: left, Right: ring, Convex: true, Flat: flat})
	}
	lost := func(c pair) iv { return segment(l.Corners[c[0]].Radius, l.Corners[c[0]].Off) }
	if below != nil {
		rim(under, 1, top, ring, Face{OnWall, under})
	}
	if above != nil {
		rim(over, 0, low, Face{OnWall, over}, ring)
	}
	switch {
	case above == nil:
		if over >= 0 && !(l.Walls[over].Radius[0] < l.Walls[under].Radius[1]) {
			return false
		}
		line(top[1], top[0], side[below.side])
		l.rings[j.ring] = l.rings[j.ring].Add(lost(top))
	case below == nil:
		if under >= 0 && !(l.Walls[under].Radius[1] < l.Walls[over].Radius[0]) {
			return false
		}
		line(low[0], low[1], side[above.side])
		l.rings[j.ring] = l.rings[j.ring].Add(lost(low))
	case below.side != above.side:
		return false
	case l.Walls[under].Radius[1] > l.Walls[over].Radius[0]:
		line(top[1], low[1], side[below.side])
		line(low[0], top[0], side[below.side])
		l.rings[j.ring] = l.rings[j.ring].Add(lost(top).Sub(lost(low)))
	default:
		line(low[0], top[0], side[below.side])
		line(top[1], low[1], side[below.side])
		l.rings[j.ring] = l.rings[j.ring].Add(lost(low).Sub(lost(top)))
	}
	return true
}
