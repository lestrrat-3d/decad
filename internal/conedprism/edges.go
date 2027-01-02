package conedprism

import (
	"cmp"
	"math"
	"slices"
)

// This file lists the edges that the cones leave, and the loops they close (agent-docs/coned-prism-design.md §5). Build makes the
// topology from the list and internal/crossmesh the mesh, so the two have the same faces.

// FaceKind says what a Face is.
type FaceKind int

const (
	// OnSide is a side of the prism, OnHole the wall of a hole, OnEnd a part of an end and OnCone a part of a cone.
	OnSide FaceKind = iota
	OnHole
	OnEnd
	OnCone
	// OnPost is a wall of a joined solid.
	OnPost
)

// key names a wall of the result before its parts are told apart. index is the side, the hole, the end or the cone.
type key struct {
	kind  FaceKind
	index int
}

// EdgeKind is how an edge runs.
type EdgeKind int

const (
	// Rim is a part of a side's line on an end, and Curve where a side meets a cone. Both run with the side's x.
	Rim EdgeKind = iota
	Curve
	// Post goes up a corner of the outline.
	Post
	// Arc goes counterclockwise about the axis on a cone's circle, and Circle is the whole of it.
	Arc
	Circle
	// Mouth is the circle where a cone meets the wall of its hole, and HoleRim a rim of a hole that no cone takes.
	Mouth
	HoleRim
	// PostRing is a circle of a joined solid.
	PostRing
)

// Edge runs From one corner To another. An edge of a whole circle has no corners, and runs counterclockwise about the axis.
type Edge struct {
	Kind     EdgeKind
	From, To int
	// Side and Span name the part of a side's edge, or Side the corner of a Post.
	Side, Span int
	End        int
	Cone       int
	Hole       int
	Post, Ring int
	// left is the face on the edge's left, seen from outside, and right the other one.
	left, right key
}

// Use is an edge as one face walks it.
type Use struct {
	Edge    int
	Forward bool
}

// Face is a face of the result. Its first loop is the outer one.
type Face struct {
	Kind  FaceKind
	Index int
	// Part tells the parts of one end or one cone apart.
	Part  int
	Loops [][]Use
}

// edges lists the edges and closes the faces' loops.
func (l *Layout) edges() bool {
	n := len(l.Sides)
	add := func(e Edge) { l.Edges = append(l.Edges, e) }
	for i := range n {
		s := &l.Sides[i]
		for end := range s.Spans {
			for k, x := range s.Spans[end] {
				e := Edge{Kind: Rim, From: x.From, To: x.To, Side: i, Span: k, End: end, Cone: x.Cone, left: key{OnSide, i}, right: key{OnEnd, end}}
				if x.Cone >= 0 {
					e.Kind, e.right = Curve, key{OnCone, x.Cone}
				}
				if end == 1 { // the side lies below its upper edge
					e.left, e.right = e.right, e.left
				}
				add(e)
			}
		}
		add(Edge{Kind: Post, From: i, To: n + i, Side: i, Cone: -1, left: key{OnSide, (i + n - 1) % n}, right: key{OnSide, i}})
	}
	for ci := range l.Cones {
		if !l.circle(ci, add) {
			return false
		}
	}
	for h := range l.Holes {
		for end := range 2 {
			kind, cone, face := HoleRim, -1, key{OnEnd, end}
			if h == l.Bore {
				for ci, c := range l.Cones {
					if c.End == end && !c.Outward() {
						kind, cone, face = Mouth, ci, key{OnCone, ci}
					}
				}
			}
			// Counterclockwise about the axis, the wall is on the left at the upper rim, seen from inside the hole.
			e := Edge{Kind: kind, From: -1, To: -1, Hole: h, End: end, Cone: cone, left: key{OnHole, h}, right: face}
			if end == 0 {
				e.left, e.right = e.right, e.left
			}
			add(e)
		}
	}
	l.ringEdges(add)
	return l.close()
}

// circle lists the parts of a cone's circle that lie inside the outline.
func (l *Layout) circle(ci int, add func(Edge)) bool {
	c := &l.Cones[ci]
	type crossing struct {
		corner int
		turn   float64
		enters bool // the outline goes into the circle here, so the circle leaves the outline
	}
	var on []crossing
	for i := range l.Sides {
		for _, x := range l.Sides[i].Spans[c.End] {
			if x.Cone != ci {
				continue
			}
			for k, v := range [2]int{x.From, x.To} {
				if p := l.Corners[v]; p.Vertex < 0 {
					on = append(on, crossing{corner: v, turn: math.Atan2(mid(p.At[1]), mid(p.At[0])), enters: (k == 0) != c.Outward()})
				}
			}
		}
	}
	// On the upper end the circle has on its left the end itself where the cone opens outward.
	e := Edge{End: c.End, Cone: ci, left: key{OnEnd, c.End}, right: key{OnCone, ci}}
	if c.Outward() != (c.End == 1) {
		e.left, e.right = e.right, e.left
	}
	if len(on) == 0 {
		c.Round = true
		e.Kind, e.From, e.To = Circle, -1, -1
		add(e)
		return true
	}
	slices.SortFunc(on, func(a, b crossing) int { return cmp.Compare(a.turn, b.turn) })
	for i, a := range on {
		b := on[(i+1)%len(on)]
		gap := b.turn - a.turn
		if i == len(on)-1 {
			gap += 2 * math.Pi
		}
		if a.enters == b.enters || !(gap > square) {
			return false
		}
		if !a.enters {
			e.Kind, e.From, e.To = Arc, a.corner, b.corner
			add(e)
		}
	}
	return true
}

// close walks the edges of each face into loops, and parts an end or a cone whose loops lie beside one another.
func (l *Layout) close() bool {
	uses := map[key][]Use{}
	for i, e := range l.Edges {
		uses[e.left] = append(uses[e.left], Use{Edge: i, Forward: true})
		uses[e.right] = append(uses[e.right], Use{Edge: i})
	}
	var order []key
	for i := range l.Sides {
		order = append(order, key{OnSide, i})
	}
	for i := range l.Holes {
		order = append(order, key{OnHole, i})
	}
	order = append(order, key{OnEnd, 0}, key{OnEnd, 1})
	for i := range l.Cones {
		order = append(order, key{OnCone, i})
	}
	for i := range l.walls {
		order = append(order, key{OnPost, i})
	}
	for _, k := range order {
		loops, ok := l.loops(uses[k])
		if !ok {
			return false
		}
		if k.kind == OnPost {
			// A flat wall's wider circle goes first.
			slices.SortStableFunc(loops, func(a, b []Use) int { return cmp.Compare(l.ringSize(b), l.ringSize(a)) })
			l.Faces = append(l.Faces, Face{Kind: k.kind, Index: k.index, Loops: loops})
			continue
		}
		if k.kind == OnSide || k.kind == OnHole {
			if k.kind == OnSide && len(loops) != 1 || k.kind == OnHole && len(loops) != 2 {
				return false
			}
			l.Faces = append(l.Faces, Face{Kind: k.kind, Index: k.index, Loops: loops})
			continue
		}
		// A loop that runs counterclockwise, seen from outside, bounds a part of its own. The others are holes.
		end := k.index
		if k.kind == OnCone {
			end = l.Cones[k.index].End
		}
		var parts, holes [][]Use
		for _, loop := range loops {
			if (l.turns(loop) > 0) == (end == 1) {
				parts = append(parts, loop)
			} else {
				holes = append(holes, loop)
			}
		}
		if len(parts) == 0 || len(parts) > 1 && len(holes) != 0 {
			return false
		}
		for i, part := range parts {
			f := Face{Kind: k.kind, Index: k.index, Part: i, Loops: [][]Use{part}}
			if i == 0 {
				f.Loops = append(f.Loops, holes...)
			}
			l.Faces = append(l.Faces, f)
		}
	}
	return true
}

func (l *Layout) ringSize(loop []Use) float64 {
	e := l.Edges[loop[0].Edge]
	return mid(l.Posts[e.Post].Rings[e.Ring].Radius)
}

// ends are the corners that a use runs between.
func (l *Layout) ends(u Use) (from, to int) {
	e := l.Edges[u.Edge]
	if u.Forward {
		return e.From, e.To
	}
	return e.To, e.From
}

func (l *Layout) loops(uses []Use) ([][]Use, bool) {
	var out [][]Use
	next := map[int]Use{}
	for _, u := range uses {
		from, _ := l.ends(u)
		if from < 0 {
			out = append(out, []Use{u})
			continue
		}
		if _, twice := next[from]; twice {
			return nil, false
		}
		next[from] = u
	}
	for _, u := range uses {
		start, _ := l.ends(u)
		if _, open := next[start]; start < 0 || !open {
			continue
		}
		var loop []Use
		for at := start; ; {
			step, ok := next[at]
			if !ok {
				return nil, false
			}
			delete(next, at)
			loop = append(loop, step)
			if _, at = l.ends(step); at == start {
				break
			}
		}
		out = append(out, loop)
	}
	return out, true
}

// turns is twice the signed area inside a loop of an end or a cone, seen from above. An arc adds the segment over its chord.
func (l *Layout) turns(loop []Use) float64 {
	if e := l.Edges[loop[0].Edge]; e.From < 0 {
		if loop[0].Forward {
			return 1
		}
		return -1
	}
	sum := 0.0
	for _, u := range loop {
		from, to := l.ends(u)
		a, b := l.Corners[from].At, l.Corners[to].At
		sum += mid(a[0])*mid(b[1]) - mid(b[0])*mid(a[1])
		if e := l.Edges[u.Edge]; e.Kind == Arc {
			turn := l.turn(e)
			part := mid(l.Cones[e.Cone].At) * mid(l.Cones[e.Cone].At) * (turn - math.Sin(turn))
			if !u.Forward {
				part = -part
			}
			sum += part
		}
	}
	return sum
}

// turn is the angle an Arc covers, as held.
func (l *Layout) turn(e Edge) float64 {
	a, b := l.Corners[e.From].At, l.Corners[e.To].At
	turn := math.Atan2(mid(b[1]), mid(b[0])) - math.Atan2(mid(a[1]), mid(a[0]))
	if turn < 0 {
		turn += 2 * math.Pi
	}
	return turn
}
