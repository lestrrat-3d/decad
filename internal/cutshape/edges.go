package cutshape

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// EdgeMates pairs the edges of one shape of a body with those of the other. Where Pair maps the faces, only edges between
// the same two faces can be mates. The other shape can cut one curve in several pieces, so its edges between two faces are
// joined end to end into runs, and an edge has the one run that follows its curve (follows). Where Pair maps no faces, an
// edge has the one edge at its place, if that borders the same faces as far as their origins tell, and several arcs that
// run along one arc of the other shape are a set (joinArcs). Both ways a mate is the
// only candidate in both directions: no other edge follows its curve, and it follows no other one.
type EdgeMates struct {
	of map[*topo.Edge][]*topo.Edge
	// sets hold the edges that have mates only together. Between two paired faces they are those whose curves give no proof
	// one by one: the edges of one set and its runs are as many of each kind, open and closed, and both make up the whole
	// border between the same two faces. The others are the arcs of joinArcs.
	sets []edgeSet
	// foreign holds the edges of the other shape between two faces whose mates have no edge between them.
	foreign map[*topo.Edge]bool
}

type edgeSet struct {
	from, to []*topo.Edge
	// joined marks the arcs of joinArcs. Each is proven to be a part of the one edge of to, so that edge stands for no
	// selection of only some of them.
	joined bool
}

// NewEdgeMates pairs the edges of from with those of to.
func NewEdgeMates(from, to *topo.Body) EdgeMates {
	m := EdgeMates{of: map[*topo.Edge][]*topo.Edge{}}
	faces, paired := Pair(from, to)
	if !paired {
		near, far := topobuild.Edges(from), topobuild.Edges(to)
		for _, e := range near {
			o := theOneAt(e, far)
			if o != nil && theOneAt(o, near) == e && facesAgree(e, o, topobuild.Faces(to)) && facesAgree(o, e, topobuild.Faces(from)) {
				m.of[e] = []*topo.Edge{o}
			}
		}
		m.joinArcs(near, far, topobuild.Faces(from), topobuild.Faces(to))
		return m
	}
	type border [2]*topo.Face
	between := func(e *topo.Edge, named func(*topo.Face) *topo.Face) (s, turned border) {
		for i, f := range e.Faces[:min(len(e.Faces), len(s))] {
			s[i] = named(f)
		}
		return s, border{s[1], s[0]}
	}
	far := map[border][]*topo.Edge{}
	for _, e := range topobuild.Edges(to) {
		s, turned := between(e, func(f *topo.Face) *topo.Face { return f })
		if _, ok := far[turned]; ok {
			s = turned
		}
		far[s] = append(far[s], e)
	}
	var order []border
	near := map[border][]*topo.Edge{}
	for _, e := range topobuild.Edges(from) {
		s, turned := between(e, func(f *topo.Face) *topo.Face { return faces[f] })
		if _, ok := far[turned]; ok {
			s = turned
		}
		if len(near[s]) == 0 {
			order = append(order, s)
		}
		near[s] = append(near[s], e)
	}
	for _, s := range order {
		m.pair(near[s], runs(near[s], far[s]))
		delete(far, s)
	}
	m.foreign = map[*topo.Edge]bool{}
	for _, es := range far {
		for _, e := range es {
			m.foreign[e] = true
		}
	}
	return m
}

// joinArcs adds, for each arc of far that is still alone, the set of the several arcs of near that run along it end to
// end. One shape can keep a vertex on a circle, such as an operand's own seam, where the other has none.
func (m *EdgeMates) joinArcs(near, far []*topo.Edge, nearFaces, farFaces []*topo.Face) {
	mated := map[*topo.Edge]bool{}
	for _, to := range m.of {
		mated[to[0]] = true
	}
	for _, o := range far {
		c, round := o.Curve.(surfacegeom.Arc3)
		if !round || mated[o] {
			continue
		}
		var pieces []*topo.Edge
		for _, e := range near {
			_, round := e.Curve.(surfacegeom.Arc3)
			if round && len(m.of[e]) == 0 && onCircle(e, c.Center, c.Axis, c.Radius.Base(), 0) &&
				facesAgree(e, o, farFaces) && facesAgree(o, e, nearFaces) {
				pieces = append(pieces, e)
			}
		}
		var along []run
		for _, r := range runs([]*topo.Edge{o}, pieces) {
			if len(r.edges) > 1 && r.follows(o) {
				along = append(along, r)
			}
		}
		if len(along) != 1 || slices.ContainsFunc(far, func(other *topo.Edge) bool { return other != o && along[0].follows(other) }) {
			continue
		}
		m.sets = append(m.sets, edgeSet{from: along[0].edges, to: []*topo.Edge{o}, joined: true})
	}
}

// pair matches the edges between two faces with the runs of the other shape between their mates.
func (m *EdgeMates) pair(edges []*topo.Edge, rs []run) {
	var set edgeSet
	left := slices.Clone(rs)
	for _, e := range edges {
		at, n := -1, 0
		for i, r := range rs {
			if r.follows(e) {
				at, n = i, n+1
			}
		}
		if n == 1 && !slices.ContainsFunc(edges, func(o *topo.Edge) bool { return o != e && rs[at].follows(o) }) {
			m.of[e] = rs[at].edges
			left[at].edges = nil
			continue
		}
		switch e.Curve.(type) {
		case surfacegeom.Line3, surfacegeom.Circle3, surfacegeom.Arc3:
			return // its curve is known and no run follows it, so the border is not proven to be the same
		}
		set.from = append(set.from, e)
	}
	open := 0
	for _, e := range set.from {
		if e.Start != e.End {
			open++
		}
	}
	n := len(set.from)
	for _, r := range left {
		if r.edges == nil {
			continue
		}
		n--
		if !r.closed() {
			open--
		}
		set.to = append(set.to, r.edges...)
	}
	if len(set.from) > 0 && n == 0 && open == 0 {
		m.sets = append(m.sets, set)
	}
}

// Of returns the mates of picked. ok is false where an edge has no proven mate. An edge of a set has one only where the
// whole set is picked.
func (m EdgeMates) Of(picked []*topo.Edge) (mates map[*topo.Edge]bool, ok bool) {
	mates, wanted := map[*topo.Edge]bool{}, map[*topo.Edge]bool{}
	for _, e := range picked {
		if len(m.of[e]) == 0 {
			wanted[e] = true
		}
		for _, o := range m.of[e] {
			mates[o] = true
		}
	}
	for _, s := range m.sets {
		if len(wanted) == 0 || slices.ContainsFunc(s.from, func(e *topo.Edge) bool { return !wanted[e] }) {
			continue
		}
		for _, e := range s.from {
			delete(wanted, e)
		}
		for _, o := range s.to {
			mates[o] = true
		}
	}
	return mates, len(wanted) == 0
}

// OnlyAdds reports whether found, edges of the other shape, holds every edge of taken, and beyond those only edges that
// are the mate of no edge for certain: no edge lies between the mates of their faces. An edge that merely has no proven
// mate can still be the counterpart of another edge.
func (m EdgeMates) OnlyAdds(found []*topo.Edge, taken map[*topo.Edge]bool) bool {
	left := len(taken)
	for _, e := range found {
		if taken[e] {
			left--
		} else if !m.foreign[e] {
			return false
		}
	}
	return left == 0
}

// Allow reports whether found, edges of the other shape, can be the counterparts of picked as far as the proven mates tell:
// it holds the mates of every picked edge, and of no other one. The edges of a set tell only where all or none of them are
// picked, and joined arcs always: found cannot hold the whole arc where only some of them are picked.
func (m EdgeMates) Allow(picked, found []*topo.Edge) bool {
	agree := func(from, to []*topo.Edge, joined bool) bool {
		n := 0
		for _, e := range from {
			if slices.Contains(picked, e) {
				n++
			}
		}
		some := n > 0 && n < len(from)
		if some && !joined {
			return true
		}
		return !slices.ContainsFunc(to, func(o *topo.Edge) bool { return slices.Contains(found, o) != (n > 0 && !some) })
	}
	for e, to := range m.of {
		if !agree([]*topo.Edge{e}, to, false) {
			return false
		}
	}
	return !slices.ContainsFunc(m.sets, func(s edgeSet) bool { return !agree(s.from, s.to, s.joined) })
}

// Covers reports whether found, edges of the other shape, leaves no picked edge out. It holds every mate of a picked
// edge, and beyond those at least one edge for each picked edge that has none; the mate of an edge that was not picked
// is not one of them. The edges of a set have mates only where the whole set is picked, so each picked edge of a partly
// picked set is one that has none. found covers nothing where it holds the whole arc of joined arcs and only some of them
// are picked: a caller acts on all of found.
func (m EdgeMates) Covers(picked, found []*topo.Edge) bool {
	mates, unmated := map[*topo.Edge]bool{}, map[*topo.Edge]bool{}
	for _, e := range picked {
		if len(m.of[e]) == 0 {
			unmated[e] = true
		}
		for _, o := range m.of[e] {
			mates[o] = true
		}
	}
	others := map[*topo.Edge]bool{}
	for e, to := range m.of {
		if !slices.Contains(picked, e) {
			for _, o := range to {
				others[o] = true
			}
		}
	}
	for _, s := range m.sets {
		left := slices.ContainsFunc(s.from, func(e *topo.Edge) bool { return !slices.Contains(picked, e) })
		some := slices.ContainsFunc(s.from, func(e *topo.Edge) bool { return slices.Contains(picked, e) })
		if some && left && s.joined && slices.Contains(found, s.to[0]) {
			return false
		}
		if !some {
			for _, o := range s.to {
				others[o] = true
			}
		}
		if left {
			continue
		}
		for _, e := range s.from {
			delete(unmated, e)
		}
		for _, o := range s.to {
			mates[o] = true
		}
	}
	held, spare := 0, 0
	for _, o := range found {
		switch {
		case mates[o]:
			held++
		case !others[o]:
			spare++
		}
	}
	return held == len(mates) && spare >= len(unmated)
}

// run is a chain of edges joined end to end, in order from start to end. The two are one vertex where it is closed.
type run struct {
	edges      []*topo.Edge
	start, end *topo.Vertex
}

func (r run) closed() bool { return r.start == r.end }

// runs joins the edges of far that share a vertex. It does not join them where an open edge of near ends, or where more
// than two of them meet.
func runs(near, far []*topo.Edge) []run {
	at := map[*topo.Vertex][]*topo.Edge{}
	for _, e := range far {
		at[e.Start] = append(at[e.Start], e)
		if e.End != e.Start {
			at[e.End] = append(at[e.End], e)
		}
	}
	through := func(v *topo.Vertex) bool {
		return len(at[v]) == 2 && !slices.ContainsFunc(near, func(e *topo.Edge) bool {
			return e.Start != e.End && (sameSpot(v, e.Start) || sameSpot(v, e.End))
		})
	}
	used := map[*topo.Edge]bool{}
	var out []run
	for _, first := range far {
		if used[first] {
			continue
		}
		used[first] = true
		r := run{edges: []*topo.Edge{first}, start: first.Start, end: first.End}
		grow := func(v *topo.Vertex, add func(*topo.Edge)) *topo.Vertex {
			for r.start != r.end && through(v) {
				i := slices.IndexFunc(at[v], func(e *topo.Edge) bool { return !used[e] })
				if i < 0 {
					return v
				}
				e := at[v][i]
				used[e] = true
				add(e)
				if e.Start == v {
					v = e.End
				} else {
					v = e.Start
				}
				if v == r.start || v == r.end {
					return v
				}
			}
			return v
		}
		r.end = grow(r.end, func(e *topo.Edge) { r.edges = append(r.edges, e) })
		if r.start != r.end {
			r.start = grow(r.start, func(e *topo.Edge) { r.edges = slices.Insert(r.edges, 0, e) })
		}
		out = append(out, r)
	}
	return out
}

// follows reports whether r runs along the whole of e and nowhere else: both have the same ends or both are closed, and
// the pieces of r cover the line, arc or circle of e in order, each once. A piece of another curve gives no proof, nor
// does any other curve of e. Nor is there proof where the places of the corners are known too roughly for the size of a
// line or an arc: another edge can then have the same corners.
func (r run) follows(e *topo.Edge) bool {
	if r.closed() != (e.Start == e.End) {
		return false
	}
	along, against := sameSpot(r.start, e.Start) && sameSpot(r.end, e.End), sameSpot(r.start, e.End) && sameSpot(r.end, e.Start)
	if !r.closed() && along == against { // where both hold, the ends are too close to tell the way round
		return false
	}
	slack := spread(e.Start, e.End)
	r.steps(func(_ *topo.Edge, from, to *topo.Vertex) bool {
		slack = max(slack, spread(from, e.Start), spread(from, e.End), spread(to, e.Start), spread(to, e.End))
		return true
	})
	span := e.End.Position.Sub(e.Start.Position)
	if !r.closed() && !outweighs(span.Len(), slack) {
		return false
	}
	switch c := e.Curve.(type) {
	case surfacegeom.Line3:
		way, ok := span.Normalize()
		if against {
			way = way.Scale(-1)
		}
		return ok && r.steps(func(o *topo.Edge, from, to *topo.Vertex) bool {
			_, straight := o.Curve.(surfacegeom.Line3)
			return straight && to.Position.Sub(from.Position).Dot(way) > 0 &&
				to.Position.Sub(e.Start.Position).Cross(way).Len() <= slack
		})
	case surfacegeom.Circle3:
		if len(r.edges) == 1 {
			_, ok := r.edges[0].Curve.(surfacegeom.Circle3)
			return ok && onCircle(r.edges[0], c.Center, c.Axis, c.Radius.Base(), slack)
		}
		sweep, ok := r.sweep(c.Center, c.Axis, c.Radius.Base(), slack)
		return ok && math.Abs(math.Abs(sweep)-2*math.Pi) < 1
	case surfacegeom.Arc3:
		sweep, ok := r.sweep(c.Center, c.Axis, c.Radius.Base(), slack)
		if against {
			sweep = -sweep
		}
		// With the ends the same, another way round differs by whole turns.
		return ok && math.Abs(sweep-turn(c.Center, c.Axis, e.Start, e.End)) < 1
	}
	return false
}

// steps calls each for every edge of r in order, with the vertices it runs from and to, until one gives false.
func (r run) steps(each func(e *topo.Edge, from, to *topo.Vertex) bool) bool {
	at := r.start
	for _, e := range r.edges {
		to := e.End
		if at != e.Start {
			to = e.Start
		}
		if !each(e, at, to) {
			return false
		}
		at = to
	}
	return true
}

// sweep is the angle about axis from the start of r to its end, each arc read about its own centre. ok is false unless
// every edge of r is an arc of the given circle, all go the same way round, and the ends of each lie clear of each other.
func (r run) sweep(centre, axis r3.Vec, radius, slack float64) (sum float64, ok bool) {
	ok = r.steps(func(o *topo.Edge, from, _ *topo.Vertex) bool {
		c, round := o.Curve.(surfacegeom.Arc3)
		if !round || !outweighs(o.End.Position.Sub(o.Start.Position).Len(), slack) || !onCircle(o, centre, axis, radius, slack) {
			return false
		}
		a := turn(c.Center, c.Axis, o.Start, o.End)
		if (c.Axis.Dot(axis) > 0) != (from == o.Start) {
			a = -a
		}
		if sum*a < 0 {
			return false
		}
		sum += a
		return true
	})
	return sum, ok
}

// outweighs reports whether slack is under a sixteenth of a length. Then a centre that slack moves to the other side of an
// arc's chord leaves an arc of nearly half a turn, at the same place within twice the slack, and no other arc has the
// ends of e. The bound cannot be much smaller: a mesh knows its corners to its chord error only.
func outweighs(length, slack float64) bool { return 16*slack <= length }

// turn is the angle from a to b counter-clockwise about axis, from 0 to a whole turn.
func turn(centre, axis r3.Vec, a, b *topo.Vertex) float64 {
	u, w := a.Position.Sub(centre), b.Position.Sub(centre)
	angle := math.Atan2(axis.Dot(u.Cross(w)), u.Dot(w))
	if angle < 0 {
		angle += 2 * math.Pi
	}
	return angle
}

// onCircle reports whether o, an arc or a circle, has the given centre, axis and radius up to rounding. Both shapes hold
// the circle itself, so what the corners are known to does not excuse a difference: it could be a tilt about the chord.
// slack is that of the corners, which must be small against the radius.
func onCircle(o *topo.Edge, centre, axis r3.Vec, radius, slack float64) bool {
	var c, a r3.Vec
	var r float64
	switch k := o.Curve.(type) {
	case surfacegeom.Circle3:
		c, a, r = k.Center, k.Axis, k.Radius.Base()
	case surfacegeom.Arc3:
		c, a, r = k.Center, k.Axis, k.Radius.Base()
	default:
		return false
	}
	const ulps = 0x1p-48
	rounding := ulps * (centre.Len() + radius)
	return outweighs(radius, slack) && c.Sub(centre).Len() <= rounding && math.Abs(r-radius) <= rounding && a.Cross(axis).Len() <= ulps
}

// spread is how far the held places of one point of a and one of b may lie apart.
func spread(a, b *topo.Vertex) float64 {
	return 0x1p-40*(1+a.Position.Len()) + a.Bound.Base() + b.Bound.Base()
}

func sameSpot(a, b *topo.Vertex) bool { return a.Position.Sub(b.Position).Len() <= spread(a, b) }

// facesAgree reports whether o borders a face with the origins of each face of e, where any face of all, the shape of o,
// has them. A face whose origins the other shape does not have says nothing.
func facesAgree(e, o *topo.Edge, all []*topo.Face) bool {
	return !slices.ContainsFunc(e.Faces, func(f *topo.Face) bool {
		same := func(g *topo.Face) bool { return topobuild.SameOrigins(f.Origins, g.Origins) }
		return slices.ContainsFunc(all, same) && !slices.ContainsFunc(o.Faces, same)
	})
}

// theOneAt is the one edge of all that runs along the whole of e, or nil where there is none or more than one.
func theOneAt(e *topo.Edge, all []*topo.Edge) *topo.Edge {
	var at *topo.Edge
	for _, o := range all {
		if (run{edges: []*topo.Edge{o}, start: o.Start, end: o.End}).follows(e) {
			if at != nil {
				return nil
			}
			at = o
		}
	}
	return at
}
