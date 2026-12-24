package brepmodify

import (
	"slices"

	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/joinedwall"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// closedRim is the closed edge of view that e is one arc of, where c joined the
// walls that split it. src is the view's facet sources before the join, by face
// of b. ok is false unless selected holds every arc of that rim: a rim is
// blended whole or not at all.
func closedRim(c joinedwall.Walls, b, view *topo.Body, fp facetedrecord.Payload, src []int,
	selected []*topo.Edge, e *topo.Edge) (*topo.Edge, bool) {
	if c.Joined == nil || len(e.Faces) != 2 || e.Start == nil {
		return nil, false
	}
	index := make(map[*topo.Face]int, len(c.Joined))
	for i, f := range topobuild.Faces(b) {
		index[f] = i
	}
	pairOf := func(e *topo.Edge) ([2]int, bool) {
		if len(e.Faces) != 2 {
			return [2]int{}, false
		}
		i, okI := index[e.Faces[0]]
		j, okJ := index[e.Faces[1]]
		return [2]int{min(i, j), max(i, j)}, okI && okJ
	}
	// picked holds the face pairs every edge of which is selected.
	picked := map[[2]int]bool{}
	for _, edge := range topobuild.Edges(b) {
		if pair, ok := pairOf(edge); ok {
			all, seen := picked[pair]
			picked[pair] = slices.Contains(selected, edge) && (all || !seen)
		}
	}
	pair, ok := pairOf(e)
	if !ok || !picked[pair] {
		return nil, false
	}

	// Walk the view's boundary between the two joined faces from e's start.
	built := topobuild.Faces(view)
	owner := map[[2]int]int{} // the facet left of each directed mesh edge
	for t, tri := range fp.Tris {
		for k := range 3 {
			owner[[2]int{tri[k], tri[(k+1)%3]}] = t
		}
	}
	want := [2]int{c.Joined[pair[0]], c.Joined[pair[1]]}
	next := map[int]int{}
	faces := map[[2]int]struct{}{} // the view faces the walk lies between
	start := -1
	for t, tri := range fp.Tris {
		if c.Joined[src[t]] != want[0] {
			continue
		}
		for k := range 3 {
			from, to := tri[k], tri[(k+1)%3]
			twin, ok := owner[[2]int{to, from}]
			if !ok || c.Joined[src[twin]] != want[1] {
				continue
			}
			if _, branch := next[from]; branch {
				return nil, false
			}
			if !picked[[2]int{min(src[t], src[twin]), max(src[t], src[twin])}] {
				continue // left open, so a walk through it does not close
			}
			next[from] = to
			if fp.Verts[from] == e.Start.Position {
				start = from
			}
			faces[[2]int{fp.FaceOf[t], fp.FaceOf[twin]}] = struct{}{}
		}
	}
	if start < 0 || len(faces) != 1 {
		return nil, false
	}
	ring := map[r3.Vec]struct{}{}
	at := start
	for range len(next) {
		ring[fp.Verts[at]] = struct{}{}
		to, ok := next[at]
		if !ok {
			return nil, false
		}
		if at = to; at == start {
			break
		}
	}
	if at != start {
		return nil, false
	}
	var found *topo.Edge
	for between := range faces {
		for _, ve := range topobuild.Edges(view) {
			if len(ve.Faces) != 2 || ve.Start == nil || ve.Start != ve.End {
				continue
			}
			f, g := built[between[0]], built[between[1]]
			if ve.Faces[0] != f || ve.Faces[1] != g {
				if ve.Faces[0] != g || ve.Faces[1] != f {
					continue
				}
			}
			if _, on := ring[ve.Start.Position]; !on {
				continue
			}
			if found != nil {
				return nil, false
			}
			found = ve
		}
	}
	return found, found != nil
}

// uniqueEdges is edges without repeats, in order.
func uniqueEdges(edges []*topo.Edge) []*topo.Edge {
	out := make([]*topo.Edge, 0, len(edges))
	for _, e := range edges {
		if !slices.Contains(out, e) {
			out = append(out, e)
		}
	}
	return out
}
