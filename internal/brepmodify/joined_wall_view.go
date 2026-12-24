package brepmodify

import (
	"context"
	"slices"

	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/joinedwall"
	"github.com/lestrrat-3d/decad/internal/retainedblend"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// joinedFacetBlend runs blend on b, a mesh body, restated with the wall pieces
// of each cylinder joined into one face. A Boolean whose operand is a stacked
// BRep keeps a face for each piece a level cut, and a rim split between pieces
// has no blend of its own. ok is false when no selected edge lies on such a
// piece or the blend builds nothing; the caller then keeps its own refusal.
func joinedFacetBlend(ctx context.Context, env topo.Env, hooks Hooks, b *topo.Body, edges []*topo.Edge,
	refs map[*topo.Edge]*topo.Face, blend viewBlendFunc,
) (*topo.Body, bool) {
	walls := joinedwall.OfRetained(b)
	split := false
	for i, f := range topobuild.Faces(b) {
		split = split || walls.Joins(i) && slices.ContainsFunc(edges, func(e *topo.Edge) bool { return slices.Contains(e.Faces, f) })
	}
	if !split || ctx.Err() != nil {
		return nil, false
	}
	whole, _ := walls.Join()
	out, matched, err := retainedViewBlend(ctx, env, hooks, b, edges, refs, nil, nil, nil, whole, blend)
	return out, matched && err == nil
}

// JoinedFacetFillet is Fillet on that view of a mesh body, for a selection every
// other route refuses, so a body those routes build keeps its result.
func JoinedFacetFillet(ctx context.Context, env topo.Env, b *topo.Body, call FilletCall) (Result, bool) {
	if _, ok := b.Payload.(facetedrecord.Payload); !ok {
		return Result{}, false
	}
	out, ok := joinedFacetBlend(ctx, env, call.Hooks, b, call.Edges, nil,
		func(view *topo.Body, fp facetedrecord.Payload, edges []*topo.Edge, _ map[*topo.Edge]*topo.Face) (*topo.Body, bool, error) {
			return retainedblend.Fillet(ctx, env, view, fp, edges, call.R, call.RDelta)
		})
	return Result{Body: out}, ok
}

// JoinedFacetChamfer is JoinedFacetFillet for a Chamfer.
func JoinedFacetChamfer(ctx context.Context, env topo.Env, b *topo.Body, call ChamferCall) (Result, bool) {
	if _, ok := b.Payload.(facetedrecord.Payload); !ok {
		return Result{}, false
	}
	var refs map[*topo.Edge]*topo.Face
	if call.Asym != nil {
		refs = call.Asym.Refs
	}
	out, ok := joinedFacetBlend(ctx, env, call.Hooks, b, call.Edges, refs,
		func(view *topo.Body, fp facetedrecord.Payload, edges []*topo.Edge, refs map[*topo.Edge]*topo.Face) (*topo.Body, bool, error) {
			var ref *retainedblend.Reference
			if call.Asym != nil {
				ref = &retainedblend.Reference{Refs: refs, Other: call.Asym.Other, OtherDelta: call.Asym.OtherDelta}
			}
			return retainedblend.Chamfer(ctx, env, view, fp, edges, call.D, call.DDelta, ref)
		})
	return Result{Body: out}, ok
}

// joinedRim is the edge of view that e is one arc of, where c joined the walls
// that split it: a closed rim, or an arc that ends where another face cuts it.
// src is the view's facet sources before the join, by face of b. ok is false
// unless selected holds every piece of that edge: an edge is blended whole or
// not at all.
func joinedRim(c joinedwall.Walls, b, view *topo.Body, fp facetedrecord.Payload, src []int,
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
	next, prev := map[int]int{}, map[int]int{}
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
				continue // a walk ends here, short of the view edge's own end
			}
			if _, meet := prev[to]; meet {
				return nil, false
			}
			next[from], prev[to] = to, from
			switch e.Start.Position {
			case fp.Verts[from]:
				start = from
			case fp.Verts[to]:
				start = to // the last vertex of an open walk
			}
			faces[[2]int{fp.FaceOf[t], fp.FaceOf[twin]}] = struct{}{}
		}
	}
	if start < 0 || len(faces) != 1 {
		return nil, false
	}
	// Back to the walk's first vertex, then along it. A closed walk returns to e's start.
	first := start
	for from, ok := prev[first]; ok && from != start; from, ok = prev[first] {
		first = from
	}
	if _, open := prev[first]; open {
		first = start
	}
	walk := map[r3.Vec]struct{}{fp.Verts[first]: {}}
	last := first
	for to, ok := next[last]; ok; to, ok = next[last] {
		last = to
		walk[fp.Verts[last]] = struct{}{}
		if last == first {
			break
		}
	}
	var found *topo.Edge
	for between := range faces {
		for _, ve := range topobuild.Edges(view) {
			if len(ve.Faces) != 2 || ve.Start == nil || (ve.Start == ve.End) != (first == last) {
				continue
			}
			f, g := built[between[0]], built[between[1]]
			if ve.Faces[0] != f || ve.Faces[1] != g {
				if ve.Faces[0] != g || ve.Faces[1] != f {
					continue
				}
			}
			if _, on := walk[ve.Start.Position]; !on {
				continue
			}
			if s, t := ve.Start.Position, ve.End.Position; first != last &&
				(s != fp.Verts[first] || t != fp.Verts[last]) && (s != fp.Verts[last] || t != fp.Verts[first]) {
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
