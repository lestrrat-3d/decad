package brepmodify

import (
	"context"
	"math"
	"slices"
	"strings"

	"github.com/lestrrat-3d/decad/internal/boolupstream"
	"github.com/lestrrat-3d/decad/internal/edgewedge"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/joinedwall"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/retainedblend"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// This file fillets a selection that holds a mixed corner: three selected straight edges square to one another at one
// vertex, two whose material wedge is of one kind and one of the other, as at the shoulder of a notch
// (agent-docs/modify-design.md Part R §8.6). The odd edges are filleted first. Each such fillet leaves an arc on the face
// the other two edges share, and those two edges and the arc are then filleted as one tangent chain, which rounds the
// corner with a torus of major radius 2r and tube radius r.

// mixedCorner is one such corner: its odd edge and the two others.
type mixedCorner struct {
	odd  *topo.Edge
	like [2]*topo.Edge
}

// MixedCornerFillet fillets b's selection in two steps where it holds mixed corners whose odd edges are all of one
// wedge. matched is false, with no error, where it does not apply or a step refuses, and the caller keeps its own
// refusal. The two steps' faces are named under two producers, so the result spans two.
func MixedCornerFillet(ctx context.Context, env topo.Env, b *topo.Body, call FilletCall) (Result, bool, error) {
	if call.RDelta != 0 {
		return Result{}, false, nil
	}
	corners, odd, rest, ok := planMixedCorners(call.Edges)
	if !ok {
		return Result{}, false, nil
	}
	first := call
	first.Edges = odd
	one, ok := filletStep(ctx, env, b, first)
	if !ok {
		return Result{}, false, ctx.Err()
	}
	chain, ok := chainAfter(one, firstStepFaces(one, b, env.Ref), corners, rest)
	if !ok {
		return Result{}, false, nil
	}
	second := call
	second.Edges = chain
	next := env
	next.Ref++
	two, ok := filletStep(ctx, next, one, second)
	if !ok {
		// The chain runs through an arc, which the exact routes do not take; the faceted view of the first step does.
		two, ok = filletView(ctx, next, one, second)
	}
	if !ok {
		return Result{}, false, ctx.Err()
	}
	return Result{Body: two, Span: 2}, true, nil
}

// filletStep fillets one of the two selections and keeps the receiver's face names. ok is false where it refuses or
// would take more than one producer.
func filletStep(ctx context.Context, env topo.Env, b *topo.Body, call FilletCall) (*topo.Body, bool) {
	res, err := Fillet(ctx, env, b, call)
	if err != nil || res.Body == nil || res.Span > 1 {
		return nil, false
	}
	if err := boolupstream.AttachBlended(ctx, res.Body, b); err != nil {
		return nil, false
	}
	return res.Body, true
}

// filletView is filletStep on the faceted view of b, by the retained edge blend.
func filletView(ctx context.Context, env topo.Env, b *topo.Body, call FilletCall) (*topo.Body, bool) {
	out, matched, err := retainedViewBlend(ctx, env, call.Hooks, b, call.Edges, nil, nil, nil, nil, joinedwall.Walls{},
		func(view *topo.Body, fp facetedrecord.Payload, edges []*topo.Edge, _ map[*topo.Edge]*topo.Face) (*topo.Body, bool, error) {
			return retainedblend.Fillet(ctx, env, view, fp, edges, call.R, 0)
		})
	if err != nil || !matched || out == nil {
		return nil, false
	}
	if err := boolupstream.AttachBlended(ctx, out, b); err != nil {
		return nil, false
	}
	return out, true
}

// planMixedCorners finds the mixed corners of the selection and splits it into the edges of the odd wedge and the rest.
// ok is false without such a corner, where two corners differ in their odd wedge, where an edge's wedge is not
// decided, or where more than one edge is of the odd wedge: with one, every face the first step records as its fillet
// is that edge's.
func planMixedCorners(edges []*topo.Edge) (corners []mixedCorner, odd, rest []*topo.Edge, ok bool) {
	at := map[*topo.Vertex][]*topo.Edge{}
	var order []*topo.Vertex
	wedges := make(map[*topo.Edge]edgewedge.Wedge, len(edges))
	for _, e := range edges {
		if _, line := e.Curve.(surfacegeom.Line3); !line || e.Start == nil || e.End == nil {
			return nil, nil, nil, false
		}
		w := edgewedge.Of(e)
		if w == edgewedge.Undecided {
			return nil, nil, nil, false
		}
		wedges[e] = w
		for _, v := range []*topo.Vertex{e.Start, e.End} {
			if at[v] == nil {
				order = append(order, v)
			}
			at[v] = append(at[v], e)
		}
	}
	oddWedge := edgewedge.Undecided
	for _, v := range order {
		es := at[v]
		if len(es) != 3 || !square(es) {
			continue
		}
		for i, e := range es {
			a, c := es[(i+1)%3], es[(i+2)%3]
			if wedges[a] != wedges[c] || wedges[e] == wedges[a] {
				continue
			}
			if oddWedge != edgewedge.Undecided && oddWedge != wedges[e] {
				return nil, nil, nil, false
			}
			oddWedge = wedges[e]
			corners = append(corners, mixedCorner{odd: e, like: [2]*topo.Edge{a, c}})
		}
	}
	if len(corners) == 0 {
		return nil, nil, nil, false
	}
	for _, e := range edges {
		if wedges[e] == oddWedge {
			odd = append(odd, e)
		} else {
			rest = append(rest, e)
		}
	}
	return corners, odd, rest, len(odd) == 1
}

// square reports whether the three edges run square to one another.
func square(es []*topo.Edge) bool {
	for i, e := range es {
		d, o := e.End.Position.Sub(e.Start.Position), es[(i+1)%3].End.Position.Sub(es[(i+1)%3].Start.Position)
		if math.Abs(d.Dot(o)) > 1e-9*d.Len()*o.Len() {
			return false
		}
	}
	return true
}

// chainAfter finds on the body of the first step what is left of the other edges, and at each mixed corner the arc that
// joins its two. The arc is one that borders a face made reports as the first step's own fillet, and shares a vertex with each of the two. An edge is taken only on proof that it is what is left of a selected one: that one runs exactly along
// an axis between exact vertices, and the edge is held on the same line bit for bit, between its ends, between faces
// that look the same two ways. ok is
// false where an edge or an arc is not there exactly once, or where two selected edges would take the same one.
func chainAfter(b *topo.Body, made func(*topo.Face) bool, corners []mixedCorner, rest []*topo.Edge) ([]*topo.Edge, bool) {
	all := topobuild.Edges(b)
	left := make(map[*topo.Edge]*topo.Edge, len(rest))
	taken := make(map[*topo.Edge]bool, len(rest))
	chain := make([]*topo.Edge, 0, len(rest)+len(corners))
	for _, e := range rest {
		var found *topo.Edge
		for _, o := range all {
			if !remains(o, e) {
				continue
			}
			if found != nil {
				return nil, false
			}
			found = o
		}
		if found == nil || taken[found] {
			return nil, false
		}
		taken[found] = true
		left[e] = found
		chain = append(chain, found)
	}
	for _, c := range corners {
		a, o := left[c.like[0]], left[c.like[1]]
		var arc *topo.Edge
		for _, candidate := range all {
			if _, ok := candidate.Curve.(surfacegeom.Arc3); !ok || !joins(candidate, a, o) || !slices.ContainsFunc(candidate.Faces, made) {
				continue
			}
			if arc != nil {
				return nil, false
			}
			arc = candidate
		}
		if arc == nil || taken[arc] {
			return nil, false
		}
		taken[arc] = true
		chain = append(chain, arc)
	}
	return chain, true
}

// remains reports whether o is what is left of the straight edge e.
func remains(o, e *topo.Edge) bool {
	axis, ok := axisOf(e)
	if !ok || e.Start.Bound.Base() != 0 || e.End.Bound.Base() != 0 {
		return false
	}
	if along, ok := axisOf(o); !ok || along != axis {
		return false
	}
	from, to := components(e.Start.Position), components(e.End.Position)
	for _, v := range []*topo.Vertex{o.Start, o.End} {
		at := components(v.Position)
		for i := range at {
			if i == axis && (at[i] < min(from[i], to[i]) || at[i] > max(from[i], to[i])) {
				return false
			}
			if i != axis && at[i] != from[i] {
				return false
			}
		}
	}
	a, b, ok := normals(e)
	c, d, okLeft := normals(o)
	return ok && okLeft && (a == c && b == d || a == d && b == c)
}

// axisOf is the world axis the held straight edge e runs along exactly.
func axisOf(e *topo.Edge) (int, bool) {
	if _, line := e.Curve.(surfacegeom.Line3); !line || e.Start == nil || e.End == nil {
		return 0, false
	}
	from, to := components(e.Start.Position), components(e.End.Position)
	axis, n := 0, 0
	for i := range from {
		if from[i] != to[i] {
			axis, n = i, n+1
		}
	}
	return axis, n == 1
}

func components(v r3.Vec) [3]float64 { return [3]float64{v.X, v.Y, v.Z} }

// outward is the outward normal of a planar face.
func outward(f *topo.Face) (r3.Vec, bool) {
	plane, ok := f.Surface.(surfacegeom.Plane)
	if !ok {
		return r3.Vec{}, false
	}
	if f.Reversed {
		return plane.Frame.N().Scale(-1), true
	}
	return plane.Frame.N(), true
}

// normals are the outward normals of the two planar faces beside e.
func normals(e *topo.Edge) (a, b r3.Vec, ok bool) {
	if len(e.Faces) != 2 {
		return a, b, false
	}
	a, first := outward(e.Faces[0])
	b, second := outward(e.Faces[1])
	return a, b, first && second
}

// firstStepFaces tells the faces of one that the fillet of source under the producer ref made itself. The producer and
// the role alone do not tell: a rewritten brep record reissues the roles of the fillets it carries under the new
// producer, which boolupstream.MadeByBlend tells apart by the source face's number. A faceted result keeps carried
// faces under their own producers, so the producer tells there.
func firstStepFaces(one, source *topo.Body, ref provenance.Producer) func(*topo.Face) bool {
	made := boolupstream.MadeByBlend(one, source)
	if _, faceted := one.Payload.(facetedrecord.Payload); faceted {
		made = func(*topo.Face) bool { return true }
	}
	return func(f *topo.Face) bool {
		return made(f) && slices.ContainsFunc(f.Origins, func(o provenance.Ref) bool {
			return o.Producer == ref && strings.HasPrefix(o.Role, "fillet(")
		})
	}
}

// joins reports whether arc runs from a vertex of a to a vertex of b.
func joins(arc, a, b *topo.Edge) bool {
	touches := func(v *topo.Vertex, e *topo.Edge) bool { return v != nil && (v == e.Start || v == e.End) }
	return touches(arc.Start, a) && touches(arc.End, b) || touches(arc.Start, b) && touches(arc.End, a)
}
