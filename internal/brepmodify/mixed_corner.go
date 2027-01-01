package brepmodify

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boolupstream"
	"github.com/lestrrat-3d/decad/internal/edgewedge"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/joinedwall"
	"github.com/lestrrat-3d/decad/internal/retainedblend"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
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
	chain, ok := chainAfter(one, corners, rest)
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
// ok is false without such a corner, where two corners differ in their odd wedge, or where an edge's wedge is not
// decided.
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
	return corners, odd, rest, true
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
// joins its two. ok is false where one of them is not there exactly once.
func chainAfter(b *topo.Body, corners []mixedCorner, rest []*topo.Edge) ([]*topo.Edge, bool) {
	all := topobuild.Edges(b)
	left := make(map[*topo.Edge]*topo.Edge, len(rest))
	chain := make([]*topo.Edge, 0, len(rest)+len(corners))
	for _, e := range rest {
		var found *topo.Edge
		for _, o := range all {
			if !within(o, e) {
				continue
			}
			if found != nil {
				return nil, false
			}
			found = o
		}
		if found == nil {
			return nil, false
		}
		left[e] = found
		chain = append(chain, found)
	}
	for _, c := range corners {
		a, o := left[c.like[0]], left[c.like[1]]
		var arc *topo.Edge
		for _, candidate := range all {
			if _, ok := candidate.Curve.(surfacegeom.Arc3); !ok || !joins(candidate, a, o) {
				continue
			}
			if arc != nil {
				return nil, false
			}
			arc = candidate
		}
		if arc == nil {
			return nil, false
		}
		if !slices.Contains(chain, arc) {
			chain = append(chain, arc)
		}
	}
	return chain, true
}

// vertexSlack is how far apart two readings of one vertex may lie.
func vertexSlack(a, b *topo.Vertex) float64 {
	return 0x1p-40*(1+a.Position.Len()) + a.Bound.Base() + b.Bound.Base()
}

// within reports whether the straight edge o lies along the straight edge e, between its ends.
func within(o, e *topo.Edge) bool {
	if _, line := o.Curve.(surfacegeom.Line3); !line || o.Start == nil || o.End == nil {
		return false
	}
	from, along := e.Start.Position, e.End.Position.Sub(e.Start.Position)
	unit, ok := along.Normalize()
	if !ok {
		return false
	}
	for _, v := range []*topo.Vertex{o.Start, o.End} {
		slack := vertexSlack(v, e.Start) + e.End.Bound.Base()
		d := v.Position.Sub(from)
		t := d.Dot(unit)
		if off := d.Sub(unit.Scale(t)); off.Len() > slack || t < -slack || t > along.Len()+slack {
			return false
		}
	}
	return true
}

// joins reports whether arc runs from an end of a to an end of b.
func joins(arc, a, b *topo.Edge) bool {
	if arc.Start == nil || arc.End == nil {
		return false
	}
	touches := func(v *topo.Vertex, e *topo.Edge) bool {
		near := func(w *topo.Vertex) bool {
			return v.Position.Sub(w.Position).Len() <= vertexSlack(v, w)
		}
		return near(e.Start) || near(e.End)
	}
	return touches(arc.Start, a) && touches(arc.End, b) || touches(arc.Start, b) && touches(arc.End, a)
}
