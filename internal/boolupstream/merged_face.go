package boolupstream

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/clearance"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// mergedOrigins lists the names of every face of on that is proven to share area
// with f (clearance.CoplanarRelation), each once. All of them lie on f's surface,
// on its side. ok is false where none is proven to, as for every face that is not flat.
func mergedOrigins(ctx context.Context, f *topo.Face, on []*topo.Face) ([]provenance.Ref, bool, error) {
	var out []provenance.Ref
	in, bound, ok := flatCarrier(f)
	if !ok {
		return nil, false, nil
	}
	for _, g := range on {
		other, otherBound, ok := flatCarrier(g)
		if !ok {
			continue
		}
		shared, err := shareArea(ctx, *in, *other, bound+otherBound)
		if err != nil {
			return nil, false, err
		}
		if !shared {
			continue
		}
		names, _ := originsOf(g)
		for _, ref := range names {
			if !slices.Contains(out, ref) {
				out = append(out, ref)
			}
		}
	}
	return out, len(out) > 0, nil
}

// shareArea reports that two faces of one plane are proven to share area. bound
// covers what the vertices of both outlines state. The proof looks from points
// of its second face carried into the first one's frame, where a mirrored outline
// loses its inside, so an open answer is asked for the other way round too.
func shareArea(ctx context.Context, f, g clearance.CFace, bound float64) (bool, error) {
	// The proof keeps Region.Tol, 1e-9 of the scale, from every edge.
	f.Region.Scale = max(f.Region.Scale, 4*bound*1e9)
	g.Region.Scale = max(g.Region.Scale, 4*bound*1e9)
	for _, pair := range [...][2]*clearance.CFace{{&f, &g}, {&g, &f}} {
		shared, _, err := clearance.CoplanarRelation(proofbound.NewWorkBudget(ctx), pair[0], pair[1])
		if err != nil || shared != 0 {
			return shared == 1, err
		}
	}
	return false, nil
}

// flatCarrier is f as a trimmed plane, with the largest stated bound of its
// vertices. ok is false for a face that is not flat, and for an outline with an
// edge other than a line, an arc or a circle.
func flatCarrier(f *topo.Face) (*clearance.CFace, float64, bool) {
	plane, ok := f.Surface.(surfacegeom.Plane)
	if !ok || f.RetainedTag {
		return nil, 0, false
	}
	out := &clearance.CFace{Kind: clearance.CkPlane, O: plane.Frame.Origin(), U: plane.Frame.U(), V: plane.Frame.V(), N: plane.Frame.N()}
	elems, bound, ok := flatEdges(out, f)
	if !ok {
		return nil, 0, false
	}
	out.Region = clearance.NewRegion2(elems)
	if _, ok := out.Region.InteriorPoint(); ok {
		return out, bound, true
	}
	// A region's inside is left of its edges. A bottom cap's outline runs the other
	// way about the cap's own frame than a top cap's, so it is read in the mirrored one.
	out.V, out.N = out.V.Scale(-1), out.N.Scale(-1)
	elems, _, ok = flatEdges(out, f)
	out.Region = clearance.NewRegion2(elems)
	return out, bound, ok
}

// flatEdges is f's outline in on's frame, with the largest stated bound of its vertices.
func flatEdges(on *clearance.CFace, f *topo.Face) ([]survey2d.SurveyElem, float64, bool) {
	var elems []survey2d.SurveyElem
	bound := 0.0
	for _, l := range f.Loops {
		for _, c := range l.CoEdges {
			bound = max(bound, c.Edge.Start.Bound.Base(), c.Edge.End.Bound.Base())
			elem, ok := flatEdge(on, c)
			if !ok {
				return nil, 0, false
			}
			elems = append(elems, elem)
		}
	}
	return elems, bound, true
}

func flatEdge(on *clearance.CFace, c topo.CoEdge) (survey2d.SurveyElem, bool) {
	arc := func(centre, axis r3.Vec, radius, turn float64, closed bool) (survey2d.SurveyElem, bool) {
		x, y := on.PlaneCoords(centre)
		sx, sy := on.PlaneCoords(c.Edge.Start.Position)
		from := math.Atan2(sy-y, sx-x)
		to := from + math.Copysign(turn, axis.Dot(on.N))
		if !c.Forward {
			from, to = to, from
		}
		return survey2d.ArcElem(x, y, radius, from, to, closed)
	}
	switch curve := c.Edge.Curve.(type) {
	case surfacegeom.Line3:
		ax, ay := on.PlaneCoords(topobuild.CoEdgeStart(c).Position)
		bx, by := on.PlaneCoords(topobuild.CoEdgeEnd(c).Position)
		return survey2d.LineElem(ax, ay, bx, by)
	case surfacegeom.Circle3:
		return arc(curve.Center, curve.Axis, curve.Radius.Base(), 2*math.Pi, true)
	case surfacegeom.Arc3:
		return arc(curve.Center, curve.Axis, curve.Radius.Base(), turnTo(curve, c.Edge.Start.Position, c.Edge.End.Position), false)
	}
	return survey2d.SurveyElem{}, false
}

// turnTo is the angle from one point of arc's circle to another about its axis, in [0, 2π).
func turnTo(arc surfacegeom.Arc3, from, to r3.Vec) float64 {
	a, b := from.Sub(arc.Center), to.Sub(arc.Center)
	angle := math.Atan2(a.Cross(b).Dot(arc.Axis), a.Dot(b))
	if angle < 0 {
		angle += 2 * math.Pi
	}
	return angle
}
