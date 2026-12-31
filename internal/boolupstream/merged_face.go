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
// with f, each once: a flat face by clearance.CoplanarRelation, a cylinder wall
// by bandsOverlap. All of them lie on f's surface, on its side. ok is false where
// none is proven to, as for every face that is neither.
func mergedOrigins(ctx context.Context, f *topo.Face, on []*topo.Face) ([]provenance.Ref, bool, error) {
	var out []provenance.Ref
	in, bound, flat := flatCarrier(f)
	for _, g := range on {
		var shared bool
		if flat {
			other, otherBound, ok := flatCarrier(g)
			if !ok {
				continue
			}
			var err error
			if shared, err = shareArea(ctx, *in, *other, bound+otherBound); err != nil {
				return nil, false, err
			}
		} else {
			shared = bandsOverlap(f, g)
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

// wallBand is a cylinder wall read as one angular span over an axial interval.
type wallBand struct {
	lo, hi float64
	// full marks a whole turn. Otherwise from and to are the span's ends, from
	// the axis, counter-clockwise about it.
	full     bool
	from, to r3.Vec
}

// bandOf reads f against the axis of on. ok is false unless f is a cylinder of
// on's radius about on's axis whose edges are lines and circular arcs, every
// arc covering one span.
func bandOf(f *topo.Face, on surfacegeom.Cylinder) (wallBand, bool) {
	var out wallBand
	if _, ok := f.Surface.(surfacegeom.Cylinder); !ok || f.RetainedTag {
		return out, false
	}
	radius := on.Radius.Base()
	seen := false
	for _, l := range f.Loops {
		for _, c := range l.CoEdges {
			var centre, axis r3.Vec
			var size float64
			full := false
			switch curve := c.Edge.Curve.(type) {
			case surfacegeom.Line3:
				continue
			case surfacegeom.Circle3:
				centre, axis, size, full = curve.Center, curve.Axis, curve.Radius.Base(), true
			case surfacegeom.Arc3:
				centre, axis, size = curve.Center, curve.Axis, curve.Radius.Base()
			default:
				return out, false
			}
			offset := centre.Sub(on.Origin)
			level := offset.Dot(on.Axis)
			near, ok := bandTolerance(radius, centre.Len()+on.Origin.Len())
			if !ok || math.Abs(size-radius) > near || offset.Sub(on.Axis.Scale(level)).Len() > near {
				return out, false
			}
			band := wallBand{lo: level, hi: level, full: full}
			if !full {
				start, end := c.Edge.Start.Position, c.Edge.End.Position
				if axis.Dot(on.Axis) < 0 {
					start, end = end, start
				}
				band.from, band.to = start.Sub(centre), end.Sub(centre)
			}
			if seen {
				if !sameSpan(out, band, near) {
					return out, false
				}
				band.lo, band.hi = min(out.lo, level), max(out.hi, level)
			}
			out, seen = band, true
		}
	}
	return out, seen
}

// bandTolerance is the length two readings of a wall of this radius may differ
// by and still be one: 1e-9 of the radius, and the rounding of coordinates of
// size reach. It is kept from the wall's length, so that two spans of one circle
// stay apart however far along the axis the wall runs. ok is false where the
// rounding is not small beside the radius.
func bandTolerance(radius, reach float64) (float64, bool) {
	near := 1e-9*radius + 16*0x1p-52*reach
	return near, near <= 1e-3*radius
}

func sameSpan(a, b wallBand, near float64) bool {
	return a.full == b.full && (a.full || a.from.Sub(b.from).Len() <= near && a.to.Sub(b.to).Len() <= near)
}

// bandsOverlap reports that two cylinder walls of one surface cover one span and
// overlap along the axis by a length, so they share area. Two walls a section
// holds as separate arcs of one circle cover different spans.
func bandsOverlap(f, g *topo.Face) bool {
	on, ok := f.Surface.(surfacegeom.Cylinder)
	if !ok {
		return false
	}
	a, aok := bandOf(f, on)
	b, bok := bandOf(g, on)
	if !aok || !bok {
		return false
	}
	near, ok := bandTolerance(on.Radius.Base(), max(math.Abs(a.lo), math.Abs(a.hi))+on.Origin.Len())
	return ok && sameSpan(a, b, near) && min(a.hi, b.hi)-max(a.lo, b.lo) > near
}
