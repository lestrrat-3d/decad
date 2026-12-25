package prismboolean

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/stackedunion"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// A selector that names a joined body's round edge by its ends must still name
// it on a later Boolean's result where the other body leaves the edge alone
// (agent-docs/prism-boolean-design.md Part G §3 "Kept edges"). keptCorners gives
// the build the ends to hold, and keepsRoundEdges reads the result.

// keptCorners lists the ends of the round edges of every operand that remembers
// its sources, in the plane coordinates of frame under xform. ok is false where one of them
// is no float there.
func keptCorners(budget *proofbound.WorkBudget, operands []*topo.Body, frame r3.Frame, xform r3.Transform) (out []stackedunion.Corner, ok bool, err error) {
	read := func(region momentinput.Profile, change frameChange) (bool, error) {
		for _, loop := range append([]momentinput.LoopRecord{region.Outer}, region.Holes...) {
			walks := make([]survey2d.SegmentWalk, len(loop.Segments))
			for i, segment := range loop.Segments {
				if err := budget.Step(); err != nil {
					return false, err
				}
				w, err := boundarywalk.WalkOf(segment, nil)
				if err != nil {
					return false, err
				}
				walks[i] = w
			}
			for i, next := range walks {
				at := (i + len(walks) - 1) % len(walks)
				prev := walks[at]
				if next.Closed {
					continue
				}
				u, v, _ := boundarywalk.JunctionVertex(loop.Segments[at], prev, loop.Segments[i], next)
				for _, w := range []survey2d.SegmentWalk{prev, next} {
					if w.IsCircular() {
						if err := budget.Step(); err != nil {
							return false, err
						}
						center, okCenter := change.point(momentinput.Point2{U: w.CU, V: w.CV})
						at, okAt := change.point(momentinput.Point2{U: u, V: v})
						if !okCenter || !okAt {
							return false, nil
						}
						out = append(out, stackedunion.Corner{Center: center, P: at})
					}
				}
			}
		}
		return true, nil
	}
	for _, operand := range operands {
		src, joined := operand.UnionSources.(*SourcePrisms)
		if !joined {
			continue
		}
		own := src.frame // the frame the regions below are recorded in
		var regions []momentinput.Profile
		var walls []breprecord.Face
		switch p := operand.Payload.(type) {
		case prismrecord.Payload:
			own, regions = p.Frame, append(regions, p.Profile)
		case stackedrecord.Payload:
			own = p.Frame
			for _, slab := range p.Slabs {
				regions = append(regions, slab.Regions...)
			}
		case breprecord.Payload:
			for _, f := range p.Faces {
				if f.Region != nil && f.Frame == own {
					regions = append(regions, *f.Region)
				}
			}
			walls = p.Faces
		}
		if err := budget.Step(); err != nil {
			return nil, false, err
		}
		change, stated := placedInto(frame, own, xform, operand.Payload.Transform())
		if !stated {
			return nil, false, nil
		}
		// A record whose rims are cut holds a wall's end over the wall's own
		// height alone, where a rim's cut is no end of the wall beside it.
		if change.same && slices.ContainsFunc(walls, breprecord.Face.HasRimCuts) {
			for _, f := range walls {
				if err := budget.Step(); err != nil {
					return nil, false, err
				}
				if f.Planar() || f.Frame != own {
					continue
				}
				w, err := boundarywalk.WalkOf(f.Wall, nil)
				if err != nil {
					return nil, false, err
				}
				if !w.IsCircular() || w.Closed {
					continue
				}
				center := momentinput.Point2{U: w.CU, V: w.CV}
				out = append(out, stackedunion.Corner{Center: center, P: momentinput.Point2{U: w.StartU, V: w.StartV}, Z0: f.Z0, Z1: f.Z1, Spanned: true},
					stackedunion.Corner{Center: center, P: momentinput.Point2{U: w.EndU, V: w.EndV}, Z0: f.Z0, Z1: f.Z1, Spanned: true})
			}
			continue
		}
		for _, region := range regions {
			if ok, err := read(region, change); err != nil || !ok {
				return nil, false, err
			}
		}
	}
	return out, true, nil
}

// roundEdge reads the circle of an analytic round edge.
func roundEdge(e *topo.Edge) (center, axis r3.Vec, ok bool) {
	switch c := e.Curve.(type) {
	case surfacegeom.Circle3:
		return c.Center, c.Axis, true
	case surfacegeom.Arc3:
		return c.Center, c.Axis, true
	}
	return r3.Vec{}, r3.Vec{}, false
}

// keepsRoundEdges reports whether result keeps the round edges of every operand
// that remembers its sources. It does not where
//   - result has a vertex inside such an edge at which nothing but the wall's own
//     seam ends (seamEnd): the build cuts a circle's wall at every vertex on the
//     circle, at every height, so a body that meets the wall low down splits the
//     untouched top rim;
//   - an edge of result runs over an end of such an edge; or
//   - a vertex of result holds such an end at another float.
func keepsRoundEdges(budget *proofbound.WorkBudget, operands []*topo.Body, result *topo.Body) (bool, error) {
	kept := map[r3.Vec][]*topo.Edge{} // by centre
	for _, operand := range operands {
		if _, joined := operand.UnionSources.(*SourcePrisms); !joined {
			continue
		}
		for _, e := range topobuild.Edges(operand) {
			if err := budget.Step(); err != nil {
				return false, err
			}
			if center, _, ok := roundEdge(e); ok {
				kept[center] = append(kept[center], e)
			}
		}
	}
	if len(kept) == 0 {
		return true, nil
	}
	at := map[*topo.Vertex][]*topo.Edge{}
	for _, e := range topobuild.Edges(result) {
		if err := budget.Step(); err != nil {
			return false, err
		}
		if e.Start != e.End {
			at[e.Start] = append(at[e.Start], e)
			at[e.End] = append(at[e.End], e)
		}
		center, _, ok := roundEdge(e)
		if !ok {
			continue
		}
		for _, was := range kept[center] {
			if err := budget.Step(); err != nil {
				return false, err
			}
			if was.Start == was.End {
				continue
			}
			for _, end := range []*topo.Vertex{was.Start, was.End} {
				if insideRoundEdge(e, end) || movedOnto(e.Start, end) || movedOnto(e.End, end) {
					return false, nil
				}
			}
		}
	}
	for v, edges := range at {
		center, ok := seamEnd(edges)
		if !ok {
			continue
		}
		for _, e := range kept[center] {
			if err := budget.Step(); err != nil {
				return false, err
			}
			if insideRoundEdge(e, v) {
				return false, nil
			}
		}
	}
	return true, nil
}

// movedOnto reports whether v and end hold one point at two floats, as far as
// their bounds tell.
func movedOnto(v, end *topo.Vertex) bool {
	return v.Position != end.Position && !apart(v, end)
}

func apart(v, o *topo.Vertex) bool {
	return v.Position.Sub(o.Position).Len() > proofbound.AbsSumUpper(v.Bound.Base(), o.Bound.Base())
}

// seamEnd reads the edges at one vertex and reports the centre of the circle
// they run along when they are two arcs of it and a seam of its wall.
func seamEnd(edges []*topo.Edge) (r3.Vec, bool) {
	if len(edges) != 3 {
		return r3.Vec{}, false
	}
	var center r3.Vec
	var seam *topo.Edge
	arcs := 0
	for _, e := range edges {
		c, _, ok := roundEdge(e)
		switch {
		case ok && (arcs == 0 || c == center):
			center = c
			arcs++
		case !ok && seam == nil:
			seam = e
		default:
			return r3.Vec{}, false
		}
	}
	if arcs != 2 || seam == nil || len(seam.Faces) != 2 {
		return r3.Vec{}, false
	}
	a, okA := seam.Faces[0].Surface.(surfacegeom.Cylinder)
	b, okB := seam.Faces[1].Surface.(surfacegeom.Cylinder)
	if !okA || !okB || a.Axis != b.Axis || seam.Faces[0].Reversed != seam.Faces[1].Reversed {
		return r3.Vec{}, false
	}
	// Each piece's origin is on the axis at its own bottom.
	between := b.Origin.Sub(a.Origin)
	return center, between.Cross(a.Axis).Len() <= 1e-9*(between.Len()+a.Radius.Base())
}

// insideRoundEdge reports whether v, a vertex on a circle of e's centre, splits
// e: it lies on e's circle and sweep, and is not one of e's ends as far as the
// vertices' own bounds tell.
func insideRoundEdge(e *topo.Edge, v *topo.Vertex) bool {
	center, axis, _ := roundEdge(e)
	from, p := e.Start.Position.Sub(center), v.Position.Sub(center)
	// Concentric circles share a centre: a radius apart is another edge.
	if math.Abs(p.Len()-from.Len()) > proofbound.AbsSumUpper(v.Bound.Base(), e.Start.Bound.Base(), 1e-9*from.Len()) {
		return false
	}
	if e.Start == e.End {
		return true
	}
	if !apart(v, e.Start) || !apart(v, e.End) {
		return false
	}
	side := axis.Cross(from)
	turn := func(q r3.Vec) float64 {
		angle := math.Atan2(q.Dot(side), q.Dot(from))
		if angle < 0 {
			angle += 2 * math.Pi
		}
		return angle
	}
	return turn(p) < turn(e.End.Position.Sub(center))
}
