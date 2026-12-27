package prismboolean

import (
	"cmp"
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
		change, stated := movedInto(frame, own, xform, operand.Payload.Transform())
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
//     untouched top rim; or
//   - an edge of result runs over an end of such an edge.
//
// Where a vertex of result holds an end of any operand's round edge at another
// float, it records that on result (topo.Body.HeldCorners), and so it does where a
// whole circle starts at another point than the operand's. Two vertices near one
// end of a joined operand's edge keep nothing.
func keepsRoundEdges(budget *proofbound.WorkBudget, operands []*topo.Body, result *topo.Body) (bool, error) {
	kept := map[r3.Vec][]*topo.Edge{}  // by centre
	plain := map[r3.Vec][]*topo.Edge{} // those of the operands that remember no sources
	was := map[r3.Vec][]r3.Vec{}       // the points an operand's own operands held its corner at
	for _, operand := range operands {
		into := kept
		if _, joined := operand.UnionSources.(*SourcePrisms); !joined {
			into = plain
		}
		for _, c := range operand.HeldCorners {
			was[c.Now] = append(was[c.Now], c.Was)
		}
		for _, e := range topobuild.Edges(operand) {
			if err := budget.Step(); err != nil {
				return false, err
			}
			if center, _, ok := roundEdge(e); ok {
				into[center] = append(into[center], e)
			}
		}
	}
	if len(kept) == 0 && len(plain) == 0 {
		return true, nil
	}
	at := map[*topo.Vertex][]*topo.Edge{}
	now := map[r3.Vec]r3.Vec{} // where result holds an end that it moved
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
		for n, old := range slices.Concat(kept[center], plain[center]) {
			joined := n < len(kept[center])
			if err := budget.Step(); err != nil {
				return false, err
			}
			if old.Start == old.End {
				if e.Start == e.End && e.Start.Position != old.Start.Position && asFarOut(center, e.Start, old.Start) {
					now[old.Start.Position] = e.Start.Position
				}
				continue
			}
			for _, end := range []*topo.Vertex{old.Start, old.End} {
				if joined && insideRoundEdge(e, end) {
					return false, nil
				}
				for _, v := range []*topo.Vertex{e.Start, e.End} {
					if !movedOnto(v, end) {
						continue
					}
					if have, ok := now[end.Position]; ok && have != v.Position && joined {
						return false, nil
					}
					now[end.Position] = v.Position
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
	result.HeldCorners = heldCorners(at, was, now)
	return true, nil
}

// heldCorners lists what a selector needs to find result's corners by the points
// its operands had them at: the ends that moved (now), and the points the
// operands' own operands had (was) for every corner that is still there.
func heldCorners(at map[*topo.Vertex][]*topo.Edge, was map[r3.Vec][]r3.Vec, now map[r3.Vec]r3.Vec) []topo.HeldCorner {
	var out []topo.HeldCorner
	for from, to := range now {
		out = append(out, topo.HeldCorner{Was: from, Now: to})
	}
	if len(was) != 0 {
		there := make(map[r3.Vec]struct{}, len(at))
		for v := range at {
			there[v.Position] = struct{}{}
		}
		for held, froms := range was {
			to, moved := now[held]
			if !moved {
				to = held
			}
			if _, ok := there[to]; !ok {
				continue
			}
			for _, from := range froms {
				out = append(out, topo.HeldCorner{Was: from, Now: to})
			}
		}
	}
	slices.SortFunc(out, func(a, b topo.HeldCorner) int {
		return cmp.Or(cmp.Compare(a.Was.X, b.Was.X), cmp.Compare(a.Was.Y, b.Was.Y), cmp.Compare(a.Was.Z, b.Was.Z),
			cmp.Compare(a.Now.X, b.Now.X), cmp.Compare(a.Now.Y, b.Now.Y), cmp.Compare(a.Now.Z, b.Now.Z))
	})
	return slices.Compact(out)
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

// asFarOut reports whether two vertices lie as far from center, as far as their
// bounds tell. Concentric circles share a centre: a radius apart is another edge.
func asFarOut(center r3.Vec, a, b *topo.Vertex) bool {
	from, to := a.Position.Sub(center).Len(), b.Position.Sub(center).Len()
	return math.Abs(to-from) <= proofbound.AbsSumUpper(b.Bound.Base(), a.Bound.Base(), 1e-9*from)
}

// insideRoundEdge reports whether v, a vertex on a circle of e's centre, splits
// e: it lies on e's circle and sweep, and is not one of e's ends as far as the
// vertices' own bounds tell.
func insideRoundEdge(e *topo.Edge, v *topo.Vertex) bool {
	center, axis, _ := roundEdge(e)
	if !asFarOut(center, e.Start, v) {
		return false
	}
	from, p := e.Start.Position.Sub(center), v.Position.Sub(center)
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
