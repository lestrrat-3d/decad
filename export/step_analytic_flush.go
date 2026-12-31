package export

import (
	"slices"

	"github.com/lestrrat-3d/decad"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// flushWalls is what the analytic writer leaves out of a solid with a line edge too short to have a direction
// (hasNoDirection). A Boolean can keep two levels that differ by about a float step where the body lies, so a wall
// between them has next to no height in the body's own vertices, and STEP cannot state its lines. The writer drops those
// lines, writes their two ends as one vertex and each such wall's two rims as one edge. A written point then lies within
// r3's direction threshold, 1e-12 mm, of the held one, far inside statedUncertainty.
type flushWalls struct {
	short    map[*decad.Edge]bool            // a line without a direction, not written
	faces    map[*decad.Face]bool            // a wall of no height, not written
	edges    map[*decad.Edge]*decad.Edge     // a rim of such a wall, to the rim written for it
	vertices map[*decad.Vertex]*decad.Vertex // an end of a short line, to the vertex written for it
}

// hasNoDirection reports whether the writer can state no direction from a to b.
func hasNoDirection(a, b r3.Vec) bool {
	_, ok := b.Sub(a).Normalize()
	return !ok
}

// edge is the edge written for e.
func (w flushWalls) edge(e *decad.Edge) *decad.Edge {
	for to, ok := w.edges[e]; ok; to, ok = w.edges[e] {
		e = to
	}
	return e
}

// vertex is the vertex written for v.
func (w flushWalls) vertex(v *decad.Vertex) *decad.Vertex {
	for to, ok := w.vertices[v]; ok; to, ok = w.vertices[v] {
		v = to
	}
	return v
}

// uses is loop's coedges without the short lines.
func (w flushWalls) uses(loop *decad.Loop) []decad.CoEdge {
	return slices.DeleteFunc(loop.CoEdges(), func(ce decad.CoEdge) bool { return w.short[ce.Edge()] })
}

// findFlushWalls reads body's flush walls. A sheet, a body without a short line, and one whose remaining faces would not
// use each written edge twice give the empty value, so the writer refuses the line as it stands.
func findFlushWalls(body *decad.Body) flushWalls {
	if body.Kind() != decad.BodySolid {
		return flushWalls{}
	}
	w := flushWalls{short: map[*decad.Edge]bool{}, faces: map[*decad.Face]bool{},
		edges: map[*decad.Edge]*decad.Edge{}, vertices: map[*decad.Vertex]*decad.Vertex{}}
	for _, e := range body.Edges() {
		if _, line := e.Curve().(decad.Line3); !line || !hasNoDirection(e.Start().Position().Value, e.End().Position().Value) {
			continue
		}
		w.short[e] = true
		if from, to := w.vertex(e.End()), w.vertex(e.Start()); from != to {
			w.vertices[from] = to
		}
	}
	if len(w.short) == 0 {
		return flushWalls{}
	}
	for _, face := range body.Faces() {
		loops := face.Loops()
		if len(loops) != 1 {
			continue
		}
		rims := w.uses(loops[0])
		if len(rims) != 2 || len(rims) == len(loops[0].CoEdges()) || rims[0].IsForward() == rims[1].IsForward() {
			continue
		}
		a, b := w.edge(rims[0].Edge()), w.edge(rims[1].Edge())
		if a != b && w.sameRim(a, b) {
			w.faces[face] = true
			w.edges[b] = a
		}
	}
	if !w.closed(body) {
		return flushWalls{}
	}
	return w
}

// sameRim reports whether two lines, or two arcs about one axis, run between the same written vertices on curves no
// direction can be read between.
func (w flushWalls) sameRim(a, b *decad.Edge) bool {
	if w.vertex(a.Start()) != w.vertex(b.Start()) || w.vertex(a.End()) != w.vertex(b.End()) {
		return false
	}
	switch first := a.Curve().(type) {
	case decad.Line3:
		_, ok := b.Curve().(decad.Line3)
		return ok
	case decad.Arc3:
		second, ok := b.Curve().(decad.Arc3)
		if !ok || first.Axis != second.Axis || !hasNoDirection(first.Center, second.Center) {
			return false
		}
		r0, err0 := first.Radius.In(units.Millimeter)
		r1, err1 := second.Radius.In(units.Millimeter)
		return err0 == nil && err1 == nil && hasNoDirection(r3.NewVec(r0, 0, 0), r3.NewVec(r1, 0, 0))
	}
	return false
}

// closed reports whether the written faces use each written edge exactly twice.
func (w flushWalls) closed(body *decad.Body) bool {
	uses := map[*decad.Edge]int{}
	for _, face := range body.Faces() {
		if w.faces[face] {
			continue
		}
		for _, loop := range face.Loops() {
			for _, ce := range w.uses(loop) {
				uses[w.edge(ce.Edge())]++
			}
		}
	}
	for _, n := range uses {
		if n != 2 {
			return false
		}
	}
	return true
}
