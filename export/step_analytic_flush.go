package export

import (
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// flushWalls is what the analytic writer leaves out of a solid with a line edge too short to have a direction. A Boolean
// can keep two levels about a float step apart, so a wall between them has next to no height, and STEP cannot state its
// lines. The writer drops those lines, writes their two ends as one vertex and the wall's two rims as one edge. It does
// so only where each end it moves stays within that vertex's own position bound, so every written point is one the body
// states, and each edge it moves or writes for another stays within that bound of the surface written for every face
// trimmed by it (fits).
type flushWalls struct {
	short    map[*decad.Edge]bool            // a line without a direction, not written
	faces    map[*decad.Face]bool            // a wall of no height, not written
	edges    map[*decad.Edge]*decad.Edge     // a rim of such a wall, to the rim written for it
	vertices map[*decad.Vertex]*decad.Vertex // an end of a zero line, to the vertex written for it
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

// findFlushWalls reads body's flush walls. A sheet, a body without such a line, and one with an end the merge would move
// beyond its bound give the empty value, so the writer refuses the line as it stands.
func findFlushWalls(body *decad.Body) flushWalls {
	if body.Kind() != decad.BodySolid {
		return flushWalls{}
	}
	w := flushWalls{short: map[*decad.Edge]bool{}, faces: map[*decad.Face]bool{},
		edges: map[*decad.Edge]*decad.Edge{}, vertices: map[*decad.Vertex]*decad.Vertex{}}
	var ends []*decad.Vertex
	for _, e := range body.Edges() {
		if _, line := e.Curve().(decad.Line3); !line {
			continue
		}
		if _, ok := e.End().Position().Value.Sub(e.Start().Position().Value).Normalize(); ok {
			continue
		}
		w.short[e] = true
		ends = append(ends, e.Start(), e.End())
		from, to := w.vertex(e.End()), w.vertex(e.Start())
		if from == to {
			continue
		}
		if !withinBound(from, to.Position().Value) {
			from, to = to, from
		}
		w.vertices[from] = to
	}
	if len(w.short) == 0 {
		return flushWalls{}
	}
	// A chain of short lines can carry an end further than any one of them.
	for _, v := range ends {
		if !withinBound(v, w.vertex(v).Position().Value) {
			return flushWalls{}
		}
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
	for _, face := range body.Faces() {
		if w.faces[face] {
			continue
		}
		for _, loop := range face.Loops() {
			for _, ce := range w.uses(loop) {
				if !w.fits(face, ce.Edge()) {
					return flushWalls{}
				}
			}
		}
	}
	return w
}

// withinBound reports whether p is within v's position bound of v, compared exactly.
func withinBound(v *decad.Vertex, p r3.Vec) bool {
	position := v.Position()
	bound, err := position.Bound.In(units.Millimeter)
	if err != nil {
		return false
	}
	gap := proof.DvSub(proof.DyVec(p), proof.DyVec(position.Value))
	return proof.DyCmp(proof.DvDot(gap, gap), dySquare(bound)) <= 0
}

func dySquare(x float64) proof.Dyadic {
	d := proof.DyOfFinite(x)
	return proof.DyMul(d, d)
}

// fits reports whether the edge written for face's edge own lies within own's end bounds of the surface written for
// face. An edge written as the body holds it needs no proof. Only planes and cylinders, met square on, are proven.
func (w flushWalls) fits(face *decad.Face, own *decad.Edge) bool {
	edge := w.edge(own)
	if edge == own && w.vertex(own.Start()) == own.Start() && w.vertex(own.End()) == own.End() {
		return true
	}
	startBound, errStart := own.Start().Position().Bound.In(units.Millimeter)
	endBound, errEnd := own.End().Position().Bound.In(units.Millimeter)
	if errStart != nil || errEnd != nil {
		return false
	}
	bound := max(startBound, endBound)
	start := proof.DyVec(w.vertex(edge.Start()).Position().Value)
	end := proof.DyVec(w.vertex(edge.End()).Position().Value)
	arc, isArc := edge.Curve().(decad.Arc3)
	var centre, about proof.DyV3
	var radius float64
	if isArc {
		var err error
		if radius, err = arc.Radius.In(units.Millimeter); err != nil {
			return false
		}
		centre, about = proof.DyVec(arc.Center), proof.DyVec(arc.Axis)
		// Each written end lies on the written circle, half the bound in height and half across.
		for _, p := range []proof.DyV3{start, end} {
			q := proof.DvSub(p, centre)
			if !dyWithin(proof.DvDot(q, about), bound/2, proof.DvDot(about, about)) || !offAxisWithin(q, about, radius, bound/2) {
				return false
			}
		}
	} else if _, line := edge.Curve().(decad.Line3); !line {
		return false
	}
	switch surface := face.Surface().(type) {
	case decad.Plane:
		loops := face.Loops()
		origin, axis, _, err := planarSTEPPlacement(face, loops[0])
		if err != nil {
			return false
		}
		o, n := proof.DyVec(origin), proof.DyVec(axis)
		on := func(p proof.DyV3) bool {
			return dyWithin(proof.DvDot(proof.DvSub(p, o), n), bound, proof.DvDot(n, n))
		}
		if isArc {
			return proof.DvIsZero(proof.DvCross(n, about)) && on(centre)
		}
		return on(start) && on(end)
	case decad.Cylinder:
		r, err := surface.Radius.In(units.Millimeter)
		if err != nil {
			return false
		}
		o, a := proof.DyVec(surface.Origin), proof.DyVec(surface.Axis)
		if isArc {
			return proof.DvIsZero(proof.DvCross(a, about)) && math.Abs(radius-r) <= bound/2 &&
				offAxisWithin(proof.DvSub(centre, o), a, 0, bound/2)
		}
		return proof.DvIsZero(proof.DvCross(proof.DvSub(end, start), a)) && offAxisWithin(proof.DvSub(start, o), a, r, bound)
	}
	return false
}

// dyWithin reports whether |x| <= bound*sqrt(scale).
func dyWithin(x proof.Dyadic, bound float64, scale proof.Dyadic) bool {
	return proof.DyCmp(proof.DyMul(x, x), proof.DyMul(dySquare(bound), scale)) <= 0
}

// offAxisWithin reports whether q's distance from the line through the origin along axis is within bound of radius.
func offAxisWithin(q, axis proof.DyV3, radius, bound float64) bool {
	cross := proof.DvCross(q, axis)
	square, scale := proof.DvDot(cross, cross), proof.DvDot(axis, axis)
	r, b := proof.DyOfFinite(radius), proof.DyOfFinite(bound)
	outer, inner := proof.DyAdd(r, b), proof.DySubScalar(r, b)
	if proof.DyCmp(square, proof.DyMul(proof.DyMul(outer, outer), scale)) > 0 {
		return false
	}
	return inner.Sign() <= 0 || proof.DyCmp(square, proof.DyMul(proof.DyMul(inner, inner), scale)) >= 0
}

// sameRim reports whether two lines, or two arcs about one axis, run between the same written vertices, the arcs'
// centres and radii differing by no more than their start vertex's bound.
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
		if !ok || first.Axis != second.Axis {
			return false
		}
		bound, err := a.Start().Position().Bound.In(units.Millimeter)
		r0, err0 := first.Radius.In(units.Millimeter)
		r1, err1 := second.Radius.In(units.Millimeter)
		return err == nil && err0 == nil && err1 == nil &&
			first.Center.Sub(second.Center).Len() <= bound && math.Abs(r0-r1) <= bound
	}
	return false
}

// checkFlushShell refuses a shell written without flush walls unless every edge in it runs exactly once each way.
func (b *analyticSTEPBuilder) checkFlushShell() error {
	if len(b.flush.short) == 0 {
		return nil
	}
	for _, uses := range b.senses {
		if uses != [2]int{1, 1} {
			return fmt.Errorf("%w: a shell without its flush walls does not walk every edge once each way", decad.ErrDegenerate)
		}
	}
	return nil
}
