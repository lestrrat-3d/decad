package conedprism

import (
	"math"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// Holds reports whether n has this record. It states circles and lengths that the mesh Boolean of its operands states only as
// facets, so a query that reads either resolves on that Boolean, whose picks a later chamfer or fillet can blend.
func Holds(n *topo.Body) bool {
	_, ok := n.ReadPayload().(Payload)
	return ok
}

// Piece numbers f, a face of the exact body or of its mesh, among the parts of one end or one cone (cutshape.Pieces). Each such
// part lies over its own arc of a cone's circle, and so does the mean of its corners.
func (p Payload) Piece(f *topo.Face) int {
	l := p.proven
	if l == nil {
		return -1
	}
	var mean r3.Vec
	for _, loop := range f.Loops {
		for _, c := range loop.CoEdges {
			mean = mean.Add(l.Frame.Held(c.Edge.Start.Position))
		}
	}
	turn := math.Atan2(mean.Y, mean.X)
	for _, part := range l.Faces {
		if part.Kind != OnCone && part.Kind != OnEnd || !topobuild.SameOrigins(p.namesOf(part).origins, f.Origins) {
			continue
		}
		// Where both kinds of cone meet an end, the one that opens from the hole parts it.
		arc := -1
		for _, u := range part.Loops[0] {
			if e := l.Edges[u.Edge]; e.Kind == Arc && (arc < 0 || !l.Cones[e.Cone].Outward()) {
				arc = u.Edge
			}
		}
		if arc < 0 {
			continue
		}
		e := l.Edges[arc]
		from := l.Corners[e.From].At
		past := turn - math.Atan2(mid(from[1]), mid(from[0]))
		if past -= 2 * math.Pi * math.Floor(past/(2*math.Pi)); past < l.turn(e) {
			return part.Part
		}
	}
	return -1
}

// namesOf are the names of the face that f is, or is a part of.
func (p Payload) namesOf(f Face) names {
	l := p.proven
	switch f.Kind {
	case OnSide:
		return p.prism[l.Sides[f.Index].seg]
	case OnHole:
		return p.prism[len(l.Sides)+f.Index]
	case OnEnd:
		return p.prism[len(l.Sides)+len(l.Holes)+f.Index]
	case OnCone, OnPost:
	}
	c := &l.Cones[f.Index]
	return p.Tools[c.Tool].faces[c.face]
}
