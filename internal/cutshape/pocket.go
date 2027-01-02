package cutshape

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/revolvebore"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// Pocket reports a turned part with a blind pocket on its record. Its Booleans and placements read the ordinary mesh cut,
// whose meshes prove closer volumes through a later operation than the record's own.
func Pocket(n *topo.Body) bool {
	p, ok := n.ReadPayload().(revolvebore.Payload)
	return ok && p.Candidate.Pocket != nil
}

// MeshSelected reports a record whose selectors resolve on its kept mesh Boolean: a blind pocket's, and that of a bore
// whose tool ran past both ends.
func MeshSelected(n *topo.Body) bool {
	p, ok := n.ReadPayload().(revolvebore.Payload)
	return ok && (p.Candidate.Pocket != nil || p.Candidate.Overrun)
}

// CrowdedPocket reports a blind pocket's record beside a body of live whose box meets its box. A pair read on the record's
// faces is many times slower than one read on the cut, so Verify reads the cut there.
func CrowdedPocket(n *topo.Body, live []*topo.Body) bool {
	if !Pocket(n) {
		return false
	}
	box := func(b *topo.Body) topo.Box {
		return topo.Box{Lo: b.Bounds.Min, Hi: b.Bounds.Max}.Grown(b.Bounds.Bound.Base())
	}
	at := box(n)
	return slices.ContainsFunc(live, func(o *topo.Body) bool { return o != n && at.Meets(box(o)) })
}

// PocketEdges is the edges of record that stand for found, edges of mesh, the kept mesh Boolean of a record that answers
// queries on it, in record's order. It reports false unless every edge of found has a proven mate, or lies on one rim of a
// turned record (rimMates).
func PocketEdges(mesh, record *topo.Body, found []*topo.Edge) ([]*topo.Edge, bool) {
	taken, proven := NewEdgeMates(mesh, record).Of(found)
	if _, turned := record.ReadPayload().(revolveplan.Payload); turned && !proven {
		taken, proven = rimMates(record, found)
	}
	if !proven {
		return nil, false
	}
	out := make([]*topo.Edge, 0, len(taken))
	for _, e := range topobuild.Edges(record) {
		if taken[e] {
			out = append(out, e)
		}
	}
	return out, true
}

// rimMates maps each edge of found to the one circle of record that both its ends lie on, within the bounds their
// positions hold. Every edge of a full turn about one axis is such a circle. A mesh Boolean holds a tangent one as a
// curve of facets, which EdgeMates cannot follow.
func rimMates(record *topo.Body, found []*topo.Edge) (map[*topo.Edge]bool, bool) {
	rims := topobuild.Edges(record)
	taken := make(map[*topo.Edge]bool, len(found))
	for _, e := range found {
		var at *topo.Edge
		for _, o := range rims {
			if !onRim(o, e.Start) || !onRim(o, e.End) {
				continue
			}
			if at != nil {
				return nil, false
			}
			at = o
		}
		if at == nil {
			return nil, false
		}
		taken[at] = true
	}
	return taken, true
}

// onRim reports whether v lies on the circle o, within what v's position holds.
func onRim(o *topo.Edge, v *topo.Vertex) bool {
	c, ok := o.Curve.(surfacegeom.Circle3)
	if !ok {
		return false
	}
	radius := c.Radius.Base()
	slack := v.Bound.Base() + 0x1p-40*(1+v.Position.Len()+radius)
	from := v.Position.Sub(c.Center)
	along := from.Dot(c.Axis)
	return math.Abs(along) <= slack && math.Abs(from.Sub(c.Axis.Scale(along)).Len()-radius) <= slack
}

// PocketFaces is PocketEdges for faces.
func PocketFaces(mesh, record *topo.Body, found []*topo.Face) ([]*topo.Face, bool) {
	mates := FaceMates(mesh, record)
	taken := make(map[*topo.Face]bool, len(found))
	for _, f := range found {
		if mates[f] == nil {
			return nil, false
		}
		taken[mates[f]] = true
	}
	out := make([]*topo.Face, 0, len(taken))
	for _, f := range topobuild.Faces(record) {
		if taken[f] {
			out = append(out, f)
		}
	}
	return out, true
}
