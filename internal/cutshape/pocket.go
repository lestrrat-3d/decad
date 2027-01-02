package cutshape

import (
	"slices"

	"github.com/lestrrat-3d/decad/internal/revolvebore"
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

// PocketEdges is the edges of record that stand for found, edges of mesh, the kept mesh Boolean of a blind pocket, in
// record's order. It reports false unless every edge of found has a proven mate.
func PocketEdges(mesh, record *topo.Body, found []*topo.Edge) ([]*topo.Edge, bool) {
	taken, proven := NewEdgeMates(mesh, record).Of(found)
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
