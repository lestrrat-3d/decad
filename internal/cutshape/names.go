package cutshape

import (
	"maps"

	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/decad/report"
)

// NodeLift maps what a contact or sweep report names from one set of topology nodes to another.
type NodeLift = report.Lift[*topo.Body, *topo.Face, *topo.Edge, *topo.Vertex, *topo.Body, *topo.Face, *topo.Edge, *topo.Vertex]

// Names holds the mates of one shape's body, faces, edges and vertices on another shape of the same body. It holds no
// part without exactly one mate (Pair, EdgeMates).
type Names struct {
	bodies   map[*topo.Body]*topo.Body
	faces    map[*topo.Face]*topo.Face
	edges    map[*topo.Edge]*topo.Edge
	vertices map[*topo.Vertex]*topo.Vertex
}

// NewNames holds the mates that the parts of each pair's first shape have on its second. It leaves out a pair of one
// shape, whose parts keep their names.
func NewNames(pairs ...[2]*topo.Body) *Names {
	n := &Names{bodies: map[*topo.Body]*topo.Body{}, faces: map[*topo.Face]*topo.Face{},
		edges: map[*topo.Edge]*topo.Edge{}, vertices: map[*topo.Vertex]*topo.Vertex{}}
	for _, pair := range pairs {
		if pair[0] != pair[1] {
			n.add(pair[0], pair[1])
		}
	}
	return n
}

// add takes in the mates that the parts of from have on to. A vertex goes with the end of its edge's mate that lies at
// its place. Each shape can put the one vertex of a full circle at a place of its own, and those two are no mates.
func (n *Names) add(from, to *topo.Body) {
	n.bodies[from] = to
	if mates, ok := Pair(from, to); ok {
		maps.Copy(n.faces, mates)
	}
	along := NewEdgeMates(from, to)
	for _, e := range topobuild.Edges(from) {
		mate := along.one(e)
		if mate == nil {
			continue
		}
		n.edges[e] = mate
		for _, v := range []*topo.Vertex{e.Start, e.End} {
			for _, o := range []*topo.Vertex{mate.Start, mate.End} {
				if v != nil && o != nil && sameSpot(v, o) {
					n.vertices[v] = o
				}
			}
		}
	}
}

// one is the single mate of e: the one edge of its run, or the only edge of a set that holds e alone, and nil otherwise.
func (m EdgeMates) one(e *topo.Edge) *topo.Edge {
	if found := m.of[e]; len(found) == 1 {
		return found[0]
	}
	for _, s := range m.sets {
		if len(s.from) == 1 && len(s.to) == 1 && s.from[0] == e {
			return s.to[0]
		}
	}
	return nil
}

// Lift maps each part of a first shape to its mate. A part without one, and every part of another shape, stays itself: the
// report then names the part of the shape it was read from. The map writes nothing, so a track can use it at any time.
func (n *Names) Lift() NodeLift {
	return NodeLift{Body: named(n.bodies), Face: named(n.faces), Edge: named(n.edges), Vertex: named(n.vertices)}
}

func named[N any](mates map[*N]*N) func(*N) *N {
	return func(n *N) *N {
		if mate := mates[n]; mate != nil {
			return mate
		}
		return n
	}
}
