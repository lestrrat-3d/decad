package cutshape

import (
	"maps"

	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/decad/report"
)

// NodeLift maps what a contact or sweep report names from one set of topology nodes to another.
type NodeLift = report.Lift[*topo.Body, *topo.Face, *topo.Edge, *topo.Vertex, *topo.Body, *topo.Face, *topo.Edge, *topo.Vertex]

// Names holds the mates of one shape's body, faces, edges and vertices on another shape of the same body. A part without
// exactly one mate (Pair, EdgeMates) is held with none.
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
// its place. A closed edge has one vertex, and that goes with the one vertex of a closed mate wherever the two lie: each
// shape puts the vertex of a full circle at a place of its own.
func (n *Names) add(from, to *topo.Body) {
	n.bodies[from] = to
	for _, f := range topobuild.Faces(from) {
		n.faces[f] = nil
	}
	if mates, ok := Pair(from, to); ok {
		maps.Copy(n.faces, mates)
	}
	along := NewEdgeMates(from, to)
	for _, e := range topobuild.Edges(from) {
		n.edges[e] = nil
		if mate := along.one(e); mate != nil {
			n.edges[e] = mate
		}
		for _, v := range []*topo.Vertex{e.Start, e.End} {
			if v == nil || n.vertices[v] != nil {
				continue
			}
			n.vertices[v] = nil
			if mate := n.edges[e]; mate != nil {
				if e.Start == e.End && mate.Start == mate.End && mate.Start != nil {
					n.vertices[v] = mate.Start
					continue
				}
				for _, o := range []*topo.Vertex{mate.Start, mate.End} {
					if o != nil && sameSpot(v, o) {
						n.vertices[v] = o
					}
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

// Lift maps each part of a first shape to its mate, and every other part to itself. It sets lost where it is asked for the
// mate of a part that has none, and the lifted report is then not to be used.
func (n *Names) Lift(lost *bool) NodeLift {
	return NodeLift{Body: named(n.bodies, lost), Face: named(n.faces, lost), Edge: named(n.edges, lost),
		Vertex: named(n.vertices, lost)}
}

func named[N any](mates map[*N]*N, lost *bool) func(*N) *N {
	return func(n *N) *N {
		mate, ok := mates[n]
		if !ok {
			return n
		}
		if mate == nil {
			*lost = true
		}
		return mate
	}
}
