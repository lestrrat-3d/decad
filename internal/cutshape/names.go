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

// Add takes in the mates that the parts of from have on to. A vertex goes with the end of its edge's mate that lies at
// its place.
func (n *Names) Add(from, to *topo.Body) {
	if n.bodies == nil {
		*n = Names{bodies: map[*topo.Body]*topo.Body{}, faces: map[*topo.Face]*topo.Face{},
			edges: map[*topo.Edge]*topo.Edge{}, vertices: map[*topo.Vertex]*topo.Vertex{}}
	}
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
		if found := along.of[e]; len(found) == 1 {
			n.edges[e] = found[0]
		}
		for _, v := range []*topo.Vertex{e.Start, e.End} {
			if v == nil || n.vertices[v] != nil {
				continue
			}
			n.vertices[v] = nil
			if mate := n.edges[e]; mate != nil {
				for _, o := range []*topo.Vertex{mate.Start, mate.End} {
					if o != nil && sameSpot(v, o) {
						n.vertices[v] = o
					}
				}
			}
		}
	}
}

// Lift maps each part Add took in to its mate, and every other part to itself. It sets lost where it is asked for the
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
