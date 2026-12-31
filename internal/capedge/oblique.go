package capedge

import (
	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// ObliqueProfile adapts the selected topology edge to its recorded
// section edge, then applies the cutter's convexity and clearance gates.
func ObliqueProfile(pp prismrecord.Payload, edge *topo.Edge, radius float64) bool {
	vertices, match, _, ok := matchEdge(pp, edge)
	return ok && Eligible(vertices, match, radius)
}

// matchEdge finds the recorded section edge and cap level that edge lies on.
// match is -1 where none does; ok is false for a section that is not convex
// and straight, and for an edge two section edges match.
func matchEdge(pp prismrecord.Payload, edge *topo.Edge) (vertices []sectionrecord.Point2, match int, level float64, ok bool) {
	vertices, ok = ConvexVertices(pp.Profile)
	if !ok {
		return nil, -1, 0, false
	}
	match = -1
	for i, a := range vertices {
		b := vertices[(i+1)%len(vertices)]
		for _, z := range []float64{pp.Z0, pp.Z1} {
			if !brepgeom.MatchEndpoints(edge.Start.Position, edge.End.Position,
				pp.Point(a.U, a.V, z), pp.Point(b.U, b.V, z), 1e-6) {
				continue
			}
			if match >= 0 {
				return nil, -1, 0, false
			}
			match, level = i, z
		}
	}
	return vertices, match, level, true
}
