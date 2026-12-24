package boolshift

import (
	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// MovedPlanes returns planeOf for the operand m once shifts has moved the
// pieces of pc: the plane of a moved facet is the exact image of the one
// planeOf names, under the map ShiftOperandMesh applies to its piece
// (agent-docs/gap-tolerance-design.md §5.2). m is the mesh before the move.
func MovedPlanes(m *topo.Mesh, pc Pieces, shifts map[int]PieceShift,
	planeOf func(facet int) (meshbool.SourcePlane, bool)) func(facet int) (meshbool.SourcePlane, bool) {
	type growth struct {
		mid r3.Vec
		k   float64
		ok  bool
	}
	grown := make(map[int]growth)
	for c, sh := range shifts {
		if sh.Grow != 0 {
			var g growth
			g.mid, g.k, g.ok = growthOf(m, pc, c, sh.Grow)
			grown[c] = g
		}
	}
	return func(facet int) (meshbool.SourcePlane, bool) {
		plane, ok := planeOf(facet)
		piece := pc.ofFacet[facet]
		sh, moved := shifts[piece]
		if !ok || !moved {
			return plane, ok
		}
		g, scaled := grown[piece]
		if scaled && !g.ok {
			return meshbool.SourcePlane{}, false
		}
		return plane.Moved(sh.Move, g.mid, g.k)
	}
}
