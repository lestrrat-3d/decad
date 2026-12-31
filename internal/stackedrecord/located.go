package stackedrecord

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// errorSlices is the number of cells locatedError makes of one chord's sliver, as a prism's mesh does.
const errorSlices = 16

// wallChord is one circular chord of a column: its first facet, its wall's four vertices, its sagitta, the area
// between it and its arc, its wall's share of the area slack and the column's height.
type wallChord struct {
	facet                      int
	bottom, next, top, topNext int
	sag, sliver, wall, height  float64
}

// locatedError says where a stacked solid's volume error lies (agent-docs/tessellation-design.md §2.1): the sliver
// between each circular chord and its arc, over its column's height, in that chord's own cells, and rest, every other
// term of the proof, anywhere. reach is how far a held vertex lies from the true boundary, and total bounds the whole
// error. It is nil for a mesh with no such chord.
func locatedError(ctx context.Context, mesh *topo.Mesh, chords []wallChord, reach, total,
	rest float64) (*topo.LocatedError, error) {
	if len(chords) == 0 {
		return nil, nil //nolint:nilnil // a stack with no circular chord has no error to locate
	}
	budget := proofbound.NewWorkBudget(ctx)
	cells := make([]topo.ErrorCell, 0, errorSlices*len(chords))
	for _, c := range chords {
		by := proofbound.AbsSumUpper(proofbound.ProductUpper(2, c.sag), reach)
		var err error
		cells, err = topo.AppendSliver(budget, cells, mesh.Vertices[c.bottom], mesh.Vertices[c.next],
			mesh.Vertices[c.top], mesh.Vertices[c.topNext], by, proofbound.ProductUpper(c.height, c.sliver), errorSlices)
		if err != nil {
			return nil, err
		}
	}
	cells, err := topo.MergeCells(budget, cells)
	if err != nil {
		return nil, err
	}
	located := topo.NewLocatedError(mesh.Vertices, mesh.Triangles, total, cells, rest)
	if located != nil {
		located.Here = true
	}
	return located, nil
}
