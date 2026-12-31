package prismtess

import (
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// errorSlices is the number of cells locatedError makes of one chord's sliver.
// A drill is often several times longer than the part it crosses, and only the
// part's own length of it is charged.
const errorSlices = 16

// locatedError says where a solid prism's volume error lies
// (agent-docs/tessellation-design.md §2.1): the sliver between each circular
// chord and its arc in that chord's own cells, and rest anywhere. slivers and
// sagittas hold each loop's areas and sagittas by sample, loops its samples'
// indices, and sample j's two vertices are mesh vertices 2j and 2j+1. reach is
// how far a held vertex lies from the true boundary, and total bounds the whole
// error. It is nil for a prism with no such chord and for one with a loop whose
// slivers are not told apart.
func locatedError(budget *proofbound.WorkBudget, mesh *topo.Mesh, slivers, sagittas [][]float64, loops [][]int,
	height, reach, total, rest float64) (*topo.LocatedError, error) {
	// The cells are allocated once: growing them from nothing copies the slice many times over.
	count := 0
	for li, idx := range loops {
		if len(slivers[li]) != len(idx) {
			continue
		}
		for _, sliver := range slivers[li] {
			if sliver != 0 {
				count += errorSlices
			}
		}
	}
	cells := make([]topo.ErrorCell, 0, count)
	for li, idx := range loops {
		if len(slivers[li]) != len(idx) {
			return nil, nil //nolint:nilnil // a loop whose slivers are not told apart locates nothing
		}
		for k, j := range idx {
			if err := budget.Step(); err != nil {
				return nil, err
			}
			if slivers[li][k] == 0 {
				continue
			}
			next := idx[(k+1)%len(idx)]
			by := proofbound.AbsSumUpper(proofbound.ProductUpper(2, sagittas[li][k]), reach)
			var err error
			cells, err = topo.AppendSliver(budget, cells, mesh.Vertices[2*j], mesh.Vertices[2*next], mesh.Vertices[2*j+1], mesh.Vertices[2*next+1],
				by, proofbound.ProductUpper(height, slivers[li][k]), errorSlices)
			if err != nil {
				return nil, err
			}
		}
	}
	if len(cells) == 0 {
		return nil, nil //nolint:nilnil // a prism with no circular chord has no error to locate
	}
	cells, err := topo.MergeCells(budget, cells)
	if err != nil {
		return nil, err
	}
	return topo.NewLocatedError(mesh.Vertices, mesh.Triangles, total, cells, rest), nil
}

// wallRuns states each circular chord's share of the mesh's area slack (topo.SlackRuns). The walls come first in the
// mesh, two facets a sample in loop order, and sample j's two vertices are mesh vertices 2j and 2j+1. A chord's wall
// and its arc's wall differ by the same area at every height, so a part between two levels owes that part's share.
func wallRuns(walls [][]float64, loops [][]int) []topo.SlackRun {
	var runs []topo.SlackRun
	facet := 0
	for li, idx := range loops {
		for k, j := range idx {
			if li < len(walls) && len(walls[li]) == len(idx) && walls[li][k] > 0 {
				next := idx[(k+1)%len(idx)]
				runs = append(runs, topo.SlackRun{First: facet, Size: 2, Count: 1, Each: walls[li][k], Along: true,
					Low: [2]int{2 * j, 2 * next}, High: [2]int{2*j + 1, 2*next + 1}})
			}
			facet += 2
		}
	}
	return runs
}
