package runchamfer

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// This file says where the mesh's volume difference lies (agent-docs/tessellation-design.md §2.1). Only the circular
// walls hold one (volumeDifference), so a later Boolean that stays off them owes none of it.

// errorSlices is the number of cells made along the straight part of one chord's sliver. A tool often crosses only a
// part of a wall's height, and only that length of it is charged.
const errorSlices = 16

// wallError is one circular wall's share of the volume difference, over the straight part and over the bevel, and the
// mesh vertices of its columns: columns[k][j] is the vertex of column k in ring j, the rings running from the chamfered
// cap to the other one.
type wallError struct {
	straight, bevel float64
	columns         [][]int
}

// locate states where the volume difference of mesh lies: each circular chord's share in the cells of its own column of
// facets, and rest anywhere. reach holds each vertex's distance from the body's boundary. It is nil for a body with no
// circular wall.
func locate(budget *proofbound.WorkBudget, mesh *topo.Mesh, walls []wallError, reach []float64, rest float64) error {
	var cells []topo.ErrorCell
	for _, w := range walls {
		n := float64(len(w.columns) - 1)
		bevel := proofbound.DivUpper(w.bevel, n)
		straight := proofbound.DivUpper(w.straight, n)
		for k := range len(w.columns) - 1 {
			if err := budget.Step(); err != nil {
				return err
			}
			a, b := w.columns[k], w.columns[k+1]
			last := len(a) - 1
			by := 0.0
			var points []r3.Vec
			for j := range a {
				by = math.Max(by, math.Max(reach[a[j]], reach[b[j]]))
				if j < last {
					points = append(points, mesh.Vertices[a[j]], mesh.Vertices[b[j]])
				}
			}
			cells = append(cells, topo.ErrorCell{Box: topo.BoxOf(points...).Grown(by), Volume: bevel})
			var err error
			cells, err = topo.AppendSliver(budget, cells, mesh.Vertices[a[last-1]], mesh.Vertices[b[last-1]],
				mesh.Vertices[a[last]], mesh.Vertices[b[last]], by, straight, errorSlices)
			if err != nil {
				return err
			}
		}
	}
	if len(cells) == 0 {
		return nil
	}
	cells, err := topo.MergeCells(budget, cells)
	if err != nil {
		return err
	}
	mesh.Located = topo.NewLocatedError(mesh.Vertices, mesh.Triangles, mesh.VolSymDiff, cells, rest)
	return nil
}
