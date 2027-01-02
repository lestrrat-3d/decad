package revolveboretess

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// locate states where the volume error of mesh, which finish made from parts, lies
// (agent-docs/tessellation-design.md §2.1): each part's error where that part's own mesh states it, and what the
// projections onto the cap planes sweep anywhere. A later Boolean that stays off a curved wall then owes none of it.
func locate(ctx context.Context, mesh *topo.Mesh, parts []movedPart) error {
	var cells []topo.ErrorCell
	rest, most := 0.0, 0.0
	for _, p := range parts {
		m := p.mesh
		if e := m.Located.Of(m.Vertices, m.Triangles, m.VolSymDiff); e != nil {
			cells = append(cells, e.Cells...)
			rest = proofbound.AbsSumUpper(rest, e.Rest)
		} else if m.VolSymDiff > 0 {
			cells = append(cells, topo.ErrorCell{Box: topo.BoxOf(m.Vertices...).Grown(m.Bound), Volume: m.VolSymDiff})
		}
		rest = proofbound.AbsSumUpper(rest, projectionVolume(m, p.move))
		most = max(most, p.move)
	}
	rest = proofbound.AbsSumUpper(rest, projectionVolume(mesh, most))
	cells, err := topo.MergeCells(proofbound.NewWorkBudget(ctx), cells)
	if err != nil {
		return err
	}
	mesh.Located = topo.NewLocatedError(mesh.Vertices, mesh.Triangles, mesh.VolSymDiff, cells, rest)
	return nil
}
