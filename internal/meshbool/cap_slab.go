package meshbool

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// SetCapPlaneSlabs gives a zero slab to each facet of m whose three corners lie exactly in the plane its source face's
// CapRecord denotes (agent-docs/faceted-source-retention-design.md §11, "Recorded cap planes"). The face's true piece
// lies in that plane, which is then the facet's own, so no bound across it remains; FacetBound still bounds the rest. It
// must run after SetVertexBounds, and, like every tightening, Slab applies it on a facet's first read.
func (bm *BoolMesh) SetCapPlaneSlabs(m *topo.Mesh) {
	planes := map[*topo.Face]*exactPlane{}
	bm.pendingSlabs().flat = func(i int) bool { return bm.liesInCapPlane(m, i, planes) }
}

// SetCapPlaneSlabsReplay is SetCapPlaneSlabs for a bounded pass, which tightens every facet at once and charges each
// facet of a recorded face, and the reading of each such face's plane.
func (bm *BoolMesh) SetCapPlaneSlabsReplay(ctx context.Context, m *topo.Mesh, budget *proofbound.ReplayBudget) error {
	planes := map[*topo.Face]*exactPlane{}
	for i := range bm.Tris {
		if i >= len(m.Source) || m.Source[i] == nil || m.Source[i].CapRecord == nil {
			continue
		}
		work := uint64(capFacetWork)
		if _, read := planes[m.Source[i]]; !read {
			work += capPlaneWork
		}
		if err := budget.SpendWork(ctx, work); err != nil {
			return err
		}
		if bm.liesInCapPlane(m, i, planes) {
			bm.SlabBound[i] = 0
		}
	}
	return nil
}

// capPlaneWork and capFacetWork are the flat work a bounded pass charges for reading one record's plane and for testing
// one facet's corners against it: each is a fixed number of exact operations on float leaves.
const (
	capPlaneWork = 64
	capFacetWork = 16
)

// liesInCapPlane reports whether facet i's corners lie exactly in the plane its source face's CapRecord denotes. planes
// memoises each face's plane.
func (bm *BoolMesh) liesInCapPlane(m *topo.Mesh, i int, planes map[*topo.Face]*exactPlane) bool {
	if i >= len(m.Source) || m.Source[i] == nil || m.Source[i].CapRecord == nil {
		return false
	}
	f := m.Source[i]
	pl, read := planes[f]
	if !read {
		pl = capRecordPlane(f)
		planes[f] = pl
	}
	tri := bm.Tris[i]
	return pl != nil && pl.holds(bm.Verts[tri[0]], bm.Verts[tri[1]], bm.Verts[tri[2]])
}
