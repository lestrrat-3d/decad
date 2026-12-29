package meshbool

import (
	"context"
	"slices"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// Settle reports whether Patches bounds each edge and marks none of the bounds loose. area is then a sum of areas that
// holds as the sum of those Patches states does. It stops at the first window that bounds an edge, so it is far cheaper
// than Patches, and it says nothing about how small the bounds are (agent-docs/faceted-vertex-bounds-design.md §3.2.5,
// "Quick reading"). One reading of the facets may answer for all the edges (layerReading). ok is false for a read that ctx ended too. The operands must have no patches of their own. Calls must
// overlap neither one another nor those of Patches.
func (r *AlongRead) Settle(ctx context.Context) (area float64, ok bool) {
	if r.Open || r.pending != nil {
		return 0, false
	}
	charge := workLimit(ctx, maxAlongWork)
	var held [2]*BoolMesh
	var pair [2]*cornerMesh
	for k, c := range [2]*BoolMesh{r.a, r.b} {
		if charge(wholeWork*len(c.Tris)) != nil {
			return 0, false
		}
		bm, err := c.whole(ctx)
		if err != nil {
			return 0, false
		}
		held[k], pair[k] = bm, &cornerMesh{ctx: ctx, bm: bm, charge: charge, op: r.op}
	}
	// Patches builds the same meshes, and is asked next where this read fails.
	r.built = held
	asks := slices.Clone(r.edges)
	for i := range asks {
		asks[i].many = len(asks) > maxCellEdges
	}
	// creaseBounds asks for the same first.
	for _, m := range pair {
		m.plant()
		m.loadSurfaces()
		if m.measure(); m.err != nil {
			return 0, false
		}
	}
	if area, ok := settleLayers(pair, asks); ok {
		r.built = [2]*BoolMesh{}
		return area, true
	}
	patches, _, ok := creaseBounds(ctx, pair, pair, nil, asks, creaseLimits{all: maxReadWork, exists: true})
	if !ok || ctx.Err() != nil {
		return 0, false
	}
	r.built = [2]*BoolMesh{}
	for i, p := range patches {
		if i == 0 {
			area = p.Area
			continue
		}
		area = proofbound.AbsSumUpper(area, p.Area)
	}
	return area, true
}
