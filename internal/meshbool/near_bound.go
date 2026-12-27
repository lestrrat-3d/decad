package meshbool

import (
	"context"
	"slices"
)

// A lower figure is a second bound per held vertex, never larger than the stated one, that only the put-off contact
// check of Verify reads (agent-docs/faceted-source-retention-design.md). The stated bounds, and every decision, are
// those of a Boolean that records none.

// SetVertexNear gives the operand the lower figures near, one per vertex.
func (bm *BoolMesh) SetVertexNear(near []float64) {
	bm.VertexNear = near
	bm.FacetNear = make([]float64, len(bm.Tris))
	for i, tri := range bm.Tris {
		bm.FacetNear[i] = max(near[tri[0]], near[tri[1]], near[tri[2]])
	}
}

func (bm *BoolMesh) nearVertex(v int) float64 {
	if bm.VertexNear == nil {
		return bm.VertexBound[v]
	}
	return min(bm.VertexNear[v], bm.VertexBound[v])
}

func (bm *BoolMesh) nearFacet(i int) float64 {
	if bm.FacetNear == nil {
		return bm.FacetBound[i]
	}
	return min(bm.FacetNear[i], bm.FacetBound[i])
}

// nearCornerBound is CutCornerBound over the lower figures.
func nearCornerBound(m *BoolMesh, i int, cornerKeys [3]string, key string, rims map[string]float64) float64 {
	beta, known := 0.0, false
	for k, ck := range cornerKeys {
		if ck == key {
			beta, known = max(beta, m.nearVertex(m.Tris[i][k])), true
		}
	}
	if rim, ok := rims[key]; ok {
		beta, known = max(beta, rim), true
	}
	if !known {
		return m.nearFacet(i)
	}
	return beta
}

// lowerClaims is the lower figure of each exact vertex of a stitch (x) and of each of its facets (facet), carried
// beside the stitch's own claims. No decision of the stitch reads it.
type lowerClaims struct {
	x, facet []float64
}

// lowerClaimsOf returns the lower claims of a stitch of kept over tris, whose facet i is kept[i], or nil where no kept
// corner has a lower figure than its bound.
func lowerClaimsOf(kept []KeptFacet, tris [][3]int, verts int) *lowerClaims {
	if !slices.ContainsFunc(kept, func(f KeptFacet) bool {
		return f.Near[0] < f.Beta[0] || f.Near[1] < f.Beta[1] || f.Near[2] < f.Beta[2]
	}) {
		return nil
	}
	low := &lowerClaims{x: make([]float64, verts), facet: make([]float64, len(tris))}
	for i, f := range kept {
		for k, v := range tris[i] {
			near := min(f.Near[k], f.Beta[k])
			low.x[v] = max(low.x[v], near)
			low.facet[i] = max(low.facet[i], near)
		}
	}
	return low
}

// lowerBounds states out's vertex bounds over the lower claims x in place of the claims the stitch read. It returns nil
// where no vertex's bound is lower.
func (out *StitchedMesh) lowerBounds(ctx context.Context, x []float64) ([]float64, error) {
	bounds, err := heldVertexBounds(ctx, out.gaps, x, out.remap, len(out.Verts))
	if err != nil {
		return nil, err
	}
	chargeSplits(out.splits, bounds)
	lower := false
	for i, b := range out.VertexBound {
		if bounds[i] = min(bounds[i], b); bounds[i] < b {
			lower = true
		}
	}
	if !lower {
		return nil, nil
	}
	return bounds, nil
}
