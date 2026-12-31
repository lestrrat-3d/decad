package meshbool

import (
	"slices"

	"github.com/lestrrat-3d/r3"
)

// FlatCorner names a kept corner on one source face by its rounded place.
type FlatCorner struct {
	Src int
	At  r3.Vec
}

// FlatBounds holds each kept corner's bound on its own planar face, its rims included
// (agent-docs/faceted-vertex-bounds-design.md §3.8). A corner it does not hold takes its vertex bound.
type FlatBounds map[FlatCorner]float64

// flatEntry is the last figure a vertex gave to FlatBounds. group is one more than the source group, so zero is none.
type flatEntry struct {
	group int
	bound float64
}

func (b FlatBounds) add(src int, at r3.Vec, bound float64) {
	b[FlatCorner{src, at}] = max(b[FlatCorner{src, at}], bound)
}

// flatOwn is facet i's bound away from its face's curved trims, or its own bound where the operand states none.
func (bm *BoolMesh) flatOwn(i int) float64 {
	if !bm.flat(i) {
		return bm.FacetBound[i]
	}
	return bm.PlanarOwn[i]
}

// RaiseFacets makes each facet's bound, and its planar one, at least what least gives.
func (bm *BoolMesh) RaiseFacets(least func(f int) float64) {
	bm.FacetBound, bm.PlanarOwn = slices.Clone(bm.FacetBound), slices.Clone(bm.PlanarOwn)
	for _, bounds := range [2][]float64{bm.FacetBound, bm.PlanarOwn} {
		for f := range bounds {
			bm.raised = bm.raised || least(f) > 0
			bounds[f] = max(bounds[f], least(f))
		}
	}
}
