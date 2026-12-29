package booleaneval

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// flatResult is the flat record of the stitched result (agent-docs/faceted-vertex-bounds-design.md §3.8), or nil where
// no facet gains over its vertex bounds. srcs and meshes are the two operands' source groups per facet and their meshes.
// A corner flat does not hold, or that stands for several exact ones, takes its vertex bound.
func flatResult(out *meshbool.StitchedMesh, flat meshbool.FlatBounds, srcs [2][]int, meshes [2]*topo.Mesh) *topo.FlatRecord {
	if len(flat) == 0 {
		return nil
	}
	rec := &topo.FlatRecord{Own: make([]float64, len(out.Tris)), Chords: map[int][][2]r3.Vec{}, Reach: map[int]float64{}}
	last := -1
	for k, m := range meshes {
		if planar := m.Planar(); planar != nil {
			for t, f := range m.Source {
				g := srcs[k][t]
				if g == last || math.IsInf(planar.Own[t], 1) {
					continue
				}
				last = g
				if _, seen := rec.Reach[g]; !seen {
					rec.Reach[g], rec.Chords[g] = planar.Reach[f], planar.Chords[f]
				}
			}
		}
	}
	// known is the last figure flat gave each vertex, for the group one less than its own.
	known := make([]struct {
		group int
		bound float64
	}, len(out.Verts))
	gains, src, held := false, -1, false
	for t, tri := range out.Tris {
		rec.Own[t] = math.Inf(1)
		if out.Src[t] != src {
			src = out.Src[t]
			_, held = rec.Reach[src]
		}
		if !held {
			continue
		}
		full, own := 0.0, 0.0
		for _, v := range tri {
			beta, at := out.VertexBound[v], out.Verts[v]
			full = max(full, beta)
			if beta <= own {
				continue
			}
			if e := &known[v]; e.group != src+1 {
				corner := meshbool.FlatCorner{Src: src, At: at}
				bound, ok := flat[corner]
				bound = max(bound, out.Inserted[corner])
				if _, merged := out.Merged[at]; merged || !ok {
					bound = math.Inf(1)
				}
				e.group, e.bound = src+1, bound
			}
			own = max(own, min(beta, known[v].bound))
		}
		own = proofbound.AbsSumUpper(own, out.Move)
		rec.Own[t] = min(own, full)
		gains = gains || own < full
	}
	if !gains {
		return nil
	}
	rec.Of = topo.VertexDigest(out.Verts, out.VertexBound)
	return rec
}
