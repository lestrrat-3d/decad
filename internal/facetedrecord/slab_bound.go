package facetedrecord

// SlabFacetBound returns the bound a plane's cut of the held mesh states, and whether beta records one entry per
// vertex. A facet's bound δ(t) is the largest entry of its three corners
// (agent-docs/faceted-vertex-bounds-design.md §2), and its true piece lies within δ(t) of it. So the plane can reach
// that piece only if the facet's corners do not all lie farther than halfWidth(δ(t)) to one side. The bound is the
// largest δ(t) of those facets. A cut that reaches no facet gives zero.
//
// dist is each vertex's signed distance from the plane along its unit normal, as meshslice.Slice returns it, and
// halfWidth adds the rounding of that distance to a facet's bound.
func SlabFacetBound(dist []float64, tris [][3]int, beta []float64,
	halfWidth func(float64) float64, tighten ...func(int, float64, float64) float64) (float64, bool) {
	if beta == nil || len(beta) != len(dist) {
		return 0, false
	}
	local := 0.0
	for i, tri := range tris {
		delta := max(beta[tri[0]], beta[tri[1]], beta[tri[2]])
		if delta <= local {
			continue
		}
		reach := halfWidth(delta)
		d0, d1, d2 := dist[tri[0]], dist[tri[1]], dist[tri[2]]
		if min(d0, d1, d2) > reach || max(d0, d1, d2) < -reach {
			continue
		}
		if len(tighten) != 0 && tighten[0] != nil {
			delta = tighten[0](i, delta, reach)
		}
		local = max(local, delta)
	}
	return local, true
}
