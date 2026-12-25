package meshbool

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/proof"
)

// cutStrip is a pair of cut facets that together are one flat strip: two
// facets of one source face that share a long edge, lie exactly in one plane
// and join to a strictly convex quadrilateral. The cutter cuts such a pair as
// one polygon, so a stop line makes no point on the edge the two share.
type cutStrip struct {
	// twin is the other facet, and edge the shared edge's index in the first.
	twin, edge int
}

// findStrips pairs the facets of cutFacets into strips, by the facet that
// comes first, and returns the facets left to cut in their order without the
// second facet of each pair. A facet with a coplanar partner in the other
// operand stays alone.
func (s *cutStops) findStrips(m *BoolMesh, cuts map[int][]Xseg, coplanar func(int) bool, cutFacets []int) []int {
	if s == nil {
		return cutFacets
	}
	second := map[int]struct{}{}
	free := func(i int) *cutStop {
		if _, ok := second[i]; ok || len(cuts[i]) == 0 || coplanar(i) {
			return nil
		}
		if _, ok := s.strips[i]; ok {
			return nil
		}
		return s.of(m, i)
	}
	for _, i := range cutFacets {
		stop := free(i)
		if stop == nil {
			continue
		}
		best, length := cutStrip{twin: -1}, 0.0
		for k := range 3 {
			j, ok := m.TwinFacet(i, k)
			if !ok || m.Src[j] != m.Src[i] {
				continue
			}
			l := m.Verts[m.Tris[i][(k+1)%3]].Sub(m.Verts[m.Tris[i][k]]).Len()
			if l <= length {
				continue
			}
			other := free(j)
			if other == nil || other.Axis != stop.Axis || !convexStrip(m, i, j, k) {
				continue
			}
			best, length = cutStrip{twin: j, edge: k}, l
		}
		if best.twin < 0 {
			continue
		}
		if s.strips == nil {
			s.strips = map[int]cutStrip{}
		}
		s.strips[i] = best
		second[best.twin] = struct{}{}
	}
	if len(second) == 0 {
		return cutFacets
	}
	left := make([]int, 0, len(cutFacets)-len(second))
	for _, i := range cutFacets {
		if _, ok := second[i]; !ok {
			left = append(left, i)
		}
	}
	return left
}

// apexOf is the corner of facet j that is not on edge k of facet i.
func apexOf(m *BoolMesh, i, j, k int) int {
	t := m.Tris[j]
	return t[0] + t[1] + t[2] - m.Tris[i][k] - m.Tris[i][(k+1)%3]
}

// convexStrip reports whether facets i and j, which share edge k of i, lie
// exactly in one plane and join to a strictly convex quadrilateral.
func convexStrip(m *BoolMesh, i, j, k int) bool {
	t, n := m.Tris[i], m.Norms[i]
	x := m.Xverts
	a, w, b, c := x[t[k]], x[apexOf(m, i, j, k)], x[t[(k+1)%3]], x[t[(k+2)%3]]
	return proof.OrientSignExact(a, b, c, w) == 0 &&
		PlaneSide(a, w, b, n) > 0 && PlaneSide(w, b, c, n) > 0 &&
		PlaneSide(b, c, a, n) > 0 && PlaneSide(c, a, w, n) > 0
}

// cutFacet cuts facet i, or the strip i leads. A strip whose contacts do not
// run cleanly over the shared edge is cut facet by facet.
func (s *cutStops) cutFacet(ctx context.Context, m *BoolMesh, cuts map[int][]Xseg, i int, projections *cutProjectionScratch) cutFacetResult {
	alone := func(f int) ([]CutRegion, error) {
		return cutTriangleStops(ctx, XtriCorners(m, f), m.Norms[f], cuts[f], projections, s.of(m, f))
	}
	var strip cutStrip
	ok := false
	if s != nil {
		strip, ok = s.strips[i]
	}
	if !ok {
		regions, err := alone(i)
		return cutFacetResult{regions: regions, err: err}
	}
	j := strip.twin
	if regions, err := s.cutStripFacets(ctx, m, cuts, i, strip, projections); err == nil && regions != nil {
		return cutFacetResult{regions: regions, strip: true, twin: j}
	}
	regions, err := alone(i)
	if err != nil {
		return cutFacetResult{err: err}
	}
	twinRegions, err := alone(j)
	return cutFacetResult{regions: regions, twin: j, twinRegions: twinRegions, err: err}
}

// cutStripFacets cuts the strip facet i leads as one polygon, or returns nil
// when a contact ends on the shared edge, runs along it or follows an edge of
// the other operand.
func (s *cutStops) cutStripFacets(ctx context.Context, m *BoolMesh, cuts map[int][]Xseg, i int, strip cutStrip, projections *cutProjectionScratch) ([]CutRegion, error) {
	t, x := m.Tris[i], m.Xverts
	a, b := x[t[strip.edge]], x[t[(strip.edge+1)%3]]
	apex := apexOf(m, i, strip.twin, strip.edge)
	n := m.Norms[i]

	// A contact point on the shared edge lies inside the strip. The contact
	// must reach it from both facets.
	corner := map[string]struct{}{a.Key(): {}, b.Key(): {}}
	met := map[string][2]bool{}
	segs := make([]Xseg, 0, len(cuts[i])+len(cuts[strip.twin]))
	for side, f := range [2]int{i, strip.twin} {
		for _, seg := range cuts[f] {
			if seg.ViaParity {
				return nil, nil
			}
			on := 0
			for _, end := range []struct {
				p    proof.Xpt
				edge *bool
			}{{seg.A, &seg.AOnEdge}, {seg.B, &seg.BOnEdge}} {
				if !*end.edge || PlaneSide(a, b, end.p, n) != 0 {
					continue
				}
				on++
				key := end.p.Key()
				if _, ok := corner[key]; ok {
					continue
				}
				*end.edge = false
				at := met[key]
				at[side] = true
				met[key] = at
			}
			if on == 2 {
				return nil, nil
			}
			segs = append(segs, seg)
		}
	}
	for _, at := range met {
		if !at[0] || !at[1] {
			return nil, nil
		}
	}

	stop, twinStop := s.of(m, i), s.of(m, strip.twin)
	if stop == nil || twinStop == nil {
		return nil, nil
	}
	if stop.Lo == nil {
		stop.Lo = twinStop.Lo
	}
	if stop.Hi == nil {
		stop.Hi = twinStop.Hi
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	tc := newTriCutter(ctx, projections)
	tc.stop = stop
	tc.fourth = &x[t[(strip.edge+2)%3]]
	return tc.cut(ctx, [3]proof.Xpt{a, x[apex], b}, n, segs)
}

// stripCornerBound is CutCornerBound for a corner of a piece cut from the
// strip of facets i and j: a point that is neither a corner of one of them nor
// a rim vertex takes the larger facet bound.
func stripCornerBound(m *BoolMesh, i, j int, keysI, keysJ [3]string, key string, rims map[string]float64) float64 {
	has := func(keys [3]string) bool { return keys[0] == key || keys[1] == key || keys[2] == key }
	switch {
	case has(keysI):
		return CutCornerBound(m, i, keysI, key, rims)
	case has(keysJ):
		return CutCornerBound(m, j, keysJ, key, rims)
	}
	return max(CutCornerBound(m, i, keysI, key, rims), CutCornerBound(m, j, keysJ, key, rims))
}
