package planar

import (
	"cmp"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/proof"
)

// supportFaces bounds how many faces of each solid supportsApart tries.
const supportFaces = 64

// supportsApart reports whether one facet plane of a or b leaves the two solids at most margin of overlap along its
// normal. No vertex of either solid is then deep in the other: a solid lies on its own side of a plane parallel to the
// facet, a vertex of the other solid lies beyond that plane or within margin of it, and the ball of radius margin around
// it leaves the solid. false proves nothing. poll is charged once per facet and once per vertex read.
func (k *planarKernel) supportsApart(a, b *planarPrep, margin proof.Dyadic) (bool, error) {
	low, _ := proof.FloatBounds(margin)
	if !(low > 0) {
		return false, nil
	}
	for _, side := range [2][2]*planarPrep{{a, b}, {b, a}} {
		facets, err := k.largestFacets(side[0])
		if err != nil {
			return false, err
		}
		for _, t := range facets {
			if apart, err := k.supportApart(side[0], t, side[1], low); err != nil || apart {
				return apart, err
			}
		}
	}
	return false, nil
}

// largestFacets is the largest facet of each face of p, the largest first, at most supportFaces of them.
func (k *planarKernel) largestFacets(p *planarPrep) ([]int, error) {
	size := func(t int) float64 {
		n := &p.normalBox[t]
		return math.Abs(n.lo[0]) + math.Abs(n.lo[1]) + math.Abs(n.lo[2])
	}
	largest := make(map[int]int)
	for t, face := range p.s.Faces {
		if err := k.poll(); err != nil {
			return nil, err
		}
		if held, ok := largest[face]; !ok || size(t) > size(held) {
			largest[face] = t
		}
	}
	out := make([]int, 0, len(largest))
	for _, t := range largest {
		out = append(out, t)
	}
	slices.SortFunc(out, func(x, y int) int { return cmp.Or(cmp.Compare(size(y), size(x)), cmp.Compare(x, y)) })
	return out[:min(len(out), supportFaces)], nil
}

// supportApart is supportsApart for the plane of facet t of own. It stops at the first vertex that shows more overlap.
func (k *planarKernel) supportApart(own *planarPrep, t int, other *planarPrep, margin float64) (bool, error) {
	normal, corner := own.normalBox[t], own.vertBox[own.s.Tris[t][0]]
	squared := 0.0
	for axis := range 3 {
		if lo, hi := normal.lo[axis], normal.hi[axis]; lo > 0 || hi < 0 {
			least := min(math.Abs(lo), math.Abs(hi))
			squared = addDown(squared, mulDown(least, least))
		}
	}
	limit := mulDown(margin, math.Nextafter(math.Sqrt(squared), 0))
	if !(limit > 0) {
		return false, nil
	}
	top, foot := math.Inf(-1), math.Inf(1)
	for i := range max(len(own.vertBox), len(other.vertBox)) {
		if i < len(own.vertBox) {
			if err := k.poll(); err != nil {
				return false, err
			}
			_, hi := dotEnclosure(own.vertBox[i], corner, normal)
			top = max(top, hi)
		}
		if i < len(other.vertBox) {
			if err := k.poll(); err != nil {
				return false, err
			}
			lo, _ := dotEnclosure(other.vertBox[i], corner, normal)
			foot = min(foot, lo)
		}
		// top only grows and foot only falls. A NaN fails here too.
		if !(subUp(top, foot) <= limit) {
			return false, nil
		}
	}
	return true, nil
}
