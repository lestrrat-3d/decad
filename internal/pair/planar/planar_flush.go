package planar

import "github.com/lestrrat-3d/decad/internal/proof"

// The flush scan reads the first flushFacets facets of the first solid against
// at most flushPairs facets of the second, so a pair with no flush patch there
// pays a fixed amount for it.
const (
	flushFacets = 16
	flushPairs  = 256
)

// ClassifyPlanarVerdict is ClassifyPlanar for a caller that reads only the
// relation, reason and gap. A flush overlap answers Overlapping at once, with
// no crossing list, even where the full scan would pass its work limit.
func ClassifyPlanarVerdict(a, b *PlanarSolid, poll func() error) (PlanarResult, error) {
	return classifyGap(a, b, PlanarHint{}, true, true, poll)
}

// ClassifyPlanarVerdictWithin is ClassifyPlanarWithin under the same terms as
// ClassifyPlanarVerdict.
func ClassifyPlanarVerdictWithin(a, b *PlanarSolid, margin proof.Dyadic, poll func() error) (PlanarResult, error) {
	return classifyWithin(a, b, margin, true, poll)
}

// facetsCoplanar reports that every vertex of a's facet ta lies on the plane of
// b's facet tb.
func facetsCoplanar(a *planarPrep, ta int, b *planarPrep, tb int) bool {
	for _, v := range a.s.Tris[ta] {
		if crossingPlaneSign(b, tb, a, v) != 0 {
			return false
		}
	}
	return true
}

// flushOverlap looks among a few leading facet pairs for two coplanar facets
// that share area and face the same way. One such pair puts both materials on
// the same side of that area, which proves the solids overlap. A false answer
// proves nothing.
func flushOverlap(a, b *planarPrep) bool {
	a.floatBoxes()
	b.floatBoxes()
	tree := b.boxTree()
	var near []int
	pairs := 0
	for ta := range min(len(a.s.Tris), flushFacets) {
		near = tree.query(a.triBox[ta], near)
		for _, tb := range near {
			if pairs++; pairs > flushPairs {
				return false
			}
			if facetsCoplanar(a, ta, b, tb) && proof.DvDot(a.normal[ta], b.normal[tb]).Sign() > 0 &&
				coplanarAreaOverlap(a, ta, b, tb) {
				return true
			}
		}
	}
	return false
}
