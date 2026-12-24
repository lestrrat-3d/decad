package meshbool

import "context"

// triedDepths holds the facets, segments and facet pairs that a finished depth
// search examined at one bound without finding a witness. A later search of the
// same two meshes at the same bound would answer the same for each of them, so
// it passes over them. It counts them against its caps all the same: it looks
// at the candidates a search from nothing looks at, and gives its answer
// (agent-docs/evaluator-design.md §9). A nil *triedDepths holds nothing.
type triedDepths struct {
	inA, inB map[int]struct{}
	spans    map[[2]int]struct{}
	// pairs reports that the search probed every pair of its facets whose boxes
	// come within the bound, so that MaxDepthWitnessPairs left none out.
	pairs bool
}

// triedBy returns what a provenDepthExceeds call over n at bound b examined,
// given that it answered false.
func triedBy(ctx context.Context, bmA, bmB *BoolMesh, n NearContacts, b float64) (*triedDepths, error) {
	t := &triedDepths{inA: searchedFacets(n.CloseA), inB: searchedFacets(n.CloseB)}
	spans := n.Spans[:min(len(n.Spans), MaxDepthWitnessSpans)]
	t.spans = make(map[[2]int]struct{}, len(spans))
	for _, s := range spans {
		t.spans[[2]int{s.I, s.J}] = struct{}{}
	}
	pairs := 0
	for _, i := range n.CloseA[:min(len(n.CloseA), MaxDepthWitnessFacets)] {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		for _, j := range n.CloseB[:min(len(n.CloseB), MaxDepthWitnessFacets)] {
			if !BoxesWithin(bmA.Boxes[i], bmB.Boxes[j], b) {
				continue
			}
			if pairs++; pairs > MaxDepthWitnessPairs {
				return t, nil
			}
		}
	}
	t.pairs = true
	return t, nil
}

// searchedFacets is the set of the facets a depth search reads before its cap.
func searchedFacets(closeFacets []int) map[int]struct{} {
	closeFacets = closeFacets[:min(len(closeFacets), MaxDepthWitnessFacets)]
	set := make(map[int]struct{}, len(closeFacets))
	for _, f := range closeFacets {
		set[f] = struct{}{}
	}
	return set
}

// facets returns the examined facets of the first and of the second mesh.
func (t *triedDepths) facets() (map[int]struct{}, map[int]struct{}) {
	if t == nil {
		return nil, nil
	}
	return t.inA, t.inB
}

// span reports whether the search walked from the segment facets i and j share.
func (t *triedDepths) span(i, j int) bool {
	if t == nil {
		return false
	}
	_, ok := t.spans[[2]int{i, j}]
	return ok
}

// pair reports whether the search probed facets i and j against each other.
func (t *triedDepths) pair(i, j int) bool {
	if t == nil || !t.pairs {
		return false
	}
	_, okA := t.inA[i]
	_, okB := t.inB[j]
	return okA && okB
}
