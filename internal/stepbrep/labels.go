package stepbrep

import (
	"regexp"
	"strconv"

	"github.com/lestrrat-3d/decad/internal/stepread"
)

// facetedSolidProduct is the PRODUCT description decad's STEP writer gives a faceted solid, whose faces it labels.
const facetedSolidProduct = "faceted decad solid"

// faceLabel matches the name decad's faceted arm gives an ADVANCED_FACE: its source face's number, in decimal
// without leading zeros, at most ten digits (agent-docs/step-export-design.md, face labels).
var faceLabel = regexp.MustCompile(`^decad:face:(0|[1-9][0-9]{0,9})$`)

// applyLabels honours the face labels of a decad faceted solid (agent-docs/body-wire-design.md "Received topology and
// readings"): when the model has exactly one PRODUCT, described as a faceted decad solid, every walked face is planar
// and every edge a LINE, and every walked face's name is a label whose number is below the face count, each face's
// Group is its label renumbered from 0 by first appearance in walk order, and Labeled is set. Otherwise it changes
// nothing, so every Group stays -1. The planar, straight-edged rule keeps the labelled facet mesh the same at every
// chord, as the receiver's held facet mesh assumes. A label only groups faces; it never changes geometry and is never
// an error.
func applyLabels(m *stepread.Model, t *Topology) {
	if len(t.Faces) == 0 || !facetedSolid(m) {
		return
	}
	for _, f := range t.Faces {
		if f.Kind != SurfacePlane {
			return
		}
	}
	for _, e := range t.Edges {
		if e.Circle {
			return
		}
	}
	numbers := map[int64]int{}
	groups := make([]int, len(t.Faces))
	for i, f := range t.Faces {
		e := m.Entities[f.Entity]
		if len(e.Params) == 0 {
			return
		}
		name, ok := e.Params[0].(stepread.String)
		if !ok {
			return
		}
		match := faceLabel.FindStringSubmatch(string(name))
		if match == nil {
			return
		}
		k, err := strconv.ParseInt(match[1], 10, 64)
		if err != nil || k >= int64(len(t.Faces)) {
			return
		}
		g, seen := numbers[k]
		if !seen {
			g = len(numbers)
			numbers[k] = g
		}
		groups[i] = g
	}
	for i := range t.Faces {
		t.Faces[i].Group = groups[i]
	}
	t.Labeled = true
}

// facetedSolid reports a model with exactly one PRODUCT, described as a faceted decad solid.
func facetedSolid(m *stepread.Model) bool {
	products := 0
	description := ""
	for _, e := range m.Entities {
		if e.Name != "PRODUCT" {
			continue
		}
		products++
		if products > 1 {
			return false
		}
		if len(e.Params) >= 3 {
			if s, ok := e.Params[2].(stepread.String); ok {
				description = string(s)
			}
		}
	}
	return products == 1 && description == facetedSolidProduct
}
