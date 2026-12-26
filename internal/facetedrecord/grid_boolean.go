package facetedrecord

import "github.com/lestrrat-3d/decad/internal/topo"

// FromBoolean reports whether fp is a Boolean result, as a mesh a caller made a
// solid is not.
func (fp Payload) FromBoolean() bool { return fp.GridBoolean || fp.BooleanSimilaritySource }

// MarkGridBoolean sets GridBoolean on a faceted body that is not yet committed.
// Any other body is left as it is.
func MarkGridBoolean(body *topo.Body) {
	if p, ok := body.Payload.(Payload); ok {
		p.GridBoolean = true
		body.Payload = p
	}
}

// CarryGridBoolean marks body, which is not yet committed, when the record it was
// rebuilt from on its grid is a Boolean result.
func CarryGridBoolean(body *topo.Body, from Payload) {
	if from.FromBoolean() {
		MarkGridBoolean(body)
	}
}
