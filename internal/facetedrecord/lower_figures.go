package facetedrecord

import (
	"slices"

	"github.com/lestrrat-3d/decad/internal/topo"
)

// LowerFigures is a second bound per vertex, never larger than VertexBound (agent-docs/faceted-source-retention-design.md).
// It holds for one mesh and its bounds only: Of digests them, so a payload that a placement, a charge or a later
// operation changes states none.
type LowerFigures struct {
	Bound []float64
	Of    uint64
}

// SetLowerBound states near as the lower figures of fp's mesh as it is now.
func (fp *Payload) SetLowerBound(near []float64) {
	fp.Lower = LowerFigures{Bound: near, Of: topo.VertexDigest(fp.Verts, fp.VertexBound)}
}

// LowerBound returns the lower figures, or nil where fp states none for its mesh.
func (fp Payload) LowerBound() []float64 {
	if len(fp.Lower.Bound) == 0 || len(fp.Lower.Bound) != len(fp.VertexBound) ||
		fp.Lower.Of != topo.VertexDigest(fp.Verts, fp.VertexBound) {
		return nil
	}
	return slices.Clip(fp.Lower.Bound)
}
