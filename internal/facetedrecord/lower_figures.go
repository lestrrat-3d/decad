package facetedrecord

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/r3"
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
	fp.Lower = LowerFigures{Bound: near, Of: meshDigest(fp.Verts, fp.VertexBound)}
}

// LowerBound returns the lower figures, or nil where fp states none for its mesh.
func (fp Payload) LowerBound() []float64 {
	if len(fp.Lower.Bound) == 0 || len(fp.Lower.Bound) != len(fp.VertexBound) ||
		fp.Lower.Of != meshDigest(fp.Verts, fp.VertexBound) {
		return nil
	}
	return slices.Clip(fp.Lower.Bound)
}

// meshDigest is FNV-1a over the words of the vertices and their bounds.
func meshDigest(verts []r3.Vec, bound []float64) uint64 {
	h := uint64(14695981039346656037)
	mix := func(v float64) { h = (h ^ math.Float64bits(v)) * 1099511628211 }
	for _, v := range verts {
		mix(v.X)
		mix(v.Y)
		mix(v.Z)
	}
	for _, b := range bound {
		mix(b)
	}
	return h
}
