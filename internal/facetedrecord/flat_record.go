package facetedrecord

import (
	"github.com/lestrrat-3d/decad/internal/facetproof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// placedFlat is the flat record on the image of the held mesh under delta, which stretches a length by at most stretch. The
// chords move with it, and their rounding widens the reach. It is nil where the payload states none, or where a facet's
// corners changed.
func (fp Payload) placedFlat(placed facetproof.PlacedMesh, delta r3.Transform, stretch float64) *topo.FlatRecord {
	rec := fp.Flat
	if !rec.Holds(len(fp.Tris), fp.Verts, fp.VertexBound) || len(placed.Tris) != len(fp.Tris) || len(placed.VertexBound) != len(fp.VertexBound) {
		return nil
	}
	out := &topo.FlatRecord{Own: make([]float64, len(rec.Own)), Chords: map[int][][2]r3.Vec{}, Reach: map[int]float64{},
		Of: topo.VertexDigest(placed.Verts, placed.VertexBound)}
	for t, tri := range placed.Tris {
		if tri != fp.Tris[t] {
			return nil
		}
		out.Own[t] = proofbound.AbsSumUpper(proofbound.ProductUpper(rec.Own[t], stretch), placedGrowth(fp, placed, tri))
	}
	for g, chords := range rec.Chords {
		round := 0.0
		for _, c := range chords {
			out.Chords[g] = append(out.Chords[g], [2]r3.Vec{delta.Apply(c[0]), delta.Apply(c[1])})
			round = max(round, placed.PointRound(c[0]), placed.PointRound(c[1]))
		}
		out.Reach[g] = proofbound.AbsSumUpper(proofbound.ProductUpper(rec.Reach[g], stretch), round)
	}
	return out
}
