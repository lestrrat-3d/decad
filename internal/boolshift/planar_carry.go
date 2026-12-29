package boolshift

import (
	"maps"
	"slices"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// carryPlanar puts m's planar record on moved, the copy of m translated as a whole by move, with every bound grown by
// charge, the farthest a held vertex of moved stands from its place in m carried with the true body. The move takes
// each chord with the region beside it, so nothing else about the record changes. An earlier Boolean's record is dropped:
// moved keeps the vertex bounds of the held mesh, which a planar record of its own would lower.
func carryPlanar(m, moved *topo.Mesh, move r3.Vec, charge float64) {
	rec := m.Planar()
	if rec == nil || m.HoldsFlatRecord() {
		return
	}
	next := &topo.PlanarRecord{Own: slices.Clone(rec.Own), Chords: make(map[*topo.Face][][2]r3.Vec, len(rec.Chords)),
		Reach: maps.Clone(rec.Reach)}
	for t := range next.Own {
		next.Own[t] = proofbound.AbsSumUpper(next.Own[t], charge)
	}
	for f, chords := range rec.Chords {
		out := make([][2]r3.Vec, len(chords))
		for i, c := range chords {
			out[i] = [2]r3.Vec{c[0].Add(move), c[1].Add(move)}
		}
		next.Chords[f] = out
	}
	for f := range next.Reach {
		next.Reach[f] = proofbound.AbsSumUpper(next.Reach[f], charge)
	}
	moved.SetPlanarRecord(next)
}
