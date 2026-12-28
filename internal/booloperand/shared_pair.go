package booloperand

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// SamePair reports that a Boolean of x with each tool alone reads the chord tolerance, the pair diameter and the tool's
// floor that a Boolean of x with joined, the tools side by side, reads. The evaluator's limits on a held mesh come from
// them, so a tool that widens the joined pair would let another tool past a limit that refuses it alone. A tool with a
// curved face is never the same: its own chord can be finer than the pair's.
func SamePair(ctx context.Context, x, joined *topo.Body, tools []*topo.Body) bool {
	tol, diameter, err := PairChord(ctx, x, joined)
	if err != nil {
		return false
	}
	floor := ChordShare(ctx, joined).Floor
	for _, tool := range tools {
		own, across, err := PairChord(ctx, x, tool)
		if err != nil || own != tol || across != diameter || ChordShare(ctx, tool).Floor != floor || !planarFaces(tool) {
			return false
		}
	}
	return true
}

func planarFaces(b *topo.Body) bool {
	for _, l := range b.Lumps {
		for _, sh := range l.Shells {
			for _, f := range sh.Faces {
				if _, ok := f.Surface.(surfacegeom.Plane); !ok {
					return false
				}
			}
		}
	}
	return true
}
