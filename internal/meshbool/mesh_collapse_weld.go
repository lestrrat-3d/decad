package meshbool

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/r3"
)

// This file chooses the floats of a stitched mesh's vertices so that no facet
// rounds to three points of one line (mesh_stitch.go). Such a held facet has no
// plane, so no later Boolean can read the mesh as an operand (operand_prep.go).
// The usual one is a sliver with two corners a few float steps apart, which the
// needle flip (mesh_needle.go) leaves because every facet on that short edge is
// a needle.
//
// This is part of building a mesh whose facets have planes. It reads one facet
// at a time and does not check that the held mesh is embedded
// (StitchedMesh.Held).

// collapsePasses bounds the passes over the facets. A pass that welds nothing
// ends early.
const collapsePasses = 4

// weldCollapsed returns the floats held gives verts, with the two ends of the
// shortest edge of each collapsed facet given one float when that edge is at
// most needleUlps float steps long. Rounding then welds the two ends and drops
// the facet, as it does for two points that round to one float, and charges
// each vertex its whole distance from its exact point. The end that is its exact
// point stays, and otherwise the end with the lower index does. A collapsed
// facet with no edge that short stays. It returns held itself when it welds
// nothing, and never writes it.
func weldCollapsed(ctx context.Context, verts []proof.Xpt, held []r3.Vec, tris [][3]int) ([]r3.Vec, error) {
	out := held
	for range collapsePasses {
		move := map[r3.Vec]r3.Vec{}
		for t, tri := range tris {
			if t%256 == 0 {
				if err := ctx.Err(); err != nil {
					return nil, err
				}
			}
			u, w, ok := collapsedShortEdge(out, tri)
			if !ok {
				continue
			}
			if u > w {
				u, w = w, u
			}
			if !proof.XptDenotes(verts[u], out[u]) && proof.XptDenotes(verts[w], out[w]) {
				u, w = w, u
			}
			// One weld per point and pass: a chain is followed by the next pass.
			_, movedU := move[out[u]]
			_, movedW := move[out[w]]
			if !movedU && !movedW {
				move[out[w]] = out[u]
			}
		}
		if len(move) == 0 {
			return out, nil
		}
		next := slices.Clone(out)
		for i, p := range out {
			if to, ok := move[p]; ok {
				next[i] = to
			}
		}
		out = next
	}
	return out, nil
}

// collapsedShortEdge returns the ends of the shortest edge of tri when its
// three held corners are distinct points of one line and that edge is at most
// needleUlps float steps long.
func collapsedShortEdge(held []r3.Vec, tri [3]int) (int, int, bool) {
	// Only a needle can lie on one line, so the float reading answers for every
	// other facet.
	if _, needle := needleEdge(held, tri); !needle {
		return 0, 0, false
	}
	a, b, c := held[tri[0]], held[tri[1]], held[tri[2]]
	if a == b || b == c || c == a ||
		!zeroXpt(proof.XtriangleNormal(proof.XptOf(a), proof.XptOf(b), proof.XptOf(c))) {
		return 0, 0, false
	}
	short, k := math.Inf(1), 0
	for j := range 3 {
		if l := held[tri[(j+1)%3]].Sub(held[tri[j]]).Len(); l < short {
			short, k = l, j
		}
	}
	scale := 0.0
	for _, p := range []r3.Vec{a, b, c} {
		scale = max(scale, math.Abs(p.X), math.Abs(p.Y), math.Abs(p.Z))
	}
	if short > needleUlps*(math.Nextafter(scale, math.Inf(1))-scale) {
		return 0, 0, false
	}
	return tri[k], tri[(k+1)%3], true
}
