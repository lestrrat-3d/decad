package modifyselect

import (
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// DropSeamEdges is edges without the lateral edges at a circle's seam: where the
// section records one circle as two arcs that meet at its parameter zero
// (sectionrecord.JoinCircleSeam), the two walls are one cylinder and the edge
// between them is no corner to fillet or chamfer (agent-docs/modify-design.md
// §5 S4). A seam edge is named by the two walls it lies between, never by where
// it lies, since a real corner may stand any small distance from it. Only a
// prism's edges are dropped, and a selection of seam edges alone is returned
// whole, so it keeps the refusal of a smooth join.
func DropSeamEdges(b *topo.Body, edges []*topo.Edge) []*topo.Edge {
	pp, ok := b.Payload.(prismrecord.Payload)
	if !ok {
		return edges
	}
	var seams [][2]provenance.Ref
	for li, loop := range append([]sectionrecord.LoopRecord{pp.Profile.Outer}, pp.Profile.Holes...) {
		segs := loop.Segments
		for j := range segs {
			k := (j + 1) % len(segs)
			if _, _, seam := sectionrecord.JoinCircleSeam(segs[j], segs[k]); seam {
				wall := func(s int) provenance.Ref {
					return provenance.Ref{Producer: b.Origin.Producer, Role: fmt.Sprintf("side(%d,%d)", li, s)}
				}
				seams = append(seams, [2]provenance.Ref{wall(j), wall(k)})
			}
		}
	}
	if len(seams) == 0 {
		return edges
	}
	kept := make([]*topo.Edge, 0, len(edges))
	for _, edge := range edges {
		if !slices.ContainsFunc(seams, func(s [2]provenance.Ref) bool { return between(edge, s[0], s[1]) }) {
			kept = append(kept, edge)
		}
	}
	if len(kept) == 0 {
		return edges
	}
	return kept
}

// between reports whether edge's two faces are the ones named a and b.
func between(edge *topo.Edge, a, b provenance.Ref) bool {
	if len(edge.Faces) != 2 {
		return false
	}
	first, second := edge.Faces[0].Origins, edge.Faces[1].Origins
	return slices.Contains(first, a) && slices.Contains(second, b) ||
		slices.Contains(first, b) && slices.Contains(second, a)
}
