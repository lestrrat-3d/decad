package stitchrecord

import (
	"github.com/lestrrat-3d/decad/internal/loftrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// LoftTriangles is the source Loft's own triangles of a face that Unstitch split from it, at the corners the piece
// holds: a face's allowance is proven for these (agent-docs/surface-design.md §6.2). piece is a face of the Unstitch
// result, placed or not. ok is false where it is no such piece.
func LoftTriangles(piece *topo.Face) ([][3]r3.Vec, bool) {
	if piece.Body == nil {
		return nil, false
	}
	up, ok := piece.Body.Payload.(UnstitchPayload)
	if !ok || up.Face.Body == nil {
		return nil, false
	}
	lp, ok := up.Face.Body.Payload.(loftrecord.Payload)
	if !ok {
		return nil, false
	}
	at := make(map[r3.Vec]int, len(lp.Verts))
	for i, p := range lp.Verts {
		at[p] = i
	}
	held := map[int]r3.Vec{}
	corners := 0
	for _, loop := range up.Face.Loops {
		for _, ce := range loop.CoEdges {
			p := topobuild.CoEdgeStart(ce).Position
			i, found := at[p]
			if !found {
				return nil, false
			}
			held[i] = up.Xform.Apply(p)
			corners++
		}
	}
	var tris [][3]r3.Vec
	for _, tri := range lp.Tris[lp.Walls:] {
		a, okA := held[tri[0]]
		b, okB := held[tri[1]]
		c, okC := held[tri[2]]
		if okA && okB && okC {
			tris = append(tris, [3]r3.Vec{a, b, c})
		}
	}
	// n corners and h holes take n + 2h - 2 triangles.
	if len(held) != corners || len(tris) != corners+2*(len(up.Face.Loops)-1)-2 {
		return nil, false
	}
	return tris, true
}

// keptLoftTriangles is, for each face of a Stitch that keeps its source Loft's triangles, those triangles over the
// face's own vertices. A face keeps them where it has more than three corners, its source is a direct Unstitch piece of
// a Loft and no weld moved a corner of it. newFaces[i] is the copy of srcFaces[i], coedge by coedge.
func keptLoftTriangles(plan *Plan, srcFaces, newFaces []*topo.Face) map[*topo.Face][][3]*topo.Vertex {
	kept := map[*topo.Face][][3]*topo.Vertex{}
	for i, src := range srcFaces {
		if src.ChordAllow <= 0 || !topo.MoreThanATriangle(src) {
			continue
		}
		tris, ok := LoftTriangles(src)
		if !ok {
			continue
		}
		at := map[r3.Vec]*topo.Vertex{}
		unmoved := true
		for l, loop := range src.Loops {
			for j, ce := range loop.CoEdges {
				v := topobuild.CoEdgeStart(ce)
				unmoved = unmoved && plan.Table.Vertices[plan.Table.Classes[v]] == v.Position
				at[v.Position] = topobuild.CoEdgeStart(newFaces[i].Loops[l].CoEdges[j])
			}
		}
		if !unmoved {
			continue
		}
		out := make([][3]*topo.Vertex, len(tris))
		for k, tri := range tris {
			out[k] = [3]*topo.Vertex{at[tri[0]], at[tri[1]], at[tri[2]]}
			unmoved = unmoved && out[k][0] != nil && out[k][1] != nil && out[k][2] != nil
		}
		if unmoved {
			kept[newFaces[i]] = out
		}
	}
	return kept
}
