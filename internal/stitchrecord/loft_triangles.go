package stitchrecord

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/loftrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfaceplace"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// LoftTriangles is the source Loft's own triangles of a face that Unstitch split from it: a face's allowance is proven
// for these (agent-docs/surface-design.md §6.2). piece is a face of the Unstitch result, placed or not. The triangles
// are over piece's own vertices and matched to the face by its directed boundary edges, all in one winding, which the
// caller turns to the face's walk. ok is false where piece is no such face, where two corners or two source vertices
// share a position, or where the edges do not match.
func LoftTriangles(ctx context.Context, piece *topo.Face) ([][3]*topo.Vertex, bool, error) {
	var none [][3]*topo.Vertex
	if piece.Body == nil {
		return none, false, nil
	}
	up, ok := piece.Body.Payload.(UnstitchPayload)
	if !ok || up.Face.Body == nil || len(up.Against) != 0 || len(piece.Loops) != len(up.Face.Loops) {
		return none, false, nil
	}
	lp, ok := up.Face.Body.Payload.(loftrecord.Payload)
	if !ok {
		return none, false, nil
	}
	budget := proofbound.NewWorkBudget(ctx)
	// The piece copies the source face coedge by coedge, so a corner's slot names a vertex of each. A placement that
	// reflects runs each loop back. A record whose loops Against names is declined above: no Loft piece carries one
	// today.
	mirrored := up.Xform.IsReflection()
	var held []*topo.Vertex
	corner := map[r3.Vec]int{}
	boundary := map[[2]int]struct{}{}
	for l, loop := range up.Face.Loops {
		first, n := len(held), len(loop.CoEdges)
		if len(piece.Loops[l].CoEdges) != n {
			return none, false, nil
		}
		for j, ce := range loop.CoEdges {
			if err := budget.Step(); err != nil {
				return none, false, err
			}
			p := topobuild.CoEdgeStart(ce).Position
			if _, dup := corner[p]; dup {
				return none, false, nil
			}
			corner[p] = len(held)
			boundary[[2]int{first + j, first + (j+1)%n}] = struct{}{}
			at, forward := surfaceplace.MirrorUse(j, n, ce.Forward, ce.Edge.Curve, mirrored)
			use := piece.Loops[l].CoEdges[at]
			if use.Forward != forward {
				return none, false, nil
			}
			held = append(held, topobuild.CoEdgeStart(topo.CoEdge{Edge: use.Edge, Forward: ce.Forward}))
		}
	}
	slot := map[int]int{}
	taken := make([]bool, len(held))
	for i, p := range lp.Verts {
		if err := budget.Step(); err != nil {
			return none, false, err
		}
		if s, ok := corner[p]; ok {
			if taken[s] {
				return none, false, nil
			}
			slot[i], taken[s] = s, true
		}
	}
	var tris [][3]int
	uses := map[[2]int]int{}
	for _, tri := range lp.Tris[lp.Walls:] {
		if err := budget.Step(); err != nil {
			return none, false, err
		}
		a, okA := slot[tri[0]]
		b, okB := slot[tri[1]]
		c, okC := slot[tri[2]]
		if okA && okB && okC {
			tris = append(tris, [3]int{a, b, c})
			uses[[2]int{a, b}]++
			uses[[2]int{b, c}]++
			uses[[2]int{c, a}]++
		}
	}
	// n corners and h holes take n + 2h - 2 triangles. Each boundary edge is used once, all in one sense, and each
	// other edge once in each sense.
	if len(slot) != len(held) || len(tris) != len(held)+2*(len(up.Face.Loops)-1)-2 {
		return none, false, nil
	}
	along, against := 0, 0
	for edge := range boundary {
		if err := budget.Step(); err != nil {
			return none, false, err
		}
		f, r := uses[edge], uses[[2]int{edge[1], edge[0]}]
		if f+r != 1 {
			return none, false, nil
		}
		along, against = along+f, against+r
	}
	if along != 0 && against != 0 {
		return none, false, nil
	}
	for edge, n := range uses {
		if err := budget.Step(); err != nil {
			return none, false, err
		}
		reverse := [2]int{edge[1], edge[0]}
		_, on := boundary[edge]
		_, back := boundary[reverse]
		if !on && !back && (n != 1 || uses[reverse] != 1) {
			return none, false, nil
		}
	}
	out := make([][3]*topo.Vertex, len(tris))
	for k, t := range tris {
		if err := budget.Step(); err != nil {
			return none, false, err
		}
		out[k] = [3]*topo.Vertex{held[t[0]], held[t[1]], held[t[2]]}
	}
	return out, true, nil
}

// keptLoftTriangles is, for each face of a Stitch that keeps its source Loft's triangles, those triangles over the
// face's own vertices. A face keeps them where it has more than three corners, its source is a direct Unstitch piece of
// a Loft and no weld moved a corner of it. newFaces[i] is the copy of srcFaces[i], and classOf names the class of each
// of its vertices. A corner is followed by its class: the copy may be placed, and its walk may run the other way round.
func keptLoftTriangles(ctx context.Context, plan *Plan, classOf map[*topo.Vertex]int,
	srcFaces, newFaces []*topo.Face) (map[*topo.Face][][3]*topo.Vertex, error) {
	kept := map[*topo.Face][][3]*topo.Vertex{}
	budget := proofbound.NewWorkBudget(ctx)
	for i, src := range srcFaces {
		// A face that chords nothing is passed over without a step, so a Stitch of such faces asks the context no more often.
		if src.ChordAllow <= 0 {
			continue
		}
		if err := budget.Step(); err != nil {
			return nil, err
		}
		if !topo.MoreThanATriangle(src) {
			continue
		}
		own, ok, err := LoftTriangles(ctx, src)
		if err != nil {
			return nil, err
		}
		if !ok {
			continue
		}
		live := map[int]*topo.Vertex{}
		for _, loop := range newFaces[i].Loops {
			for _, ce := range loop.CoEdges {
				if err := budget.Step(); err != nil {
					return nil, err
				}
				v := topobuild.CoEdgeStart(ce)
				live[classOf[v]] = v
			}
		}
		// The weld's own motion is read before any placement: the table holds the operands' positions.
		unmoved := true
		at := map[*topo.Vertex]*topo.Vertex{}
		for _, loop := range src.Loops {
			for _, ce := range loop.CoEdges {
				if err := budget.Step(); err != nil {
					return nil, err
				}
				v := topobuild.CoEdgeStart(ce)
				class := plan.Table.classOf(v)
				at[v] = live[class]
				unmoved = unmoved && plan.Table.Vertices[class] == v.Position && at[v] != nil
			}
		}
		if !unmoved {
			continue
		}
		for k, tri := range own {
			if err := budget.Step(); err != nil {
				return nil, err
			}
			own[k] = [3]*topo.Vertex{at[tri[0]], at[tri[1]], at[tri[2]]}
		}
		kept[newFaces[i]] = own
	}
	return kept, nil
}

// againstWalk reports whether tris, wound one way and matched to f's boundary, run against f's walk. It steps budget
// once per triangle it reads.
func againstWalk(budget *proofbound.WorkBudget, tris [][3]*topo.Vertex, f *topo.Face) (bool, error) {
	walk := f.Loops[0].CoEdges
	a, b := topobuild.CoEdgeStart(walk[0]), topobuild.CoEdgeStart(walk[1])
	for _, t := range tris {
		if err := budget.Step(); err != nil {
			return false, err
		}
		for k := range t {
			if t[k] == b && t[(k+1)%3] == a {
				return true, nil
			}
		}
	}
	return false, nil
}
