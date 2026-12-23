package meshbool

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/edgetable"
	"github.com/lestrrat-3d/decad/internal/proof"
)

// This file removes the collapsed facets of a rounded stitched mesh
// (mesh_stitch.go). A collapsed facet has three distinct held corners on one
// line. It has no plane, so no later Boolean can read the mesh as an operand
// (operand_prep.go). A sliver along an edge rounds to a row of them.
//
// This is part of building a mesh whose facets have planes. It reads one facet
// and its neighbour at a time and does not check that the held mesh is embedded
// (StitchedMesh.Held).

// splitCollapsed removes, in place, the collapsed facets of m. The middle
// corner of such a facet lies on its longest edge, so the neighbour across that
// edge is split there into two facets, which take the neighbour's source. The
// held surface stays the same point set, because the collapsed facet covers
// none of it, and no vertex moves. A facet whose split would repeat an edge or
// make another collapsed facet stays. It returns the middle corners it used.
func splitCollapsed(ctx context.Context, m *StitchedMesh) ([]int, error) {
	var collapsed []int
	for t, tri := range m.Tris {
		if t%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		if m.collapsed(tri) {
			collapsed = append(collapsed, t)
		}
	}
	if len(collapsed) == 0 {
		return nil, nil
	}
	edges := edgetable.New(3 * len(m.Tris))
	for t, tri := range m.Tris {
		for k := range 3 {
			edges.Set(tri[k], tri[(k+1)%3], t)
		}
	}
	// Each split leaves one collapsed facet fewer, so the passes end. A facet of
	// a row may have to wait until its neighbour in the row is gone.
	var middles []int
	for changed := true; changed; {
		changed = false
		left := collapsed[:0]
		for i, t := range collapsed {
			if i%256 == 0 {
				if err := ctx.Err(); err != nil {
					return nil, err
				}
			}
			if b, ok := m.splitNeighbour(t, edges); ok {
				middles = append(middles, b)
				changed = true
				continue
			}
			left = append(left, t)
		}
		collapsed = left
	}
	return middles, nil
}

// collapsed reports whether the distinct held corners of tri lie on one line.
func (m *StitchedMesh) collapsed(tri [3]int) bool {
	// Only a needle can lie on one line, so the float reading answers for every
	// other facet.
	if _, needle := needleEdge(m.Verts, tri); !needle {
		return false
	}
	return zeroXpt(proof.XtriangleNormal(proof.XptOf(m.Verts[tri[0]]), proof.XptOf(m.Verts[tri[1]]), proof.XptOf(m.Verts[tri[2]])))
}

// splitNeighbour replaces the collapsed facet t and the facet across its
// longest edge by the two halves of that facet, and returns the corner of t the
// halves share.
func (m *StitchedMesh) splitNeighbour(t int, edges *edgetable.Table) (int, bool) {
	tri := m.Tris[t]
	k, _ := needleEdge(m.Verts, tri)
	u, w, b := tri[k], tri[(k+1)%3], tri[(k+2)%3]
	o, ok := edges.Get(w, u)
	if !ok || o == t {
		return 0, false
	}
	d := -1
	for _, v := range m.Tris[o] {
		if v != u && v != w {
			d = v
		}
	}
	if d < 0 || d == b {
		return 0, false
	}
	if _, exists := edges.Get(b, d); exists {
		return 0, false
	}
	if _, exists := edges.Get(d, b); exists {
		return 0, false
	}
	left, right := [3]int{u, d, b}, [3]int{d, w, b}
	if m.collapsed(left) || m.collapsed(right) {
		return 0, false
	}
	for _, e := range [][2]int{{u, w}, {w, b}, {b, u}, {w, u}, {u, d}, {d, w}} {
		edges.Delete(e[0], e[1])
	}
	m.Tris[t], m.Tris[o] = left, right
	m.Src[t] = m.Src[o]
	for k := range 3 {
		edges.Set(left[k], left[(k+1)%3], t)
		edges.Set(right[k], right[(k+1)%3], o)
	}
	return b, true
}
