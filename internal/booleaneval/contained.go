package booleaneval

import (
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// containedOperand is the operand of an Intersect that lies wholly inside the
// other one, 0 or 1, or -1 where nothing shows that
// (agent-docs/evaluator-design.md §9 "A contained operand").
//
// closeArea is the area of both operands' facets whose side of the other true
// body the held meshes do not show (meshbool.CloseArea). At zero every facet
// lies on the side its held mesh shows. Where the held result is then one
// operand's mesh, facet for facet, that operand's true boundary lies inside the
// other and the other's lies outside it, so the true common part is that
// operand. round is what rounding the result moved; any at all answers -1.
func containedOperand(budget *proofbound.WorkBudget, closeArea, round float64, ma, mb *topo.Mesh, stitched *meshbool.StitchedMesh) (int, error) {
	if closeArea != 0 || round != 0 {
		return -1, nil
	}
	for i, m := range []*topo.Mesh{ma, mb} {
		same, err := sameFacets(budget, m, stitched.Verts, stitched.Tris)
		if err != nil || same {
			return i, err
		}
	}
	return -1, nil
}

// sameFacets reports whether tris over verts are the facets of m, in any order,
// each with the same corners in the same turn.
func sameFacets(budget *proofbound.WorkBudget, m *topo.Mesh, verts []r3.Vec, tris [][3]int) (bool, error) {
	if len(tris) == 0 || len(tris) != len(m.Triangles) {
		return false, nil
	}
	if err := budget.SpendWork(uint64(2 * len(tris))); err != nil {
		return false, err
	}
	left := make(map[[3]r3.Vec]int, len(tris))
	for _, t := range m.Triangles {
		left[facetKey(m.Vertices, t)]++
	}
	for _, t := range tris {
		k := facetKey(verts, t)
		if left[k] == 0 {
			return false, nil
		}
		left[k]--
	}
	return true, nil
}

// facetKey is the corners of t over verts from the least one on, in t's turn.
func facetKey(verts []r3.Vec, t [3]int) [3]r3.Vec {
	k := [3]r3.Vec{verts[t[0]], verts[t[1]], verts[t[2]]}
	for range 2 {
		if vecLess(k[1], k[0]) || vecLess(k[2], k[0]) {
			k[0], k[1], k[2] = k[1], k[2], k[0]
		}
	}
	return k
}

func vecLess(a, b r3.Vec) bool {
	if a.X != b.X {
		return a.X < b.X
	}
	if a.Y != b.Y {
		return a.Y < b.Y
	}
	return a.Z < b.Z
}
