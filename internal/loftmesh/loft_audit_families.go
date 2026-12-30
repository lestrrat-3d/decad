package loftmesh

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// LoftCrossingAuditByFamilies is LoftCrossingAudit for a mesh with flat or
// gently curved faces, where most candidate pairs are neighbors. It splits the
// mesh into normalFamilies, omits the pairs inside each family that
// ProjectedPatchProof proves a graph, and audits every other pair. A family
// that does not prove stays in the audit. Any error, a contact or a work limit,
// returns what LoftCrossingAudit returns for the same mesh, so this audit
// admits every mesh LoftCrossingAudit admits and its refusals are that audit's.
// It also admits a clean mesh that LoftCrossingAudit refuses at its pair
// ceiling, when the omitted pairs bring the count under it.
// ctx must not be nil.
func LoftCrossingAuditByFamilies(ctx context.Context, verts []r3.Vec, tris [][3]int) error {
	if families := normalFamilies(verts, tris); len(families) != 0 {
		err := LoftCrossingAuditBoundedProjectedPatchesStreaming(proofbound.NewWorkBudget(ctx), verts, tris,
			families, MaxLoftAuditTriangles, proofbound.MaxFacetPairTestsPerCall)
		if err == nil || ctx.Err() != nil {
			return err
		}
	}
	return LoftCrossingAudit(proofbound.NewWorkBudget(ctx), verts, tris)
}

// normalFamilies groups triangles that share an edge and whose float normals
// have the same largest axis and sign, so that each group is likely a graph
// over the other two axes. It only proposes: ProjectedPatchProof decides. A
// lone triangle is no family. It returns nil for a mesh that names a vertex it
// does not hold.
func normalFamilies(verts []r3.Vec, tris [][3]int) []ProjectedPatch {
	if len(tris) > MaxLoftAuditTriangles {
		return nil
	}
	heading := make([]int, len(tris))
	edges := make(map[patchEdge][2]int, 3*len(tris)/2)
	root := make([]int, len(tris))
	find := func(i int) int {
		for root[i] != i {
			root[i] = root[root[i]]
			i = root[i]
		}
		return i
	}
	for i, tri := range tris {
		root[i] = i
		for _, v := range tri {
			if v < 0 || v >= len(verts) {
				return nil
			}
		}
		n := verts[tri[1]].Sub(verts[tri[0]]).Cross(verts[tri[2]].Sub(verts[tri[0]]))
		x, y, z := math.Abs(n.X), math.Abs(n.Y), math.Abs(n.Z)
		switch {
		case x >= y && x >= z:
			heading[i] = headingOf(0, n.X)
		case y >= z:
			heading[i] = headingOf(1, n.Y)
		default:
			heading[i] = headingOf(2, n.Z)
		}
		for k, a := range tri {
			key := patchEdgeKey(a, tri[(k+1)%3])
			held, ok := edges[key]
			if !ok {
				edges[key] = [2]int{i, -1}
				continue
			}
			if held[1] >= 0 {
				continue
			}
			held[1] = i
			edges[key] = held
			if j := held[0]; heading[j] == heading[i] {
				root[find(i)] = find(j)
			}
		}
	}
	size := make([]int, len(tris))
	for i := range tris {
		size[find(i)]++
	}
	index := make([]int, len(tris))
	var families []ProjectedPatch
	for i := range tris {
		r := find(i)
		if size[r] < 2 {
			continue
		}
		if index[r] == 0 {
			axis := heading[r] / 2
			families = append(families, ProjectedPatch{
				Triangles: make([]int, 0, size[r]), Axes: [2]int{(axis + 1) % 3, (axis + 2) % 3}, ManyLoops: true,
			})
			index[r] = len(families)
		}
		families[index[r]-1].Triangles = append(families[index[r]-1].Triangles, i)
	}
	return families
}

// headingOf numbers the six axis directions: twice the axis, plus one where
// the component along it is negative.
func headingOf(axis int, component float64) int {
	if component < 0 {
		return 2*axis + 1
	}
	return 2 * axis
}
