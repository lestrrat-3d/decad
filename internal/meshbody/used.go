package meshbody

import (
	"slices"

	"github.com/lestrrat-3d/r3"
)

// UsedVertices is the mesh without the vertices no triangle names: the kept vertices in their order, and the triangles
// renumbered to match. A listed vertex that no triangle uses is no point of the surface, so no reading of the solid
// built from the mesh may see it. A mesh that uses every vertex comes back as given. Every index must be in range;
// tris is renumbered in place.
func UsedVertices(verts []r3.Vec, tris [][3]int) ([]r3.Vec, [][3]int) {
	used := make([]bool, len(verts))
	for _, t := range tris {
		for _, v := range t {
			used[v] = true
		}
	}
	if !slices.Contains(used, false) {
		return verts, tris
	}
	at := make([]int, len(verts))
	out := make([]r3.Vec, 0, len(verts))
	for i, v := range verts {
		if used[i] {
			at[i] = len(out)
			out = append(out, v)
		}
	}
	for t := range tris {
		for k, v := range tris[t] {
			tris[t][k] = at[v]
		}
	}
	return out, tris
}
