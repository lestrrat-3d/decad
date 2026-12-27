package orthoshell

import "github.com/lestrrat-3d/r3"

// SharpCorner reports whether the solid has an edge that turns inward with a face that stays on either side of it. An
// inward wall follows such an edge in a round of the wall's thickness, and the grid's walls leave it sharp. The mesh
// is closed and wound outward.
func SharpCorner(verts []r3.Vec, tris [][3]int, removed []bool) bool {
	type side struct{ tri, opposite int }
	edges := map[[2]int]side{}
	for i, t := range tris {
		for k := range 3 {
			a, b, c := t[k], t[(k+1)%3], t[(k+2)%3]
			key := [2]int{min(a, b), max(a, b)}
			other, seen := edges[key]
			if !seen {
				edges[key] = side{tri: i, opposite: c}
				continue
			}
			if removed[i] && removed[other.tri] {
				continue
			}
			n := verts[t[1]].Sub(verts[t[0]]).Cross(verts[t[2]].Sub(verts[t[0]]))
			if n.Dot(verts[tris[other.tri][0]].Sub(verts[a])) > 0 || n.Dot(verts[other.opposite].Sub(verts[a])) > 0 {
				return true
			}
		}
	}
	return false
}
