package orthoshell

import "github.com/lestrrat-3d/r3"

// Box reads a closed mesh whose every triangle lies on a face of the mesh's
// bounding box, which is that box, and the box faces removed: removed[axis][0]
// is the face at lo and [1] at hi. ok is false for any other mesh and where a
// face is removed only in part.
func Box(verts []r3.Vec, tris [][3]int, open []bool) (lo, hi [3]float64, removed [3][2]bool, ok bool) {
	if len(verts) == 0 || len(open) != len(tris) {
		return lo, hi, removed, false
	}
	coords := func(v r3.Vec) [3]float64 { return [3]float64{v.X, v.Y, v.Z} }
	lo, hi = coords(verts[0]), coords(verts[0])
	for _, v := range verts {
		for a, c := range coords(v) {
			lo[a], hi[a] = min(lo[a], c), max(hi[a], c)
		}
	}
	var seen, kept [3][2]bool
	for i, tri := range tris {
		p, q, r := coords(verts[tri[0]]), coords(verts[tri[1]]), coords(verts[tri[2]])
		on := false
		for a := range 3 {
			for end, level := range [2]float64{lo[a], hi[a]} {
				if on || p[a] != level || q[a] != level || r[a] != level {
					continue
				}
				on = true
				seen[a][end] = seen[a][end] || open[i]
				kept[a][end] = kept[a][end] || !open[i]
			}
		}
		if !on {
			return lo, hi, removed, false
		}
	}
	for a := range 3 {
		for end := range 2 {
			if seen[a][end] && kept[a][end] {
				return lo, hi, removed, false
			}
		}
	}
	return lo, hi, seen, true
}
