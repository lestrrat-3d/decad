package drawing

import (
	"cmp"
	"slices"

	"github.com/lestrrat-3d/decad/internal/raster"
	"github.com/lestrrat-3d/r3"
)

// featureEdges returns the mesh's feature edges under proj, ordered by their
// lower and then their higher vertex, and marks in outline those that are only a
// silhouette: two triangles turning by no more than CreaseCosine, one toward
// the camera and one away. Every index of tris must lie in
// [0, len(verts)). normals holds each triangle's unit normal, or the zero
// vector for a triangle of no area, which has no edges here.
//
// A side is the number 3i+k of triangle i's edge from its corner k to the
// next. A counting sort groups the sides by their lower vertex and a sort by
// the higher one puts the sides of one edge next to each other, in triangle
// order. No hash is involved; a vertex with n sides costs at most n log n.
func featureEdges(verts []r3.Vec, tris [][3]int, normals []r3.Vec, proj raster.Projection) (edges []edgeKey, outline []int) {
	var centres []r3.Vec
	if proj.Perspective() {
		centres = make([]r3.Vec, len(tris))
		for i, t := range tris {
			centres[i] = verts[t[0]].Add(verts[t[1]]).Add(verts[t[2]]).Scale(1.0 / 3)
		}
	}
	// bound[v+2] counts the sides of lower vertex v. The sums turn bound[v+1]
	// into the start of v's group, and placing its sides moves it to the end,
	// so that the group is then sides[bound[v]:bound[v+1]].
	bound := make([]int, len(verts)+2)
	for i, t := range tris {
		if normals[i] == (r3.Vec{}) {
			continue
		}
		bound[min(t[0], t[1])+2]++
		bound[min(t[1], t[2])+2]++
		bound[min(t[2], t[0])+2]++
	}
	for v := range verts {
		bound[v+2] += bound[v+1]
	}
	sides := make([]int, bound[len(verts)+1])
	for i, t := range tris {
		if normals[i] == (r3.Vec{}) {
			continue
		}
		for k := range t {
			v := min(t[k], t[(k+1)%3])
			sides[bound[v+1]] = 3*i + k
			bound[v+1]++
		}
	}
	higher := func(side int) int {
		t, k := tris[side/3], side%3
		return max(t[k], t[(k+1)%3])
	}
	// The first side of each feature edge moves to the front of sides, doubled
	// and with a low bit of 1 for an outline. It never passes the sides still to
	// be read.
	features := 0
	for v := range verts {
		group := sides[bound[v]:bound[v+1]]
		slices.SortFunc(group, func(a, b int) int {
			return cmp.Or(cmp.Compare(higher(a), higher(b)), cmp.Compare(a, b))
		})
		for len(group) > 0 {
			n, to := 1, higher(group[0])
			for n < len(group) && higher(group[n]) == to {
				n++
			}
			if first := group[0]; isFeature(group[:n], normals, centres, proj) {
				mark := 2 * first
				if n == 2 && normals[first/3].Dot(normals[group[1]/3]) >= CreaseCosine {
					mark++
				}
				sides[features] = mark
				features++
			}
			group = group[n:]
		}
	}
	edges = make([]edgeKey, features)
	outline = sides[:features]
	for i, mark := range outline {
		side := mark / 2
		t, k := tris[side/3], side%3
		a, b := t[k], t[(k+1)%3]
		edges[i] = edgeKey{min(a, b), max(a, b)}
		outline[i] = mark % 2
	}
	return edges, outline
}

// isFeature reports whether the edge that owners share, one side for each
// triangle that uses it, is a feature. centres is nil for an orthographic
// camera, whose line of sight does not depend on the place.
func isFeature(owners []int, normals, centres []r3.Vec, proj raster.Projection) bool {
	if len(owners) != 2 {
		return true
	}
	first, second := owners[0]/3, owners[1]/3
	a, b := normals[first], normals[second]
	if a.Dot(b) < CreaseCosine {
		return true
	}
	if centres == nil {
		return proj.Facing(a)*proj.Facing(b) < 0
	}
	return proj.FacingAt(a, centres[first])*proj.FacingAt(b, centres[second]) < 0
}
