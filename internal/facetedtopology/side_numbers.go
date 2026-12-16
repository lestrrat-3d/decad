package facetedtopology

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/edgetable"
)

// Outside replay, when no directed edge occurs twice, the builder looks a
// boundary edge up by the number of the side it is walking and builds no edge
// table. Facet i's side k, from tris[i][k] to tris[i][(k+1)%3], is side 3i+k.
// The edges' numbers are their places in the list of boundary edges, stored
// plus one so that 0 means the side has none.
//
// With every directed edge on one side, a boundary side (u, v) with u < v and
// its opposite (v, u) in the twin facet are the only sides of their edge, so
// one number for each edge and one edge for each number. A side gets no number
// only where the twin facet holds no side (v, u), which happens only for
// corners outside [0, 2^32), where two directed pairs can share a key. No
// side has the edge (u, v) then either, and the number 0 reads as a missing
// key does: a zero hinge and a zero edge state.

// newEdgeTable makes the tables of the keyed way. Tests replace it to count
// the tables a build makes.
var newEdgeTable = edgetable.New

// numberedSides reports that the sides of a mesh of triangles facets with
// distinct directed edges can be looked up by number.
func numberedSides(replay bool, distinct, triangles int) bool {
	return !replay && triangles <= math.MaxInt32/3 && distinct == 3*triangles
}

// sideFrom returns the side of t that runs from u to v, or -1.
func sideFrom(t [3]int, u, v int) int {
	for k := range 3 {
		if t[k] == u && t[(k+1)%3] == v {
			return k
		}
	}
	return -1
}

// numberAt is numbers[i] on the numbered way and 0 on the keyed way, where
// numbers is nil.
func numberAt(numbers []int32, i int) int32 {
	if numbers == nil {
		return 0
	}
	return numbers[i]
}
