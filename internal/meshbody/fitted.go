package meshbody

import "github.com/lestrrat-3d/r3"

// Fitted returns the slices of a mesh as a body may hold them: a slice whose
// capacity is its length stays as it is, and one with spare capacity is copied.
// The copy drops the room the slice had grown, up to the allocator's rounding.
// The caller MUST have made both for that body alone, since a slice that stays
// is not copied.
func Fitted(vertices []r3.Vec, triangles [][3]int) ([]r3.Vec, [][3]int) {
	return fitted(vertices), fitted(triangles)
}

func fitted[E any](s []E) []E {
	if len(s) == cap(s) {
		return s
	}
	return append([]E(nil), s...)
}
