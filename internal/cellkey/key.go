// Package cellkey names the cubic cell, aligned to the origin, that holds a
// point, for coordinates of any size over any cell size.
package cellkey

import (
	"math"

	"github.com/lestrrat-3d/r3"
)

// limit is 2^63. It applies to the quotient of coordinate over cell as float64
// rounds it: the floor of a smaller magnitude fits an int64, and one at the
// limit or past it is keyed wide.
const limit = 1 << 63

// Key is the cell of a point whose quotients need not all fit an int64.
type Key struct {
	// index is the floor of the quotient on each axis where it fits.
	index [3]int64
	// far is the bits of the coordinate on each axis where it does not, and zero
	// elsewhere: a coordinate that far out is never zero.
	far [3]uint64
}

// Fits reports whether, for every vertex and axis, the floor of the coordinate
// over cell fits an int64. cell is finite and positive.
func Fits(vertices []r3.Vec, cell float64) bool {
	for _, v := range vertices {
		if !fits(v.X/cell) || !fits(v.Y/cell) || !fits(v.Z/cell) {
			return false
		}
	}
	return true
}

func fits(q float64) bool {
	return math.Abs(q) < limit
}

// Of returns the cell of v. An axis whose quotient does not fit is keyed on the
// coordinate itself: two different coordinates that far out are at least 512
// cells apart, so such an axis has no neighbouring cells. cell is finite and
// positive.
func Of(v r3.Vec, cell float64) Key {
	var k Key
	for i, c := range [3]float64{v.X, v.Y, v.Z} {
		if q := c / cell; fits(q) {
			k.index[i] = int64(math.Floor(q))
		} else {
			k.far[i] = math.Float64bits(c)
		}
	}
	return k
}

// Neighbor returns the cell d cells from k along each axis, and false where k
// has no such cell. It is for offsets of -1, 0 and 1: a larger one can overflow
// an index.
func (k Key) Neighbor(d [3]int64) (Key, bool) {
	for i := range d {
		if d[i] == 0 {
			continue
		}
		if k.far[i] != 0 {
			return Key{}, false
		}
		k.index[i] += d[i]
	}
	return k, true
}
