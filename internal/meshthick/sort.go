package meshthick

import "slices"

// keyed is a triangle index with the key it is sorted by.
type keyed struct {
	key float64
	i   int
}

// sortByKey orders the triangle indices by key, and by index where two keys are equal. It works in room, which holds at
// least as many entries, and reads each key once.
func sortByKey(indices []int, room []keyed, key func(int) float64) {
	room = room[:len(indices)]
	for at, i := range indices {
		room[at] = keyed{key: key(i), i: i}
	}
	slices.SortFunc(room, func(a, b keyed) int {
		switch {
		case a.key < b.key:
			return -1
		case a.key > b.key:
			return 1
		}
		return a.i - b.i
	})
	for at, k := range room {
		indices[at] = k.i
	}
}
