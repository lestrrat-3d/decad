package edgetable

import "math"

// This file reads and writes a table for many facets in one call. The loops
// keep the table's fields in locals, because a mesh visits hundreds of
// thousands of edges and Set and Get read every field again for each one.

// View is a read-only copy of a table's header, for a loop that reads many
// edges. It answers as the table's Get does until the table is next written.
type View struct {
	keys []uint64
	vals []int32
	hash hasher
	side map[[2]int]int
}

// View returns a view of t as it is now.
func (t *Table) View() View {
	if t == nil {
		return View{}
	}
	return View{keys: t.keys, vals: t.vals, hash: t.hasher(), side: t.side}
}

// Get returns the value stored for edge (a, b).
func (v View) Get(a, b int) (int, bool) {
	if v.side != nil {
		if x, ok := v.side[[2]int{a, b}]; ok {
			return x, true
		}
	}
	key, ok := pack(a, b)
	if !ok || len(v.keys) == 0 {
		return 0, false
	}
	mask := uint64(len(v.keys) - 1)
	for i := v.hash.slot(key); ; i = (i + 1) & mask {
		switch v.keys[i&mask] {
		case key:
			return int(v.vals[i]), true
		case edgeEmpty:
			return 0, false
		}
	}
}

// SetFacets stores first+i for the three directed edges of each facet tris[i],
// in facet order, as three calls of Set per facet do.
func (t *Table) SetFacets(tris [][3]int, first int) {
	if t.side != nil || first < math.MinInt32 || first > math.MaxInt32-len(tris) || 2*(t.flat+3*len(tris)) > len(t.keys) {
		for i, tri := range tris {
			for k, a := range tri {
				t.Set(a, tri[(k+1)%3], first+i)
			}
		}
		return
	}
	keys, vals, hash, flat := t.keys, t.vals, t.hasher(), t.flat
	mask := uint64(len(keys) - 1)
	for i, tri := range tris {
		for k, a := range tri {
			b := tri[(k+1)%3]
			key, ok := pack(a, b)
			if !ok {
				t.Set(a, b, first+i) // the side map takes it; the flat arrays do not change
				continue
			}
			s := hash.slot(key)
			for keys[s] != key && keys[s] != edgeEmpty {
				s = (s + 1) & mask
			}
			if keys[s] == edgeEmpty {
				keys[s] = key
				flat++
			}
			vals[s] = int32(first + i)
		}
	}
	t.flat = flat
}

// Paired reports whether every directed edge of tris appears once and has its
// reverse. t must be empty. Each undirected edge records its two directions as
// bits; a repeated bit fails at once, so a third use cannot cancel a duplicate
// in the opposite direction.
func (t *Table) Paired(tris [][3]int) bool {
	keys, vals, hash, flat := t.keys, t.vals, t.hasher(), t.flat
	mask := uint64(len(keys) - 1)
	// open counts the edges whose direction bits are not yet both set. Bits
	// only grow, so all edges are paired exactly when it ends at 0.
	open := 0
	for _, tri := range tris {
		for k, a := range tri {
			b := tri[(k+1)%3]
			direction := 1
			if a > b {
				a, b = b, a
				direction = 2
			} else if a == b {
				// A self-edge is its own reverse.
				direction = 3
			}
			seen := 0
			if key, ok := pack(a, b); ok {
				s := hash.slot(key)
				for keys[s] != key && keys[s] != edgeEmpty {
					s = (s + 1) & mask
				}
				if keys[s] == key {
					seen = int(vals[s])
				} else if 2*(flat+1) > len(keys) {
					t.flat = flat
					t.grow()
					keys, vals, hash, flat = t.keys, t.vals, t.hasher(), t.flat
					mask = uint64(len(keys) - 1)
					for s = hash.slot(key); keys[s] != edgeEmpty; {
						s = (s + 1) & mask
					}
				}
				if seen&direction != 0 {
					t.flat = flat
					return false
				}
				if seen == 0 {
					keys[s] = key
					flat++
				}
				vals[s] = int32(seen | direction)
			} else {
				seen, _ = t.Get(a, b)
				if seen&direction != 0 {
					t.flat = flat
					return false
				}
				t.Set(a, b, seen|direction)
			}
			if seen == 0 && direction != 3 {
				open++
			} else if seen != 0 {
				open--
			}
		}
	}
	t.flat = flat
	return open == 0
}
