package screwshell

import (
	"cmp"
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/ctxpoll"
)

// maxCompared is the most comparisons of a side with a side or a corner Clearance makes.
const maxCompared = 1 << 24

// below is the factor that takes a float off a handful of rounded products and sums to one surely under the exact figure.
const below = 1 - 0x1p-48

// turned is twice the signed area of a, b, p, and a bound on its error: the two products carry at most four roundings
// each.
func turned(a, b, p [2]float64) (area, off float64) {
	l, r := (b[0]-a[0])*(p[1]-a[1]), (b[1]-a[1])*(p[0]-a[0])
	return l - r, 0x1p-49 * (math.Abs(l) + math.Abs(r))
}

// Height is a floor under the least height of the facet a, b, c. It is negative or zero where the facet may be turned
// clockwise or may have no area.
func Height(a, b, c [2]float64) float64 {
	area, off := turned(a, b, c)
	long := max(math.Hypot(b[0]-a[0], b[1]-a[1]), math.Hypot(c[0]-b[0], c[1]-b[1]), math.Hypot(a[0]-c[0], a[1]-c[1]))
	if !(area > off) || !(long > 0) {
		return 0
	}
	return (area - off) / long * below
}

// apart is a floor under the distance from p to the segment ab. That distance is exactly the hypotenuse of the distance
// to the line and of how far p's foot on the line lies past either end. Both are lowered by their own error, so no rounded
// foot is ever used.
func apart(p, a, b [2]float64) float64 {
	dx, dy, ux, uy := b[0]-a[0], b[1]-a[1], p[0]-a[0], p[1]-a[1]
	long := math.Hypot(dx, dy)
	if !(long > 0) {
		return 0
	}
	area, off := turned(a, b, p)
	x, y, xx, yy := ux*dx, uy*dy, dx*dx, dy*dy
	along, slip := x+y, 0x1p-49*(math.Abs(x)+math.Abs(y)+xx+yy)
	return math.Hypot(max(0, math.Abs(area)-off)/long, max(0, -along-slip, along-(xx+yy)-slip)/long) * below
}

// miss says that two sides without a common corner surely do not cross: their boxes are apart, or both ends of one lie
// surely on one side of the other's line.
func miss(a, b, c, d [2]float64) bool {
	for i := range 2 {
		if max(a[i], b[i]) < min(c[i], d[i]) || max(c[i], d[i]) < min(a[i], b[i]) {
			return true
		}
	}
	one := func(a, b, c, d [2]float64) bool {
		x, dx := turned(a, b, c)
		y, dy := turned(a, b, d)
		return x > dx && y > dy || x < -dx && y < -dy
	}
	return one(a, b, c, d) || one(c, d, a, b)
}

// Clearance is a floor under the distance from a corner of the plane loops to a side it is not an end of, or start where
// that is less. A side is a pair of indices into at, and runs with the material on its left. Clearance is zero unless it
// can tell that no two sides cross and that just one loop turns counterclockwise, and within maxCompared comparisons.
// It returns only a context error.
func Clearance(ctx context.Context, at [][2]float64, sides [][2]int, start float64) (float64, error) {
	best, size := start, 0.0
	next := make([]int, len(at))
	for i := range next {
		next[i] = -1
	}
	for _, s := range sides {
		a, b := at[s[0]], at[s[1]]
		best = min(best, math.Hypot(b[0]-a[0], b[1]-a[1])*below)
		size = max(size, math.Abs(a[0]), math.Abs(a[1]))
		if next[s[0]] >= 0 {
			return 0, nil
		}
		next[s[0]] = s[1]
	}
	outer := 0
	for i := range next {
		if next[i] < 0 {
			continue
		}
		o, area, off := at[i], 0.0, 0.0
		for j := i; next[j] >= 0; {
			k := next[j]
			next[j] = -1
			x, e := turned(o, at[j], at[k])
			area, off, j = area+x, off+e+0x1p-52*math.Abs(area+x), k
		}
		if math.Abs(area) <= 2*off {
			return 0, nil
		}
		if area > 0 {
			outer++
		}
	}
	if outer != 1 || !(best > 0) {
		return 0, nil
	}
	low := func(s [2]int) float64 { return min(at[s[0]][0], at[s[1]][0]) }
	order := slices.Clone(sides)
	slices.SortFunc(order, func(a, b [2]int) int { return cmp.Compare(low(a), low(b)) })
	corners := make([]int, len(sides))
	for i, s := range sides {
		corners[i] = s[0]
	}
	slices.SortFunc(corners, func(a, b int) int { return cmp.Or(cmp.Compare(at[a][0], at[b][0]), a-b) })
	pad := 0x1p-50 * (size + best) // what the floats of the filters below may lose
	var open [][2]int              // sides that may still lie within best of a corner to come
	from, compared, poll := 0, 0, ctxpoll.New(ctx, 1<<16)
	spend := func() (bool, error) {
		compared += len(open)
		return compared <= maxCompared, poll.Add(len(open))
	}
	for _, c := range corners {
		p := at[c]
		for ; from < len(order) && low(order[from]) <= p[0]+best+pad; from++ {
			if ok, err := spend(); !ok || err != nil {
				return 0, err
			}
			s := order[from] // against every side whose reach along the first axis has not ended before it starts
			for _, o := range open {
				if s[0] != o[0] && s[0] != o[1] && s[1] != o[0] && s[1] != o[1] && !miss(at[s[0]], at[s[1]], at[o[0]], at[o[1]]) {
					return 0, nil
				}
			}
			open = append(open, s)
		}
		if ok, err := spend(); !ok || err != nil {
			return 0, err
		}
		kept := open[:0]
		for _, s := range open {
			a, b := at[s[0]], at[s[1]]
			if max(a[0], b[0]) < p[0]-best-pad {
				continue
			}
			kept = append(kept, s)
			if s[0] == c || s[1] == c || min(a[1], b[1]) > p[1]+best+pad || max(a[1], b[1]) < p[1]-best-pad {
				continue
			}
			best = min(best, apart(p, a, b))
		}
		open = kept
	}
	return best, nil
}

// PlateMargin is half a floor under the distance between any two pieces of the plate that share no corner. d is the same
// floor, not halved, for its section with the end face's facets, and l its length. Two walls are min(d, l) over the root
// of 5 apart, and a wall and an end face min(d, l) over the root of 2 (agent-docs/thread-surface-design.md §5, steps 12 and 13).
func PlateMargin(d, l float64) float64 { return min(d, l) / 4.5 * below }
