package retainedblend

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/r3"
)

// facetBox is a facet's float bounding box. Its corners are exact
// coordinates, so two boxes that miss prove the facets miss.
type facetBox struct{ lo, hi r3.Vec }

func boxOf(verts []r3.Vec, t [3]int) facetBox {
	a, b, c := verts[t[0]], verts[t[1]], verts[t[2]]
	return facetBox{
		lo: r3.NewVec(min(a.X, b.X, c.X), min(a.Y, b.Y, c.Y), min(a.Z, b.Z, c.Z)),
		hi: r3.NewVec(max(a.X, b.X, c.X), max(a.Y, b.Y, c.Y), max(a.Z, b.Z, c.Z)),
	}
}

func (b facetBox) meets(o facetBox) bool {
	return b.lo.X <= o.hi.X && o.lo.X <= b.hi.X && b.lo.Y <= o.hi.Y && o.lo.Y <= b.hi.Y &&
		b.lo.Z <= o.hi.Z && o.lo.Z <= b.hi.Z
}

func (b facetBox) join(o facetBox) facetBox {
	return facetBox{
		lo: r3.NewVec(min(b.lo.X, o.lo.X), min(b.lo.Y, o.lo.Y), min(b.lo.Z, o.lo.Z)),
		hi: r3.NewVec(max(b.hi.X, o.hi.X), max(b.hi.Y, o.hi.Y), max(b.hi.Z, o.hi.Z)),
	}
}

// grown is b widened by at least d on every side: each corner coordinate is
// rounded outward.
func (b facetBox) grown(d float64) facetBox {
	down := func(x float64) float64 { return math.Nextafter(x-d, math.Inf(-1)) }
	up := func(x float64) float64 { return math.Nextafter(x+d, math.Inf(1)) }
	return facetBox{
		lo: r3.NewVec(down(b.lo.X), down(b.lo.Y), down(b.lo.Z)),
		hi: r3.NewVec(up(b.hi.X), up(b.hi.Y), up(b.hi.Z)),
	}
}

func segmentBox(a, b r3.Vec) facetBox {
	return facetBox{
		lo: r3.NewVec(min(a.X, b.X), min(a.Y, b.Y), min(a.Z, b.Z)),
		hi: r3.NewVec(max(a.X, b.X), max(a.Y, b.Y), max(a.Z, b.Z)),
	}
}

// boxGrid buckets boxes in a uniform grid over their joint box, so a query box
// is tested only against the boxes in the cells it covers. cell is monotone in each
// coordinate, so two boxes that meet cover a common cell: the grid never
// drops a pair the exact test would have to see.
type boxGrid struct {
	all      facetBox
	lo, size r3.Vec
	n        [3]int
	cells    [][]int
	stamp    []int
	round    int
}

func newBoxGrid(boxes []facetBox) *boxGrid {
	all := boxes[0]
	for _, b := range boxes[1:] {
		all = all.join(b)
	}
	k := max(1, min(64, int(math.Cbrt(float64(len(boxes))))))
	g := &boxGrid{all: all, lo: all.lo, n: [3]int{k, k, k}, stamp: make([]int, len(boxes))}
	span := all.hi.Sub(all.lo)
	g.size = r3.NewVec(span.X/float64(k), span.Y/float64(k), span.Z/float64(k))
	g.cells = make([][]int, k*k*k)
	for i, b := range boxes {
		g.visit(b, func(c int) { g.cells[c] = append(g.cells[c], i) })
	}
	return g
}

// cell is the grid index of coordinate x along an axis, clamped to the grid.
func cell(x, lo, size float64, n int) int {
	if !(size > 0) {
		return 0
	}
	// Clamp before converting: a float outside int's range converts to an
	// implementation-defined value, which would break the monotone order.
	q := math.Floor((x - lo) / size)
	if q >= float64(n-1) {
		return n - 1
	}
	if !(q > 0) {
		return 0
	}
	return int(q)
}

func (g *boxGrid) visit(b facetBox, f func(int)) {
	x0, x1 := cell(b.lo.X, g.lo.X, g.size.X, g.n[0]), cell(b.hi.X, g.lo.X, g.size.X, g.n[0])
	y0, y1 := cell(b.lo.Y, g.lo.Y, g.size.Y, g.n[1]), cell(b.hi.Y, g.lo.Y, g.size.Y, g.n[1])
	z0, z1 := cell(b.lo.Z, g.lo.Z, g.size.Z, g.n[2]), cell(b.hi.Z, g.lo.Z, g.size.Z, g.n[2])
	for x := x0; x <= x1; x++ {
		for y := y0; y <= y1; y++ {
			for z := z0; z <= z1; z++ {
				f((x*g.n[1]+y)*g.n[2] + z)
			}
		}
	}
}

// near is gather in ascending order.
func (g *boxGrid) near(b facetBox, out []int) []int {
	from := len(out)
	out = g.gather(b, out)
	slices.Sort(out[from:])
	return out
}

// gather appends to out, once each, the boxes in the cells b covers. A box that
// misses the joint box gets none.
func (g *boxGrid) gather(b facetBox, out []int) []int {
	if !b.meets(g.all) {
		return out
	}
	g.round++
	g.visit(b, func(c int) {
		for _, i := range g.cells[c] {
			if g.stamp[i] != g.round {
				g.stamp[i] = g.round
				out = append(out, i)
			}
		}
	})
	return out
}

// sharedVerts are the vertices two facets share.
func sharedVerts(a, b [3]int) []int {
	var out []int
	for _, u := range a {
		if slices.Contains(b[:], u) {
			out = append(out, u)
		}
	}
	return out
}
