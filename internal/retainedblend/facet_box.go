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
