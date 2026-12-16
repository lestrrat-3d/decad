// Package meshreduce thins an indexed triangle mesh by vertex clustering
// (agent-docs/mesh-import-design.md §9). It works on plain millimetre data and
// touches no body or document.
package meshreduce

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/cellkey"
	"github.com/lestrrat-3d/r3"
)

// Result is a reduced mesh.
type Result struct {
	Vertices  []r3.Vec
	Triangles [][3]int
	// MergedVertices counts the input vertices that shared a cell with an
	// earlier one: len(input) − len(Vertices) once unused vertices are counted.
	MergedVertices int
	// DroppedTriangles counts the triangles that collapsed or repeated another.
	DroppedTriangles int
	// MaxMove is the greatest distance from an input vertex to the vertex that
	// replaced it, in millimetres.
	MaxMove float64
	// Covered says every triangle that collapsed to a segment or a point lies, as
	// that segment or point, on a triangle the result kept, so no part of the input
	// surface is left without a counterpart.
	Covered bool
}

type cell [3]int64

// pollEvery is how many vertices or triangles pass between two context checks.
const pollEvery = 65536

// Reduce snaps the vertices of each cubic cell of side cellSize, cells aligned
// to the origin, to one vertex at their mean, and rebuilds the triangles over
// those. A triangle whose corners fall in fewer than three cells, or that
// repeats an earlier triangle's cells, is dropped. Vertices that no remaining
// triangle uses are dropped too, and the order of the rest is the order of
// their cells' first vertices, so the result is deterministic. cellSize is
// positive and finite.
func Reduce(ctx context.Context, vertices []r3.Vec, triangles [][3]int, cellSize float64) (Result, error) {
	c, err := cluster(ctx, vertices, cellSize)
	if err != nil {
		return Result{}, err
	}
	return c.rebuild(ctx, triangles, math.MaxInt)
}

// clusters is the vertex half of a reduction: the cell of each input vertex, the
// vertex each cell becomes and the greatest distance a vertex moves to it.
type clusters struct {
	cellOf  []int
	means   []r3.Vec
	maxMove float64
}

func cluster(ctx context.Context, vertices []r3.Vec, cellSize float64) (clusters, error) {
	cellOf := make([]int, len(vertices))
	ids := map[cell]int{}
	// Where some coordinate over the cell does not fit an int64, every vertex
	// takes the wider key instead.
	var wide map[cellkey.Key]int
	if !cellkey.Fits(vertices, cellSize) {
		wide = map[cellkey.Key]int{}
	}
	var sums []r3.Vec
	var counts []int
	for i, v := range vertices {
		if i%pollEvery == 0 {
			if err := ctx.Err(); err != nil {
				return clusters{}, err
			}
		}
		var id int
		var ok bool
		if wide == nil {
			c := cell{int64(math.Floor(v.X / cellSize)), int64(math.Floor(v.Y / cellSize)), int64(math.Floor(v.Z / cellSize))}
			if id, ok = ids[c]; !ok {
				ids[c] = len(sums)
			}
		} else {
			k := cellkey.Of(v, cellSize)
			if id, ok = wide[k]; !ok {
				wide[k] = len(sums)
			}
		}
		if !ok {
			id = len(sums)
			sums = append(sums, r3.Vec{})
			counts = append(counts, 0)
		}
		sums[id] = sums[id].Add(v)
		counts[id]++
		cellOf[i] = id
	}
	means := make([]r3.Vec, len(sums))
	for i := range sums {
		means[i] = sums[i].Scale(1 / float64(counts[i]))
	}
	maxMove := 0.0
	for i, v := range vertices {
		maxMove = math.Max(maxMove, v.Sub(means[cellOf[i]]).Len())
	}
	return clusters{cellOf: cellOf, means: means, maxMove: maxMove}, nil
}

// rebuild is the triangle half of a reduction. One that keeps most triangles or
// more is left unfinished, with Covered false and no vertices: the caller has a
// reduction at least as small.
func (c clusters) rebuild(ctx context.Context, triangles [][3]int, most int) (Result, error) {
	cellOf, means := c.cellOf, c.means
	seen := map[[3]int]bool{}
	var kept [][3]int
	var collapsed [][3]int
	dropped := 0
	for i, t := range triangles {
		if i%pollEvery == 0 {
			if err := ctx.Err(); err != nil {
				return Result{}, err
			}
		}
		a, b, c := cellOf[t[0]], cellOf[t[1]], cellOf[t[2]]
		if a == b || b == c || a == c {
			dropped++
			collapsed = append(collapsed, [3]int{a, b, c})
			continue
		}
		key := sorted(a, b, c)
		if seen[key] {
			dropped++
			continue
		}
		seen[key] = true
		kept = append(kept, [3]int{a, b, c})
	}

	if len(kept) >= most {
		return Result{Triangles: kept, MaxMove: c.maxMove}, nil
	}
	covered := covers(kept, collapsed, len(means))
	// Renumber the cells in the order the kept triangles first use them.
	index := make([]int, len(means))
	for i := range index {
		index[i] = -1
	}
	var out []r3.Vec
	for i, t := range kept {
		for k, c := range t {
			if index[c] < 0 {
				index[c] = len(out)
				out = append(out, means[c])
			}
			kept[i][k] = index[c]
		}
	}
	return Result{Vertices: out, Triangles: kept, MergedVertices: len(cellOf) - len(means),
		DroppedTriangles: dropped, MaxMove: c.maxMove, Covered: covered}, nil
}

// covers reports whether every collapsed triangle, as the segment or point it
// became, lies on an edge or a corner of a kept one. Both list cells.
func covers(kept, collapsed [][3]int, cells int) bool {
	if len(collapsed) == 0 {
		return true
	}
	// Only the edges the collapsed segments need are looked for: false until a
	// kept triangle has the edge.
	edges := map[[2]int]bool{}
	for _, t := range collapsed {
		if t[0] != t[1] || t[1] != t[2] {
			edges[segment(t)] = false
		}
	}
	corners := make([]bool, cells)
	for _, t := range kept {
		for k := range 3 {
			x, y := t[k], t[(k+1)%3]
			if x > y {
				x, y = y, x
			}
			if _, ok := edges[[2]int{x, y}]; ok {
				edges[[2]int{x, y}] = true
			}
			corners[x], corners[y] = true, true
		}
	}
	for _, t := range collapsed {
		if t[0] == t[1] && t[1] == t[2] {
			if !corners[t[0]] {
				return false
			}
		} else if !edges[segment(t)] {
			return false
		}
	}
	return true
}

// segment is the edge a triangle with two distinct cells collapsed to, smaller
// cell first.
func segment(t [3]int) [2]int {
	x, y := t[0], t[1]
	if x == y {
		y = t[2]
	}
	if x > y {
		x, y = y, x
	}
	return [2]int{x, y}
}

// SurfaceBound returns an upper bound, in millimetres, on how far a reduction that moved its
// vertices by at most maxMove is from the mesh it reduced, in both directions, and whether it
// holds. The reduced surface is the image of the input under the map that is affine on each
// input triangle and takes each corner to its replacement, so every input point is within
// maxMove of its image, which is on the result where its triangle survived and on a kept edge or
// corner where it collapsed (Result.Covered); and every point of the result is the image of an
// input point. The bound is maxMove raised above the rounding of the distances it was measured
// with: a relative 1e-12 and eight ulps of the largest coordinate.
func SurfaceBound(r Result, vertices []r3.Vec) (float64, bool) {
	if !r.Covered || len(r.Triangles) == 0 {
		return 0, false
	}
	return raised(r.MaxMove, largestUlp(vertices)), true
}

// largestUlp is the spacing of floats at the largest coordinate.
func largestUlp(vertices []r3.Vec) float64 {
	largest := 0.0
	for _, v := range vertices {
		largest = math.Max(largest, math.Max(math.Abs(v.X), math.Max(math.Abs(v.Y), math.Abs(v.Z))))
	}
	return math.Nextafter(largest, math.Inf(1)) - largest
}

// raised is maxMove above the rounding of the distances it was measured with.
func raised(maxMove, ulp float64) float64 {
	return maxMove*(1+1e-12) + 8*ulp
}

// ReduceWithin reduces the mesh by the coarsest cell it can prove stays within distance of the
// input surface (SurfaceBound): it tries the cell 0.9·distance/√3, whose diagonal is 0.9·distance, then
// coarser cells in steps of 1.25, and keeps the proven reduction with the fewest triangles. The measured
// greatest move, not the cell, decides whether a round is used. ok is false when no cell can be proven, and the bound of the kept reduction is
// returned with it. The caller must not change vertices or triangles during the call, from ctx included.
func ReduceWithin(ctx context.Context, vertices []r3.Vec, triangles [][3]int, distance float64) (Result, float64, bool, error) {
	var best Result
	bestBound := 0.0
	found := false
	most := math.MaxInt
	ulp := largestUlp(vertices)
	size := 0.9 * distance / math.Sqrt(3)
	for range 25 {
		c, err := cluster(ctx, vertices, size)
		if err != nil {
			return Result{}, 0, false, err
		}
		size *= 1.25
		// The bound is known before the triangles are read. A round that fails
		// it asks the context as often as reading them would.
		bound := raised(c.maxMove, ulp)
		if !(bound <= distance) {
			for i := 0; i < len(triangles); i += pollEvery {
				if err := ctx.Err(); err != nil {
					return Result{}, 0, false, err
				}
			}
			continue
		}
		r, err := c.rebuild(ctx, triangles, most)
		if err != nil {
			return Result{}, 0, false, err
		}
		if r.Covered && len(r.Triangles) > 0 && len(r.Triangles) < most {
			best, bestBound, found, most = r, bound, true, len(r.Triangles)
		}
	}
	return best, bestBound, found, nil
}

func sorted(a, b, c int) [3]int {
	if a > b {
		a, b = b, a
	}
	if b > c {
		b, c = c, b
	}
	if a > b {
		a, b = b, a
	}
	return [3]int{a, b, c}
}
