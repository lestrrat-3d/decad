package drawing

import (
	"sync"

	"github.com/lestrrat-3d/decad/internal/raster"
	"github.com/lestrrat-3d/r3"
)

// coverage tells whether a triangle of the mesh lies in front of a point of the
// picture, at the point itself and not at the nearest pixel's centre.
type coverage struct {
	tris [][3]int
	// grid is made on the first use, which may come from any worker; few
	// drawings ask for it.
	grid func() triangleGrid
}

// cellPixels is the side of a cell of a triangleGrid.
const cellPixels = 16

// triangleGrid holds, for each cell of the picture, the triangles whose boxes
// meet it, so that a point is compared with the triangles near it only.
type triangleGrid struct {
	// points holds each vertex's pixel position and depth.
	points        [][3]float64
	columns, rows int
	// The triangles of cell c are list[start[c]:start[c+1]].
	start, list []int32
}

func newCoverage(verts []r3.Vec, tris [][3]int, proj raster.Projection) *coverage {
	return &coverage{tris: tris, grid: sync.OnceValue(func() triangleGrid { return newTriangleGrid(verts, tris, proj) })}
}

func newTriangleGrid(verts []r3.Vec, tris [][3]int, proj raster.Projection) triangleGrid {
	g := triangleGrid{points: make([][3]float64, len(verts)),
		columns: proj.Width/cellPixels + 1, rows: proj.Height/cellPixels + 1}
	for i, v := range verts {
		g.points[i][0], g.points[i][1], g.points[i][2] = proj.Project(v)
	}
	// start[c+2] counts the triangles of cell c. The sums turn start[c+1] into
	// the start of c's list, and filling it moves that to its end.
	g.start = make([]int32, g.columns*g.rows+2)
	// boxes holds each triangle's first and last column and row, which both
	// passes read. A picture has fewer than 256 cells a side.
	boxes := make([][4]uint8, len(tris))
	for i, t := range tris {
		a, b, c := &g.points[t[0]], &g.points[t[1]], &g.points[t[2]]
		box := [4]uint8{
			uint8(g.cell(min(a[0], b[0], c[0]), g.columns)), uint8(g.cell(max(a[0], b[0], c[0]), g.columns)),
			uint8(g.cell(min(a[1], b[1], c[1]), g.rows)), uint8(g.cell(max(a[1], b[1], c[1]), g.rows)),
		}
		boxes[i] = box
		for y := int(box[2]); y <= int(box[3]); y++ {
			for x := int(box[0]); x <= int(box[1]); x++ {
				g.start[y*g.columns+x+2]++
			}
		}
	}
	for c := 2; c < len(g.start); c++ {
		g.start[c] += g.start[c-1]
	}
	g.list = make([]int32, g.start[len(g.start)-1])
	for i, box := range boxes {
		for y := int(box[2]); y <= int(box[3]); y++ {
			for x := int(box[0]); x <= int(box[1]); x++ {
				at := &g.start[y*g.columns+x+1]
				g.list[*at] = int32(i)
				*at++
			}
		}
	}
	return g
}

// cell is the column or row, of count, that holds pixel position v.
func (g *triangleGrid) cell(v float64, count int) int {
	return min(max(int(v)/cellPixels, 0), count-1)
}

// of returns c for an edge that featureEdges marks as an outline, nil otherwise.
func (c *coverage) of(outline int) *coverage {
	if outline == 0 {
		return nil
	}
	return c
}

// covers reports whether a triangle holds (x, y) at a depth below limit. A depth
// is linear across a triangle of the picture, for a perspective camera too.
func (c *coverage) covers(x, y, limit float64) bool {
	g := c.grid()
	cell := g.cell(y, g.rows)*g.columns + g.cell(x, g.columns)
	// onSide lets a point on the side two triangles share belong to both.
	const onSide = -1e-9
	for _, i := range g.list[g.start[cell]:g.start[cell+1]] {
		t := c.tris[i]
		a, b, d := &g.points[t[0]], &g.points[t[1]], &g.points[t[2]]
		area := (b[0]-a[0])*(d[1]-a[1]) - (b[1]-a[1])*(d[0]-a[0])
		if area == 0 {
			continue
		}
		u := ((x-a[0])*(d[1]-a[1]) - (y-a[1])*(d[0]-a[0])) / area
		v := ((b[0]-a[0])*(y-a[1]) - (b[1]-a[1])*(x-a[0])) / area
		if u >= onSide && v >= onSide && u+v <= 1-onSide && a[2]+u*(b[2]-a[2])+v*(d[2]-a[2]) < limit {
			return true
		}
	}
	return false
}
