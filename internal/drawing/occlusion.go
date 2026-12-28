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
	proj raster.Projection
	// points holds each vertex's pixel position and depth. Few drawings ask for
	// it, so it is made on the first use, which may come from any worker.
	points func() [][3]float64
}

func newCoverage(verts []r3.Vec, tris [][3]int, proj raster.Projection) *coverage {
	return &coverage{tris: tris, proj: proj, points: sync.OnceValue(func() [][3]float64 {
		points := make([][3]float64, len(verts))
		for i, v := range verts {
			points[i][0], points[i][1], points[i][2] = proj.Project(v)
		}
		return points
	})}
}

// of returns c for an edge that featureEdges marks as an outline, nil otherwise.
func (c *coverage) of(outline int) *coverage {
	if outline == 0 {
		return nil
	}
	return c
}

// along returns the triangles whose boxes meet the box of the edge from p to q.
func (c *coverage) along(p, q r3.Vec) []int {
	points := c.points()
	px, py, _ := c.proj.Project(p)
	qx, qy, _ := c.proj.Project(q)
	minX, maxX, minY, maxY := min(px, qx), max(px, qx), min(py, qy), max(py, qy)
	var near []int
	for i, t := range c.tris {
		a, b, d := &points[t[0]], &points[t[1]], &points[t[2]]
		if max(a[0], b[0], d[0]) < minX || min(a[0], b[0], d[0]) > maxX ||
			max(a[1], b[1], d[1]) < minY || min(a[1], b[1], d[1]) > maxY {
			continue
		}
		near = append(near, i)
	}
	return near
}

// covers reports whether one of the triangles near holds (x, y) at a depth below
// limit. A depth is linear across a triangle of the picture, for a perspective
// camera too.
func (c *coverage) covers(near []int, x, y, limit float64) bool {
	points := c.points()
	// onSide lets a point on the side two triangles share belong to both.
	const onSide = -1e-9
	for _, i := range near {
		t := c.tris[i]
		a, b, d := &points[t[0]], &points[t[1]], &points[t[2]]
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
