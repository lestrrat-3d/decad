package drawing

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/raster"
	"github.com/lestrrat-3d/r3"
)

// nearestReach is how many rows or columns from a sample's pixel nearest can
// read: one to the pixel of the smallest depth and one more around it.
const nearestReach = 2

// edgeSamples are the points at which one edge is compared with the depth
// buffer: the middles of count equal parts, about one pixel long each.
type edgeSamples struct {
	from, along r3.Vec
	count       int
}

func samplesOf(p, q r3.Vec, proj raster.Projection) edgeSamples {
	px, py, _ := proj.Project(p)
	qx, qy, _ := proj.Project(q)
	return edgeSamples{from: p, along: q.Sub(p), count: sampleCount(px, py, qx, qy)}
}

// sampleCount is the number of samples of an edge between two pixel positions.
func sampleCount(px, py, qx, qy float64) int {
	return min(max(int(math.Ceil(math.Hypot(qx-px, qy-py))), 1), 8192)
}

// project returns the pixel position and the depth of sample k. The marks and
// the visibility test both take a sample from here, and they must agree on its
// pixel. It is kept out of line because two inlined copies could be compiled to
// different roundings where the machine fuses a product and a sum. It takes
// pointers because it is called for every sample.
//
//go:noinline
func (s *edgeSamples) project(k int, proj *raster.Projection) (x, y, depth float64) {
	return proj.Project(s.from.Add(s.along.Scale((float64(k) + 0.5) / float64(s.count))))
}

// pixelsPerSample is how many pixels the triangles' boxes must hold for each
// sample before marks are made. Drawing a triangle tests every pixel of its box,
// which is what marks save, and a mark costs about as much as 27 such tests.
const pixelsPerSample = 32

// fewSamples reports whether the edges have few samples for the pixels that
// drawing the triangles would test.
func fewSamples(screen raster.Screen, tris [][3]int, edges []edgeKey) bool {
	samples := 0
	for _, e := range edges {
		px, py := screen.Position(e[0])
		qx, qy := screen.Position(e[1])
		samples += sampleCount(px, py, qx, qy)
	}
	return screen.BoxesHold(tris, samples*pixelsPerSample)
}

// depthsAlong returns a depth buffer of the mesh that holds a depth at every
// pixel nearest reads for a sample of one of the edges. With few samples it
// holds one nowhere else; with many it is the whole [raster.DepthBuffer].
// Choosing between them asks ctx nothing and reads the positions the drawing
// then uses, so that each vertex is projected once for both. The buffer is in the
// memory of kept.
func depthsAlong(ctx context.Context, verts []r3.Vec, tris [][3]int, edges []edgeKey, proj raster.Projection, kept *raster.KeptDepths) ([]float64, error) {
	screen := raster.NewScreen(verts, proj).Keeping(kept)
	if fewSamples(screen, tris, edges) {
		return markedDepths(ctx, screen, verts, tris, edges, proj)
	}
	return screen.DepthBuffer(ctx, tris)
}

// markedDepths marks the pixels nearest reads for the samples, asking ctx
// nothing, and draws the mesh at these only.
func markedDepths(ctx context.Context, screen raster.Screen, verts []r3.Vec, tris [][3]int, edges []edgeKey, proj raster.Projection) ([]float64, error) {
	read := raster.NewPixelSet(proj)
	for _, e := range edges {
		samples := samplesOf(verts[e[0]], verts[e[1]], proj)
		for k := range samples.count {
			x, y, _ := samples.project(k, &proj)
			read.AddSquare(x, y, nearestReach)
		}
	}
	return screen.DepthBufferAt(ctx, tris, read)
}
