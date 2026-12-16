package raster

import (
	"context"
	"fmt"
	"math"
	"math/bits"

	"github.com/lestrrat-3d/r3"
)

// wordPixels is the number of pixels in one word of a PixelSet.
const wordPixels = 64

// PixelSet is a set of pixels of one projection's image, one bit for each.
// Each row starts a new word, and the lowest bit of a word is its leftmost
// pixel.
type PixelSet struct {
	width, height int
	stride        int
	words         []uint64
}

// NewPixelSet returns the empty set of pixels of proj's image.
func NewPixelSet(proj Projection) *PixelSet {
	stride := (proj.Width + wordPixels - 1) / wordPixels
	return &PixelSet{width: proj.Width, height: proj.Height, stride: stride, words: make([]uint64, stride*proj.Height)}
}

// AddSquare adds the pixel that holds the position (x, y) and every pixel at
// most reach rows and columns from it. The part outside the image is left out.
// A position no pixel index can hold, NaN among them, adds what the same
// conversion to an index gives a reader of the buffer, or nothing.
func (s *PixelSet) AddSquare(x, y float64, reach int) {
	cx, cy := int(math.Floor(x)), int(math.Floor(y))
	x0, x1 := max(0, cx-reach), min(s.width-1, cx+reach)
	y0, y1 := max(0, cy-reach), min(s.height-1, cy+reach)
	if x0 > x1 || y0 > y1 {
		return
	}
	for i := x0 / wordPixels; i <= x1/wordPixels; i++ {
		mask := wordSpan(i, x0, x1)
		for row := y0; row <= y1; row++ {
			s.words[row*s.stride+i] |= mask
		}
	}
}

// wordSpan is the pixels of a row's word i that lie in the columns x0 to x1.
// Word i must hold at least one of them.
func wordSpan(i, x0, x1 int) uint64 {
	mask := ^uint64(0)
	if i == x0/wordPixels {
		mask <<= x0 % wordPixels
	}
	if i == x1/wordPixels {
		mask &= ^uint64(0) >> (wordPixels - 1 - x1%wordPixels)
	}
	return mask
}

// holdsPixels reports whether a row's words hold at least count pixels in the
// columns x0 to x1.
func holdsPixels(words []uint64, x0, x1, count int) bool {
	for i := x0 / wordPixels; i <= x1/wordPixels && count > 0; i++ {
		count -= bits.OnesCount64(words[i] & wordSpan(i, x0, x1))
	}
	return count <= 0
}

// CheckMesh refuses an empty mesh or a triangle naming a missing vertex, as
// every function that draws one does first.
func CheckMesh(verts []r3.Vec, tris [][3]int) error { return checkMesh(verts, tris) }

// Screen is a mesh's vertices and their places in the image of one projection.
type Screen struct {
	verts []r3.Vec
	proj  Projection
	at    []screenVertex
	kept  *KeptDepths
}

// NewScreen projects the vertices, which must not change while the Screen is in use.
func NewScreen(verts []r3.Vec, proj Projection) Screen {
	return Screen{verts: verts, proj: proj, at: screenVertices(verts, proj)}
}

// Keeping is the Screen with its depth buffers in the memory of kept: each stays
// valid until the next one is drawn there. With nil every buffer has its own.
func (s Screen) Keeping(kept *KeptDepths) Screen {
	s.kept = kept
	return s
}

// Position returns the pixel position of vertex i.
func (s Screen) Position(i int) (x, y float64) { return s.at[i].x, s.at[i].y }

// BoxesHold reports whether drawing the triangles tests at least the given
// number of pixels: those of each triangle's bounding box in the image, so
// that a pixel counts once for every box it lies in. It stops at the triangle that
// reaches the number, and every index must be valid ([CheckMesh]).
func (s Screen) BoxesHold(tris [][3]int, pixels int) bool {
	for _, t := range tris {
		if pixels <= 0 {
			return true
		}
		a, b, c := &s.at[t[0]], &s.at[t[1]], &s.at[t[2]]
		x0, x1 := max(0, int(math.Floor(min(a.x, b.x, c.x)))), min(s.proj.Width-1, int(math.Ceil(max(a.x, b.x, c.x))))
		y0, y1 := max(0, int(math.Floor(min(a.y, b.y, c.y)))), min(s.proj.Height-1, int(math.Ceil(max(a.y, b.y, c.y))))
		pixels -= max(0, x1-x0+1) * max(0, y1-y0+1)
	}
	return pixels <= 0
}

// DepthBuffer is [DepthBuffer] of the triangles over the Screen's vertices.
func (s Screen) DepthBuffer(ctx context.Context, tris [][3]int) ([]float64, error) {
	if err := checkMesh(s.verts, tris); err != nil {
		return nil, err
	}
	return drawScreen(ctx, s.verts, s.at, tris, nil, Back, s.proj, nil, nil, s.kept)
}

// DepthBufferAt is [Screen.DepthBuffer] for a caller that reads only the pixels
// of at, a set made for the Screen's projection. Each of them holds the value
// DepthBuffer gives it: the same triangles reach it in the same order through the
// same formula. An entry of any other pixel holds no depth and must not be read.
// The context is asked before the same triangles as there.
func (s Screen) DepthBufferAt(ctx context.Context, tris [][3]int, at *PixelSet) ([]float64, error) {
	verts, screen, proj := s.verts, s.at, s.proj
	if err := checkMesh(verts, tris); err != nil {
		return nil, err
	}
	if at.width != proj.Width || at.height != proj.Height {
		return nil, fmt.Errorf("%w: a pixel set of %d x %d for an image of %d x %d",
			ErrDegenerate, at.width, at.height, proj.Width, proj.Height)
	}
	depths := s.kept.buffer(proj.Width * proj.Height)
	for i, word := range at.words {
		first := i/at.stride*at.width + i%at.stride*wordPixels
		for ; word != 0; word &= word - 1 {
			depths[first+bits.TrailingZeros64(word)] = math.Inf(1)
		}
	}
	for ti, t := range tris {
		if ti%1024 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		if _, ok := verts[t[1]].Sub(verts[t[0]]).Cross(verts[t[2]].Sub(verts[t[0]])).Normalize(); !ok {
			continue // a triangle of no area draws nothing
		}
		fillMarked(depths, at, screen[t[0]], screen[t[1]], screen[t[2]])
	}
	return depths, nil
}

// fillMarked is fillTriangle without an image, for the pixels of at only. The
// box, the weights, the depth and their tests are those of fillTriangle and
// must stay so, down to the order of the terms: arm64 rounds a product and the
// sum it goes into once, and the compiler chooses which product from the
// expression.
//
//nolint:dupl // Kept apart from markWide so that narrow triangles keep their short loop.
func fillMarked(depths []float64, at *PixelSet, a, b, c screenVertex) {
	area := (b.x-a.x)*(c.y-a.y) - (b.y-a.y)*(c.x-a.x)
	if area == 0 {
		return
	}
	x0 := max(0, int(math.Floor(min(a.x, b.x, c.x))))
	x1 := min(at.width-1, int(math.Ceil(max(a.x, b.x, c.x))))
	y0 := max(0, int(math.Floor(min(a.y, b.y, c.y))))
	y1 := min(at.height-1, int(math.Ceil(max(a.y, b.y, c.y))))
	if x0 > x1 {
		return
	}
	if x1-x0 >= minCutPixels-1 {
		markWide(depths, at, a, b, c, area, x0, x1, y0, y1)
		return
	}
	for y := y0; y <= y1; y++ {
		py := float64(y) + 0.5
		words := at.words[y*at.stride : (y+1)*at.stride]
		for i := x0 / wordPixels; i <= x1/wordPixels; i++ {
			if words[i] == 0 {
				continue
			}
			for word := words[i] & wordSpan(i, x0, x1); word != 0; word &= word - 1 {
				x := i*wordPixels + bits.TrailingZeros64(word)
				px := float64(x) + 0.5
				wa := ((b.x-px)*(c.y-py) - (b.y-py)*(c.x-px)) / area
				if wa < 0 {
					continue
				}
				wb := ((c.x-px)*(a.y-py) - (c.y-py)*(a.x-px)) / area
				wc := 1 - wa - wb
				if wa < 0 || wb < 0 || wc < 0 {
					continue
				}
				depth := wa*a.depth + wb*b.depth + wc*c.depth
				if pixel := y*at.width + x; !(depth >= depths[pixel]) {
					depths[pixel] = depth
				}
			}
		}
	}
}

// markWide is the loop of fillMarked over the box x0 to x1 and y0 to y1 of a
// triangle wide enough for a [rowCut], as fillWide is that of fillTriangle.
//
//nolint:dupl // Kept apart from fillMarked so that narrow triangles keep their short loop.
func markWide(depths []float64, at *PixelSet, a, b, c screenVertex, area float64, x0, x1, y0, y1 int) {
	cut := newRowCut(a, b, c, area, x0, x1, y0, y1)
	for y := y0; y <= y1; y++ {
		py := float64(y) + 0.5
		words := at.words[y*at.stride : (y+1)*at.stride]
		first, last := x0, x1
		if cut.usable && holdsPixels(words, x0, x1, minCutPixels) {
			if first, last = cut.row(y); first > last {
				continue
			}
		}
		for i := first / wordPixels; i <= last/wordPixels; i++ {
			if words[i] == 0 {
				continue
			}
			for word := words[i] & wordSpan(i, first, last); word != 0; word &= word - 1 {
				x := i*wordPixels + bits.TrailingZeros64(word)
				px := float64(x) + 0.5
				wa := ((b.x-px)*(c.y-py) - (b.y-py)*(c.x-px)) / area
				if wa < 0 {
					continue
				}
				wb := ((c.x-px)*(a.y-py) - (c.y-py)*(a.x-px)) / area
				wc := 1 - wa - wb
				if wa < 0 || wb < 0 || wc < 0 {
					continue
				}
				depth := wa*a.depth + wb*b.depth + wc*c.depth
				if pixel := y*at.width + x; !(depth >= depths[pixel]) {
					depths[pixel] = depth
				}
			}
		}
	}
}
