// Package meshparse reads triangle meshes from STL and Wavefront OBJ bytes
// into plain vertices and triangles (agent-docs/mesh-import-design.md). It
// welds identical vertices and checks nothing about the surface they form;
// decad.NewMeshBody does that. Coordinates are taken as millimetres.
package meshparse

import (
	"errors"
	"fmt"
	"io"
	"math"

	"github.com/lestrrat-3d/r3"
)

// ErrMalformed marks input that is not a well-formed STL or OBJ file: a bad
// header, a truncated record, a number that does not parse or an index that
// names no vertex.
var ErrMalformed = errors.New("decad: malformed mesh file")

// ErrTooLarge marks input that holds more triangles or bytes than the limits
// allow.
var ErrTooLarge = errors.New("decad: mesh file too large")

// Default limits.
const (
	DefaultMaxTriangles = 5_000_000
	DefaultMaxBytes     = 512 << 20
)

// Limits caps what a read accepts. Triangles and Bytes are positive.
type Limits struct {
	Triangles int
	Bytes     int64
	// Chord is the circular-edge chord of a STEP read in millimetres, positive
	// and finite when set; 0 means unset. Readers of files without curves
	// ignore it.
	Chord float64
}

// OptionLimits resolves a []decad.MeshImportOption into Limits. The root
// package installs it, because the option idents are unexported; a receiver
// outside the root reads the same options through it.
var OptionLimits func(opts any) (Limits, error)

// Mesh is the vertices and triangles a file holds, after welding.
type Mesh struct {
	Vertices  []r3.Vec
	Triangles [][3]int
}

// ProbeLimit is how many bytes to read to see whether an input passes limit: one
// more than limit, or limit itself where no byte is past it.
func ProbeLimit(limit int64) int64 {
	if limit < math.MaxInt64 {
		return limit + 1
	}
	return limit
}

// ProbeReader reads r up to [ProbeLimit] of limit, so that a longer input shows
// in the length read.
func ProbeReader(r io.Reader, limit int64) io.Reader {
	return io.LimitReader(r, ProbeLimit(limit))
}

// readAll reads r in full, refusing input past the byte limit.
func readAll(r io.Reader, l Limits) ([]byte, error) {
	data, err := ReadBounded(r, ProbeLimit(l.Bytes))
	if err != nil {
		return nil, fmt.Errorf("mesh read failed: %w", err)
	}
	if int64(len(data)) > l.Bytes {
		return nil, fmt.Errorf("%w: more than %d bytes", ErrTooLarge, l.Bytes)
	}
	return data, nil
}

// welder merges vertices with identical coordinates, so a file that repeats a
// corner for every triangle yields a connected mesh. Only exact equality
// merges; two corners that differ in any bit stay apart.
type welder struct {
	index    map[[3]float64]int
	vertices []r3.Vec
}

func newWelder() *welder { return &welder{index: make(map[[3]float64]int)} }

// reserve sizes an empty welder: the map for entries vertices and the slice for capacity. Both are hints.
func (w *welder) reserve(entries, capacity int) {
	if capacity > 0 {
		w.index = make(map[[3]float64]int, entries)
		w.vertices = make([]r3.Vec, 0, capacity)
	}
}

func (w *welder) add(v r3.Vec) int {
	// A map key already treats -0 and +0 as one; adding zero stores +0 whichever came first.
	key := [3]float64{v.X + 0, v.Y + 0, v.Z + 0}
	if i, ok := w.index[key]; ok {
		return i
	}
	i := len(w.vertices)
	w.index[key] = i
	w.vertices = append(w.vertices, r3.Vec{X: key[0], Y: key[1], Z: key[2]})
	return i
}

func (w *welder) mesh(triangles [][3]int) Mesh {
	return Mesh{Vertices: w.vertices, Triangles: triangles}
}
