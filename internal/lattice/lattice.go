// Package lattice builds the triangle mesh of a gyroid, Schwarz-P, diamond, Neovius, IWP, Fischer-Koch S, Lidinoid or Split P lattice inside a box
// (agent-docs/lattice-design.md). It works on plain millimetre data and touches
// no body, document or sketch.
package lattice

import (
	"context"
	"errors"
	"fmt"
	"math"

	"github.com/lestrrat-3d/r3"
)

// ErrDegenerate is returned for a box, cell, level or resolution that names no
// lattice, or one too large to build.
var ErrDegenerate = errors.New("lattice: degenerate lattice")

// ErrResolution is the part of ErrDegenerate that a resolution below 4 samples to a
// cell raises, so a caller that took the resolution from one of its own methods
// can name that method.
var ErrResolution = errors.New("at least 4 samples to a cell")

// maxNodes bounds the grid a call may sample. maxWallTriangles bounds the mesh
// [wallMesh] may return, and maxTriangles the one [boxedMesh] may.
const (
	maxNodes         = 8_000_000
	maxWallTriangles = 8_000_000
	maxTriangles     = 2_000_000
)

// errNodes is the refusal of a grid past maxNodes.
var errNodes = fmt.Errorf("%w: more than %d samples; use a coarser resolution or a smaller box", ErrDegenerate, maxNodes)

// errWallTriangles is the refusal of a wall's mesh past maxWallTriangles.
var errWallTriangles = fmt.Errorf("%w: more than %d triangles; use a coarser resolution or a smaller box", ErrDegenerate, maxWallTriangles)

// errThin is the refusal of a box too thin for the grid.
var errThin = fmt.Errorf("%w: the box is under half a sample step thick; use a finer resolution", ErrDegenerate)

// finestStep is the least share of the box's largest coordinate a step of the grid of
// [wallMesh] may be. Its vertices stay apart in steps no shorter, however they round.
const finestStep = 0x1p-34

// widestCell is the most the squares of the longest steps of that grid may add to. A triangle's normal is no longer than
// that sum, and a mesh is published only where every normal fits a float.
const widestCell = 0x1p1022

// MaxLevel is the largest value |g| reaches for the gyroid field, 3/2; a level at
// or above it fills the whole box. [Kind.MaxLevel] is the largest of any kind.
const MaxLevel = 1.5

// Kind is a triply periodic surface, the zero set of a field g whose solid is
// where |g| ≤ level.
type Kind int

const (
	// KindGyroid is sin kx·cos ky + sin ky·cos kz + sin kz·cos kx, which runs from
	// −3/2 to 3/2.
	KindGyroid Kind = iota
	// KindSchwarzP is cos kx + cos ky + cos kz, which runs from −3 to 3.
	KindSchwarzP
	// KindDiamond is sin kx·sin ky·sin kz + sin kx·cos ky·cos kz +
	// cos kx·sin ky·cos kz + cos kx·cos ky·sin kz, which runs from −√2 to √2.
	KindDiamond
	// KindNeovius is 3(cos kx + cos ky + cos kz) + 4 cos kx·cos ky·cos kz, which runs from
	// −13 to 13.
	KindNeovius
	// KindIWP is 2(cos kx·cos ky + cos ky·cos kz + cos kz·cos kx) − (cos 2kx + cos 2ky + cos 2kz),
	// which runs from −5 to 3, so the largest |g| is 5.
	KindIWP
	// KindFischerKochS is cos 2kx·sin ky·cos kz + cos kx·cos 2ky·sin kz + sin kx·cos ky·cos 2kz, which runs from
	// −√2 to √2.
	KindFischerKochS
	// KindLidinoid is ½(sin 2kx·cos ky·sin kz + sin 2ky·cos kz·sin kx + sin 2kz·cos kx·sin ky) −
	// ½(cos 2kx·cos 2ky + cos 2ky·cos 2kz + cos 2kz·cos 2kx) + 0.15, which runs from −1.35 to 1.15, so the
	// largest |g| is 1.35.
	KindLidinoid
	// KindSplitP is 1.1(sin 2kx·sin kz·cos ky + sin 2ky·sin kx·cos kz + sin 2kz·sin ky·cos kx) −
	// 0.2(cos 2kx·cos 2ky + cos 2ky·cos 2kz + cos 2kz·cos 2kx) − 0.4(cos 2kx + cos 2ky + cos 2kz), which runs from
	// −1.8 to about 1.81; the bound used is 1.8, the least |g| reaches.
	KindSplitP
)

// MaxLevel is the largest value |g| reaches for the kind; a level at or above it
// fills the whole box.
func (k Kind) MaxLevel() float64 {
	switch k {
	case KindSchwarzP:
		return 3
	case KindDiamond:
		return math.Sqrt2
	case KindNeovius:
		return 13
	case KindIWP:
		return 5
	case KindFischerKochS:
		return math.Sqrt2
	case KindLidinoid:
		return 1.35
	case KindSplitP:
		return 1.8
	default:
		return MaxLevel
	}
}

// trig is the sines and cosines of one phase and of its double.
type trig struct{ s, c, s2, c2 float64 }

// trigAt is the trig of a phase.
func trigAt(phase float64) trig {
	s, c := math.Sincos(phase)
	s2, c2 := math.Sincos(2 * phase)
	return trig{s: s, c: c, s2: s2, c2: c2}
}

// trigOf is trigAt with the doubles taken from the sine and cosine, which is quicker and a few roundings off.
func trigOf(phase float64) trig {
	s, c := math.Sincos(phase)
	return trig{s: s, c: c, s2: 2 * s * c, c2: 1 - 2*s*s}
}

// field is g at the point whose phases kx, ky and kz have the sines and cosines
// given.
func (k Kind) field(x, y, z trig) float64 {
	switch k {
	case KindSchwarzP:
		return x.c + y.c + z.c
	case KindDiamond:
		return x.s*y.s*z.s + x.s*y.c*z.c + x.c*y.s*z.c + x.c*y.c*z.s
	case KindNeovius:
		return 3*(x.c+y.c+z.c) + 4*x.c*y.c*z.c
	case KindIWP:
		return 2*(x.c*y.c+y.c*z.c+z.c*x.c) - (x.c2 + y.c2 + z.c2)
	case KindFischerKochS:
		return x.c2*y.s*z.c + x.c*y.c2*z.s + x.s*y.c*z.c2
	case KindLidinoid:
		return 0.5*(x.s2*y.c*z.s+y.s2*z.c*x.s+z.s2*x.c*y.s) -
			0.5*(x.c2*y.c2+y.c2*z.c2+z.c2*x.c2) + 0.15
	case KindSplitP:
		return 1.1*(x.s2*z.s*y.c+y.s2*x.s*z.c+z.s2*y.s*x.c) -
			0.2*(x.c2*y.c2+y.c2*z.c2+z.c2*x.c2) - 0.4*(x.c2+y.c2+z.c2)
	default:
		return x.s*y.c + y.s*z.c + z.s*x.c
	}
}

// Gyroid returns the mesh of the solid {|g(p)| ≤ level} inside the box from min
// to max, where g(p) = sin kx·cos ky + sin ky·cos kz + sin kz·cos kx and
// k = 2π/cell. The box is divided evenly along each axis into steps of about
// cell/res, and [wallMesh] cuts the wall on that grid. Where that grid finds no wall, takes
// too many triangles, has steps too fine for the box's coordinates or too long for a triangle's normal, or has phases
// past the range of a float, [boxedMesh] takes its place (agent-docs/lattice-design.md G7). The mesh's triangles wind
// counter-clockwise seen from outside the solid.
//
// Every length is in millimetres. min is below max on every axis, cell is
// positive, level lies strictly between 0 and MaxLevel and res is at least 4.
func Gyroid(ctx context.Context, lo, hi r3.Vec, cell, level float64, res int) (vertices []r3.Vec, triangles [][3]int, err error) {
	return Surface(ctx, KindGyroid, lo, hi, cell, level, res)
}

// Surface is [Gyroid] for any [Kind]: the mesh of {|g(p)| ≤ level} inside the box
// from lo to hi, with g the kind's field and level strictly between 0 and the
// kind's MaxLevel.
func Surface(ctx context.Context, kind Kind, lo, hi r3.Vec, cell, level float64, res int) (vertices []r3.Vec, triangles [][3]int, err error) {
	if !(cell > 0) || math.IsInf(cell, 0) {
		return nil, nil, fmt.Errorf("%w: the cell must be positive and finite", ErrDegenerate)
	}
	if !(level > 0 && level < kind.MaxLevel()) {
		return nil, nil, fmt.Errorf("%w: the level must lie between 0 and %g", ErrDegenerate, kind.MaxLevel())
	}
	if res < 4 {
		return nil, nil, fmt.Errorf("%w: %w", ErrDegenerate, ErrResolution)
	}
	size := hi.Sub(lo)
	if !(size.X > 0 && size.Y > 0 && size.Z > 0) || math.IsInf(size.X+size.Y+size.Z, 0) {
		return nil, nil, fmt.Errorf("%w: the box has no volume", ErrDegenerate)
	}
	h := cell / float64(res)
	// The first and last nodes of an axis lie on the box's faces. An extent a rounding
	// error past a whole number of steps takes no further step.
	// The counts are bounded as floats: one past the range of an int converts to a negative number.
	count := func(extent float64) float64 { return math.Max(math.Ceil(extent/h-1e-9), 1) + 1 }
	m := [3]float64{count(size.X), count(size.Y), count(size.Z)}
	if !(m[0] <= maxNodes && m[1] <= maxNodes && m[2] <= maxNodes && m[0]*m[1]*m[2] <= maxNodes) {
		return nil, nil, errNodes
	}
	if err := ctx.Err(); err != nil {
		return nil, nil, err
	}
	low, high := [3]float64{lo.X, lo.Y, lo.Z}, [3]float64{hi.X, hi.Y, hi.Z}
	finest, farthest, widest := math.Inf(1), 0.0, 0.0
	var at [3][]float64
	for axis := range 3 {
		// The steps left are at least half of h, to the rounding of the box's coordinates.
		if low[axis]+h/2 > high[axis] {
			return nil, nil, errThin
		}
		steps := int(m[axis]) - 1
		step := (high[axis] - low[axis]) / float64(steps)
		for i := range steps {
			at[axis] = append(at[axis], low[axis]+float64(i)*step)
		}
		at[axis] = append(at[axis], high[axis])
		finest = min(finest, step)
		widest += step * step
		farthest = max(farthest, math.Abs(low[axis]), math.Abs(high[axis]))
	}
	var refused error
	// The grid of wallMesh takes products of k = 2π/cell with the coordinates, their doubles and the field's slope. One past
	// the range of a float would leave a sample that is no number, which reads as wall.
	k := 2 * math.Pi / cell
	sampled := !math.IsInf(2*(k*farthest), 0) && !math.IsInf(kind.slope()*k, 0)
	if sampled && finest >= finestStep*farthest && widest <= widestCell {
		vertices, triangles, err = wallMesh(ctx, kind, at, cell, level)
		if err != nil && !errors.Is(err, errWallTriangles) {
			return nil, nil, err
		}
		refused = err
	}
	if len(triangles) == 0 {
		vertices, triangles, err = boxedMesh(ctx, kind, lo, hi, cell, level, h)
		if refused != nil && errors.Is(err, ErrDegenerate) {
			err = refused
		}
	}
	// The context may have ended since the last layer of the grid. Its error comes before what that grid found.
	if ended := ctx.Err(); ended != nil {
		return nil, nil, ended
	}
	if err != nil {
		return nil, nil, err
	}
	return vertices, triangles, nil
}

// boxedMesh is the zero set of F(p) = min(level − |g(p)|, d(p)), d being the distance from p to
// the nearest face of the box. F is sampled on a grid of steps h, offset half a step from the box so
// that no node lies on a face, and cut by marching tetrahedra with each vertex interpolated
// between two nodes. A wall between two nodes is left out.
func boxedMesh(ctx context.Context, kind Kind, lo, hi r3.Vec, cell, level, h float64) (vertices []r3.Vec, triangles [][3]int, err error) {
	size := hi.Sub(lo)
	// The nodes lie at lo + (i − 1/2)·h, so the first is half a step outside the box and the
	// box's own face is the zero of d between it and the next, a half step from either; the
	// last node lies beyond the far face the same way.
	// The counts are bounded as floats: one past the range of an int converts to a negative number.
	count := func(extent float64) float64 { return math.Floor(extent/h+0.5) + 3 }
	m := [3]float64{count(size.X), count(size.Y), count(size.Z)}
	if m[0] > maxNodes || m[1] > maxNodes || m[2] > maxNodes || m[0]*m[1]*m[2] > maxNodes {
		return nil, nil, errNodes
	}
	n := [3]int{int(m[0]), int(m[1]), int(m[2])}
	k := 2 * math.Pi / cell
	at := func(i, j, l int) r3.Vec {
		return r3.Vec{X: lo.X + (float64(i)-0.5)*h, Y: lo.Y + (float64(j)-0.5)*h, Z: lo.Z + (float64(l)-0.5)*h}
	}
	index := func(i, j, l int) int { return (l*n[1]+j)*n[0] + i }
	field := make([]float64, n[0]*n[1]*n[2])
	var waves [3][]trig
	for i := range max(n[0], n[1], n[2]) {
		p := at(i, i, i)
		for axis, v := range [3]float64{p.X, p.Y, p.Z} {
			if i < n[axis] {
				waves[axis] = append(waves[axis], trigAt(k*v))
			}
		}
	}
	for l := range n[2] {
		if err := ctx.Err(); err != nil {
			return nil, nil, err
		}
		for j := range n[1] {
			for i := range n[0] {
				p := at(i, j, l)
				g := kind.field(waves[0][i], waves[1][j], waves[2][l])
				d := math.Min(math.Min(p.X-lo.X, hi.X-p.X), math.Min(math.Min(p.Y-lo.Y, hi.Y-p.Y), math.Min(p.Z-lo.Z, hi.Z-p.Z)))
				f := math.Min(level-math.Abs(g), d)
				if f == 0 {
					f = 1e-12 // a node exactly on the surface counts as inside
				}
				field[index(i, j, l)] = f
			}
		}
	}
	// The six tetrahedra of a cube, all about its diagonal from corner 0 to corner 6, so
	// neighbouring cubes agree on the faces they share.
	tets := [6][4]int{{0, 5, 1, 6}, {0, 1, 2, 6}, {0, 2, 3, 6}, {0, 3, 7, 6}, {0, 7, 4, 6}, {0, 4, 5, 6}}
	corner := [8][3]int{{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}, {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}}
	// Count emitted triangles from the sampled signs before constructing any
	// vertices. This reserves the output once instead of repeatedly copying
	// its growing slices. Stop counting at the existing output limit; the
	// construction pass still owns that refusal.
	triangleCount := 0
	counts := [5]int{0, 1, 2, 1, 0}
	for l := 0; l+1 < n[2] && triangleCount <= maxTriangles; l++ {
		if err := ctx.Err(); err != nil {
			return nil, nil, err
		}
		for j := 0; j+1 < n[1] && triangleCount <= maxTriangles; j++ {
			for i := 0; i+1 < n[0] && triangleCount <= maxTriangles; i++ {
				var inside [8]int
				for c, o := range corner {
					if field[index(i+o[0], j+o[1], l+o[2])] > 0 {
						inside[c] = 1
					}
				}
				for _, t := range tets {
					triangleCount += counts[inside[t[0]]+inside[t[1]]+inside[t[2]]+inside[t[3]]]
				}
			}
		}
	}
	// Half the triangle count is a vertex capacity hint for closed surfaces.
	// Disconnected components may need more; their storage grows as usual.
	vertexCapacity := triangleCount/2 + 2
	b := &builder{field: field, vertexAt: make(map[uint64]int, vertexCapacity),
		vertices: make([]r3.Vec, 0, vertexCapacity), triangles: make([][3]int, 0, triangleCount)}
	for l := 0; l+1 < n[2]; l++ {
		if err := ctx.Err(); err != nil {
			return nil, nil, err
		}
		for j := 0; j+1 < n[1]; j++ {
			for i := 0; i+1 < n[0]; i++ {
				var ids [8]int
				for c, o := range corner {
					ids[c] = index(i+o[0], j+o[1], l+o[2])
				}
				for _, t := range tets {
					b.tet([4]int{ids[t[0]], ids[t[1]], ids[t[2]], ids[t[3]]}, func(id int) r3.Vec {
						return at(id%n[0], (id/n[0])%n[1], id/(n[0]*n[1]))
					})
				}
				if len(b.triangles) > maxTriangles {
					return nil, nil, fmt.Errorf("%w: more than %d triangles; use a coarser resolution or a smaller box", ErrDegenerate, maxTriangles)
				}
			}
		}
	}
	if len(b.triangles) == 0 {
		return nil, nil, fmt.Errorf("%w: the level leaves no solid in the box", ErrDegenerate)
	}
	return b.vertices, b.triangles, nil
}

// builder collects the mesh: one vertex for each grid edge the surface crosses,
// shared by every triangle that meets it.
type builder struct {
	field     []float64
	vertexAt  map[uint64]int
	vertices  []r3.Vec
	triangles [][3]int
}

// crossing is the vertex where the surface crosses the grid edge between nodes a
// and b, one inside (positive field) and one not, found by linear interpolation
// of the field.
func (b *builder) crossing(a, c int, pos func(int) r3.Vec) int {
	if a > c {
		a, c = c, a
	}
	// Surface caps the grid below 2^32 nodes, so this key preserves both IDs.
	key := uint64(a)<<32 | uint64(c)
	if v, ok := b.vertexAt[key]; ok {
		return v
	}
	fa, fc := b.field[a], b.field[c]
	t := fa / (fa - fc)
	pa, pc := pos(a), pos(c)
	v := len(b.vertices)
	b.vertices = append(b.vertices, pa.Add(pc.Sub(pa).Scale(t)))
	b.vertexAt[key] = v
	return v
}

// tet cuts one tetrahedron of grid nodes. A node is inside when its field is
// positive. The triangles it adds wind so that their normal points from the
// inside nodes toward the outside ones.
func (b *builder) tet(ids [4]int, pos func(int) r3.Vec) {
	var inStorage, outStorage [4]int
	in, out := inStorage[:0], outStorage[:0]
	for _, id := range ids {
		if b.field[id] > 0 {
			in = append(in, id)
		} else {
			out = append(out, id)
		}
	}
	if len(in) == 0 || len(out) == 0 {
		return
	}
	centre := func(nodes []int) r3.Vec {
		var s r3.Vec
		for _, id := range nodes {
			s = s.Add(pos(id))
		}
		return s.Scale(1 / float64(len(nodes)))
	}
	toward := centre(out).Sub(centre(in))
	emit := func(x, y, z int) {
		n := b.vertices[y].Sub(b.vertices[x]).Cross(b.vertices[z].Sub(b.vertices[x]))
		if n.Dot(toward) < 0 {
			y, z = z, y
		}
		b.triangles = append(b.triangles, [3]int{x, y, z})
	}
	switch {
	case len(in) == 1:
		emit(b.crossing(in[0], out[0], pos), b.crossing(in[0], out[1], pos), b.crossing(in[0], out[2], pos))
	case len(out) == 1:
		emit(b.crossing(in[0], out[0], pos), b.crossing(in[1], out[0], pos), b.crossing(in[2], out[0], pos))
	default:
		// Two inside and two outside: a quad over the four edges that cross.
		a, c := in[0], in[1]
		d, e := out[0], out[1]
		v0, v1 := b.crossing(a, d, pos), b.crossing(a, e, pos)
		v2, v3 := b.crossing(c, e, pos), b.crossing(c, d, pos)
		emit(v0, v1, v2)
		emit(v0, v2, v3)
	}
}

// Domain is the box a lattice is built over to fill a body whose bounding box is
// min to max, each end off by at most bound. The ends are margin clear of the
// box, and where the box may fall short of the body by margin or more they are
// margin clear of everything the body can reach.
func Domain(minimum, maximum r3.Vec, bound, margin float64) (r3.Vec, r3.Vec) {
	low := func(v float64) float64 {
		held, need := v-margin, v
		if bound > 0 {
			need = math.Nextafter(v-bound, math.Inf(-1))
		}
		if held < need {
			return held
		}
		return math.Nextafter(need-margin, math.Inf(-1))
	}
	high := func(v float64) float64 { return -low(-v) }
	return r3.NewVec(low(minimum.X), low(minimum.Y), low(minimum.Z)),
		r3.NewVec(high(maximum.X), high(maximum.Y), high(maximum.Z))
}
