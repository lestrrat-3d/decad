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

// errNodes is the refusal of a grid past maxNodes.
var errNodes = fmt.Errorf("%w: more than %d samples; use a coarser resolution or a smaller box", ErrDegenerate, maxNodes)

// errTriangles is the refusal of a mesh past maxTriangles.
var errTriangles = fmt.Errorf("%w: more than %d triangles; use a coarser resolution or a smaller box", ErrDegenerate, maxTriangles)

// errThin is the refusal of a box too thin for the grid to tell how much wall it holds.
var errThin = fmt.Errorf("%w: the box is under half a sample step thick and the level too low for the step; use a finer resolution or a higher level", ErrDegenerate)

// maxNodes bounds the grid a call may sample, and maxTriangles the mesh it may
// return.
const (
	maxNodes     = 8_000_000
	maxTriangles = 8_000_000
)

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

// slope is a bound on how fast the field changes with any one phase.
func (k Kind) slope() float64 {
	switch k {
	case KindSchwarzP:
		return 1
	case KindNeovius:
		return 7
	case KindIWP, KindSplitP:
		return 6
	case KindFischerKochS, KindLidinoid:
		return 4
	default:
		return 2
	}
}

// bend bounds the field's second derivative in the phases: along a direction u it is at most
// bend·|u|² (agent-docs/lattice-design.md §2). A product of sines and cosines of the phases
// times mₓ, m_y and m_z adds its coefficient times the largest m² of each phase.
func (k Kind) bend() float64 {
	switch k {
	case KindSchwarzP:
		return 1
	case KindNeovius:
		return 7
	case KindIWP:
		return 8
	case KindFischerKochS:
		return 6
	case KindLidinoid:
		return 7
	case KindSplitP:
		return 9.8
	default:
		return 2
	}
}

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
// cell/res, so its faces are planes of the grid. The sheets g = level and
// g = −level are each cut by marching tetrahedra, and the part of each box face
// between them is capped, so the mesh is closed and its triangles wind
// counter-clockwise seen from outside the solid. A grid that finds no wall on some face of
// the box or takes too many triangles can give way to one offset by half a step
// (agent-docs/lattice-design.md G7).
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
	n := [3]int{int(m[0]), int(m[1]), int(m[2])}
	low, high := [3]float64{lo.X, lo.Y, lo.Z}, [3]float64{hi.X, hi.Y, hi.Z}
	var even, inset [3][]float64
	for axis := range 3 {
		step := (high[axis] - low[axis]) / float64(n[axis]-1)
		for i := range n[axis] - 1 {
			even[axis] = append(even[axis], low[axis]+float64(i)*step)
		}
		even[axis] = append(even[axis], high[axis])
	}
	// Under reach, a wall that holds every corner of a cell can still be a sliver of it. Bounding
	// the volume then needs cells with no side much shorter than the others.
	if level < reach(kind, even, 2*math.Pi/cell) {
		for axis := range 3 {
			if low[axis]+h/2 > high[axis] {
				return nil, nil, errThin
			}
		}
	}
	vertices, triangles, faces, err := surfaceOn(ctx, kind, even, cell, level, wholeWall)
	if err != nil && !errors.Is(err, errTriangles) || faces == allFaces {
		return vertices, triangles, err
	}
	// The grid finds no wall on some face of the box, as a piece smaller than a step can hide
	// from it, or it takes too many triangles. Nodes half a step in from the least corner
	// sample other points at the same spacing.
	for axis := range 3 {
		inset[axis] = []float64{low[axis]}
		for i := 0; ; i++ {
			p := low[axis] + (float64(i)+0.5)*h
			if !(p < high[axis]) {
				break
			}
			if p > inset[axis][len(inset[axis])-1] {
				inset[axis] = append(inset[axis], p)
			}
		}
		inset[axis] = append(inset[axis], high[axis])
	}
	found := len(triangles) > 0
	if float64(len(inset[0]))*float64(len(inset[1]))*float64(len(inset[2])) > maxNodes {
		if found {
			return vertices, triangles, nil
		}
		return nil, nil, errNodes
	}
	if found {
		// The second mesh replaces the first only where it reaches every face the first does and more.
		others, otherTriangles, reached, err := surfaceOn(ctx, kind, inset, cell, level, wholeWall)
		if err != nil && !errors.Is(err, errTriangles) {
			return nil, nil, err
		}
		if err == nil && reached != faces && reached&faces == faces {
			return others, otherTriangles, nil
		}
		return vertices, triangles, nil
	}
	vertices, triangles, _, err = surfaceOn(ctx, kind, inset, cell, level, wholeWall)
	if errors.Is(err, errTriangles) {
		vertices, triangles, _, err = surfaceOn(ctx, kind, inset, cell, level, wallAtNodes)
		if errors.Is(err, errTriangles) {
			vertices, triangles, _, err = surfaceOn(ctx, kind, inset, cell, level, wallAtInnerNodes)
		}
		if err == nil && len(triangles) == 0 {
			err = errTriangles
		}
	}
	if err == nil && len(triangles) == 0 {
		return nil, nil, fmt.Errorf("%w: the level leaves no solid in the box", ErrDegenerate)
	}
	return vertices, triangles, err
}

// detail is how much of the wall a mesh keeps.
type detail int

const (
	// wholeWall is all the wall the grid meets.
	wholeWall detail = iota
	// wallAtNodes leaves out the wall where it passes between two nodes and holds neither, and
	// fills every tetrahedron whose corners all lie in it, which takes fewer triangles.
	wallAtNodes
	// wallAtInnerNodes is wallAtNodes with the field on each face of the box read from the
	// nodes next to the face, so a wall found only on the face takes no triangles.
	wallAtInnerNodes
)

// surfaceOn is the mesh of [Surface] on the grid whose nodes have the coordinates at along
// each axis, the first and last of them on the box's faces. It has no triangles when the
// grid does not meet the wall. faces has the bit 2·axis + side of each face of the box the
// mesh has a triangle on, side 1 being the far one.
func surfaceOn(ctx context.Context, kind Kind, at [3][]float64, cell, level float64, keep detail) (vertices []r3.Vec, triangles [][3]int, faces int, err error) {
	b := &builder{kind: kind, k: 2 * math.Pi / cell, level: level, at: at, nodesOnly: keep != wholeWall}
	for axis, coordinates := range at {
		b.n[axis] = len(coordinates)
		b.trig[axis] = make([]trig, len(coordinates))
		for i, p := range coordinates {
			s, c := math.Sincos(b.k * p)
			s2, c2 := math.Sincos(2 * b.k * p)
			b.trig[axis][i] = trig{s: s, c: c, s2: s2, c2: c2}
		}
		if last := len(coordinates) - 1; keep == wallAtInnerNodes && last > 1 {
			b.trig[axis][0], b.trig[axis][last] = b.trig[axis][1], b.trig[axis][last-1]
		}
		b.apart = max(b.apart, 0x1p-46*math.Abs(coordinates[0]), 0x1p-46*math.Abs(coordinates[len(coordinates)-1]))
	}
	b.thick = math.Inf(1)
	if level < reach(kind, at, b.k) {
		b.thick = thickest * level / (kind.slope() * b.k)
	}
	n := b.n
	for i := range b.layers {
		b.layers[i] = newLayer(n[0] * n[1])
	}
	b.sample(0)
	for l := 0; l+1 < n[2]; l++ {
		if err := ctx.Err(); err != nil {
			return nil, nil, 0, err
		}
		b.sample(l + 1)
		for j := 0; j+1 < n[1]; j++ {
			for i := 0; i+1 < n[0]; i++ {
				b.cube(i, j, l)
			}
			if len(b.triangles) > maxTriangles {
				return nil, nil, 0, errTriangles
			}
		}
	}
	return b.vertices, b.triangles, b.faces, nil
}

// reach is how far the field can be, anywhere in a cell of the grid, from the same average of its
// values at any points of the cell whose average is that place: bend·k²·(hx² + hy² + hz²)/8 for the
// longest step h of each axis (agent-docs/lattice-design.md §2). A mesh of a level at least this
// large holds every point of the wall with |g| ≤ level − reach.
func reach(kind Kind, at [3][]float64, k float64) float64 {
	squares := 0.0
	for _, coordinates := range at {
		longest := 0.0
		for i, p := range coordinates[1:] {
			longest = max(longest, k*(p-coordinates[i]))
		}
		squares += longest * longest
	}
	return kind.bend() * squares / 8
}

// minCut is the most a vertex is moved along its grid edge to keep it off the edge's
// ends and off the other sheet's vertex, as a share of the edge. [edgeLine.gap] is the
// move an edge takes.
const minCut = 1e-3

// thickest bounds the wall the mesh has along a grid edge where the level is below [reach]: this
// many times the length in which the steepest field of the kind changes by the level. With no
// tetrahedron all wall, the wall in a cell then has at most six times that length times the cell's
// largest face for its volume (agent-docs/lattice-design.md §2). A level at or above reach takes
// no such bound, as its mesh would lose wall that reach promises.
const thickest = 16

// allFaces has the bit of every face of the box.
const allFaces = 1<<6 - 1

// A corner of a grid cube is a number from 0 to 7 whose bits are its steps along x,
// y and z. The six tetrahedra of a cube climb from corner 0 to corner 7 one axis at
// a time, so neighbouring cubes agree on the faces they share, and an edge always
// runs from a corner to one whose bits include its own.
var tetrahedra = [6][4]int{{0, 1, 3, 7}, {0, 1, 5, 7}, {0, 2, 3, 7}, {0, 2, 6, 7}, {0, 4, 5, 7}, {0, 4, 6, 7}}

// cutEdge is a cube edge a sheet crosses, from its lower corner to its upper one.
type cutEdge struct{ from, to int }

// sheetCuts holds the triangles of a sheet in each tetrahedron for each set of its
// corners beyond the sheet, bit v standing for the tetrahedron's corner v. The
// triangles wind so that their normal points at the corners beyond. A set and its
// complement cut a quad along the same diagonal, so where both sheets cross a
// tetrahedron the vertices' order along the edges keeps the sheets apart.
var sheetCuts = func() (cuts [6][16][][3]cutEdge) {
	for t, corners := range tetrahedra {
		for beyond := 1; beyond < 15; beyond++ {
			var in, out []int
			for v, c := range corners {
				if beyond&(1<<v) != 0 {
					out = append(out, c)
				} else {
					in = append(in, c)
				}
			}
			edge := func(a, c int) cutEdge { return cutEdge{from: min(a, c), to: max(a, c)} }
			var faces [][3]cutEdge
			switch {
			case len(in) == 1:
				faces = [][3]cutEdge{{edge(in[0], out[0]), edge(in[0], out[1]), edge(in[0], out[2])}}
			case len(out) == 1:
				faces = [][3]cutEdge{{edge(in[0], out[0]), edge(in[1], out[0]), edge(in[2], out[0])}}
			default:
				v0, v1 := edge(in[0], out[0]), edge(in[0], out[1])
				v2, v3 := edge(in[1], out[1]), edge(in[1], out[0])
				faces = [][3]cutEdge{{v0, v1, v2}, {v0, v2, v3}}
			}
			// The winding does not depend on where along its edges a sheet crosses, so the
			// edges' midpoints settle it.
			corner := func(c int) r3.Vec { return r3.NewVec(float64(c&1), float64(c>>1&1), float64(c>>2)) }
			middle := func(e cutEdge) r3.Vec { return corner(e.from).Add(corner(e.to)).Scale(0.5) }
			for f, face := range faces {
				a := middle(face[0])
				normal := middle(face[1]).Sub(a).Cross(middle(face[2]).Sub(a))
				if normal.Dot(corner(out[0]).Sub(a)) < 0 {
					faces[f][1], faces[f][2] = face[2], face[1]
				}
			}
			cuts[t][beyond] = faces
		}
	}
	return cuts
}()

// layer is the grid's nodes at one z: the field, its side of the wall (1 above the
// level, −1 below its negative and 0 in the wall), and the mesh vertices made so far
// on the edges that rise from each node.
type layer struct {
	field []float64
	side  []int8
	// made holds one more than the vertex on the edge to the corner with bits d, for
	// the sheet g = level at 2d and g = −level at 2d + 1; the node itself is at 0.
	made [][16]int32
}

func newLayer(nodes int) layer {
	return layer{field: make([]float64, nodes), side: make([]int8, nodes), made: make([][16]int32, nodes)}
}

// builder collects the mesh: one vertex for each crossing of a grid edge and a
// sheet, and one for each node of a box face in the wall, shared by every triangle
// that meets it.
type builder struct {
	kind      Kind
	k, level  float64
	nodesOnly bool
	apart     float64 // 64 roundings of the box's largest coordinate, in millimetres
	thick     float64 // the most wall along a grid edge, in millimetres; infinite where nothing bounds it
	faces     int     // the box's faces that have triangles
	n         [3]int
	at        [3][]float64
	trig      [3][]trig
	layers    [2]layer // the layers l and l + 1 of the row being cut, by l's parity
	vertices  []r3.Vec
	triangles [][3]int
}

// sample fills the layer l of nodes.
func (b *builder) sample(l int) {
	y := &b.layers[l&1]
	clear(y.made)
	id := 0
	for _, ty := range b.trig[1] {
		for _, tx := range b.trig[0] {
			g := b.kind.field(tx, ty, b.trig[2][l])
			side := int8(0)
			switch {
			case g > b.level:
				side = 1
			case g < -b.level:
				side = -1
			}
			y.field[id], y.side[id] = g, side
			id++
		}
	}
}

// node is the layer and the index in it of the corner c of the cube whose corner 0
// is node (i, j, l).
func (b *builder) node(i, j, l, c int) (*layer, int) {
	return &b.layers[(l+c>>2)&1], (j+c>>1&1)*b.n[0] + i + c&1
}

// cube cuts one cube of the grid by both sheets and caps the wall on the faces it
// has on the box.
func (b *builder) cube(i, j, l int) {
	var side [8]int8
	above, below := 0, 0
	for c := range side {
		y, id := b.node(i, j, l, c)
		side[c] = y.side[id]
		switch side[c] {
		case 1:
			above |= 1 << c
		case -1:
			below |= 1 << c
		}
	}
	if above == 255 || below == 255 {
		return
	}
	if !b.nodesOnly && side[7] == 0 && b.thick < b.shortest(i, j, l) && b.holdsTetrahedron(above|below) {
		// Filling the tetrahedron would break the volume bound, so one corner counts as outside.
		// The cube is the first to use its corner 7, which every tetrahedron of it has.
		y, id := b.node(i, j, l, 7)
		side[7] = 1
		if y.field[id] < 0 {
			side[7] = -1
			below |= 1 << 7
		} else {
			above |= 1 << 7
		}
		y.side[id] = side[7]
	}
	if above|below != 0 && (!b.nodesOnly || above|below != 255) {
		for t, corners := range tetrahedra {
			for sheet, beyond := range [2]int{above, below} {
				if b.nodesOnly {
					// One cut parts the nodes in the wall from all the others.
					if sheet == 1 {
						break
					}
					beyond = above | below
				}
				set := 0
				for v, c := range corners {
					set |= beyond >> c & 1 << v
				}
				for _, face := range sheetCuts[t][set] {
					var triangle [3]int
					for v, edge := range face {
						of := sheet
						if b.nodesOnly {
							of = sheetOf(side[edge.from] + side[edge.to]) // one end is in the wall, at 0
						}
						triangle[v] = b.crossing(i, j, l, edge, of)
					}
					b.triangles = append(b.triangles, triangle)
				}
			}
		}
	}
	for axis, index := range [3]int{i, j, l} {
		u, v := 1<<((axis+1)%3), 1<<((axis+2)%3)
		before := len(b.triangles)
		if index == 0 {
			b.capFace(i, j, l, &side, [3]int{0, u | v, u})
			b.capFace(i, j, l, &side, [3]int{0, v, u | v})
			if len(b.triangles) > before {
				b.faces |= 1 << (2 * axis)
			}
		}
		before = len(b.triangles)
		if index+2 == b.n[axis] {
			f := 1 << axis
			b.capFace(i, j, l, &side, [3]int{f, f | u, f | u | v})
			b.capFace(i, j, l, &side, [3]int{f, f | u | v, f | v})
			if len(b.triangles) > before {
				b.faces |= 2 << (2 * axis)
			}
		}
	}
}

// shortest is the length of the shortest side of a cube of the grid.
func (b *builder) shortest(i, j, l int) float64 {
	return min(b.at[0][i+1]-b.at[0][i], b.at[1][j+1]-b.at[1][j], b.at[2][l+1]-b.at[2][l])
}

// holdsTetrahedron reports whether some tetrahedron has every corner in the wall, given the
// corners that are not.
func (b *builder) holdsTetrahedron(outside int) bool {
	for _, corners := range tetrahedra {
		if outside&(1<<corners[0]|1<<corners[1]|1<<corners[2]|1<<corners[3]) == 0 {
			return true
		}
	}
	return false
}

// capFace covers the part of a triangle of the box's face that lies in the wall, a
// convex polygon between the two sheets' crossings of the triangle's edges. The
// corners wind counter-clockwise seen from outside the box.
func (b *builder) capFace(i, j, l int, side *[8]int8, corners [3]int) {
	var storage [6]int
	polygon := storage[:0]
	for v, c := range corners {
		d := corners[(v+1)%3]
		from, to := side[c], side[d]
		if from == 0 {
			polygon = append(polygon, b.corner(i, j, l, c))
		}
		if from == to || b.nodesOnly && from == -to {
			continue
		}
		edge := cutEdge{from: min(c, d), to: max(c, d)}
		if from != 0 {
			polygon = append(polygon, b.crossing(i, j, l, edge, sheetOf(from)))
		}
		if to != 0 {
			polygon = append(polygon, b.crossing(i, j, l, edge, sheetOf(to)))
		}
	}
	for v := 2; v < len(polygon); v++ {
		b.triangles = append(b.triangles, [3]int{polygon[0], polygon[v-1], polygon[v]})
	}
}

// sheetOf is the sheet that bounds the wall toward a side: 0 for g = level and 1 for
// g = −level.
func sheetOf(side int8) int {
	if side > 0 {
		return 0
	}
	return 1
}

// corner is the vertex at a cube's corner.
func (b *builder) corner(i, j, l, c int) int {
	y, id := b.node(i, j, l, c)
	if y.made[id][0] == 0 {
		y.made[id][0] = b.add(r3.NewVec(b.at[0][i+c&1], b.at[1][j+c>>1&1], b.at[2][l+c>>2]))
	}
	return int(y.made[id][0]) - 1
}

// add appends a vertex and returns one more than its index.
func (b *builder) add(p r3.Vec) int32 {
	b.vertices = append(b.vertices, p)
	return int32(len(b.vertices))
}

// crossing is the vertex where a sheet crosses a cube edge whose ends lie on
// different sides of it.
func (b *builder) crossing(i, j, l int, edge cutEdge, sheet int) int {
	y, id := b.node(i, j, l, edge.from)
	made := &y.made[id]
	slot := (edge.to&^edge.from)<<1 | sheet
	if made[slot] != 0 {
		return int(made[slot]) - 1
	}
	far, farID := b.node(i, j, l, edge.to)
	line := edgeLine{b: b, ga: y.field[id], gb: far.field[farID]}
	for axis, at := range [3]int{i, j, l} {
		from, to := at+edge.from>>axis&1, at+edge.to>>axis&1
		line.a[axis], line.b1[axis] = b.at[axis][from], b.at[axis][to]
		line.trig[axis], line.moves[axis] = b.trig[axis][from], from != to
	}
	gap, thick := line.gap(), b.thick/line.length()
	from, to := y.side[id], far.side[farID]
	if from == -to {
		// The edge passes through the whole wall. The second crossing is sought beyond
		// the first, so the two keep their order.
		first, second := sheetOf(from), sheetOf(to)
		t := line.root(0, line.ga, 1, line.gb, float64(from)*b.level)
		t = math.Min(math.Max(t, gap), 1-2*gap)
		made[slot&^1|first] = b.add(line.point(t))
		s := line.root(t, line.value(t), 1, line.gb, float64(to)*b.level)
		s = line.within(t, s, thick)
		s = math.Min(math.Max(s, t+gap), 1-gap)
		made[slot&^1|second] = b.add(line.point(s))
		return int(made[slot]) - 1
	}
	t := line.root(0, line.ga, 1, line.gb, float64(from+to)*b.level)
	if from == 0 {
		t = line.within(0, t, thick)
	} else {
		t = line.within(1, t, thick)
	}
	made[slot] = b.add(line.point(math.Min(math.Max(t, gap), 1-gap)))
	return int(made[slot]) - 1
}

// edgeLine is a grid edge from a to b1 with the field at its ends. The axes it does
// not move along keep the sines and cosines of its first end.
type edgeLine struct {
	b      *builder
	a, b1  [3]float64
	trig   [3]trig
	moves  [3]bool
	ga, gb float64
}

// gap is the least share of the edge between a vertex and an end of the edge, and
// between the two sheets' vertices on it. Over that share the field changes by at most
// a thousandth of the level, so the wall keeps its thickness however thin it is. The
// share is raised to b.apart where that is longer, to hold rounded vertices apart.
func (e *edgeLine) gap() float64 {
	run, longest := 0.0, 0.0
	for axis, moves := range e.moves {
		if moves {
			step := e.b1[axis] - e.a[axis]
			run += step
			longest = max(longest, step)
		}
	}
	return min(minCut, max(1e-3*e.b.level/(e.b.kind.slope()*e.b.k*run), e.b.apart/longest))
}

// length is the edge's length in millimetres.
func (e *edgeLine) length() float64 {
	return r3.NewVec(e.b1[0]-e.a[0], e.b1[1]-e.a[1], e.b1[2]-e.a[2]).Len()
}

// within is where the wall that holds the point at s ends toward t, no more than most from s.
// Where the field at that distance is past either sheet, the wall ends sooner, at that sheet.
func (e *edgeLine) within(s, t, most float64) float64 {
	if math.Abs(t-s) <= most {
		return t
	}
	end := s + math.Copysign(most, t-s)
	g := e.value(end)
	if math.Abs(g) <= e.b.level {
		return end
	}
	return e.root(s, e.value(s), end, g, math.Copysign(e.b.level, g))
}

func (e *edgeLine) along(axis int, t float64) float64 {
	if !e.moves[axis] {
		return e.a[axis]
	}
	return e.a[axis] + (e.b1[axis]-e.a[axis])*t
}

func (e *edgeLine) point(t float64) r3.Vec {
	return r3.NewVec(e.along(0, t), e.along(1, t), e.along(2, t))
}

func (e *edgeLine) value(t float64) float64 {
	at := e.trig
	for axis, moves := range e.moves {
		if moves {
			at[axis] = trigOf(e.b.k * e.along(axis, t))
		}
	}
	return e.b.kind.field(at[0], at[1], at[2])
}

// root is where the field equals target between s and t, whose fields gs and gt lie
// on either side of it, by false position with the Illinois step. It returns a point
// between s and t whatever the field does.
func (e *edgeLine) root(s, gs, t, gt, target float64) float64 {
	fs, ft := gs-target, gt-target
	if ft == 0 {
		return t
	}
	if (fs > 0) == (ft > 0) {
		return s // rounding left the first end on the sheet
	}
	tolerance := max(min(1e-5*e.b.kind.MaxLevel(), 1e-4*e.b.level), 1e-15*e.b.kind.MaxLevel())
	x := s
	for range 60 {
		x = s + (t-s)*(fs/(fs-ft))
		if x == s || x == t {
			break
		}
		fx := e.value(x) - target
		if math.Abs(fx) <= tolerance {
			break
		}
		if (fx > 0) == (ft > 0) {
			fs /= 2
		} else {
			s, fs = t, ft
		}
		t, ft = x, fx
	}
	return x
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
