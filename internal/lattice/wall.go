package lattice

import (
	"context"
	"math"

	"github.com/lestrrat-3d/r3"
)

// wallMesh is the mesh of [Surface] on the grid whose nodes have the coordinates at along each
// axis, the first and last of them on the box's faces. The sheets g = level and g = −level are
// each cut by marching tetrahedra, and the part of each box face between them is capped, so the
// mesh is closed. It has no triangles when the grid does not meet the wall.
func wallMesh(ctx context.Context, kind Kind, at [3][]float64, cell, level float64) (vertices []r3.Vec, triangles [][3]int, err error) {
	b := &wallBuilder{kind: kind, k: 2 * math.Pi / cell, level: level, at: at}
	for axis, coordinates := range at {
		b.n[axis] = len(coordinates)
		b.trig[axis] = make([]trig, len(coordinates))
		for i, p := range coordinates {
			b.trig[axis][i] = trigAt(b.k * p)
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
			return nil, nil, err
		}
		b.sample(l + 1)
		for j := 0; j+1 < n[1]; j++ {
			for i := 0; i+1 < n[0]; i++ {
				b.cube(i, j, l)
			}
			if len(b.triangles) > maxWallTriangles {
				return nil, nil, errWallTriangles
			}
		}
	}
	return b.vertices, b.triangles, nil
}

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

// wallBuilder collects the mesh: one vertex for each crossing of a grid edge and a
// sheet, and one for each node of a box face in the wall, shared by every triangle
// that meets it.
type wallBuilder struct {
	kind      Kind
	k, level  float64
	apart     float64 // 64 roundings of the box's largest coordinate, in millimetres
	thick     float64 // the most wall along a grid edge, in millimetres; infinite where nothing bounds it
	n         [3]int
	at        [3][]float64
	trig      [3][]trig
	layers    [2]layer // the layers l and l + 1 of the row being cut, by l's parity
	vertices  []r3.Vec
	triangles [][3]int
}

// sample fills the layer l of nodes.
func (b *wallBuilder) sample(l int) {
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
func (b *wallBuilder) node(i, j, l, c int) (*layer, int) {
	return &b.layers[(l+c>>2)&1], (j+c>>1&1)*b.n[0] + i + c&1
}

// cube cuts one cube of the grid by both sheets and caps the wall on the faces it
// has on the box.
func (b *wallBuilder) cube(i, j, l int) {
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
	if side[7] == 0 && b.thick < b.shortest(i, j, l) && b.holdsTetrahedron(above|below) {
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
	if above|below != 0 {
		for t, corners := range tetrahedra {
			for sheet, beyond := range [2]int{above, below} {
				set := 0
				for v, c := range corners {
					set |= beyond >> c & 1 << v
				}
				for _, face := range sheetCuts[t][set] {
					var triangle [3]int
					for v, edge := range face {
						triangle[v] = b.crossing(i, j, l, edge, sheet)
					}
					b.triangles = append(b.triangles, triangle)
				}
			}
		}
	}
	for axis, index := range [3]int{i, j, l} {
		u, v := 1<<((axis+1)%3), 1<<((axis+2)%3)
		if index == 0 {
			b.capFace(i, j, l, &side, [3]int{0, u | v, u})
			b.capFace(i, j, l, &side, [3]int{0, v, u | v})
		}
		if index+2 == b.n[axis] {
			f := 1 << axis
			b.capFace(i, j, l, &side, [3]int{f, f | u, f | u | v})
			b.capFace(i, j, l, &side, [3]int{f, f | u | v, f | v})
		}
	}
}

// shortest is the length of the shortest side of a cube of the grid.
func (b *wallBuilder) shortest(i, j, l int) float64 {
	return min(b.at[0][i+1]-b.at[0][i], b.at[1][j+1]-b.at[1][j], b.at[2][l+1]-b.at[2][l])
}

// holdsTetrahedron reports whether some tetrahedron has every corner in the wall, given the
// corners that are not.
func (b *wallBuilder) holdsTetrahedron(outside int) bool {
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
func (b *wallBuilder) capFace(i, j, l int, side *[8]int8, corners [3]int) {
	var storage [6]int
	polygon := storage[:0]
	for v, c := range corners {
		d := corners[(v+1)%3]
		from, to := side[c], side[d]
		if from == 0 {
			polygon = append(polygon, b.corner(i, j, l, c))
		}
		if from == to {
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
func (b *wallBuilder) corner(i, j, l, c int) int {
	y, id := b.node(i, j, l, c)
	if y.made[id][0] == 0 {
		y.made[id][0] = b.add(r3.NewVec(b.at[0][i+c&1], b.at[1][j+c>>1&1], b.at[2][l+c>>2]))
	}
	return int(y.made[id][0]) - 1
}

// add appends a vertex and returns one more than its index.
func (b *wallBuilder) add(p r3.Vec) int32 {
	b.vertices = append(b.vertices, p)
	return int32(len(b.vertices))
}

// crossing is the vertex where a sheet crosses a cube edge whose ends lie on
// different sides of it.
func (b *wallBuilder) crossing(i, j, l int, edge cutEdge, sheet int) int {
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
	b      *wallBuilder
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
