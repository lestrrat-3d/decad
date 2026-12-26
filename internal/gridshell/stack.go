package gridshell

import (
	"cmp"
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/orthoshell"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/stackedunion"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// maxLevels bounds the levels of a stack, since each layer reads a slice of the grid.
const maxLevels = 32

// stack is the solid read along one world axis: layers[k] lists the loops of its
// section between levels[k] and levels[k+1].
type stack struct {
	axis   int
	down   bool // the levels run against the axis
	levels []float64
	loops  [][]sectionrecord.Point2 // counter-clockwise, each once
	layers [][]layerLoop
	holed  bool // some layer has a hole
}

// layerLoop is one loop of a layer, an index into stack.loops.
type layerLoop struct {
	loop int
	hole bool
}

// flipped is the same solid read against the axis. The section's two axes change
// places, so the frame stays right-handed.
func (s stack) flipped() stack {
	out := stack{axis: s.axis, down: !s.down, holed: s.holed, layers: slices.Clone(s.layers)}
	slices.Reverse(out.layers)
	for _, level := range slices.Backward(s.levels) {
		out.levels = append(out.levels, 0-level)
	}
	for _, loop := range s.loops {
		mirrored := make([]sectionrecord.Point2, len(loop))
		for i, p := range loop {
			mirrored[len(loop)-1-i] = sectionrecord.Point2{U: p.V, V: p.U}
		}
		out.loops = append(out.loops, mirrored)
	}
	return out
}

func coordinate(v r3.Vec, axis int) float64 { return [3]float64{v.X, v.Y, v.Z}[axis] }

// readStack reads the sections of an orthogonal solid along axis, from grid, the
// solid's own. Neighbouring layers of one section are one layer. It stops with
// ok=false where ctx is done.
func readStack(ctx context.Context, grid *orthoshell.Sections, verts []r3.Vec, tris [][3]int, axis int) (stack, bool) {
	s := stack{axis: axis}
	seen := map[float64]struct{}{}
	var levels []float64
	for _, t := range tris {
		c := coordinate(verts[t[0]], axis)
		if coordinate(verts[t[1]], axis) != c || coordinate(verts[t[2]], axis) != c {
			continue
		}
		if _, ok := seen[c]; ok {
			continue
		}
		if len(levels) == maxLevels {
			return stack{}, false
		}
		seen[c] = struct{}{}
		levels = append(levels, c)
	}
	if len(levels) < 2 {
		return stack{}, false
	}
	slices.Sort(levels)
	segments := 0
	for k := range len(levels) - 1 {
		if ctx.Err() != nil {
			return stack{}, false
		}
		mid := levels[k] + (levels[k+1]-levels[k])/2
		loops, err := grid.Loops(axis, mid, (axis+1)%3, (axis+2)%3)
		if err != nil {
			return stack{}, false
		}
		layer := make([]layerLoop, 0, len(loops))
		for _, loop := range loops {
			points, hole := counterClockwise(loop)
			s.holed = s.holed || hole
			segments += len(points)
			layer = append(layer, layerLoop{loop: s.loopIndex(points), hole: hole})
		}
		if segments > stackedunion.MaxManySegments {
			return stack{}, false
		}
		slices.SortFunc(layer, func(a, b layerLoop) int { return cmp.Compare(a.loop, b.loop) })
		if n := len(s.layers); n > 0 && slices.Equal(s.layers[n-1], layer) {
			continue // the level is a step of no section
		}
		s.levels = append(s.levels, levels[k])
		s.layers = append(s.layers, layer)
	}
	s.levels = append(s.levels, levels[len(levels)-1])
	return s, true
}

// counterClockwise returns the loop's corners counter-clockwise from its lowest,
// then leftmost, one, and whether the loop ran clockwise, as a hole does.
func counterClockwise(loop [][2]float64) ([]sectionrecord.Point2, bool) {
	points := make([]sectionrecord.Point2, len(loop))
	first := 0
	for i, p := range loop {
		points[i] = sectionrecord.Point2{U: p[0], V: p[1]}
		if low := points[first]; p[1] < low.V || p[1] == low.V && p[0] < low.U {
			first = i
		}
	}
	// The lowest, leftmost corner of a rectilinear loop is a convex one. The loop
	// leaves it along +u when it runs counter-clockwise.
	hole := points[(first+1)%len(points)].V != points[first].V
	points = append(points[first:len(points):len(points)], points[:first]...)
	if hole {
		slices.Reverse(points[1:])
	}
	return points, hole
}

func (s *stack) loopIndex(points []sectionrecord.Point2) int {
	for i, loop := range s.loops {
		if slices.Equal(loop, points) {
			return i
		}
	}
	s.loops = append(s.loops, points)
	return len(s.loops) - 1
}

// record states the stack as a prism, a stacked prism or a BRep. ok=false is a
// silent miss, and only cancellation returns an error.
func (s stack) record(ctx context.Context) (topo.Payload, bool, error) {
	frame, err := s.frame()
	if err != nil {
		return nil, false, nil //nolint:nilerr // no frame leaves the body to the grid walls
	}
	if sp, ok := s.pocketed(ctx, frame); ok || ctx.Err() != nil {
		return sp, ok, ctx.Err()
	}
	sections := make([]stackedunion.Section, len(s.loops))
	reach := make([][]int, len(s.layers))
	for i, loop := range s.loops {
		sections[i] = momentinput.Profile{Outer: lineLoop(loop)}
	}
	for k, layer := range s.layers {
		for _, l := range layer {
			reach[k] = append(reach[k], l.loop)
		}
	}
	slabs := make([]stackedrecord.Slab, len(s.layers))
	for k := range slabs {
		slabs[k] = stackedrecord.Slab{Z0: s.levels[k], Z1: s.levels[k+1]}
	}
	levels, ok := stackedrecord.UnionLevelsOfSlabs(slabs)
	if !ok || len(levels) != len(s.levels) {
		return nil, false, nil
	}
	var solid stackedunion.Solid
	if s.holed {
		// The loops of a section do not cross, so a point is in the material when
		// it lies in an odd number of them.
		solid = func(k int, in func(section int) bool) bool {
			inside := false
			for _, loop := range reach[k] {
				inside = inside != in(loop)
			}
			return inside
		}
	}
	return stackedunion.Many(ctx, proofbound.NewWorkBudget(ctx),
		prismrecord.Payload{Frame: frame, Xform: r3.Identity()}, sections, nil, levels, reach, solid, nil, false)
}

// frame is the world frame of the stack's sections, its normal along the levels.
func (s stack) frame() (r3.Frame, error) {
	unit := func(axis int) r3.Vec {
		c := [3]float64{}
		c[axis] = 1
		return r3.NewVec(c[0], c[1], c[2])
	}
	u, v := unit((s.axis+1)%3), unit((s.axis+2)%3)
	if s.down {
		u, v = v, u
	}
	return r3.NewFrame(r3.NewVec(0, 0, 0), u, v)
}

func lineLoop(points []sectionrecord.Point2) sectionrecord.LoopRecord {
	segments := make([]sectionrecord.CurveSegment, len(points))
	for i, p := range points {
		segments[i] = sectionrecord.LineSeg{Start: p, End: points[(i+1)%len(points)], TStart: 0, TEnd: 1}
	}
	return sectionrecord.LoopRecord{Segments: segments}
}

// pocketed states the solid as a stacked prism where every layer is one region
// with the same outline and some layer has a hole, as a plate with pockets has:
// stackedunion.Many states such a stack as a BRep, which the blind-pocket shell
// does not read. Derive proves the interfaces and Falsify checks them.
func (s stack) pocketed(ctx context.Context, frame r3.Frame) (stackedrecord.Payload, bool) {
	if !s.holed || len(s.layers) < 2 {
		return stackedrecord.Payload{}, false
	}
	sp := stackedrecord.Payload{Frame: frame, Xform: r3.Identity()}
	outline := -1
	for k, layer := range s.layers {
		var region momentinput.Profile
		outers := 0
		for _, l := range layer {
			if l.hole {
				points := slices.Clone(s.loops[l.loop])
				slices.Reverse(points)
				region.Holes = append(region.Holes, lineLoop(points))
				continue
			}
			if outline < 0 {
				outline = l.loop
			}
			if l.loop != outline {
				return stackedrecord.Payload{}, false
			}
			outers++
			region.Outer = lineLoop(s.loops[l.loop])
		}
		if outers != 1 {
			return stackedrecord.Payload{}, false
		}
		sp.Slabs = append(sp.Slabs, stackedrecord.Slab{Regions: []momentinput.Profile{region}, Z0: s.levels[k], Z1: s.levels[k+1]})
	}
	interfaces, err := stackedrecord.Derive(ctx, sp.Slabs, nil)
	if err != nil {
		return stackedrecord.Payload{}, false
	}
	sp.Interfaces = interfaces
	if stackedrecord.Falsify(ctx, stackedrecord.Record{Slabs: sp.Slabs, Interfaces: interfaces}) != nil {
		return stackedrecord.Payload{}, false
	}
	return sp, true
}

// planarFace is a face of a built stack: the plane it lies in and its loops, in
// the coordinates of the two axes after its own.
type planarFace struct {
	face  *topo.Face
	axis  int
	level float64
	loops [][][2]float64
}

// matchFaces returns the faces of body that the marked triangles cover. body and
// the mesh are the same solid, but may part a flat region into faces differently:
// a triangle may reach across an edge between two faces of one plane. No triangle
// leaves a region of faces joined by such edges (flatRegions), so marks are
// judged region by region. ok=false says that a triangle lies on no face, that a
// region holds marked and unmarked triangles or none, or that an edge does not
// join two faces.
func matchFaces(body *topo.Body, verts []r3.Vec, tris [][3]int, marked []bool) ([]*topo.Face, bool) {
	var faces []*planarFace
	for _, lump := range body.ReadLumps() {
		for _, shell := range lump.Shells {
			for _, face := range shell.Faces {
				f, ok := readPlanarFace(face)
				if !ok {
					return nil, false
				}
				faces = append(faces, f)
			}
		}
	}
	region, ok := flatRegions(faces)
	if !ok {
		return nil, false
	}
	marks := make([][2]int, len(faces))
	for i, t := range tris {
		a, b, c := verts[t[0]], verts[t[1]], verts[t[2]]
		axis := squareAxis(a, b, c)
		if axis < 0 {
			return nil, false
		}
		u, v := (axis+1)%3, (axis+2)%3
		centroid := [2]float64{
			coordinate(a, u)/3 + coordinate(b, u)/3 + coordinate(c, u)/3,
			coordinate(a, v)/3 + coordinate(b, v)/3 + coordinate(c, v)/3,
		}
		at := slices.IndexFunc(faces, func(f *planarFace) bool {
			return f.axis == axis && f.level == coordinate(a, axis) && f.holds(centroid)
		})
		if at < 0 {
			return nil, false
		}
		side := 0
		if marked[i] {
			side = 1
		}
		marks[region[at]][side]++
	}
	var out []*topo.Face
	for i, f := range faces {
		m := marks[region[i]]
		if m[0] > 0 == (m[1] > 0) {
			return nil, false
		}
		if m[1] > 0 {
			out = append(out, f.face)
		}
	}
	return out, true
}

// flatRegions names for each face one face of its region: the faces of its plane
// that edges join it to. ok=false says that an edge does not lie between two of
// the faces.
func flatRegions(faces []*planarFace) ([]int, bool) {
	index := make(map[*topo.Face]int, len(faces))
	region := make([]int, len(faces))
	for i, f := range faces {
		index[f.face], region[i] = i, i
	}
	root := func(i int) int {
		for region[i] != i {
			region[i] = region[region[i]]
			i = region[i]
		}
		return i
	}
	for i, f := range faces {
		for _, loop := range f.face.Loops {
			for _, use := range loop.CoEdges {
				if len(use.Edge.Faces) != 2 {
					return nil, false
				}
				for _, other := range use.Edge.Faces {
					j, ok := index[other]
					if !ok {
						return nil, false
					}
					if faces[j].axis == f.axis && faces[j].level == f.level {
						region[root(j)] = root(i)
					}
				}
			}
		}
	}
	for i := range region {
		region[i] = root(i)
	}
	return region, true
}

// squareAxis is the axis every point has one coordinate on, or -1.
func squareAxis(points ...r3.Vec) int {
	at := -1
	for axis := range 3 {
		level := coordinate(points[0], axis)
		if !slices.ContainsFunc(points, func(p r3.Vec) bool { return coordinate(p, axis) != level }) {
			if at >= 0 {
				return -1
			}
			at = axis
		}
	}
	return at
}

func readPlanarFace(face *topo.Face) (*planarFace, bool) {
	var all []r3.Vec
	var ends []int
	for _, loop := range face.Loops {
		for _, use := range loop.CoEdges {
			v := use.Edge.Start
			if !use.Forward {
				v = use.Edge.End
			}
			if v == nil {
				return nil, false
			}
			all = append(all, v.Position)
		}
		ends = append(ends, len(all))
	}
	if len(all) == 0 {
		return nil, false
	}
	axis := squareAxis(all...)
	if axis < 0 {
		return nil, false
	}
	f := &planarFace{face: face, axis: axis, level: coordinate(all[0], axis)}
	from := 0
	for _, to := range ends {
		loop := make([][2]float64, 0, to-from)
		for _, p := range all[from:to] {
			loop = append(loop, [2]float64{coordinate(p, (axis+1)%3), coordinate(p, (axis+2)%3)})
		}
		f.loops, from = append(f.loops, loop), to
	}
	return f, true
}

// holds reports whether p lies inside the face, by counting the sides a ray to +u
// crosses. Every side of the face squares to an axis.
func (f *planarFace) holds(p [2]float64) bool {
	in := false
	for _, loop := range f.loops {
		for i, a := range loop {
			b := loop[(i+1)%len(loop)]
			if math.Min(a[1], b[1]) <= p[1] && p[1] < math.Max(a[1], b[1]) && p[0] < a[0] {
				in = !in
			}
		}
	}
	return in
}
