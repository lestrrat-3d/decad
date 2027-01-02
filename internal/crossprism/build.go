package crossprism

import (
	"context"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// builder puts the body together.
type builder struct {
	Payload
	env         topo.Env
	body        *topo.Body
	layout      *layout
	slabs       []readings
	lifted      prismrecord.Payload
	factor      float64 // how far the placement stretches a length
	swell       float64 // amplified
	du, dv, dw  r3.Vec
	rightHanded bool
	corners     map[int]*topo.Vertex
	faces       map[int]*topo.Face
}

// Build constructs the body of the record.
func Build(ctx context.Context, env topo.Env, p Payload) (*topo.Body, error) {
	l, err := p.layout()
	if err != nil {
		return nil, err
	}
	b := &builder{Payload: p, env: env, layout: l, lifted: p.lift(), swell: p.amplified(),
		du: p.dir(1, 0, 0), dv: p.dir(0, 1, 0), dw: p.dir(0, 0, 1),
		corners: map[int]*topo.Vertex{}, faces: map[int]*topo.Face{}}
	b.factor = b.lifted.LiftFactor()
	b.rightHanded = b.du.Cross(b.dv).Dot(b.dw) > 0
	for k := range p.Slabs {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		r, err := p.readings(k)
		if err != nil {
			return nil, err
		}
		b.slabs = append(b.slabs, r)
	}
	b.body = env.Alloc.NewBody()
	b.body.Solid, b.body.Doc = true, env.Doc
	b.body.Origin = provenance.Ref{Producer: env.Ref, Role: provenance.RoleBody}
	faces, err := b.makeFaces()
	if err != nil {
		return nil, err
	}
	if err := b.makeEdges(); err != nil {
		return nil, err
	}
	shell := env.Alloc.NewFaceShell()
	shell.Faces = faces
	lump := env.Alloc.NewLump()
	lump.Shells = []*topo.FaceShell{shell}
	b.body.Lumps = []*topo.Lump{lump}
	if err := b.measure(faces); err != nil {
		return nil, err
	}
	if err := prismrecord.ChargeMap(b.body, p.Frame, p.Xform); err != nil {
		return nil, err
	}
	if err := topobuild.ValidateAnalyticMeasurements(b.body); err != nil {
		return nil, err
	}
	b.body.Payload = p
	return b.body, nil
}

// place is the world point of (u, v, w) with its bound.
func (b *builder) place(u, v, w Coordinate) (r3.Vec, float64) {
	x, y, z := local(b.Payload, u, v, w)
	scalar := func(c Coordinate) proofbound.BoundedScalar { return proofbound.MeasuredScalar(c.Value, c.Error) }
	return b.lifted.Point(x.Value, y.Value, z.Value), b.lifted.PointBoundWith(b.factor, scalar(x), scalar(y), scalar(z))
}

func (b *builder) vertex(i int) *topo.Vertex {
	v := b.corners[i]
	if v == nil {
		c := b.layout.corners[i]
		level := b.Levels[c.level]
		at, bound := b.place(level.U[c.u], level.V[c.v], level.W)
		v = topobuild.NewVertex(b.env.Alloc, topo.Vertex{Position: at,
			Bound: units.Millimeters(proofbound.AbsSumUpper(bound, proofbound.ProductUpper(b.factor, b.Delta)))})
		b.corners[i] = v
	}
	return v
}

// size encloses the area of a level cell.
func (p Payload) size(c cell) iv {
	l := p.Levels[c.level]
	return l.V[c.gapV+1].iv().Sub(l.V[c.gapV].iv()).Mul(l.U[c.gapU+1].iv().Sub(l.U[c.gapU].iv()))
}

func (b *builder) makeFaces() ([]*topo.Face, error) {
	var roots []int
	area, names := map[int]iv{}, map[int][]int{}
	for i, c := range b.layout.cells {
		root := b.layout.face[i]
		if root == i {
			roots = append(roots, i)
		}
		var of []int
		if c.wall {
			area[root] = area[root].Add(b.slabs[c.slab].area[c.side])
			of = b.Slabs[c.slab][c.side].Faces
		} else {
			area[root] = area[root].Add(b.size(c))
			l := b.Levels[c.level]
			row := l.Above
			if !c.up {
				row = l.Below
			}
			// The material ends at the level because one outline does, or both do.
			if row[lowV] < 0 || c.gapV < row[lowV] || c.gapV >= row[highV] {
				of = append(of, l.FlatV[c.gapV]...)
			}
			if row[lowV] < 0 || c.gapU < row[lowU] || c.gapU >= row[highU] {
				of = append(of, l.FlatU[c.gapU]...)
			}
			if len(of) == 0 {
				return nil, fmt.Errorf(`%w: a level face of this common part has no source`, decaderr.ErrUnsupported)
			}
		}
		for _, n := range of {
			if !slices.Contains(names[root], n) {
				names[root] = append(names[root], n)
			}
		}
	}
	rim := 0.0 // bounds how long a face's outline is, twice over
	for k, s := range b.slabs {
		for i := range 2 {
			for j := range 2 {
				rim = proofbound.AbsSumUpper(rim, s.corner[i][j].Hi)
			}
		}
		for _, l := range []Level{b.Levels[k], b.Levels[k+1]} {
			rim = proofbound.AbsSumUpper(rim, l.V[len(l.V)-1].Value-l.V[0].Value, l.U[len(l.U)-1].Value-l.U[0].Value)
		}
	}
	faces := make([]*topo.Face, 0, len(roots))
	for _, root := range roots {
		c := b.layout.cells[root]
		f := topobuild.NewFace(b.env.Alloc, topo.Face{Body: b.body})
		for _, n := range names[root] {
			f.Origins = append(f.Origins, b.Names[n]...)
		}
		f.Area, f.AreaBound = stateOf(area[root])
		if b.Moved > 0 {
			f.AreaBound = proofbound.AbsSumUpper(f.AreaBound, proofbound.ProductUpper(proofbound.ProductUpper(4, b.swell), rim))
		}
		if err := b.surface(f, c); err != nil {
			return nil, err
		}
		b.faces[root] = f
		faces = append(faces, f)
	}
	return faces, nil
}

// surface sets what f, the face of c, lies on.
func (b *builder) surface(f *topo.Face, c cell) error {
	j := c.level
	if c.wall {
		j = c.slab
	}
	l := b.Levels[j]
	u, v, w := l.U[0], l.V[0], l.W
	var normal, along r3.Vec
	slip := 0.0
	if c.wall {
		s := b.Slabs[c.slab][c.side]
		at := &v
		normal, along = b.dv, b.du
		if c.side >= lowU {
			at, normal, along = &u, b.du, b.dv
		}
		*at, slip = Coordinate{Value: s.At}, s.Error
		if !s.Flat {
			w = Coordinate{Value: s.Mid}
			origin, _ := b.place(u, v, w)
			f.Surface = surfacegeom.Cylinder{Origin: origin, Axis: along, Radius: units.Millimeters(s.Radius)}
			f.Reversed = !s.bulges(c.side)
			return nil
		}
		if c.side == lowV || c.side == lowU {
			normal = normal.Scale(-1)
		}
	} else {
		normal, along, slip = b.dw, b.du, l.W.Error
		if !c.up {
			normal = normal.Scale(-1)
		}
	}
	origin, _ := b.place(u, v, w)
	frame, err := r3.NewFrame(origin, along, normal.Cross(along))
	if err != nil {
		return fmt.Errorf(`%w: a flat face of this common part has no direction`, decaderr.ErrDegenerate)
	}
	f.Surface, f.HasAxialDelta, f.AxialDelta = surfacegeom.Plane{Frame: frame}, true, slip
	return nil
}

func (b *builder) makeEdges() error {
	type dart struct {
		use      topo.CoEdge
		from, to int
	}
	darts := map[int][]dart{}
	for _, s := range b.layout.strands {
		edge := topobuild.NewEdge(b.env.Alloc, topo.Edge{Curve: surfacegeom.Line3{}, Start: b.vertex(s.from), End: b.vertex(s.to)})
		length, curved := iv{}, false
		for _, i := range s.lines {
			e := b.layout.lines[i]
			switch {
			case e.corner:
				length = length.Add(b.slabs[e.slab].corner[e.p-lowV][e.q-lowU])
				curved = curved || !b.Slabs[e.slab][e.p].Flat || !b.Slabs[e.slab][e.q].Flat
			default:
				l := b.Levels[e.level].V
				if e.alongU {
					l = b.Levels[e.level].U
				}
				length = length.Add(l[e.gap+1].iv().Sub(l[e.gap].iv()))
			}
		}
		edge.Length, edge.LengthBound = stateOf(length)
		if b.Moved > 0 {
			edge.LengthBound = proofbound.AbsSumUpper(edge.LengthBound, proofbound.ProductUpper(8*float64(len(s.lines)), b.swell))
		}
		turned := false
		if curved {
			turned = b.curve(edge, s)
		}
		if err := b.convexity(edge, b.layout.lines[s.lines[0]]); err != nil {
			return err
		}
		for k, root := range s.faces {
			f := b.faces[root]
			edge.Faces = append(edge.Faces, f)
			ahead := s.ahead[k] == b.rightHanded
			d := dart{topo.CoEdge{Edge: edge, Forward: ahead != turned}, s.from, s.to}
			if !ahead {
				d.from, d.to = s.to, s.from
			}
			darts[root] = append(darts[root], d)
		}
	}
	for root, open := range darts {
		f := b.faces[root]
		for len(open) != 0 {
			loop := topobuild.NewLoop(b.env.Alloc, topo.Loop{Outer: true, CoEdges: []topo.CoEdge{open[0].use}})
			start, at := open[0].from, open[0].to
			open = open[1:]
			for at != start {
				i := slices.IndexFunc(open, func(d dart) bool { return d.from == at })
				if i < 0 {
					return fmt.Errorf(`%w: an outline of this common part does not close`, decaderr.ErrDegenerate)
				}
				loop.CoEdges, at = append(loop.CoEdges, open[i].use), open[i].to
				open = slices.Delete(open, i, i+1)
			}
			f.Loops = append(f.Loops, loop)
		}
		// The outline of a flat face with a hole is the loop that reaches furthest. A whole tube has two outlines.
		if _, round := f.Surface.(surfacegeom.Cylinder); round || len(f.Loops) < 2 {
			continue
		}
		widest, most := 0, -1.0
		for i, l := range f.Loops {
			if size := loopSize(l); size > most {
				widest, most = i, size
			}
		}
		f.Loops[0], f.Loops[widest] = f.Loops[widest], f.Loops[0]
		for _, l := range f.Loops[1:] {
			l.Outer = false
		}
	}
	return nil
}

// loopSize is the diagonal of the box of a loop's vertices. A lone circle counts by its radius.
func loopSize(l *topo.Loop) float64 {
	low, high := [3]float64{math.Inf(1), math.Inf(1), math.Inf(1)}, [3]float64{math.Inf(-1), math.Inf(-1), math.Inf(-1)}
	for _, c := range l.CoEdges {
		if circle, ok := c.Edge.Curve.(surfacegeom.Circle3); ok {
			return 2 * circle.Radius.Base()
		}
		for i, x := range [3]float64{c.Edge.Start.Position.X, c.Edge.Start.Position.Y, c.Edge.Start.Position.Z} {
			low[i], high[i] = min(low[i], x), max(high[i], x)
		}
	}
	return math.Hypot(math.Hypot(high[0]-low[0], high[1]-low[1]), high[2]-low[2])
}

// curve sets what a round edge lies on, and reports whether it turned the edge's ends over to run with the curve.
func (b *builder) curve(edge *topo.Edge, s strand) bool {
	e := b.layout.lines[s.lines[0]]
	wv, wu := b.Slabs[e.slab][e.p], b.Slabs[e.slab][e.q]
	rising := !s.turned[0]
	turn := func() bool {
		edge.Start, edge.End = edge.End, edge.Start
		return true
	}
	if !wv.Flat && !wu.Flat {
		if wv.Radius != wu.Radius || wv.Mid != wu.Mid {
			edge.Curve = surfacegeom.NURBSCurve{}
			return false
		}
		// Equal circles at one w meet in the plane where both stand equally far from their centers.
		center, _ := b.place(Coordinate{Value: wu.At}, Coordinate{Value: wv.At}, Coordinate{Value: wv.Mid})
		major, ok := b.du.Scale(wu.Sign).Add(b.dv.Scale(wv.Sign)).Normalize()
		if !ok {
			edge.Curve = surfacegeom.NURBSCurve{}
			return false
		}
		edge.Curve = surfacegeom.Ellipse3{Center: center, Axis: major.Cross(b.dw), Major: major,
			SemiMajor: units.Millimeters(wv.Radius * math.Sqrt2), SemiMinor: units.Millimeters(wv.Radius)}
		return !rising && turn()
	}
	// A flat wall cuts the other one's circle across its sweep.
	round, axis := wv, b.dv.Cross(b.dw)
	u, v := Coordinate{Value: wu.At, Error: wu.Error}, Coordinate{Value: wv.At, Error: wv.Error}
	if wv.Flat {
		round, axis = wu, b.du.Cross(b.dw)
	}
	center, bound := b.place(u, v, Coordinate{Value: round.Mid})
	if edge.Start == edge.End {
		edge.Curve = surfacegeom.Circle3{Center: center, Axis: axis, Radius: units.Millimeters(round.Radius)}
	} else {
		edge.Curve = surfacegeom.Arc3{Center: center, Axis: axis, Radius: units.Millimeters(round.Radius)}
	}
	off := proofbound.AbsSumUpper(bound, proofbound.ProductUpper(2*b.factor, b.Delta), proofbound.ProductUpper(4*round.Radius, b.factor-1),
		round.Radius*0x1p-50)
	edge.CurveBound, edge.CurveBounded = off, off < round.Radius/2
	// The circle rises with w on the far side of its center.
	return rising != (round.Sign > 0) && turn()
}

// convexity reads which way the surface turns at a line.
func (b *builder) convexity(edge *topo.Edge, e line) error {
	if e.corner {
		// The slice is a rectangle there, and both walls are smooth.
		edge.Convex = true
		return nil
	}
	l := b.Levels[e.level]
	low := lowV
	if !e.alongU {
		low = lowU
	}
	// Each side of the line, below and above the level: whether the material is there.
	fills := func(row [sides]int, gap int) bool {
		other := lowU + lowV - low
		return row[low] >= 0 && gap >= row[low] && gap < row[low+1] && e.gap >= row[other] && e.gap < row[other+1]
	}
	count := 0
	for _, row := range [][sides]int{l.Below, l.Above} {
		for _, gap := range []int{e.at - 1, e.at} {
			if fills(row, gap) {
				count++
			}
		}
	}
	// A wall's direction up across the line, in its own coordinate and w.
	heading := func(slab, side int, top bool) (float64, float64) {
		w := b.Slabs[slab][side]
		if w.Flat {
			return 0, 1
		}
		level := b.Levels[slab]
		if top {
			level = b.Levels[slab+1]
		}
		x := max(-1, min(1, (level.W.Value-w.Mid)/w.Radius))
		if w.Pole != 0 && top == (w.Pole > 0) {
			x = float64(w.Pole)
		}
		// A level wall still rises by a hair, which tells a wall that folds back from one that runs on.
		return -w.Sign * x, max(math.Sqrt(1-x*x), 0x1p-40)
	}
	side, above := low, false
	var headings [][2]float64
	for k, r := range []struct {
		row  [sides]int
		slab int
	}{{l.Below, e.level - 1}, {l.Above, e.level}} {
		other := lowU + lowV - low
		for s := low; s < low+2; s++ {
			if r.row[low] >= 0 && r.row[s] == e.at && e.gap >= r.row[other] && e.gap < r.row[other+1] {
				x, y := heading(r.slab, s, k == 0)
				headings, side = append(headings, [2]float64{x, y}), s
				above = k == 1
			}
		}
	}
	switch {
	case len(headings) == 2 && count == 2:
		from, to := headings[0], headings[1]
		if side == low { // the outline runs down a low wall
			from, to = [2]float64{-to[0], -to[1]}, [2]float64{-from[0], -from[1]}
		}
		edge.Convex, edge.Tangent = survey2d.TurnsLeft(from[0], from[1], to[0], to[1])
	case len(headings) == 1 && (count == 1 || count == 3):
		// The level side runs off from the line toward the slab's material, or away from it where that is a hollow.
		x, y, run := headings[0][0], headings[0][1], 1.0
		if !above {
			x, y = -x, -y
		}
		if (side == low) != (count == 1) {
			run = -1
		}
		_, edge.Tangent = survey2d.TurnsLeft(-run, 0, x, y)
		edge.Convex = count == 1 && !edge.Tangent
	case len(headings) == 2 && count == 0: // a low and a high wall that end in a ridge, or run on into each other
		_, edge.Tangent = survey2d.TurnsLeft(-headings[0][0], -headings[0][1], headings[1][0], headings[1][1])
		edge.Convex = !edge.Tangent
	default:
		return fmt.Errorf(`%w: the common part touches itself along a line`, decaderr.ErrUnsupported)
	}
	return nil
}

// outlineCharge bounds the volume that lies between the held body and the operands' own common part.
func (p Payload) outlineCharge() float64 {
	total := 0.0
	height := p.Levels[len(p.Levels)-1].W.Value - p.Levels[0].W.Value
	for _, swapped := range []bool{false, true} {
		width, depth := 0.0, 0.0
		for _, l := range p.Levels {
			a, c := l.V, l.U
			if swapped {
				a, c = c, a
			}
			width, depth = max(width, a[len(a)-1].Value-a[0].Value), max(depth, c[len(c)-1].Value-c[0].Value)
		}
		// Each wall runs one way in both coordinates.
		perimeter := proofbound.ProductUpper(2*float64(len(p.Levels)), proofbound.AbsSumUpper(width, height))
		total = proofbound.AbsSumUpper(total,
			proofbound.ProductUpper(proofbound.SectionDisplacementArea(p.Moved, 4*len(p.Levels), perimeter), proofbound.AbsSumUpper(depth, p.Moved)))
	}
	return total
}

func (b *builder) measure(faces []*topo.Face) error {
	var sum readings
	for _, s := range b.slabs {
		sum.volume, sum.u, sum.v, sum.w = sum.volume.Add(s.volume), sum.u.Add(s.u), sum.v.Add(s.v), sum.w.Add(s.w)
	}
	charge := b.outlineCharge()
	value, bound := stateOf(sum.volume)
	bound = proofbound.AbsSumUpper(bound, charge)
	if !(value > bound) {
		return fmt.Errorf(`%w: this evaluator cannot prove the common part encloses a positive volume`, decaderr.ErrUnsupported)
	}
	b.body.Volume = measurement.Measurement{Value: units.CubicMillimeters(value), Exactness: measurement.ExactnessOf(bound), Bound: units.CubicMillimeters(bound)}
	area := proofbound.MeasuredScalar(0, 0)
	for _, f := range faces {
		area = proofbound.BoundedAdd(area, proofbound.MeasuredScalar(f.Area, f.AreaBound))
	}
	b.body.Area = measurement.Measurement{Value: units.SquareMillimeters(area.Value), Exactness: measurement.ExactnessOf(area.Bound), Bound: units.SquareMillimeters(area.Bound)}
	reach := b.reach()
	shift := proofbound.ProductUpper(charge, proofbound.DivUpper(2*reach, value-bound))
	var c [3]Coordinate
	for i, moment := range []iv{sum.u, sum.v, sum.w} {
		at, ok := moment.Div(sum.volume)
		if !ok {
			return fmt.Errorf(`%w: this common part has no proven centroid`, decaderr.ErrUnsupported)
		}
		c[i].Value, c[i].Error = stateOf(at)
		c[i].Error = proofbound.AbsSumUpper(c[i].Error, shift)
	}
	at, off := b.place(c[0], c[1], c[2])
	b.body.Centroid = measurement.VecMeasurement{Value: at, Exactness: measurement.ExactnessOf(off), Bound: units.Millimeters(off)}
	var low, high [3]float64
	most := 0.0
	for i, axis := range []r3.Vec{r3.NewVec(1, 0, 0), r3.NewVec(0, 1, 0), r3.NewVec(0, 0, 1)} {
		l, h, off, err := b.extent(axis)
		if err != nil {
			return err
		}
		low[i], high[i], most = l, h, max(most, off)
	}
	b.body.Bounds = measurement.Box{Min: r3.NewVec(low[0], low[1], low[2]), Max: r3.NewVec(high[0], high[1], high[2]),
		Exactness: measurement.ExactnessOf(most), Bound: units.Millimeters(most)}
	return nil
}

// ExtentAlong is the through-all stop's reading of the body.
func (p Payload) ExtentAlong(g r3.Vec) (float64, float64, float64, error) {
	b := &builder{Payload: p, lifted: p.lift()}
	b.factor = b.lifted.LiftFactor()
	return b.extent(g)
}

func (b *builder) extent(g r3.Vec) (low, high, bound float64, err error) {
	high, up, err := b.furthest(g)
	if err != nil {
		return 0, 0, 0, err
	}
	low, down, err := b.furthest(g.Scale(-1))
	return -low, high, max(up, down), err
}

// furthest is how far the body reaches along g. Along one axis of the record every wall is furthest at a level. Along any
// other direction a slab's corner may turn inside the slab, where the rate of its height along g is zero.
func (b *builder) furthest(g r3.Vec) (float64, float64, error) {
	du, dv, dw := b.dir(1, 0, 0).Dot(g), b.dir(0, 1, 0).Dot(g), b.dir(0, 0, 1).Dot(g)
	q, p := lowU, lowV
	if du > 0 {
		q = highU
	}
	if dv > 0 {
		p = highV
	}
	best, off := math.Inf(-1), 0.0
	meet := func(u, v, w Coordinate, slack float64) {
		at, bound := b.place(u, v, w)
		if h := at.Dot(g); h > best {
			best = h
		}
		off = max(off, proofbound.AbsSumUpper(bound, slack))
	}
	for j, l := range b.Levels {
		for _, row := range [][sides]int{l.Below, l.Above} {
			if row[p] >= 0 {
				meet(l.U[row[q]], l.V[row[p]], l.W, 0)
			}
		}
		if j == len(b.Slabs) {
			break
		}
		s := b.Slabs[j]
		if s[p].Flat && s[q].Flat || du == 0 && dw == 0 || dv == 0 && dw == 0 || du == 0 && dv == 0 {
			continue
		}
		which := []int{p, q}
		at := b.slabAt(j, which...)
		rate := func(t iv) (reading, iv, bool) {
			r, ok := at.read(intervaljet.SeriesVar(t), which...)
			if !ok {
				return r, iv{}, false
			}
			d := r.rate[0].Mul(pt(dw))
			for i, k := range [2]float64{dv, du} {
				if !s[which[i]].Flat {
					d = d.Add(r.drift[which[i]][0].Mul(pt(k)))
				}
			}
			return r, d, true
		}
		tiny := b.reach() * 0x1p-44
		open := []iv{{Lo: 0, Hi: 1}}
		for cells := 0; len(open) != 0; cells++ {
			if cells > mostCells {
				return 0, 0, fmt.Errorf(`%w: the box of this common part is not proven`, decaderr.ErrUnsupported)
			}
			t := open[len(open)-1]
			open = open[:len(open)-1]
			_, d, ok := rate(t)
			if ok && (d.Lo > 0 || d.Hi < 0) {
				continue
			}
			middle, width := t.Lo+(t.Hi-t.Lo)/2, t.Hi-t.Lo
			if !ok || !(d.Abs()*width <= tiny) {
				open = append(open, iv{Lo: t.Lo, Hi: middle}, iv{Lo: middle, Hi: t.Hi})
				continue
			}
			r, _, ok := rate(pt(middle))
			if !ok {
				return 0, 0, fmt.Errorf(`%w: the box of this common part is not proven`, decaderr.ErrUnsupported)
			}
			meet(markIn(r.at[q][0]).held(), markIn(r.at[p][0]).held(), markIn(r.w[0]).held(), intervaljet.Up(d.Abs()*width))
		}
	}
	return best, proofbound.AbsSumUpper(off, proofbound.ProductUpper(2*b.factor, b.Delta)), nil
}
