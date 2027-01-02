package flatshaft

import (
	"context"
	"fmt"
	"math"

	"github.com/lestrrat-3d/units"

	"github.com/lestrrat-3d/decad/internal/boredshaft"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// dart is an edge as one face walks it.
type dart struct {
	topo.CoEdge
	from, to *topo.Vertex
}

// builder makes the topology of one record.
type builder struct {
	*Layout
	env   topo.Env
	body  *topo.Body
	faces []*topo.Face
	added []*topo.Face
	at    []*topo.Vertex
	darts map[*topo.Face][]dart
	// order lists the faces of darts as they were first met.
	order []*topo.Face
	// cut holds the rims that are no whole circles any more.
	cut map[*topo.Edge]bool
	// back reports that the shaft's faces walk their loops with the material on the other side than an Edge's faces do. Which
	// way they go depends on the sense of the recorded turn.
	back bool
}

// Build creates the shaft's topology with its flats, and states volume, area and centroid from the shaft's own less what the
// flats take. It builds no mesh.
func Build(ctx context.Context, env topo.Env, p Payload) (*topo.Body, error) {
	l := p.proven
	if l == nil {
		var ok bool
		if l, ok = p.layout(); !ok {
			return nil, errMiss
		}
	}
	body, err := p.Shaft.Placed(ctx, env, p.Shaft.Xform)
	if err != nil {
		return nil, err
	}
	b := &builder{Layout: l, env: env, body: body, faces: topobuild.Faces(body), darts: map[*topo.Face][]dart{}, cut: map[*topo.Edge]bool{}}
	if len(body.Lumps) != 1 || len(body.Lumps[0].Shells) != 1 || len(b.faces) != len(p.shaft) || !b.find() {
		return nil, errMiss
	}
	for i, f := range b.faces {
		was := p.shaft[i]
		if f.Surface != was.surface {
			return nil, errMiss
		}
		f.Origins, f.Upstream = was.origins, was.upstream
	}
	for _, n := range l.News {
		b.add(p.Tools[n.Flat].faces[n.role], n.area)
	}
	for _, c := range l.Corners {
		held, bound := l.Frame.World(l.At(c))
		b.at = append(b.at, topobuild.NewVertex(env.Alloc, topo.Vertex{Position: held, Bound: units.Millimeters(bound)}))
	}
	for _, e := range l.Edges {
		if !b.edge(e) {
			return nil, errMiss
		}
	}
	if !b.loops() {
		return nil, errMiss
	}
	shell := body.Lumps[0].Shells[0]
	shell.Faces = append(shell.Faces, b.added...)
	if !b.measure() {
		return nil, errMiss
	}
	prisms := []prismrecord.Payload{l.shaft.prism}
	for _, t := range p.Tools {
		prisms = append(prisms, t.Prism)
	}
	if err := boredshaft.ChargeMap(body, prisms); err != nil {
		return nil, err
	}
	p.proven = l
	body.Payload = p
	if err := topobuild.ValidateAnalyticMeasurements(body); err != nil {
		return nil, err
	}
	return body, ctx.Err()
}

// find names the shaft's face of each wall and ring that a flat can meet.
func (b *builder) find() bool {
	roles := map[string]int{}
	for i, f := range b.faces {
		for _, o := range f.Origins {
			roles[o.Role] = i
		}
	}
	taken := map[int]bool{}
	face := func(loop, seg int) int {
		i, ok := roles[fmt.Sprintf("side(%d,%d)", loop, seg)]
		if !ok || taken[i] {
			return -1
		}
		taken[i] = true
		return i
	}
	for i := range b.Walls {
		w := &b.Walls[i]
		w.Face = face(w.Loop, w.Seg)
	}
	for i := range b.Rings {
		r := &b.Rings[i]
		r.Face = face(r.Loop, r.Seg)
	}
	for _, e := range b.Edges {
		for _, f := range [2]Face{e.Left, e.Right} {
			if f.Kind == OnWall && b.Walls[f.Index].Face < 0 || f.Kind == OnRing && b.Rings[f.Index].Face < 0 {
				return false
			}
		}
	}
	// A wall's lower rim is walked about the axis the way its height grows, or the other way.
	for _, w := range b.Walls {
		if w.Face < 0 {
			continue
		}
		for _, l := range b.faces[w.Face].Loops {
			c := l.CoEdges[0]
			circle, ok := c.Edge.Curve.(surfacegeom.Circle3)
			if !ok || len(l.CoEdges) != 1 {
				return false
			}
			z := b.Frame.Held(c.Edge.Start.Position).Z
			lower := math.Abs(z-mid(w.Ends[0])) < math.Abs(z-mid(w.Ends[1]))
			about := c.Forward == (circle.Axis.Dot(b.Frame.Axis(2)) > 0)
			b.back = about != lower
			return true
		}
	}
	return false
}

func (b *builder) face(f Face) *topo.Face {
	switch f.Kind {
	case OnWall:
		return b.faces[b.Walls[f.Index].Face]
	case OnRing:
		return b.faces[b.Rings[f.Index].Face]
	}
	return b.added[f.Index]
}

// add makes the face that a flat takes from its tool, whose material lay on the other side of it.
func (b *builder) add(from plane, area iv) {
	held, bound := boredshaft.State(area)
	b.added = append(b.added, topobuild.NewFace(b.env.Alloc, topo.Face{Surface: from.surface, Reversed: !from.reversed,
		NormalRecord: from.normal, TruePlane: from.truth, CapRecord: from.cap, AxialDelta: from.delta, HasAxialDelta: from.hasDelta,
		Origins: from.origins, Upstream: from.upstream, Area: held, AreaBound: bound, Body: b.body}))
}

// edge makes e, or cuts the shaft's own rim where e is what is left of one.
func (b *builder) edge(e Edge) bool {
	left, right := b.face(e.Left), b.face(e.Right)
	from, to := b.at[e.From], b.at[e.To]
	a := b.Corners[e.From]
	node := topo.Edge{Curve: surfacegeom.Line3{}, Start: from, End: to, Convex: e.Convex, Faces: []*topo.Face{left, right}}
	forward := true
	var length iv
	switch e.Kind {
	case Rim:
		return b.rim(e)
	case Straight:
		c := b.Corners[e.To]
		if a.Right == c.Right {
			length = a.Half.Sub(c.Half)
			if length.Hi < 0 {
				length = length.Neg()
			}
		} else {
			length = a.Half.Add(c.Half)
		}
	case Arc:
		turn, _ := angle(a.Radius, a.Off)
		length = a.Radius.Mul(turn).Mul(pt(2))
		// The arc goes counterclockwise about the axis from the corner on the left.
		if a.Right {
			node.Start, node.End, forward = to, from, false
		}
		center, off := b.Frame.World([3]iv{{}, {}, a.Z})
		node.Curve = surfacegeom.Arc3{Center: center, Axis: b.Frame.Axis(2), Radius: units.Millimeters(mid(a.Radius))}
		node.CurveBound, node.CurveBounded = intervaljet.Up(off+a.Radius.Width()+2*b.Frame.Pad), true
	case Rail:
		p := e.Piece
		var ok bool
		if p.Round.Slope == (iv{}) && p.Off.Slope == (iv{}) {
			length = p.Ends[1].Sub(p.Ends[0])
		} else if length, ok = p.rail(); !ok {
			return false
		}
		if e.Over {
			length = length.Mul(pt(2))
		}
		if p.Round.Slope != (iv{}) {
			node.Curve = surfacegeom.NURBSCurve{}
		} else if p.Off.Slope != (iv{}) {
			curve, ok := b.ellipse(e)
			if !ok {
				return false
			}
			node.Curve = curve
			// The ellipse runs the way the angle about the shaft's axis grows. On the right the angle falls as the side
			// moves away from the axis.
			grows := e.Over && !a.Right
			if !e.Over {
				grows = (mid(a.Z) < mid(b.Corners[e.To].Z)) == ((p.Off.Slope.Lo > 0) != a.Right)
			}
			if !grows {
				node.Start, node.End, forward = to, from, false
			}
		}
	}
	if !(length.Lo > 0) {
		return false
	}
	node.Length, node.LengthBound = boredshaft.State(length)
	edge := topobuild.NewEdge(b.env.Alloc, node)
	if b.back {
		left, right = right, left
	}
	b.walk(left, dart{topo.CoEdge{Edge: edge, Forward: forward}, from, to})
	b.walk(right, dart{topo.CoEdge{Edge: edge, Forward: !forward}, to, from})
	return true
}

func (b *builder) walk(f *topo.Face, d dart) {
	if _, met := b.darts[f]; !met {
		b.order = append(b.order, f)
	}
	b.darts[f] = append(b.darts[f], d)
}

// ellipse is where the slanted side of e's flat cuts the cylinder of its wall. Its major axis points away from the shaft's
// axis, and it runs the way the angle about that axis grows.
func (b *builder) ellipse(e Edge) (surfacegeom.Ellipse3, bool) {
	p := e.Piece
	rise, ok := pt(1).Div(p.Off.Slope) // the height gained for each millimetre away from the axis
	if !ok {
		return surfacegeom.Ellipse3{}, false
	}
	radius := p.Round.At
	center, _ := b.Frame.World([3]iv{{}, {}, p.Off.From.Sub(p.Off.At.Mul(rise))})
	out, side := b.Dir(e.Flat)
	x, y, z := b.Frame.Axis(0), b.Frame.Axis(1), b.Frame.Axis(2)
	major, ok := x.Scale(mid(out[0])).Add(y.Scale(mid(out[1]))).Add(z.Scale(mid(rise))).Normalize()
	if !ok {
		return surfacegeom.Ellipse3{}, false
	}
	axis, ok := major.Cross(x.Scale(mid(side[0])).Add(y.Scale(mid(side[1])))).Normalize()
	long, okLong := pt(1).Add(rise.Sq()).Sqrt()
	return surfacegeom.Ellipse3{Center: center, Axis: axis, Major: major, SemiMajor: units.Millimeters(mid(radius.Mul(long))),
		SemiMinor: units.Millimeters(mid(radius))}, ok && okLong
}

// rim leaves of a whole circle of the shaft what lies between the two corners of a flat, on the far side of the axis.
func (b *builder) rim(e Edge) bool {
	a := b.Corners[e.From]
	height := mid(a.Z)
	var edge *topo.Edge
	wall := b.face(Face{OnWall, e.Wall})
	near := math.Inf(1)
	for _, l := range wall.Loops {
		for _, c := range l.CoEdges {
			if c.Edge.Start == c.Edge.End {
				if d := math.Abs(b.Frame.Held(c.Edge.Start.Position).Z - height); d < near {
					edge, near = c.Edge, d
				}
			}
		}
	}
	if edge == nil || !(near <= square*(1+mid(a.Radius))) || b.cut[edge] {
		return false
	}
	circle, ok := edge.Curve.(surfacegeom.Circle3)
	if !ok {
		return false
	}
	turn, _ := angle(a.Radius, a.Off)
	length := a.Radius.Mul(pi.Sub(turn)).Mul(pt(2))
	edge.Curve = surfacegeom.Arc3{Center: circle.Center, Axis: circle.Axis, Radius: circle.Radius}
	// e goes counterclockwise about the frame's axis.
	edge.Start, edge.End = b.at[e.From], b.at[e.To]
	along := circle.Axis.Dot(b.Frame.Axis(2)) > 0
	if !along {
		edge.Start, edge.End = edge.End, edge.Start
	}
	edge.Length, edge.LengthBound = boredshaft.State(length)
	edge.LengthUnbounded, edge.LengthLater = false, nil
	edge.Denot, edge.Level = nil, nil // both name the whole circle
	b.cut[edge] = true
	// The faces on its two sides walk it as they did, and that must be the way e says.
	sides := [2]Face{e.Left, e.Right}
	if b.back {
		sides = [2]Face{e.Right, e.Left}
	}
	for i, f := range sides {
		face := b.face(f)
		found := false
		for li, l := range face.Loops {
			if len(l.CoEdges) != 1 || l.CoEdges[0].Edge != edge {
				continue
			}
			if l.CoEdges[0].Forward != (along == (i == 0)) {
				return false
			}
			d := dart{l.CoEdges[0], b.at[e.From], b.at[e.To]}
			if i == 1 {
				d.from, d.to = d.to, d.from
			}
			b.walk(face, d)
			face.Loops = append(face.Loops[:li:li], face.Loops[li+1:]...)
			found = true
			break
		}
		if !found {
			return false
		}
	}
	return true
}

// loops joins each face's darts. A face that a flat adds must come out with one loop. On a face of the shaft a loop
// that took the place of a whole rim is its outer one, as is every rim left of a wall.
func (b *builder) loops() bool {
	for _, f := range b.order {
		next := map[*topo.Vertex]dart{}
		for _, d := range b.darts[f] {
			if _, twice := next[d.from]; twice {
				return false
			}
			next[d.from] = d
		}
		for _, d := range b.darts[f] {
			if _, open := next[d.from]; !open {
				continue
			}
			loop := topo.Loop{}
			for at := d.from; ; {
				step, ok := next[at]
				if !ok {
					return false
				}
				delete(next, at)
				loop.Outer = loop.Outer || b.cut[step.Edge]
				loop.CoEdges = append(loop.CoEdges, step.CoEdge)
				if at = step.to; at == d.from {
					break
				}
			}
			loop.Outer = loop.Outer || len(f.Loops) == 0
			f.Loops = append(f.Loops, topobuild.NewLoop(b.env.Alloc, loop))
		}
	}
	for _, f := range b.added {
		if len(f.Loops) != 1 {
			return false
		}
	}
	// One outer loop stays outer, and it comes first.
	for _, f := range b.order {
		outer := -1
		for i, l := range f.Loops {
			if !l.Outer {
				continue
			}
			if outer >= 0 {
				l.Outer = false
				continue
			}
			outer = i
		}
		if outer < 0 {
			return false
		}
		f.Loops[0], f.Loops[outer] = f.Loops[outer], f.Loops[0]
	}
	return true
}

// measure states the body's figures and those of the shaft's faces.
func (b *builder) measure() bool {
	volume, area := boredshaft.Read(b.body.Volume), boredshaft.Read(b.body.Area)
	centre := b.Frame.Place(b.body.Centroid.Value, b.body.Centroid.Bound.Base())
	var moment [3]iv
	for k := range moment {
		moment[k] = centre[k].Mul(volume)
	}
	for i, t := range b.taken {
		d := b.flats[i].dir
		volume = volume.Sub(t.volume)
		moment[0], moment[1] = moment[0].Sub(d[0].Mul(t.moment)), moment[1].Sub(d[1].Mul(t.moment))
		moment[2] = moment[2].Sub(t.rise)
	}
	less := func(f *topo.Face, lost iv) bool {
		left := iv{Lo: intervaljet.Down(f.Area - f.AreaBound), Hi: intervaljet.Up(f.Area + f.AreaBound)}.Sub(lost)
		f.Area, f.AreaBound = boredshaft.State(left)
		area = area.Sub(lost)
		return left.Lo > 0
	}
	for i, lost := range b.Layout.walls {
		if lost != (iv{}) && !less(b.face(Face{OnWall, i}), lost) {
			return false
		}
	}
	for i, lost := range b.Layout.rings {
		if lost != (iv{}) && !less(b.face(Face{OnRing, i}), lost) {
			return false
		}
	}
	for _, n := range b.News {
		area = area.Add(n.area)
	}
	return b.bounds() && b.Frame.Publish(b.body, volume, area, moment)
}
