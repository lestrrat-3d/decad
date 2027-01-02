package conedprism

import (
	"context"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/units"

	"github.com/lestrrat-3d/decad/internal/boredshaft"
	"github.com/lestrrat-3d/decad/internal/chamferarea"
	"github.com/lestrrat-3d/decad/internal/heldmass"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// Build creates the topology of p, which Of or Moved proved, and states volume, area and centroid from the prism's own less what
// the cones take. It builds no mesh.
func Build(ctx context.Context, env topo.Env, p Payload) (*topo.Body, error) {
	l := p.proven
	if l == nil {
		return nil, errMiss
	}
	host, err := p.Prism.Placed(ctx, env, p.Prism.Xform)
	if err != nil {
		return nil, err
	}
	if p.exact == nil && len(p.Tools) == 1 && len(p.Joins) == 0 {
		p.exact, _ = chamferarea.Next(nil, host, p.Tools[0].Turned)
	}
	b := &builder{Layout: l, payload: p, env: env, host: host, hosts: topobuild.Faces(host), body: env.Alloc.NewBody()}
	for _, j := range p.Joins {
		var made *topo.Body
		if j.Straight {
			made, err = j.Bar.Placed(ctx, env, j.Bar.Xform)
		} else {
			made, err = j.Turned.Placed(ctx, env, j.Turned.Xform)
		}
		if err != nil {
			return nil, err
		}
		b.joined = append(b.joined, topobuild.Faces(made))
	}
	if !oneShell(host) || !b.sameFaces() {
		return nil, errMiss
	}
	b.body.Solid, b.body.Kind, b.body.Origin, b.body.Doc = true, topo.BodySolid, host.Origin, env.Doc
	b.body.Centroid, b.body.Bounds = host.Centroid, host.Bounds
	if !b.corners() || !b.edges() || !b.faces() || !b.measure() {
		return nil, errMiss
	}
	prisms := []prismrecord.Payload{p.Prism}
	for _, t := range p.Tools {
		m, ok := t.Turned.AxialMeridian()
		if !ok {
			return nil, errMiss
		}
		prisms = append(prisms, m.Prism)
	}
	for _, j := range p.Joins {
		m, ok := j.meridian()
		if !ok {
			return nil, errMiss
		}
		prisms = append(prisms, m.Prism)
	}
	if err := boredshaft.ChargeMap(b.body, prisms); err != nil {
		return nil, err
	}
	b.body.Payload = p
	if err := topobuild.ValidateAnalyticMeasurements(b.body); err != nil {
		return nil, err
	}
	return b.body, ctx.Err()
}

type builder struct {
	*Layout
	payload Payload
	env     topo.Env
	host    *topo.Body
	hosts   []*topo.Face   // the prism's: the sides in the order of its record, the holes, and the two ends
	joined  [][]*topo.Face // of each joined solid
	body    *topo.Body
	at      []*topo.Vertex
	lines   []*topo.Edge
	area    iv
}

// sameFaces reports that the prism has one face for each side, hole and end, in that order.
func (b *builder) sameFaces() bool {
	n := len(b.Sides)
	if len(b.hosts) != n+len(b.Holes)+2 || len(b.hosts) != len(b.payload.prism) {
		return false
	}
	role := func(i int) string {
		switch {
		case i < n:
			return fmt.Sprintf("side(0,%d)", i)
		case i < n+len(b.Holes):
			return fmt.Sprintf("side(%d,0)", i-n+1)
		case i == n+len(b.Holes):
			return provenance.RoleCapStart
		}
		return provenance.RoleCapEnd
	}
	for i, f := range b.hosts {
		if len(f.Origins) == 0 || f.Origins[0].Role != role(i) {
			return false
		}
	}
	return true
}

func (b *builder) vertex(at [3]iv) *topo.Vertex {
	held, bound := b.Frame.World(at)
	return topobuild.NewVertex(b.env.Alloc, topo.Vertex{Position: held, Bound: units.Millimeters(bound)})
}

func (b *builder) corners() bool {
	for _, c := range b.Corners {
		b.at = append(b.at, b.vertex(c.At))
	}
	return true
}

// circle states the curve of the given radius about centre, which runs counterclockwise about the axis.
func (b *builder) circle(node *topo.Edge, centre [3]iv, radius iv, whole bool) {
	held, off := b.Frame.World(centre)
	size := units.Millimeters(mid(radius))
	node.Curve = surfacegeom.Arc3{Center: held, Axis: b.Frame.Axis(2), Radius: size}
	if whole {
		node.Curve = surfacegeom.Circle3{Center: held, Axis: b.Frame.Axis(2), Radius: size}
		node.Start = b.vertex([3]iv{centre[0].Add(radius), centre[1], centre[2]})
		node.End = node.Start
	}
	node.CurveBound, node.CurveBounded = intervaljet.Up(off+radius.Width()+2*b.Frame.Pad), true
}

// level is the height of a place depth below an end.
func (l *Layout) level(end int, depth iv) iv {
	if end == 0 {
		return depth
	}
	return l.Height.Sub(depth)
}

func (b *builder) edges() bool {
	two := pi.Mul(pt(2))
	n := len(b.Sides)
	for _, e := range b.Edges {
		node := topo.Edge{Curve: surfacegeom.Line3{}, Convex: true}
		if e.From >= 0 {
			node.Start, node.End = b.at[e.From], b.at[e.To]
		}
		var length iv
		ok := true
		switch e.Kind {
		case Rim:
			x := b.Sides[e.Side].Spans[e.End][e.Span].X
			length = x[1].Sub(x[0])
		case Curve:
			s := &b.Sides[e.Side]
			node.Curve = surfacegeom.NURBSCurve{}
			length, ok = b.Cones[e.Cone].curveLength(s, s.Spans[e.End][e.Span].X)
			node.CurveBound, node.CurveBounded = b.meetingBound(e)
		case Post:
			bend := cross(b.Sides[(e.Side+n-1)%n].Along, b.Sides[e.Side].Along)
			if bend.Lo <= 0 && bend.Hi >= 0 {
				return false
			}
			node.Convex = bend.Lo > 0
			length = b.Height.Sub(b.Corners[e.From].depth).Sub(b.Corners[e.To].depth)
		case Arc, Circle:
			c := &b.Cones[e.Cone]
			turn := two
			if e.Kind == Arc {
				turn, ok = b.turnOf(e)
			}
			length = c.At.Mul(turn)
			b.circle(&node, [3]iv{{}, {}, b.level(e.End, iv{})}, c.At, e.Kind == Circle)
		case Mouth, HoleRim:
			h := b.Holes[e.Hole]
			depth := iv{}
			if e.Kind == Mouth {
				depth = b.Cones[e.Cone].Depth(h.Radius)
			}
			length = h.Radius.Mul(two)
			b.circle(&node, [3]iv{h.Centre[0], h.Centre[1], b.level(e.End, depth)}, h.Radius, true)
		case PostRing:
			p := &b.Posts[e.Post]
			radius := p.Rings[e.Ring].Radius
			node.Convex = e.Ring > 0 && p.bend(e.Ring).Hi < 0
			length = radius.Mul(two)
			b.circle(&node, [3]iv{{}, {}, b.RingHeight(p, e.Ring)}, radius, true)
		}
		if !ok || !(length.Lo > 0) {
			return false
		}
		node.Length, node.LengthBound = boredshaft.State(length)
		b.lines = append(b.lines, topobuild.NewEdge(b.env.Alloc, node))
	}
	return true
}

// like is a new face on the carrier of f, which is one of the prism's.
func like(f *topo.Face) topo.Face {
	out := topo.Face{Surface: f.Surface, Reversed: f.Reversed, NormalRecord: f.NormalRecord, TruePlane: f.TruePlane,
		CapRecord: f.CapRecord, AxialDelta: f.AxialDelta, HasAxialDelta: f.HasAxialDelta}
	out.SetTruth(f.Truth())
	return out
}

// faces makes the faces of the layout in its order, and sums their areas.
func (b *builder) faces() bool {
	n := len(b.Sides)
	ends := n + len(b.Holes)
	var made []*topo.Face
	for _, f := range b.Faces {
		var node topo.Face
		var who names
		if f.Kind != OnPost {
			who = b.payload.namesOf(f)
		}
		area, ok := iv{}, true
		switch f.Kind {
		case OnSide:
			i := b.Sides[f.Index].seg
			node = like(b.hosts[i])
			area, ok = b.sideArea(f.Index)
		case OnHole:
			i := n + f.Index
			node = like(b.hosts[i])
			area = areaOf(b.hosts[i])
			for _, c := range b.Cones {
				if f.Index == b.Bore && !c.Outward() {
					area = area.Sub(pi.Mul(pt(2)).Mul(c.Inner).Mul(c.Depth(c.Inner)))
				}
			}
		case OnEnd:
			i := ends + f.Index
			node = like(b.hosts[i])
			area, ok = b.plan(f)
			if b.whole(f) {
				area = areaOf(b.hosts[i])
			}
		case OnCone:
			c := &b.Cones[f.Index]
			cone := b.payload.Tools[c.Tool].cone
			node = topo.Face{Surface: cone.surface, Reversed: cone.reversed, NormalRecord: cone.normal}
			area, ok = b.plan(f)
			area = area.Mul(c.slant())
		case OnPost:
			post, k := b.Wall(f)
			p := &b.Posts[post]
			at := b.payload.faceAt(p, k, b.joined[p.Join])
			if at < 0 || at >= len(b.payload.Joins[p.Join].faces) {
				return false
			}
			node, who = like(b.joined[p.Join][at]), b.payload.Joins[p.Join].faces[at]
			area = p.wallArea(k)
		}
		if !ok || !(area.Lo > 0) {
			return false
		}
		node.Origins, node.Upstream, node.Body = who.origins, who.upstream, b.body
		node.Area, node.AreaBound = boredshaft.State(area)
		b.area = b.area.Add(area)
		face := topobuild.NewFace(b.env.Alloc, node)
		for i, loop := range f.Loops {
			held := topo.Loop{Outer: i == 0}
			for _, u := range loop {
				edge := b.lines[u.Edge]
				held.CoEdges = append(held.CoEdges, topo.CoEdge{Edge: edge, Forward: u.Forward})
				edge.Faces = append(edge.Faces, face)
			}
			face.Loops = append(face.Loops, topobuild.NewLoop(b.env.Alloc, held))
		}
		made = append(made, face)
	}
	b.body.Lumps = topobuild.SheetLumps(b.env.Alloc, made)
	return oneShell(b.body)
}

// whole reports that no cone meets the end f is on.
func (b *builder) whole(f Face) bool {
	for _, c := range b.Cones {
		if c.End == f.Index {
			return false
		}
	}
	return !slices.ContainsFunc(b.Posts, func(p Stem) bool { return p.End == f.Index })
}

func areaOf(f *topo.Face) iv {
	return iv{Lo: intervaljet.Down(f.Area - f.AreaBound), Hi: intervaljet.Up(f.Area + f.AreaBound)}
}

// sideArea is what the cones leave of side i.
func (b *builder) sideArea(i int) (iv, bool) {
	s := &b.Sides[i]
	area := areaOf(b.hosts[s.seg])
	for _, spans := range s.Spans {
		for _, x := range spans {
			if x.Cone < 0 {
				continue
			}
			r, ok := s.read(x.X)
			if !ok {
				return area, false
			}
			area = area.Sub(b.Cones[x.Cone].bare(r))
		}
	}
	return area, true
}

func (b *builder) measure() bool {
	volume := boredshaft.Read(b.host.Volume)
	centre := b.Frame.Place(b.host.Centroid.Value, b.host.Centroid.Bound.Base())
	var moment [3]iv
	for k := range moment {
		moment[k] = centre[k].Mul(volume)
	}
	for i := range b.Cones {
		t, ok := b.taken(i)
		if !ok {
			return false
		}
		volume = volume.Sub(t.volume)
		moment[0], moment[1] = moment[0].Sub(t.moment[0]), moment[1].Sub(t.moment[1])
		rise := t.rise
		if b.Cones[i].End == 1 {
			rise = b.Height.Mul(t.volume).Sub(rise)
		}
		moment[2] = moment[2].Sub(rise)
	}
	for i := range b.Posts {
		p := &b.Posts[i]
		more, rise := p.added()
		volume = volume.Add(more)
		if p.End == 1 {
			rise = b.Height.Mul(more).Add(rise)
		} else {
			rise = rise.Neg()
		}
		moment[2] = moment[2].Add(rise)
	}
	if !b.bounds() || !b.Frame.Publish(b.body, volume, b.area, moment) {
		return false
	}
	// Where the records lie along the world's axes, rational arithmetic states the area to the last place.
	if b.payload.exact == nil {
		return true
	}
	area, ok := chamferarea.Stated(b.payload.exact)
	return !ok || heldmass.TighterArea(b.body, area) == nil
}
