package conedprism

import (
	"cmp"
	"math"
	"slices"

	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"

	"github.com/lestrrat-3d/decad/internal/boredshaft"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// This file proves the class and lays the cones out on the prism (agent-docs/coned-prism-design.md §2, §3). Places are in the
// coordinates of a frame with the cones' axis as Z and the prism's Z0 end at height zero.

const (
	// square is the largest lean and offset, as a share of the prism's size, that counts as rounding.
	square = 0x1p-30
	// gentlest and steepest bound a cone's rise for each millimetre of radius.
	gentlest, steepest = 0x1p-10, 0x1p10
	// sideLimit caps the sides and the holes of a prism.
	sideLimit = 64
)

func pt(x float64) iv { return intervaljet.Point(x) }

func mid(x iv) float64 { return x.Lo + (x.Hi-x.Lo)/2 }

// Mid is the middle of x.
func Mid(x iv) float64 { return mid(x) }

// apart orders a and b: −1 where a is proven below b, 1 where it is proven above and 0 where neither is.
func apart(a, b iv) int {
	switch {
	case a.Hi < b.Lo:
		return -1
	case a.Lo > b.Hi:
		return 1
	}
	return 0
}

// Cone is the wall that one tool leaves at an end of the prism. At the distance ρ from the axis it lies Rise·(ρ − At) below that end.
type Cone struct {
	End      int
	At, Rise iv
	// Inner is the radius where a cone that opens outward from a hole meets that hole's wall. It is zero for one that
	// takes the corners off.
	Inner iv
	// Tool is the tool that cut it.
	Tool      int
	loop, seg int
	// Round reports that the whole circle At lies in the end.
	Round bool
	// face is the face of the tool that the cone is.
	face int
}

// Outward reports a cone that falls away from the axis, as one that takes the corners off does.
func (c *Cone) Outward() bool { return c.Rise.Lo > 0 }

// Depth is how far below its end the cone lies at the distance rho from the axis.
func (c *Cone) Depth(rho iv) iv { return c.Rise.Mul(rho.Sub(c.At)) }

// Side is one side of the outline. Its points are Off·Normal + x·Along for x from X[0] to X[1], with the solid behind Normal.
type Side struct {
	Off, Length iv
	X           [2]iv
	Normal      [2]iv
	Along       [2]iv
	// Spans are the parts of the side's edge at each end of the prism, in the order of x.
	Spans [2][]Span
	// seg is the recorded segment.
	seg int
}

// Point is the place at x on the side.
func (s *Side) Point(x iv) [2]iv {
	return [2]iv{s.Off.Mul(s.Normal[0]).Add(x.Mul(s.Along[0])), s.Off.Mul(s.Normal[1]).Add(x.Mul(s.Along[1]))}
}

// Radius is the distance from the axis at x.
func (s *Side) Radius(x iv) iv {
	r, _ := s.Off.Sq().Add(x.Sq()).Sqrt()
	return r
}

// Span is a part of a side's edge: where the side meets Cone, or the end itself where Cone is negative. Its places are corners
// of the layout.
type Span struct {
	X        [2]iv
	Cone     int
	From, To int
}

// Corner is a corner of the result but for those of whole circles.
type Corner struct {
	At     [3]iv
	Radius iv
	// Vertex is the outline's corner it lies under, or negative for a place where a cone's circle crosses a side.
	Vertex int
	End    int
	depth  iv
}

// Layout is the result's corners, edges and faces.
type Layout struct {
	Frame  boredshaft.Frame
	Height iv
	Sides  []Side
	Cones  []Cone
	// Corners lists the outline's corners at the lower end, those at the upper end, and then the other ones.
	Corners []Corner
	Edges   []Edge
	Faces   []Face
	// Bore is the hole about the cones' axis, or negative, and BoreRadius its radius.
	Bore       int
	BoreRadius iv
	// Holes are the round holes of the prism, with centres in the frame's coordinates.
	Holes []Hole
	// Posts are what the joined solids add beyond the ends.
	Posts []Stem
	walls []wallOf
	// Widest bounds the outline's distance from the axis.
	Widest iv
	axis   prismrecord.Payload
	prism  prismrecord.Payload
}

// Hole is a round hole along the prism.
type Hole struct {
	Centre [2]iv
	Radius iv
}

func (l *Layout) coneOf(tool int) *Cone { return &l.Cones[tool] }

func (l *Layout) setFace(tool, face int) { l.Cones[tool].face = face }

// meetsSide reports that some cone crosses a side.
func (l *Layout) meetsSide() bool {
	return slices.ContainsFunc(l.Edges, func(e Edge) bool { return e.Kind == Curve })
}

// plain reports a sweep that no operation rounded, blended or mirrored.
func plain(pp prismrecord.Payload) bool {
	return pp.SectionDelta == 0 && pp.Z0Delta == 0 && pp.Z1Delta == 0 && pp.Rounded == nil && !pp.SurfaceResult && pp.Carriers == nil &&
		pp.ExactCarriers == nil && len(pp.BlendSegs) == 0 && !pp.Xform.IsReflection() && pp.Z1 > pp.Z0 && !prismrecord.HasInset(pp)
}

func wholeCircle(s sectionrecord.CurveSegment) bool {
	c, ok := s.(sectionrecord.CircleSeg)
	return ok && min(c.TStart, c.TEnd) == 0 && max(c.TStart, c.TEnd) == 1
}

// straight reports whether pp is the plain sweep of whole lines with whole circles for holes.
func straight(pp prismrecord.Payload) bool {
	sides := len(pp.Profile.Outer.Segments)
	if !plain(pp) || sides < 3 || sides > sideLimit || len(pp.Profile.Holes) > sideLimit {
		return false
	}
	return !slices.ContainsFunc(pp.Profile.Holes, func(loop sectionrecord.LoopRecord) bool {
		return len(loop.Segments) != 1 || !wholeCircle(loop.Segments[0])
	})
}

// corners walks the outline, which a prism records counterclockwise. seg names the segment from each corner to the next.
func corners(loop sectionrecord.LoopRecord) (at []sectionrecord.Point2, seg []int, ok bool) {
	var last sectionrecord.Point2
	area := 0.0
	for i, s := range loop.Segments {
		line, isLine := s.(sectionrecord.LineSeg)
		if !isLine || min(line.TStart, line.TEnd) != 0 || max(line.TStart, line.TEnd) != 1 {
			return nil, nil, false
		}
		from, to := line.Start, line.End
		if line.TStart == 1 {
			from, to = to, from
		}
		if i > 0 && from != last {
			return nil, nil, false
		}
		at, seg, last = append(at, from), append(seg, i), to
		area += from.U*to.V - to.U*from.V
	}
	if last != at[0] {
		return nil, nil, false
	}
	return at, seg, area > 0
}

// layout proves the class and lays out every cone.
func (p Payload) layout() (*Layout, bool) {
	pp := p.Prism
	if len(p.Tools) == 0 || !straight(pp) {
		return nil, false
	}
	points, segs, ok := corners(pp.Profile.Outer)
	if !ok {
		return nil, false
	}
	meridians := make([]revolveplan.Meridian, len(p.Tools))
	for i, t := range p.Tools {
		if meridians[i], ok = t.Turned.AxialMeridian(); !ok {
			return nil, false
		}
	}
	l := &Layout{Bore: -1, prism: pp}
	if !l.seat(meridians[0].Prism, points) || !l.holes() || !l.outline(points, segs) {
		return nil, false
	}
	for i, m := range meridians {
		c, ok := l.cone(m)
		if !ok {
			return nil, false
		}
		c.Tool = i
		l.Cones = append(l.Cones, c)
	}
	if !l.separate() || !l.spans() {
		return nil, false
	}
	for i, j := range p.Joins {
		if !l.post(i, j) {
			return nil, false
		}
	}
	return l, l.edges()
}

// seat puts the frame on the axis of the first tool, or on the hole that it is the axis of.
func (l *Layout) seat(tool prismrecord.Payload, points []sectionrecord.Point2) bool {
	circle, ok := tool.Profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	if !ok {
		return false
	}
	on := tool.Point(circle.Center.U, circle.Center.V, tool.Z0)
	from := on.Sub(l.prism.Point(0, 0, 0))
	at := sectionrecord.Point2{U: from.Dot(l.prism.Dir(1, 0, 0)), V: from.Dot(l.prism.Dir(0, 1, 0))}
	size := 0.0
	for _, q := range points {
		size = max(size, math.Hypot(q.U-at.U, q.V-at.V))
	}
	for i, loop := range l.prism.Profile.Holes {
		c, ok := loop.Segments[0].(sectionrecord.CircleSeg)
		if ok && math.Hypot(c.Center.U-at.U, c.Center.V-at.V) <= square*size {
			at, l.Bore = c.Center, i
			break
		}
	}
	if !(size > 0) || math.IsInf(size, 0) {
		return false
	}
	l.axis = l.prism
	l.axis.Walks, l.axis.Upstream = nil, nil
	l.axis.Profile = momentinput.Profile{Outer: sectionrecord.LoopRecord{Segments: []sectionrecord.CurveSegment{
		sectionrecord.CircleSeg{Center: at, Radius: units.Millimeters(2 * size), CCW: true, TStart: 0, TEnd: 1}}}}
	if l.Frame, ok = boredshaft.FrameOf(l.axis); !ok {
		return false
	}
	l.Height = pt(l.prism.Z1).Sub(pt(l.prism.Z0)).Mul(l.Frame.Wide(1))
	return true
}

// local is a place of the prism's section in the frame's coordinates.
func (l *Layout) local(q sectionrecord.Point2) [2]iv {
	u, v, _ := l.Frame.Centre()
	one := l.Frame.Wide(1)
	return [2]iv{pt(q.U).Sub(pt(u)).Mul(one), pt(q.V).Sub(pt(v)).Mul(one)}
}

func (l *Layout) holes() bool {
	for i, loop := range l.prism.Profile.Holes {
		c, ok := loop.Segments[0].(sectionrecord.CircleSeg)
		if !ok {
			return false
		}
		h := Hole{Centre: l.local(c.Center), Radius: l.Frame.Wide(c.Radius.Base())}
		l.Holes = append(l.Holes, h)
		if i == l.Bore {
			l.BoreRadius = h.Radius
		}
	}
	return true
}

func cross(a, b [2]iv) iv { return a[0].Mul(b[1]).Sub(a[1].Mul(b[0])) }

func dot(a, b [2]iv) iv { return a[0].Mul(b[0]).Add(a[1].Mul(b[1])) }

// outline reads the sides, and proves that the axis lies inside them.
func (l *Layout) outline(points []sectionrecord.Point2, segs []int) bool {
	n := len(points)
	at := make([][2]iv, n)
	for i, q := range points {
		at[i] = l.local(q)
		r, ok := dot(at[i], at[i]).Sqrt()
		if !ok || !(r.Lo > 0) {
			return false
		}
		if i == 0 || r.Hi > l.Widest.Hi {
			l.Widest.Hi = r.Hi
		}
		l.Widest.Lo = max(l.Widest.Lo, r.Lo)
		l.Corners = append(l.Corners, Corner{At: [3]iv{at[i][0], at[i][1], {}}, Radius: r, Vertex: i})
	}
	for i := range n {
		top := l.Corners[i]
		top.End, top.At[2] = 1, l.Height
		l.Corners = append(l.Corners, top)
	}
	inside := false
	for i, a := range at {
		b := at[(i+1)%n]
		run := [2]iv{b[0].Sub(a[0]), b[1].Sub(a[1])}
		length, ok := dot(run, run).Sqrt()
		if !ok || !(length.Lo > 0) {
			return false
		}
		s := Side{Length: length, seg: segs[i]}
		s.Along[0], _ = run[0].Div(length)
		s.Along[1], _ = run[1].Div(length)
		s.Normal = [2]iv{s.Along[1], s.Along[0].Neg()}
		s.Off = cross(a, s.Along)
		s.X = [2]iv{dot(a, s.Along), dot(b, s.Along)}
		l.Sides = append(l.Sides, s)
		// The side crosses the axis's row where its ends lie on two sides of it. Any row serves, so the middles decide.
		if (mid(a[1]) > 0) != (mid(b[1]) > 0) {
			turn := cross(a, b)
			if turn.Lo <= 0 && turn.Hi >= 0 {
				return false
			}
			if (turn.Lo > 0) == (mid(b[1]) > 0) {
				inside = !inside
			}
		}
	}
	return inside
}

// along reports that tool stands under the prism's own placement with its axis exactly along the prism's.
func (l *Layout) along(tool prismrecord.Payload) bool {
	n := l.prism.Frame.N()
	return tool.Xform == l.prism.Xform && (tool.Frame.N() == n || tool.Frame.N() == n.Scale(-1))
}

// axisOf encloses the height that place gives to a place z along tool, whose circle has its centre at c, and how far its axis is
// from the frame's. Under one placement the two records are compared as they stand, which costs no more than the rounding of a few
// products.
func (l *Layout) axisOf(tool prismrecord.Payload, c sectionrecord.Point2) (height func(z float64) iv, lean float64, ok bool) {
	cu, cv, ok := l.Frame.Centre()
	if !ok {
		return nil, 0, false
	}
	if !l.along(tool) {
		var ends [2]iv
		for i, z := range [2]float64{tool.Z0, tool.Z1} {
			p, ok := l.Frame.Point(tool, c, z)
			if !ok {
				return nil, 0, false
			}
			ends[i], lean = p[2], max(lean, p[0].Abs()+p[1].Abs())
		}
		return func(z float64) iv {
			share, _ := pt(z).Sub(pt(tool.Z0)).Div(pt(tool.Z1).Sub(pt(tool.Z0)))
			return ends[0].Add(ends[1].Sub(ends[0]).Mul(share))
		}, lean, true
	}
	frame, one := l.prism.Frame, l.Frame.Wide(1)
	o, q := frame.Origin(), tool.Frame.Origin()
	from := [3]iv{pt(q.X).Sub(pt(o.X)), pt(q.Y).Sub(pt(o.Y)), pt(q.Z).Sub(pt(o.Z))}
	in := func(v, w [3]iv) iv { return intervaljet.Dot3V(v, w) }
	of := func(v r3.Vec) [3]iv { return [3]iv{pt(v.X), pt(v.Y), pt(v.Z)} }
	tu, tv := of(tool.Frame.U()), of(tool.Frame.V())
	place := func(axis r3.Vec) iv {
		a := of(axis)
		return in(from, a).Add(pt(c.U).Mul(in(tu, a))).Add(pt(c.V).Mul(in(tv, a)))
	}
	x := place(frame.U()).Sub(pt(cu)).Mul(one)
	y := place(frame.V()).Sub(pt(cv)).Mul(one)
	base := place(frame.N()).Sub(pt(l.prism.Z0))
	return func(z float64) iv {
		if tool.Frame.N() != frame.N() {
			z = -z
		}
		return base.Add(pt(z)).Mul(one)
	}, intervaljet.Up(x.Abs() + y.Abs()), true
}

// run is a line of a meridian in the frame: its ends' distances from the axis and heights, in the tool's own order.
type run struct{ r, z [2]iv }

// lines places the lines of m in the frame. place gives the height of a place along m's axis. ok is false where m's axis is not
// the frame's to rounding.
func (l *Layout) lines(m revolveplan.Meridian) (out []run, place func(float64) iv, ok bool) {
	circle, ok := m.Prism.Profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	if !ok {
		return nil, nil, false
	}
	height, lean, ok := l.axisOf(m.Prism, circle.Center)
	if !ok || !(lean <= square*l.Widest.Lo) || apart(height(m.Prism.Z1), height(m.Prism.Z0)) == 0 {
		return nil, nil, false
	}
	// The axis runs within lean of the frame's. A circle about it is within tilt of one across the frame's axis.
	span := height(m.Prism.Z1).Sub(height(m.Prism.Z0)).Abs()
	tilt := intervaljet.Up(2 * lean / intervaljet.Down(span) * 2 * circle.Radius.Base())
	if l.along(m.Prism) {
		tilt = 0
	}
	if !(tilt <= square*l.Widest.Lo) {
		return nil, nil, false
	}
	place = func(z float64) iv {
		return height(z).Add(iv{Lo: -tilt, Hi: tilt})
	}
	out = make([]run, len(m.Lines))
	for i, line := range m.Lines {
		for k := range 2 {
			out[i].r[k] = l.Frame.Wide(line.Radius[k]).Add(iv{Lo: -lean, Hi: lean})
			out[i].z[k] = place(line.Z[k])
		}
	}
	return out, place, true
}

// cone reads the one line of the meridian that crosses the solid's range of heights and radii. Every other line is proven clear
// of it, so inside that range the tool is one side of the cone.
func (l *Layout) cone(m revolveplan.Meridian) (Cone, bool) {
	lines, place, ok := l.lines(m)
	if !ok {
		return Cone{}, false
	}
	sweep := apart(place(m.Prism.Z1), place(m.Prism.Z0))
	for _, c := range m.Curved {
		if over := place(c[0]).Hull(place(c[1])); over.Hi >= 0 && over.Lo <= l.Height.Hi {
			return Cone{}, false
		}
	}
	box := [2]iv{{Lo: l.BoreRadius.Lo, Hi: l.Widest.Hi}, {Lo: 0, Hi: l.Height.Hi}}
	found := -1
	for i, t := range lines {
		if misses(t.r, t.z, box) {
			continue
		}
		if found >= 0 {
			return Cone{}, false
		}
		found = i
	}
	if found < 0 {
		return Cone{}, false
	}
	t := lines[found]
	c := Cone{loop: m.Lines[found].Loop, seg: m.Lines[found].Seg}
	// A line of the meridian goes up the tool's axis. Turn it to go up the frame's.
	if sweep < 0 {
		t.r[0], t.r[1], t.z[0], t.z[1] = t.r[1], t.r[0], t.z[1], t.z[0]
	}
	low, high := apart(t.z[0], iv{}) < 0, apart(t.z[1], l.Height) > 0
	if low == high { // it has to leave by one end and by a side or the hole
		return Cone{}, false
	}
	if high {
		c.End = 1
		t.r[0], t.r[1], t.z[0], t.z[1] = t.r[1], t.r[0], l.Height.Sub(t.z[1]), l.Height.Sub(t.z[0])
	}
	wide := t.r[1].Sub(t.r[0])
	var okRise, okAt bool
	if c.Rise, okRise = t.z[1].Sub(t.z[0]).Div(wide); !okRise || min(math.Abs(c.Rise.Lo), math.Abs(c.Rise.Hi)) < gentlest || c.Rise.Abs() > steepest {
		return Cone{}, false
	}
	back, okAt := t.z[0].Div(c.Rise)
	c.At = t.r[0].Sub(back)
	if !okAt || !(c.At.Lo > l.BoreRadius.Hi) || !(c.At.Hi < l.Widest.Lo) {
		return Cone{}, false
	}
	far := l.Widest
	if !c.Outward() {
		if l.Bore < 0 {
			return Cone{}, false
		}
		far, c.Inner = l.BoreRadius, l.BoreRadius
	}
	if depth := c.Depth(far); !(depth.Lo > 0) || !(depth.Hi < l.Height.Lo) {
		return Cone{}, false
	}
	// The line must pass the radius it leaves by, not stop inside.
	if c.Outward() && apart(t.r[1], far) <= 0 || !c.Outward() && apart(t.r[1], far) >= 0 {
		return Cone{}, false
	}
	// The tool must hold the side that the cone opens to, at the end's own height. Every line but the cone passes that height
	// beyond the range's radii, so counting the lines past the far radius decides.
	level, from, past := 0.0, mid(far), 0
	if c.End == 1 {
		level = mid(l.Height)
	}
	for i, s := range lines {
		a, b := mid(s.z[0]), mid(s.z[1])
		if (a > level) == (b > level) {
			continue
		}
		at := mid(s.r[0]) + (mid(s.r[1])-mid(s.r[0]))*(level-a)/(b-a)
		if i == found && !c.Outward() || i != found && at > from {
			past++
		}
	}
	return c, past%2 == 1
}

// misses reports that the line from (r[0], z[0]) to (r[1], z[1]) is proven to miss box, which holds radii and heights.
func misses(r, z, box [2]iv) bool {
	if max(r[0].Hi, r[1].Hi) < box[0].Lo || min(r[0].Lo, r[1].Lo) > box[0].Hi ||
		max(z[0].Hi, z[1].Hi) < box[1].Lo || min(z[0].Lo, z[1].Lo) > box[1].Hi {
		return true
	}
	dr, dz := r[1].Sub(r[0]), z[1].Sub(z[0])
	above, below := true, true
	for _, x := range [2]float64{box[0].Lo, box[0].Hi} {
		for _, y := range [2]float64{box[1].Lo, box[1].Hi} {
			side := dr.Mul(pt(y).Sub(z[0])).Sub(dz.Mul(pt(x).Sub(r[0])))
			above, below = above && side.Lo > 0, below && side.Hi < 0
		}
	}
	return above || below
}

// separate proves that the cones take parts of the solid that are apart, and that none reaches a hole but its own.
func (l *Layout) separate() bool {
	var taken [2][2]*Cone // by end, and then whether it opens outward
	for i := range l.Cones {
		c := &l.Cones[i]
		kind := 0
		if c.Outward() {
			kind = 1
		}
		if taken[c.End][kind] != nil {
			return false
		}
		taken[c.End][kind] = c
		for k, h := range l.Holes {
			if k == l.Bore {
				continue
			}
			d, ok := dot(h.Centre, h.Centre).Sqrt()
			if !ok || kind == 1 && !(d.Add(h.Radius).Hi < c.At.Lo) || kind == 0 && !(d.Sub(h.Radius).Lo > c.At.Hi) {
				return false
			}
		}
	}
	for _, end := range taken {
		if end[0] != nil && end[1] != nil && apart(end[0].At, end[1].At) >= 0 {
			return false
		}
	}
	// The depth of a cone past its circle is zero, so the two ends' depths together are convex over the radius, and largest at
	// the hole or at the farthest corner.
	for kind, far := range [2]iv{l.BoreRadius, l.Widest} {
		if a, b := taken[0][kind], taken[1][kind]; a != nil && b != nil && !(a.Depth(far).Add(b.Depth(far)).Hi < l.Height.Lo) {
			return false
		}
	}
	return true
}

// spans splits each side's edges where the circles of the cones cross them.
func (l *Layout) spans() bool {
	n := len(l.Sides)
	for ci := range l.Cones {
		c := &l.Cones[ci]
		for i := range n {
			at := &l.Corners[c.End*n+i]
			order := apart(at.Radius, c.At)
			if order == 0 {
				return false
			}
			if (order > 0) == c.Outward() {
				at.depth = c.Depth(at.Radius)
				if c.End == 0 {
					at.At[2] = at.depth
				} else {
					at.At[2] = l.Height.Sub(at.depth)
				}
			}
		}
	}
	for ci := range l.Cones {
		c := &l.Cones[ci]
		met := false
		for i := range l.Sides {
			s := &l.Sides[i]
			parts, ok := l.reached(s, c, c.End*n+i, c.End*n+(i+1)%n)
			if !ok {
				return false
			}
			for _, x := range parts {
				if !(s.Off.Lo > 0) || apart(x.X[0], x.X[1]) >= 0 {
					return false
				}
				x.Cone = ci
				s.Spans[c.End] = append(s.Spans[c.End], x)
				met = true
			}
		}
		if !met && c.Outward() {
			return false
		}
	}
	for i := range l.Sides {
		s := &l.Sides[i]
		for end := range s.Spans {
			own := s.Spans[end]
			slices.SortFunc(own, func(a, b Span) int { return cmp.Compare(mid(a.X[0]), mid(b.X[0])) })
			from, x := end*n+i, s.X[0]
			var all []Span
			for _, next := range own {
				if next.From != from {
					if apart(x, next.X[0]) >= 0 {
						return false
					}
					all = append(all, Span{X: [2]iv{x, next.X[0]}, Cone: -1, From: from, To: next.From})
				}
				all, from, x = append(all, next), next.To, next.X[1]
			}
			if to := end*n + (i+1)%n; from != to {
				if apart(x, s.X[1]) >= 0 {
					return false
				}
				all = append(all, Span{X: [2]iv{x, s.X[1]}, Cone: -1, From: from, To: to})
			}
			s.Spans[end] = all
		}
	}
	return true
}

// reached lists the parts of side s that c takes material under. from and to are the side's corners at the cone's end.
func (l *Layout) reached(s *Side, c *Cone, from, to int) ([]Span, bool) {
	in := [2]bool{}
	for k, at := range [2]int{from, to} {
		in[k] = (apart(l.Corners[at].Radius, c.At) > 0) == c.Outward()
	}
	beyond := s.X[0].Lo > 0 || s.X[1].Hi < 0 // the foot of the axis is proven to lie off the side
	before := s.X[0].Hi < 0 && s.X[1].Lo > 0 // or on it
	whole := []Span{{X: s.X, From: from, To: to}}
	off := iv{Lo: max(0, max(s.Off.Lo, -s.Off.Hi)), Hi: s.Off.Abs()}
	near := apart(off, c.At)
	if in[0] && in[1] && (!c.Outward() || beyond || near > 0) {
		return whole, true // the reached part of a line is convex for a cone in a hole, and misses at most the foot's surroundings
	}
	if !in[0] && !in[1] && (c.Outward() || beyond || near > 0) {
		return nil, true
	}
	if near >= 0 {
		return nil, false // the circle touches the side, or is not proven to cross it
	}
	half, ok := c.At.Sub(off).Mul(c.At.Add(off)).Sqrt()
	if !ok || !(half.Lo > 0) {
		return nil, false
	}
	cut := func(x iv) int {
		at := s.Point(x)
		z := iv{}
		if c.End == 1 {
			z = l.Height
		}
		l.Corners = append(l.Corners, Corner{At: [3]iv{at[0], at[1], z}, Radius: c.At, Vertex: -1, End: c.End})
		return len(l.Corners) - 1
	}
	low, high := half.Neg(), half
	switch {
	case in[0] && in[1]: // around a foot that the cone spares
		if !before {
			return nil, false
		}
		return []Span{{X: [2]iv{s.X[0], low}, From: from, To: cut(low)}, {X: [2]iv{high, s.X[1]}, From: cut(high), To: to}}, true
	case !in[0] && !in[1]:
		if !before {
			return nil, false
		}
		return []Span{{X: [2]iv{low, high}, From: cut(low), To: cut(high)}}, true
	case in[0] == c.Outward(): // the line enters the circle at low, or leaves it there
		return halfSpan(in[0], s, low, from, to, cut), true
	default:
		return halfSpan(in[0], s, high, from, to, cut), true
	}
}

// halfSpan is the part of s on one side of x: from its first corner where first is set, and to its second one otherwise.
func halfSpan(first bool, s *Side, x iv, from, to int, cut func(iv) int) []Span {
	if first {
		return []Span{{X: [2]iv{s.X[0], x}, From: from, To: cut(x)}}
	}
	return []Span{{X: [2]iv{x, s.X[1]}, From: cut(x), To: to}}
}
