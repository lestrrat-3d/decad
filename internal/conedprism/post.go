package conedprism

import (
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// This file joins a round solid about the cones' axis to an end of the prism (agent-docs/coned-prism-design.md §8).

// Join is the round solid that a union added: a full turn, or the plain sweep of one circle where Straight is set.
type Join struct {
	Turned   revolveplan.Payload
	Bar      prismrecord.Payload
	Straight bool
	faces    []names
}

// Stem is what a joined solid adds beyond an end of the prism. Its section there is a chain of lines from the end to the axis.
type Stem struct {
	End  int
	Join int
	// Rings are the corners of the chain off the axis, the one on the end first.
	Rings []Ring
	// Walls are the chain's lines. Wall k runs from ring k to the next one, and the last wall from its ring to the axis.
	Walls []Wall
}

// Ring is a circle about the axis, Out beyond the end.
type Ring struct{ Radius, Out iv }

// Wall is the face that one line of a chain leaves. Flat reports a line across the axis.
type Wall struct {
	Flat bool
	face int
}

// wallOf names a wall by its post and its place in the chain.
type wallOf struct{ post, wall int }

// Wall is the post and the wall in it that a face of the kind OnPost is.
func (l *Layout) Wall(f Face) (post, wall int) { return l.walls[f.Index].post, l.walls[f.Index].wall }

// RingHeight is the height of a ring of post p in the frame.
func (l *Layout) RingHeight(p *Stem, k int) iv { return l.level(p.End, p.Rings[k].Out.Neg()) }

const (
	lowCap  = -1
	highCap = -2
)

// meridian reads the section of j about its axis. The ends of a bar have negative segments.
func (j Join) meridian() (revolveplan.Meridian, bool) {
	if !j.Straight {
		return j.Turned.AxialMeridian()
	}
	pp := j.Bar
	c, ok := pp.Profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	if !ok {
		return revolveplan.Meridian{}, false
	}
	r := c.Radius.Base()
	return revolveplan.Meridian{Prism: pp, Lines: []revolveplan.MeridianLine{
		{Seg: 0, Z: [2]float64{pp.Z0, pp.Z1}, Radius: [2]float64{r, r}},
		{Seg: lowCap, Z: [2]float64{pp.Z0, pp.Z0}, Radius: [2]float64{0, r}},
		{Seg: highCap, Z: [2]float64{pp.Z1, pp.Z1}, Radius: [2]float64{0, r}},
	}}, true
}

func (Join) role(loop, seg int) string {
	switch seg {
	case lowCap:
		return provenance.RoleCapStart
	case highCap:
		return provenance.RoleCapEnd
	}
	return fmt.Sprintf("side(%d,%d)", loop, seg)
}

// bar reports whether pp is the plain sweep of one whole circle.
func bar(pp prismrecord.Payload) bool {
	if !plain(pp) || len(pp.Profile.Holes) != 0 || len(pp.Profile.Outer.Segments) != 1 {
		return false
	}
	return wholeCircle(pp.Profile.Outer.Segments[0])
}

// Joined reads the record of the union of a and b: a body with coned ends and no bore, and a round solid about the cones' axis
// that passes through one of its ends. ok is false for any other pair.
func Joined(a, b *topo.Body) (Payload, bool) {
	p, ok := a.Payload.(Payload)
	if !ok {
		if p, ok = b.Payload.(Payload); !ok {
			return Payload{}, false
		}
		b = a
	}
	var j Join
	switch held := b.Payload.(type) {
	case revolveplan.Payload:
		j.Turned = held
	case prismrecord.Payload:
		if !bar(held) {
			return Payload{}, false
		}
		j.Bar, j.Straight = held, true
	default:
		return Payload{}, false
	}
	if !oneShell(b) {
		return Payload{}, false
	}
	j.names(b)
	p.Joins = append(slices.Clip(p.Joins), j)
	p.exact = nil
	return p.again()
}

func (j *Join) names(b *topo.Body) {
	for _, f := range topobuild.Faces(b) {
		j.faces = append(j.faces, namesOf(f))
	}
}

// again lays p out anew and keeps what each cone took from its tool.
func (p Payload) again() (Payload, bool) {
	was := p.proven
	l, ok := p.layout()
	if !ok || was == nil {
		return Payload{}, false
	}
	for i := range l.Cones {
		if i < len(was.Cones) {
			l.Cones[i].face = was.Cones[i].face
		}
	}
	p.proven = l
	return p, true
}

// post lays join i out. The solid meets the plane of one end in a disc about the axis, and its part on the prism's side of that
// plane is proven to lie inside the prism. The union is then the prism and the part beyond.
func (l *Layout) post(i int, j Join) bool {
	m, ok := j.meridian()
	if !ok || len(m.Curved) != 0 || l.Bore >= 0 || slices.ContainsFunc(l.Cones, func(c Cone) bool { return !c.Outward() }) {
		return false
	}
	lines, _, ok := l.lines(m)
	if !ok {
		return false
	}
	for _, line := range m.Lines {
		if line.Loop != 0 {
			return false
		}
	}
	for end := range 2 {
		out := func(z iv) iv { // beyond the end
			if end == 0 {
				return z.Neg()
			}
			return z.Sub(l.Height)
		}
		crossing := -1
		var inside []int
		clean := true
		for k, line := range lines {
			a, b := apart(out(line.z[0]), iv{}), apart(out(line.z[1]), iv{})
			switch {
			case a == 0 || b == 0:
				clean = false
			case a != b && crossing >= 0:
				clean = false
			case a != b:
				crossing = k
			case a < 0:
				inside = append(inside, k)
			}
		}
		if !clean || crossing < 0 {
			continue
		}
		return l.chain(i, end, crossing, inside, m, lines, out)
	}
	return false
}

// chain follows the lines of the meridian from the one that crosses the end out to the axis.
func (l *Layout) chain(join, end, crossing int, inside []int, m revolveplan.Meridian, lines []run, out func(iv) iv) bool {
	first := lines[crossing]
	far, near := 0, 1
	if out(first.z[0]).Lo < 0 {
		far, near = 1, 0
	}
	share, ok := out(first.z[near]).Neg().Div(out(first.z[far]).Sub(out(first.z[near])))
	if !ok {
		return false
	}
	at := first.r[near]
	if m.Lines[crossing].Radius[0] != m.Lines[crossing].Radius[1] {
		at = at.Add(first.r[far].Sub(first.r[near]).Mul(share))
	}
	// What lies on the prism's side of the end.
	wide, deep := at.Hull(first.r[near]), out(first.z[near])
	for _, k := range inside {
		for e := range 2 {
			wide, deep = wide.Hull(lines[k].r[e]), deep.Hull(out(lines[k].z[e]))
		}
	}
	if !(at.Lo > 0) || !(-deep.Lo < l.Height.Lo) || !l.holds(wide.Hi) {
		return false
	}
	for _, p := range l.Posts {
		if p.End == end {
			return false
		}
	}
	type spot struct{ z, r float64 }
	spotOf := func(k, e int) spot { return spot{m.Lines[k].Z[e], m.Lines[k].Radius[e]} }
	post := Stem{End: end, Join: join, Rings: []Ring{{Radius: at}}}
	used := make([]bool, len(lines))
	for k, e := crossing, far; ; {
		used[k] = true
		line := m.Lines[k]
		post.Walls = append(post.Walls, Wall{Flat: line.Z[0] == line.Z[1], face: k})
		here := spotOf(k, e)
		if here.r == 0 {
			if line.Z[0] != line.Z[1] {
				return false // a tip on the axis
			}
			break
		}
		post.Rings = append(post.Rings, Ring{Radius: lines[k].r[e], Out: out(lines[k].z[e])})
		next, found := -1, 0
		for o := range lines {
			for oe := range 2 {
				if !used[o] && spotOf(o, oe) == here {
					next, e = o, 1-oe
					found++
				}
			}
		}
		if found != 1 {
			return false
		}
		k = next
	}
	for _, r := range post.Rings[1:] {
		if !(r.Radius.Lo > 0) || !(r.Out.Lo > 0) {
			return false
		}
	}
	for k := range post.Walls[1:] {
		if bend := post.bend(k + 1); bend.Lo <= 0 && bend.Hi >= 0 {
			return false
		}
	}
	l.Posts = append(l.Posts, post)
	return true
}

// holds reports that a cylinder of the radius r about the axis lies inside the prism between its ends, clear of every cone.
func (l *Layout) holds(r float64) bool {
	for i := range l.Sides {
		s := &l.Sides[i]
		near := max(s.Off.Lo, -s.Off.Hi)
		if s.X[0].Lo > 0 || s.X[1].Hi < 0 { // the foot of the axis lies off the side
			near = max(near, min(s.Radius(s.X[0]).Lo, s.Radius(s.X[1]).Lo))
		}
		if !(r < near) {
			return false
		}
	}
	for i := range l.Cones {
		if !(r < l.Cones[i].At.Lo) {
			return false
		}
	}
	for _, h := range l.Holes {
		d, ok := dot(h.Centre, h.Centre).Sqrt()
		if !ok || !(r < d.Sub(h.Radius).Lo) {
			return false
		}
	}
	return true
}

// step is wall k of p as a move outward and away from the axis.
func (p *Stem) step(k int) (out, away iv) {
	a := p.Rings[k]
	b := Ring{Out: a.Out}
	if k+1 < len(p.Rings) {
		b = p.Rings[k+1]
	}
	if p.Walls[k].Flat {
		return iv{}, b.Radius.Sub(a.Radius)
	}
	return b.Out.Sub(a.Out), b.Radius.Sub(a.Radius)
}

// bend is negative where the chain turns toward the axis at ring k, so that the solid is convex there.
func (p *Stem) bend(k int) iv {
	o0, a0 := p.step(k - 1)
	o1, a1 := p.step(k)
	return o0.Mul(a1).Sub(a0.Mul(o1))
}

// added is the volume of p beyond the end, and its first moment from there. Each line adds the cone stump under it, and one that
// runs back toward the end takes its stump away.
func (p *Stem) added() (volume, moment iv) {
	for k := range p.Rings[:len(p.Rings)-1] {
		a, b := p.Rings[k], p.Rings[k+1]
		out, _ := p.step(k)
		ab := a.Radius.Mul(b.Radius)
		stump := part(a.Radius.Sq().Add(ab).Add(b.Radius.Sq()), 3)
		lean := part(a.Radius.Sq().Add(ab.Mul(pt(2))).Add(b.Radius.Sq().Mul(pt(3))), 12)
		volume = volume.Add(stump.Mul(out))
		moment = moment.Add(out.Mul(stump.Mul(a.Out).Add(out.Mul(lean))))
	}
	return pi.Mul(volume), pi.Mul(moment)
}

// wallArea is the area of wall k.
func (p *Stem) wallArea(k int) iv {
	a, b := p.Rings[k].Radius, iv{}
	if k+1 < len(p.Rings) {
		b = p.Rings[k+1].Radius
	}
	if p.Walls[k].Flat {
		area := pi.Mul(a.Sq().Sub(b.Sq()))
		if area.Hi < 0 {
			area = area.Neg()
		}
		return area
	}
	out, away := p.step(k)
	slant, _ := out.Sq().Add(away.Sq()).Sqrt()
	return pi.Mul(a.Add(b)).Mul(slant)
}

// ringEdges lists the circles of every post. Counterclockwise about the axis, the wall farther up is on the left.
func (l *Layout) ringEdges(add func(Edge)) {
	for i := range l.Posts {
		p := &l.Posts[i]
		base := len(l.walls)
		for k := range p.Walls {
			l.walls = append(l.walls, wallOf{i, k})
		}
		for k := range p.Rings {
			before := key{OnPost, base + k - 1}
			if k == 0 {
				before = key{OnEnd, p.End}
			}
			e := Edge{Kind: PostRing, From: -1, To: -1, Cone: -1, End: p.End, Post: i, Ring: k, left: key{OnPost, base + k}, right: before}
			if p.End == 0 {
				e.left, e.right = e.right, e.left
			}
			add(e)
		}
	}
}

// faceAt is the face of the joined solid that wall k of p lies in.
func (p Payload) faceAt(post *Stem, k int, faces []*topo.Face) int {
	j := p.Joins[post.Join]
	m, ok := j.meridian()
	if !ok {
		return -1
	}
	line := m.Lines[post.Walls[k].face]
	role := j.role(line.Loop, line.Seg)
	return slices.IndexFunc(faces, func(f *topo.Face) bool {
		return slices.ContainsFunc(f.Origins, func(o provenance.Ref) bool { return o.Role == role })
	})
}

// reachOf encloses how far a post's circle goes along a direction of w, which leans flat off the axis.
func (l *Layout) reachOf(e Edge, flat iv, w [3]iv) iv {
	p := &l.Posts[e.Post]
	return p.Rings[e.Ring].Radius.Mul(flat).Add(l.RingHeight(p, e.Ring).Mul(w[2]))
}
