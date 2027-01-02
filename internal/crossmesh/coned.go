package crossmesh

import (
	"cmp"
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/conedprism"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/triangulation"
)

// This file meshes a prism whose ends coaxial cones cut (agent-docs/coned-prism-design.md §6). One set of half planes from the
// axis, the rays, carries every corner on a cone and on the hole about the axis, so each facet of a cone lies between two of
// the cone's own lines.

// ray is a direction from the axis.
type ray struct {
	turn float64
	dir  [2]iv
}

// ringed is a cone with the corners that the rays meet it at, or −1 where they meet none. near is on the circle nearer the axis.
// face is the face of the facets between a ray and the next, or −1, and side the side that the far corners there lie on, or −1
// where they lie on the cone's circle.
type ringed struct {
	near, far, face, side []int
}

type conedMesher struct {
	*conedprism.Layout
	tol    float64
	rays   []ray
	half   []float64 // an upper bound of the sine of half the angle from each ray to the next
	corner []int     // of each of the layout's corners
	on     []int     // the ray of each of the layout's corners, or −1
	chains [][]int   // the corners along each edge
	cones  []ringed
	at     []r3.Vec
	move   float64
	out    Mesh
}

// conedShare is the share of the Boolean's chord that the cones take. The rest is for the rounding of the corners.
const conedShare = 0.95

const (
	// sameRay is how near two rays count as one, and leastGap the least angle between two others.
	sameRay, leastGap = 0x1p-40, 0x1p-20
	mostRays          = 1 << 12
)

// BuildConed meshes l. tol is the chord tolerance.
func BuildConed(ctx context.Context, l *conedprism.Layout, tol float64) (*Mesh, error) {
	if !(tol > 0) {
		return nil, declined("the chord tolerance is not positive")
	}
	b := &conedMesher{Layout: l, tol: conedShare * tol, on: slices.Repeat([]int{-1}, len(l.Corners))}
	if err := b.setRays(); err != nil {
		return nil, err
	}
	for _, c := range l.Corners {
		b.corner = append(b.corner, b.vertex(c.At))
	}
	for range l.Cones {
		blank := func() []int { return slices.Repeat([]int{-1}, len(b.rays)) }
		b.cones = append(b.cones, ringed{near: blank(), far: blank(), face: blank(), side: blank()})
	}
	b.out.Facets = make([][][3]int, len(l.Faces))
	holes, rings, err := b.chain()
	if err != nil {
		return nil, err
	}
	budget := proofbound.NewWorkBudget(ctx)
	for i, f := range l.Faces {
		var err error
		switch f.Kind {
		case conedprism.OnSide, conedprism.OnEnd:
			err = b.flat(ctx, i, f)
		case conedprism.OnHole:
			err = b.hole(budget, i, f, holes[f.Index])
		case conedprism.OnCone:
			b.markCone(i, f)
		case conedprism.OnPost:
			if post, k := b.Wall(f); b.Posts[post].Walls[k].Flat {
				err = b.flat(ctx, i, f)
			} else {
				err = b.stem(budget, i, &b.Posts[post], rings[post][k], rings[post][k+1], k)
			}
		}
		if err != nil {
			return nil, err
		}
	}
	for i := range b.cones {
		if err := b.cone(budget, i); err != nil {
			return nil, err
		}
	}
	return b.finish(budget)
}

// setRays puts a ray through every corner that a cone has on a side, and divides the angles between them until every facet
// between two rays is within the tolerance.
func (b *conedMesher) setRays() error {
	type place struct {
		corner int
		turn   float64
	}
	var places []place
	for _, e := range b.Edges {
		if e.Kind != conedprism.Curve {
			continue
		}
		for _, v := range [2]int{e.From, e.To} {
			if b.on[v] < 0 {
				b.on[v] = 0
				p := b.Corners[v].At
				places = append(places, place{v, math.Atan2(mid(p[1]), mid(p[0]))})
			}
		}
	}
	slices.SortFunc(places, func(x, y place) int { return cmp.Or(cmp.Compare(x.turn, y.turn), cmp.Compare(x.corner, y.corner)) })
	var through []ray
	for i, p := range places {
		c := b.Corners[p.corner]
		dir := [2]iv{}
		dir[0], _ = c.At[0].Div(c.Radius)
		dir[1], _ = c.At[1].Div(c.Radius)
		if i > 0 {
			last := through[len(through)-1]
			if gap := p.turn - last.turn; gap <= sameRay {
				// A corner off the ray by this much counts as moved.
				b.move = max(b.move, up(2*(gap+0x1p-50)*b.Widest.Hi))
				b.on[p.corner] = len(through) - 1
				continue
			} else if gap < leastGap {
				return declined("two corners of a cone are too close")
			}
		}
		b.on[p.corner] = len(through)
		through = append(through, ray{p.turn, dir})
	}
	if len(through) < 2 {
		return declined("a cone meets too few corners")
	}
	moved := make([]int, len(through))
	for i, r := range through {
		next := through[(i+1)%len(through)]
		gap := next.turn - r.turn
		if i == len(through)-1 {
			gap += 2 * math.Pi
		}
		if gap < leastGap {
			return declined("two corners of a cone are too close")
		}
		moved[i] = len(b.rays)
		b.rays = append(b.rays, r)
		n := b.parts(i, gap, len(through))
		if len(b.rays)+n > mostRays {
			return declined("a cone needs too many facets")
		}
		half := up(math.Sin(gap/float64(n)/2)) + 2*sameRay
		b.half = append(b.half, half)
		for k := 1; k < n; k++ {
			turn := r.turn + gap*float64(k)/float64(n)
			c, s := unit(turn)
			b.rays, b.half = append(b.rays, ray{turn, [2]iv{c, s}}), append(b.half, half)
		}
	}
	for v, at := range b.on {
		if at >= 0 {
			b.on[v] = moved[at]
		}
	}
	return nil
}

// parts is how many parts the angle gap after ray i, one of count rays, is cut in.
func (b *conedMesher) parts(i int, gap float64, count int) int {
	// sharpest is the least, over all facets there, of the tolerance as a share of what fall is multiplied by.
	sharpest := 1.0
	need := func(size float64) { sharpest = min(sharpest, b.tol/size) }
	if b.Bore >= 0 {
		need(b.BoreRadius.Hi)
	}
	for _, p := range b.Posts {
		for _, r := range p.Rings {
			need(r.Radius.Hi)
		}
	}
	for _, c := range b.Cones {
		if !c.Outward() || c.Round {
			need(c.At.Hi * coneOff(c.Rise))
		}
	}
	for _, e := range b.Edges {
		if e.Kind != conedprism.Curve {
			continue
		}
		from, to := b.on[e.From], b.on[e.To]
		if (i-from+count)%count < (to-from+count)%count || from == to {
			c := b.Cones[e.Cone]
			need(max(c.At.Hi, b.Corners[e.From].Radius.Hi, b.Corners[e.To].Radius.Hi) * coneOff(c.Rise))
		}
	}
	// fall(q) ≤ sharpest for q² = sharpest·2/(1+sharpest·2)
	q := math.Sqrt(2 * sharpest / (1 + 2*sharpest))
	step := min(2*math.Asin(min(q, 1))*(1-0x1p-20), math.Pi/6)
	return max(1, int(math.Ceil(gap/step)))
}

// fall is an upper bound of 1 − cos a for an angle a whose sine is at most q.
func fall(q float64) float64 { return up((q*q + q*q*q*q) / 2) }

// coneOff bounds how far a cone is from its facets, for each millimetre that the chord of its widest circle there lies inside
// that circle. A place of the cone is at most 1/√(1+1/Rise²) of that from the facet's plane, and then at most 1 or Rise times
// that from the facet.
func coneOff(rise iv) float64 {
	t := rise.Abs()
	return up(t/math.Sqrt(1+t*t) + max(1, t))
}

func (b *conedMesher) vertex(p [3]iv) int {
	held, moved := b.Frame.World(p)
	b.move = max(b.move, moved)
	b.at = append(b.at, r3.NewVec(mid(p[0]), mid(p[1]), mid(p[2])))
	b.out.Verts, b.out.Bound = append(b.out.Verts, held), append(b.out.Bound, 0)
	return len(b.at) - 1
}

// level is the height of a place depth below an end.
func (b *conedMesher) level(end int, depth iv) iv {
	if end == 0 {
		return depth
	}
	return b.Height.Sub(depth)
}

// meets is where ray r meets side s: the distance from the axis, and the place along the side.
func (b *conedMesher) meets(r ray, s *conedprism.Side) (radius, x iv, ok bool) {
	radius, ok = s.Off.Div(r.dir[0].Mul(s.Normal[0]).Add(r.dir[1].Mul(s.Normal[1])))
	return radius, radius.Mul(r.dir[0].Mul(s.Along[0]).Add(r.dir[1].Mul(s.Along[1]))), ok && radius.Lo > 0
}

// rim is the two rings of a hole, the lower one first, and the sine of half the angle between neighbours on them, or zero where
// they lie on the rays.
type rim struct {
	rings [2][]int
	half  float64
}

// chain adds the corners along every edge, and returns the rims of the holes and the rings of each joined solid.
func (b *conedMesher) chain() ([]rim, [][][]int, error) {
	holes := make([]rim, len(b.Holes))
	rings := make([][][]int, len(b.Posts))
	n := len(b.rays)
	all := func(radius, z iv) []int {
		var out []int
		for _, r := range b.rays {
			out = append(out, b.vertex([3]iv{radius.Mul(r.dir[0]), radius.Mul(r.dir[1]), z}))
		}
		return out
	}
	for _, e := range b.Edges {
		var run []int
		switch e.Kind {
		case conedprism.Rim, conedprism.Post:
			run = []int{b.corner[e.From], b.corner[e.To]}
		case conedprism.Arc, conedprism.Curve:
			c := b.Cones[e.Cone]
			from, to := b.on[e.From], b.on[e.To]
			if from < 0 || to < 0 || from == to {
				return nil, nil, declined("an edge of a cone has no rays")
			}
			run = []int{b.corner[e.From]}
			for j := (from + 1) % n; j != to; j = (j + 1) % n {
				r := b.rays[j]
				radius, z := c.At, b.level(e.End, iv{})
				if e.Kind == conedprism.Curve {
					var ok bool
					if radius, _, ok = b.meets(r, &b.Sides[e.Side]); !ok {
						return nil, nil, declined("a ray misses a side")
					}
					z = b.level(e.End, c.Depth(radius))
				}
				run = append(run, b.vertex([3]iv{radius.Mul(r.dir[0]), radius.Mul(r.dir[1]), z}))
			}
			run = append(run, b.corner[e.To])
			ring := &b.cones[e.Cone]
			for k, v := range run {
				j := (from + k) % n
				if e.Kind == conedprism.Curve || !c.Outward() {
					ring.far[j] = v
				} else {
					ring.near[j] = v
				}
				if e.Kind == conedprism.Curve && k < len(run)-1 {
					ring.side[j] = e.Side
				}
			}
		case conedprism.Circle:
			c := b.Cones[e.Cone]
			run = all(c.At, b.level(e.End, iv{}))
			if c.Outward() {
				b.cones[e.Cone].near = run
			} else {
				b.cones[e.Cone].far = run
			}
		case conedprism.Mouth:
			c := b.Cones[e.Cone]
			run = all(c.Inner, b.level(e.End, c.Depth(c.Inner)))
			b.cones[e.Cone].near = run
			holes[e.Hole].rings[e.End] = run
		case conedprism.HoleRim:
			h := b.Holes[e.Hole]
			z := b.level(e.End, iv{})
			if e.Hole == b.Bore {
				run = all(h.Radius, z)
			} else {
				count, _, err := chords(h.Radius.Hi, b.tol, 8)
				if err != nil {
					return nil, nil, err
				}
				step := 2 * math.Pi / float64(count)
				holes[e.Hole].half = up(math.Sin(step / 2))
				for k := range count {
					c, s := unit(float64(k) * step)
					run = append(run, b.vertex([3]iv{h.Centre[0].Add(h.Radius.Mul(c)), h.Centre[1].Add(h.Radius.Mul(s)), z}))
				}
			}
			holes[e.Hole].rings[e.End] = run
		case conedprism.PostRing: // a solid's rings come in order
			p := &b.Posts[e.Post]
			run = all(p.Rings[e.Ring].Radius, b.RingHeight(p, e.Ring))
			rings[e.Post] = append(rings[e.Post], run)
		}
		b.chains = append(b.chains, run)
	}
	return holes, rings, nil
}

// segmentArea bounds the area between a chord of a circle and its arc.
func segmentArea(radius iv, half float64) float64 {
	return up(radius.Hi * radius.Hi / 2 * segment(half))
}

func (b *conedMesher) charge(facets [][3]int, bound float64) {
	for _, t := range facets {
		for _, v := range t {
			b.out.Bound[v] = max(b.out.Bound[v], bound)
		}
	}
}

// flat makes a side or an end, whose corners all lie in its plane.
func (b *conedMesher) flat(ctx context.Context, i int, f conedprism.Face) error {
	var chords [][2]int
	bound := 0.0
	for _, loop := range f.Loops {
		for _, u := range loop {
			e, run := b.Edges[u.Edge], b.chains[u.Edge]
			ends := slices.Clone(run)
			if e.From < 0 {
				ends = append(ends, run[0])
			}
			for k := range len(ends) - 1 {
				if u.Forward {
					chords = append(chords, [2]int{ends[k], ends[k+1]})
				} else {
					chords = append(chords, [2]int{ends[k+1], ends[k]})
				}
			}
			near, err := b.beside(e, run)
			if err != nil {
				return err
			}
			bound = max(bound, near)
		}
	}
	out, place := r3.NewVec(0, 0, 1), func(v int) triangulation.Point2 { return triangulation.Point2{U: b.at[v].X, V: b.at[v].Y} }
	if f.Kind == conedprism.OnSide {
		s := &b.Sides[f.Index]
		x, y := mid(s.Along[0]), mid(s.Along[1])
		out = r3.NewVec(mid(s.Normal[0]), mid(s.Normal[1]), 0)
		place = func(v int) triangulation.Point2 {
			return triangulation.Point2{U: b.at[v].X*x + b.at[v].Y*y, V: b.at[v].Z}
		}
	} else if b.facesDown(f) {
		out = r3.NewVec(0, 0, -1)
		place = func(v int) triangulation.Point2 { return triangulation.Point2{U: b.at[v].Y, V: b.at[v].X} }
	}
	facets, err := regionOf(ctx, b.at, chords, place, out, false, 0)
	if err != nil {
		return err
	}
	b.out.Facets[i] = facets
	b.charge(facets, bound)
	return nil
}

// beside charges the area between an edge of a flat face and its chords, and returns how far the edge lies from them.
func (b *conedMesher) beside(e conedprism.Edge, run []int) (float64, error) {
	bound := 0.0
	switch e.Kind {
	case conedprism.Rim, conedprism.Post:
	case conedprism.Curve:
		c := b.Cones[e.Cone]
		for k := range len(run) - 1 {
			j := (b.on[e.From] + k) % len(b.rays)
			wide := max(r3.NewVec(b.at[run[k]].X, b.at[run[k]].Y, 0).Len(), r3.NewVec(b.at[run[k+1]].X, b.at[run[k+1]].Y, 0).Len())
			off := up(c.Rise.Abs() * wide * fall(b.half[j]))
			bound = max(bound, off)
			b.out.Area += up(off * b.at[run[k]].Sub(b.at[run[k+1]]).Len())
		}
	case conedprism.Arc, conedprism.Circle:
		c := b.Cones[e.Cone]
		from, count := 0, len(run)
		if e.Kind == conedprism.Arc {
			from, count = b.on[e.From], len(run)-1
		}
		for k := range count {
			half := b.half[(from+k)%len(b.rays)]
			off := up(c.At.Hi * fall(half))
			bound = max(bound, off)
			b.out.Area += segmentArea(c.At, half)
			if !c.Outward() {
				continue
			}
			for _, p := range b.Posts {
				if p.End == c.End && !(p.Rings[0].Radius.Hi < c.At.Lo-off) {
					return 0, declined("a joined solid lies too close to a cone")
				}
			}
			for i, h := range b.Holes { // the chord must pass outside every hole in the end
				far, ok := h.Centre[0].Sq().Add(h.Centre[1].Sq()).Sqrt()
				if i != b.Bore && !(ok && far.Add(h.Radius).Hi < c.At.Lo-off) {
					return 0, declined("a hole lies too close to a cone")
				}
			}
		}
	case conedprism.PostRing:
		radius := b.Posts[e.Post].Rings[e.Ring].Radius
		for _, half := range b.half {
			bound = max(bound, up(radius.Hi*fall(half)))
			b.out.Area += segmentArea(radius, half)
		}
	case conedprism.Mouth, conedprism.HoleRim:
		h := b.Holes[e.Hole]
		for k := range run {
			half := b.holeHalf(e.Hole, k, len(run))
			bound = max(bound, up(h.Radius.Hi*fall(half)))
			b.out.Area += segmentArea(h.Radius, half)
		}
	}
	return bound, nil
}

// facesDown reports that the flat face f, an end or a wall of a joined solid, looks down the axis. Its outer loop then runs clockwise
// about the axis.
func (b *conedMesher) facesDown(f conedprism.Face) bool {
	if f.Kind == conedprism.OnPost {
		return !f.Loops[0][0].Forward
	}
	return f.Index == 0
}

// stem makes wall k of p, whose lines between the rings near and far are the solid's own. Two of them meet at the wall's tip or are
// parallel, so the facets between two rays lie in one plane, and at each height they lie under the wall by the chord alone.
func (b *conedMesher) stem(budget *proofbound.WorkBudget, i int, p *conedprism.Stem, near, far []int, k int) error {
	r0, r1 := p.Rings[k].Radius, p.Rings[k+1].Radius
	wide := iv{Lo: min(r0.Lo, r1.Lo), Hi: max(r0.Hi, r1.Hi)}
	tall := p.Rings[k+1].Out.Sub(p.Rings[k].Out).Abs()
	away := r1.Sub(r0).Abs()
	for j := range near {
		next := (j + 1) % len(near)
		x, y, z, w := near[j], near[next], far[next], far[j]
		facets := [][3]int{{x, y, z}, {x, z, w}}
		if p.End == 0 {
			facets = [][3]int{{x, z, y}, {x, w, z}}
		}
		b.out.Facets[i] = append(b.out.Facets[i], facets...)
		half := b.half[j]
		off := up(wide.Hi * fall(half))
		b.charge(facets, off)
		// The wall over half the angle a is (r0+r1)·a·√(tall²+away²), and the facets (r0+r1)·sin a·√(tall²+away²·cos²a).
		a := math.Asin(half)
		sin, cos := math.Sincos(a)
		wall, flat := a*math.Hypot(tall, away), sin*math.Hypot(tall, away*cos)
		b.out.Area += up((r0.Hi + r1.Hi) * (wall - flat + 0x1p-48*wall))
		volume := up(segmentArea(wide, half) * tall)
		b.out.Volume += volume
		v := b.out.Verts
		var err error
		if b.out.Cells, err = topo.AppendSliver(budget, b.out.Cells, v[x], v[y], v[w], v[z], up(off+2*b.move), volume, 4); err != nil {
			return err
		}
	}
	return nil
}

func (b *conedMesher) holeHalf(hole, k, count int) float64 {
	if hole == b.Bore {
		return b.half[k]
	}
	return up(math.Sin(math.Pi / float64(count)))
}

// hole makes the wall of a hole, whose lines are the cylinder's own.
func (b *conedMesher) hole(budget *proofbound.WorkBudget, i int, f conedprism.Face, r rim) error {
	low, high := r.rings[0], r.rings[1]
	n := len(low)
	if n == 0 || len(high) != n {
		return declined("a hole has no two rims")
	}
	radius := b.Holes[f.Index].Radius
	for k := range n {
		next := (k + 1) % n
		half := b.holeHalf(f.Index, k, n)
		x, y, z, w := low[k], low[next], high[next], high[k]
		facets := [][3]int{{x, z, y}, {x, w, z}}
		b.out.Facets[i] = append(b.out.Facets[i], facets...)
		off := up(radius.Hi * fall(half))
		b.charge(facets, off)
		tall := max(b.at[w].Z-b.at[x].Z, b.at[z].Z-b.at[y].Z)
		b.out.Area += up(b.at[x].Sub(b.at[y]).Len() * tall * stretch(half))
		// Beside a cone that opens from the hole the mesh is charged to the full height, which covers the part in the cone too.
		volume := up(segmentArea(radius, half) * b.Height.Hi)
		b.out.Volume += volume
		at := [4]r3.Vec{b.out.Verts[x], b.out.Verts[y], b.out.Verts[w], b.out.Verts[z]}
		if f.Index == b.Bore {
			for _, c := range b.cones { // such a part goes up to the end
				if c.near[k] == x || c.near[k] == w {
					at = b.full(at)
				}
			}
		}
		var err error
		if b.out.Cells, err = topo.AppendSliver(budget, b.out.Cells, at[0], at[1], at[2], at[3], up(off+2*b.move), volume, 4); err != nil {
			return err
		}
	}
	return nil
}

// full moves the lower two of at down to the lower end and the other two up to the upper end.
func (b *conedMesher) full(at [4]r3.Vec) [4]r3.Vec {
	axis, tall := b.Frame.Axis(2), mid(b.Height)
	for k, p := range at {
		z := b.Frame.Held(p).Z
		if k < 2 {
			at[k] = p.Sub(axis.Scale(z))
		} else {
			at[k] = p.Add(axis.Scale(tall - z))
		}
	}
	return at
}

// markCone names the face of the facets between two rays.
func (b *conedMesher) markCone(i int, f conedprism.Face) {
	ring := &b.cones[f.Index]
	for _, loop := range f.Loops {
		for _, u := range loop {
			e := b.Edges[u.Edge]
			switch e.Kind {
			case conedprism.Mouth:
				for j := range ring.face {
					ring.face[j] = i
				}
			case conedprism.Curve:
				for k := range len(b.chains[u.Edge]) - 1 {
					ring.face[(b.on[e.From]+k)%len(b.rays)] = i
				}
			case conedprism.Rim, conedprism.Post, conedprism.Arc, conedprism.Circle, conedprism.HoleRim, conedprism.PostRing:
			}
		}
	}
}

// cone makes the facets of cone i. Two lines of a cone meet at its tip, so the four corners on two rays lie in one plane, and
// both facets between them have one slope.
func (b *conedMesher) cone(budget *proofbound.WorkBudget, i int) error {
	c, ring, n := b.Cones[i], b.cones[i], len(b.rays)
	near := c.At
	if !c.Outward() {
		near = c.Inner
	}
	depth := func(v int) iv {
		z := intervaljet.Point(b.at[v].Z)
		if c.End == 1 {
			z = b.Height.Sub(z)
		}
		return z
	}
	flat := func(v int) [2]iv { return [2]iv{intervaljet.Point(b.at[v].X), intervaljet.Point(b.at[v].Y)} }
	t := c.Rise.Abs()
	for j := range n {
		if ring.face[j] < 0 {
			continue
		}
		next := (j + 1) % n
		v := [4]int{ring.near[j], ring.far[j], ring.far[next], ring.near[next]}
		if slices.Min(v[:]) < 0 {
			return declined("a ray misses a cone")
		}
		var held, shade iv // the volume between the end and the facets, and the area of their shade on the end
		var facets [][3]int
		for _, f := range [2][3]int{{v[0], v[1], v[2]}, {v[0], v[2], v[3]}} {
			if f[0] == f[1] || f[1] == f[2] || f[2] == f[0] {
				continue
			}
			p, q, r := flat(f[0]), flat(f[1]), flat(f[2])
			area := over(minus(q, p), minus(r, p))
			if !(area.Lo > 0) {
				return declined("a facet of a cone comes out turned over")
			}
			third, _ := depth(f[0]).Add(depth(f[1])).Add(depth(f[2])).Div(intervaljet.Point(3))
			shade, held = shade.Add(area), held.Add(area.Mul(third))
			if c.End == 0 {
				f[1], f[2] = f[2], f[1]
			}
			facets = append(facets, f)
		}
		half := b.half[j]
		b.out.Facets[ring.face[j]] = append(b.out.Facets[ring.face[j]], facets...)
		wide := c.At.Hi
		for _, k := range v {
			wide = max(wide, r3.NewVec(b.at[k].X, b.at[k].Y, 0).Len())
		}
		sag := up(wide * fall(half))
		b.charge(facets, up(sag*coneOff(c.Rise)))

		// Over their shade the facets are steeper than the cone by the cosine of half the angle between the rays. Between a circle
		// and its chord only one of the two lies.
		slant := math.Sqrt(1 + t*t)
		b.out.Area += up(shade.Hi*t*t*up(half*half/(1-half*half))/(2*slant)) + up(slant*segmentArea(near, half))
		if ring.side[j] < 0 {
			b.out.Area += up(slant * segmentArea(c.At, half))
		}

		// The depth below the end is a convex function for a cone that falls away from the axis, and the facets have it right on
		// the rays. So they lie below the cone everywhere, or above it everywhere for a cone that opens from a hole, and the
		// volume between is the difference of the two volumes.
		turn, ok := intervaljet.Turn(over2(b.rays[j].dir, b.rays[next].dir), along2(b.rays[j].dir, b.rays[next].dir))
		if !ok {
			return declined("two rays are too close")
		}
		true1, _ := c.Ring().Mul(turn).Div(intervaljet.Pi().Mul(intervaljet.Point(2)))
		if s := ring.side[j]; s >= 0 {
			side := &b.Sides[s]
			_, x0, ok0 := b.meets(b.rays[j], side)
			_, x1, ok1 := b.meets(b.rays[next], side)
			part, okPart := c.Sector(side, [2]iv{x0, x1})
			if !ok0 || !ok1 || !okPart {
				return declined("a cone has no volume beside a side")
			}
			true1 = true1.Add(part)
		}
		volume := held.Sub(true1)
		if !c.Outward() {
			// The facets start at the chord of the hole's circle, and the cone at the circle itself.
			volume = volume.Neg().Add(intervaljet.Point(segmentArea(near, half)).Mul(c.Depth(near)))
		}
		if !(volume.Hi > -0x1p-40*held.Hi) {
			return declined("a cone lies on the wrong side of its facets")
		}
		charge := up(max(volume.Hi, 0))
		b.out.Volume += charge
		var err error
		if b.out.Cells, err = topo.AppendSliver(budget, b.out.Cells, b.out.Verts[v[0]], b.out.Verts[v[3]], b.out.Verts[v[1]], b.out.Verts[v[2]],
			up(sag*(1+t)+2*b.move), charge, 1); err != nil {
			return err
		}
	}
	return nil
}

func minus(a, b [2]iv) [2]iv { return [2]iv{a[0].Sub(b[0]), a[1].Sub(b[1])} }

func over2(a, b [2]iv) iv { return a[0].Mul(b[1]).Sub(a[1].Mul(b[0])) }

func along2(a, b [2]iv) iv { return a[0].Mul(b[0]).Add(a[1].Mul(b[1])) }

// over is the area of the triangle with the sides a and b.
func over(a, b [2]iv) iv { return over2(a, b).Mul(intervaljet.Point(0.5)) }

// finish states the bounds of the whole mesh, whose held corners are at most move from their true places.
func (b *conedMesher) finish(budget *proofbound.WorkBudget) (*Mesh, error) {
	out := &b.out
	facets := slices.Concat(out.Facets...)
	area, err := proofbound.PerturbedAreaUpperWithBudget(budget, out.Verts, facets, b.move)
	if err != nil {
		return nil, err
	}
	out.Rest = proofbound.SweptVolumeAllow(b.move, area)
	out.Volume = proofbound.AbsSumUpper(up(out.Volume), out.Rest)
	for _, t := range facets {
		p, u, v := b.at[t[0]], b.at[t[1]], b.at[t[2]]
		out.Area += 2*b.move*(u.Sub(p).Len()+v.Sub(u).Len()+p.Sub(v).Len()) + 16*b.move*b.move
	}
	out.Area, out.move, out.whole = up(out.Area), b.move, true
	for i := range out.Bound {
		out.Bound[i] = up(out.Bound[i] + b.move)
	}
	for i := range out.Facets {
		out.order = append(out.order, i)
	}
	if proofbound.IsNonFinite(out.Volume + out.Area) {
		return nil, declined("the mesh has no finite bound")
	}
	return out, nil
}
