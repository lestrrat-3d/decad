package crossprism

import (
	"cmp"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// This file reads each outline as a stack of slabs in w, with one wall at each end of every slice, and clips it to the
// other extrusion's length (agent-docs/cross-extrusion-design.md §3). Coordinates stay rational. The only other numbers
// are square roots, which are enclosed.

// mark is a coordinate: exact where q is set, the root named by surd where that is set, and within err of f in every case.
type mark struct {
	q      *big.Rat
	surd   *surd
	f, err float64
}

// surd is mid + up·√square.
type surd struct {
	mid, square *big.Rat
	up          float64
}

func markOf(q *big.Rat) mark {
	f, same := q.Float64()
	if same {
		return mark{q: q, f: f}
	}
	return mark{q: q, f: f, err: intervaljet.Up(math.Abs(f) * 0x1p-52)}
}

func markIn(x iv) mark {
	f := x.Lo + (x.Hi-x.Lo)/2
	return mark{f: f, err: intervaljet.Up(max(x.Hi-f, f-x.Lo))}
}

func (m mark) iv() iv {
	if m.err == 0 {
		return pt(m.f)
	}
	return iv{Lo: intervaljet.Down(m.f - m.err), Hi: intervaljet.Up(m.f + m.err)}
}

func (m mark) held() Coordinate { return Coordinate{Value: m.f, Error: m.err} }

// curve is a wall's source line or quarter circle.
type curve struct {
	flat     bool
	at, mid  *big.Rat // the wall's v, or the circle's center
	radius   float64
	sign, up float64 // the sides of the center, in v and in w, the quarter lies on
	carrier  int
	faces    []int
	moved    float64 // how far the held curve is from the recorded one
}

// side is a curve over one slab. ends holds what it is known to reach at the slab's two ends, where that is exact.
type side struct {
	*curve
	ends [2]*mark
	pole int
}

// flat is a level stretch of an outline.
type flat struct {
	at, from, to mark
	face         int
}

// outline is the clipped section of one extrusion. Slab i lies between levels i and i+1, and holds its low and high wall.
type outline struct {
	levels []mark
	slabs  [][2]side
	flats  []flat
}

// gates holds what the admission of one pair has proven so far.
type gates struct {
	seat    seat
	pad     float64
	delta   float64
	carrier int
}

// compare orders two coordinates. ok is false where they are neither the same nor proven apart.
func (g *gates) compare(a, b mark) (order int, ok bool) {
	if a.q != nil && b.q != nil && a.q.Cmp(b.q) == 0 {
		return 0, true
	}
	if a.surd != nil && b.surd != nil && a.surd.up == b.surd.up && a.surd.mid.Cmp(b.surd.mid) == 0 &&
		a.surd.square.Cmp(b.surd.square) == 0 {
		return 0, true
	}
	if !(math.Abs(a.f-b.f) > g.pad+a.err+b.err) {
		return 0, false
	}
	return cmp.Compare(a.f, b.f), true
}

// at encloses where s stands at the given end of its slab, which is at level.
func (g *gates) at(s side, end int, level mark) mark {
	if s.flat {
		return markOf(s.at)
	}
	if s.ends[end] != nil {
		return *s.ends[end]
	}
	return s.crossing(s.sign, level)
}

// half encloses √(radius² − (x − mid)²), with room for the curve's own displacement.
func (c *curve) half(x, mid iv) iv {
	away := x.Sub(mid)
	room := pt(c.radius).Sub(away).Mul(pt(c.radius).Add(away))
	slack := intervaljet.Up(4 * c.radius * c.moved)
	root, _ := iv{Lo: max(0, room.Lo-slack), Hi: max(0, room.Hi+slack)}.Sqrt()
	return root
}

// crossing encloses where the circle stands at x, on the side that sign names.
func (c *curve) crossing(sign float64, x mark) mark {
	return markIn(markOf(c.at).iv().Add(c.half(x.iv(), markOf(c.mid).iv()).Mul(pt(sign))))
}

// apart proves that the two walls of a slab meet nowhere but at its ends, which the caller compares. Between two walls
// that are flat or bulge, the gap is least at an end. Else the slab is halved until each part keeps the walls apart, or
// has the gap grow one way from an end where it is proven.
func (g *gates) apart(s [2]side, low, high mark) bool {
	if (s[0].flat || s[0].sign < 0) && (s[1].flat || s[1].sign > 0) {
		return true
	}
	var at, mid [2]iv
	for k := range s {
		at[k] = markOf(s[k].at).iv()
		if !s[k].flat {
			mid[k] = markOf(s[k].mid).iv()
		}
	}
	// gap encloses the gap over x and its rate, where that is bounded.
	gap := func(x iv) (size, rate iv, steady bool) {
		var place, slope [2]iv
		steady = true
		for k := range s {
			place[k] = at[k]
			if s[k].flat {
				continue
			}
			half := s[k].half(x, mid[k])
			place[k] = at[k].Add(half.Mul(pt(s[k].sign)))
			var ok bool
			slope[k], ok = x.Sub(mid[k]).Mul(pt(-s[k].sign)).Div(half)
			steady = steady && ok
		}
		return place[1].Sub(place[0]), slope[1].Sub(slope[0]), steady
	}
	proven := func(x iv) bool {
		size, _, _ := gap(x)
		return size.Lo > g.pad
	}
	whole := iv{Lo: low.iv().Lo, Hi: high.iv().Hi}
	open := []iv{whole}
	for cells := 0; len(open) != 0; cells++ {
		if cells > mostParts {
			return false
		}
		x := open[len(open)-1]
		open = open[:len(open)-1]
		size, rate, steady := gap(x)
		switch {
		case size.Lo > g.pad:
			continue
		case steady && rate.Lo > 0 && (x.Lo == whole.Lo || proven(pt(x.Lo))):
			continue
		case steady && rate.Hi < 0 && (x.Hi == whole.Hi || proven(pt(x.Hi))):
			continue
		}
		middle := x.Lo + (x.Hi-x.Lo)/2
		open = append(open, iv{Lo: x.Lo, Hi: middle}, iv{Lo: middle, Hi: x.Hi})
	}
	return true
}

// mostParts is how many parts of a slab apart reads before it gives the pair up.
const mostParts = 1 << 9

// frame2 maps an operand's section into (across, w), where across is v for the first extrusion and u for the second. A
// mirrored map walks the loop backwards, which keeps the material on the left.
type frame2 struct {
	across, rise int // which section coordinate each one reads
	place        [3]place
	mirrored     bool
}

func (g *gates) frames() (frame2, frame2) {
	still := place{sign: 1, off: new(big.Rat)}
	first := frame2{across: g.seat.v, rise: 1 - g.seat.v, place: [3]place{still, still, still}, mirrored: g.seat.v == 1}
	second := frame2{across: 0, rise: 1, place: g.seat.place}
	if g.seat.axis[1] == 2 {
		second.across, second.rise = 1, 0
	}
	second.mirrored = (second.across == 1) != (g.seat.place[0].sign*g.seat.place[1].sign < 0)
	return first, second
}

func (f frame2) point(x, y float64) (across, rise *big.Rat) {
	c := [2]float64{x, y}
	return f.place[f.across].of(c[f.across]), f.place[f.rise].of(c[f.rise])
}

// caps are the two ends of an extrusion along its sweep, the lower first, with the names of their faces.
func (f frame2) caps(o operand, names int) [2]side {
	n := names + len(o.walks)
	out := [2]side{
		{curve: &curve{flat: true, at: f.place[2].of(o.prism.Z0), faces: []int{n}}},
		{curve: &curve{flat: true, at: f.place[2].of(o.prism.Z1), faces: []int{n + 1}}},
	}
	if f.place[2].sign < 0 {
		out[0], out[1] = out[1], out[0]
	}
	return out
}

func (g *gates) outlines(a, b operand) (*outline, *outline, bool) {
	fa, fb := g.frames()
	capsA, capsB := fa.caps(a, 0), fb.caps(b, len(a.names))
	reach := g.seat.reach
	for _, o := range []operand{a, b} {
		reach = max(reach, math.Abs(o.prism.Z0)+g.seat.reach, math.Abs(o.prism.Z1)+g.seat.reach)
		for _, w := range o.walks {
			for _, x := range []float64{w.StartU, w.StartV, w.EndU, w.EndV, math.Abs(w.CU) + w.Radius, math.Abs(w.CV) + w.Radius} {
				reach = max(reach, math.Abs(x)+g.seat.reach)
			}
		}
	}
	if !(reach < 0x1p100) {
		return nil, nil, false
	}
	g.pad, g.delta = reach*apart, 0
	for _, c := range [][2]side{capsA, capsB} {
		for i := range c {
			c[i].carrier = g.carrier
			g.carrier++
		}
	}
	p, okP := g.read(a, fa, 0, reach)
	q, okQ := g.read(b, fb, len(a.names), reach)
	if !okP || !okQ || !(g.delta <= reach*snap*8) {
		return nil, nil, false
	}
	return p, q, g.clip(p, capsB) && g.clip(q, capsA)
}

// piece is one wall of an unclipped outline, with the levels of its two ends.
type piece struct {
	side
	from, to mark
	high     bool // the material lies at smaller coordinates
}

func (g *gates) read(o operand, f frame2, names int, reach float64) (*outline, bool) {
	var pieces []piece
	out := new(outline)
	n := len(o.walks)
	for i, w := range o.walks {
		next := o.walks[(i+1)%n]
		if n > 1 && (w.Closed || w.EndU != next.StartU || w.EndV != next.StartV) {
			return nil, false
		}
		g.carrier++
		face := names + i
		if w.IsCircular() {
			if !g.arc(&pieces, w.SegmentWalk, f, face, reach) {
				return nil, false
			}
			continue
		}
		a0, w0 := f.point(w.StartU, w.StartV)
		a1, w1 := f.point(w.EndU, w.EndV)
		if f.mirrored {
			a0, w0, a1, w1 = a1, w1, a0, w0
		}
		switch {
		case a0.Cmp(a1) == 0 && w0.Cmp(w1) != 0:
			wall := &curve{flat: true, at: a0, carrier: g.carrier, faces: []int{face}}
			p := piece{curve: wall, from: markOf(w0), to: markOf(w1), high: true}
			if w0.Cmp(w1) > 0 {
				p.from, p.to, p.high = p.to, p.from, false
			}
			pieces = append(pieces, p)
		case w0.Cmp(w1) == 0 && a0.Cmp(a1) != 0:
			s := flat{at: markOf(w0), from: markOf(a0), to: markOf(a1), face: face}
			if s.from.f > s.to.f {
				s.from, s.to = s.to, s.from
			}
			out.flats = append(out.flats, s)
		default:
			return nil, false
		}
	}
	for _, p := range pieces {
		out.levels = append(out.levels, p.from, p.to)
	}
	var ok bool
	if out.levels, ok = g.sorted(out.levels); !ok || len(out.levels) < 2 {
		return nil, false
	}
	for i := range len(out.levels) - 1 {
		var slab [2]side
		middle := out.levels[i].f/2 + out.levels[i+1].f/2
		for _, p := range pieces {
			if p.from.f > middle || p.to.f < middle {
				continue
			}
			k := 0
			if p.high {
				k = 1
			}
			if slab[k].curve != nil {
				return nil, false // a slice of several parts
			}
			s := p.side
			g.trim(&s, p.from, p.to, out.levels[i], out.levels[i+1])
			slab[k] = s
		}
		if slab[0].curve == nil || slab[1].curve == nil {
			return nil, false
		}
		out.slabs = append(out.slabs, slab)
	}
	return out, true
}

// trim drops what s holds of an end that is not the slab's.
func (g *gates) trim(s *side, from, to, low, high mark) {
	if low.f != from.f {
		s.ends[0] = nil
		if s.pole < 0 {
			s.pole = 0
		}
	}
	if high.f != to.f {
		s.ends[1] = nil
		if s.pole > 0 {
			s.pole = 0
		}
	}
}

// sorted orders marks and drops repeats.
func (g *gates) sorted(marks []mark) ([]mark, bool) {
	slices.SortStableFunc(marks, func(a, b mark) int { return cmp.Compare(a.f, b.f) })
	var out []mark
	for _, m := range marks {
		if len(out) != 0 {
			order, ok := g.compare(out[len(out)-1], m)
			if !ok {
				return nil, false
			}
			if order == 0 {
				continue
			}
		}
		out = append(out, m)
	}
	return out, true
}

// arc splits a round wall at the quarters of its circle. A recorded end at a quarter, to rounding, is that quarter.
func (g *gates) arc(pieces *[]piece, w survey2d.SegmentWalk, f frame2, face int, reach float64) bool {
	if !(w.Radius > 64*g.pad) {
		return false
	}
	ca, cw := f.point(w.CU, w.CV)
	radius := exact(w.Radius)
	quarter := func(k int) [2]*big.Rat {
		at := [2]*big.Rat{new(big.Rat).Set(ca), new(big.Rat).Set(cw)}
		i := k & 1
		if k&2 == 0 {
			at[i].Add(at[i], radius)
		} else {
			at[i].Sub(at[i], radius)
		}
		return at
	}
	center := [2]iv{markOf(ca).iv(), markOf(cw).iv()}
	moved := intervaljet.Up(w.RadiusBound + center[0].Width() + center[1].Width())
	// station reads a point as 2k at quarter k, and as 2k+1 between quarters k and k+1.
	station := func(a, r *big.Rat) (int, bool) {
		da, dw := markOf(a).iv().Sub(center[0]), markOf(r).iv().Sub(center[1])
		away, _ := da.Sq().Add(dw.Sq()).Sqrt()
		off := away.Sub(pt(w.Radius)).Abs()
		if !(off <= reach*snap) {
			return 0, false
		}
		moved = intervaljet.Up(moved + off)
		for k := range 4 {
			q := quarter(k)
			x, y := markOf(a).iv().Sub(markOf(q[0]).iv()).Abs(), markOf(r).iv().Sub(markOf(q[1]).iv()).Abs()
			if x+y <= reach*snap {
				moved = intervaljet.Up(moved + 2*(x+y))
				return 2 * k, true
			}
			if x+y <= 4*g.pad {
				return 0, false
			}
		}
		switch {
		case da.Lo > 0 && dw.Lo > 0:
			return 1, true
		case da.Hi < 0 && dw.Lo > 0:
			return 3, true
		case da.Hi < 0 && dw.Hi < 0:
			return 5, true
		case da.Lo > 0 && dw.Hi < 0:
			return 7, true
		}
		return 0, false
	}
	// A mirrored map turns the walk's sense over, and walking back turns it over again, so the walk with the material on
	// its left keeps the recorded sense.
	ccw := w.Th1 > w.Th0
	first, last := 0, 8
	var from, to [2]*big.Rat
	if !w.Closed {
		s0, s1 := [2]float64{w.StartU, w.StartV}, [2]float64{w.EndU, w.EndV}
		if f.mirrored == ccw { // from is where the counterclockwise way over the arc in (across, w) starts
			s0, s1 = s1, s0
		}
		from[0], from[1] = f.point(s0[0], s0[1])
		to[0], to[1] = f.point(s1[0], s1[1])
		var ok0, ok1 bool
		first, ok0 = station(from[0], from[1])
		last, ok1 = station(to[0], to[1])
		if !ok0 || !ok1 || first == last && first%2 == 0 {
			return false
		}
		if last < first || last == first && math.Abs(w.Th1-w.Th0) > math.Pi {
			last += 8
		}
	} else {
		from, to = quarter(0), quarter(0)
	}
	g.delta = intervaljet.Up(g.delta + moved)
	for at := first; ; {
		next := (at/2 + 1) * 2
		k := (at / 2) % 4 // the quarter of the circle from k to k+1
		a, b := from, to
		if at != first {
			a = quarter(at / 2 % 4)
		}
		if next < last {
			b = quarter(next / 2 % 4)
		}
		c := &curve{at: ca, mid: cw, radius: w.Radius, sign: 1, up: 1, carrier: g.carrier, faces: []int{face}, moved: moved}
		if k == 1 || k == 2 {
			c.sign = -1
		}
		if k >= 2 {
			c.up = -1
		}
		p := piece{curve: c}
		rising := c.sign > 0 // w grows along the counterclockwise walk on the right of the center
		low, high := a, b
		if !rising {
			low, high = b, a
		}
		ml, mh := markOf(low[0]), markOf(high[0])
		p.from, p.to, p.ends = markOf(low[1]), markOf(high[1]), [2]*mark{&ml, &mh}
		// Quarters 1 and 3 are the circle's top and bottom.
		if starts, ends := at%2 == 0, next <= last; k == 0 && ends || k == 1 && starts {
			p.pole = 1
		} else if k == 2 && ends || k == 3 && starts {
			p.pole = -1
		}
		p.high = rising == ccw
		if order, ok := g.compare(p.from, p.to); !ok || order >= 0 {
			return false
		}
		*pieces = append(*pieces, p)
		if next >= last {
			return true
		}
		at = next
	}
}

// stateOf is the middle of x and how far x reaches from it.
func stateOf(x iv) (float64, float64) {
	m := markIn(x)
	return m.f, m.err
}
