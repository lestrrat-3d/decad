package conedprism

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/boredshaft"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
)

// This file states what the cones take in closed form (agent-docs/coned-prism-design.md §4).

// pi encloses π.
var pi = intervaljet.Pi()

// part is x/n.
func part(x iv, n float64) iv {
	out, _ := x.Div(pt(n))
	return out
}

func cube(x iv) iv { return x.Sq().Mul(x) }

// reading holds the integrals over a part of a side from x[0] to x[1] that every figure is made of.
type reading struct {
	run    iv // of dx
	radius iv // of the distance from the axis, over x
	turn   iv // of the angle about the axis
}

func (s *Side) read(x [2]iv) (reading, bool) {
	out := reading{run: x[1].Sub(x[0])}
	// ∫√(off²+x²)dx = (x·radius + off²·arsinh(x/off))/2
	var ends [2]iv
	for k := range x {
		share, ok := x[k].Div(s.Off)
		if !ok {
			return out, false
		}
		grow, ok := intervaljet.Arsinh(share)
		if !ok {
			return out, false
		}
		ends[k] = x[k].Mul(s.Radius(x[k])).Add(s.Off.Sq().Mul(grow))
	}
	out.radius = part(ends[1].Sub(ends[0]), 2)
	var ok bool
	out.turn, ok = intervaljet.Turn(s.Off.Mul(out.run), s.Off.Sq().Add(x[0].Mul(x[1])))
	return out, ok
}

// taken is what a cone removes: its volume, and the volume's first moments about the axis and from the cone's end.
type taken struct {
	volume iv
	moment [2]iv
	rise   iv
}

// Sector is the volume between the end and the cone over the sector of the section from the circle At to the part x of side s.
// Inside the circle it counts as less than nothing.
func (c *Cone) Sector(s *Side, x [2]iv) (iv, bool) {
	r, ok := s.read(x)
	return c.sector(s, r), ok
}

// sector is the integral of Rise·(ρ − At) over the sector: with b = At, that of Rise·(R³/3 − b·R²/2 + b³/6) over the angle, where
// the integral of R³ is Off·∫R dx and that of R² is Off·∫dx.
func (c *Cone) sector(s *Side, r reading) iv {
	sum := part(s.Off.Mul(r.radius), 3).Sub(part(c.At.Mul(s.Off).Mul(r.run), 2)).Add(part(cube(c.At).Mul(r.turn), 6))
	return c.Rise.Mul(sum)
}

// Ring is the volume over the whole ring from the hole's wall to the circle At, for a cone that opens from a hole.
func (c *Cone) Ring() iv {
	if c.Outward() {
		return iv{}
	}
	return c.ring().volume
}

func (c *Cone) ring() taken {
	a, b := c.Inner, c.At
	a2, b2, a3, b3 := a.Sq(), b.Sq(), cube(a), cube(b)
	// ∫(ρ − b)ρ dρ and ∫(ρ − b)²ρ dρ from a to b
	first := part(a3, 3).Sub(part(b.Mul(a2), 2)).Add(part(b3, 6)).Neg()
	second := part(b2.Sq(), 12).Sub(part(a2.Sq(), 4)).Add(part(pt(2).Mul(b).Mul(a3), 3)).Sub(part(b2.Mul(a2), 2))
	return taken{volume: pi.Mul(pt(2)).Mul(c.Rise).Mul(first), rise: pi.Mul(c.Rise.Sq()).Mul(second)}
}

// taken integrates all that c removes. The inside of the circle At has its centroid on the axis, so a cone in a hole takes the
// whole ring less what of it lies beyond the sides.
func (l *Layout) taken(ci int) (taken, bool) {
	c := &l.Cones[ci]
	var out taken
	if !c.Outward() {
		out = c.ring()
	}
	b := c.At
	b2 := b.Sq()
	for i := range l.Sides {
		s := &l.Sides[i]
		for _, x := range s.Spans[c.End] {
			if x.Cone != ci {
				continue
			}
			r, ok := s.read(x.X)
			if !ok {
				return out, false
			}
			out.volume = out.volume.Add(c.sector(s, r))
			h, h2 := s.Off, s.Off.Sq()
			r0, r1 := s.Radius(x.X[0]), s.Radius(x.X[1])
			// Over the angle, the integrals of (cos, sin)·(R⁴/4 − b·R³/3 + b⁴/12), with the cosine along Normal.
			cos0, ok0 := h.Div(r0)
			cos1, ok1 := h.Div(r1)
			sin0, _ := x.X[0].Div(r0)
			sin1, _ := x.X[1].Div(r1)
			if !ok0 || !ok1 {
				return out, false
			}
			last := part(b2.Sq(), 12)
			away := part(h2.Mul(r.radius), 4).Sub(part(b.Mul(h2).Mul(r.run), 3)).Add(last.Mul(sin1.Sub(sin0)))
			squares := x.X[1].Sq().Sub(x.X[0].Sq())
			beside := part(h.Mul(cube(r1).Sub(cube(r0))), 12).Sub(part(b.Mul(h).Mul(squares), 6)).Sub(last.Mul(cos1.Sub(cos0)))
			for k := range out.moment {
				out.moment[k] = out.moment[k].Add(c.Rise.Mul(away.Mul(s.Normal[k]).Add(beside.Mul(s.Along[k]))))
			}
			// Half the integral of the depth's square: Rise²/2·(R⁴/4 − 2b·R³/3 + b²·R²/2 − b⁴/12) over the angle.
			fourth := h.Mul(h2.Mul(r.run).Add(part(cube(x.X[1]).Sub(cube(x.X[0])), 3)))
			square := part(fourth, 4).Sub(part(pt(2).Mul(b).Mul(h).Mul(r.radius), 3)).Add(part(b2.Mul(h).Mul(r.run), 2)).Sub(last.Mul(r.turn))
			out.rise = out.rise.Add(part(c.Rise.Sq().Mul(square), 2))
		}
	}
	return out, out.volume.Lo > 0
}

// slant is how much larger a cone is than its projection on the end.
func (c *Cone) slant() iv {
	s, _ := pt(1).Add(c.Rise.Sq()).Sqrt()
	return s
}

// bare is the area that the cone c takes of side s over x.
func (c *Cone) bare(r reading) iv { return c.Rise.Mul(r.radius.Sub(c.At.Mul(r.run))) }

// turnOf encloses the angle that an Arc covers.
func (l *Layout) turnOf(e Edge) (iv, bool) {
	a, b := l.Corners[e.From].At, l.Corners[e.To].At
	p, q := [2]iv{a[0], a[1]}, [2]iv{b[0], b[1]}
	if l.turn(e) > math.Pi {
		turn, ok := intervaljet.Turn(cross(q, p), dot(q, p))
		return pi.Mul(pt(2)).Sub(turn), ok
	}
	return intervaljet.Turn(cross(p, q), dot(p, q))
}

// plan is the area that the loops of a part of an end or of a cone enclose, seen along the axis.
func (l *Layout) plan(f Face) (iv, bool) {
	var sum iv
	for _, loop := range f.Loops {
		for _, u := range loop {
			e := l.Edges[u.Edge]
			var piece iv
			switch e.Kind {
			case Rim, Curve:
				s := &l.Sides[e.Side]
				x := s.Spans[e.End][e.Span].X
				piece = part(s.Off.Mul(x[1].Sub(x[0])), 2)
			case Arc:
				turn, ok := l.turnOf(e)
				if !ok {
					return sum, false
				}
				piece = part(l.Cones[e.Cone].At.Sq().Mul(turn), 2)
			case Circle:
				piece = pi.Mul(l.Cones[e.Cone].At.Sq())
			case Mouth, HoleRim:
				piece = pi.Mul(l.Holes[e.Hole].Radius.Sq())
			case PostRing:
				piece = pi.Mul(l.Posts[e.Post].Rings[e.Ring].Radius.Sq())
			case Post:
				return sum, false
			}
			if !u.Forward {
				piece = piece.Neg()
			}
			sum = sum.Add(piece)
		}
	}
	end := f.Index
	if f.Kind == OnCone {
		end = l.Cones[f.Index].End
	}
	if end == 0 {
		sum = sum.Neg()
	}
	return sum, sum.Lo > 0
}

// curveLength encloses the length of the curve that c leaves on side s over x. Its slope at x is Rise·x/R, so the length is the
// integral of √(1 + Rise²·x²/(off² + x²)). Taylor's theorem encloses each cell's share.
func (c *Cone) curveLength(s *Side, x [2]iv) (iv, bool) {
	from, span := x[0], x[1].Sub(x[0])
	if !(span.Lo > 0) {
		return iv{}, false
	}
	off, rise := boredshaft.SeriesConst(s.Off.Sq()), c.Rise.Sq()
	read := func(t iv) (boredshaft.Series, bool) {
		at := boredshaft.SeriesConst(from).Add(boredshaft.SeriesVar(t).Scale(span))
		square := at.Mul(at)
		share, ok := square.Scale(rise).Div(off.Add(square))
		if !ok {
			return share, false
		}
		return boredshaft.SeriesConst(pt(1)).Add(share).Sqrt()
	}
	const (
		finest = 0x1p-9
		small  = 0x1p-40
	)
	var sum iv
	var add func(lo, h float64) bool
	add = func(lo, h float64) bool {
		over, ok := read(iv{Lo: lo, Hi: lo + h})
		power := h / 2
		var weight iv
		for range boredshaft.Order {
			power *= h / 2
		}
		weight, _ = pt(2 * power).Div(pt(boredshaft.Order + 1))
		rest := over[boredshaft.Order].Mul(weight)
		if (!ok || rest.Width() > small*h) && h > finest {
			return add(lo, h/2) && add(lo+h/2, h/2)
		}
		at, okAt := read(pt(lo + h/2))
		if !ok || !okAt {
			return false
		}
		power = h / 2
		for n := 0; n < boredshaft.Order; n += 2 {
			w, _ := pt(2 * power).Div(pt(float64(n + 1)))
			sum = sum.Add(at[n].Mul(w))
			power *= h / 2 * (h / 2)
		}
		sum = sum.Add(rest)
		return true
	}
	for i := range 4 {
		if !add(float64(i)/4, 0.25) {
			return iv{}, false
		}
	}
	out := sum.Mul(span)
	return out, out.Lo > 0 && !math.IsInf(out.Hi, 0)
}
