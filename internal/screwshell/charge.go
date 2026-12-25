package screwshell

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
)

type interval = intervaljet.Interval

// point is the exact number x.
func point(x float64) interval { return intervaljet.Point(x) }

// twoPi encloses 2π: the float is the nearest one.
var twoPi = interval{Lo: intervaljet.Down(2 * math.Pi), Hi: intervaljet.Up(2 * math.Pi)}

// sumUp is an upper bound on a + b.
func sumUp(a, b float64) float64 { return intervaljet.Up(a + b) }

// charge is what one facet adds to the bounds, each rounded up: the distance its corners answer for, the volume it
// sweeps and the area it misreads.
type charge struct{ dep, vol, area float64 }

var unbounded = charge{math.Inf(1), math.Inf(1), math.Inf(1)}

// charger works out charges in outward-rounded intervals. A corner's exact reference has the radius and the height the
// shell worked out in floats, give or take exact, and the angle it holds. The held corner lies within round of it.
type charger struct {
	in    Input
	exact float64     // the rounding of a reference's radius and height
	moved float64     // the corners' rounding, with the slide along the steepest wall it stands for
	slope [4]interval // the radius's rate per unit of height on each wall
	near  [4]interval // the steepest rate, in size, on or beside each wall: a match can cross the wall's edge
	lead  interval    // P/2π
	seen  map[[3]int]charge
}

func newCharger(in Input) *charger {
	c := &charger{in: in, lead: over(point(in.P), twoPi), seen: map[[3]int]charge{}}
	for i := range 3 {
		dr := point(in.Q[i+1][0]).Sub(point(in.Q[i][0]))
		c.slope[i] = over(dr, point(in.Q[i+1][1]).Sub(point(in.Q[i][1])))
	}
	c.slope[Root], c.slope[Land] = point(0), point(0)
	steepest := 0.0
	for i := range 4 {
		c.near[i] = point(max(c.slope[i].Abs(), c.slope[(i+3)%4].Abs(), c.slope[(i+1)%4].Abs()))
		steepest = max(steepest, c.near[i].Hi)
	}
	c.exact = intervaljet.Up(in.floats() * intervaljet.Up(1+steepest))
	c.moved = intervaljet.Up(in.round() * intervaljet.Up(2+steepest))
	return c
}

// over is a/b, or the whole line where b may be zero.
func over(a, b interval) interval {
	if q, ok := a.Div(b); ok {
		return q
	}
	return interval{Lo: math.Inf(-1), Hi: math.Inf(1)}
}

// root is the square root of a value known to be non-negative.
func root(a interval) interval {
	if q, ok := a.Sqrt(); ok {
		return q
	}
	return interval{Lo: 0, Hi: math.Inf(1)}
}

// about is the exact number a float that carries rounding stands for.
func (c *charger) about(x float64) interval {
	return interval{Lo: intervaljet.Down(x - c.exact), Hi: intervaljet.Up(x + c.exact)}
}

// angle is the angle from station a to station b, in radians, less whole turns.
func angle(a, b float64) interval {
	return point(b).Sub(point(a)).Sub(point(math.Round(b - a))).Mul(twoPi)
}

// sincos encloses the sine and cosine of an angle from zero to one radian by their alternating series.
func sincos(x interval) (interval, interval) {
	if !(x.Lo >= -1e-9) || !(x.Hi <= 1) {
		return interval{Lo: -1, Hi: 1}, interval{Lo: -1, Hi: 1}
	}
	x2 := x.Sq()
	series := func(first interval, k float64) interval {
		// Four terms, and the size of the fifth, which bounds the rest.
		sum, term := first, first
		for i := range 3 {
			d := k + 2*float64(i)
			term = over(term.Mul(x2), point(d*(d+1))).Neg()
			sum = sum.Add(term)
		}
		d := k + 6
		rest := over(term.Mul(x2), point(d*(d+1))).Abs()
		return sum.Add(interval{Lo: -rest, Hi: rest})
	}
	return series(x, 2), series(point(1), 1)
}

// leave is how far a facet with radii from lo to hi, at most dr apart, over the angle w leaves the surface: the sagitta
// er, the turn between a point and its match times the radius et, and the distance along the radius dep, where the
// surface near it is as steep as c. ok is false where the step is too wide for the figures to hold.
func (c *charger) leave(hi, lo, dr, w, steep interval) (interval, interval, interval, bool) {
	er := hi.Mul(w.Sq()).Mul(point(1.0 / 8))
	et := dr.Mul(w).Mul(point(1.0 / 4)).Add(over(hi.Mul(w).Mul(w.Sq()), point(24)))
	if !(er.Hi < lo.Lo/2) {
		return er, et, er, false
	}
	least := lo.Sub(er)
	dep := er.Add(over(et.Sq(), least.Mul(point(2)))).Add(over(steep.Mul(c.lead).Mul(et), least))
	return er, et, dep, true
}

// facet charges the facet of a wall with the corners p. A point of the facet is matched with the surface's point at its
// own angle and height, in every charge (agent-docs/thread-surface-design.md §6).
func (c *charger) facet(p0, p1, p2 corner, wall int) charge {
	p := [3]corner{p0, p1, p2}
	// The angles, counted from the first station the facet touches.
	from, last := 0, 0
	for i := 1; i < 3; i++ {
		if x := p[i].turn - p[from].turn; x-math.Round(x) < 0 {
			from = i
		}
	}
	var th, rho, z [3]interval
	for i, q := range p {
		th[i], rho[i], z[i] = angle(p[from].turn, q.turn), c.about(q.rho), c.about(q.z)
		if q.turn == p[from].turn {
			th[i] = point(0)
		}
		if th[i].Hi > th[last].Hi {
			last = i
		}
	}
	w := th[last]
	hi := point(max(rho[0].Hi, rho[1].Hi, rho[2].Hi))
	lo := point(min(rho[0].Lo, rho[1].Lo, rho[2].Lo))
	if !(lo.Lo > 0) || !(w.Lo > 0) {
		return unbounded
	}
	dr, s, sn := hi.Sub(lo), c.slope[wall], c.near[wall]
	er, et, dep, ok := c.leave(hi, lo, dr, w, sn)
	if !ok {
		return unbounded
	}
	in0, one, two := lo.Sub(er), point(1), point(2)
	b0, bn := s.Mul(c.lead), sn.Mul(c.lead)
	w2 := w.Sq()
	w3 := w2.Mul(w)

	// The mean over the facet of its distance. Where one side runs along a station, each level line of the facet spans
	// its own share of w.
	side := p0.turn == p1.turn || p1.turn == p2.turn || p2.turn == p0.turn
	avg := er
	if side {
		avg = over(hi.Mul(w2), point(12))
	}
	avg = avg.Add(over(et.Sq(), in0.Mul(two)))
	avg = avg.Add(over(bn.Mul(over(dr.Mul(w), point(6)).Add(over(hi.Mul(w3), point(24)))), in0))
	flat := th[1].Sub(th[0]).Mul(z[2].Sub(z[0])).Sub(th[2].Sub(th[0]).Mul(z[1].Sub(z[0])))
	unrolled := point(flat.Abs()).Mul(point(0.5)).Mul(one.Add(w).Add(over(dr, lo.Mul(two))))
	out := charge{
		dep: dep.Add(point(c.moved)).Hi,
		vol: avg.Add(point(c.moved)).Mul(hi).Mul(unrolled).Hi,
	}

	// Area: both surfaces are radii over angle and height, so each has the density |(rho, rho·rho_z, rho_th)| there. The
	// true one has the slopes s and -b0, and the facet's follow from its normal.
	var at [3][3]interval
	for i := range p {
		sin, cos := point(0), one
		if p[i].turn != p[from].turn {
			sin, cos = sincos(th[i])
		}
		at[i] = [3]interval{rho[i].Mul(cos), rho[i].Mul(sin), z[i]}
	}
	n := cross(sub(at[1], at[0]), sub(at[2], at[0]))
	if n[0].Hi < 0 {
		n = [3]interval{n[0].Neg(), n[1].Neg(), n[2].Neg()}
	}
	// The normal seen from either end of the facet's angles. It must face outward from both.
	sin, cos := sincos(w)
	x0, y0 := n[0], n[1]
	x1, y1 := x0.Mul(cos).Add(y0.Mul(sin)), y0.Mul(cos).Sub(x0.Mul(sin))
	if !(x0.Lo > 0) || !(x1.Lo > 0) {
		return unbounded
	}
	first, second := c.off(x0, y0, n[2], s, b0, in0, hi), c.off(x1, y1, n[2], s, b0, in0, hi)
	for i := range p { // a facet whose side lies on its last station has that end first
		if j := (i + 1) % 3; p[i].turn == p[j].turn && p[i].turn != p[from].turn {
			first, second = second, first
		}
	}
	// The squares of both slopes bend upward in the angle. Below zero one can pass its straight line between the ends by
	// at most half of bend while the angles stay small, and on a wall without slope neither goes below zero.
	bend := point(0)
	if wall == LowFlank || wall == HighFlank {
		steep := max(first.steep, second.steep)
		bend = w2.Mul(hi.Sq()).Mul(one.Add(point(steep).Sq()))
	}
	off := point(max(first.rise, second.rise)).Add(point(max(first.turn, second.turn))).Add(bend).Hi
	if side && max(first.tan, second.tan) < 0.36 { // first is a whole side of the facet and second one corner
		most := point(first.rise).Add(point(first.turn)).Mul(two).Add(point(second.rise)).Add(point(second.turn))
		off = min(off, over(most, point(3)).Add(bend.Mul(point(0.5))).Hi)
	}
	s2 := one.Add(s.Sq())
	density := point(off).Add(two.Mul(hi).Mul(avg).Mul(s2))
	least := in0.Mul(root(s2).Add(root(one.Add(over(n[2].Sq(), x0.Sq().Add(y0.Sq()))))))
	area := over(density, least).Mul(unrolled)
	area = area.Add(over(w.Mul(c.lead).Mul(w3), point(50)).Mul(hi.Mul(sn).Add(bn))) // matched across the wall's edge
	rounding := c.edges(at).Mul(point(c.moved)).Mul(root(s2.Add(over(b0.Sq(), in0.Sq()))))
	out.area = area.Add(rounding).Hi
	if out.dep != out.dep || out.vol != out.vol || out.area != out.area {
		return unbounded
	}
	return out
}

// lean is what a facet's normal says of its slopes at one end of the facet's angles: how far the squares of its two
// slopes lie from the surface's, the size of its rate by height, and that of the tangent of its angle off the radius.
type lean struct{ rise, turn, steep, tan float64 }

// off reads the normal (x, y, z), with x along the radius at that end.
func (c *charger) off(x, y, z, s, b0, in0, hi interval) lean {
	rate, tan := over(z, x), over(y, x)
	b2, h2 := b0.Sq(), hi.Sq()
	t2 := tan.Sq()
	return lean{
		rise:  h2.Mul(rate.Sq().Sub(s.Sq())).Abs(),
		turn:  max(in0.Sq().Mul(t2).Sub(b2).Abs(), h2.Mul(t2).Sub(b2).Abs()),
		steep: rate.Abs(),
		tan:   tan.Abs(),
	}
}

// flat charges the area of a facet of the groove's flat end, whose corners share one station.
func (c *charger) flat(p0, p1, p2 corner) float64 {
	var at [3][3]interval
	for i, q := range [3]corner{p0, p1, p2} {
		at[i] = [3]interval{c.about(q.rho), point(0), c.about(q.z)}
	}
	return c.edges(at).Mul(point(c.moved)).Hi
}

// rim charges the end face for the strip between the chord from p to q and the true rim.
func (c *charger) rim(p, q corner) float64 {
	w := angle(p.turn, q.turn)
	a, b := c.about(p.rho), c.about(q.rho)
	hi, lo := point(max(a.Hi, b.Hi)), point(min(a.Lo, b.Lo))
	if !(lo.Lo > 0) || !(w.Lo > 0) {
		return math.Inf(1)
	}
	dr := hi.Sub(lo)
	et := dr.Mul(w).Mul(point(1.0 / 4)).Add(over(hi.Mul(w).Mul(w.Sq()), point(24)))
	wide := hi.Mul(w.Sq()).Mul(point(1.0 / 8)).Add(over(et.Sq(), hi))
	wide = wide.Add(over(dr, w).Mul(over(et, lo)).Mul(point(1.01))).Add(point(c.moved))
	return wide.Mul(hi).Mul(w).Hi
}

// round is rim for a chord of the plain cylinder.
func (c *charger) round(from, to float64) float64 {
	w, r := angle(from, to), point(c.in.R)
	wide := over(r.Mul(w.Sq()), point(12)).Mul(point(1).Add(w)).Add(point(c.moved))
	return wide.Mul(r).Mul(w).Hi
}

// edges is the length around a facet.
func (c *charger) edges(at [3][3]interval) interval {
	sum := point(0)
	for i := range at {
		d := sub(at[(i+1)%3], at[i])
		sum = sum.Add(root(d[0].Sq().Add(d[1].Sq()).Add(d[2].Sq())))
	}
	return sum
}

func sub(a, b [3]interval) [3]interval {
	return [3]interval{a[0].Sub(b[0]), a[1].Sub(b[1]), a[2].Sub(b[2])}
}

func cross(a, b [3]interval) [3]interval {
	return [3]interval{
		a[1].Mul(b[2]).Sub(a[2].Mul(b[1])),
		a[2].Mul(b[0]).Sub(a[0].Mul(b[2])),
		a[0].Mul(b[1]).Sub(a[1].Mul(b[0])),
	}
}

// departure estimates a facet's distance from the surface over a step in turns, on the worst wall. reach limits a
// facet's height, and zero means the wall's. It chooses stations; the bounds come from charger.
func (in Input) departure(turns, reach float64) float64 {
	w, worst := 2*math.Pi*turns, 0.0
	slope := func(wall int) float64 {
		if wall%2 == 1 { // the root and the land
			return 0
		}
		return math.Abs((in.Q[wall+1][0] - in.Q[wall][0]) / (in.Q[wall+1][1] - in.Q[wall][1]))
	}
	for i := range 4 {
		hi, lo := max(in.Q[i][0], in.Q[(i+1)%4][0]), min(in.Q[i][0], in.Q[(i+1)%4][0])
		dr := hi - lo
		if reach > 0 {
			dr = min(dr, slope(i)*reach)
		}
		steep := max(slope(i), slope((i+3)%4), slope((i+1)%4))
		er, et := hi*w*w/8, dr*w/4+hi*w*w*w/24
		if er >= lo/2 {
			return math.Inf(1)
		}
		worst = max(worst, er+et*et/(2*(lo-er))+steep*in.P/(2*math.Pi)*et/(lo-er))
	}
	return worst
}
