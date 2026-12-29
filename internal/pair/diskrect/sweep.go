package diskrect

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
)

// Sweep encloses every position a point takes while each of a chain's turns
// varies by its own half span about its held angle
// (agent-docs/linkage-check-design.md §14.3).
//
// The image is a sum of fixed vectors, each rotated by one sum of the turns'
// angles, so its second-order Taylor remainder over the box of angles is at
// most ½·|v|·H² per vector, H the largest change of that vector's angle.
type Sweep struct {
	// At is the image at the held angles.
	At Point
	// Slope is, per turn, the image's derivative by that turn's angle, summed
	// over every vector the turn rotates.
	Slope []Point
	// Half is, per turn, the half span in radians.
	Half []float64
	// Rest is, per turn, its part of the remainder; the parts sum to it.
	Rest []float64
}

// SweepPoint carries p through turns, applied in order, each varying by at
// most half[n] ≥ 0 radians to either side of its held angle. ok is false when
// no finite enclosure forms.
func SweepPoint(p Point, turns []Turn, half []float64) (Sweep, bool) {
	s := Sweep{At: p, Slope: make([]Point, len(turns)), Half: half, Rest: make([]float64, len(turns))}
	for n, t := range turns {
		// The vector turn n brings in is what stands between its pivot and
		// the pivot before it, or the point itself. Turns n and later rotate it.
		from := p
		if n > 0 {
			from = turns[n-1].Pivot
		}
		length, ok := from.sub(t.Pivot).norm()
		if !ok {
			return Sweep{}, false
		}
		reach := 0.0
		for _, h := range half[n:] {
			reach = intervaljet.Up(reach + h)
		}
		for m := n; m < len(turns); m++ {
			part := intervaljet.Up(intervaljet.Up(length.Hi*reach) * half[m])
			s.Rest[m] = intervaljet.Up(s.Rest[m] + part/2)
		}
		for m := range n {
			s.Slope[m] = t.rotate(s.Slope[m])
		}
		arm := t.rotate(s.At.sub(t.Pivot))
		s.Slope[n] = Point{arm[1].Neg(), arm[0]}
		s.At = t.Apply(s.At)
	}
	ok := s.At.finite() && finite(s.rest())
	for n, slope := range s.Slope {
		ok = ok && slope.finite() && finite(half[n])
	}
	return s, ok
}

func finite(x float64) bool { return intervaljet.Point(x).FiniteOrdered() }

func (p Point) finite() bool { return p[0].FiniteOrdered() && p[1].FiniteOrdered() }

func (p Point) sub(q Point) Point { return Point{p[0].Sub(q[0]), p[1].Sub(q[1])} }

// norm encloses p's length; ok is false when no finite enclosure forms.
func (p Point) norm() (interval, bool) {
	d, ok := p[0].Sq().Add(p[1].Sq()).Sqrt()
	return d, ok && d.FiniteOrdered()
}

func (t Turn) rotate(p Point) Point {
	return Point{t.Cos.Mul(p[0]).Sub(t.Sin.Mul(p[1])), t.Sin.Mul(p[0]).Add(t.Cos.Mul(p[1]))}
}

// rest is the whole remainder.
func (s Sweep) rest() float64 {
	sum := 0.0
	for _, r := range s.Rest {
		sum = intervaljet.Up(sum + r)
	}
	return sum
}

// box encloses every position per axis.
func (s Sweep) box() Point {
	out := s.At
	for k := range out {
		move := s.rest()
		for n, h := range s.Half {
			move = intervaljet.Up(move + intervaljet.Up(s.Slope[n][k].Abs()*h))
		}
		out[k] = out[k].Add(interval{Lo: -move, Hi: move})
	}
	return out
}

// Covers reports that the disk overlaps the rectangle's interior at every
// position of the sweep: the farthest one is nearer the rectangle than the
// radius.
func (s Sweep) Covers(radius float64, rect Rect) bool {
	far, ok := centreDistance(s.box(), rect)
	return ok && far.Hi < radius
}

// Meets reports that at some position of the sweep the disk is proven to touch
// or overlap the rectangle. It reads one: every turn n moved toward the
// rectangle by reach[n], which the caller proves the turn attains to either
// side. That is a lower bound on its half span, where Half is an upper one.
func (s Sweep) Meets(reach []float64, radius float64, rect Rect) bool {
	dir := s.outward(rect)
	at := s.At
	for n, step := range reach {
		if s.along(n, dir).Hi > 0 {
			step = -step
		}
		for k := range at {
			at[k] = at[k].Add(s.Slope[n][k].Mul(intervaljet.Point(step)))
		}
	}
	rest := s.rest()
	for k := range at {
		at[k] = at[k].Add(interval{Lo: -rest, Hi: rest})
	}
	far, ok := centreDistance(at, rect)
	return ok && far.Hi <= radius
}

// GapLower is a lower bound on Gap at every position of the sweep, zero when
// none is proven positive, and each turn's share of what the bound gives up to
// the sweep. ok is false when no finite enclosure forms.
//
// Two bounds on the distance serve, and the larger is taken: that of the
// positions' box, and the separation along the direction from the rectangle's
// nearest point to the held image. Along a fixed direction each turn gives up
// only its slope's part along it.
func (s Sweep) GapLower(radius float64, rect Rect, axial interval) (float64, []float64, bool) {
	near, ok := centreDistance(s.box(), rect)
	if !ok || !axial.FiniteOrdered() {
		return 0, nil, false
	}
	least := near.Lo
	dir := s.outward(rect)
	if along, ok := s.separation(dir, rect); ok {
		least = max(least, along)
	}
	planar := max(0, intervaljet.Down(least-radius))
	lower := planar
	if axial.Lo > 0 {
		root, ok := intervaljet.Point(planar).Sq().Add(intervaljet.Point(axial.Lo).Sq()).Sqrt()
		if !ok || !root.FiniteOrdered() {
			return 0, nil, false
		}
		lower = max(planar, root.Lo)
	}
	shares := make([]float64, len(s.Slope))
	size := math.Hypot(dir[0], dir[1])
	for n := range shares {
		shares[n] = s.Rest[n]
		if size > 0 {
			shares[n] += s.along(n, dir).Abs() * s.Half[n] / size
		}
		if !finite(shares[n]) {
			return 0, nil, false
		}
	}
	return lower, shares, true
}

// outward is the direction from the rectangle's nearest point to the held
// image, of any length; zero when the image is not clearly outside. Any
// direction gives a sound separation.
func (s Sweep) outward(rect Rect) [2]float64 {
	var dir [2]float64
	for k := range dir {
		at := s.At[k].Lo
		switch {
		case at < rect.Lo[k].Lo:
			dir[k] = at - rect.Lo[k].Lo
		case at > rect.Hi[k].Hi:
			dir[k] = at - rect.Hi[k].Hi
		}
	}
	return dir
}

func (s Sweep) along(n int, dir [2]float64) interval { return dot(s.Slope[n], dir) }

func dot(p Point, dir [2]float64) interval {
	return p[0].Mul(intervaljet.Point(dir[0])).Add(p[1].Mul(intervaljet.Point(dir[1])))
}

// separation is a lower bound on the distance from the rectangle to every
// position, measured along dir: the least position along it, less the
// rectangle's farthest reach along it, over dir's length.
func (s Sweep) separation(dir [2]float64, rect Rect) (float64, bool) {
	var corner Point
	for k := range corner {
		corner[k] = rect.Lo[k]
		if dir[k] > 0 {
			corner[k] = rect.Hi[k]
		}
	}
	length, ok := Point{intervaljet.Point(dir[0]), intervaljet.Point(dir[1])}.norm()
	if !ok {
		return 0, false
	}
	least := dot(s.At, dir).Sub(dot(corner, dir))
	for n, h := range s.Half {
		give := s.along(n, dir).Mul(intervaljet.Point(h)).Abs()
		least = least.Sub(interval{Lo: give, Hi: give})
	}
	least = least.Sub(length.Mul(intervaljet.Point(s.rest())))
	if !(least.Lo > 0) || !(length.Lo > 0) {
		return 0, false
	}
	out, ok := least.Div(length)
	return out.Lo, ok && out.FiniteOrdered()
}
