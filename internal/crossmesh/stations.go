package crossmesh

import (
	"cmp"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boredshaft"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
)

type iv = intervaljet.Interval

// station is one place on a mouth: x and y are its coordinates in the bore's cross-section, x = r·cos t and
// y = r·sin t, and line the shaft line it lies on, or -1.
type station struct {
	x, y iv
	t    float64
	line int
}

// mouth is one of a bore's two mouths: sign is +1 where the bore's axis leaves the shaft and -1 where it enters.
type mouth struct {
	cut  boredshaft.Cut
	sign float64
}

var sides = [2]float64{1, -1}

func (m mouth) w(x iv, r iv) (iv, bool) { // the point's coordinate along the bore, across the shaft's axis
	w, ok := r.Sq().Sub(m.cut.Offset.Add(x).Sq()).Sqrt()
	return w.Mul(intervaljet.Point(m.sign)), ok && w.Lo > 0
}

// along is the horizontal direction of the bore's axis. Normal is that direction turned by a right angle.
func along(c boredshaft.Cut) [2]iv { return [2]iv{c.Normal[1], c.Normal[0].Neg()} }

// unit encloses the direction that the pair (cos a, sin a), as held, denotes.
func unit(a float64) (iv, iv) {
	s, c := math.Sincos(a)
	n, _ := intervaljet.Point(c).Sq().Add(intervaljet.Point(s).Sq()).Sqrt()
	x, _ := intervaljet.Point(c).Div(n)
	y, _ := intervaljet.Point(s).Div(n)
	return x, y
}

// free is the station at t on no shaft line.
func free(t float64, r iv) station {
	c, s := unit(t)
	return station{x: r.Mul(c), y: r.Mul(s), t: t, line: -1}
}

// crossings are the stations of m on the shaft's lines, in the order of t.
func (b *builder) crossings(m mouth) ([]station, error) {
	r, u := m.cut.Radius, along(m.cut)
	var out []station
	for j, l := range b.lines {
		w := l[0].Mul(u[0]).Add(l[1].Mul(u[1])).Mul(intervaljet.Point(m.sign))
		x := b.Radius.Mul(l[0].Mul(m.cut.Normal[0]).Add(l[1].Mul(m.cut.Normal[1]))).Sub(m.cut.Offset)
		q := r.Sq().Sub(x.Sq())
		if !(w.Lo > 0) || q.Hi < 0 {
			continue // the shaft's wall there faces the other way, or lies past every point of the bore
		}
		y, ok := q.Sqrt()
		if !ok || !(q.Lo > 0) {
			return nil, declined("a shaft line touches a mouth")
		}
		out = append(out, station{x: x, y: y, t: math.Atan2(mid(y), mid(x)), line: j})
	}
	slices.SortFunc(out, func(a, b station) int { return cmp.Compare(a.t, b.t) })
	return out, nil
}

// stations are the places around a bore's two rails, paired by index. A pair stands for one line of the bore's wall. Its
// two places are the same, but where a shaft line crosses each mouth at almost the same t the pair has both.
func (b *builder) stations(ends rails, chord float64) ([][2]station, error) {
	c := ends[0].cut
	n, sag, err := chords(c.Radius.Hi, chord, 16)
	if err != nil {
		return nil, err
	}
	// A facet beside a mouth lies within the root of the squares of its wall's sagitta and the chord's distance from the
	// mouth. A later Boolean that meets it asks for no more than its own tolerance, which that sum keeps to where it can.
	whole, sag := max(chord, ends[0].b.chord, ends[1].b.chord), max(sag, ends[0].b.sag, ends[1].b.sag)
	within := max(math.Sqrt(max(0, whole*whole-sag*sag)), whole/4)
	step := 2 * math.Pi / float64(n)
	var lines [2][]station
	for i, r := range ends {
		if lines[i], err = r.b.crossings(r.mouth()); err != nil {
			return nil, err
		}
	}
	far, near := lines[0], lines[1]
	at := func(l []station, i int) float64 {
		if i < len(l) {
			return l[i].t
		}
		return math.Inf(1)
	}
	zero, r := intervaljet.Point(0), c.Radius
	start, end := station{x: r, y: zero, line: -1}, station{x: r.Neg(), y: zero, t: math.Pi, line: -1}
	out := [][2]station{{start, start}}
	for done := false; !done; {
		to := [2]station{end, end}
		if done = len(far)+len(near) == 0; !done {
			f, o := at(far, 0), at(near, 0)
			both := math.Abs(f-o) <= step/16 && at(far, 1) > o && at(near, 1) > f
			switch {
			case both:
				to, far, near = [2]station{far[0], near[0]}, far[1:], near[1:]
			case f <= o: // the other mouth's place is on the same line of the bore's wall
				to, far = [2]station{far[0], far[0]}, far[1:]
				to[1].line = -1
			default:
				to, near = [2]station{near[0], near[0]}, near[1:]
				to[0].line = -1
			}
		}
		from := out[len(out)-1]
		lo, hi := max(from[0].t, from[1].t), min(to[0].t, to[1].t)
		for parts := max(1, int(math.Ceil((hi-lo)/step))); ; parts++ {
			if len(out)+parts > 512 {
				return nil, declined("a mouth needs too many chords")
			}
			run := [][2]station{from}
			for k := 1; k < parts; k++ {
				s := free(lo+(hi-lo)*float64(k)/float64(parts), r)
				run = append(run, [2]station{s, s})
			}
			run = append(run, to)
			if fine, err := fine(ends, run, within); err != nil {
				return nil, err
			} else if fine {
				out = append(out, run[1:]...)
				break
			}
		}
	}
	// The way back, with y below zero, has the same places.
	for k := len(out) - 2; k > 0; k-- {
		s := out[k]
		s[0].y, s[1].y = s[0].y.Neg(), s[1].y.Neg()
		out = append(out, s)
	}
	return out, nil
}

// fine reports whether each chord of run lies within tol of the mouths.
func fine(ends rails, run [][2]station, tol float64) (bool, error) {
	for k := range len(run) - 1 {
		for i, r := range ends {
			if e, ok := r.b.departure(r.mouth(), run[k][i], run[k+1][i]); !ok {
				return false, declined("a mouth has no bound")
			} else if e > tol {
				return false, nil
			}
		}
	}
	return true, nil
}

// span encloses the coordinates of the bore's circle from the first of the stations to the last.
func span(r iv, at ...station) (iv, iv) {
	x, y := at[0].x, at[0].y
	for _, s := range at[1:] {
		x, y = x.Hull(s.x), y.Hull(s.y)
	}
	if x.Lo <= 0 && x.Hi >= 0 { // the circle's highest or lowest point is between them
		if y.Lo+y.Hi > 0 {
			y.Hi = r.Hi
		} else {
			y.Lo = -r.Hi
		}
	}
	return x, y
}

// departure bounds how far the mouth between two stations lies from its chord: at most dt²/8 times the largest second
// derivative by t. With g = Offset + x and w² = R² − g², the mouth is (g, w, (y + w·Cos)/Sin) along Normal, the bore's
// horizontal direction and the shaft's axis. w” is (g·x − y² − w'²)/w with w' = g·y/w.
func (b *builder) departure(m mouth, p, q station) (float64, bool) {
	half, _, short := arc(m.cut.Radius, p, q)
	x, y := span(m.cut.Radius, p, q)
	w, ok := m.w(x, b.Radius)
	if !short || !ok {
		return 0, false
	}
	g := m.cut.Offset.Add(x)
	w1, _ := g.Mul(y).Div(w)
	w2, _ := g.Mul(x).Sub(y.Sq()).Sub(w1.Sq()).Div(w)
	rise, _ := intervaljet.Point(y.Abs()).Add(intervaljet.Point(w2.Mul(m.cut.Cos).Abs())).Div(m.cut.Sin)
	bend, ok := x.Sq().Add(w2.Sq()).Add(rise.Sq()).Sqrt()
	dt := turn(half)
	return up(bend.Hi * dt * dt / 8), ok
}

// shared reports whether both places of p are the same, so that p stands for a line of the bore's wall.
func shared(p [2]station) bool {
	return p[0].x == p[1].x && p[0].y == p[1].y && min(p[0].line, p[1].line) < 0
}

// beside is how far the station lies from the direction of middle, on the side where t is larger.
func (s station) beside(middle [2]float64) iv {
	return s.y.Mul(intervaljet.Point(middle[0])).Sub(s.x.Mul(intervaljet.Point(middle[1])))
}

// arc is an arc of the bore's circle that holds every one of the stations: the direction of its middle, and an upper bound
// of sin(dt/2) that the sine of no station's angle from there exceeds. It is false where that arc is no short one.
func arc(r iv, at ...station) (half float64, middle [2]float64, ok bool) {
	far := 0.0
	for i, p := range at {
		for _, q := range at[:i] {
			if d := p.x.Sub(q.x).Sq().Add(p.y.Sub(q.y).Sq()).Hi; d > far {
				x, y := mid(p.x)+mid(q.x), mid(p.y)+mid(q.y)
				far, middle = d, [2]float64{x / math.Hypot(x, y), y / math.Hypot(x, y)}
			}
		}
	}
	half = up(math.Sqrt(far) / (2 * r.Lo))
	// The widest upper bound may be that of an inner pair.
	for _, p := range at {
		half = max(half, up(p.beside(middle).Abs()/r.Lo))
	}
	return half, middle, half > 0 && half <= 0.5
}

// turn is an upper bound of the angle whose half has sine at most q <= 0.5: asin q <= q + q³/6 + (3/40)·q⁵/(1 − q²).
func turn(q float64) float64 {
	a := q * q
	return up(2 * q * (1 + a/6 + 0.075*a*a/(1-a)))
}

// segment is an upper bound of dt − sin dt for that angle. With a = q², the cosine of its half is at least 1 − a/2 − a²/2.
func segment(q float64) float64 {
	a := q * q
	return up(2 * q * a * (2.0/3 + a*(0.5+0.075/(1-a))))
}

// stretch is an upper bound of 1/cos(dt/2) − 1 for that angle.
func stretch(q float64) float64 { a := q * q; return up((a + a*a) / 2 / (1 - a)) }

// up covers the rounding of the few operations that made x.
func up(x float64) float64 { return x * (1 + 0x1p-40) }

func mid(x iv) float64 { return x.Lo + (x.Hi-x.Lo)/2 }
