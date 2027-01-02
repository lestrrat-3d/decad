package crossprism

import (
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
)

// This file encloses the integrals over a slab (agent-docs/cross-extrusion-design.md §5). Each runs over t from 0 to 1,
// and w moves over the slab so that a wall that runs level at an end has a smooth distance and a smooth rate there.

type series = intervaljet.Series

var one = intervaljet.SeriesConst(pt(1))

// reading is a slab's walls at t.
type reading struct {
	w, rate series        // w and dw/dt
	at      [sides]series // where each wall stands
	drift   [sides]series // its rate, d at/dt
	arc     [sides]series // the rate of its length across the sweep
}

// slab is the numbers a reading takes of one slab.
type slab struct {
	low, high iv
	walls     [sides]Wall
	poles     [2]bool // a wall runs level at the lower end, at the upper end
}

// slabAt reads slab k for the walls that which names.
func (p Payload) slabAt(k int, which ...int) slab {
	s := slab{low: p.Levels[k].W.iv(), high: p.Levels[k+1].W.iv(), walls: p.Slabs[k]}
	for _, i := range which {
		s.poles[0] = s.poles[0] || s.walls[i].Pole < 0
		s.poles[1] = s.poles[1] || s.walls[i].Pole > 0
	}
	return s
}

func (c Coordinate) iv() iv { return mark{f: c.Value, err: c.Error}.iv() }

func (s slab) read(t series, which ...int) (reading, bool) {
	var r reading
	length := s.high.Sub(s.low)
	back := one.Sub(t)
	// rise and fall are the shares of the slab below and above w, with the square of the distance in t to a pole taken out.
	rise, fall, rate := t, back, one
	lowShare, highShare := one, one
	switch s.poles {
	case [2]bool{true, false}:
		rise, rate = t.Mul(t), t.Scale(pt(2))
		fall = one.Sub(rise)
	case [2]bool{false, true}:
		fall, rate = back.Mul(back), back.Scale(pt(2))
		rise = one.Sub(fall)
	case [2]bool{true, true}:
		lowShare, highShare = one.Add(back.Scale(pt(2))), one.Add(t.Scale(pt(2)))
		rise, fall = t.Mul(t).Mul(lowShare), back.Mul(back).Mul(highShare)
		rate = t.Mul(back).Scale(pt(6))
	}
	rise, fall = rise.Scale(length), fall.Scale(length)
	r.rate = rate.Scale(length)
	if s.poles[1] && !s.poles[0] {
		r.w = intervaljet.SeriesConst(s.high).Sub(fall)
	} else {
		r.w = intervaljet.SeriesConst(s.low).Add(rise)
	}
	for _, i := range which {
		w := s.walls[i]
		if w.Flat {
			r.at[i], r.arc[i] = intervaljet.SeriesConst(pt(w.At)), r.rate
			continue
		}
		radius := intervaljet.SeriesConst(pt(w.Radius))
		var half, turn, away series // the wall's distance from the center, the rate over it, and w from the center
		var ok bool
		switch w.Pole {
		case 1:
			away = radius.Sub(fall)
			half, ok = radius.Add(away).Mul(highShare).Scale(length).Sqrt()
			turn = intervaljet.SeriesConst(pt(2))
			if s.poles[0] {
				turn = t.Scale(pt(6))
			}
			turn, _ = turn.Scale(length).Div(half)
			half = half.Mul(back)
		case -1:
			away = rise.Sub(radius)
			half, ok = radius.Sub(away).Mul(lowShare).Scale(length).Sqrt()
			turn = intervaljet.SeriesConst(pt(2))
			if s.poles[1] {
				turn = back.Scale(pt(6))
			}
			turn, _ = turn.Scale(length).Div(half)
			half = half.Mul(t)
		default:
			away = r.w.Sub(intervaljet.SeriesConst(pt(w.Mid)))
			half, ok = radius.Sub(away).Mul(radius.Add(away)).Sqrt()
			turn, _ = r.rate.Div(half)
		}
		if !ok {
			return r, false
		}
		r.at[i] = intervaljet.SeriesConst(pt(w.At)).Add(half.Scale(pt(w.Sign)))
		r.drift[i] = away.Mul(turn).Scale(pt(-w.Sign))
		r.arc[i] = turn.Scale(pt(w.Radius))
	}
	return r, true
}

// The quadrature starts with firstCells cells of t. It halves one whose remainder may be wider than rest times its
// width and the integrand's size, until mostCells cells are read.
const (
	firstCells = 2
	mostCells  = 1 << 12
	smallRest  = 0x1p-33
	edgeRest   = 0x1p-22 // smallRest of the length of an edge, which no other reading rests on
)

// sum integrates each of f's integrands over the slab. An integrand counts as no smaller than far times the first one, so
// that a moment which balances about zero is not read more closely than the volume it belongs to. Taylor's theorem
// encloses a cell's share: the terms below an even degree at the middle, and the coefficient of that degree over the
// whole cell.
func (s slab) sum(count int, far, rest float64, which []int, f func(reading, []series) bool) ([]iv, error) {
	read := func(t iv, out []series) bool {
		r, ok := s.read(intervaljet.SeriesVar(t), which...)
		return ok && f(r, out)
	}
	over, at := make([]series, count), make([]series, count)
	sums, size := make([]iv, count), make([]float64, count)
	type span struct{ low, width float64 }
	var open []span
	for i := range firstCells {
		open = append(open, span{float64(i) / firstCells, 1.0 / firstCells})
		if read(pt((float64(i)+0.5)/firstCells), at) {
			for k := range size {
				size[k] = max(size[k], at[k][0].Abs())
			}
		}
	}
	for k := range size {
		size[k] = max(size[k], far*size[0])
	}
	for cells := 0; len(open) != 0; cells++ {
		c := open[len(open)-1]
		open = open[:len(open)-1]
		ok := read(iv{Lo: c.low, Hi: c.low + c.width}, over)
		var weights [intervaljet.Order + 1]iv
		power := c.width / 2
		for k := range weights { // 2(width/2)^(k+1)/(k+1); the powers are exact
			weights[k], _ = pt(2 * power).Div(pt(float64(k + 1)))
			power *= c.width / 2
		}
		fine := ok
		for k := range size {
			small := false
			for n := 0; n <= intervaljet.Order && fine; n += 2 {
				small = small || over[k][n].Mul(weights[n]).Width() <= rest*size[k]*c.width+0x1p-200
			}
			fine = fine && small
		}
		if !fine {
			if cells > mostCells {
				return nil, fmt.Errorf(`%w: the walls of this common part run too close to a level to measure it`, decaderr.ErrUnsupported)
			}
			half := c.width / 2
			open = append(open, span{c.low + half, half}, span{c.low, half})
			continue
		}
		if !read(pt(c.low+c.width/2), at) {
			return nil, fmt.Errorf(`%w: a wall of this common part has no proven place`, decaderr.ErrUnsupported)
		}
		for k := range sums {
			var below, best iv
			for n := 0; n <= intervaljet.Order; n += 2 {
				if cut := below.Add(over[k][n].Mul(weights[n])); n == 0 || cut.Width() < best.Width() {
					best = cut
				}
				below = below.Add(at[k][n].Mul(weights[n]))
			}
			sums[k] = sums[k].Add(best)
		}
	}
	return sums, nil
}

// readings are the integrals of one slab.
type readings struct {
	volume, u, v, w iv        // the volume and its first moments
	area            [sides]iv // each wall's area
	corner          [2][2]iv  // the length of the corner of each v side with each u side
}

var every = []int{lowV, highV, lowU, highU}

func (p Payload) readings(k int) (readings, error) {
	var out readings
	all := p.slabAt(k, every...)
	length := all.high.Sub(all.low)
	round := false
	for _, w := range all.walls {
		round = round || !w.Flat
	}
	half := pt(0.5)
	if !round {
		var at [sides]iv
		for i, w := range all.walls {
			at[i] = pt(w.At)
		}
		across, along := at[highV].Sub(at[lowV]), at[highU].Sub(at[lowU])
		out.volume = across.Mul(along).Mul(length)
		out.v = out.volume.Mul(at[highV].Add(at[lowV])).Mul(half)
		out.u = out.volume.Mul(at[highU].Add(at[lowU])).Mul(half)
		out.w = out.volume.Mul(all.high.Add(all.low)).Mul(half)
		for i := range sides {
			out.area[i] = along.Mul(length)
			if i >= lowU {
				out.area[i] = across.Mul(length)
			}
		}
		out.corner = [2][2]iv{{length, length}, {length, length}}
		return out, nil
	}
	sums, err := all.sum(12, p.reach(), smallRest, every, func(r reading, out []series) bool {
		across, along := r.at[highV].Sub(r.at[lowV]), r.at[highU].Sub(r.at[lowU])
		volume := across.Mul(along).Mul(r.rate)
		out[0] = volume
		out[1] = volume.Mul(r.at[highU].Add(r.at[lowU])).Scale(half)
		out[2] = volume.Mul(r.at[highV].Add(r.at[lowV])).Scale(half)
		out[3] = volume.Mul(r.w)
		for i := range sides {
			if i < lowU {
				out[4+i] = along.Mul(r.arc[i])
			} else {
				out[4+i] = across.Mul(r.arc[i])
			}
			out[8+i] = r.arc[i]
		}
		return true
	})
	if err != nil {
		return out, err
	}
	type circles struct { // what the length of the curve where two round walls meet rests on
		mid, radius [2]float64
		pole        [2]int
	}
	crossed := map[circles]iv{}
	out.volume, out.u, out.v, out.w = sums[0], sums[1], sums[2], sums[3]
	copy(out.area[:], sums[4:8])
	for a := range 2 {
		for b := range 2 {
			i, j := lowV+a, lowU+b
			switch {
			case all.walls[i].Flat:
				out.corner[a][b] = sums[8+j]
			case all.walls[j].Flat:
				out.corner[a][b] = sums[8+i]
			default:
				x, y := all.walls[i], all.walls[j]
				key := circles{[2]float64{x.Mid, y.Mid}, [2]float64{x.Radius, y.Radius}, [2]int{x.Pole, y.Pole}}
				length, met := crossed[key]
				if !met {
					if length, err = p.crossingLength(k, i, j); err != nil {
						return out, err
					}
					crossed[key] = length
				}
				out.corner[a][b] = length
			}
		}
	}
	return out, nil
}

// crossingLength encloses the length of the curve where two round walls meet over slab k.
func (p Payload) crossingLength(k, i, j int) (iv, error) {
	which := []int{i, j}
	sums, err := p.slabAt(k, which...).sum(1, 0, edgeRest, which, func(r reading, out []series) bool {
		var ok bool
		out[0], ok = r.rate.Mul(r.rate).Add(r.drift[i].Mul(r.drift[i])).Add(r.drift[j].Mul(r.drift[j])).Sqrt()
		return ok
	})
	if err != nil {
		return iv{}, err
	}
	return sums[0], nil
}

// amplified bounds how far a wall's place at a given w moves where its outline moves by Delta.
func (p Payload) amplified() float64 {
	most := 0.0
	for _, s := range p.Slabs {
		for _, w := range s {
			most = max(most, w.Radius)
		}
	}
	return intervaljet.Up(p.Delta + math.Sqrt(intervaljet.Up(8*most*p.Delta)))
}
