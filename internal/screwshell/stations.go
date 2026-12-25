package screwshell

import (
	"math"
	"slices"
)

// cornerWant is how far a facet at an end crossing may leave the surface, in millimetres. A station bound larger than
// this moves the corner a later cut makes there.
const cornerWant = 0.00025

// marks are the shared station angles, and where a corner of the groove crosses either end, all in turns.
type marks struct {
	at    []float64
	cross [2][]float64
}

// Choose finds the stations: the coarsest step of at least N a turn whose facets stay within want of the surface,
// halved at the end crossings as often as the corner spacing needs. It returns nil and the reason where 1024 a turn do
// not do, where the shell would have too many facets, or where Work runs out.
func (in Input) Choose(want float64) ([]float64, string) {
	why := "the pitch is too fine for its radius"
	for n := in.N; n <= 1024; n += max(1, n/6) {
		if in.departure(1/float64(n), 0) > want {
			continue
		}
		for g := range 7 {
			if in.departure(1/float64(n<<g), 0) > cornerWant {
				continue
			}
			// stations and spaced read each angle for the eight crossings, and near each of those the step is halved g times.
			if err := in.charge(16 * (n + 32*(g+2))); err != nil {
				return nil, err.Error()
			}
			m, no := in.stations(n, g)
			if no != "" {
				return nil, no
			}
			if why = in.spaced(m); why != "" {
				continue
			}
			if in.most(len(m.at)) > maxFacets {
				return nil, "the groove has too many turns"
			}
			return m.at, ""
		}
	}
	return nil, why
}

// stations lists the shared angles for the step 1/n, halved grade times at every crossing.
func (in Input) stations(n, grade int) (marks, string) {
	var m marks
	same := in.same()
	var events []float64
	for e, h := range [2]float64{0, in.L} {
		for _, c := range in.Q {
			t := (h - c[1]) / in.P
			if in.Stopped && t > in.Turns-same {
				if t < in.Turns+same {
					return m, "the groove ends where it crosses an end"
				}
				continue
			}
			events = append(events, frac(t))
			m.cross[e] = append(m.cross[e], frac(t))
		}
	}
	var keep []float64
	if in.Stopped {
		if len(m.cross[1]) > 0 {
			return m, "the stopped groove's end meets an end plane"
		}
		// The flat end stands on its own exact angle. A crossing there takes that angle: it then moves along its end by
		// no more than floats allows, while the flat end would move across the axis by its whole radius's share.
		stop := frac(in.Turns)
		events = slices.DeleteFunc(events, func(e float64) bool { return apartTurns(e, stop) <= same })
		events = append(events, stop)
	}
	slices.Sort(events)
	for _, e := range events {
		if len(keep) == 0 || e-keep[len(keep)-1] > same {
			keep = append(keep, e)
		}
	}
	if len(keep) > 1 && apartTurns(keep[0], keep[len(keep)-1]) <= same {
		keep = keep[:len(keep)-1]
	}
	whole := 1 / float64(n)
	least := whole / float64(int(1)<<grade)
	for i, e := range keep {
		next := 1 + keep[0]
		if i+1 < len(keep) {
			next = keep[i+1]
		}
		gap := next - e
		off := []float64{0}
		for off[len(off)-1] < gap/2 {
			d := off[len(off)-1]
			off = append(off, d+min(whole, max(least, d)))
		}
		s := gap / 2 / off[len(off)-1]
		for _, d := range off {
			m.at = append(m.at, frac(e+d*s))
		}
		for k := len(off) - 2; k > 0; k-- {
			m.at = append(m.at, frac(next-off[k]*s))
		}
	}
	slices.Sort(m.at)
	return m, ""
}

// spaced reports why two corners of the shell may lie within their two bounds, or an empty string. It reads the steps
// and builds nothing.
func (in Input) spaced(m marks) string {
	at, n, same := m.at, len(m.at), in.same()
	low := in.least()
	slope, gap := 0.0, in.Q[0][1]+in.P-in.Q[3][1]
	for i := range 3 {
		dz := in.Q[i+1][1] - in.Q[i][1]
		gap, slope = min(gap, dz), max(slope, math.Abs(in.Q[i+1][0]-in.Q[i][0])/dz)
	}
	r := in.round() * (2 + slope)
	step := func(k int) float64 { return stepAt(at, (k+n)%n) }
	bound := func(k int) float64 { return in.departure(max(step(k-1), step(k)), 0)*(1+1e-9) + r }
	top := 0.0
	for k := range n {
		w, b := step(k), bound(k)
		top = max(top, b)
		if !(0.95*low*2*math.Pi*w > b+bound(k+1)) {
			return "two stations nearly share an angle"
		}
		for e, cross := range m.cross {
			d, over := 1.0, w
			for _, c := range cross {
				x := frac(at[k] - c) // the line that crossed the near end last, or crosses the far one next
				if e == 1 {
					x = frac(c - at[k])
				}
				if x > 2*same && x < 1-2*same {
					d = min(d, x)
				}
			}
			if e == 1 {
				over = step(k - 1)
			}
			if !(in.P*d > b+in.departure(max(step(k-1), w), in.P*(d+over))*(1+1e-9)+r) {
				return "a corner crosses an end too slowly"
			}
		}
	}
	if !(min(gap, in.L, 0.95*low) > 2*top) || in.Gap > 0 && !(in.Gap > 1.1*top) {
		return "the groove is too fine for its step"
	}
	if in.Stopped && !(min(in.Q[0][1]+in.P*in.Turns, in.L-in.Q[3][1]-in.P*in.Turns) > 2*top) {
		return "the stopped groove's end meets an end plane"
	}
	return ""
}

// apartTurns is how far apart two angles in turns, each from zero to one, lie around the circle.
func apartTurns(a, b float64) float64 {
	d := math.Abs(a - b)
	return min(d, 1-d)
}

// stepAt is the step from station k to the next, in turns.
func stepAt(at []float64, k int) float64 {
	if k+1 == len(at) {
		return 1 + at[0] - at[k]
	}
	return at[k+1] - at[k]
}
