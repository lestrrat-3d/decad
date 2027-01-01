package cornerfamily

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// Steps is what the departure of one wall rests on, for levels equal steps of
// the amount, so that several counts along the wall read the corners once.
type Steps struct {
	// Corner is the part the two corner curves' chords add.
	Corner float64
	// step is one step of the amount, and drift, sweep and radius are what each
	// level spans. A line wall holds none.
	step                 float64
	drift, sweep, radius []float64
}

// Steps reads wall w over levels equal steps of the amount d. rise is the wall's
// height per unit amount.
func (cl *Loop) Steps(w *Walk, d, rise IV, levels int) (Steps, error) {
	var out Steps
	if w.From >= 0 {
		for _, i := range []int{w.From, w.To} {
			s, err := cl.Corners[i].Sag(d, rise, levels)
			if err != nil {
				return Steps{}, err
			}
			out.Corner = math.Max(out.Corner, s)
		}
	}
	if !w.IsCircular() {
		return out, nil
	}
	// swung is how far the wall's ends have turned at amount t.
	swung := func(t IV) ([2]IV, error) {
		turned := [2]IV{Q(0, 1), Q(0, 1)}
		for k, i := range []int{w.From, w.To} {
			if i < 0 {
				continue
			}
			a, err := cl.Corners[i].Swung(t)
			if err != nil {
				return turned, err
			}
			turned[k] = a
		}
		return turned, nil
	}
	// read is the wall's sweep and radius at amount t, its ends turned by a.
	read := func(t IV, a [2]IV) (float64, float64) {
		sweep := w.Sweep0
		if w.From >= 0 {
			sweep = Add(w.Sweep0, Sub(a[1], a[0]))
		}
		return upperAbs(sweep), upperAbs(Sub(w.Rad, Mul(Q(w.Sigma, 1), t)))
	}
	out.step = upperAbs(Mul(d, Q(1, int64(levels)))) // d is negative for a widening taper
	before, err := swung(Q(0, 1))
	if err != nil {
		return Steps{}, err
	}
	sweep, radius := read(Q(0, 1), before)
	for j := 1; j <= levels; j++ {
		t := Mul(d, Q(int64(j), int64(levels)))
		after, err := swung(t)
		if err != nil {
			return Steps{}, err
		}
		nextSweep, nextRadius := read(t, after)
		// A facet's vertices span one station step and the drift of an end
		// between the two levels.
		out.drift = append(out.drift, math.Max(upperAbs(Sub(after[0], before[0])), upperAbs(Sub(after[1], before[1]))))
		out.sweep = append(out.sweep, math.Max(sweep, nextSweep))
		out.radius = append(out.radius, math.Max(radius, nextRadius))
		before, sweep, radius = after, nextSweep, nextRadius
	}
	return out, nil
}

// Departure bounds how far the facets of the wall's denoted stations stand from
// it, with count steps along the wall.
func (s Steps) Departure(count int) float64 {
	worst := 0.0
	for j := range s.sweep {
		phi := proofbound.AbsSumUpper(proofbound.UpRound(s.sweep[j]/float64(count)), s.drift[j])
		worst = math.Max(worst, proofbound.AbsSumUpper(
			proofbound.ProductUpper(s.radius[j], proofbound.ProductUpper(phi, phi))/8,
			proofbound.ProductUpper(s.step, phi)/4))
	}
	if len(s.sweep) == 0 {
		return s.Corner
	}
	return proofbound.AbsSumUpper(worst, s.Corner)
}

func upperAbs(a IV) float64 { return proofbound.RatFloatUp(proofbound.IntervalAbsUpper(a)) }
