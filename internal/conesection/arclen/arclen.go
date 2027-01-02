// Package arclen encloses the length of a conesection.Hyperbola.
package arclen

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/boredshaft"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
)

type iv = intervaljet.Interval

func pt(x float64) iv { return intervaljet.Point(x) }

// Hyperbola encloses the length of the curve rise·√(off² + x²) from x[0] to x[1]. Its slope at x is rise·x/√(off² + x²), so the
// length is the integral of √(1 + rise²·x²/(off² + x²)). Taylor's theorem encloses each cell's share.
func Hyperbola(off, rise iv, x [2]iv) (iv, bool) {
	from, span := x[0], x[1].Sub(x[0])
	if !(span.Lo > 0) {
		return iv{}, false
	}
	square, steep := boredshaft.SeriesConst(off.Sq()), rise.Sq()
	read := func(t iv) (boredshaft.Series, bool) {
		at := boredshaft.SeriesConst(from).Add(boredshaft.SeriesVar(t).Scale(span))
		across := at.Mul(at)
		share, ok := across.Scale(steep).Div(square.Add(across))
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
