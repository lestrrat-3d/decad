package boredshaft

import "github.com/lestrrat-3d/decad/internal/intervaljet"

// order is the number of Taylor coefficients past the value that a series holds. It is even.
const order = 8

// series encloses the Taylor coefficients of a function of one variable, up to order: entry k is the k-th derivative over
// k!. Built about a point, the entries are that point's coefficients. Built over a cell, each entry holds that coefficient
// at every place of the cell, so entry order bounds the remainder of the expansion about any point of it.
type series [order + 1]iv

func seriesConst(x iv) series {
	var s series
	s[0] = x
	return s
}

// seriesVar is the variable itself at x.
func seriesVar(x iv) series {
	s := seriesConst(x)
	s[1] = intervaljet.Point(1)
	return s
}

func (a series) Add(b series) series {
	for k := range a {
		a[k] = a[k].Add(b[k])
	}
	return a
}

func (a series) Sub(b series) series {
	for k := range a {
		a[k] = a[k].Sub(b[k])
	}
	return a
}

// Scale is a·x for a constant x.
func (a series) Scale(x iv) series {
	for k := range a {
		a[k] = a[k].Mul(x)
	}
	return a
}

func (a series) Mul(b series) series {
	var out series
	for k := range out {
		for j := range k + 1 {
			out[k] = out[k].Add(a[j].Mul(b[k-j]))
		}
	}
	return out
}

// Div is a/b; ok is false when b's value may hold zero. From out·b = a, each coefficient follows from those below it.
func (a series) Div(b series) (series, bool) {
	inverse, ok := intervaljet.Point(1).Div(b[0])
	if !ok {
		return series{}, false
	}
	var out series
	for k := range out {
		rest := a[k]
		for j := 1; j <= k; j++ {
			rest = rest.Sub(b[j].Mul(out[k-j]))
		}
		out[k] = rest.Mul(inverse)
	}
	return out, true
}

// Sqrt is √a; ok is false unless a's value is proven positive. From out·out = a, each coefficient follows from those
// below it.
func (a series) Sqrt() (series, bool) {
	root, ok := a[0].Sqrt()
	if !ok || !(root.Lo > 0) {
		return series{}, false
	}
	inverse, ok := intervaljet.Point(0.5).Div(root)
	if !ok {
		return series{}, false
	}
	out := seriesConst(root)
	for k := 1; k <= order; k++ {
		rest := a[k]
		for j := 1; j < k; j++ {
			rest = rest.Sub(out[j].Mul(out[k-j]))
		}
		out[k] = rest.Mul(inverse)
	}
	return out, true
}
