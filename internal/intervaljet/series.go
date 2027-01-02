package intervaljet

// Order is the number of Taylor coefficients past the value that a Series holds. It is even.
const Order = 8

// Series encloses the Taylor coefficients of a function of one variable, up to Order: entry k is the k-th derivative over
// k!. Built about a point, the entries are that point's coefficients. Built over a cell, each entry holds that coefficient
// at every place of the cell, so entry Order bounds the remainder of the expansion about any point of it.
type Series [Order + 1]Interval

// SeriesConst is the constant x.
func SeriesConst(x Interval) Series {
	var s Series
	s[0] = x
	return s
}

// SeriesVar is the variable itself at x.
func SeriesVar(x Interval) Series {
	s := SeriesConst(x)
	s[1] = Point(1)
	return s
}

func (a Series) Add(b Series) Series {
	for k := range a {
		a[k] = a[k].Add(b[k])
	}
	return a
}

func (a Series) Sub(b Series) Series {
	for k := range a {
		a[k] = a[k].Sub(b[k])
	}
	return a
}

// Scale is a·x for a constant x.
func (a Series) Scale(x Interval) Series {
	for k := range a {
		a[k] = a[k].Mul(x)
	}
	return a
}

func (a Series) Mul(b Series) Series {
	var out Series
	for k := range out {
		for j := range k + 1 {
			out[k] = out[k].Add(a[j].Mul(b[k-j]))
		}
	}
	return out
}

// Div is a/b; ok is false when b's value may hold zero. From out·b = a, each coefficient follows from those below it.
func (a Series) Div(b Series) (Series, bool) {
	inverse, ok := Point(1).Div(b[0])
	if !ok {
		return Series{}, false
	}
	var out Series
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
func (a Series) Sqrt() (Series, bool) {
	root, ok := a[0].Sqrt()
	if !ok || !(root.Lo > 0) {
		return Series{}, false
	}
	inverse, ok := Point(0.5).Div(root)
	if !ok {
		return Series{}, false
	}
	out := SeriesConst(root)
	for k := 1; k <= Order; k++ {
		rest := a[k]
		for j := 1; j < k; j++ {
			rest = rest.Sub(out[j].Mul(out[k-j]))
		}
		out[k] = rest.Mul(inverse)
	}
	return out, true
}
