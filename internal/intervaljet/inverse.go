package intervaljet

import "math"

// pi encloses π.
var pi = Interval{Lo: math.Pi, Hi: math.Nextafter(math.Pi, 4)}

// Pi encloses π.
func Pi() Interval { return pi }

// Arctan encloses the arctangent of x in [0, 1]. Two halvings of the angle bring x below 0.2, and the alternating series stops
// within its next term of the value.
func Arctan(x Interval) Interval {
	one := func(x Interval) Interval {
		for range 2 {
			root, _ := Point(1).Add(x.Sq()).Sqrt()
			x, _ = x.Div(Point(1).Add(root))
		}
		const terms = 13
		square, power, sum := x.Sq(), x, Interval{}
		for n := range terms {
			term, _ := power.Div(Point(float64(2*n + 1)))
			if n%2 == 1 {
				term = term.Neg()
			}
			sum, power = sum.Add(term), power.Mul(square)
		}
		rest := power.Abs() / (2*terms + 1)
		return sum.Add(Interval{Lo: -Up(rest), Hi: Up(rest)}).Mul(Point(4))
	}
	return Interval{Lo: max(0, one(Point(x.Lo)).Lo), Hi: one(Point(x.Hi)).Hi}
}

// Turn encloses the angle from one direction of the plane to another that is counterclockwise of it by less than half a turn.
// cross and dot are the products of two vectors along them. ok is false unless cross is proven positive.
func Turn(cross, dot Interval) (Interval, bool) {
	if !(cross.Lo > 0) {
		return Interval{}, false
	}
	// The tangent of half the angle is cross/(length + dot), and that of half the rest of the half turn cross/(length − dot).
	back := dot.Lo+dot.Hi < 0
	if back {
		dot = dot.Neg()
	}
	length, ok := cross.Sq().Add(dot.Sq()).Sqrt()
	if !ok {
		return Interval{}, false
	}
	half, ok := cross.Div(length.Add(dot))
	if !ok || !(half.Hi < 2) {
		return Interval{}, false
	}
	half.Lo, half.Hi = min(max(half.Lo, 0), 1), max(half.Hi, 0)
	angle := Interval{}
	if half.Hi <= 1 {
		angle = Arctan(half)
	} else { // dot may be just past zero on the other side, and the arctangent grows no faster than its argument
		angle = Arctan(Interval{Lo: half.Lo, Hi: 1})
		angle.Hi = Up(angle.Hi + Up(half.Hi-1))
	}
	angle = angle.Mul(Point(2))
	if back {
		angle = pi.Sub(angle)
	}
	return angle, true
}

// Arsinh encloses the inverse hyperbolic sine of x. Halving the result brings x below 0.2, where the series of the inverse
// hyperbolic tangent of x/√(1+x²) has terms of one sign that fall by more than a factor 25 each.
func Arsinh(x Interval) (Interval, bool) {
	if !x.FiniteOrdered() || x.Abs() > 0x1p100 {
		return Interval{}, false
	}
	one := func(at float64) Interval {
		x, scale := Point(math.Abs(at)), 1.0
		for x.Hi > 0.2 {
			root, _ := Point(1).Add(x.Sq()).Sqrt()
			long, _ := Point(2).Mul(Point(1).Add(root)).Sqrt()
			x, _ = x.Div(long)
			scale *= 2
		}
		root, _ := Point(1).Add(x.Sq()).Sqrt()
		x, _ = x.Div(root)
		const terms = 13
		square, power, sum := x.Sq(), x, Interval{}
		for n := range terms {
			term, _ := power.Div(Point(float64(2*n + 1)))
			sum, power = sum.Add(term), power.Mul(square)
		}
		sum.Hi = Up(sum.Hi + Up(power.Abs()/(2*terms))) // the terms left out add up to less than 1/(1−0.04) of the first
		sum = sum.Mul(Point(scale))
		if at < 0 {
			return sum.Neg()
		}
		return sum
	}
	return Interval{Lo: one(x.Lo).Lo, Hi: one(x.Hi).Hi}, true
}
