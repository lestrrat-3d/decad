package flatshaft

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/boredshaft"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
)

// This file encloses what one piece of a flat takes from the shaft (agent-docs/flat-shaft-design.md §4).

type series = boredshaft.Series

// pi encloses π.
var pi = iv{Lo: math.Pi, Hi: math.Nextafter(math.Pi, 4)}

// taken is what one piece removes: its volume and the areas of the wall it takes away and of the plane side it adds, and the
// first moments of that volume along the flat's direction and along the axis.
type taken struct{ volume, wall, side, moment, rise iv }

// arctan encloses the arctangent of x in [0, 1]. Two halvings of the angle bring x below 0.2, and the alternating series stops
// within its next term of the value.
func arctan(x iv) iv {
	one := func(x iv) iv {
		for range 2 {
			root, _ := pt(1).Add(x.Sq()).Sqrt()
			x, _ = x.Div(pt(1).Add(root))
		}
		const terms = 13
		square, power, sum := x.Sq(), x, iv{}
		for n := range terms {
			term, _ := power.Div(pt(float64(2*n + 1)))
			if n%2 == 1 {
				term = term.Neg()
			}
			sum, power = sum.Add(term), power.Mul(square)
		}
		rest := power.Abs() / (2*terms + 1)
		return sum.Add(iv{Lo: -intervaljet.Up(rest), Hi: intervaljet.Up(rest)}).Mul(pt(4))
	}
	return iv{Lo: max(0, one(pt(x.Lo)).Lo), Hi: one(pt(x.Hi)).Hi}
}

// angle encloses the angle from the flat's direction to where a flat at the distance off leaves the circle of the radius, and
// half the width of the flat there. off is positive and not proven above radius.
func angle(radius, off iv) (iv, iv) {
	room := radius.Sub(off)
	room.Lo = max(room.Lo, 0)
	half, _ := room.Mul(radius.Add(off)).Sqrt()
	share, _ := half.Div(radius.Add(off))
	share.Hi = min(share.Hi, 1)
	return arctan(share).Mul(pt(2)), half
}

// segment encloses the area between the circle of the radius and the chord at the distance off from its centre.
func segment(radius, off iv) iv {
	a, half := angle(radius, off)
	return radius.Sq().Mul(a).Sub(off.Mul(half))
}

// at is what an integrand reads at one place of a piece. All of it is in the variable t in [0, 1].
type at struct {
	z, radius, off series
	half           series // half the width of the flat
	angle          series // from the flat's direction to where the flat leaves the circle
	speed          series // |dz/dt|
	spread         series // |d half/dt|, up to one sign for the whole piece
}

// reading evaluates the piece at t. Where the flat runs out at one end, z moves from there by t² times the piece's length. half
// is then t times a root that stays positive, so every integrand is smooth.
func (p Piece) reading(t series) (at, bool) {
	from, span := p.Ends[0], p.Ends[1].Sub(p.Ends[0])
	open := p.stops[0] == runsOut
	if p.stops[1] == runsOut {
		from, span, open = p.Ends[1], span.Neg(), true
	}
	length := iv{Lo: max(0, span.Lo), Hi: span.Hi}
	if span.Hi < 0 {
		length = span.Neg()
	}
	var out at
	step := t.Scale(span)
	out.speed = boredshaft.SeriesConst(length)
	if open {
		step = t.Mul(t).Scale(span)
		out.speed = t.Scale(length.Mul(pt(2)))
	}
	of := func(l Line) series { return boredshaft.SeriesConst(l.Value(from)).Add(step.Scale(l.Slope)) }
	out.z, out.radius, out.off = boredshaft.SeriesConst(from).Add(step), of(p.Round), of(p.Off)
	sum := out.radius.Add(out.off)
	var root series
	var ok bool
	if open {
		root, ok = sum.Scale(p.Round.Slope.Sub(p.Off.Slope).Mul(span)).Sqrt()
		out.half = t.Mul(root)
	} else {
		root, ok = sum.Mul(out.radius.Sub(out.off)).Sqrt()
		out.half = root
	}
	if !ok {
		return at{}, false
	}
	// half·half' is radius·radius' − off·off', and the angle's derivative (off·radius' − radius·off')/(radius·half).
	rate := span
	if open {
		rate = span.Mul(pt(2)) // dz/dt over t, which is half over root
	}
	var okSpread bool
	out.spread, okSpread = out.radius.Scale(p.Round.Slope).Sub(out.off.Scale(p.Off.Slope)).Scale(rate).Div(root)
	turn, okTurn := out.off.Scale(p.Round.Slope).Sub(out.radius.Scale(p.Off.Slope)).Scale(rate).Div(out.radius.Mul(root))
	share, okShare := out.half[0].Div(sum[0])
	if !okSpread || !okTurn || !okShare {
		return at{}, false
	}
	share = iv{Lo: max(0, share.Lo), Hi: min(1, share.Hi)}
	out.angle = boredshaft.SeriesConst(arctan(share).Mul(pt(2)))
	for k := 1; k <= boredshaft.Order; k++ {
		out.angle[k], _ = turn[k-1].Div(pt(float64(k)))
	}
	return out, true
}

// slant encloses how much longer a wall or a side is than its height.
func slant(l Line) iv {
	s, _ := pt(1).Add(l.Slope.Sq()).Sqrt()
	return s
}

func (p Piece) taken() (taken, bool) {
	third, _ := pt(2).Div(pt(3))
	sums, ok := p.sum(func(a at) [5]series {
		area := a.radius.Mul(a.radius).Mul(a.angle).Sub(a.off.Mul(a.half)).Mul(a.speed)
		width := a.half.Mul(a.speed)
		return [5]series{area, a.radius.Mul(a.angle).Mul(a.speed), width, a.half.Mul(a.half).Mul(width), a.z.Mul(area)}
	})
	two := pt(2)
	return taken{volume: sums[0], wall: sums[1].Mul(two).Mul(slant(p.Round)), side: sums[2].Mul(two).Mul(slant(p.Off)),
		moment: sums[3].Mul(third), rise: sums[4]}, ok
}

// rail encloses the length of one of the two edges between the piece's side and its wall. In the flat's directions its point is
// (off, ±half, z).
func (p Piece) rail() (iv, bool) {
	proven := true
	lean := boredshaft.SeriesConst(pt(1).Add(p.Off.Slope.Sq()))
	sums, ok := p.sum(func(a at) [5]series {
		speed, ok := a.speed.Mul(a.speed).Mul(lean).Add(a.spread.Mul(a.spread)).Sqrt()
		proven = proven && ok
		return [5]series{speed}
	})
	return sums[0], ok && proven && sums[0].Lo > 0 && !math.IsInf(sums[0].Hi, 1)
}

// The quadrature starts with firstCells cells of t, and halves one whose remainder may be wider than smallRest times its width
// and the integrand's size, down to 1/finestCells (boredshaft's sum).
const (
	firstCells  = 4
	finestCells = 512
	smallRest   = 0x1p-36
)

// sum integrates each of f's integrands over t from 0 to 1. Taylor's theorem encloses each cell's share: the terms below an even
// degree at the middle, and the coefficient of that degree over the whole cell.
func (p Piece) sum(f func(at) [5]series) ([5]iv, bool) {
	read := func(t iv) ([5]series, bool) {
		a, ok := p.reading(boredshaft.SeriesVar(t))
		if !ok {
			return [5]series{}, false
		}
		return f(a), true
	}
	var size [5]float64
	for i := range firstCells {
		if over, ok := read(iv{Lo: float64(i) / firstCells, Hi: float64(i+1) / firstCells}); ok {
			for k := range size {
				size[k] = max(size[k], over[k][0].Abs())
			}
		}
	}
	var sums [5]iv
	var add func(lo, h float64) bool
	add = func(lo, h float64) bool {
		over, ok := read(iv{Lo: lo, Hi: lo + h})
		var weights [boredshaft.Order + 1]iv
		power := h / 2
		for k := range weights { // 2(h/2)^(k+1)/(k+1); the powers are exact
			weights[k], _ = pt(2 * power).Div(pt(float64(k + 1)))
			power *= h / 2
		}
		fine := ok
		for k := range size {
			small := false
			for n := 0; n <= boredshaft.Order && fine; n += 2 {
				small = small || over[k][n].Mul(weights[n]).Width() <= smallRest*size[k]*h+0x1p-200
			}
			fine = fine && small
		}
		if !fine && h > 1.0/finestCells {
			return add(lo, h/2) && add(lo+h/2, h/2)
		}
		at, okAt := read(pt(lo + h/2))
		if !ok || !okAt {
			return false
		}
		for k := range sums {
			var below, best iv
			for n := 0; n <= boredshaft.Order; n += 2 {
				if cut := below.Add(over[k][n].Mul(weights[n])); n == 0 || cut.Width() < best.Width() {
					best = cut
				}
				below = below.Add(at[k][n].Mul(weights[n]))
			}
			sums[k] = sums[k].Add(best)
		}
		return true
	}
	for i := range firstCells {
		if !add(float64(i)/firstCells, 1.0/firstCells) {
			return sums, false
		}
	}
	return sums, true
}
