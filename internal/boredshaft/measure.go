// Package boredshaft states a round shaft with round bores through its wall as
// exact faces: the shaft's wall with two closed mouths for each bore, and one
// wall for each bore (agent-docs/bored-shaft-design.md).
package boredshaft

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
)

// iv is an outward-rounded float interval.
type iv = intervaljet.Interval

// Bore is a round hole in the coordinates of its shaft, whose axis is +Z from
// the origin: the hole's axis runs through Point along Dir, a unit vector to
// rounding. Both are enclosures, since the shaft's frame states the tool's
// recorded axis only to rounding.
type Bore struct {
	Point, Dir [3]iv
	Radius     iv
	// Slip is Cut.Slip.
	Slip float64
}

// Cut is what one bore removes from a shaft of radius R, each value enclosed.
//
// With a the shaft's axis and d the bore's, n = a × d / |a × d| is normal to
// both, and x is the coordinate along n in the bore's cross-section. The line of
// the bore at x passes the shaft's axis at distance |Offset + x|, so it runs
// inside the shaft for 2·sqrt(R² − (Offset + x)²)/Sin and the cross-section is
// 2·sqrt(r² − x²) wide there.
type Cut struct {
	// Sin and Cos are of the angle between the two axes.
	Sin, Cos iv
	// Offset is the signed distance along n from the shaft's axis to the bore's.
	Offset iv
	// Normal is n, Axis the bore's unit direction, and Foot the point of the
	// bore's axis nearest the shaft's.
	Normal, Axis, Foot [3]iv
	// Radius is the bore's.
	Radius iv
	// Volume is the removed volume, and Moment its first moment along n about
	// Foot: the removed solid is symmetric about Foot in the two directions
	// normal to n, so its centroid is Foot + (Moment/Volume)·n.
	Volume, Moment iv
	// ShaftArea is the area the two mouths take from the shaft's wall, and
	// BoreArea the area of the bore's wall inside the shaft.
	ShaftArea, BoreArea iv
	// Low and High enclose the removed solid's heights, and Reach how far along
	// the bore's axis from Foot it extends.
	Low, High, Reach iv
	// Inner is a place on the bore's axis, counted from Foot along Axis, that no
	// point of the far mouth lies before. The near mouth lies before its negative.
	Inner iv
	// Ends are the places of the tool's two ends, counted alike, and Stops tells
	// of each whether it lies inside the shaft. At most one does. The integrals
	// above are those of the whole bore either way (taken).
	Ends  [2]iv
	Stops [2]bool
	// Slip bounds how far, anywhere across the shaft, a point of the held bore's
	// wall or floor can lie from the one the tool's record denotes, measured in
	// the shaft's coordinates.
	Slip float64
}

// The cross-section is summed over firstCells cells of t, and a cell whose remainder may be wider than smallRemainder
// times its width and the integrand's size is halved, down to 1/finestCells.
const (
	firstCells     = 4
	finestCells    = 512
	smallRemainder = 0x1p-30
)

// Measure encloses what b removes from a shaft whose radius R encloses. ok is false
// where the bore is not proven to pass the wall as two separate mouths: its
// axis is within 1/8 of parallel to the shaft's, or the bore is not strictly
// inside the shaft's radius by the arithmetic's own rounding.
func Measure(R iv, b Bore) (Cut, bool) {
	c, ok := place(R, b)
	return c, ok && c.integrate(R)
}

// place is Measure without the four integrals, which cost far more than all the rest.
func place(R iv, b Bore) (Cut, bool) {
	pt := intervaljet.Point
	r := b.Radius
	if !(R.Lo > 0) || !(r.Lo > 0) {
		return Cut{}, false
	}
	d := b.Dir
	// The recorded direction is a unit vector to rounding only.
	norm, ok := d[0].Sq().Add(d[1].Sq()).Add(d[2].Sq()).Sqrt()
	if !ok || !(norm.Lo > 0) {
		return Cut{}, false
	}
	for i := range d {
		d[i], _ = d[i].Div(norm)
	}
	sin, ok := d[0].Sq().Add(d[1].Sq()).Sqrt()
	if !ok || !(sin.Lo >= 0.125) {
		return Cut{}, false
	}
	var c Cut
	c.Sin, c.Cos, c.Axis, c.Radius, c.Slip = sin, d[2], d, r, b.Slip
	nx, _ := d[1].Neg().Div(sin)
	ny, _ := d[0].Div(sin)
	c.Normal = [3]iv{nx, ny, pt(0)}
	p := b.Point
	c.Offset = p[0].Mul(nx).Add(p[1].Mul(ny))
	edge := pt(c.Offset.Abs()).Add(r)
	if !(edge.Hi < R.Lo) {
		return Cut{}, false
	}
	// u = n × a is the horizontal direction along the bore; the bore's axis
	// meets the plane through the shaft's axis normal to u at Foot.
	ux, uy := ny, nx.Neg()
	along, _ := p[0].Mul(ux).Add(p[1].Mul(uy)).Div(sin) // how far Point is past Foot along Dir
	for i := range p {
		c.Foot[i] = p[i].Sub(along.Mul(d[i]))
	}

	// A removed point is Foot + x·n + y·m + s·d with |y| ≤ r and
	// |s·Sin − y·Cos| ≤ sqrt(R² − (e + x)²) ≤ R: its height above Foot is
	// y/Sin + w·Cos/Sin with |w| ≤ R.
	rise, _ := r.Add(R.Mul(pt(c.Cos.Abs()))).Div(sin)
	c.Low, c.High = c.Foot[2].Sub(rise), c.Foot[2].Add(rise)
	lean := r.Mul(pt(c.Cos.Abs()))
	c.Reach, _ = R.Add(lean).Div(sin)
	// A mouth's point is at (y·Cos ± sqrt(R² − (e + x)²))/Sin.
	least, ok := R.Sq().Sub(edge.Sq()).Sqrt()
	if !ok {
		return Cut{}, false
	}
	c.Inner, _ = least.Sub(lean).Div(sin)
	return c, true
}

// integrate fills in the four integrals of c, which place made for the same R.
func (c *Cut) integrate(R iv) bool {
	sums, ok := c.sum(R, func(q quad) [4]series {
		volume := q.chord.Mul(q.half).Mul(q.speed)
		inverse, _ := q.half.Mul(q.speed).Div(q.chord)
		return [4]series{volume, q.x.Mul(volume), inverse, q.chord.Mul(q.angle)}
	})
	if !ok {
		return false
	}
	pt := intervaljet.Point
	volume, moment, shaft, bore := sums[0], sums[1], sums[2], sums[3]
	scale := func(sum iv) iv {
		out, _ := sum.Mul(pt(4)).Div(c.Sin)
		return out
	}
	c.Volume, c.Moment = scale(volume), scale(moment)
	c.ShaftArea = scale(shaft.Mul(R))
	c.BoreArea = scale(bore.Mul(c.Radius))
	return true
}

// quad is what an integrand reads at one place of the cross-section: x, half = sqrt(r² − x²), chord =
// sqrt(R² − (e + x)²), speed = |dx/dt| and angle = |dx/dt| over half.
type quad struct{ x, half, chord, speed, angle series }

// sum integrates each of f's integrands over x from −r to r. ok is false where the shaft's root is not proven positive.
//
// x = ±r(1 − t²)/(1 + t²) for t in [0, 1] makes sqrt(r² − x²) = 2rt/(1 + t²) and dx = 4rt/(1 + t²)² dt, so every integrand
// is rational in t but for the one root of the shaft. On a cell of half-width w about m, Taylor's theorem gives the
// integrand as the sum of a_k(m)·τ^k for k below order plus a_order(ξ)·τ^order for some ξ in the cell. Over τ from −w to
// w the odd powers vanish and the even ones integrate to 2w^(k+1)/(k+1). τ^order is never negative, so the remainder
// integrates to a value of a_order over the whole cell times 2w^(order+1)/(order+1).
func (c *Cut) sum(R iv, f func(quad) [4]series) ([4]iv, bool) {
	pt := intervaljet.Point
	one, two := intervaljet.SeriesConst(pt(1)), pt(2)
	radius, offset, square := intervaljet.SeriesConst(c.Radius), intervaljet.SeriesConst(c.Offset), intervaljet.SeriesConst(R.Sq())
	integrands := func(t series, sign float64) ([4]series, bool) {
		square1 := t.Mul(t)
		under := one.Add(square1)
		x, okX := radius.Mul(one.Sub(square1)).Div(under)
		x = x.Scale(pt(sign))
		half, okHalf := t.Scale(two.Mul(c.Radius)).Div(under)     // sqrt(r² − x²)
		speed, okSpeed := half.Scale(two).Div(under)              // |dx/dt|
		angle, okAngle := intervaljet.SeriesConst(two).Div(under) // |dx/dt| over sqrt(r² − x²)
		off := offset.Add(x)
		chord, ok := square.Sub(off.Mul(off)).Sqrt() // sqrt(R² − (e + x)²)
		if !ok || !okX || !okHalf || !okSpeed || !okAngle {
			return [4]series{}, false
		}
		return f(quad{x: x, half: half, chord: chord, speed: speed, angle: angle}), true
	}
	// size is each integrand's largest value over the first cells, which its remainders are measured against.
	var size [4]float64
	for i := range firstCells {
		for _, sign := range [2]float64{1, -1} {
			lo := float64(i) / firstCells
			if over, ok := integrands(intervaljet.SeriesVar(iv{Lo: lo, Hi: lo + 1.0/firstCells}), sign); ok {
				for k := range size {
					size[k] = max(size[k], math.Abs(over[k][0].Lo), math.Abs(over[k][0].Hi))
				}
			}
		}
	}
	var sums [4]iv
	var add func(lo, h, sign float64) bool
	add = func(lo, h, sign float64) bool {
		finest := h <= 1.0/finestCells
		halve := func() bool { return add(lo, h/2, sign) && add(lo+h/2, h/2, sign) }
		over, ok := integrands(intervaljet.SeriesVar(iv{Lo: lo, Hi: lo + h}), sign)
		if !ok {
			return !finest && halve()
		}
		// weights[k] is 2(h/2)^(k+1)/(k+1); the powers are exact for a dyadic h.
		var weights [order + 1]iv
		power := h / 2
		for k := 0; k <= order; k++ {
			weights[k], _ = pt(2 * power).Div(pt(float64(k + 1)))
			power *= h / 2
		}
		// The expansion may be cut at any even degree n: the terms below n at the midpoint, and coefficient n over the
		// whole cell. Every cut encloses the integral, so the narrowest is taken. A low one is narrower where the root
		// comes near zero and the high coefficients grow large. A cell is halved until the narrowest remainder is small.
		if !finest {
			for i := range over {
				small := false
				for n := 0; n <= order; n += 2 {
					small = small || over[i][n].Mul(weights[n]).Width() <= smallRemainder*size[i]*h+0x1p-200
				}
				if !small {
					return halve()
				}
			}
		}
		at, ok := integrands(intervaljet.SeriesVar(pt(lo+h/2)), sign)
		if !ok {
			return false
		}
		for i := range sums {
			var below, best iv
			for n := 0; n <= order; n += 2 {
				cut := below.Add(over[i][n].Mul(weights[n]))
				if n == 0 || cut.Width() < best.Width() {
					best = cut
				}
				below = below.Add(at[i][n].Mul(weights[n]))
			}
			sums[i] = sums[i].Add(best)
		}
		return true
	}
	for i := range firstCells {
		for _, sign := range [2]float64{1, -1} {
			if !add(float64(i)/firstCells, 1.0/firstCells, sign) {
				return sums, false
			}
		}
	}
	return sums, true
}

// crossingGap bounds how far apart two mouths lie at the same t, both of cylinders
// that R and c enclose. One is the true mouth, and the other the held cylinders'.
//
// With g = e + x the point at t is g along n, w = sqrt(R² − g²) along u, the
// bore's horizontal direction, and (y ± w·Cos)/Sin above Foot. Each term differs by
// at most its factors' widths, and w by at most (|g|·|Δg| + R·|ΔR|)/w at the least w,
// which grows without limit as a mouth nears the shaft's side.
func crossingGap(R iv, c Cut) (float64, bool) {
	g := intervaljet.Point(c.Offset.Abs()).Add(c.Radius).Hi
	least, ok := R.Sq().Sub(intervaljet.Point(g).Sq()).Sqrt()
	if !ok || !(least.Lo > 0) {
		return 0, false
	}
	turned := c.Normal[0].Width() + c.Normal[1].Width() // of n, and of u, which has the same two parts
	dg := c.Offset.Width() + c.Radius.Width()
	dw := (g*dg + R.Hi*R.Width()) / least.Lo
	across := dg + dw + turned*(g+R.Hi)
	cos := c.Cos.Abs()
	rise := (c.Radius.Width()+dw*cos+R.Hi*c.Cos.Width())/c.Sin.Lo +
		(c.Radius.Hi+R.Hi*cos)*c.Sin.Width()/(c.Sin.Lo*c.Sin.Lo)
	return (across + rise + c.Foot[2].Width()) * (1 + 0x1p-40), true
}

// Clear reports whether a and b are proven to remove no common point. Every
// point a bore removes is within its radius of its axis, at a place in within. So
// the two are apart where those pieces of the axes are. Disjoint height
// slabs prove it at once, and so does a flat end with all of the other bore beyond it.
func Clear(a, b Cut) bool {
	return a.High.Hi < b.Low.Lo || b.High.Hi < a.Low.Lo || beyondEnd(a, b) || beyondEnd(b, a) ||
		apart(a, b, a.within(), b.within())
}

// within holds the places along the axis, counted from Foot, of every point that c removes.
func (c Cut) within() iv {
	out := iv{Lo: -c.Reach.Hi, Hi: c.Reach.Hi}
	if c.Stops[0] {
		out.Lo = c.Ends[0].Lo
	}
	if c.Stops[1] {
		out.Hi = c.Ends[1].Hi
	}
	return out
}

// blind reports whether c ends inside the shaft.
func (c Cut) blind() bool { return c.Stops[0] || c.Stops[1] }

// beyondEnd reports whether the flat end of a inside the shaft lies between all that a removes and all that b does.
func beyondEnd(a, b Cut) bool {
	if !a.blind() {
		return false
	}
	var from, cos iv
	for k := range 3 {
		from = from.Add(b.Foot[k].Sub(a.Foot[k]).Mul(a.Axis[k]))
		cos = cos.Add(a.Axis[k].Mul(b.Axis[k]))
	}
	// A point of b lies within its radius times the sine of the angle between the axes of its own place on b's.
	square := iv{Hi: max(0, intervaljet.Point(1).Sub(cos.Sq()).Hi)}
	sin, ok := square.Sqrt()
	if !ok {
		return false
	}
	places := give(from.Add(b.within().Mul(cos)), b.Radius.Mul(sin).Hi)
	return a.Stops[0] && places.Hi < a.Ends[0].Lo || a.Stops[1] && places.Lo > a.Ends[1].Hi
}

// ClearOutside reports whether the two bars that a and b were measured from are
// proven to have no common point outside the shaft. Such a point of a bar lies
// between one of its mouths and the end on that side, so within its radius of the
// axis from Inner to that end. A bar has none on a side it stops on. Inside the
// shaft the bars may meet.
func ClearOutside(a, b Cut) bool {
	outer := func(c Cut) []iv {
		out := []iv{{Lo: c.Ends[0].Lo, Hi: -c.Inner.Lo}, {Lo: c.Inner.Lo, Hi: c.Ends[1].Hi}}
		if c.Stops[0] {
			return out[1:]
		}
		if c.Stops[1] {
			return out[:1]
		}
		return out
	}
	for _, s := range outer(a) {
		for _, t := range outer(b) {
			if !apart(a, b, s, t) {
				return false
			}
		}
	}
	return true
}

// stopsInside reports whether the flat end of c's bar at the place at is proven
// inside a shaft of radius R between the heights low and high. A point of the end at (x, y) of the
// bar's cross-section lies e + x along Normal and at·Sin − y·Cos across it from the
// shaft's axis, and at most the bar's radius above or below the end's middle.
func stopsInside(R iv, low, high float64, c Cut, at iv) bool {
	abs := func(x iv) iv { return intervaljet.Point(x.Abs()) }
	side := abs(c.Offset).Add(c.Radius)
	ahead := abs(at.Mul(c.Sin)).Add(abs(c.Cos).Mul(c.Radius))
	middle := c.Foot[2].Add(at.Mul(c.Cos))
	return side.Sq().Add(ahead.Sq()).Hi < R.Sq().Lo && middle.Sub(c.Radius).Lo > low && middle.Add(c.Radius).Hi < high
}

// pi encloses π.
var pi = iv{Lo: math.Pi, Hi: math.Nextafter(math.Pi, 4)}

// taken is what joining the bar that c was measured from to a shaft of radius R
// takes away from the two solids' sums: the volume of their common part, all the
// area that ends up inside, and the first moment of the common part about the
// shaft's origin.
//
// The common part of the two has the same volume, area and first moment.
//
// A bar that passes the shaft takes what Measure states. One that stops at the
// place E takes, over its cross-section (x, y) with y along Axis × Normal, the
// length from E to the one mouth at (y·Cos ± w)/Sin, w² = R² − (e + x)². The terms
// in x, w and w·x are half of what Measure states, by the half turn about Normal,
// and the others are moments of a disc.
func (c Cut) taken(R iv) (volume, area iv, moment [3]iv) {
	pt := intervaljet.Point
	stop, mouth := c.Ends[0], pt(1)
	if c.Stops[1] {
		stop, mouth = c.Ends[1], pt(-1)
	} else if !c.Stops[0] {
		for k := range moment {
			moment[k] = c.Foot[k].Mul(c.Volume).Add(c.Normal[k].Mul(c.Moment))
		}
		return c.Volume, c.ShaftArea.Add(c.BoreArea), moment
	}
	half, disc := pt(0.5), pi.Mul(c.Radius.Sq())
	bend := disc.Mul(c.Radius.Sq()).Mul(pt(0.25)) // ∫y² over the disc
	from := stop.Mul(mouth)
	volume = c.Volume.Mul(half).Sub(from.Mul(disc))
	area = c.ShaftArea.Add(c.BoreArea).Mul(half).Sub(from.Mul(pt(2)).Mul(pi).Mul(c.Radius)).Add(disc)
	across, _ := c.Cos.Mul(bend).Div(c.Sin)
	squares, _ := c.Cos.Sq().Mul(bend).Add(R.Sq().Sub(c.Offset.Sq()).Mul(disc)).Sub(bend).Div(c.Sin.Sq())
	along := squares.Sub(stop.Sq().Mul(disc)).Mul(half)
	upright := intervaljet.Cross3V(c.Axis, c.Normal)
	for k := range moment {
		moment[k] = c.Foot[k].Mul(volume).Add(c.Normal[k].Mul(c.Moment).Mul(half)).
			Add(upright[k].Mul(across).Add(c.Axis[k].Mul(along)).Mul(mouth))
	}
	return volume, area, moment
}

// boreWall is the area of the bore's wall inside the shaft. One that stops at E runs from there to its one mouth.
func (c Cut) boreWall() iv {
	around := intervaljet.Point(2).Mul(pi).Mul(c.Radius)
	half := c.BoreArea.Mul(intervaljet.Point(0.5))
	switch {
	case c.Stops[0]:
		return half.Sub(c.Ends[0].Mul(around))
	case c.Stops[1]:
		return half.Add(c.Ends[1].Mul(around))
	}
	return c.BoreArea
}

// shaftWall is the area that the mouths of c take from the shaft's wall.
func (c Cut) shaftWall() iv {
	if c.blind() {
		return c.ShaftArea.Mul(intervaljet.Point(0.5))
	}
	return c.ShaftArea
}

// apart reports whether the pieces s of a's axis and t of b's are proven farther
// apart than the two radii together. The squared distance is enclosed over ever
// smaller boxes of the two axis parameters, and a box that cannot be told apart at
// the last depth leaves the answer open.
func apart(a, b Cut, s, t iv) bool {
	need := a.Radius.Add(b.Radius).Sq().Hi
	var tell func(s, t iv, depth int) bool
	tell = func(s, t iv, depth int) bool {
		var sum iv
		for i := range 3 {
			sum = sum.Add(a.Foot[i].Add(s.Mul(a.Axis[i])).Sub(b.Foot[i].Add(t.Mul(b.Axis[i]))).Sq())
		}
		if sum.Lo > need {
			return true
		}
		if depth == 0 {
			return false
		}
		sm, tm := s.Lo+(s.Hi-s.Lo)/2, t.Lo+(t.Hi-t.Lo)/2
		for _, half := range [4][2]iv{{{Lo: s.Lo, Hi: sm}, {Lo: t.Lo, Hi: tm}}, {{Lo: s.Lo, Hi: sm}, {Lo: tm, Hi: t.Hi}},
			{{Lo: sm, Hi: s.Hi}, {Lo: t.Lo, Hi: tm}}, {{Lo: sm, Hi: s.Hi}, {Lo: tm, Hi: t.Hi}}} {
			if !tell(half[0], half[1], depth-1) {
				return false
			}
		}
		return true
	}
	return tell(s, t, 8)
}
