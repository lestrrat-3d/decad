// Package boredshaft states a round shaft with round bores through its wall as
// exact faces: the shaft's wall with two closed mouths for each bore, and one
// wall for each bore (agent-docs/bored-shaft-design.md).
package boredshaft

import (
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
}

// cells is the number of cells each half of the cross-section is summed over.
const cells = 512

// Measure encloses what b removes from a shaft whose radius R encloses. ok is false
// where the bore is not proven to pass the wall as two separate mouths: its
// axis is within 1/8 of parallel to the shaft's, or the bore is not strictly
// inside the shaft's radius by the arithmetic's own rounding.
func Measure(R iv, b Bore) (Cut, bool) {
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
	c.Sin, c.Cos, c.Axis, c.Radius = sin, d[2], d, r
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

	// x = ±r(1 − t²)/(1 + t²) for t in [0, 1] makes sqrt(r² − x²) = 2rt/(1 + t²)
	// and dx = 4rt/(1 + t²)² dt, so every integrand below is rational in t but
	// for the one root of the shaft. Each cell is summed by its midpoint's
	// value: a cell of width h integrates to h times that value plus h³/24
	// times the second derivative somewhere in the cell, which is enclosed
	// over the whole cell.
	type jet = intervaljet.Jet
	con := intervaljet.JetConst
	integrands := func(t jet, sign float64) ([4]jet, bool) {
		one := con(pt(1)).Add(t.Mul(t))
		x, _ := con(r).Mul(con(pt(1)).Sub(t.Mul(t))).Div(one)
		x = x.Scale(pt(sign))
		half, _ := con(pt(2).Mul(r)).Mul(t).Div(one) // sqrt(r² − x²)
		speed, _ := con(pt(2)).Mul(half).Div(one)    // |dx/dt|
		angle, _ := con(pt(2)).Div(one)              // |dx/dt| over sqrt(r² − x²)
		off := con(c.Offset).Add(x)
		chord, ok := con(R.Sq()).Sub(off.Mul(off)).Sqrt() // sqrt(R² − (e + x)²)
		if !ok || !(chord.V.Lo > 0) {
			return [4]jet{}, false
		}
		volume := chord.Mul(half).Mul(speed)
		inverse, _ := half.Mul(speed).Div(chord)
		return [4]jet{volume, x.Mul(volume), inverse, chord.Mul(angle)}, true
	}
	const h = 1.0 / cells
	var sums [4]iv
	for i := range cells {
		lo := float64(i) * h
		over, mid := con(iv{Lo: lo, Hi: lo + h}), con(pt(lo+h/2))
		over.A, mid.A = pt(1), pt(1)
		for _, sign := range [2]float64{1, -1} {
			bend, ok := integrands(over, sign)
			if !ok {
				return Cut{}, false
			}
			at, _ := integrands(mid, sign)
			for k := range sums {
				sums[k] = sums[k].Add(at[k].V).Add(bend[k].AA.Mul(pt(h * h / 24)))
			}
		}
	}
	width := pt(h)
	volume, moment, shaft, bore := sums[0], sums[1], sums[2], sums[3]
	scale := func(sum iv, k float64) iv {
		out, _ := sum.Mul(width).Mul(pt(k)).Div(sin)
		return out
	}
	c.Volume, c.Moment = scale(volume, 4), scale(moment, 4)
	c.ShaftArea = scale(shaft.Mul(R), 4)
	c.BoreArea = scale(bore.Mul(r), 4)

	// A removed point is Foot + x·n + y·m + s·d with |y| ≤ r and
	// |s·Sin − y·Cos| ≤ sqrt(R² − (e + x)²) ≤ R: its height above Foot is
	// y/Sin + w·Cos/Sin with |w| ≤ R.
	rise, _ := r.Add(R.Mul(pt(c.Cos.Abs()))).Div(sin)
	c.Low, c.High = c.Foot[2].Sub(rise), c.Foot[2].Add(rise)
	c.Reach, _ = R.Add(r.Mul(pt(c.Cos.Abs()))).Div(sin)
	return c, true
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
// point a bore removes is within its radius of the piece of its axis within
// Reach of Foot, so the two are apart where those two pieces are farther apart
// than the radii together. Disjoint height slabs prove it at once; otherwise the
// squared distance of the pieces is enclosed over ever smaller boxes of the two
// axis parameters, and a box that cannot be told apart at the last depth leaves
// the answer open.
func Clear(a, b Cut) bool {
	if a.High.Hi < b.Low.Lo || b.High.Hi < a.Low.Lo {
		return true
	}
	need := a.Radius.Add(b.Radius).Sq().Hi
	var apart func(s, t iv, depth int) bool
	apart = func(s, t iv, depth int) bool {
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
			if !apart(half[0], half[1], depth-1) {
				return false
			}
		}
		return true
	}
	return apart(iv{Lo: -a.Reach.Hi, Hi: a.Reach.Hi}, iv{Lo: -b.Reach.Hi, Hi: b.Reach.Hi}, 8)
}
