package spherepipe

import (
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/r3"
)

// CurvePoint is the float midpoint of c's enclosure at the station parameter u: D6.2's base sector plane passes
// through the edge point E(u_k) it gives. ok is false when c has no enclosure there.
func CurvePoint(c Curve, u float64) (r3.Vec, bool) {
	p, ok := c.at(uJet(intervaljet.Point(u)))
	if !ok {
		return r3.Vec{}, false
	}
	v := r3.Vec{X: midpoint(p[0].V), Y: midpoint(p[1].V), Z: midpoint(p[2].V)}
	return v, finiteVec(v)
}

// SideDistance encloses the signed distance n·(c(u) − o) of the curve c from a plane over the station range
// [u0.Lo, u1.Hi], a station cell with its end enclosures: D6.2's margin proof of a window side against a contact
// curve or an edge piece. n need not be a unit vector. The range is split into pieces equal parts, and each part's
// enclosure is the mean-value form about its float midpoint: the value there plus the derivative's enclosure over
// the part times its half-width. ok is false when a part has no enclosure or pieces is below 1.
func SideDistance(c Curve, n, o r3.Vec, u0, u1 intervaljet.Interval, pieces int) (float64, float64, bool) {
	a, b := u0.Lo, u1.Hi
	if pieces < 1 || !u0.FiniteOrdered() || !u1.FiniteOrdered() || !(a < b) {
		return 0, 0, false
	}
	nv, ov := ipt(n), ipt(o)
	dist := func(p intervaljet.JVec) intervaljet.Jet {
		var d intervaljet.Jet
		for i := range 3 {
			d = d.Add(p[i].Sub(jconst(ov[i])).Scale(nv[i]))
		}
		return d
	}
	lo, hi := 0.0, 0.0
	for i := range pieces {
		pa, pb := splitPoint(a, b, i, pieces), splitPoint(a, b, i+1, pieces)
		pm := pa + (pb-pa)/2
		cell, ok1 := c.at(uJet(intervaljet.Interval{Lo: pa, Hi: pb}))
		mid, ok2 := c.at(uJet(intervaljet.Point(pm)))
		if !ok1 || !ok2 {
			return 0, 0, false
		}
		h := halfSpan(pa, pm, pb)
		e := dist(mid).V.Add(dist(cell).A.Mul(intervaljet.Interval{Lo: -h, Hi: h}))
		if !e.FiniteOrdered() {
			return 0, 0, false
		}
		if i == 0 {
			lo, hi = e.Lo, e.Hi
			continue
		}
		lo, hi = min(lo, e.Lo), max(hi, e.Hi)
	}
	return lo, hi, true
}
