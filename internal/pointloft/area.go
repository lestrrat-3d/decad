package pointloft

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
)

type iv = intervaljet.Interval

// coneLift is what the arc bound of wallAreaGap reads of the section plane and the apex.
type coneLift struct {
	// The stored U and V are an exact affine map that need not be a rigid one. It stretches a length of
	// the section by at least shrink and at most stretch, and an area by at most jacobian.
	shrink, stretch, jacobian float64
	// The apex lies at least height from the section plane.
	height float64
}

func newConeLift(plane sectionrecord.PlaneRecord, apex r3.Vec) coneLift {
	var u, v, rise [3]iv
	for k, p := range [3][4]float64{
		{plane.U.X, plane.V.X, apex.X, plane.Origin.X},
		{plane.U.Y, plane.V.Y, apex.Y, plane.Origin.Y},
		{plane.U.Z, plane.V.Z, apex.Z, plane.Origin.Z},
	} {
		u[k], v[k] = intervaljet.Point(p[0]), intervaljet.Point(p[1])
		rise[k] = intervaljet.Point(p[2]).Sub(intervaljet.Point(p[3]))
	}
	one := intervaljet.Point(1)
	uu, vv, uv := intervaljet.Dot3V(u, u).Sub(one), intervaljet.Dot3V(v, v).Sub(one), intervaljet.Dot3V(u, v)
	// The squared stretches are within defect of 1.
	defect := intervaljet.Up(max(math.Abs(uu.Lo), math.Abs(uu.Hi), math.Abs(vv.Lo), math.Abs(vv.Hi)) +
		max(math.Abs(uv.Lo), math.Abs(uv.Hi)))
	lift := coneLift{
		shrink:   intervaljet.Down(math.Sqrt(max(0, intervaljet.Down(1-defect)))),
		stretch:  intervaljet.Up(math.Sqrt(intervaljet.Up(1 + defect))),
		jacobian: proofbound.CrossProductUpper(plane.U, plane.V),
	}
	normal := intervaljet.Cross3V(u, v)
	dot := intervaljet.Dot3V(rise, normal)
	length, ok := intervaljet.Dot3V(normal, normal).Sqrt()
	if ok && length.Hi > 0 {
		lift.height = max(0, intervaljet.Down(max(dot.Lo, -dot.Hi)/length.Hi))
	}
	return lift
}

// wallAreaGap bounds how far the area of the held triangle (apex, a, b) is from the area of the true
// wall: the cone from the apex over one piece of seg, of length at most arc, whose every point is within
// sag of the piece's chord. a and b are within endBound of the true ends of that chord.
//
// A straight piece's cone is the chord triangle T, so only the corners' rounding parts the two areas.
//
// A circular piece turns by theta = arc/R. Write its point as c + e, c on the chord and |e| ≤ sag, and
// its unit tangent as t, the chord's direction as w, so |t − w| ≤ theta/2. With L the plane's map and s
// the arc length in the section, the cone is ½∫|F| ds for F = (c − A + L e) × L t = d·n + rest, where
// d = |(c − A) × L w| ≥ height·shrink is the same all along the chord, n is T's unit normal, and
// |rest| ≤ eta = stretch·(reach·theta/2 + stretch·sag). With k = eta/(height·shrink) < 1, F stays
// within asin k of n. ½∫F·n ds is T give or take the circular segment's area S, which for a turn of at
// most half a circle is at most sag·arc before the map. So T − S ≤ cone ≤ (T + S)/sqrt(1 − k²), and
// |cone − T| ≤ (T·k² + S)/sqrt(1 − k²).
//
// Every other piece answers ok false.
func (l coneLift) wallAreaGap(seg sectionrecord.CurveSegment, apex, a, b r3.Vec, endBound, arc, sag float64) (float64, bool) {
	rounding := proofbound.PerturbedTriangleAreaAllow(apex, a, b, endBound)
	radius := 0.0
	switch s := seg.(type) {
	case sectionrecord.LineSeg:
		return rounding, true
	case sectionrecord.CircleSeg:
		radius = s.Radius.Base()
	case sectionrecord.ArcSeg:
		du := intervaljet.Point(s.Start.U).Sub(intervaljet.Point(s.Center.U))
		dv := intervaljet.Point(s.Start.V).Sub(intervaljet.Point(s.Center.V))
		r, ok := du.Sq().Add(dv.Sq()).Sqrt()
		if !ok {
			return 0, false
		}
		radius = r.Lo
	default:
		return 0, false
	}
	if !(radius > 0) || !(l.height > 0) || !(l.shrink > 0) {
		return 0, false
	}
	theta := intervaljet.Up(arc / radius)
	if !(theta <= 3) { // under half a turn
		return 0, false
	}
	reach := proofbound.AbsSumUpper(max(proofbound.DvLenUpper(proofbound.HeldDelta(a, apex)),
		proofbound.DvLenUpper(proofbound.HeldDelta(b, apex))), endBound)
	eta := proofbound.ProductUpper(l.stretch, proofbound.AbsSumUpper(
		proofbound.ProductUpper(reach, 0.5*theta), proofbound.ProductUpper(l.stretch, sag)))
	k := intervaljet.Up(eta / intervaljet.Down(l.height*l.shrink))
	if !(k < 1) {
		return 0, false
	}
	square := proofbound.ProductUpper(k, k)
	q := intervaljet.Down(math.Sqrt(max(0, intervaljet.Down(1-square))))
	if !(q > 0) {
		return 0, false
	}
	chordTriangle := proofbound.PerturbedTriangleAreaUpper(apex, a, b, endBound)
	segment := proofbound.ProductUpper(l.jacobian, proofbound.ProductUpper(sag, arc))
	cone := intervaljet.Up(proofbound.AbsSumUpper(proofbound.ProductUpper(chordTriangle, square), segment) / q)
	return proofbound.AbsSumUpper(rounding, cone), true
}
