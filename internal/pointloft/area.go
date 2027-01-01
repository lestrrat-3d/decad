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
	// The apex lies at least height and at most heightUpper from the section plane.
	height, heightUpper float64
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
	lift.heightUpper = math.Inf(1)
	normal := intervaljet.Cross3V(u, v)
	dot := intervaljet.Dot3V(rise, normal)
	length, ok := intervaljet.Dot3V(normal, normal).Sqrt()
	if ok && length.Hi > 0 {
		lift.height = max(0, intervaljet.Down(max(dot.Lo, -dot.Hi)/length.Hi))
	}
	if ok && length.Lo > 0 {
		lift.heightUpper = intervaljet.Up(max(math.Abs(dot.Lo), math.Abs(dot.Hi)) / length.Lo)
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
// A spline piece states sag at equal parameters: with c(t) the chord's point, e = curve − c and Δ the chord,
// |e| ≤ sag and |e'| ≤ 2·sag (freeform.SpanMatchedDeltaUpper). F = (c + L e − A) × L(Δ + e') is N = (c − A) × LΔ, the
// same all along the chord, plus (c + L e − A) × L e' + L e × LΔ. Divided by |N| ≥ height·shrink·|Δ| that rest is at
// most the k above with 2·sag/|Δ| in place of theta/2, and reach longer by stretch·sag. chord is a lower bound on |Δ|.
// ½∫(F − N) dt is ½∫L e × L(Δ + (Δ + e')) dt, at most the map's jacobian times sag·arc, so S stands.
//
// The second result bounds ½∫|F − H| dt for H = (h − A) × (b − a) over the held chord h, at equal parameters; an arc
// is walked at one speed. |e'| is at most turn, 2·sag for a spline and arc·theta for an arc: its velocity leaves the
// chord's direction by at most arc·theta/2, and arc − |Δ| ≤ arc·theta²/24 adds less than as much again. The held ends
// add at most reach·endBound for the chord and arc·endBound/2 for its place.
//
// Every other piece answers ok false.
func (l coneLift) wallAreaGap(seg sectionrecord.CurveSegment, apex, a, b r3.Vec, endBound, chord, arc, sag float64, spline bool) (float64, float64, bool) {
	rounding := proofbound.PerturbedTriangleAreaAllow(apex, a, b, endBound)
	reach := proofbound.AbsSumUpper(max(proofbound.DvLenUpper(proofbound.HeldDelta(a, apex)),
		proofbound.DvLenUpper(proofbound.HeldDelta(b, apex))), endBound)
	ends := proofbound.ProductUpper(endBound, proofbound.AbsSumUpper(reach, proofbound.ProductUpper(l.stretch, arc)))
	if _, line := seg.(sectionrecord.LineSeg); line {
		return rounding, ends, true
	}
	if !(l.height > 0) || !(l.shrink > 0) {
		return 0, 0, false
	}
	theta, turn, ok := 0.0, 0.0, false
	if spline {
		// eta halves theta, and a spline's tangent may differ from its chord by 2·sag.
		theta, turn, ok = intervaljet.Up(4*sag/chord), 2*sag, chord > 0
	} else if radius, circular := circularRadius(seg); circular {
		theta = intervaljet.Up(arc / radius)
		turn = proofbound.ProductUpper(arc, theta)
		ok = theta <= 3 // under half a turn
	}
	if !ok {
		return 0, 0, false
	}
	if spline {
		reach = proofbound.AbsSumUpper(reach, proofbound.ProductUpper(l.stretch, sag))
	}
	eta := proofbound.ProductUpper(l.stretch, proofbound.AbsSumUpper(
		proofbound.ProductUpper(reach, 0.5*theta), proofbound.ProductUpper(l.stretch, sag)))
	k := intervaljet.Up(eta / intervaljet.Down(l.height*l.shrink))
	if !(k < 1) {
		return 0, 0, false
	}
	square := proofbound.ProductUpper(k, k)
	q := intervaljet.Down(math.Sqrt(max(0, intervaljet.Down(1-square))))
	if !(q > 0) {
		return 0, 0, false
	}
	chordTriangle := proofbound.PerturbedTriangleAreaUpper(apex, a, b, endBound)
	segment := proofbound.ProductUpper(l.jacobian, proofbound.ProductUpper(sag, arc))
	cone := intervaljet.Up(proofbound.AbsSumUpper(proofbound.ProductUpper(chordTriangle, square), segment) / q)
	lean := proofbound.ProductUpper(proofbound.ProductUpper(0.5, l.stretch), proofbound.AbsSumUpper(
		proofbound.ProductUpper(proofbound.AbsSumUpper(reach, proofbound.ProductUpper(l.stretch, sag)), turn),
		proofbound.ProductUpper(l.stretch, proofbound.ProductUpper(sag, arc))))
	return proofbound.AbsSumUpper(rounding, cone), proofbound.AbsSumUpper(ends, lean), true
}

// circularRadius is a positive lower bound on the radius of a circle or arc
// segment. Every other segment answers false.
func circularRadius(seg sectionrecord.CurveSegment) (float64, bool) {
	radius := 0.0
	switch s := seg.(type) {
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
	}
	return radius, radius > 0
}

// chordRegion is what chordRegionArea reads: the whole area, its part between
// curve and chord by cell, and its part between the two polygons.
type chordRegion struct {
	area, tube float64
	sliver     []float64
}

// chordRegionArea bounds, in section units, the area between the true section
// and the polygon through the held stations, or answers false for a section
// with a segment it cannot cover.
//
// The region the two disagree on splits in two. First, what lies between the
// boundary and the chords over its own exact stations. A line has nothing
// there. A circular piece that turns by at most half a circle (sag ≤ radius)
// lies on one side of its chord and within sag of it, so that region sits in a
// rectangle of the chord's length by sag; the chord is no longer than arc.
// A spline cell lies in what the segments from chord to curve at equal parameters
// sweep. Such a segment is at most min(t, 1−t)·2·sag long and its points move no
// faster than arc, so the sweep covers at most half of sag·arc.
// Second, what lies between those chords and the chords through the held
// stations. Each held station is within round of its exact one, and of both
// ends of a connector where two segments meet, so it is inside the tube
// SectionDisplacementArea(round, ...) covers. The sagitta is charged once: the
// wall and the far cap are over one section.
//
// The point loft is the cone over this section from the apex, so the volume the
// two solids disagree on is at most this area, mapped to the plane, times a
// third of the apex's distance from it.
func chordRegionArea(segments []sectionrecord.CurveSegment, spline []bool, cellSegment []int, arc, sag []float64,
	round, perimeter float64) (chordRegion, bool) {
	tube := proofbound.SectionDisplacementArea(round, len(cellSegment), perimeter)
	out := chordRegion{area: tube, sliver: make([]float64, len(cellSegment)), tube: tube}
	for j, i := range cellSegment {
		if _, line := segments[i].(sectionrecord.LineSeg); line {
			continue
		}
		if spline[i] {
			out.sliver[j] = proofbound.ProductUpper(proofbound.ProductUpper(0.5, sag[j]), arc[j])
			out.area = proofbound.AbsSumUpper(out.area, out.sliver[j])
			continue
		}
		radius, ok := circularRadius(segments[i])
		if !ok || !(sag[j] <= radius) {
			return chordRegion{}, false
		}
		out.sliver[j] = proofbound.ProductUpper(sag[j], arc[j])
		out.area = proofbound.AbsSumUpper(out.area, out.sliver[j])
	}
	return out, true
}
