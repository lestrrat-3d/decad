package pointquery

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// This file reads the distance of an outside point off a kept record, without a mesh
// (agent-docs/point-containment-design.md §6.1). Every number is an enclosure in floats that rounds outward.

// nearestReading is a reading that also measures. nearest encloses the least distance from p, which lies outside, to the
// solid, in the record's own coordinates, and a point of the solid's boundary about that near.
type nearestReading interface {
	nearest(budget *proofbound.WorkBudget, p r3.Vec) (least intervaljet.Interval, foot [3]intervaljet.Interval, ok bool, err error)
	placement() *partMap
}

// RecordClosest reads the nearest point of the solid n's own record denotes to p, which LocateRecord puts outside. ok is
// false for a record this route does not measure.
func RecordClosest(ctx context.Context, p r3.Vec, n *topo.Body) (Closest, bool, error) {
	budget := proofbound.NewWorkBudget(ctx)
	kept, err := keptReading(ctx, budget, n)
	if err != nil {
		return Closest{}, false, err
	}
	r, ok := (*kept).(nearestReading)
	if !ok {
		return Closest{}, false, nil
	}
	least, foot, ok, err := r.nearest(budget, p)
	if err != nil || !ok {
		return Closest{}, false, err
	}
	c, ok := r.placement().closest(p, least, foot)
	return c, ok, nil
}

// closest places a reading: the map stretches a length by a factor within stretch of 1.
func (m *partMap) closest(p r3.Vec, least intervaljet.Interval, foot [3]intervaljet.Interval) (Closest, bool) {
	least = least.Mul(intervaljet.Point(1).Add(intervaljet.Interval{Lo: -m.stretch, Hi: m.stretch}))
	least.Lo = max(0, least.Lo)
	var at [3]float64
	spread, apart := intervaljet.Point(0), intervaljet.Point(0)
	for i, row := range m.nearMatrix {
		x := row[0].Mul(foot[0]).Add(row[1].Mul(foot[1])).Add(row[2].Mul(foot[2])).Add(m.nearOffset[i])
		at[i] = x.Lo/2 + x.Hi/2
		spread = spread.Add(x.Sub(intervaljet.Point(at[i])).Sq())
		apart = apart.Add(intervaljet.Point(at[i]).Sub(intervaljet.Point(vecArray(p)[i])).Sq())
	}
	spread, okSpread := spread.Sqrt()
	apart, okApart := apart.Sqrt()
	if !okSpread || !okApart || !least.FiniteOrdered() || !spread.FiniteOrdered() || !apart.FiniteOrdered() {
		return Closest{}, false
	}
	distance, ok := RatIntervalMeasurement(proofarith.FloatRat(least.Lo), proofarith.FloatRat(least.Hi))
	off := max(spread.Hi, apart.Sub(least).Abs())
	return Closest{Point: r3.Vec{X: at[0], Y: at[1], Z: at[2]}, Distance: distance, OffSurface: off}, ok
}

func (r *prismReading) placement() *partMap   { return &r.into }
func (r *revolveReading) placement() *partMap { return &r.into }

// nearest joins the distance in the plane, zero over the section, with the height beyond the nearer level. A prism with
// straight walls alone has an exact mesh, whose distance is exact too, and has no answer here.
func (r *prismReading) nearest(budget *proofbound.WorkBudget, p r3.Vec) (least intervaljet.Interval, foot [3]intervaljet.Interval, ok bool, err error) {
	if !r.profile.ok || !r.profile.rings.curved() {
		return least, foot, false, nil
	}
	foot = r.into.rounded(p)
	z, z0, z1 := foot[2], r.z0.near, r.z1.near
	foot[2] = intervaljet.Interval{Lo: min(max(z.Lo, z0.Lo), z1.Lo), Hi: min(max(z.Hi, z0.Hi), z1.Hi)}
	below, above := z0.Sub(z), z.Sub(z1)
	height := intervaljet.Interval{Lo: max(0, below.Lo, above.Lo), Hi: max(0, below.Hi, above.Hi)}
	q := &roundedPoint{u: foot[0], v: foot[1]}
	class, err := r.profile.locate(budget, q)
	if err == nil && q.uncertain {
		local := r.into.exact(p)
		class, err = r.profile.locate(budget, planePoint{u: local[0], v: local[1]})
	}
	if err != nil || class == regionUndecided {
		return least, foot, false, err
	}
	square := height.Sq()
	if class == regionOutside {
		flat, at, ok, err := r.profile.rings.nearest(budget, nearPoint{u: foot[0], v: foot[1]})
		if err != nil || !ok {
			return least, foot, false, err
		}
		square, foot[0], foot[1] = square.Add(flat), at.u, at.v
	}
	least, ok = square.Sqrt()
	return least, foot, ok, nil
}

// nearest measures in the half plane through p. The solid's points in any other direction from the axis lie no nearer than
// those of its two meridians in p's own plane, so the lesser of the two distances is the answer.
func (r *revolveReading) nearest(budget *proofbound.WorkBudget, p r3.Vec) (least intervaljet.Interval, foot [3]intervaljet.Interval, ok bool, err error) {
	near := r.into.rounded(p)
	root, ok := near[1].Sq().Add(near[2].Sq()).Sqrt()
	length, okLength := nearRat(r.axis.d2).Sqrt()
	if !ok || !okLength {
		return least, foot, false, nil
	}
	u, v := r.anchor.u.Add(near[0].Mul(r.along.u)), r.anchor.v.Add(near[0].Mul(r.along.v))
	du, dv := root.Mul(r.across.u), root.Mul(r.across.v)
	best := intervaljet.Interval{Lo: math.Inf(1), Hi: math.Inf(1)}
	var at nearPoint
	sign := intervaljet.Point(1)
	for i, q := range [2]nearPoint{{u: u.Add(du), v: v.Add(dv)}, {u: u.Sub(du), v: v.Sub(dv)}} {
		square, f, ok, err := r.rings.nearest(budget, q)
		if err != nil || !ok {
			return least, foot, false, err
		}
		if square.Hi < best.Hi {
			at, sign = f, intervaljet.Point(float64(1-2*i))
		}
		best = intervaljet.Interval{Lo: min(best.Lo, square.Lo), Hi: min(best.Hi, square.Hi)}
	}
	least, ok = best.Sqrt()
	a, d := r.anchor, nearPoint{u: nearRat(r.axis.d.u), v: nearRat(r.axis.d.v)}
	ou, ov := at.u.Sub(a.u), at.v.Sub(a.v)
	rho := d.u.Mul(ov).Sub(d.v.Mul(ou)).Mul(sign)
	foot = [3]intervaljet.Interval{ou.Mul(d.u).Add(ov.Mul(d.v)), rho, intervaljet.Point(0)}
	// Beside the axis every direction is about as near, and p's own is not known well.
	if x, y, known := unitDirection(near[1], near[2], root, rho.Abs()); known {
		foot[1], foot[2] = rho.Mul(x), rho.Mul(y)
	}
	return least.Mul(length), foot, ok, nil
}

// unitDirection encloses (x, y)/size. known is false where size is so small beside radius that the direction would place a
// point at radius worse than any fixed direction does.
func unitDirection(x, y, size intervaljet.Interval, radius float64) (u, v intervaljet.Interval, known bool) {
	if !(size.Lo > radius*0x1p-26) {
		return u, v, false
	}
	u, ok := x.Div(size)
	v, okV := y.Div(size)
	return u, v, ok && okV
}

// curved reports whether the outline has an arc or a circle.
func (pr profileRing) curved() bool {
	for _, ring := range append([]loopRing{pr.outer}, pr.holes...) {
		if ring.circle != nil || len(ring.arcs) != 0 {
			return true
		}
	}
	return false
}

// pieceDistance is what one piece of an outline says of its squared distance from a point: no point of the piece has less
// than least, and at encloses a point of the piece that has square.
type pieceDistance struct {
	least  float64
	square intervaljet.Interval
	at     nearPoint
}

// nearest encloses the squared distance from q to the outline, and a point of the outline about that near. ok is false for
// a piece without an enclosure.
func (pr profileRing) nearest(budget *proofbound.WorkBudget, q nearPoint) (intervaljet.Interval, nearPoint, bool, error) {
	out := intervaljet.Interval{Lo: math.Inf(1), Hi: math.Inf(1)}
	var at nearPoint
	take := func(d pieceDistance) {
		if d.square.Hi < out.Hi {
			at = d.at
		}
		out = intervaljet.Interval{Lo: min(out.Lo, d.least), Hi: min(out.Hi, d.square.Hi)}
	}
	for _, ring := range append([]loopRing{pr.outer}, pr.holes...) {
		if err := budget.Step(); err != nil {
			return out, at, false, err
		}
		if c := ring.circle; c != nil {
			if c.radiusSquared == nil {
				return out, at, false, nil
			}
			take(q.toCircle(*c))
		}
		for _, arc := range ring.arcs {
			if err := budget.Step(); err != nil {
				return out, at, false, err
			}
			take(q.toArc(arc))
		}
		for _, edge := range ring.edges {
			if err := budget.Step(); err != nil {
				return out, at, false, err
			}
			if !edge.chord {
				take(q.toSegment(*edge.from.near, *edge.to.near))
			}
		}
	}
	return out, at, out.FiniteOrdered(), nil
}

func (q nearPoint) toPoint(a nearPoint) pieceDistance {
	square := q.u.Sub(a.u).Sq().Add(q.v.Sub(a.v).Sq())
	return pieceDistance{least: square.Lo, square: square, at: a}
}

// nearer is the end of a piece about nearest q. Its least value covers both ends.
func (q nearPoint) nearer(a, b nearPoint) pieceDistance {
	x, y := q.toPoint(a), q.toPoint(b)
	if y.square.Hi < x.square.Hi {
		x, y = y, x
	}
	x.least = min(x.least, y.least)
	return x
}

// toSegment takes the foot of the perpendicular where that certainly lies between a and b, and an end where it certainly
// does not. Otherwise an end is a point of the segment, and the line holds the segment, so its distance is no more.
func (q nearPoint) toSegment(a, b nearPoint) pieceDistance {
	du, dv, wu, wv := b.u.Sub(a.u), b.v.Sub(a.v), q.u.Sub(a.u), q.v.Sub(a.v)
	along, length := wu.Mul(du).Add(wv.Mul(dv)), du.Sq().Add(dv.Sq())
	rest := length.Sub(along)
	switch {
	case along.Hi <= 0:
		return q.toPoint(a)
	case rest.Hi <= 0:
		return q.toPoint(b)
	}
	out := q.nearer(a, b)
	t, ok := along.Div(length)
	square, okSquare := du.Mul(wv).Sub(dv.Mul(wu)).Sq().Div(length)
	if !ok || !okSquare {
		out.least = 0
		return out
	}
	out.least = max(0, square.Lo)
	if along.Lo >= 0 && rest.Lo >= 0 {
		out.square, out.at = square, nearPoint{u: a.u.Add(du.Mul(t)), v: a.v.Add(dv.Mul(t))}
	}
	return out
}

// toCircle measures along the ray from the center. About the center itself any point of the circle is as near as another.
func (q nearPoint) toCircle(d disk) pieceDistance {
	out, known := q.onRay(d)
	if known {
		return out
	}
	radius, _ := d.near.Sqrt()
	side := q.toPoint(nearPoint{u: d.center.near.u.Add(radius), v: d.center.near.v})
	side.least = out.least
	return side
}

// onRay is the point of d's circle on the ray from the center through q. least holds for the whole circle, also where
// known is false.
func (q nearPoint) onRay(d disk) (out pieceDistance, known bool) {
	c := *d.center.near
	wu, wv := q.u.Sub(c.u), q.v.Sub(c.v)
	size, ok := wu.Sq().Add(wv.Sq()).Sqrt()
	radius, okRadius := d.near.Sqrt()
	if !ok || !okRadius {
		return pieceDistance{square: intervaljet.Interval{Lo: math.Inf(1), Hi: math.Inf(1)}}, false
	}
	square := size.Sub(radius).Sq()
	out = pieceDistance{least: max(0, square.Lo), square: square}
	u, v, known := unitDirection(wu, wv, size, radius.Hi)
	out.at = nearPoint{u: c.u.Add(u.Mul(radius)), v: c.v.Add(v.Mul(radius))}
	return out, known
}

// toArc is toCircle where the point on the ray certainly lies on the arc, and an end where it certainly does not.
// Otherwise an end is a point of the arc, and the circle holds the arc.
func (q nearPoint) toArc(arc ringArc) pieceDistance {
	out, known := q.onRay(arc.disk)
	ends := q.nearer(*arc.start.near, *arc.end.near)
	if known {
		at := &roundedPoint{u: out.at.u, v: out.at.v}
		switch side := at.sideOf(arc.start, arc.end); {
		case at.uncertain:
		case side < 0:
			return out
		default:
			return ends
		}
	}
	ends.least = out.least
	return ends
}
