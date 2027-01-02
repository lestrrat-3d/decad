package pointquery

import (
	"context"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// This file reads the distance of an outside point off a kept record, without a mesh
// (agent-docs/point-containment-design.md §6.1). Every number is an enclosure in floats that rounds outward.

// nearestReading is a reading that also measures. nearest answers for a point p outside its solid.
type nearestReading interface {
	reading
	nearest(budget *proofbound.WorkBudget, p *queryPoint) (nearestPlace, bool, error)
}

// nearestPlace encloses the least distance from a point to a solid. A point of the solid within spread of at has a
// distance in the same range.
type nearestPlace struct {
	least  intervaljet.Interval
	at     r3.Vec
	spread float64
}

// noPlace is farther than every other one.
func noPlace() nearestPlace {
	return nearestPlace{least: intervaljet.Interval{Lo: math.Inf(1), Hi: math.Inf(1)}}
}

// or is the place nearest to the union of two solids.
func (n nearestPlace) or(other nearestPlace) nearestPlace {
	least := intervaljet.Interval{Lo: min(n.least.Lo, other.least.Lo), Hi: min(n.least.Hi, other.least.Hi)}
	if other.least.Hi < n.least.Hi {
		n = other
	}
	n.least = least
	return n
}

// RecordClosest reads the nearest point of the solid n denotes to p, which LocatePoint's exact route puts outside: off n's
// own record, else off the operands src records for it (§6.2). Straight walls are left to the mesh, which is exact there,
// unless unverified says the mesh cannot answer yet. ok is false for a point this route does not measure.
func RecordClosest(ctx context.Context, p r3.Vec, n *topo.Body, src History, unverified bool) (Closest, bool, error) {
	budget := proofbound.NewWorkBudget(ctx)
	kept, err := keptReading(ctx, budget, n)
	if err != nil {
		return Closest{}, false, err
	}
	var place nearestPlace
	var ok bool
	history := historyWalk{budget: budget, p: pointAt(p), src: src}
	if place, ok, err = history.halfCutNearest(ctx, n, kept); err != nil {
		return Closest{}, false, err
	}
	if r, own := kept.reading.(nearestReading); ok {
		// The operands of half a torus answered.
	} else if own {
		if straightWalls(r) && !unverified {
			return Closest{}, false, nil
		}
		place, ok, err = r.nearest(budget, pointAt(p))
	} else {
		w := historyWalk{budget: budget, p: pointAt(p), src: src}
		place, ok, err = w.nearest(ctx, n)
		if r, displaced := kept.reading.(*displacedReading); displaced && err == nil && !ok {
			place, ok, err = r.nearestCap(budget, w.p)
		}
		if err == nil && !ok {
			place, ok, err = apartChargedNearest(budget, w.p, kept.reading)
		}
	}
	if err != nil || !ok {
		return Closest{}, false, err
	}
	return closestAt(place, p)
}

// RoundedClosest answers a distance query for p, which the record of n leaves open because p lies by a wall that a rim
// blend's rounding moved. That wall lies within the rounding of the part's boundary, which bounds the distance from above
// (agent-docs/point-containment-design.md §10.5). ok is false for every other record and point.
func RoundedClosest(ctx context.Context, p r3.Vec, n *topo.Body) (Closest, bool, error) {
	budget := proofbound.NewWorkBudget(ctx)
	kept, err := keptReading(ctx, budget, n)
	if err != nil {
		return Closest{}, false, err
	}
	r, ok := kept.reading.(*insetReading)
	if !ok {
		return Closest{}, false, nil
	}
	for _, tool := range r.holes {
		blended, ok := asBlended(tool)
		if !ok {
			continue
		}
		wide, ok, err := blended.beside(budget, pointAt(p))
		if err != nil {
			return Closest{}, false, err
		}
		if !ok {
			continue
		}
		distance, ok := RatIntervalMeasurement(new(big.Rat), proofarith.FloatRat(wide))
		return Closest{Point: p, Distance: distance, OffSurface: wide}, ok, nil
	}
	return Closest{}, false, nil
}

// closestAt states place as the reading of the query point p.
func closestAt(place nearestPlace, p r3.Vec) (Closest, bool, error) {
	apart := intervaljet.Point(0)
	for i, x := range vecArray(place.at) {
		apart = apart.Add(intervaljet.Point(x).Sub(intervaljet.Point(vecArray(p)[i])).Sq())
	}
	apart, ok := apart.Sqrt()
	if !ok || !apart.FiniteOrdered() || !place.least.FiniteOrdered() {
		return Closest{}, false, nil
	}
	distance, ok := RatIntervalMeasurement(proofarith.FloatRat(place.least.Lo), proofarith.FloatRat(place.least.Hi))
	return Closest{Point: place.at, Distance: distance, OffSurface: max(place.spread, apart.Sub(place.least).Abs())}, ok, nil
}

// straightWalls reports a prism or a stack without an arc or a circle. Its mesh is exact, so its distance there is too.
func straightWalls(r nearestReading) bool {
	switch r := r.(type) {
	case *prismReading:
		return !r.profile.rings.curved()
	case *roundedLineReading:
		return !r.line.profile.rings.curved()
	case *slabReading:
		return !slices.ContainsFunc(r.regions, func(regions []regionReading) bool {
			return slices.ContainsFunc(regions, func(region regionReading) bool { return region.rings.curved() })
		})
	}
	return false
}

// place carries a reading in the record's own coordinates into the world: the map stretches a length by a factor within
// stretch of 1.
func (m *partMap) place(least intervaljet.Interval, foot [3]intervaljet.Interval) (nearestPlace, bool) {
	least = least.Mul(intervaljet.Point(1).Add(intervaljet.Interval{Lo: -m.stretch, Hi: m.stretch}))
	least.Lo = max(0, least.Lo)
	var at [3]float64
	spread := intervaljet.Point(0)
	for i, row := range m.nearMatrix {
		x := row[0].Mul(foot[0]).Add(row[1].Mul(foot[1])).Add(row[2].Mul(foot[2])).Add(m.nearOffset[i])
		at[i] = x.Lo/2 + x.Hi/2
		spread = spread.Add(x.Sub(intervaljet.Point(at[i])).Sq())
	}
	spread, ok := spread.Sqrt()
	ok = ok && least.FiniteOrdered() && spread.FiniteOrdered()
	return nearestPlace{least: least, at: r3.Vec{X: at[0], Y: at[1], Z: at[2]}, spread: spread.Hi}, ok
}

func (r *prismReading) nearest(budget *proofbound.WorkBudget, p *queryPoint) (nearestPlace, bool, error) {
	square, foot, ok, err := r.profile.nearest(budget, p, &r.into, r.z0, r.z1)
	if err != nil || !ok {
		return nearestPlace{}, false, err
	}
	least, ok := square.Sqrt()
	if !ok {
		return nearestPlace{}, false, nil
	}
	place, ok := r.into.place(least, foot)
	return place, ok, nil
}

// nearest takes the nearest of the slabs' prisms, whose union the stack is. A slab that lies farther up or down than a
// prism read before is not read.
func (r *slabReading) nearest(budget *proofbound.WorkBudget, p *queryPoint) (nearestPlace, bool, error) {
	z := r.into.rounded(p)[2]
	best := intervaljet.Interval{Lo: math.Inf(1), Hi: math.Inf(1)}
	var foot [3]intervaljet.Interval
	for i, regions := range r.regions {
		if err := budget.Step(); err != nil {
			return nearestPlace{}, false, err
		}
		if heightBeyond(z, r.levels[i], r.levels[i+1]).Sq().Lo > best.Hi {
			continue
		}
		for _, region := range regions {
			square, at, ok, err := region.nearest(budget, p, &r.into, r.levels[i], r.levels[i+1])
			if err != nil || !ok {
				return nearestPlace{}, false, err
			}
			if square.Hi < best.Hi {
				foot = at
			}
			best = intervaljet.Interval{Lo: min(best.Lo, square.Lo), Hi: min(best.Hi, square.Hi)}
		}
	}
	least, ok := best.Sqrt()
	if !ok {
		return nearestPlace{}, false, nil
	}
	place, ok := r.into.place(least, foot)
	return place, ok, nil
}

// nearest takes the nearest of the base and the bosses. The holes only take material away, so the base's distance stands
// where its nearest point certainly lies clear of every hole. A point in a hole's mouth has no answer here.
func (r *insetReading) nearest(budget *proofbound.WorkBudget, p *queryPoint) (nearestPlace, bool, error) {
	out := noPlace()
	for _, tool := range r.bosses {
		place, ok, err := nearestOutside(budget, tool, p)
		if err != nil || !ok {
			return nearestPlace{}, false, err
		}
		out = out.or(place)
	}
	base, ok, err := nearestOutside(budget, r.base, p)
	if err != nil || !ok {
		return nearestPlace{}, false, err
	}
	if base.least.Lo > out.least.Hi {
		return out, true, nil
	}
	for _, tool := range r.holes {
		hole, ok, err := nearestOutside(budget, tool, pointAt(base.at))
		if err != nil || !ok || !(hole.least.Lo > base.spread) {
			return nearestPlace{}, false, err
		}
	}
	return out.or(base), true, nil
}

// nearestOutside is r's nearest place for a point that r puts outside. ok is false for any other point.
func nearestOutside(budget *proofbound.WorkBudget, r reading, p *queryPoint) (nearestPlace, bool, error) {
	n, ok := r.(nearestReading)
	if !ok {
		return nearestPlace{}, false, nil
	}
	if at, decided, err := n.locate(budget, p); err != nil || !decided || at != Outside {
		return nearestPlace{}, false, err
	}
	return n.nearest(budget, p)
}

// nearestCap measures a displaced prism from its exact level where the axial
// projection lies inside the denoted section. The section's margin certifies
// membership; only the axial distance enters the measurement. A blended
// section has no answer here and leaves the distance to the mesh.
func (r *displacedReading) nearestCap(budget *proofbound.WorkBudget, p *queryPoint) (nearestPlace, bool, error) {
	if r.blended {
		return nearestPlace{}, false, nil
	}
	local := r.into.exact(p)
	capLevel := r.z0
	if local[2].Cmp(r.z1.z) > 0 {
		capLevel = r.z1
	} else if local[2].Cmp(r.z0.z) >= 0 {
		return nearestPlace{}, false, nil
	}
	q := planePoint{u: local[0], v: local[1]}
	far, err := r.farFrom(budget, q)
	if err != nil || !far {
		return nearestPlace{}, false, err
	}
	class, err := r.rings.locate(budget, q)
	if err != nil || class != regionInside {
		return nearestPlace{}, false, err
	}
	z := nearRat(local[2])
	place, ok := r.into.place(heightBeyond(z, r.z0, r.z1),
		[3]intervaljet.Interval{nearRat(local[0]), nearRat(local[1]), capLevel.near})
	return place, ok, nil
}

// heightBeyond is how far z lies below z0 or above z1, zero between the two.
func heightBeyond(z intervaljet.Interval, z0, z1 level) intervaljet.Interval {
	below, above := z0.near.Sub(z), z.Sub(z1.near)
	return intervaljet.Interval{Lo: max(0, below.Lo, above.Lo), Hi: max(0, below.Hi, above.Hi)}
}

// nearest encloses the squared distance from p to the prism over the region between two levels, in into's coordinates, and
// a point of the prism about that near. It joins the distance in the plane, zero over the region, with the height beyond
// the nearer level.
func (r regionReading) nearest(budget *proofbound.WorkBudget, p *queryPoint, into *partMap, z0, z1 level) (square intervaljet.Interval, foot [3]intervaljet.Interval, ok bool, err error) {
	if !r.ok {
		return square, foot, false, nil
	}
	foot = into.rounded(p)
	z := foot[2]
	foot[2] = intervaljet.Interval{Lo: min(max(z.Lo, z0.near.Lo), z1.near.Lo), Hi: min(max(z.Hi, z0.near.Hi), z1.near.Hi)}
	q := &roundedPoint{u: foot[0], v: foot[1]}
	class, err := r.locate(budget, q)
	if err == nil && q.uncertain {
		local := into.exact(p)
		class, err = r.locate(budget, planePoint{u: local[0], v: local[1]})
	}
	if err != nil || class == regionUndecided {
		return square, foot, false, err
	}
	square = heightBeyond(z, z0, z1).Sq()
	if class == regionOutside {
		flat, at, ok, err := r.rings.nearest(budget, nearPoint{u: foot[0], v: foot[1]})
		if err != nil || !ok {
			return square, foot, false, err
		}
		square, foot[0], foot[1] = square.Add(flat), at.u, at.v
	}
	return square, foot, true, nil
}

// nearest measures in the half plane from the axis through p. The section lies on that side of the axis (readMeridian), so
// no other half plane holds a nearer point.
func (r *revolveReading) nearest(budget *proofbound.WorkBudget, p *queryPoint) (nearestPlace, bool, error) {
	near := r.into.rounded(p)
	root, ok := near[1].Sq().Add(near[2].Sq()).Sqrt()
	length, okLength := nearRat(r.axis.d2).Sqrt()
	if !ok || !okLength {
		return nearestPlace{}, false, nil
	}
	q := nearPoint{
		u: r.anchor.u.Add(near[0].Mul(r.along.u)).Add(root.Mul(r.across.u)),
		v: r.anchor.v.Add(near[0].Mul(r.along.v)).Add(root.Mul(r.across.v)),
	}
	square := intervaljet.Interval{Lo: math.Inf(1), Hi: math.Inf(1)}
	var at nearPoint
	// A charged outline can consist of points alone, which rings has no distance for.
	if len(r.points) == 0 || r.rings.bounded() {
		var ok bool
		var err error
		square, at, ok, err = r.rings.nearest(budget, q)
		if err != nil || !ok {
			return nearestPlace{}, false, err
		}
	}
	for _, point := range r.points {
		if err := budget.Step(); err != nil {
			return nearestPlace{}, false, err
		}
		d := q.toPoint(point)
		if d.square.Hi < square.Hi {
			at = d.at
		}
		square = intervaljet.Interval{Lo: min(square.Lo, d.square.Lo), Hi: min(square.Hi, d.square.Hi)}
	}
	least, ok := square.Sqrt()
	if !ok {
		return nearestPlace{}, false, nil
	}
	a, d := r.anchor, nearPoint{u: nearRat(r.axis.d.u), v: nearRat(r.axis.d.v)}
	ou, ov := at.u.Sub(a.u), at.v.Sub(a.v)
	rho := d.u.Mul(ov).Sub(d.v.Mul(ou))
	foot := [3]intervaljet.Interval{ou.Mul(d.u).Add(ov.Mul(d.v)), rho, intervaljet.Point(0)}
	// Beside the axis every direction is about as near, and p's own is not known well.
	if x, y, known := unitDirection(near[1], near[2], root, rho.Abs()); known {
		foot[1], foot[2] = rho.Mul(x), rho.Mul(y)
	}
	place, ok := r.into.place(least.Mul(length), foot)
	return place, ok, nil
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

// bounded reports whether the outline has a piece that nearest measures.
func (pr profileRing) bounded() bool {
	for _, ring := range append([]loopRing{pr.outer}, pr.holes...) {
		if ring.circle != nil || len(ring.arcs) != 0 || slices.ContainsFunc(ring.edges, func(e ringEdge) bool { return !e.chord }) {
			return true
		}
	}
	return false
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
	// A segment along a coordinate axis needs no cross product: the distance is the other coordinate's difference.
	if along.Lo >= 0 && rest.Lo >= 0 {
		if same(a.v, b.v) {
			return pieceDistance{least: max(0, wv.Sq().Lo), square: wv.Sq(), at: nearPoint{u: q.u, v: a.v}}
		}
		if same(a.u, b.u) {
			return pieceDistance{least: max(0, wu.Sq().Lo), square: wu.Sq(), at: nearPoint{u: a.u, v: q.v}}
		}
	}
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

// same reports two coordinates that are one known float.
func same(a, b intervaljet.Interval) bool { return a.Lo == a.Hi && b.Lo == b.Hi && a.Lo == b.Lo }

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
