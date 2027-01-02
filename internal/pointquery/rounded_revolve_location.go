package pointquery

import (
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/units"
)

// This file reads a Revolve whose junction blend rounded its meridian (revolveplan.Payload.BlendDelta,
// agent-docs/point-containment-design.md §10.5). The denoted outline lies within that distance of the recorded one,
// and differs from it only beside the pieces the blend moved, so a point farther than that from those has the
// recorded answer. A nearer one is undecided.

// meridianReading is a Revolve's record reading that also states where a point falls in the meridian's plane.
type meridianReading interface {
	reading
	// meridian encloses every point of the meridian plane that p is turned from. ok is false where it cannot.
	meridian(p *queryPoint) ([]nearPoint, bool)
}

// blendedReading leaves open every point within the blend's rounding of a piece of the outline that the blend moved.
type blendedReading struct {
	inner meridianReading
	// outline is the recorded meridian without the pieces on the axis, which bound nothing, and the unmoved ones.
	outline profileRing
	delta   float64
	// ends holds one end of each recorded piece that outline leaves out as too short to measure. A point farther than
	// delta from every end is kept clear of it too, by the piece's length less.
	ends []nearPoint
}

// blendedMeasured is a blendedReading whose inner reading also measures.
type blendedMeasured struct {
	blendedReading
	measure nearestReading
}

// blendRounded wraps r, which reads the recorded meridian outline, for a meridian delta from the denoted one.
func blendRounded(r meridianReading, outline profileRing, delta float64) reading {
	out := blendedReading{inner: r, outline: outline, delta: delta}
	if measure, ok := r.(nearestReading); ok {
		return &blendedMeasured{blendedReading: out, measure: measure}
	}
	return &out
}

// movedPieces is rings without the pieces that read a segment of held (revolveplan.Payload.BlendHeld). A junction's
// closing chord reads no segment and stays.
func movedPieces(rings profileRing, held []sectionrecord.CurveSegment) profileRing {
	is := func(p planePoint, q sectionrecord.Point2) bool {
		at, ok := recordPoint(q)
		return ok && p.equal(at)
	}
	between := func(from, to planePoint, a, b sectionrecord.Point2) bool {
		return is(from, a) && is(to, b) || is(from, b) && is(to, a)
	}
	drop := func(ring loopRing) loopRing {
		var edges []ringEdge
		var arcs []ringArc
		for _, edge := range ring.edges {
			if !slices.ContainsFunc(held, func(s sectionrecord.CurveSegment) bool {
				line, ok := s.(sectionrecord.LineSeg)
				return ok && between(edge.from, edge.to, line.Start, line.End)
			}) {
				edges = append(edges, edge)
			}
		}
		for _, arc := range ring.arcs {
			if !slices.ContainsFunc(held, func(s sectionrecord.CurveSegment) bool {
				a, ok := s.(sectionrecord.ArcSeg)
				return ok && is(arc.center, a.Center) && between(arc.start, arc.end, a.Start, a.End)
			}) {
				arcs = append(arcs, arc)
			}
		}
		if c := ring.circle; c != nil && slices.ContainsFunc(held, func(s sectionrecord.CurveSegment) bool {
			circle, ok := s.(sectionrecord.CircleSeg)
			if !ok || !is(c.center, circle.Center) || c.radiusSquared == nil {
				return false
			}
			r := proof.FloatRat(circle.Radius.Mag())
			return r != nil && circle.Radius.Unit() == units.Millimeter && r.Mul(r, r).Cmp(c.radiusSquared) == 0
		}) {
			ring.circle = nil
		}
		ring.edges, ring.arcs = edges, arcs
		return ring
	}
	out := profileRing{outer: drop(rings.outer)}
	for _, hole := range rings.holes {
		out.holes = append(out.holes, drop(hole))
	}
	return out
}

// offAxis is rings without the edges that lie on the axis.
func offAxis(rings profileRing, axis revolveAxis) profileRing {
	drop := func(ring loopRing) loopRing {
		var edges []ringEdge
		for _, edge := range ring.edges {
			if axis.rho(edge.from).Sign() != 0 || axis.rho(edge.to).Sign() != 0 {
				edges = append(edges, edge)
			}
		}
		ring.edges = edges
		return ring
	}
	out := profileRing{outer: drop(rings.outer)}
	for _, hole := range rings.holes {
		out.holes = append(out.holes, drop(hole))
	}
	return out
}

func (r *blendedReading) locate(budget *proofbound.WorkBudget, p *queryPoint) (Location, bool, error) {
	at, decided, err := r.inner.locate(budget, p)
	if err != nil || !decided {
		return at, decided, err
	}
	points, ok := r.inner.meridian(p)
	if !ok {
		return Undecided, false, nil
	}
	need := nearRat(new(big.Rat).SetFloat64(r.delta)).Sq().Hi
	for _, q := range points {
		square, _, ok, err := r.outline.nearest(budget, q)
		if err != nil || !ok || !(square.Lo > need) {
			return Undecided, false, err
		}
		for _, end := range r.ends {
			if err := budget.Step(); err != nil {
				return Undecided, false, err
			}
			if !(q.toPoint(end).square.Lo > need) {
				return Undecided, false, nil
			}
		}
	}
	return at, true, nil
}

// asBlended is the blendedReading that r is or holds.
func asBlended(r reading) (*blendedReading, bool) {
	switch r := r.(type) {
	case *blendedReading:
		return r, true
	case *blendedMeasured:
		return &r.blendedReading, true
	}
	return nil, false
}

// beside reports that p lies within the rounding of a piece that the blend moved, and how far from the denoted outline
// it can lie then: its distance to the recorded piece and the rounding, doubled to cover the record's own map.
func (r *blendedReading) beside(budget *proofbound.WorkBudget, p *queryPoint) (float64, bool, error) {
	points, ok := r.inner.meridian(p)
	if !ok {
		return 0, false, nil
	}
	need := nearRat(new(big.Rat).SetFloat64(r.delta)).Sq().Hi
	for _, q := range points {
		square, _, ok, err := r.outline.nearest(budget, q)
		if err != nil {
			return 0, false, err
		}
		if !ok || square.Lo > need {
			continue
		}
		far, ok := square.Sqrt()
		if !ok || !far.FiniteOrdered() {
			continue
		}
		wide := intervaljet.Up(far.Hi + r.delta)
		return intervaljet.Up(wide + wide), true, nil
	}
	return 0, false, nil
}

// nearest widens the recorded distance by the rounding. The record's own map stretches a length by far less than
// twice, which the doubled rounding covers.
func (r *blendedMeasured) nearest(budget *proofbound.WorkBudget, p *queryPoint) (nearestPlace, bool, error) {
	place, ok, err := r.measure.nearest(budget, p)
	if err != nil || !ok {
		return nearestPlace{}, false, err
	}
	wide := intervaljet.Up(r.delta + r.delta)
	place.least = intervaljet.Interval{
		Lo: math.Max(0, intervaljet.Down(place.least.Lo-wide)),
		Hi: intervaljet.Up(place.least.Hi + wide),
	}
	place.spread = intervaljet.Up(place.spread + wide)
	return place, true, nil
}

// meridian is the two points of the meridian plane at p's axial coordinate, one on each side of the axis.
func (r *revolveReading) meridian(p *queryPoint) ([]nearPoint, bool) {
	near := r.into.rounded(p)
	z := near[0]
	root, ok := near[1].Sq().Add(near[2].Sq()).Sqrt()
	if !ok {
		return nil, false
	}
	u, v := r.anchor.u.Add(z.Mul(r.along.u)), r.anchor.v.Add(z.Mul(r.along.v))
	du, dv := root.Mul(r.across.u), root.Mul(r.across.v)
	return []nearPoint{{u: u.Add(du), v: v.Add(dv)}, {u: u.Sub(du), v: v.Sub(dv)}}, true
}

// meridian is the section point the turn carries through p.
func (r *turnReading) meridian(p *queryPoint) ([]nearPoint, bool) {
	q, ok := r.unturned(r.section.rounded(p))
	if !ok {
		return nil, false
	}
	return []nearPoint{{u: q.u, v: q.v}}, true
}
