package pointquery

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// clippedTurnReading is the turn of an axial clip (agent-docs/coplanar-contact-design.md §29.10), which also measures
// its distance.
type clippedTurnReading struct{ *turnReading }

// turnFoot is one reading of the distance to a turn: the squared distance from the point, and the point of the solid
// that has it, in the section's coordinates.
type turnFoot struct {
	square intervaljet.Interval
	at     [3]intervaljet.Interval
}

// nearest encloses the distance from p to the turn. A meridian point lies no nearer to p at one angle than at another
// that is closer to p's own, since its distance from the axis is positive. So p measures in its own half plane where
// that lies within the turn, and otherwise against the nearer of the two end sections.
func (r *clippedTurnReading) nearest(budget *proofbound.WorkBudget, p *queryPoint) (nearestPlace, bool, error) {
	near := r.section.rounded(p)
	x, y := r.offset(near), near[2]
	s := r.along.u.Mul(near[0].Sub(r.anchor.u)).Add(r.along.v.Mul(near[1].Sub(r.anchor.v)))
	rho, ok := x.Sq().Add(y.Sq()).Sqrt()
	if !ok {
		return nearestPlace{}, false, nil
	}
	q := &roundedPoint{}
	past, before := q.sign(r.from.u.Mul(y).Sub(r.from.v.Mul(x))), q.sign(r.to.v.Mul(x).Sub(r.to.u.Mul(y)))
	if r.within(past > 0, before > 0) {
		// The half plane through p, or the start where p is too near the axis to have one.
		c, sn, known := unitDirection(x, y, rho, rho.Abs())
		if !known {
			c, sn = r.from.u, r.from.v
		}
		own, ok, err := r.measure(budget, s, rho, intervaljet.Point(0), c, sn)
		if err != nil || !ok {
			return nearestPlace{}, false, err
		}
		return r.placed(own)
	}
	var out turnFoot
	for i, end := range [2]nearPoint{r.from, r.to} {
		along := x.Mul(end.u).Add(y.Mul(end.v))
		beside := y.Mul(end.u).Sub(x.Mul(end.v))
		foot, ok, err := r.measure(budget, s, along, beside.Sq(), end.u, end.v)
		if err != nil || !ok {
			return nearestPlace{}, false, err
		}
		lo := foot.square.Lo
		if i > 0 {
			lo = min(lo, out.square.Lo)
		}
		if i == 0 || foot.square.Hi < out.square.Hi {
			out = foot
		}
		out.square.Lo = lo
	}
	if r.within(past >= 0, before >= 0) { // p may lie within the turn: no point is nearer than in its own half plane
		own, ok, err := r.measure(budget, s, rho, intervaljet.Point(0), r.from.u, r.from.v)
		if err != nil || !ok {
			return nearestPlace{}, false, err
		}
		out.square.Lo = min(out.square.Lo, own.square.Lo)
	}
	return r.placed(out)
}

// measure reads the point (s, across) of the meridian plane against the section, adds off, the squared distance from the
// point to that plane, and turns the section point it finds to the angle of cosine c and sine sn.
func (r *clippedTurnReading) measure(budget *proofbound.WorkBudget, s, across, off, c, sn intervaljet.Interval) (turnFoot, bool, error) {
	u := r.anchor.u.Add(s.Mul(r.along.u)).Sub(across.Mul(r.along.v))
	v := r.anchor.v.Add(s.Mul(r.along.v)).Add(across.Mul(r.along.u))
	q := &roundedPoint{u: u, v: v}
	class, err := r.profile.locateRounded(budget, q)
	if err != nil {
		return turnFoot{}, false, err
	}
	flat, at := intervaljet.Point(0), nearPoint{u: u, v: v}
	if q.uncertain || class != regionInside {
		square, foot, ok, err := r.profile.nearest(budget, at)
		if err != nil || !ok {
			return turnFoot{}, false, err
		}
		// An enclosure clear of the outline lies on one side of it, so its middle says which.
		if q.uncertain && square.Lo > 0 {
			class, err = r.profile.locate(budget, planePoint{u: middle(u), v: middle(v)})
			if err != nil {
				return turnFoot{}, false, err
			}
			q.uncertain = class == regionUndecided
		}
		switch {
		case !q.uncertain && class == regionInside:
		case !q.uncertain && class == regionOutside:
			flat, at = square, foot
		default: // the point may lie in the section
			flat, at = intervaljet.Interval{Hi: square.Hi}, foot
		}
	}
	du, dv := at.u.Sub(r.anchor.u), at.v.Sub(r.anchor.v)
	height := du.Mul(r.along.u).Add(dv.Mul(r.along.v))
	radius := dv.Mul(r.along.u).Sub(du.Mul(r.along.v))
	turned := radius.Mul(c)
	return turnFoot{square: flat.Add(off), at: [3]intervaljet.Interval{
		r.anchor.u.Add(height.Mul(r.along.u)).Sub(turned.Mul(r.along.v)),
		r.anchor.v.Add(height.Mul(r.along.v)).Add(turned.Mul(r.along.u)),
		radius.Mul(sn),
	}}, true, nil
}

// middle is a rational in x.
func middle(x intervaljet.Interval) *big.Rat {
	return proofarith.FloatRat(x.Lo/2 + x.Hi/2)
}

func (r *clippedTurnReading) placed(foot turnFoot) (nearestPlace, bool, error) {
	least, ok := foot.square.Sqrt()
	if !ok {
		return nearestPlace{}, false, nil
	}
	place, ok := r.section.place(least, foot.at)
	return place, ok, nil
}
