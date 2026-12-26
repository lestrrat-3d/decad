package pointquery

import (
	"math"
	"math/big"
	"sync"

	"github.com/lestrrat-3d/decad/internal/coilshell"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// coilReading is a coil read as its section, screwed about an axis in its plane
// (agent-docs/point-containment-design.md §12).
type coilReading struct {
	bend
	up           nearPoint // the axis direction the screw climbs along
	section      partMap
	profile      profileRing
	radial, rise intervaljet.Interval // the section's reach away from the axis and along up
	back         bool                 // the screw leaves the section's plane against its normal
	pitch, turns float64
}

// readCoil reads cp, or returns unread for a record the route does not read.
func readCoil(budget *proofbound.WorkBudget, cp coilshell.Payload) (reading, error) {
	profile, ok, err := readClosedRings(budget, cp.Profile)
	if err != nil || !ok {
		return leave(err)
	}
	line := cp.Line
	out := &coilReading{
		up:      nearPoint{u: around(line.DU, line.DUBound), v: around(line.DV, line.DVBound)},
		profile: profile, back: cp.LeftHand != (cp.Side < 0), pitch: cp.Pitch, turns: cp.Turns,
	}
	out.bend = bend{anchor: nearPoint{u: around(line.AU, line.AUBound), v: around(line.AV, line.AVBound)}, along: out.up}
	if cp.Side < 0 {
		out.along = nearPoint{u: out.up.u.Neg(), v: out.up.v.Neg()}
	}
	if !unitLength(out.up) || cp.Side == 0 || !(cp.Pitch > 0) || !(cp.Turns > 0) ||
		proof.FloatRat(cp.Pitch) == nil || proof.FloatRat(cp.Turns) == nil {
		return unread{}, nil
	}
	if out.section, ok = prismMap(cp.Frame, cp.Xform); !ok {
		return unread{}, nil
	}
	return out, out.reach(budget)
}

// reach sets the ranges of the outer loop about the axis. A line reaches no farther than its ends, an arc no farther than
// its circle.
func (r *coilReading) reach(budget *proofbound.WorkBudget) error {
	none := intervaljet.Interval{Lo: math.Inf(1), Hi: math.Inf(-1)}
	r.radial, r.rise = none, none
	hold := func(p planePoint, by intervaljet.Interval) error {
		at := [3]intervaljet.Interval{nearRat(p.u), nearRat(p.v)}
		r.radial = r.radial.Hull(r.offset(at).Add(by))
		r.rise = r.rise.Hull(r.height(at).Add(by))
		return budget.Step()
	}
	disks := make([]disk, 0, len(r.profile.outer.arcs)+1)
	if c := r.profile.outer.circle; c != nil {
		disks = append(disks, *c)
	}
	for _, arc := range r.profile.outer.arcs {
		disks = append(disks, arc.disk)
	}
	for _, d := range disks {
		radius := math.Inf(1)
		if d.radiusSquared != nil {
			if root, ok := d.near.Sqrt(); ok {
				radius = root.Hi
			}
		}
		if err := hold(d.center, intervaljet.Interval{Lo: -radius, Hi: radius}); err != nil {
			return err
		}
	}
	for _, edge := range r.profile.outer.edges {
		if err := hold(edge.from, intervaljet.Point(0)); err != nil {
			return err
		}
	}
	return nil
}

// height is the distance of a point along the axis from the anchor.
func (r *coilReading) height(near [3]intervaljet.Interval) intervaljet.Interval {
	return r.up.u.Mul(near[0].Sub(r.anchor.u)).Add(r.up.v.Mul(near[1].Sub(r.anchor.v)))
}

// locate screws the point back into the section's plane, once for each whole turn that can bring it to the section. The
// coil is the image of the section over all its turns, so the point is inside when one of these places is inside the
// section between the ends, and outside when none is on it.
func (r *coilReading) locate(budget *proofbound.WorkBudget, p r3.Vec) (Location, bool, error) {
	near := r.section.rounded(p)
	x, y := r.offset(near), near[2]
	distance, ok := x.Sq().Add(y.Sq()).Sqrt()
	if !ok {
		return Undecided, false, nil
	}
	if distance.Hi < r.radial.Lo || distance.Lo > r.radial.Hi {
		return Outside, true, nil
	}
	if r.back {
		y = y.Neg()
	}
	turn, ok := turnOf(x, y)
	foot, rigid := r.unturned(near)
	if !ok || !rigid {
		return Undecided, false, nil
	}
	pitch, turns := intervaljet.Point(r.pitch), intervaljet.Point(r.turns)
	whole, ok := r.height(near).Sub(r.rise).Div(pitch)
	if whole = whole.Sub(turn); !ok || !whole.FiniteOrdered() {
		return Undecided, false, nil
	}
	at := Outside
	// turn lies strictly between -1 and 1, so a place between the ends has a whole number of turns in this range.
	for m := max(0, math.Ceil(whole.Lo)); m <= min(math.Ceil(r.turns), math.Floor(whole.Hi)); m++ {
		if err := budget.Step(); err != nil {
			return Undecided, false, err
		}
		passed := turn.Add(intervaljet.Point(m))
		ends := &roundedPoint{}
		if ends.sign(passed) < 0 || ends.sign(turns.Sub(passed)) < 0 {
			continue
		}
		slide := pitch.Mul(passed)
		q := &roundedPoint{u: foot.u.Sub(slide.Mul(r.up.u)), v: foot.v.Sub(slide.Mul(r.up.v))}
		class, err := r.profile.locateRounded(budget, q)
		switch {
		case err != nil:
			return Undecided, false, err
		case q.uncertain || class == regionUndecided || (class == regionInside && ends.uncertain):
			at = Undecided
		case class == regionInside:
			return Inside, true, nil
		}
	}
	return at, at != Undecided, nil
}

// turnKnots is the number of table steps of turnOf from 0 to an eighth of a turn.
const turnKnots = 16

// turnTable encloses 1/2π and the angles whose tangents are k/turnKnots, as shares of a turn.
var turnTable = sync.OnceValue(func() (out struct {
	perRadian intervaljet.Interval
	knots     [turnKnots + 1]intervaljet.Interval
}) {
	share := func(x proofbound.RatInterval) intervaljet.Interval {
		full := proofbound.TwoPiInterval()
		return intervaljet.Interval{
			Lo: nearRat(new(big.Rat).Quo(x.Lo, full.Hi)).Lo, Hi: nearRat(new(big.Rat).Quo(x.Hi, full.Lo)).Hi,
		}
	}
	out.perRadian = share(proofbound.PointInterval(big.NewRat(1, 1)))
	for k := 1; k <= turnKnots; k++ {
		out.knots[k] = share(proofbound.AtanPositiveInterval(big.NewRat(int64(k), turnKnots)))
	}
	return out
})

// turnOf encloses the angle of (x, y) as a share of a turn, in [-3/8, 5/8] up to rounding. The range is one piece also
// where x or y may be zero. ok is false where both may be, and for a point known too loosely.
func turnOf(x, y intervaljet.Interval) (intervaljet.Interval, bool) {
	mid := func(a intervaljet.Interval) float64 { return a.Lo/2 + a.Hi/2 }
	across := math.Abs(mid(y)) > math.Abs(mid(x))
	top, bottom, from := y, x, 0.0
	switch {
	case across && mid(y) > 0:
		top, bottom, from = x.Neg(), y, 0.25 // a quarter ahead of (y, -x)
	case across:
		top, bottom, from = x, y.Neg(), -0.25
	case mid(x) < 0:
		top, bottom, from = y.Neg(), x.Neg(), 0.5
	}
	if !(bottom.Lo > 0) {
		return intervaljet.Interval{}, false
	}
	slope, ok := top.Div(bottom)
	if !ok || !slope.FiniteOrdered() || slope.Width() > 0x1p-10 {
		return intervaljet.Interval{}, false
	}
	table := turnTable()
	k := math.RoundToEven(mid(slope) * turnKnots)
	if math.Abs(k) > turnKnots {
		return intervaljet.Interval{}, false
	}
	knot, base := intervaljet.Point(k/turnKnots), table.knots[int(math.Abs(k))]
	if k < 0 {
		base = base.Neg()
	}
	// atan(slope) = atan(knot) + atan(rest), and |rest| is below 1/16.
	rest, ok := slope.Sub(knot).Div(intervaljet.Point(1).Add(slope.Mul(knot)))
	if !ok || !(rest.Abs() < 0x1p-4) {
		return intervaljet.Interval{}, false
	}
	// The series of atan(rest)/rest alternates with falling terms, so what follows a term lies between zero and it.
	square := rest.Sq()
	sum := intervaljet.Interval{Lo: 0, Hi: intervaljet.Up(1.0 / 15)}
	for n := 13; n >= 1; n -= 2 {
		coefficient := intervaljet.Interval{Lo: intervaljet.Down(1 / float64(n)), Hi: intervaljet.Up(1 / float64(n))}
		sum = coefficient.Sub(square.Mul(sum))
	}
	turn := base.Add(rest.Mul(sum).Mul(table.perRadian)).Add(intervaljet.Point(from))
	return turn, turn.FiniteOrdered()
}
