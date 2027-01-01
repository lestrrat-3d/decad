package pointquery

import (
	"context"
	"errors"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/compositesweep"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/sweeprecord"
	"github.com/lestrrat-3d/decad/internal/sweeptransport"
	"github.com/lestrrat-3d/r3"
)

// sweepReading is a solid sweep of lines and arcs read as its runs, all of one section
// (agent-docs/point-containment-design.md §11). Run i lies between the planes of sections[i] and sections[i+1].
type sweepReading struct {
	sections []partMap
	bends    []*bend // nil for a straight run
	profile  profileRing
	closed   bool // the last section is the first
}

// turnReading is one turn of less than a full one, between its own two end angles.
type turnReading struct {
	bend
	section  partMap // of the plane the angles count from
	profile  profileRing
	from, to nearPoint // the cosine and sine of each end
}

// bend is a turn of a section about an axis in its plane.
type bend struct {
	anchor, along nearPoint // the axis, its direction of unit length with the section on its left
	wide          bool      // the turn is more than a half
}

// readSweep reads sp, or returns unread for a record the route does not read.
func readSweep(ctx context.Context, budget *proofbound.WorkBudget, sp sweeprecord.Payload) (reading, error) {
	runs, ok := sp.Runs()
	if !ok || sp.Path == nil || sp.Path.HasHelix() {
		return unread{}, nil
	}
	if sp.Off.Distance != 0 {
		return readRoundedSweep(budget, sp, runs)
	}
	if len(sp.Spans) == 0 {
		switch {
		case !sp.Arc:
			return readPrism(budget, sp.Prism)
		case sp.Revolve.Full:
			return readRevolve(budget, sp.Revolve)
		}
		return readTurn(budget, sp.Revolve)
	}
	profile := runs[0].Prism.Profile
	if runs[0].Arc {
		profile = runs[0].Revolve.Profile
	}
	rings, ok, err := readClosedRings(budget, profile)
	if err != nil || !ok {
		return leave(err)
	}
	out := &sweepReading{profile: rings, closed: sp.ClosedComposite, bends: make([]*bend, len(runs))}
	frames, ok, err := sectionFrames(ctx, sp)
	if err != nil || !ok {
		return leave(err)
	}
	for _, frame := range frames {
		section, ok := sectionMap(frame, sp.Transform())
		if !ok {
			return unread{}, nil
		}
		out.sections = append(out.sections, section)
	}
	for i, run := range runs {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		frame, xform, own := run.Prism.Frame, run.Prism.Xform, run.Prism.Profile
		if run.Arc {
			frame, xform, own = run.Revolve.Frame, run.Revolve.Xform, run.Revolve.Profile
			turn, ok := readBend(run.Revolve)
			if !ok {
				return unread{}, nil
			}
			out.bends[i] = &turn.bend
		}
		// The run starts at the path point's section and moves as the path does, so it ends in the next one's.
		if !sameFrame(frame, frames[i]) || !run.Follows(sp.Path.Records[i]) || xform != sp.Transform() ||
			!momentinput.RecordsEqual(own, profile) {
			return unread{}, nil
		}
	}
	return out, nil
}

// roundedReading is a sweep built beside the body its path states: every piece of that body differs from the built one
// only within off of the built piece's surface (agent-docs/point-containment-design.md §11.4).
type roundedReading struct {
	pieces []roundedPiece
	off    float64
}

// roundedPiece is one built run, a line of the given length along its frame's normal or a turn.
type roundedPiece struct {
	section partMap
	profile profileRing
	length  float64 // of a line
	turn    *turnReading
}

// readRoundedSweep reads a path built beside the given one, piece by piece. The pieces share no exact section.
func readRoundedSweep(budget *proofbound.WorkBudget, sp sweeprecord.Payload, runs []sweeprecord.SpanPayload) (reading, error) {
	if !(sp.Off.Distance > 0) || math.IsInf(sp.Off.Distance, 0) || sp.ClosedComposite {
		return unread{}, nil
	}
	out := &roundedReading{off: sp.Off.Distance, pieces: make([]roundedPiece, len(runs))}
	for i, run := range runs {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		piece := &out.pieces[i]
		if run.Arc {
			read, err := readTurn(budget, run.Revolve)
			turn, ok := read.(*turnReading)
			if err != nil || !ok {
				return leave(err)
			}
			piece.turn, piece.section, piece.profile = turn, turn.section, turn.profile
			continue
		}
		pp := run.Prism
		if run.Axial || pp.SectionDelta != 0 || pp.Z0 != 0 || pp.Z0Delta != 0 || pp.Z1Delta != 0 {
			return unread{}, nil
		}
		section, ok := prismMap(pp.Frame, pp.Xform)
		if !ok {
			return unread{}, nil
		}
		rings, ok, err := readClosedRings(budget, pp.Profile)
		if err != nil || !ok {
			return leave(err)
		}
		piece.section, piece.profile, piece.length = section, rings, pp.Z1
	}
	if len(sp.Spans) == 0 && !sp.Arc {
		return measuredLine(budget, sp, out)
	}
	return out, nil
}

// roundedLineReading is the one-line path built beside the given one. It decides a point as a roundedReading does, and
// measures off the built prism with the body's own distance from the stated one added to each side.
type roundedLineReading struct {
	*roundedReading
	line *prismReading
	off  float64 // after the placement
}

func measuredLine(budget *proofbound.WorkBudget, sp sweeprecord.Payload, out *roundedReading) (reading, error) {
	built, err := readPrism(budget, sp.Prism)
	if err != nil {
		return nil, err
	}
	line, ok := built.(*prismReading)
	if !ok {
		return out, nil
	}
	return &roundedLineReading{roundedReading: out, line: line, off: sp.PlacedOff().Distance}, nil
}

func (r *roundedLineReading) nearest(budget *proofbound.WorkBudget, p *queryPoint) (nearestPlace, bool, error) {
	place, ok, err := r.line.nearest(budget, p)
	return r.widen(place), ok, err
}

// depth is the built prism's, for a point the stated solid certainly holds.
func (r *roundedLineReading) depth(budget *proofbound.WorkBudget, p *queryPoint) (nearestPlace, bool, error) {
	if at, decided, err := r.locate(budget, p); err != nil || !decided || at != Inside {
		return nearestPlace{}, false, err
	}
	place, ok, err := r.line.depth(budget, p)
	return r.widen(place), ok, err
}

// widen carries a distance off the built solid to the stated one, whose boundary lies within off of the built one.
func (r *roundedLineReading) widen(place nearestPlace) nearestPlace {
	place.least = place.least.Add(intervaljet.Interval{Lo: -r.off, Hi: r.off})
	place.least.Lo = max(0, place.least.Lo)
	place.spread = proofbound.AbsSumUpper(place.spread, r.off)
	return place
}

// locate decides a point farther than off from every built surface: inside one piece, or outside all of them. The cube of
// half-width 2·off about the point's coordinates holds that ball and the rounding of the held frame's own lengths.
func (r *roundedReading) locate(budget *proofbound.WorkBudget, p *queryPoint) (Location, bool, error) {
	at := Outside
	wide := intervaljet.Interval{Lo: -2 * r.off, Hi: 2 * r.off}
	for i := range r.pieces {
		if err := budget.Step(); err != nil {
			return Undecided, false, err
		}
		piece := &r.pieces[i]
		near := piece.section.rounded(p)
		for k := range near {
			near[k] = near[k].Add(wide)
		}
		class, err := piece.classify(budget, near)
		if err != nil {
			return Undecided, false, err
		}
		switch class {
		case Inside:
			return Inside, true, nil
		case Outside:
		default:
			at = Undecided
		}
	}
	return at, at != Undecided, nil
}

// classify is Inside or Outside where the whole box near lies on that side of the piece, else Undecided.
func (piece *roundedPiece) classify(budget *proofbound.WorkBudget, near [3]intervaljet.Interval) (Location, error) {
	signs := &roundedPoint{} // a sign that is not certain reads zero
	certain := false         // near lies strictly between the piece's ends
	var q *roundedPoint
	if b := piece.turn; b == nil {
		low, high := signs.sign(near[2]), signs.sign(near[2].Sub(intervaljet.Point(piece.length)))
		if near[2].Hi < 0 || near[2].Lo > piece.length {
			return Outside, nil
		}
		certain = low > 0 && high < 0
		q = &roundedPoint{u: near[0], v: near[1]}
	} else {
		x, y := b.offset(near), near[2]
		past := b.from.u.Mul(y).Sub(b.from.v.Mul(x))
		before := b.to.v.Mul(x).Sub(b.to.u.Mul(y))
		if !b.within(!(past.Hi < 0), !(before.Hi < 0)) {
			return Outside, nil
		}
		certain = b.within(signs.sign(past) > 0, signs.sign(before) > 0)
		var ok bool
		if q, ok = b.unturned(near); !ok {
			return Undecided, nil
		}
	}
	class, err := piece.profile.locateRounded(budget, q)
	if err != nil || q.uncertain {
		return Undecided, err
	}
	switch at := regionLocation(class); {
	case at == Outside:
		return Outside, nil
	case at == Inside && certain:
		return Inside, nil
	}
	return Undecided, nil
}

// leave is the result of a reading that stops: nothing after an error, else one the mesh answers for.
func leave(err error) (reading, error) {
	if err != nil {
		return nil, err
	}
	return unread{}, nil
}

// readClosedRings reads a profile of whole lines, circles and arcs whose every junction closes at two equal ends.
func readClosedRings(budget *proofbound.WorkBudget, profile momentinput.Profile) (profileRing, bool, error) {
	if whole, err := wholeLines(budget, profile); err != nil || !whole {
		return profileRing{}, false, err
	}
	rings, ok, err := readProfile(budget, profile)
	if err != nil || !ok {
		return profileRing{}, false, err
	}
	ok, err = rings.closed(budget)
	return rings, ok, err
}

// sectionFrames carries the section along the recorded path again. ok reports that the frame at every path point is
// exact, so two neighbouring runs end in one and the same section.
func sectionFrames(ctx context.Context, sp sweeprecord.Payload) ([]r3.Frame, bool, error) {
	start := sp.Prism.Frame
	plane := sectionrecord.PlaneRecord{Origin: start.Origin(), U: start.U(), V: start.V()}
	transport := sweeptransport.TransportSweepFramesContext
	if sp.ClosedComposite {
		transport = sweeptransport.TransportClosedSweepFrames
	}
	carried, err := transport(ctx, sp.Path, plane)
	if errors.Is(err, context.Canceled) || errors.Is(err, context.DeadlineExceeded) {
		return nil, false, err
	}
	if err != nil || len(carried) != len(sp.Spans)+1 {
		return nil, false, nil //nolint:nilerr // a path without frames is one this route does not read
	}
	frames := make([]r3.Frame, len(carried))
	for i, c := range carried {
		if c.OriginBound != 0 || c.UBound != 0 || c.VBound != 0 || c.NBound != 0 {
			return nil, false, nil
		}
		frames[i] = c.Frame
	}
	return frames, true, nil
}

func sameFrame(a, b r3.Frame) bool {
	return a.Origin() == b.Origin() && a.U() == b.U() && a.V() == b.V() && a.N() == b.N()
}

// sectionMap is prismMap for a frame whose held axes are exactly orthonormal, so that a turn's frames and the prisms' agree.
func sectionMap(frame r3.Frame, xform r3.Transform) (partMap, bool) {
	u, v, n := exactVec(frame.U()), exactVec(frame.V()), exactVec(frame.N())
	if !finiteRatVec(u) || !finiteRatVec(v) || !finiteRatVec(n) || dot(u, v).Sign() != 0 {
		return partMap{}, false
	}
	one, normal := big.NewRat(1, 1), cross(u, v)
	if dot(u, u).Cmp(one) != 0 || dot(v, v).Cmp(one) != 0 {
		return partMap{}, false
	}
	for i := range n {
		if normal[i].Cmp(n[i]) != 0 {
			return partMap{}, false
		}
	}
	return prismMap(frame, xform)
}

// readTurn reads a revolution of less than a full turn, or returns unread.
func readTurn(budget *proofbound.WorkBudget, rp revolveplan.Payload) (reading, error) {
	out, ok := readBend(rp)
	if !ok {
		return unread{}, nil
	}
	// The turn is rigid in the plane's own coordinates, which the held U, V and U × V carry into the world (§10.2).
	zero := new(big.Rat)
	plane := revolveAxis{a: planePoint{u: zero, v: zero}, d: planePoint{u: big.NewRat(1, 1), v: zero}}
	if out.section, ok = revolveMap(rp, plane); !ok {
		return unread{}, nil
	}
	var err error
	if out.profile, ok, err = readClosedRings(budget, rp.Profile); err != nil || !ok {
		return leave(err)
	}
	var turned meridianReading = out
	if len(rp.SourceCapOrigins[0]) != 0 {
		turned = &clippedTurnReading{out}
	}
	if rp.BlendDelta != 0 {
		return blendRounded(turned, movedPieces(out.profile, rp.BlendHeld), rp.BlendDelta), nil
	}
	return turned, nil
}

// readBend reads the axis and the ends of a partial turn. The section must lie strictly on one side of the axis.
func readBend(rp revolveplan.Payload) (*turnReading, bool) {
	ax := rp.Ax
	if rp.Full || rp.SurfaceResult || rp.OutlineDelta() != 0 || ax.RadialAdmitAllow != 0 || ax.RadialLower <= 0 ||
		ax.Snap != (revolveaxis.SnapAllow{}) || !rp.Den.Phi0.Valid() || !rp.Den.Phi1.Valid() {
		return nil, false
	}
	sin0, cos0, ok0 := rp.Den.Phi0.SinCosFor(rp.Phi0)
	sin1, cos1, ok1 := rp.Den.Phi1.SinCosFor(rp.Phi1)
	if !ok0 || !ok1 {
		return nil, false
	}
	out := &turnReading{
		anchor: nearPoint{u: around(ax.AU, ax.AUBound), v: around(ax.AV, ax.AVBound)},
		along:  nearPoint{u: around(ax.DU, ax.DUBound), v: around(ax.DV, ax.DVBound)},
		from:   nearPoint{u: nearSpan(cos0), v: nearSpan(sin0)},
		to:     nearPoint{u: nearSpan(cos1), v: nearSpan(sin1)},
	}
	q := &roundedPoint{} // the sine of the turn tells it from a half
	out.wide = q.sign(out.to.v.Mul(out.from.u).Sub(out.to.u.Mul(out.from.v))) < 0
	if q.uncertain && !compositesweep.RevolveHalfTurn(rp) {
		return nil, false
	}
	return out, unitLength(out.along)
}

// unitLength reports that d may have length one, as the direction of an axis has. A length certainly off it is no
// direction.
func unitLength(d nearPoint) bool {
	q := &roundedPoint{}
	q.sign(d.u.Sq().Add(d.v.Sq()).Sub(intervaljet.Point(1)))
	return q.uncertain
}

func around(x, bound float64) intervaljet.Interval {
	return intervaljet.Point(x).Add(intervaljet.Interval{Lo: -bound, Hi: bound})
}

func nearSpan(x proofbound.RatInterval) intervaljet.Interval {
	return nearRat(x.Lo).Hull(nearRat(x.Hi))
}

// locate joins the runs. A run's class counts its sections at a joint as its interior: both neighbours hold the whole
// section there, their material on opposite sides of it.
// A point on the rim of a joint stays open: a straight neighbour also reads it on its boundary, and a bend cannot place it.
func (r *sweepReading) locate(budget *proofbound.WorkBudget, p *queryPoint) (Location, bool, error) {
	at := Outside
	near, side := r.section(0, p)
	first, firstSide := near, side
	for i := range r.bends {
		if err := budget.Step(); err != nil {
			return Undecided, false, err
		}
		var next [3]intervaljet.Interval
		var nextSide int
		switch {
		case i+1 == len(r.bends) && r.closed:
			next, nextSide = first, firstSide
		default:
			next, nextSide = r.section(i+1, p)
		}
		class, err := r.run(budget, i, p, near, side, nextSide)
		if err != nil {
			return Undecided, false, err
		}
		switch {
		case class == Inside:
			return Inside, true, nil
		case class == Undecided || (class == OnBoundary && at == OnBoundary):
			at = Undecided
		case class == OnBoundary && at == Outside:
			at = OnBoundary
		}
		near, side = next, nextSide
	}
	return at, at != Undecided, nil
}

// section is p in the coordinates of section i, and the exact sign of its height over that section's plane.
func (r *sweepReading) section(i int, p *queryPoint) ([3]intervaljet.Interval, int) {
	near := r.sections[i].rounded(p)
	q := &roundedPoint{}
	if side := q.sign(near[2]); !q.uncertain {
		return near, side
	}
	return near, r.sections[i].exact(p)[2].Sign()
}

// run classifies p against run i. near is p at its start section, side and nextSide are p's sides of its two planes.
func (r *sweepReading) run(budget *proofbound.WorkBudget, i int, p *queryPoint, near [3]intervaljet.Interval, side, nextSide int) (Location, error) {
	// A point in the plane of an open end is on that end's face, not in the run.
	open := !r.closed && ((i == 0 && side == 0) || (i+1 == len(r.bends) && nextSide == 0))
	b := r.bends[i]
	if b == nil {
		if side < 0 || nextSide > 0 {
			return Outside, nil
		}
		q := &roundedPoint{u: near[0], v: near[1]}
		class, err := r.profile.locate(budget, q)
		if err == nil && q.uncertain {
			local := r.sections[i].exact(p)
			class, err = r.profile.locate(budget, planePoint{u: local[0], v: local[1]})
		}
		at := regionLocation(class)
		if at == Inside && open {
			at = OnBoundary
		}
		return at, err
	}
	if !b.within(side >= 0, nextSide <= 0) {
		return Outside, nil
	}
	return b.classify(budget, r.profile, near, open)
}

func (r *turnReading) locate(budget *proofbound.WorkBudget, p *queryPoint) (Location, bool, error) {
	near := r.section.rounded(p)
	x, y, q := r.offset(near), near[2], &roundedPoint{}
	past, before := q.sign(r.from.u.Mul(y).Sub(r.from.v.Mul(x))), q.sign(r.to.v.Mul(x).Sub(r.to.u.Mul(y)))
	if !r.within(past >= 0, before >= 0) { // a sign that is not certain reads zero
		return Outside, true, nil
	}
	at, err := r.classify(budget, r.profile, near, !r.within(past > 0, before > 0))
	return at, at != Undecided, err
}

// classify reads a point between the ends of the turn by the section point the turn carries through it. open marks a
// point that may lie on an end.
func (b *bend) classify(budget *proofbound.WorkBudget, profile profileRing, near [3]intervaljet.Interval, open bool) (Location, error) {
	q, ok := b.unturned(near)
	if !ok {
		return Undecided, nil
	}
	class, err := profile.locateRounded(budget, q)
	if err != nil || q.uncertain || (open && class == regionInside) {
		return Undecided, err
	}
	return regionLocation(class), nil
}

// within joins the tests against the two end planes of a turn: past the start and before the end up to half a turn, either
// of them beyond it.
func (b *bend) within(past, before bool) bool {
	if b.wide {
		return past || before
	}
	return past && before
}

// offset is the distance of a point's foot in the start plane from the axis, positive on the section's side.
func (b *bend) offset(near [3]intervaljet.Interval) intervaljet.Interval {
	return b.along.u.Mul(near[1].Sub(b.anchor.v)).Sub(b.along.v.Mul(near[0].Sub(b.anchor.u)))
}

// unturned is the section point the turn carries through the point: the foot moved away from the axis until its distance
// is the point's own.
func (b *bend) unturned(near [3]intervaljet.Interval) (*roundedPoint, bool) {
	x, squared := b.offset(near), near[2].Sq()
	distance, ok := x.Sq().Add(squared).Sqrt()
	if !ok {
		return nil, false
	}
	move := distance.Sub(x)
	if x.Lo > 0 {
		if move, ok = squared.Div(distance.Add(x)); !ok {
			return nil, false
		}
	}
	return &roundedPoint{u: near[0].Sub(move.Mul(b.along.v)), v: near[1].Add(move.Mul(b.along.u))}, true
}

// wholeLines reports that every line segment of profile spans its whole range. Each loop and segment charges budget one
// step.
func wholeLines(budget *proofbound.WorkBudget, profile momentinput.Profile) (bool, error) {
	for _, loop := range append([]sectionrecord.LoopRecord{profile.Outer}, profile.Holes...) {
		if err := budget.Step(); err != nil {
			return false, err
		}
		for _, segment := range loop.Segments {
			if err := budget.Step(); err != nil {
				return false, err
			}
			if line, ok := segment.(sectionrecord.LineSeg); ok && !isWholeRange(line.TStart, line.TEnd) {
				return false, nil
			}
		}
	}
	return true, nil
}
