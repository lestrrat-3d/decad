package stackedbrep

import (
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/units"
)

func requireStackedAnalyticWalk(w survey2d.SegmentWalk) error {
	if w.Kind != survey2d.WalkFreeform {
		return nil
	}
	return fmt.Errorf("%w: a stacked union face does not support a free-form boundary segment", boundarywalk.ErrUnsupported)
}

func cmpFloat(a, b float64) int {
	switch {
	case a < b:
		return -1
	case a > b:
		return 1
	}
	return 0
}

func arcSegment(center, start, end Point2, ccw bool) CurveSegment {
	return brepgeom.ArcPiece(center, start, end, ccw)
}

// loopOf restates one recorded loop as units between canonical vertices.
func (b *Engine) LoopOf(region brepgeom.Profile, budget *proofbound.WorkBudget) (Loop, error) {
	if len(region.Holes) != 0 {
		return Loop{}, brepgeom.ErrStackedWallMiss
	}
	segs := region.Outer.Segments
	n := len(segs)
	if n == 0 {
		return Loop{}, brepgeom.ErrStackedWallMiss
	}
	carriers := make([]Carrier, n)
	starts := make([]ubEnd, n)
	ends := make([]ubEnd, n)
	ccw := make([]bool, n)
	dir := make([]Point2, n)
	forward := make([]bool, n)
	for i, seg := range segs {
		if err := budget.Step(); err != nil {
			return Loop{}, err
		}
		w, err := boundarywalk.WalkOf(seg, nil)
		if err != nil {
			return Loop{}, err
		}
		if err := requireStackedAnalyticWalk(w); err != nil {
			return Loop{}, err
		}
		carriers[i], err = ubCarrierOf(seg, w)
		if err != nil {
			return Loop{}, err
		}
		own := carriers[i]
		forward[i] = walksForward(seg, own)
		carriers[i] = b.Canonical(own)
		if carriers[i].Kind == ubCircle && (carriers[i] != own || w.RadiusBound != 0) {
			b.displaced[carriers[i]] = struct{}{}
		}
		b.recordKept(carriers[i])
		starts[i], ends[i], err = ubEnds(seg, w)
		if err != nil {
			return Loop{}, err
		}
		ccw[i] = w.Th1 > w.Th0
		dir[i] = Point2{U: w.EndU - w.StartU, V: w.EndV - w.StartV}
	}
	// Consecutive segments on one carrier are one unit: a circle cut at its
	// own seam, or a line run restated at other cells' vertices.
	same := func(i, j int) bool {
		if carriers[i] != carriers[j] {
			return false
		}
		if carriers[i].Kind == ubCircle {
			return ccw[i] == ccw[j]
		}
		return forward[i] == forward[j] && dir[i].U*dir[j].U+dir[i].V*dir[j].V > 0
	}
	start := -1
	for i := range n {
		if !same((i+n-1)%n, i) {
			start = i
			break
		}
	}
	if start < 0 {
		// One carrier round the whole Loop: a whole circle, possibly cut
		// at its seam. A straight loop closes nothing.
		if carriers[0].Kind != ubCircle {
			return Loop{}, brepgeom.ErrStackedWallMiss
		}
		return Loop{Closed: true, Units: []Unit{{Carrier: carriers[0], CCW: ccw[0]}}}, nil
	}
	type group struct {
		first, last int
	}
	var groups []group
	for k := range n {
		i := (start + k) % n
		if k > 0 && same((i+n-1)%n, i) {
			groups[len(groups)-1].last = i
			continue
		}
		groups = append(groups, group{first: i, last: i})
	}
	if len(groups) < 2 {
		return Loop{}, brepgeom.ErrStackedWallMiss
	}
	units := make([]Unit, len(groups))
	for gi, g := range groups {
		units[gi] = Unit{Carrier: carriers[g.first], CCW: ccw[g.first], Forward: forward[g.first]}
	}
	for gi := range groups {
		gj := (gi + 1) % len(groups)
		p, delta, err := b.junction(units[gi].Carrier, ends[groups[gi].last], units[gj].Carrier, starts[groups[gj].first])
		if err != nil {
			return Loop{}, err
		}
		units[gi].To, units[gj].From = p, p
		b.record(p, delta, units[gi].Carrier, units[gj].Carrier)
	}
	return Loop{Units: units}, nil
}

// junction is the one canonical vertex where carriers ci and cj meet, near
// the two walked ends the loop states there. Two axis-aligned lines meet at
// their exact levels. A line crossing a circle takes the keyed table's one
// float for that crossing — the first scene to reach the key records the
// line's walked point, whose fixed coordinate is exact, and hold charges it —
// keyed by the side of the circle's centre the crossing lies on, read along
// the line. A crossing too close to the centre's foot to decide its side is a
// tangency when an axis-aligned line lies exactly the radius from the centre
// (tangentFoot), and takes the exact tangent point, keyed with no side: a
// tangent line meets its circle once (agent-docs/modify-design.md Part O §4.3).
// Any other crossing that close, an oblique line's included, stands only at
// one recorded point (recordedJunction). Two circles both cut there take the
// keyed table's one float with its allowance (circleCrossing). Any other two
// circles stand only at one recorded point; where the two walked ends differ,
// the junction misses.
func (b *Engine) junction(ci Carrier, ei ubEnd, cj Carrier, sj ubEnd) (Point2, float64, error) {
	if ci == cj {
		return Point2{}, 0, brepgeom.ErrStackedWallMiss
	}
	if ci.Kind == ubPlane && cj.Kind == ubPlane {
		if ci.Axis == cj.Axis {
			return Point2{}, 0, brepgeom.ErrStackedWallMiss
		}
		if ci.Axis == 0 {
			return Point2{U: ci.Level, V: cj.Level}, 0, nil
		}
		return Point2{U: cj.Level, V: ci.Level}, 0, nil
	}
	if ci.Kind == ubCircle && cj.Kind == ubCircle {
		if ei.cut && sj.cut {
			if p, delta, ok := b.circleCrossing(ci, ei, cj, sj); ok {
				return p, delta, nil
			}
		}
		if nat, ok := b.spanEndJunction(ci, ei, cj, sj); ok {
			return b.recordedJunction(ci, cj, nat, nat, circleSide(ci, cj, nat.p))
		}
		if ei.p != sj.p {
			return Point2{}, 0, brepgeom.ErrStackedWallMiss
		}
		return b.recordedJunction(ci, cj, ei, sj, circleSide(ci, cj, ei.p))
	}
	// Prefer the straight carrier's own walked point: an axis-aligned
	// line's fixed coordinate is exact.
	hint, line, curve := ei, ci, cj
	if ci.Kind == ubCircle || (ci.Kind == ubLine && cj.Kind == ubPlane) {
		hint, line, curve = sj, cj, ci
	}
	p := hint.p
	if line.Kind == ubPlane {
		if line.Axis == 0 {
			p.U = line.Level
		} else {
			p.V = line.Level
		}
	}
	cut := curve.Kind == ubCircle && (ei.cut || sj.cut)
	walked := p
	if cut {
		p = b.keptCrossing(p, line, curve)
	}
	// The point's own proven distance from the crossing joins its allowance
	// (agent-docs/prism-boolean-design.md Part G §3 A1, §5).
	off := crossingOffset(ei, sj, p)
	side := 0
	if curve.Kind != ubCircle {
		if proofbound.IsNonFinite(off) {
			return Point2{}, 0, brepgeom.ErrStackedWallMiss
		}
		hint.allow = max(hint.allow, off)
	}
	if curve.Kind == ubCircle {
		var diff, scale float64
		switch line.Kind {
		case ubPlane:
			if line.Axis == 0 {
				diff = p.V - curve.A.V
			} else {
				diff = p.U - curve.A.U
			}
			scale = 1
		default:
			// The crossing's position along the line from the centre's
			// foot, as the axis-aligned case reads it.
			du, dv := line.B.U-line.A.U, line.B.V-line.A.V
			diff = du*(p.U-curve.A.U) + dv*(p.V-curve.A.V)
			scale = math.Abs(du) + math.Abs(dv)
		}
		switch {
		case math.Abs(diff) > 2*max(hint.allow, off)*scale:
			hint.allow = max(hint.allow, off)
			side = 1
			if diff < 0 {
				side = -1
			}
		default:
			foot, ok := tangentFoot(line, curve)
			if !ok {
				// No exact tangency to read: the junction stands only where
				// both segments end at one recorded point.
				if ei.p != sj.p {
					return Point2{}, 0, brepgeom.ErrStackedWallMiss
				}
				return b.recordedJunction(ci, cj, ei, sj, 0)
			}
			// The line touches the circle at one point, the centre's foot on
			// it; the walked end lies within the side test's band of it, so
			// the foot is charged that band on top of the walked allowance.
			p = foot
			hint.allow = proofbound.AbsSumUpper(hint.allow, math.Abs(diff))
		}
	}
	exact := false
	if cut && side != 0 {
		var q Point2
		if q, exact = b.exactCrossing(ei, sj, p, p != walked); exact {
			p = q
		}
	}
	charge := crossingCharge(ei, sj, p, exact)
	if curve.Kind == ubCircle && side == 0 {
		charge = tangentCharge(ei, sj)
	}
	pair := ubPair(ci, cj)
	key := ubKey{c1: pair[0], c2: pair[1], side: side}
	if _, ok := b.table[key]; !ok && b.oppositeAt(key, p) {
		return Point2{}, 0, brepgeom.ErrStackedWallMiss
	}
	held, delta, ok := b.hold(key, p, charge)
	if !ok {
		return Point2{}, 0, brepgeom.ErrStackedWallMiss
	}
	if cut && side != 0 {
		b.passKept(held, line, curve)
	}
	return held, delta, nil
}

// hold is the one writer of the table. The first loop to reach key holds it at p. Every loop that reaches it states its own
// charge for the held point, and the vertex owes the largest. ok is false, and the table is unchanged, where a charge is
// not finite.
func (b *Engine) hold(key ubKey, p Point2, charge func(held Point2) float64) (held Point2, delta float64, ok bool) {
	entry, some := b.table[key]
	if !some {
		entry.p = p
	}
	own := charge(entry.p)
	if proofbound.IsNonFinite(own) {
		return Point2{}, 0, false
	}
	entry.delta = max(entry.delta, own)
	b.table[key] = entry
	b.allow = max(b.allow, entry.delta)
	return entry.p, entry.delta, true
}

// crossingCharge is what a loop charges the held point for a junction whose ends are ei and sj, and whose crossing it reads
// at p. +Inf declines.
//   - Nothing, where the loop proves that the crossing is p (brepgeom.Crossings) and p is held.
//   - Where both ends are natural, the distance from the held point to the points that the two segments denote there
//     (endCharge).
//   - Where an end is a cut, that distance and the held point's proven distance from the crossing.
func crossingCharge(ei, sj ubEnd, p Point2, proven bool) func(Point2) float64 {
	return func(held Point2) float64 {
		if proven && held == p {
			return 0
		}
		return max(endCharge(ei, held), endCharge(sj, held), crossingOffset(ei, sj, held))
	}
}

// endCharge bounds the distance from held to the point that e's segment denotes at e.
//
// Where e ends at held, the distance of an arc's End from its Start's circle is left out. The build writes the arc again
// between the same two points, Start first (brepgeom.ArcPiece), so every reader of the record charges that distance at this
// End itself. As a charge of the build it would move every face.
func endCharge(e ubEnd, held Point2) float64 {
	if e.p == held {
		return e.allow
	}
	return proofbound.AbsSumUpper(e.allow, e.radial, math.Abs(held.U-e.p.U), math.Abs(held.V-e.p.V))
}

// tangentCharge is crossingCharge where the held point is a line's exact tangent point with the circle of the held radius
// (tangentFoot). The circle a segment denotes can have another radius by a rounding step. A natural end then charges that
// step too, and a cut needs a crossing: it has none where the denoted circle passes the line.
func tangentCharge(ei, sj ubEnd) func(Point2) float64 {
	return func(held Point2) float64 {
		own := max(endCharge(ei, held), endCharge(sj, held))
		if !ei.cut && !sj.cut && ei.p == held && sj.p == held {
			return own // the recorded corner, whose arc endCharge leaves to the record
		}
		off := max(brepgeom.RadialOffsetUpper(ei.seg, held), brepgeom.RadialOffsetUpper(sj.seg, held))
		switch {
		case off == 0:
			return own
		case ei.cut || sj.cut:
			return max(own, crossingOffset(ei, sj, held))
		}
		return proofbound.AbsSumUpper(own, off)
	}
}

// StateCrossings lets the engine hold a crossing that is a pair of floats at those floats, without a displacement.
// segments are every segment the build arranges, in the coordinates of the loops. A build that never calls it charges
// every crossing by its walked ends.
func (b *Engine) StateCrossings(segments []CurveSegment) {
	b.crossings = brepgeom.NewCrossings(segments)
}

// exactCrossing is brepgeom.Crossings.At for the crossing of ei's and sj's segments. An operand's own corner that is
// another point (p, where kept) stays, because a selector names it.
func (b *Engine) exactCrossing(ei, sj ubEnd, p Point2, kept bool) (Point2, bool) {
	q, ok := b.crossings.At(ei.seg, sj.seg, ei.p, sj.p)
	return q, ok && (!kept || q == p)
}

// tangentFoot is the one point where an axis-aligned line touches a circle:
// it reports false unless the line's level lies exactly the circle's radius
// from the centre's coordinate across it, read in exact rational arithmetic
// over the held floats. The point is the centre's coordinate along the line
// with the line's level across it, so it is exact. An oblique line is never
// decided tangent.
func tangentFoot(line, circle Carrier) (Point2, bool) {
	if line.Kind != ubPlane || circle.Kind != ubCircle {
		return Point2{}, false
	}
	across := circle.A.U
	if line.Axis == 1 {
		across = circle.A.V
	}
	gap := new(big.Rat).Sub(new(big.Rat).SetFloat64(line.Level), new(big.Rat).SetFloat64(across))
	if new(big.Rat).Abs(gap).Cmp(new(big.Rat).SetFloat64(circle.R)) != 0 {
		return Point2{}, false
	}
	if line.Axis == 0 {
		return Point2{U: line.Level, V: circle.A.V}, true
	}
	return Point2{U: circle.A.U, V: line.Level}, true
}

// recordedJunction is the junction of two carriers at the one recorded point
// both walked ends hold, a known join of the record: two circles meeting
// there (agent-docs/modify-design.md Part O §4.3), or a line and a circle whose
// crossing the side test cannot place and that are not exactly tangent, such
// as an offset arc join meeting an oblique offset line at its foot. The point
// is taken as recorded and charged by crossingCharge, so no float sign decides
// it. Two cuts whose walks end at one point prove no crossing: where their
// carriers have none, the junction misses. It is keyed by side, and a later loop must reach the key at the
// same point: a different point under one key misses, so two crossings are
// never merged into one vertex.
func (b *Engine) recordedJunction(ci, cj Carrier, ei, sj ubEnd, side int) (Point2, float64, error) {
	pair := ubPair(ci, cj)
	charge := crossingCharge(ei, sj, ei.p, false)
	held, delta, ok := b.hold(ubKey{c1: pair[0], c2: pair[1], side: side}, ei.p, func(held Point2) float64 {
		if held != ei.p {
			return math.Inf(1)
		}
		return charge(held)
	})
	if !ok {
		return Point2{}, 0, brepgeom.ErrStackedWallMiss
	}
	return held, delta, nil
}

// circleCrossing is the junction of two circles the arrangement cut at their
// crossing. Each circle's own walk rounds that crossing to its own float, so
// the vertex is the table's one float for the two circles and the side of the
// line through their centres the crossing lies on: the first loop to reach
// the key records its walked end. The allowance is the largest over every
// loop that reaches the key of both ends' own allowances and the held point's
// proven distance from the exact crossing of that loop's two segments. It
// reports false where the side is not certain: an end within twice its own
// error of the centre line, as at a near tangency, or two ends that name
// different sides.
func (b *Engine) circleCrossing(ci Carrier, ei ubEnd, cj Carrier, sj ubEnd) (Point2, float64, bool) {
	pair := ubPair(ci, cj)
	side := 0
	for i, end := range []ubEnd{ei, sj} {
		s := certainCircleSide(pair, end.p, max(end.allow, crossingOffset(ei, sj, end.p)))
		if s == 0 || (i > 0 && s != side) {
			return Point2{}, 0, false
		}
		side = s
	}
	key := ubKey{c1: pair[0], c2: pair[1], side: side}
	p := b.keptCrossing(ei.p, ci, cj)
	q, exact := b.exactCrossing(ei, sj, p, p != ei.p)
	if exact {
		p = q
	}
	if _, ok := b.table[key]; !ok && b.oppositeAt(key, p) {
		return Point2{}, 0, false
	}
	return b.hold(key, p, crossingCharge(ei, sj, p, exact))
}

// certainCircleSide is circleSide(pair, p) where p lies more than twice allow
// from the line through the two centres, and zero where it does not: the
// crossing p denotes, within allow of p, is then on p's side of that line.
func certainCircleSide(pair [2]Carrier, p Point2, allow float64) int {
	if proofbound.IsNonFinite(allow) {
		return 0
	}
	cross, length2 := centreLineOffset(pair, p)
	band := new(big.Rat).SetFloat64(allow)
	band.Mul(band, big.NewRat(2, 1))
	band.Mul(band, band)
	if new(big.Rat).Mul(cross, cross).Cmp(band.Mul(band, length2)) <= 0 {
		return 0
	}
	return cross.Sign()
}

// circleSide is the side of the line through two circles' centres that p
// lies on, read in exact rational arithmetic over the held floats with the
// pair in its table order: the two crossings of two circles lie on opposite
// sides, and a point on the line reads zero.
func circleSide(ci, cj Carrier, p Point2) int {
	cross, _ := centreLineOffset(ubPair(ci, cj), p)
	return cross.Sign()
}

// centreLineOffset is p's signed distance from the line through two circles'
// centres times the distance between them, and that distance squared, both
// exact.
func centreLineOffset(pair [2]Carrier, p Point2) (*big.Rat, *big.Rat) {
	rat := func(f float64) *big.Rat { return new(big.Rat).SetFloat64(f) }
	ax, ay := rat(pair[0].A.U), rat(pair[0].A.V)
	dx := new(big.Rat).Sub(rat(pair[1].A.U), ax)
	dy := new(big.Rat).Sub(rat(pair[1].A.V), ay)
	px := new(big.Rat).Sub(rat(p.U), ax)
	py := new(big.Rat).Sub(rat(p.V), ay)
	cross := new(big.Rat).Sub(new(big.Rat).Mul(dx, py), new(big.Rat).Mul(dy, px))
	return cross, dx.Add(dx.Mul(dx, dx), dy.Mul(dy, dy))
}

// record registers a canonical vertex with the carriers it was found on.
func (b *Engine) record(p Point2, delta float64, carriers ...Carrier) {
	v, ok := b.verts[p]
	if !ok {
		v = &ubVertex{}
		b.verts[p] = v
	}
	v.delta = math.Max(v.delta, delta)
	for _, c := range carriers {
		if !slices.Contains(v.carriers, c) {
			v.carriers = append(v.carriers, c)
		}
	}
}

// Event marks p as a vertex of the body at level, so CutsOnLine splits a
// plane unit there and a wall's vertical edge through p is not merged across
// that level. RecordJunctions marks every point whose junction changes between
// slabs; a caller marks a point it knows is a vertex although its junction
// does not change, such as a shell's reflex opening corner, which lies inside
// the cavity floor's walk along the removed face's carrier
// (agent-docs/modify-design.md Part O §4.3).
func (b *Engine) Event(p Point2, level int) {
	if b.Events[p] == nil {
		b.Events[p] = map[int]struct{}{}
	}
	b.Events[p][level] = struct{}{}
}

func (b *Engine) HasEvent(p Point2, level int) bool {
	_, ok := b.Events[p][level]
	return ok
}

// AddFace keeps one horizontal face and marks its vertices at its level.
func (b *Engine) AddFace(loop Loop, level int, outward bool) error {
	return b.AddFaceRegion(loop, nil, level, outward)
}

// AddFaceRegion records a planar region whose inner rings share the outer
// ring's face. Every ring contributes vertex events to the adjacent walls.
func (b *Engine) AddFaceRegion(outer Loop, holes []Loop, level int, outward bool) error {
	b.Faces = append(b.Faces, Face{Loop: outer, Holes: holes, Level: level, Outward: outward})
	for _, loop := range append([]Loop{outer}, holes...) {
		if loop.Closed {
			continue
		}
		for _, u := range loop.Units {
			b.Event(u.From, level)
		}
	}
	return nil
}

// RecordJunctions reads every slab loop's junctions, then marks the levels
// where a junction starts, ends or changes as vertex events. The same two
// carriers walked another way are another junction: a groove's wall and the wall
// of a key above it lie on one plane, on two sides of the round wall they meet.
func (b *Engine) RecordJunctions(n int) {
	for k, loops := range b.SlabLoops {
		for _, loop := range loops {
			if loop.Closed {
				continue
			}
			for i, u := range loop.Units {
				if b.junctions[u.From] == nil {
					b.junctions[u.From] = map[int][2]turn{}
				}
				prev := loop.Units[(i+len(loop.Units)-1)%len(loop.Units)]
				if _, taken := b.junctions[u.From][k]; taken {
					// Two loops of one slab meeting at a point share no
					// vertical edge this build can state.
					b.junctions[u.From][k] = [2]turn{}
					continue
				}
				b.junctions[u.From][k] = [2]turn{turnOf(prev), turnOf(u)}
			}
		}
	}
	for p, bySlab := range b.junctions {
		for level := 0; level <= n; level++ {
			below, hasBelow := bySlab[level-1]
			above, hasAbove := bySlab[level]
			if hasBelow != hasAbove || (hasBelow && below != above) {
				b.Event(p, level)
			}
		}
	}
}

// turn is one side of a junction: the carrier, and the way a loop walks it.
type turn struct {
	carrier      Carrier
	ccw, forward bool
}

func turnOf(u Unit) turn {
	t := turn{carrier: u.Carrier, ccw: u.CCW, forward: u.Forward}
	if u.Carrier.Kind == ubPlane { // whose unit states its way by its ends alone
		t.forward = u.From.U < u.To.U || u.From.V < u.To.V
	}
	return t
}

// CutsOnLine lists the vertices at level lying strictly inside a plane
// unit, in walk order. Position along the line is the free coordinate,
// compared exactly.
func (b *Engine) CutsOnLine(u Unit, level int) []Point2 {
	free := func(p Point2) float64 {
		if u.Carrier.Axis == 0 {
			return p.V
		}
		return p.U
	}
	lo, hi := free(u.From), free(u.To)
	forward := lo < hi
	if !forward {
		lo, hi = hi, lo
	}
	var cuts []Point2
	for p, v := range b.verts {
		if !b.HasEvent(p, level) || !slices.Contains(v.carriers, u.Carrier) {
			continue
		}
		if f := free(p); f > lo && f < hi {
			cuts = append(cuts, p)
		}
	}
	slices.SortFunc(cuts, func(a, c Point2) int { return cmpFloat(free(a), free(c)) })
	if !forward {
		slices.Reverse(cuts)
	}
	return cuts
}

// circlePoints lists a circle unit's vertices in walk order: for an open
// unit its two ends with every vertex strictly inside its sweep, for a whole
// circle every vertex on it from the first back to itself. Two vertices
// within 1e-9 rad, or within the angle their own displacements can turn them
// through, are not ordered by their held points and miss, as class B's split
// does (general-boolean §5).
//
// Once SplitByLevel is set, a vertex cuts the circle only where the body has it:
// a point kept from an operand at every height, any other at a level that holds
// it as an event. level is that level, or -2-k for the wall of slab k, which
// only the points kept along that slab cut (keptAt).
func (b *Engine) circlePoints(u Unit, level int) ([]Point2, error) {
	c := u.Carrier.A
	// A point displaced by d < R turns through at most asin(d/R) ≤ (π/2)·d/R
	// about the centre, so 2·d/R covers it with the angles' own rounding.
	turn := func(p Point2) float64 {
		v, ok := b.verts[p]
		if !ok {
			return 0
		}
		angle := proofbound.DivUpper(proofbound.ProductUpper(2, v.delta), u.Carrier.R)
		if !(angle <= 1) {
			return math.Inf(1)
		}
		return angle
	}
	turns := func(p, q Point2) float64 { return proofbound.AbsSumUpper(turn(p), turn(q)) }
	apart := func(p, q Point2) float64 { return max(1e-9, turns(p, q)) }
	angle := func(p Point2) float64 { return math.Atan2(p.V-c.V, p.U-c.U) }
	sweep := func(from, to float64) float64 {
		d := to - from
		if !u.CCW {
			d = -d
		}
		for d < 0 {
			d += 2 * math.Pi
		}
		for d >= 2*math.Pi {
			d -= 2 * math.Pi
		}
		return d
	}
	type cut struct {
		p Point2
		s float64
	}
	var cuts []cut
	a0, total := 0.0, 2*math.Pi
	closed := u.From == u.To
	if !closed {
		a0 = angle(u.From)
		total = sweep(a0, angle(u.To))
		// Ends closer than their own displacements may stand in either order,
		// which reads a short arc as the rest of the circle.
		if min(total, 2*math.Pi-total) < turns(u.From, u.To) {
			return nil, brepgeom.ErrStackedWallMiss
		}
	}
	for p, v := range b.verts {
		if !slices.Contains(v.carriers, u.Carrier) {
			continue
		}
		if !closed && (p == u.From || p == u.To) {
			continue
		}
		if b.byLevel && !b.keptAt(u.Carrier.A, p, level) && (level < 0 || !b.HasEvent(p, level)) {
			continue
		}
		s := sweep(a0, angle(p))
		if !closed {
			toEnd := apart(p, u.To)
			if s >= total+toEnd && 2*math.Pi-s >= turns(p, u.From) {
				continue
			}
			if s <= apart(p, u.From) || s >= total-toEnd {
				return nil, brepgeom.ErrStackedWallMiss
			}
		}
		cuts = append(cuts, cut{p: p, s: s})
	}
	slices.SortFunc(cuts, func(x, y cut) int { return cmpFloat(x.s, y.s) })
	for i := 1; i < len(cuts); i++ {
		if cuts[i].s-cuts[i-1].s <= apart(cuts[i].p, cuts[i-1].p) {
			return nil, brepgeom.ErrStackedWallMiss
		}
	}
	if closed && len(cuts) > 1 && 2*math.Pi-cuts[len(cuts)-1].s+cuts[0].s <= apart(cuts[0].p, cuts[len(cuts)-1].p) {
		return nil, brepgeom.ErrStackedWallMiss
	}
	var points []Point2
	if !closed {
		points = append(points, u.From)
	}
	for _, k := range cuts {
		points = append(points, k.p)
	}
	if closed {
		if len(points) > 0 {
			points = append(points, points[0])
		}
		return points, nil
	}
	return append(points, u.To), nil
}

// ubArc is the recorded piece of a circle carrier between two points, in a
// sense; a whole circle when from and to coincide with no vertex between.
func ubArc(c Carrier, from, to Point2, ccw bool) CurveSegment {
	return arcSegment(c.A, from, to, ccw)
}

func ubWholeCircle(c Carrier, ccw bool) CurveSegment {
	seg := CircleSeg{Center: c.A, Radius: units.Millimeters(c.R), CCW: ccw, TStart: 0, TEnd: 1}
	if !ccw {
		seg.TStart, seg.TEnd = 1, 0
	}
	return seg
}

// SplitByLevel makes the build cut a circle's wall only at the points kept from
// an operand, and each of its rims at the vertices its own level holds
// (agent-docs/prism-boolean-design.md Part G §3 "Kept edges"). Without it every
// vertex on a circle cuts its wall at every height.
func (b *Engine) SplitByLevel() { b.byLevel = true }

// rimCuts lists the vertices at level strictly inside the rim of the wall piece
// u, in walk order. A whole circle's rim holds none or at least two.
func (b *Engine) rimCuts(u Unit, closed bool, level int) ([]Point2, error) {
	if !b.byLevel || u.Carrier.Kind != ubCircle {
		return nil, nil
	}
	if closed {
		u.From, u.To = Point2{}, Point2{} // a whole circle's unit names no ends
	}
	points, err := b.circlePoints(u, level)
	if err != nil {
		return nil, err
	}
	switch {
	case !closed:
		return points[1 : len(points)-1], nil
	case len(points) == 0:
		return nil, nil
	case len(points) == 2: // one vertex, back to itself: no arc states the rim
		return nil, brepgeom.ErrStackedWallMiss
	}
	return points[:len(points)-1], nil
}

// UnitSegments writes a unit's record pieces: a plane line split at the
// vertices at level, an oblique line whole, a circle split at every vertex
// on it. level -1 writes a circle's wall pieces.
func (b *Engine) UnitSegments(u Unit, closed bool, level int) ([]CurveSegment, error) {
	switch u.Carrier.Kind {
	case ubPlane:
		points := append([]Point2{u.From}, b.CutsOnLine(u, level)...)
		points = append(points, u.To)
		var out []CurveSegment
		for i := 0; i+1 < len(points); i++ {
			out = append(out, LineSeg{Start: points[i], End: points[i+1], TStart: 0, TEnd: 1})
		}
		return out, nil
	case ubLine:
		for p, v := range b.verts {
			if slices.Contains(v.carriers, u.Carrier) && p != u.From && p != u.To {
				return nil, brepgeom.ErrStackedWallMiss
			}
		}
		return []CurveSegment{LineSeg{Start: u.From, End: u.To, TStart: 0, TEnd: 1}}, nil
	}
	points, err := b.circlePoints(u, level)
	if err != nil {
		return nil, err
	}
	if closed && len(points) == 0 {
		return []CurveSegment{ubWholeCircle(u.Carrier, u.CCW)}, nil
	}
	var out []CurveSegment
	for i := 0; i+1 < len(points); i++ {
		out = append(out, ubArc(u.Carrier, points[i], points[i+1], u.CCW))
	}
	return out, nil
}

// FaceRecord writes one horizontal face's region.
func (b *Engine) FaceRecord(f Face) (brepgeom.Profile, error) {
	write := func(source Loop) (LoopRecord, error) {
		var loop LoopRecord
		for _, u := range source.Units {
			segs, err := b.UnitSegments(u, source.Closed, f.Level)
			if err != nil {
				return LoopRecord{}, err
			}
			loop.Segments = append(loop.Segments, segs...)
		}
		return loop, nil
	}
	outer, err := write(f.Loop)
	if err != nil {
		return brepgeom.Profile{}, err
	}
	region := brepgeom.Profile{Outer: outer}
	for _, hole := range f.Holes {
		ring, err := write(hole)
		if err != nil {
			return brepgeom.Profile{}, err
		}
		region.Holes = append(region.Holes, ring)
	}
	if b.holedUnion {
		return b.auditedRegion(region), nil
	}
	return region, nil
}
