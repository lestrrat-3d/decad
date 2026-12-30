package prismcells

import (
	"math"
	"math/big"
	"sort"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/sketch"
	"github.com/lestrrat-3d/sketch/geom"
)

// This file reads the coincident carriers sketch resolves in a scene: two
// operands' lines on one carrier line (sketch's
// docs/coincident-carrier-resolution-design.md, "Coincident line carriers"),
// or two operands' arcs and circles on one carrier circle (the same document's
// circular case). Where two such entities share a span, sketch emits the span
// once, under the entity it names, and withdraws it from the other — the
// losing entity — as a window its fragments do not cover. Every edge of the
// named entity inside that window is then a boundary of BOTH operands, and
// the classification and the crossing charge read it as such: Classify takes
// both operands' membership directly from it and never propagates either
// across it, and CrossingCharge does not read the two entities as crossing.
//
// Nothing here decides coincidence from geometry. The windows are the gaps in
// the losing entity's own reported fragments; a window's ends are the
// vertices sketch split both entities at (the losing entity's own fragment
// Polyline ends, or its own endpoint where the window reaches it); and the
// partner is the one entity of the other operand, on the same kind of
// carrier, that has fragment ends at both of those vertices. sketch splits
// the named entity at both window ends (its certifySuppression step), so the
// true partner is always such an entity. Two of them make the reading
// unresolved, and so does none. An operand's boundary is made of closed loops,
// so every part of it bounds its material, and a part no cell accounts for
// leaves the reading without proof. It can be a shared span this reading could
// not name: the fragment ends are held floats, and two corners sketch joins
// into one vertex can differ in their last digits. Skipping that one would let
// a membership propagate across the other operand's edge into a cell that only
// touches. It can also belong to a closed loop sketch left out below its area
// floor (LoopEntitiesWalked). A circle withdrawn whole has no window end to
// read: its partner is the other operand's circle with the same recorded
// centre and radius bit for bit, and anything else is unresolved.
//
// A straight window has a second way to its partner. Sketch publishes one float
// point for a vertex, and that can be the cut it computed on another edge
// there, a last digit away from the recorded corner. A published line that
// reaches its own Point at its own natural end states the vertex of that Point
// (lineCorners). A line window without a partner at its recorded corners is
// looked up once more at those vertices. This finds a candidate and proves
// nothing: two corners that differ can share a vertex. The candidate becomes a
// partner only where both records prove the window (recordedLineSpan): one
// exact line, each end on both segments, and one order. Each end must be a
// recorded corner, and no other cut may lie so near that Sketch could have
// joined it there (cutAtCorner): the edge it publishes could then start beside
// the corner. The vertices stay the span's ends for matching, the recorded
// corners are read for the geometry. Two candidates leave the reading
// unresolved. Arcs and circles have no second way.
//
// Two readings skip a window that has no partner, each by its own rule.
// Split's tool may be an open walk, whose loose ends bound no cell
// (CoincidentEdgesOpenTool). The crossing charge skips a span that two records
// of one operand share on one exact carrier, because the edge the scene
// publishes there is then the withdrawn one too (crossOperandEdges).

// Coincidence is what one coincident edge carries for its partner: the
// losing entity it shares its span with, and whether the losing entity's
// natural direction opposes the named entity's. Arcs and circles both run
// counter-clockwise, so only two lines can oppose.
type Coincidence struct {
	Partner  sketch.Entity
	Opposite bool
}

type edgeSpan struct {
	entity sketch.Entity
	t0, t1 float64
}

// lineFrag is one reported fragment of an entity: its natural-direction
// range and the Polyline points at each end of it.
type lineFrag struct {
	t0, t1 float64
	p0, p1 [2]float64
}

// CoincidentSpan is one span sketch resolved between two operands'
// coincident entities: the named entity the span is emitted under, the
// losing entity it is withdrawn from, and, for an open span, the two
// vertices bounding it (Whole marks a circle withdrawn whole). LosingT is the
// window's parameter range on the losing entity (a circle's window across
// its seam starts below 0), and NamedT the named entity's fragment
// parameters at A and at B. atCorners marks a line span found at stated
// vertices, whose recorded corners are proven to be its ends (cornersProven).
type CoincidentSpan struct {
	Named, Losing   sketch.Entity
	A, B            [2]float64
	LosingT, NamedT [2]float64
	Whole           bool
	atCorners       bool
}

// CoincidentReading is a scene's coincident spans and, keyed by entity and
// range, every edge of a named entity inside one of them.
type CoincidentReading struct {
	Edges map[edgeSpan]Coincidence
	Spans []CoincidentSpan
}

// JoinedAt reports whether the vertex p is an end of a span that a and b share.
// Elsewhere the same two entities may meet or cross like any others, so a pair
// is exempt at the ends of its own spans alone.
func (r CoincidentReading) JoinedAt(a, b sketch.Entity, p [2]float64) bool {
	for _, sp := range r.Spans {
		if sp.of(a, b) && !sp.Whole && (sp.A == p || sp.B == p) {
			return true
		}
	}
	return false
}

// oneCarrier is the pairs of entities, named first, that share a span on one
// exact carrier (exactSpan). Two such entities cross nowhere: they can only
// share further spans or end at one point. It spends one step per span.
func (r CoincidentReading) oneCarrier(budget *proofbound.WorkBudget) (map[[2]sketch.Entity]struct{}, error) {
	pairs := map[[2]sketch.Entity]struct{}{}
	for _, sp := range r.Spans {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		if exactSpan(sp) {
			pairs[[2]sketch.Entity{sp.Named, sp.Losing}] = struct{}{}
		}
	}
	return pairs, nil
}

// of reports whether a and b are the span's two entities.
func (sp CoincidentSpan) of(a, b sketch.Entity) bool {
	return (sp.Named == a && sp.Losing == b) || (sp.Named == b && sp.Losing == a)
}

// Lookup returns the coincidence an edge of entity over [t0, t1] carries.
func (r CoincidentReading) Lookup(entity sketch.Entity, t0, t1 float64) (Coincidence, bool) {
	c, ok := r.Edges[edgeSpan{entity: entity, t0: t0, t1: t1}]
	return c, ok
}

// ExactLineCarriers reports whether both recorded lines of every shared span
// lie on precisely one line and cover the reported span. Sketch also resolves
// spans whose carriers differ within its identity band; those spans cannot
// certify exact solid contact.
func (r CoincidentReading) ExactLineCarriers(budget *proofbound.WorkBudget) (bool, error) {
	return r.exactSpans(budget, false)
}

// ExactCarriers is ExactLineCarriers that also reads a span shared by two
// arcs or circles (agent-docs/prism-boolean-design.md Part G §3 "Common-axis full
// revolutions"). Both circular entities must hold one exact carrier: the same
// recorded centre, and one squared radius read exactly from every recorded
// value that defines either (a circle's radius, an arc's start and end). An
// open span must run counter-clockwise from its first end to its second
// inside each arc; an end that is an entity's own endpoint is read from that
// entity's record (spanEnd). A circle withdrawn whole has a partner with the
// same recorded centre and radius bit for bit (CoincidentEdges), which the
// same reading confirms. The check reads exact rationals over the held floats
// and only refuses: it falsifies sketch's identity band, which also resolves
// carriers that differ within it.
func (r CoincidentReading) ExactCarriers(budget *proofbound.WorkBudget) (bool, error) {
	return r.exactSpans(budget, true)
}

func (r CoincidentReading) exactSpans(budget *proofbound.WorkBudget, circular bool) (bool, error) {
	for _, span := range r.Spans {
		if err := budget.Step(); err != nil {
			return false, err
		}
		if _, line := span.Losing.(*sketch.Line); (!line && !circular) || !exactSpan(span) {
			return false, nil
		}
	}
	return true, nil
}

// exactSpan reports whether both recorded entities of span hold one exact
// carrier over it.
func exactSpan(span CoincidentSpan) bool {
	if _, ok := span.Losing.(*sketch.Line); ok {
		return exactLineSpan(span)
	}
	return exactCircleSpan(span)
}

// exactLineSpan reports whether both recorded lines of span lie on precisely
// one line and cover the span, read at the reported vertices. Only a span with
// proven corners is read at those instead.
func exactLineSpan(span CoincidentSpan) bool {
	named, okNamed := span.Named.(*sketch.Line)
	losing, okLosing := span.Losing.(*sketch.Line)
	return okNamed && okLosing &&
		(linesHold(named, losing, span.A, span.B) || span.atCorners && recordedLineSpan(named, losing, span))
}

// recordedLineSpan reports whether the records of both lines prove the span. An
// end of it that is a line's own endpoint is that line's recorded point, and
// two such points must be equal. An end that is neither line's own is the
// reported vertex. Both ends must lie on both segments, on one exact line, and
// follow each other along each line as the line's parameters say.
func recordedLineSpan(named, losing *sketch.Line, span CoincidentSpan) bool {
	a, b, ok := recordedEnds(named, losing, span)
	return ok && linesHold(named, losing, a, b) &&
		runsAlong(named, span.NamedT, a, b) && runsAlong(losing, span.LosingT, a, b)
}

// recordedEnds is lineSpanEnd at both ends of span.
func recordedEnds(named, losing *sketch.Line, span CoincidentSpan) (a, b [2]float64, ok bool) {
	a, okA := lineSpanEnd(span.A, named, span.NamedT[0], losing, span.LosingT[0])
	b, okB := lineSpanEnd(span.B, named, span.NamedT[1], losing, span.LosingT[1])
	return a, b, okA && okB
}

// linesHold reports whether the points a and b are two, and both lie on each of
// the two recorded segments exactly.
func linesHold(named, losing *sketch.Line, a, b [2]float64) bool {
	if a == b {
		return false
	}
	g := losing.Geometry()
	for _, p := range [][2]float64{{g.Start.X, g.Start.Y}, {g.End.X, g.End.Y}} {
		if pointLineDistanceUpper(p, named) != 0 {
			return false
		}
	}
	for _, line := range []*sketch.Line{named, losing} {
		lo, hi, axis := lineRange(line)
		for _, p := range [][2]float64{a, b} {
			if pointLineDistanceUpper(p, line) != 0 || p[axis] < min(lo, hi) || p[axis] > max(lo, hi) {
				return false
			}
		}
	}
	return true
}

// lineRange is the coordinates of a line's start and end on an axis along which
// they differ: the first, or the second for a line parallel to it.
func lineRange(line *sketch.Line) (start, end float64, axis int) {
	g := line.Geometry()
	if g.Start.X == g.End.X {
		return g.Start.Y, g.End.Y, 1
	}
	return g.Start.X, g.End.X, 0
}

// runsAlong reports whether line runs from a to b where its parameters t at the
// two rise, and from b to a where they fall. Both points lie on the line.
func runsAlong(line *sketch.Line, t [2]float64, a, b [2]float64) bool {
	start, end, axis := lineRange(line)
	return t[0] != t[1] && a[axis] != b[axis] && (t[0] < t[1]) == ((a[axis] < b[axis]) == (start < end))
}

// lineSpanEnd is one end of a line span: the recorded endpoint of each line
// that ends there, at its parameter 0 or 1, else the reported vertex. It
// reports false where both lines end there in different recorded points.
func lineSpanEnd(reported [2]float64, named *sketch.Line, namedT float64, losing *sketch.Line, losingT float64) ([2]float64, bool) {
	end, have := reported, false
	for _, own := range []struct {
		line *sketch.Line
		t    float64
	}{{named, namedT}, {losing, losingT}} {
		g := own.line.Geometry()
		p := [2]float64{g.Start.X, g.Start.Y}
		switch own.t {
		case 0:
		case 1:
			p = [2]float64{g.End.X, g.End.Y}
		default:
			continue
		}
		if have && p != end {
			return [2]float64{}, false
		}
		end, have = p, true
	}
	return end, true
}

// exactCircleSpan reports whether span's two circular entities hold one exact
// carrier and, for an open span, whether the span runs inside every arc.
func exactCircleSpan(span CoincidentSpan) bool {
	nx, ny, nr, okN := circleCarrier(span.Named)
	lx, ly, lr, okL := circleCarrier(span.Losing)
	if !okN || !okL || nx.Cmp(lx) != 0 || ny.Cmp(ly) != 0 {
		return false
	}
	r2 := nr[0]
	for _, q := range append(nr[1:], lr...) {
		if q.Cmp(r2) != 0 {
			return false
		}
	}
	if span.Whole {
		_, namedCircle := span.Named.(*sketch.Circle)
		_, losingCircle := span.Losing.(*sketch.Circle)
		return namedCircle && losingCircle
	}
	if span.A == span.B {
		return false
	}
	centre := [2]*big.Rat{nx, ny}
	a, okA := spanEnd(centre, span.A, span.Named, span.NamedT[0], span.Losing, span.LosingT[0])
	b, okB := spanEnd(centre, span.B, span.Named, span.NamedT[1], span.Losing, span.LosingT[1])
	if !okA || !okB {
		return false
	}
	for _, entity := range []sketch.Entity{span.Named, span.Losing} {
		arc, isArc := entity.(*sketch.Arc)
		if !isArc {
			continue // a circle holds every counter-clockwise span on it
		}
		g := arc.Geometry()
		s, okS := ratOffset(centre, [2]float64{g.Start.X, g.Start.Y})
		e, okE := ratOffset(centre, [2]float64{g.End.X, g.End.Y})
		// A lies on the arc S→E, and B on its remainder A→E, so the span
		// A→B runs inside the arc.
		if !okS || !okE || !onCCWArc(a, s, e) || !onCCWArc(b, a, e) {
			return false
		}
	}
	return true
}

// spanEnd is one end of a circular span as an exact offset from the carrier's
// centre. Where the end is an entity's own endpoint (an arc's start or end at
// parameter 0 or 1, a circle's seam), it is read from that entity's record,
// and two such readings must agree exactly. Otherwise the end is a cut both
// entities share, read from sketch's reported vertex, which the arc test
// reads only as a direction from the centre.
func spanEnd(centre [2]*big.Rat, reported [2]float64, named sketch.Entity, namedT float64,
	losing sketch.Entity, losingT float64) ([2]*big.Rat, bool) {
	var end [2]*big.Rat
	have := false
	for _, own := range []struct {
		ent sketch.Entity
		t   float64
	}{{named, namedT}, {losing, losingT}} {
		p, ok := ownEnd(centre, own.ent, own.t)
		if !ok {
			continue
		}
		if have && (p[0].Cmp(end[0]) != 0 || p[1].Cmp(end[1]) != 0) {
			return [2]*big.Rat{}, false
		}
		end, have = p, true
	}
	if have {
		return end, true
	}
	end, ok := ratOffset(centre, reported)
	if !ok || (end[0].Sign() == 0 && end[1].Sign() == 0) {
		return [2]*big.Rat{}, false
	}
	return end, true
}

// ownEnd is the offset from centre of the recorded point ent holds at
// parameter t, when t is one of its own ends: an arc's start (0) or end (1),
// or a circle's seam (0 or 1), the point one radius along +x from its centre.
func ownEnd(centre [2]*big.Rat, ent sketch.Entity, t float64) ([2]*big.Rat, bool) {
	if t != 0 && t != 1 {
		return [2]*big.Rat{}, false
	}
	switch e := ent.(type) {
	case *sketch.Arc:
		g := e.Geometry()
		if t == 0 {
			return ratOffset(centre, [2]float64{g.Start.X, g.Start.Y})
		}
		return ratOffset(centre, [2]float64{g.End.X, g.End.Y})
	case *sketch.Circle:
		g := e.Geometry()
		c, ok := floatRats(g.Center.X, g.Center.Y, g.Radius)
		if !ok {
			return [2]*big.Rat{}, false
		}
		return [2]*big.Rat{new(big.Rat).Sub(new(big.Rat).Add(c[0], c[2]), centre[0]), new(big.Rat).Sub(c[1], centre[1])}, true
	}
	return [2]*big.Rat{}, false
}

// ratOffset is p − centre in exact rationals over p's held floats.
func ratOffset(centre [2]*big.Rat, p [2]float64) ([2]*big.Rat, bool) {
	r, ok := floatRats(p[0], p[1])
	if !ok {
		return [2]*big.Rat{}, false
	}
	return [2]*big.Rat{new(big.Rat).Sub(r[0], centre[0]), new(big.Rat).Sub(r[1], centre[1])}, true
}

// onCCWArc reports whether the direction p lies on the counter-clockwise arc
// from s to e, ends included, where p, s and e are nonzero exact offsets from
// the arc's centre. It decides by exact cross and dot signs: an arc
// sweeping less than a half turn holds p on the left of s and the right of
// e; an arc sweeping more holds every p not strictly inside its complement;
// a half turn holds p on the left of s. s equal to e (a zero or full sweep)
// reads false.
func onCCWArc(p, s, e [2]*big.Rat) bool {
	sweep := ratCross(s, e).Sign()
	switch {
	case sweep > 0:
		return ratCross(s, p).Sign() >= 0 && ratCross(p, e).Sign() >= 0
	case sweep < 0:
		return ratCross(e, p).Sign() <= 0 || ratCross(p, s).Sign() <= 0
	case ratDot(s, e).Sign() < 0:
		return ratCross(s, p).Sign() >= 0
	}
	return false
}

func ratCross(a, b [2]*big.Rat) *big.Rat {
	return new(big.Rat).Sub(new(big.Rat).Mul(a[0], b[1]), new(big.Rat).Mul(a[1], b[0]))
}

func ratDot(a, b [2]*big.Rat) *big.Rat {
	return new(big.Rat).Add(new(big.Rat).Mul(a[0], b[0]), new(big.Rat).Mul(a[1], b[1]))
}

// window is one parameter range of a losing entity no fragment covers.
type window struct {
	lo, hi         float64
	pLo, pHi       [2]float64
	haveLo, haveHi bool
}

// CoincidentEdges reads every span sketch resolved between two operands'
// coincident entities. resolved=false (err always nil then) means a boundary
// part this reading cannot attribute to one partner; callers treat the scene as
// unresolved. Every operand's boundary must be closed loops, and tags must hold
// every entity of the scene. An empty reading is the ordinary scene with no
// shared span.
func CoincidentEdges(budget *proofbound.WorkBudget, tags map[sketch.Entity]Origin, profiles []*sketch.Profile) (CoincidentReading, bool, error) {
	return coincidentEdges(budget, tags, profiles, spanRule{partner: otherOperand})
}

// CoincidentEdgesOpenTool is CoincidentEdges for a scene whose second operand
// may be an open walk. A window of that operand without a partner can be a
// loose end no bounded cell uses, so it is skipped and reported by nobody. It
// may therefore be used only where the reader takes nothing from the second
// operand's own side: a missed span named under the first operand's entity
// then changes no membership, since none propagates across that entity, and a
// missed span named under the second operand's leaves a window of the first,
// which stays unresolved.
func CoincidentEdgesOpenTool(budget *proofbound.WorkBudget, tags map[sketch.Entity]Origin, profiles []*sketch.Profile) (CoincidentReading, bool, error) {
	return coincidentEdges(budget, tags, profiles, spanRule{partner: otherOperand, openB: true})
}

// CoincidentEdgesRegions is CoincidentEdges with a span's partner taken from
// any other record of the scene — another region of the same operand as
// well as the other operand (agent-docs/prism-boolean-design.md Part G §3 "A1 as a
// brep") — so two records of one operand sharing a wall read as A3 reads
// two operands sharing one.
func CoincidentEdgesRegions(budget *proofbound.WorkBudget, tags map[sketch.Entity]Origin, profiles []*sketch.Profile) (CoincidentReading, bool, error) {
	return coincidentEdges(budget, tags, profiles, spanRule{partner: otherRecord})
}

// crossOperandEdges is CoincidentEdges for the crossing charge. An interface
// scene holds several records of one operand, such as a plate and the boss
// standing flush on its edge. A span two of them share has no partner in the
// other operand. It is skipped, and in no span of the reading, only where the
// two records hold one exact carrier over it (exactSpan): every point of the
// withdrawn wall is then on the wall the scene publishes, so whatever the
// other operand brings near the one, the charge reads against the other. Two
// records that agree only to a rounding can have the other operand's edge
// between them, which no published edge shows, so their window stays
// unresolved, as does one no record partners. Only the charge may read a scene
// so: a classification must take both records' sides from such a span.
func crossOperandEdges(budget *proofbound.WorkBudget, tags map[sketch.Entity]Origin, profiles []*sketch.Profile) (CoincidentReading, bool, error) {
	return coincidentEdges(budget, tags, profiles, spanRule{partner: otherOperand, ownRecords: true})
}

// spanRule says how a reading treats the windows of a losing entity.
type spanRule struct {
	// partner reports whether candidate's entity may partner losing's window.
	partner func(losing, candidate Origin) bool
	// openB skips a window of the second operand that has no partner.
	openB bool
	// ownRecords skips a window whose one partner is another record of the
	// losing entity's own operand, on one exact carrier with it.
	ownRecords bool
}

// otherOperand admits a partner of the other operand.
func otherOperand(losing, candidate Origin) bool { return losing.IsB != candidate.IsB }

// otherRecord admits a partner of any other record: the other operand, or
// another region of the same one.
func otherRecord(losing, candidate Origin) bool {
	return losing.IsB != candidate.IsB || losing.Region != candidate.Region
}

// coincidentEdges is CoincidentEdges under rule. It spends one step on every
// tagged entity even after one of them has left the reading unresolved, so the
// work spent does not depend on the map's order.
func coincidentEdges(budget *proofbound.WorkBudget, tags map[sketch.Entity]Origin, profiles []*sketch.Profile, rule spanRule) (CoincidentReading, bool, error) {
	frags := map[sketch.Entity][]lineFrag{}
	seen := map[edgeSpan]struct{}{}
	corners := lineCorners{}
	for _, p := range profiles {
		for _, loop := range append([][]sketch.BoundaryEdge{p.Outer}, p.Holes...) {
			for _, e := range loop {
				if err := budget.Step(); err != nil {
					return CoincidentReading{}, false, err
				}
				k := edgeSpan{entity: e.Entity, t0: e.TStart, t1: e.TEnd}
				_, dup := seen[k]
				if len(e.Polyline) < 2 {
					if dup {
						continue
					}
					return CoincidentReading{}, false, nil
				}
				first, last := e.Polyline[0], e.Polyline[len(e.Polyline)-1]
				if e.Reversed {
					first, last = last, first
				}
				f := lineFrag{t0: e.TStart, t1: e.TEnd, p0: first, p1: last}
				corners.read(e.Entity, f)
				if dup {
					continue
				}
				seen[k] = struct{}{}
				frags[e.Entity] = append(frags[e.Entity], f)
			}
		}
	}
	for _, fs := range frags {
		sort.Slice(fs, func(i, j int) bool { return fs[i].t0 < fs[j].t0 })
	}

	out := CoincidentReading{Edges: map[edgeSpan]Coincidence{}}
	// claim fails when one span is claimed by two losing entities, which
	// this reading does not cover; that holds whatever order the entities
	// are visited in.
	claim := func(edges []edgeSpan, c Coincidence) bool {
		for _, e := range edges {
			if _, taken := out.Edges[e]; taken {
				return false
			}
			out.Edges[e] = c
		}
		return true
	}
	// add records the span match found for ent's window.
	add := func(match spanMatch, span CoincidentSpan) bool {
		opposite := false
		if line, isLine := span.Losing.(*sketch.Line); isLine {
			partnerLine, isLine := match.partner.(*sketch.Line)
			if !isLine {
				return false
			}
			var ok bool
			if opposite, ok = linesOpposed(line, partnerLine); !ok {
				return false
			}
		}
		if !claim(match.edges, Coincidence{Partner: span.Losing, Opposite: opposite}) {
			return false
		}
		out.Spans = append(out.Spans, span)
		return true
	}
	// partnerAt finds the partner of ent's window between the vertices a and b
	// among the entities other admits, and the span the two share. A nil partner
	// is none; ok=false is spanPartner's.
	partnerAt := func(ent sketch.Entity, w window, a, b [2]float64, other func(losing, candidate Origin) bool) (spanMatch, CoincidentSpan, bool) {
		match, ok := spanPartner(tags, tags[ent], other, ent, frags, a, b)
		return match, CoincidentSpan{Named: match.partner, Losing: ent, A: a, B: b,
			LosingT: [2]float64{w.lo, w.hi}, NamedT: match.params}, ok
	}
	// statedPartner is partnerAt for a line's window at the vertices stated for
	// its corners. What that finds must be proven, or the window has no partner
	// this way either. It spends one step per tagged entity on the lookup.
	statedPartner := func(ent sketch.Entity, w window, other func(losing, candidate Origin) bool) (spanMatch, CoincidentSpan, bool, error) {
		a, b, moved := corners.ends(ent, w)
		if !moved {
			return spanMatch{}, CoincidentSpan{}, true, nil
		}
		if _, err := budget.StepN(uint64(len(tags))); err != nil {
			return spanMatch{}, CoincidentSpan{}, false, err
		}
		match, span, ok := partnerAt(ent, w, a, b, other)
		if !ok || match.partner == nil {
			return spanMatch{}, CoincidentSpan{}, ok, nil
		}
		proven, err := cornersProven(budget, tags, span)
		if err != nil || !proven {
			return spanMatch{}, CoincidentSpan{}, true, err
		}
		span.atCorners = true
		return match, span, true, nil
	}
	// open is the windows without a partner at their recorded corners.
	type openWindow struct {
		ent sketch.Entity
		w   window
	}
	var open []openWindow
	var failed error // cornersProven's, which ends the reading
	// read adds ent's spans, and reports whether the rest of ent can still be
	// accounted for by settle.
	read := func(ent sketch.Entity, origin Origin) bool {
		fs := frags[ent]
		if circle, ok := ent.(*sketch.Circle); ok && len(fs) == 0 {
			// Withdrawn whole: the other operand holds the same circle.
			partner, ok := sameCircle(tags, origin, rule.partner, frags, circle)
			if !ok {
				return false
			}
			if partner == nil {
				if rule.ownRecords {
					own, ok := sameCircle(tags, origin, otherRecord, frags, circle)
					return ok && own != nil // equal records, so one exact carrier
				}
				return rule.openB && origin.IsB
			}
			var edges []edgeSpan
			for _, f := range frags[partner] {
				edges = append(edges, edgeSpan{entity: partner, t0: f.t0, t1: f.t1})
			}
			if !claim(edges, Coincidence{Partner: ent}) {
				return false
			}
			out.Spans = append(out.Spans, CoincidentSpan{Named: partner, Losing: ent, Whole: true})
			return true
		}
		windows, ok := entityWindows(ent, fs)
		if !ok {
			return false
		}
		for _, w := range windows {
			match, span, ok := partnerAt(ent, w, w.pLo, w.pHi, rule.partner)
			if !ok {
				return false
			}
			if match.partner == nil {
				open = append(open, openWindow{ent: ent, w: w})
				continue
			}
			// Sketch may have found the partner at a cut it computed beside a line's own corner, where linesHold fails.
			if named, line := span.Named.(*sketch.Line); line {
				if losing, line := span.Losing.(*sketch.Line); line && !linesHold(named, losing, span.A, span.B) &&
					recordedLineSpan(named, losing, span) {
					span.atCorners, failed = cornersProven(budget, tags, span)
					if failed != nil {
						return false
					}
				}
			}
			if !add(match, span) {
				return false
			}
		}
		return true
	}
	// settle accounts for one window without a partner at its recorded corners.
	settle := func(ent sketch.Entity, w window) (bool, error) {
		match, span, ok, err := statedPartner(ent, w, rule.partner)
		switch {
		case err != nil || !ok:
			return false, err
		case match.partner != nil:
			return add(match, span), nil
		case rule.openB && tags[ent].IsB:
			return true, nil // perhaps a loose end no bounded cell uses
		case !rule.ownRecords:
			return false, nil
		}
		// Perhaps a wall of two records of one operand.
		match, span, ok = partnerAt(ent, w, w.pLo, w.pHi, otherRecord)
		if ok && match.partner == nil {
			match, span, ok, err = statedPartner(ent, w, otherRecord)
		}
		return err == nil && ok && match.partner != nil && exactSpan(span), err
	}
	resolved := true
	for ent, origin := range tags {
		if err := budget.Step(); err != nil {
			return CoincidentReading{}, false, err
		}
		resolved = resolved && read(ent, origin)
		if failed != nil {
			return CoincidentReading{}, false, failed
		}
	}
	if !resolved {
		return CoincidentReading{}, false, nil
	}
	// Every open window is settled, also after one that fails: the work spent
	// must not depend on the map's order.
	for _, o := range open {
		ok, err := settle(o.ent, o.w)
		if err != nil {
			return CoincidentReading{}, false, err
		}
		resolved = resolved && ok
	}
	if !resolved {
		return CoincidentReading{}, false, nil
	}
	return out, true, nil
}

// lineCorners is the vertex sketch publishes at each Point in which a published
// line ends, as far as the published edges state it. A cut states nothing about
// a Point. A Point stated at two different vertices is torn and has none.
type lineCorners map[*sketch.Point]lineCorner

type lineCorner struct {
	at   [2]float64
	torn bool
}

// read takes what the fragment f of ent states: the vertex of each Point in
// which the line reaches its own natural end.
func (c lineCorners) read(ent sketch.Entity, f lineFrag) {
	line, ok := ent.(*sketch.Line)
	if !ok {
		return
	}
	state := func(p *sketch.Point, at [2]float64) {
		old, ok := c[p]
		c[p] = lineCorner{at: at, torn: ok && (old.torn || old.at != at)}
	}
	if f.t0 == 0 {
		state(line.Start, f.p0)
	}
	if f.t1 == 1 {
		state(line.End, f.p1)
	}
}

// ends is the two ends of a line's window w with each of the line's own corners
// at its stated vertex. It reports false where that changes neither end, where
// both ends are one vertex, and for any other entity.
func (c lineCorners) ends(ent sketch.Entity, w window) (a, b [2]float64, moved bool) {
	line, ok := ent.(*sketch.Line)
	if !ok {
		return a, b, false
	}
	a, b = w.pLo, w.pHi
	if v, ok := c[line.Start]; ok && !v.torn && w.lo == 0 {
		a = v.at
	}
	if v, ok := c[line.End]; ok && !v.torn && w.hi == 1 {
		b = v.at
	}
	return a, b, a != b && (a != w.pLo || b != w.pHi)
}

// entityWindows is every parameter range of ent its sorted fragments fs do
// not cover, each with the vertex at both of its ends. Fragments of one
// entity meet at exactly equal parameters. A circle's window across its seam
// is read as one window. ok=false means a window end this reading cannot
// name a vertex for.
func entityWindows(ent sketch.Entity, fs []lineFrag) ([]window, bool) {
	var windows []window
	at := 0.0
	var atPoint [2]float64
	haveAt := false
	for _, f := range fs {
		if f.t0 > at {
			windows = append(windows, window{lo: at, hi: f.t0, pLo: atPoint, haveLo: haveAt, pHi: f.p0, haveHi: true})
		}
		if f.t1 > at {
			at, atPoint, haveAt = f.t1, f.p1, true
		}
	}
	if at < 1 {
		windows = append(windows, window{lo: at, hi: 1, pLo: atPoint, haveLo: haveAt})
	}
	if len(windows) == 0 {
		return nil, true
	}
	switch e := ent.(type) {
	case *sketch.Line:
		g := e.Geometry()
		return entityEnds(windows, [2]float64{g.Start.X, g.Start.Y}, [2]float64{g.End.X, g.End.Y})
	case *sketch.Arc:
		g := e.Geometry()
		return entityEnds(windows, [2]float64{g.Start.X, g.Start.Y}, [2]float64{g.End.X, g.End.Y})
	case *sketch.Circle:
		// The seam is a vertex only where a fragment ends there; a window
		// reaching it from either side continues across it.
		first, last := &windows[0], &windows[len(windows)-1]
		if !first.haveLo && !last.haveHi {
			if len(windows) == 1 {
				return nil, false // no fragment at all: read as a whole circle
			}
			first.pLo, first.haveLo = last.pLo, last.haveLo
			first.lo = last.lo - 1
			windows = windows[:len(windows)-1]
		}
		// A window ending at the seam from one side only takes its vertex
		// from the fragment meeting the seam from the other.
		for i := range windows {
			w := &windows[i]
			for _, f := range fs {
				if !w.haveLo && w.lo == 0 && f.t1 == 1 {
					w.pLo, w.haveLo = f.p1, true
				}
				if !w.haveHi && w.hi == 1 && f.t0 == 0 {
					w.pHi, w.haveHi = f.p0, true
				}
			}
			if !w.haveLo || !w.haveHi {
				return nil, false
			}
		}
		return windows, true
	}
	return nil, false // a free-form entity with a window: not read here
}

// entityEnds names an open entity's own endpoints at the windows reaching
// them.
func entityEnds(windows []window, start, end [2]float64) ([]window, bool) {
	for i := range windows {
		w := &windows[i]
		if !w.haveLo {
			if w.lo != 0 {
				return nil, false
			}
			w.pLo, w.haveLo = start, true
		}
		if !w.haveHi {
			if w.hi != 1 {
				return nil, false
			}
			w.pHi, w.haveHi = end, true
		}
	}
	return windows, true
}

// spanMatch is the entity that partners a window: its fragments over the
// window and its parameters at the window's two ends. A nil partner is none.
type spanMatch struct {
	partner sketch.Entity
	edges   []edgeSpan
	params  [2]float64
}

// spanPartner finds the one entity other admits for losing's origin, on the
// same kind of carrier as losing, with fragment ends exactly at both a and b,
// and returns its fragments between them, which must cover that range
// without a gap. On a line the span runs between the two parameters in
// either order; on an arc or a circle it runs counter-clockwise from a to b,
// as the losing entity's window does, across a circle's seam if it must.
// A nil partner with ok=true means no such entity, which coincidentEdges
// leaves unresolved for a closed operand; ok=false means two of them, or one
// whose fragments leave a gap.
func spanPartner(tags map[sketch.Entity]Origin, losingOrigin Origin, other func(losing, candidate Origin) bool, losing sketch.Entity, frags map[sketch.Entity][]lineFrag, a, b [2]float64) (spanMatch, bool) {
	_, losingLine := losing.(*sketch.Line)
	var match spanMatch
	for ent, origin := range tags {
		if !other(losingOrigin, origin) {
			continue
		}
		fs := frags[ent]
		tA, okA := fragParamAt(fs, a, false)
		tB, okB := fragParamAt(fs, b, true)
		if !okA || !okB {
			continue
		}
		var ranges [][2]float64
		switch ent.(type) {
		case *sketch.Line:
			if !losingLine {
				continue
			}
			ranges = [][2]float64{{min(tA, tB), max(tA, tB)}}
		case *sketch.Arc:
			if losingLine || tA >= tB {
				continue
			}
			ranges = [][2]float64{{tA, tB}}
		case *sketch.Circle:
			if losingLine {
				continue
			}
			if tA < tB {
				ranges = [][2]float64{{tA, tB}}
			} else {
				ranges = [][2]float64{{tA, 1}, {0, tB}}
			}
		default:
			continue
		}
		if match.partner != nil {
			return spanMatch{}, false
		}
		match.partner, match.params = ent, [2]float64{tA, tB}
		for _, r := range ranges {
			covered, ok := coveringFrags(ent, fs, r[0], r[1])
			if !ok {
				return spanMatch{}, false
			}
			match.edges = append(match.edges, covered...)
		}
	}
	return match, true
}

// coveringFrags returns ent's sorted fragments inside [lo, hi], which must
// cover it without a gap.
func coveringFrags(ent sketch.Entity, fs []lineFrag, lo, hi float64) ([]edgeSpan, bool) {
	if lo >= hi {
		return nil, false
	}
	var out []edgeSpan
	at := lo
	for _, f := range fs {
		if f.t0 < lo || f.t1 > hi {
			continue
		}
		if f.t0 != at {
			return nil, false
		}
		out = append(out, edgeSpan{entity: ent, t0: f.t0, t1: f.t1})
		at = f.t1
	}
	return out, at == hi
}

// fragParamAt is the parameter of the fragment end that sits exactly at p.
// A circle's seam point is both 0 and 1: asEnd picks 1 there, for the end of
// a counter-clockwise span, and 0 otherwise.
func fragParamAt(fs []lineFrag, p [2]float64, asEnd bool) (float64, bool) {
	found := false
	var t float64
	for _, f := range fs {
		for _, c := range []struct {
			t float64
			p [2]float64
		}{{f.t0, f.p0}, {f.t1, f.p1}} {
			if c.p != p {
				continue
			}
			if !found || (asEnd && c.t > t) || (!asEnd && c.t < t) {
				t, found = c.t, true
			}
		}
	}
	return t, found
}

// sameCircle finds the one circle other admits whose recorded centre and
// radius equal circle's bit for bit. partner=nil with ok=true means none;
// ok=false means two of them, or one whose fragments do not cover it whole.
func sameCircle(tags map[sketch.Entity]Origin, losingOrigin Origin, other func(losing, candidate Origin) bool, frags map[sketch.Entity][]lineFrag, circle *sketch.Circle) (sketch.Entity, bool) {
	g := circle.Geometry()
	var partner sketch.Entity
	for ent, origin := range tags {
		if !other(losingOrigin, origin) {
			continue
		}
		candidate, ok := ent.(*sketch.Circle)
		if !ok {
			continue
		}
		og := candidate.Geometry()
		if og.Center.X != g.Center.X || og.Center.Y != g.Center.Y || og.Radius != g.Radius {
			continue
		}
		if partner != nil {
			return nil, false
		}
		partner = ent
	}
	if partner == nil {
		return nil, true
	}
	_, ok := coveringFrags(partner, frags[partner], 0, 1)
	return partner, ok
}

// linesOpposed reports whether two lines' natural directions oppose, by the
// exact sign of their direction vectors' dot product over the held floats.
func linesOpposed(a, b *sketch.Line) (bool, bool) {
	ga, gb := a.Geometry(), b.Geometry()
	r, ok := floatRats(ga.Start.X, ga.Start.Y, ga.End.X, ga.End.Y, gb.Start.X, gb.Start.Y, gb.End.X, gb.End.Y)
	if !ok {
		return false, false
	}
	dax, day := new(big.Rat).Sub(r[2], r[0]), new(big.Rat).Sub(r[3], r[1])
	dbx, dby := new(big.Rat).Sub(r[6], r[4]), new(big.Rat).Sub(r[7], r[5])
	dot := new(big.Rat).Add(new(big.Rat).Mul(dax, dbx), new(big.Rat).Mul(day, dby))
	if dot.Sign() == 0 {
		return false, false
	}
	return dot.Sign() < 0, true
}

// OnBoundary reports whether every span edge appears in exactly one of the
// selected cells, so the merged result keeps it as boundary.
func (r CoincidentReading) OnBoundary(budget *proofbound.WorkBudget, selected []*sketch.Profile) (bool, error) {
	if len(r.Edges) == 0 {
		return true, nil
	}
	count := make(map[edgeSpan]int, len(r.Edges))
	for _, p := range selected {
		for _, loop := range append([][]sketch.BoundaryEdge{p.Outer}, p.Holes...) {
			for _, e := range loop {
				if err := budget.Step(); err != nil {
					return false, err
				}
				k := edgeSpan{entity: e.Entity, t0: e.TStart, t1: e.TEnd}
				if _, ok := r.Edges[k]; ok {
					count[k]++
				}
			}
		}
	}
	for k := range r.Edges {
		if count[k] != 1 {
			return false, nil
		}
	}
	return true, nil
}

// Gap is a proven upper bound on how far apart the two recorded entities of
// any span sit over it: sketch resolves entities that are the same carrier
// at round-off, so a result recording the span on the named entity differs
// from one recording it on the losing entity by at most this. Two lines'
// separation over a span is largest at its ends, and at each end it is at
// most the end vertex's distance from one line plus its distance from the
// other. A point of one circle sits from the other circle at most their
// centres' distance plus their radii's difference; an arc's radius is read
// at both of its recorded endpoints. Every square root rounds outward. Two
// walls drawn on one carrier have a zero gap.
func (r CoincidentReading) Gap() float64 {
	gap := 0.0
	for _, sp := range r.Spans {
		if _, isLine := sp.Named.(*sketch.Line); isLine {
			for _, p := range [][2]float64{sp.A, sp.B} {
				gap = max(gap, proofbound.AbsSumUpper(pointLineDistanceUpper(p, sp.Named), pointLineDistanceUpper(p, sp.Losing)))
			}
			continue
		}
		gap = max(gap, circleGapUpper(sp.Named, sp.Losing))
	}
	return gap
}

// OnLineCarrier reports whether p lies exactly on the line ent carries, in
// exact rational arithmetic over the held floats. Any other entity reads
// false. A caller uses it only to refuse.
func OnLineCarrier(p [2]float64, ent sketch.Entity) bool {
	return pointLineDistanceUpper(p, ent) == 0
}

// pointLineDistanceUpper bounds the distance from p to the line ent carries:
// |(p − S) × (E − S)| / |E − S|, exactly to the square root, which rounds up.
func pointLineDistanceUpper(p [2]float64, ent sketch.Entity) float64 {
	line, ok := ent.(*sketch.Line)
	if !ok {
		return math.Inf(1)
	}
	g := line.Geometry()
	if onLineByEquality(p, g) {
		return 0
	}
	r, ok := floatRats(p[0], p[1], g.Start.X, g.Start.Y, g.End.X, g.End.Y)
	if !ok {
		return math.Inf(1)
	}
	px, py := new(big.Rat).Sub(r[0], r[2]), new(big.Rat).Sub(r[1], r[3])
	dx, dy := new(big.Rat).Sub(r[4], r[2]), new(big.Rat).Sub(r[5], r[3])
	cross := new(big.Rat).Sub(new(big.Rat).Mul(px, dy), new(big.Rat).Mul(py, dx))
	if cross.Sign() == 0 {
		return 0
	}
	len2 := new(big.Rat).Add(new(big.Rat).Mul(dx, dx), new(big.Rat).Mul(dy, dy))
	if len2.Sign() == 0 {
		return math.Inf(1)
	}
	return proofbound.RatSqrtUp(new(big.Rat).Quo(new(big.Rat).Mul(cross, cross), len2))
}

// onLineByEquality reports that p lies on g's carrier where float equality
// alone proves it: p is one of g's ends, or g is parallel to an axis and p
// holds its coordinate on the other. Each makes the exact cross product zero,
// without the rationals. false proves nothing.
func onLineByEquality(p [2]float64, g *geom.Line) bool {
	s, e := [2]float64{g.Start.X, g.Start.Y}, [2]float64{g.End.X, g.End.Y}
	for _, v := range [6]float64{p[0], p[1], s[0], s[1], e[0], e[1]} {
		if !finiteFloat(v) {
			return false
		}
	}
	return p == s || p == e || s[0] == e[0] && p[0] == s[0] || s[1] == e[1] && p[1] == s[1]
}

// circleCarrier is a circular entity's centre and its squared radius as read
// at each recorded value that defines it (a circle's one radius, an arc's
// start and end points).
func circleCarrier(ent sketch.Entity) (cx, cy *big.Rat, r2 []*big.Rat, ok bool) {
	switch e := ent.(type) {
	case *sketch.Circle:
		g := e.Geometry()
		c, ok := floatRats(g.Center.X, g.Center.Y, g.Radius)
		if !ok {
			return nil, nil, nil, false
		}
		return c[0], c[1], []*big.Rat{new(big.Rat).Mul(c[2], c[2])}, true
	case *sketch.Arc:
		g := e.Geometry()
		c, ok := floatRats(g.Center.X, g.Center.Y, g.Start.X, g.Start.Y, g.End.X, g.End.Y)
		if !ok {
			return nil, nil, nil, false
		}
		sq := func(x, y *big.Rat) *big.Rat {
			dx, dy := new(big.Rat).Sub(x, c[0]), new(big.Rat).Sub(y, c[1])
			return new(big.Rat).Add(new(big.Rat).Mul(dx, dx), new(big.Rat).Mul(dy, dy))
		}
		return c[0], c[1], []*big.Rat{sq(c[2], c[3]), sq(c[4], c[5])}, true
	}
	return nil, nil, nil, false
}

// circleGapUpper bounds the largest distance from a point of one circular
// carrier to the other: |c1 − c2| + max |r1 − r2|, each radius difference
// bounded by the outward square roots of the squared radii.
func circleGapUpper(a, b sketch.Entity) float64 {
	ax, ay, ar, okA := circleCarrier(a)
	bx, by, br, okB := circleCarrier(b)
	if !okA || !okB {
		return math.Inf(1)
	}
	dx, dy := new(big.Rat).Sub(ax, bx), new(big.Rat).Sub(ay, by)
	centres := proofbound.RatSqrtUp(new(big.Rat).Add(new(big.Rat).Mul(dx, dx), new(big.Rat).Mul(dy, dy)))
	radii := 0.0
	for _, p := range ar {
		for _, q := range br {
			hi, lo := p, q
			if hi.Cmp(lo) < 0 {
				hi, lo = lo, hi
			}
			if hi.Cmp(lo) == 0 {
				continue
			}
			radii = max(radii, math.Nextafter(proofbound.RatSqrtUp(hi)-proofbound.RatSqrtDown(lo), math.Inf(1)))
		}
	}
	return proofbound.AbsSumUpper(centres, radii)
}

// floatRats is each value as an exact rational; ok=false on a non-finite one.
func floatRats(vals ...float64) ([]*big.Rat, bool) {
	out := make([]*big.Rat, len(vals))
	for i, v := range vals {
		if out[i] = proofarith.FloatRat(v); out[i] == nil {
			return nil, false
		}
	}
	return out, true
}
