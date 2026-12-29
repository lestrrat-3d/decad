package prismrecord

import (
	"math"
	"slices"
	"sync"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// Rounding is how far the float arithmetic of corner blends left the recorded outline from the exact blend. The
// recorded outline is the section the payload denotes, so no measurement and no gate reads this: it widens
// Face.NormalAt alone, and the next blend starts from it (agent-docs/evaluator-design.md §6).
//
// The table is worked out when it is first read, so a build pays nothing for it. A nil *Rounding states no rounding.
type Rounding struct {
	once sync.Once
	read func() *RoundingTable
	// table is what read answered, nil until Table ran. Everything a reader takes from a Rounding is in it, so the body
	// digest states it and leaves once and read out.
	table *RoundingTable
}

// NewRounding is the record whose table read works out. It may run on any goroutine, once.
func NewRounding(read func() *RoundingTable) *Rounding {
	return &Rounding{read: read}
}

// Table is what r states, worked out on the first call. It is read-only, and nil for a nil r.
func (r *Rounding) Table() *RoundingTable {
	if r == nil {
		return nil
	}
	r.once.Do(func() { r.table, r.read = r.read(), nil })
	return r.table
}

// RoundingTable is what a Rounding states. It names curves and not positions in a profile, so it holds for any section
// that keeps the curve. A curve that is met by chance only widens a bound.
type RoundingTable struct {
	// delta is the section displacement of the blend the entries were read for, which they already include.
	delta float64
	// walls holds, per line, how far the exact line's ends may be from its recorded Start and End, and per circular
	// carrier's centre, how far the exact centre may be. points holds the same for the junctions.
	walls  map[carrierName]float64
	points map[sectionrecord.Point2][]junction
	// slack is how far a curve that another frame recorded may be from the place walls names it at.
	slack float64
	// rest and restRate are charged to every curve: rest, and for a line restRate times its length on top. An operand
	// whose sweep runs in another direction leaves its largest entry here.
	rest, restRate float64
	// offsets says the section also holds offsets of its source's curves, which walls does not name.
	offsets bool
	// loopSection is the section a lateral carrier blend rewrote, and loopBound how far each point of its loops, closing
	// paths included, may lie from the matching point of the exact blend's (agent-docs/prism-boolean-design.md Part K,
	// Lemma H), with every entry of this table. Zero states no such bound.
	loopSection momentinput.Profile
	loopBound   float64
}

// NoteLoopBound states the pointwise bound of the loops of section.
func (r *RoundingTable) NoteLoopBound(section momentinput.Profile, bound float64) {
	r.loopSection, r.loopBound = section, bound
}

// LoopBound is the pointwise bound of section's loops. ok is false where r states none for that very section.
func (r *Rounding) LoopBound(budget *proofbound.WorkBudget, section momentinput.Profile) (float64, bool, error) {
	table := r.Table()
	if table == nil || !(table.loopBound > 0) || math.IsInf(table.loopBound, 0) {
		return 0, false, nil
	}
	same, err := momentinput.ExactProfileEqual(budget, table.loopSection, section)
	return table.loopBound, same && err == nil, err
}

// junction is the entry of a point where the curves a and b meet.
type junction struct {
	a, b  carrierName
	entry float64
}

// NewRoundingTable is an empty table for a section displaced by delta. A negative delta names none, so the entries
// always come on top of the section's own.
func NewRoundingTable(delta float64) *RoundingTable {
	return &RoundingTable{delta: delta, walls: map[carrierName]float64{}, points: map[sectionrecord.Point2][]junction{}}
}

// NoteWall adds the entry of a line or circular segment.
func (r *RoundingTable) NoteWall(segment sectionrecord.CurveSegment, entry float64) {
	if key, ok := carrierKey(segment); ok {
		r.walls[key] = math.Max(r.walls[key], entry)
	}
}

// NotePoint adds the entry of the junction of a and b at p. An entry of zero names the point as an exact one.
func (r *RoundingTable) NotePoint(p sectionrecord.Point2, a, b sectionrecord.CurveSegment, entry float64) {
	ka, _ := carrierKey(a)
	kb, _ := carrierKey(b)
	r.noteJunction(p, junction{a: ka, b: kb, entry: entry})
}

func (r *RoundingTable) noteJunction(p sectionrecord.Point2, j junction) {
	for i, held := range r.points[p] {
		if held.a == j.a && held.b == j.b {
			r.points[p][i].entry = math.Max(held.entry, j.entry)
			return
		}
	}
	r.points[p] = append(r.points[p], j)
}

// Wall is the entry for segment in a section displaced by delta. A line also takes the entry of every recorded line it
// shares a stretch with, and a circle that of every recorded centre at its own. total says it includes that
// displacement. Otherwise it comes on top.
func (r *Rounding) Wall(segment sectionrecord.CurveSegment, delta float64) (entry float64, total bool) {
	if r == nil {
		return 0, false
	}
	table := r.Table()
	key, ok := carrierKey(segment)
	if !ok {
		return table.rest, false
	}
	shared := table.shared(key, delta)
	rest := table.rest
	if key.line && table.restRate != 0 {
		rest = proofbound.AbsSumUpper(rest, proofbound.ProductUpper(table.restRate, key.length()*(1+0x1p-50)))
	}
	if e, ok := table.walls[key]; ok {
		return math.Max(math.Max(e, shared), rest), e > 0 && rest == 0 && delta != 0 && table.delta == delta
	}
	if table.offsets {
		rest = math.Max(rest, table.offsetEntry(segment, key))
	}
	return math.Max(rest, shared), false
}

// shared is the largest entry a curve takes over from the recorded curves it runs along. A Boolean may restate a line
// between other ends, and state a curve in another frame, so the name alone does not find it.
//
// The exact line is within e of both ends of the source line, which are a length S apart. At a point d past an end it is
// within e·(1 + 2d/S), so that is the entry at the ends of line. Line is at most S + 2d long, so the turn that lineTilt
// reads from this entry over that length is no smaller than the source line's own.
func (r *RoundingTable) shared(key carrierName, delta float64) float64 {
	out := 0.0
	for source, entry := range r.walls {
		if entry == 0 || source.line != key.line {
			continue
		}
		if !key.line {
			if r.slack > 0 && math.Hypot(source.a.U-key.a.U, source.a.V-key.a.V) <= r.slack+4*delta {
				out = math.Max(out, entry)
			}
			continue
		}
		past, ok := source.runsAlong(key, 4*delta+r.slack)
		if !ok {
			continue
		}
		if past > 0 {
			entry = reached(entry, past)
		}
		out = math.Max(out, entry)
	}
	return out
}

// reached is the entry of a line that runs past source lengths beyond a source line with entry.
func reached(entry, past float64) float64 {
	return proofbound.ProductUpper(entry, proofbound.AbsSumUpper(1, proofbound.ProductUpper(2, past)))
}

// offsetEntry is the entry of a curve that may be an offset of a source curve. The offset of a line is the exact line
// moved sideways, so it is as far off as the line is, and it overlaps the line it comes from in the direction of both.
// An arc round a source corner stands on the point where two exact curves meet, each within e there, and the arc's
// sweep is the angle between them. The offset of an arc keeps the centre, which shared finds.
func (r *RoundingTable) offsetEntry(segment sectionrecord.CurveSegment, key carrierName) float64 {
	out := 0.0
	if key.line {
		u, v, length := key.b.U-key.a.U, key.b.V-key.a.V, key.length()
		for source, entry := range r.walls {
			if entry == 0 || !source.line {
				continue
			}
			su, sv, sourceLength := source.b.U-source.a.U, source.b.V-source.a.V, source.length()
			if math.Abs(u*sv-v*su) <= 1e-6*length*sourceLength {
				out = math.Max(out, reached(entry, length/sourceLength*(1+0x1p-48)))
			}
		}
		return out
	}
	arc, ok := segment.(sectionrecord.ArcSeg)
	if !ok {
		return 0
	}
	for source, entry := range r.walls {
		if entry != 0 && (!source.line || source.passes(key.a, r.slack)) {
			out = math.Max(out, entry)
		}
	}
	for _, j := range r.points[key.a] {
		out = math.Max(out, j.entry)
	}
	if out == 0 {
		return 0
	}
	fromU, fromV := arc.Start.U-arc.Center.U, arc.Start.V-arc.Center.V
	toU, toV := arc.End.U-arc.Center.U, arc.End.V-arc.Center.V
	sine := math.Abs(fromU*toV-fromV*toU) / (math.Hypot(fromU, fromV) * math.Hypot(toU, toV)) * (1 - 1e-6)
	if !(sine > 1e-3) {
		return math.Inf(1)
	}
	return proofbound.DivUpper(proofbound.ProductUpper(4, out), sine)
}

// length is the length of line n.
func (n carrierName) length() float64 { return math.Hypot(n.b.U-n.a.U, n.b.V-n.a.V) }

// passes reports whether p is on line n between its ends, to a few roundings and slack.
func (n carrierName) passes(p sectionrecord.Point2, slack float64) bool {
	u, v, length := (n.b.U-n.a.U)/n.length(), (n.b.V-n.a.V)/n.length(), n.length()
	near := slack
	for _, c := range [6]float64{n.a.U, n.a.V, n.b.U, n.b.V, p.U, p.V} {
		near = math.Max(near, slack+0x1p-40*math.Abs(c))
	}
	along, off := (p.U-n.a.U)*u+(p.V-n.a.V)*v, (p.U-n.a.U)*v-(p.V-n.a.V)*u
	return math.Abs(off) <= near && along >= -near && along <= length+near
}

// runsAlong reports whether lines n and other share a stretch, and how far other reaches past the ends of n in lengths
// of n. Lines count as one when they are within a few roundings and slack of each other over that stretch. Two lines
// taken for one by chance only widen a bound.
func (n carrierName) runsAlong(other carrierName, slack float64) (float64, bool) {
	if n == other {
		return 0, true
	}
	a, b, c, d := n.a, n.b, other.a, other.b
	if math.Abs(b.V-a.V) > math.Abs(b.U-a.U) {
		// Read the lines along V, the axis n runs along more.
		for _, p := range []*sectionrecord.Point2{&a, &b, &c, &d} {
			p.U, p.V = p.V, p.U
		}
	}
	if b.U < a.U {
		a, b = b, a
	}
	if d.U < c.U {
		c, d = d, c
	}
	from, to := math.Max(a.U, c.U), math.Min(b.U, d.U)
	if !(from < to) {
		return 0, false
	}
	scale := 0.0
	for _, p := range [4]sectionrecord.Point2{a, b, c, d} {
		scale = math.Max(scale, math.Max(math.Abs(p.U), math.Abs(p.V)))
	}
	near := 0x1p-44*scale + slack
	height := func(p, q sectionrecord.Point2, u float64) float64 { return p.V + (q.V-p.V)*((u-p.U)/(q.U-p.U)) }
	for _, u := range [2]float64{from, to} {
		if math.Abs(height(a, b, u)-height(c, d, u)) > near {
			return 0, false
		}
	}
	past := math.Max(0, math.Max(a.U-c.U, d.U-b.U))
	return past / (b.U - a.U) * (1 + 0x1p-48), true
}

// Point is the entry of the junction of a and b at p, false when the record names no such point. A point the record
// names for other curves is no answer: the exact a and b may meet elsewhere.
func (r *Rounding) Point(p sectionrecord.Point2, a, b sectionrecord.CurveSegment) (float64, bool) {
	if r == nil {
		return 0, false
	}
	ka, _ := carrierKey(a)
	kb, _ := carrierKey(b)
	out, found := 0.0, false
	for _, j := range r.Table().points[p] {
		if j.a.carries(ka) && j.b.carries(kb) || j.a.carries(kb) && j.b.carries(ka) {
			out, found = math.Max(out, j.entry), true
		}
	}
	return out, found
}

// carries reports whether n and other name one line or one centre.
func (n carrierName) carries(other carrierName) bool {
	if n.line != other.line || !n.line {
		return n == other
	}
	_, ok := n.runsAlong(other, 0)
	return ok
}

// carrierName names a line by its two recorded ends, or a circle's centre by a alone.
type carrierName struct {
	a, b sectionrecord.Point2
	line bool
}

// carrierKey names the line or the centre segment runs on, false for another kind.
func carrierKey(segment sectionrecord.CurveSegment) (carrierName, bool) {
	switch s := segment.(type) {
	case sectionrecord.LineSeg:
		return lineName(s.Start, s.End), true
	case sectionrecord.ArcSeg:
		return carrierName{a: s.Center}, true
	case sectionrecord.CircleSeg:
		return carrierName{a: s.Center}, true
	}
	return carrierName{}, false
}

// lineName names the line between a and b, in either order.
func lineName(a, b sectionrecord.Point2) carrierName {
	if b.U < a.U || b.U == a.U && b.V < a.V {
		a, b = b, a
	}
	return carrierName{a: a, b: b, line: true}
}

// RoundingSource is a rounding record with the frame and placement its curves are recorded in. A section that holds a
// moved copy of the curves names the placement composed with the motion.
type RoundingSource struct {
	Rounded *Rounding
	Frame   r3.Frame
	Xform   r3.Transform
}

// JoinRounding is what a result recorded in frame under xform takes over from its operands, nil for nothing.
func JoinRounding(frame r3.Frame, xform r3.Transform, operands []RoundingSource) *Rounding {
	return joinRounding(frame, xform, operands, false)
}

// JoinOffsetRounding is JoinRounding for a result, such as a shell, that also holds offsets of the operands' curves.
func JoinOffsetRounding(frame r3.Frame, xform r3.Transform, operands []RoundingSource) *Rounding {
	return joinRounding(frame, xform, operands, true)
}

func joinRounding(frame r3.Frame, xform r3.Transform, operands []RoundingSource, offsets bool) *Rounding {
	operands = slices.DeleteFunc(slices.Clone(operands), func(op RoundingSource) bool { return op.Rounded == nil })
	if len(operands) == 0 {
		return nil
	}
	return NewRounding(func() *RoundingTable {
		out := joinTables(frame, xform, operands)
		out.offsets = out.offsets || offsets
		return out
	})
}

// Restated is r's own table with every entry on top of whatever displacement the section is given.
func (r *Rounding) Restated() *RoundingTable {
	if r == nil {
		return NewRoundingTable(-1)
	}
	return joinTables(r3.Frame{}, r3.Transform{}, []RoundingSource{{Rounded: r}})
}

func joinTables(frame r3.Frame, xform r3.Transform, operands []RoundingSource) *RoundingTable {
	out := NewRoundingTable(-1)
	for _, op := range operands {
		table := op.Rounded.Table()
		out.offsets = out.offsets || table.offsets
		out.rest, out.restRate = math.Max(out.rest, table.rest), math.Max(out.restRate, table.restRate)
		if op.Frame == frame && op.Xform == xform {
			out.slack = math.Max(out.slack, table.slack)
			for key, entry := range table.walls {
				out.walls[key] = math.Max(out.walls[key], entry)
			}
			for p, junctions := range table.points {
				for _, j := range junctions {
					out.noteJunction(p, j)
				}
			}
			continue
		}
		to, ok := newSectionMap(op, frame, xform)
		if !ok {
			for key, entry := range table.walls {
				out.rest = math.Max(out.rest, entry)
				if key.line && entry != 0 {
					out.restRate = math.Max(out.restRate, proofbound.DivUpper(proofbound.ProductUpper(2, entry), key.length()*(1-0x1p-50)))
				}
			}
			continue
		}
		for key, entry := range table.walls {
			// An exact curve needs no name here, and the junctions are where the result's own frame states them.
			if entry == 0 {
				continue
			}
			moved := carrierName{a: to.point(key.a), line: key.line}
			if key.line {
				moved = lineName(moved.a, to.point(key.b))
			}
			if to.slack+table.slack > out.slack {
				out.slack = to.slack + table.slack
			}
			out.walls[moved] = math.Max(out.walls[moved], entry)
		}
	}
	return out
}

// sectionMap restates the points of one section plane in another whose sweep runs along the same line. slack covers its
// own rounding and that of the map a Boolean restates the curve with.
type sectionMap struct {
	from, to  r3.Frame
	out, back r3.Transform
	scale     float64
	slack     float64
}

func newSectionMap(from RoundingSource, frame r3.Frame, xform r3.Transform) (*sectionMap, bool) {
	if !from.Xform.IsValid() || !xform.IsValid() || !from.Frame.IsValid() || !frame.IsValid() {
		return nil, false
	}
	back, err := xform.Inverse()
	if err != nil {
		return nil, false
	}
	if from.Xform.ApplyDir(from.Frame.N()).Cross(xform.ApplyDir(frame.N())).Len() > 0x1p-40 {
		return nil, false
	}
	m := &sectionMap{from: from.Frame, to: frame, out: from.Xform, back: back}
	for _, v := range [4]r3.Vec{from.Frame.Origin(), frame.Origin(), from.Xform.Translation(), xform.Translation()} {
		m.scale += v.Len()
	}
	m.slack = 0x1p-40 * m.scale
	return m, true
}

// point is the image of p, whose rounding slack covers from then on.
func (m *sectionMap) point(p sectionrecord.Point2) sectionrecord.Point2 {
	m.slack = math.Max(m.slack, 0x1p-40*(m.scale+math.Hypot(p.U, p.V)))
	at := m.to.ToLocal(m.back.Apply(m.out.Apply(m.from.ToWorldUV(p.U, p.V))))
	return sectionrecord.Point2{U: at.X, V: at.Y}
}

// CarryRounding gives every wall of body what its curve takes over from operands. A wall reads the curves of its own
// frame. offsets says body also holds offsets of the operands' curves.
func CarryRounding(body *topo.Body, operands []RoundingSource, offsets bool) {
	var joined []RoundingSource
	for _, f := range topobuild.Faces(body) {
		wall, ok := f.NormalRecord.Record().(*WallRecord)
		if !ok {
			continue
		}
		view := &wall.lift.view
		at := slices.IndexFunc(joined, func(s RoundingSource) bool { return s.Frame == view.Frame && s.Xform == view.Xform })
		if at < 0 {
			at = len(joined)
			joined = append(joined, RoundingSource{Rounded: joinRounding(view.Frame, view.Xform, operands, offsets), Frame: view.Frame, Xform: view.Xform})
		}
		view.Rounded = joined[at].Rounded
	}
}

// widened is a displacement of a stated curve with the extra a rounding record adds.
func widened(entry, extra float64) float64 {
	if extra == 0 {
		return entry
	}
	return proofbound.AbsSumUpper(entry, extra)
}
