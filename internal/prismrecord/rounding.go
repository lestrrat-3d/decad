package prismrecord

import (
	"math"
	"slices"
	"sync"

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
	points map[sectionrecord.Point2]float64
	// rest is charged to every curve walls does not name. An operand recorded in another frame leaves its largest
	// entry here, since its curves were restated.
	rest float64
}

// NewRoundingTable is an empty table for a section displaced by delta. A negative delta names none, so the entries
// always come on top of the section's own.
func NewRoundingTable(delta float64) *RoundingTable {
	return &RoundingTable{delta: delta, walls: map[carrierName]float64{}, points: map[sectionrecord.Point2]float64{}}
}

// NoteWall adds the entry of a line or circular segment.
func (r *RoundingTable) NoteWall(segment sectionrecord.CurveSegment, entry float64) {
	if key, ok := carrierKey(segment); ok {
		r.walls[key] = math.Max(r.walls[key], entry)
	}
}

// NotePoint adds the entry of a junction. An entry of zero names the point as an exact one.
func (r *RoundingTable) NotePoint(p sectionrecord.Point2, entry float64) {
	r.points[p] = math.Max(r.points[p], entry)
}

// Wall is the entry for segment in a section displaced by delta. A line also takes the entry of every recorded line it
// shares a stretch with. total says it includes that displacement. Otherwise it comes on top.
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
	if e, ok := table.walls[key]; ok {
		return math.Max(e, shared), e > 0 && delta != 0 && table.delta == delta
	}
	return math.Max(table.rest, shared), false
}

// shared is the largest entry line takes over from the recorded lines it runs along, zero for a circle's centre. A
// Boolean may restate a line between other ends, so the name alone does not find it.
//
// The exact line is within e of both ends of the source line, which are a length S apart. At a point d past an end it is
// within e·(1 + 2d/S), so that is the entry at the ends of line. Line is at most S + 2d long, so the turn that lineTilt
// reads from this entry over that length is no smaller than the source line's own.
func (r *RoundingTable) shared(line carrierName, delta float64) float64 {
	out := 0.0
	if !line.line {
		return out
	}
	for source, entry := range r.walls {
		if entry == 0 || !source.line {
			continue
		}
		past, ok := source.runsAlong(line, delta)
		if !ok {
			continue
		}
		if past > 0 {
			entry = proofbound.ProductUpper(entry, proofbound.AbsSumUpper(1, proofbound.ProductUpper(2, past)))
		}
		out = math.Max(out, entry)
	}
	return out
}

// runsAlong reports whether lines n and other share a stretch, and how far other reaches past the ends of n in lengths
// of n. Lines count as one when they are within a few roundings and the displacement delta of each other over that
// stretch. Two lines taken for one by chance only widen a bound.
func (n carrierName) runsAlong(other carrierName, delta float64) (float64, bool) {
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
	near := 0x1p-44*scale + 4*delta
	height := func(p, q sectionrecord.Point2, u float64) float64 { return p.V + (q.V-p.V)*((u-p.U)/(q.U-p.U)) }
	for _, u := range [2]float64{from, to} {
		if math.Abs(height(a, b, u)-height(c, d, u)) > near {
			return 0, false
		}
	}
	past := math.Max(0, math.Max(a.U-c.U, d.U-b.U))
	return past / (b.U - a.U) * (1 + 0x1p-48), true
}

// Point is the entry of the junction at p, false when the record names no such point.
func (r *Rounding) Point(p sectionrecord.Point2) (float64, bool) {
	if r == nil {
		return 0, false
	}
	e, ok := r.Table().points[p]
	return e, ok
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
		a, b := s.Start, s.End
		if b.U < a.U || b.U == a.U && b.V < a.V {
			a, b = b, a
		}
		return carrierName{a: a, b: b, line: true}, true
	case sectionrecord.ArcSeg:
		return carrierName{a: s.Center}, true
	case sectionrecord.CircleSeg:
		return carrierName{a: s.Center}, true
	}
	return carrierName{}, false
}

// RoundingSource is a rounding record with the frame and placement its curves are recorded in.
type RoundingSource struct {
	Rounded *Rounding
	Frame   r3.Frame
	Xform   r3.Transform
}

// JoinRounding is what a result recorded in frame under xform takes over from its operands, nil for nothing.
func JoinRounding(frame r3.Frame, xform r3.Transform, operands []RoundingSource) *Rounding {
	operands = slices.DeleteFunc(slices.Clone(operands), func(op RoundingSource) bool { return op.Rounded == nil })
	if len(operands) == 0 {
		return nil
	}
	return NewRounding(func() *RoundingTable { return joinTables(frame, xform, operands) })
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
		out.rest = math.Max(out.rest, table.rest)
		same := op.Frame == frame && op.Xform == xform
		for key, entry := range table.walls {
			if same {
				out.walls[key] = math.Max(out.walls[key], entry)
				continue
			}
			out.rest = math.Max(out.rest, entry)
		}
		for p, entry := range table.points {
			if same {
				out.NotePoint(p, entry)
			}
		}
	}
	return out
}

// CarryRounding gives every wall of body, which a Boolean just built, what its curve takes over from operands. A wall
// reads the curves of its own frame.
func CarryRounding(body *topo.Body, operands []RoundingSource) {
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
			joined = append(joined, RoundingSource{Rounded: JoinRounding(view.Frame, view.Xform, operands), Frame: view.Frame, Xform: view.Xform})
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
