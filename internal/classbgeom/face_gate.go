package classbgeom

import (
	"context"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// FaceRecord is a face's section and levels in its own signed reference axes.
type FaceRecord struct {
	Region           *momentinput.Profile
	Wall             sectionrecord.CurveSegment
	Z0, Z1           float64
	Z0Delta, Z1Delta float64
	Denoted          prismplacement.LevelDenotation // breprecord.Face.Denoted
	Outward          bool
	Axis             [3]int
	Sign             [3]float64
	// Brep says the face is one of a brep record, whose rounded corners near
	// reads by their own quarter.
	Brep bool
	// Open says that the tool's section is proven strictly inside one hole of this
	// planar face (Pair.markOpenings).
	Open bool
}

// ToolRecord is the admitted prism's section and sweep in reference axes.
type ToolRecord struct {
	Profile          momentinput.Profile
	Z0, Z1           float64
	Z0Delta, Z1Delta float64
	// Z0Denoted and Z1Denoted are the exact levels of displaced ends, where the
	// prism states them.
	Z0Denoted, Z1Denoted prismplacement.LevelDenotation
	Axis                 [3]int
	Sign                 [3]float64
	// ByCircle reads a round wall or a round loop along the sweep by its circle
	// (clearOf), so a tool inside the wall of a round boss does not meet it.
	ByCircle bool
	// Margin is how far a recorded point of the target may lie from the one it
	// denotes (Pair.margin). Every reading by circle keeps that much more room.
	Margin float64
}

func (f FaceRecord) box() (Box3, error) {
	segs := []sectionrecord.CurveSegment{f.Wall}
	if f.Region != nil {
		segs = f.Region.Outer.Segments
	}
	return FaceBox(segs, f.Z0, f.Z1, f.Z0Delta, f.Z1Delta, f.Axis, f.Sign)
}

// near is box for asking whether the face meets the tool's tube. An arc wall of
// a brep record that stays in one quarter of its circle takes that quarter's
// square in place of the whole circle's, so a rounded corner does not reach back
// over its neighbours, nor over a round tool beside it. The face passes into the
// result as it is, or as a face across the sweep, and nothing extends its arc.
// A prism keeps the whole circle, and with it the reach that builds the pair:
// the crossing reach cuts its round walls.
func (f FaceRecord) near() (Box3, error) {
	arc, ok := f.Wall.(sectionrecord.ArcSeg)
	if !f.Brep || !ok {
		return f.box()
	}
	whole, err := SegmentBox(arc)
	if err != nil {
		return Box3{}, err
	}
	rat := proofarith.FloatRat
	return Place(quarterBox(arc, whole), new(big.Rat).Sub(rat(f.Z0), rat(f.Z0Delta)),
		new(big.Rat).Add(rat(f.Z1), rat(f.Z1Delta)), f.Axis, f.Sign), nil
}

// reach is the tool's interval with each end moved outwards by its displacement.
func (t ToolRecord) reach() (lo, hi *big.Rat) {
	rat := proofarith.FloatRat
	for i, end := range [2][2]float64{{t.Z0, t.Z0Delta}, {t.Z1, t.Z1Delta}} {
		low, high := new(big.Rat).Sub(rat(end[0]), rat(end[1])), new(big.Rat).Add(rat(end[0]), rat(end[1]))
		if i == 0 || low.Cmp(lo) < 0 {
			lo = low
		}
		if i == 0 || high.Cmp(hi) > 0 {
			hi = high
		}
	}
	return lo, hi
}

// tube is the outward box of the tool's section swept over its reach.
func (t ToolRecord) tube() (Box3, error) {
	var section Box2
	for i, seg := range t.Profile.Outer.Segments {
		b, err := SegmentBox(seg)
		if err != nil {
			return Box3{}, err
		}
		if i == 0 {
			section = b
			continue
		}
		section = Union(section, b)
	}
	lo, hi := t.reach()
	return Place(section, lo, hi, t.Axis, t.Sign), nil
}

func (f FaceRecord) loops() []sectionrecord.LoopRecord {
	if f.Region != nil {
		return append([]sectionrecord.LoopRecord{f.Region.Outer}, f.Region.Holes...)
	}
	return []sectionrecord.LoopRecord{{Segments: []sectionrecord.CurveSegment{f.Wall}}}
}

// NaturalPair checks that every segment uses its natural recorded range.
func NaturalPair(faces []FaceRecord, tool momentinput.Profile) bool {
	if !NaturalRecord(append([]sectionrecord.LoopRecord{tool.Outer}, tool.Holes...)) {
		return false
	}
	for _, f := range faces {
		if !NaturalRecord(f.loops()) {
			return false
		}
	}
	return true
}

// AxisAlignedPair checks that every straight wall follows a local coordinate axis.
func AxisAlignedPair(faces []FaceRecord, tool momentinput.Profile) bool {
	if !AxisAligned(append([]sectionrecord.LoopRecord{tool.Outer}, tool.Holes...)) {
		return false
	}
	for _, f := range faces {
		if !AxisAligned(f.loops()) {
			return false
		}
	}
	return true
}

// slantedApart is B6 for a pair with lines along no reference axis, in the pass that
// reads round walls by their circle (ToolRecord.ByCircle). A slanted wall of the tool is
// taken as it is: the reaches copy its section onto each face it pierces and compute no
// point. A slanted wall of the target must have its box strictly apart from the tool's
// tube, both grown by their levels' displacements, so no wall of the tool meets it and it
// passes into the result as it is. A planar face may have slanted edges: sketch reads
// the one the tool stands on, and any other is held clear by the reaches.
func slantedApart(ctx context.Context, faces []FaceRecord, tool ToolRecord, allowSlantedTool bool) (bool, error) {
	if !tool.ByCircle {
		return false, nil
	}
	var budget *proofbound.WorkBudget
	if !AxisAligned([]sectionrecord.LoopRecord{tool.Profile.Outer}) {
		if !allowSlantedTool {
			return false, nil
		}
		budget = proofbound.NewWorkBudget(ctx)
	}
	tube, err := tool.tube()
	if err != nil {
		return false, err
	}
	for _, f := range faces {
		if f.Region != nil || AxisAligned(f.loops()) {
			continue
		}
		wall, err := f.box()
		if err != nil || !wall.Apart(tube) {
			return false, err
		}
		if budget != nil && f.Axis[2] == tool.Axis[2] {
			if shared, err := sharesSlantedPlane(budget, f, tool); err != nil || shared {
				return false, err
			}
		}
	}
	return true, nil
}

// sharesSlantedPlane checks the planes RecordPlanes omits. Parallel sweep axes
// leave a signed permutation between the two sections at the reference origin.
func sharesSlantedPlane(budget *proofbound.WorkBudget, f FaceRecord, tool ToolRecord) (bool, error) {
	wall, ok := f.Wall.(sectionrecord.LineSeg)
	if !ok {
		return false, nil
	}
	onWall := func(p sectionrecord.Point2) bool {
		var ref [3]float64
		ref[tool.Axis[0]], ref[tool.Axis[1]] = tool.Sign[0]*p.U, tool.Sign[1]*p.V
		return proofarith.Orient2Sign(wall.Start.U, wall.Start.V, wall.End.U, wall.End.V,
			f.Sign[0]*ref[f.Axis[0]], f.Sign[1]*ref[f.Axis[1]]) == 0
	}
	for _, seg := range tool.Profile.Outer.Segments {
		if err := budget.Step(); err != nil {
			return false, err
		}
		line, ok := seg.(sectionrecord.LineSeg)
		if !ok || line.Start.U == line.End.U || line.Start.V == line.End.V {
			continue
		}
		if onWall(line.Start) && onWall(line.End) {
			return true, nil
		}
	}
	return false, nil
}

// CurvedApart is B7: each curved wall pair has outward boxes separated on an
// axis, the target's by FaceRecord.near, or the target's wall clears the tool by
// its circle (clearOf). quarter says that some pair is apart only by near, its
// whole circle's box meeting the tool's. widen is a displacement every face and
// the tool may carry beyond their records: both boxes of a pair grow by it on
// every side before the comparison, and no wall is read by its circle unless
// ToolRecord.Margin covers it. Class B's own boolean passes the target's own
// displacement.
func CurvedApart(ctx context.Context, faces []FaceRecord, tool ToolRecord, widen float64) (quarter, ok bool, err error) {
	grow := proofarith.FloatRat(widen)
	var ys []Box3
	lz, hz := tool.reach()
	for _, seg := range tool.Profile.Outer.Segments {
		if _, line := seg.(sectionrecord.LineSeg); line {
			continue
		}
		b, err := SegmentBox(seg)
		if err != nil {
			return false, false, err
		}
		ys = append(ys, Place(b, lz, hz, tool.Axis, tool.Sign).Widened(grow))
	}
	meets := func(b Box3) bool {
		b = b.Widened(grow)
		return slices.ContainsFunc(ys, func(y Box3) bool { return !b.Apart(y) })
	}
	for _, f := range faces {
		if err := ctx.Err(); err != nil {
			return false, false, err
		}
		if f.Region != nil {
			continue
		}
		if _, line := f.Wall.(sectionrecord.LineSeg); line {
			continue
		}
		whole, err := f.box()
		if err != nil {
			return false, false, err
		}
		if !meets(whole) {
			continue
		}
		if widen <= tool.Margin {
			if apart, err := tool.clearOf(f); err != nil {
				return false, false, err
			} else if apart {
				continue
			}
		}
		near, err := f.near()
		if err != nil || meets(near) {
			return false, false, err
		}
		quarter = true
	}
	return quarter, true, nil
}

// CoplanarFaces is B8 with its flush lift (agent-docs/prism-boolean-design.md Part G
// §3 "Flush cap contact"). It compares every target cap and wall plane with
// every tool cap and wall plane by exact equality of their recorded axis and
// level. ok is false when a target plane is a tool wall's plane, and, with
// allowFlush false, when a target plane is a tool cap's plane: B8 itself.
// With allowFlush true a target plane may be a tool cap's plane, and flush
// names each tool cap (Z0, Z1) that is. A shared plane admits nothing by
// itself: FlushReach still has to find every face the tool meets at a marked
// cap's level.
//
// With allowFlush true a target plane may also be a tool wall's plane where the
// face's box is strictly apart from the tool's tube, and farWall reports it.
// The boxes meet in the shared plane's own axis, so the gap runs along the
// plane: the face and the wall share the plane and no point of it. The
// through, flush and walk reaches read only faces that meet the tube.
func CoplanarFaces(ctx context.Context, faces []FaceRecord, tool ToolRecord, allowFlush bool) (flush [2]bool, farWall, ok bool, err error) {
	var xs []Plane
	var of []int
	for i, f := range faces {
		if f.Region != nil {
			xs = append(xs, Plane{Axis: f.Axis[2], Level: proofarith.FloatRat(f.Sign[2]*f.Z0 + 0)})
		} else {
			xs = append(xs, RecordPlanes(f.loops(), f.Axis, f.Sign)...)
		}
		for len(of) < len(xs) {
			of = append(of, i)
		}
	}
	walls := RecordPlanes(append([]sectionrecord.LoopRecord{tool.Profile.Outer}, tool.Profile.Holes...),
		tool.Axis, tool.Sign)
	caps := [2]Plane{
		{Axis: tool.Axis[2], Level: proofarith.FloatRat(tool.Sign[2]*tool.Z0 + 0)},
		{Axis: tool.Axis[2], Level: proofarith.FloatRat(tool.Sign[2]*tool.Z1 + 0)},
	}
	same := func(a, b Plane) bool { return a.Axis == b.Axis && a.Level.Cmp(b.Level) == 0 }
	for i, a := range xs {
		if err := ctx.Err(); err != nil {
			return [2]bool{}, false, false, err
		}
		for _, b := range walls {
			if !same(a, b) {
				continue
			}
			if !allowFlush {
				return [2]bool{}, false, false, nil
			}
			tube, err := tool.tube()
			if err != nil {
				return [2]bool{}, false, false, err
			}
			face, err := faces[of[i]].near()
			if err != nil || !face.Apart(tube) {
				return [2]bool{}, false, false, err
			}
			farWall = true
		}
		for k, b := range caps {
			if same(a, b) {
				flush[k] = true
			}
		}
	}
	if !allowFlush && (flush[0] || flush[1]) {
		return [2]bool{}, false, false, nil
	}
	return flush, farWall, true, nil
}
