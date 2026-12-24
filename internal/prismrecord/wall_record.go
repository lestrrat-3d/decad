package prismrecord

import (
	"math"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/surfacenormal"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// widestTurn is the charge that bounds nothing: no two unit vectors are farther apart.
const widestTurn = 2

// WallRecord is the topo.NormalRecord of a side wall: the recorded segments the wall covers, the lift that carries them to
// the world, how far the section they belong to may be from the one it denotes, and the tag the wall was given.
// agent-docs/evaluator-design.md §6 states the bound.
type WallRecord struct {
	lift     *WallLift
	segments []sectionrecord.CurveSegment
	picked   []int
	tag      surfacegeom.Surface
	// entries holds the carrier record's entry of each of segments (prism-boolean Part K §3, CR2), nil without one. A
	// negative entry states nothing.
	entries []float64
}

// WallLift is the part of a WallRecord every wall of one loop shares.
type WallLift struct {
	view Payload
}

// NewWallLift is the lift of pp's walls. It keeps pp's listing of loops with exact carriers, whose walls the section
// displacement does not move.
func (pp Payload) NewWallLift() *WallLift {
	return &WallLift{view: Payload{Frame: pp.Frame, Xform: pp.Xform, SectionDelta: pp.SectionDelta,
		ExactCarriers: pp.ExactCarriers, Rounded: pp.Rounded}}
}

// Record is the record of a wall that covers the picked segments and carries tag, nil for a tag whose normal
// Face.NormalAt does not read from a line or a circle. entries is nil, or states for each of segments how far its denoted
// carrier is from the recorded one.
func (l *WallLift) Record(tag surfacegeom.Surface, segments []sectionrecord.CurveSegment, picked []int, entries []float64) topo.NormalRecord {
	switch tag.(type) {
	case surfacegeom.Plane, surfacegeom.Cylinder:
		return &WallRecord{lift: l, segments: segments, picked: picked, tag: tag, entries: entries}
	}
	return nil
}

// Charge is the widest charge of the segments the wall covers.
func (r *WallRecord) Charge() topo.NormalCharge {
	var out topo.NormalCharge
	view := r.lift.view
	view.Profile.Outer.Segments = r.segments
	exact, err := view.CarrierExact(nil, 0)
	if err != nil {
		return topo.NormalCharge{Turn: widestTurn}
	}
	for _, i := range r.picked {
		entry, stated := 0.0, exact
		if !stated && i < len(r.entries) {
			entry, stated = r.entries[i], r.entries[i] >= 0
		}
		view := view
		extra, total := view.Rounded.Wall(r.segments[i], view.SectionDelta)
		if total {
			view.SectionDelta, entry, stated, extra = 0, extra, true, 0
		}
		var c topo.NormalCharge
		switch tag := r.tag.(type) {
		case surfacegeom.Plane:
			c = view.planeCharge(tag, i, entry, stated, extra)
		case surfacegeom.Cylinder:
			c = view.cylinderCharge(tag, i, entry, stated, extra)
		}
		if !(c.Turn < widestTurn) || !(c.Offset >= 0) || math.IsInf(c.Offset, 0) {
			return topo.NormalCharge{Turn: widestTurn}
		}
		out = out.Widen(c)
	}
	return out
}

// leaningRecord is the topo.NormalRecord of a wall that leans in or out from a recorded curve, such as a draft's.
type leaningRecord struct {
	view    Payload
	segment sectionrecord.CurveSegment
}

// NewLeaningRecord is the record of a wall that rises from segment at a fixed angle to the sweep, with what rounded adds
// to segment. The angle holds, so a flat wall turns about the sweep by as much as its line does, and a cone or a
// cylinder moves with its circle's centre. The charge covers that alone.
func (pp Payload) NewLeaningRecord(rounded *Rounding, segment sectionrecord.CurveSegment) topo.NormalRecord {
	return leaningRecord{view: Payload{Frame: pp.Frame, Xform: pp.Xform, Rounded: rounded}, segment: segment}
}

// Charge is how far the exact curve may turn or move the wall.
func (r leaningRecord) Charge() topo.NormalCharge {
	extra, _ := r.view.Rounded.Wall(r.segment, 0)
	if line, ok := r.segment.(sectionrecord.LineSeg); ok {
		return topo.NormalCharge{Turn: r.view.lineTilt(line, 0, true, extra)}
	}
	return topo.NormalCharge{Offset: proofbound.ProductUpper(r.view.LiftFactor(), extra)}
}

// noteEntries gives each wall of body, whose payload pp is, the entries pp's carrier record states for its loop. A segment
// the record holds otherwise than the wall does keeps the section displacement.
func (pp Payload) noteEntries(body *topo.Body) {
	loops := carrierLoops(pp.Carriers.Profile)
	entries := make([][]float64, len(loops))
	for _, f := range topobuild.Faces(body) {
		token, ok := f.PrismConstruction()
		record, isWall := f.NormalRecord.Record().(*WallRecord)
		if !ok || !isWall {
			continue
		}
		_, loop, _ := token.Place()
		if loop >= len(loops) || loop >= len(pp.Carriers.Segment) ||
			len(pp.Carriers.Segment[loop]) != len(record.segments) || len(loops[loop].Segments) != len(record.segments) {
			continue
		}
		if entries[loop] == nil {
			entries[loop] = make([]float64, len(record.segments))
			for i, entry := range pp.Carriers.Segment[loop] {
				entries[loop][i] = -1
				if sameCarrier(record.segments[i], loops[loop].Segments[i]) {
					entries[loop][i] = entry
				}
			}
		}
		record.entries = entries[loop]
	}
}

// sameCarrier reports whether a and b are one and the same line, arc or circle record.
func sameCarrier(a, b sectionrecord.CurveSegment) bool {
	switch a.(type) {
	case sectionrecord.LineSeg, sectionrecord.ArcSeg, sectionrecord.CircleSeg:
		return a == b
	}
	return false
}

// planeCharge compares tag with the wall of segment i. The recorded line gives the exact direction, and lineTilt how far
// the denoted line may turn from it.
func (pp Payload) planeCharge(tag surfacegeom.Plane, i int, entry float64, stated bool, extra float64) topo.NormalCharge {
	line, ok := pp.recordedLine(0, i)
	dir, exact := pp.recordedNormal(topo.PrismFaceWall, 0, i)
	if !ok || !exact {
		return topo.NormalCharge{Turn: widestTurn}
	}
	allow, status := surfacenormal.DirectionAllow(dir, tag.Frame.N())
	if status != surfacenormal.Proven {
		return topo.NormalCharge{Turn: widestTurn}
	}
	return topo.NormalCharge{Turn: upperSum(allow, pp.lineTilt(line, entry, stated, extra))}
}

// cylinderCharge compares tag with the wall of circular segment i. Three parts add up: the recorded centre's exact image
// is some distance off the tag's axis, the denoted centre is within centreShift of the recorded one, and the exact image
// of the sweep direction turns from the tag's axis by t.
//
// Write v = p - origin. The radial vector is the part of v across the axis, and two unit axes t apart give two such parts
// at most t(2+t)|v| apart.
//
// The held lift is Q·H, a rotation after a stretch. The squares of H's stretches lie within e of 1, with 1 + e the
// LiftFactor. So the image of the circle is not quite round: with n the unturned unit normal and a the sweep, its normal
// is along w = H⁻¹n, and the part of v across the image axis is along the part w' of Hn across Ha. Both are across Ha, and
// w·w' = n·n = 1. Along the unit vector s across Ha and w, w' has the part (H - H⁻¹)n·s. The angle's tangent is that part
// times |w|, at most e/√(1-e) times 1/√(1-e), and e/(1-e) bounds the distance between the two unit normals.
func (pp Payload) cylinderCharge(tag surfacegeom.Cylinder, i int, entry float64, stated bool, extra float64) topo.NormalCharge {
	none := topo.NormalCharge{Turn: widestTurn}
	centre, shift, ok := pp.centreShift(i, entry, stated)
	lift := pp.LiftFactor()
	if !ok || !(lift <= 1.1) || !proofbound.FiniteVec(tag.Origin) || !proofbound.FiniteVec(tag.Axis) {
		return none
	}
	image, axis, ok := pp.exactAxis(centre)
	if !ok {
		return none
	}
	turn, status := surfacenormal.DirectionAllow(axis, tag.Axis)
	if status != surfacenormal.Proven {
		return none
	}
	// The axis is as long as the lift leaves a unit vector: at least 1/lift² of one.
	gap := proofbound.ProductUpper(lengthUpper(proofarith.DvCross(proofarith.DvSub(proofarith.DyVec(tag.Origin), image), axis)),
		proofbound.ProductUpper(lift, lift))
	if turn != 0 {
		turn = proofbound.ProductUpper(turn, proofbound.AbsSumUpper(2, turn))
	}
	stretch := lift - 1
	return topo.NormalCharge{Turn: proofbound.DivUpper(stretch, (1-stretch)*(1-0x1p-50)), Reach: turn,
		Offset: upperSum(gap, proofbound.ProductUpper(lift, widened(shift, extra)))}
}

// centreShift returns the recorded centre of circular segment i and how far the denoted circle's centre may be from it.
//
// A carrier entry e states that distance. Otherwise the section displacement e only says that every point of the denoted
// segment is within e of its matched recorded point. A whole circle then moves its centre by at most e: its extent along
// any direction moves by at most e both ways. For an arc of sweep s and radius R, let c be the centre's move and R' the
// denoted radius. Each recorded point C + R·u is within e of distance R' from C + c, so u·c varies by at most 2e·R'/R over
// the arc. Between the two ends that gives the part of c along the chord, e·(R'/R)/sin(s/2), and between the middle and
// the ends the part across it, 2e·(R'/R)/(1 - cos(s/2)). With K the root of the two squares at R' = R, and |R' - R| at
// most |c| + e, K·e <= R/4 gives |c| <= 1.5·K·e. The same condition puts R' above e, which the variation needs. A sweep
// above a half turn is read on a half turn of it.
func (pp Payload) centreShift(i int, entry float64, stated bool) (sectionrecord.Point2, float64, bool) {
	segment, err := sectionrecord.NormalizeSegment(pp.Profile.Outer.Segments[i])
	if err != nil {
		return sectionrecord.Point2{}, 0, false
	}
	var centre sectionrecord.Point2
	var radius, sweep float64
	switch s := segment.(type) {
	case sectionrecord.CircleSeg:
		centre, sweep = s.Center, 2*math.Pi*math.Abs(s.TEnd-s.TStart)
		if radius, err = s.Radius.In(units.Millimeter); err != nil {
			return centre, 0, false
		}
	case sectionrecord.ArcSeg:
		centre = s.Center
		from, to := math.Atan2(s.Start.V-centre.V, s.Start.U-centre.U), math.Atan2(s.End.V-centre.V, s.End.U-centre.U)
		if to <= from {
			to += 2 * math.Pi
		}
		radius, sweep = math.Hypot(s.Start.U-centre.U, s.Start.V-centre.V), (to-from)*math.Abs(s.TEnd-s.TStart)
	default:
		return centre, 0, false
	}
	if proofbound.IsNonFinite(centre.U) || proofbound.IsNonFinite(centre.V) {
		return centre, 0, false
	}
	if stated {
		return centre, entry, true
	}
	delta := pp.SectionDelta
	if s, whole := segment.(sectionrecord.CircleSeg); whole && math.Abs(s.TEnd-s.TStart) == 1 {
		return centre, delta, true
	}
	// The float sweep is within a few ulps of the exact one. The slack covers that and every rounding below.
	half := math.Min(sweep-1e-12, math.Pi) / 2
	if !(half > 0) || !(radius > 0) {
		return centre, 0, false
	}
	k := math.Hypot(1/math.Sin(half), 1/math.Pow(math.Sin(half/2), 2)) * (1 + 1e-12)
	move := proofbound.ProductUpper(k, delta)
	if !(move <= radius*(1-1e-12)/4) {
		return centre, 0, false
	}
	return centre, proofbound.ProductUpper(1.5, move), true
}

// exactAxis is the exact image of centre at level zero and of the sweep direction.
func (pp Payload) exactAxis(centre sectionrecord.Point2) (image, axis proofarith.DyV3, ok bool) {
	basis := pp.Xform.Basis()
	for _, v := range [8]r3.Vec{pp.Frame.Origin(), pp.Frame.U(), pp.Frame.V(), pp.Frame.N(),
		basis.EX, basis.EY, basis.EZ, pp.Xform.Translation()} {
		if !proofbound.FiniteVec(v) {
			return image, axis, false
		}
	}
	local := proofarith.DvAdd(proofarith.DvScale(proofarith.DyVec(pp.Frame.U()), proofarith.MustDyOf(centre.U)),
		proofarith.DvScale(proofarith.DyVec(pp.Frame.V()), proofarith.MustDyOf(centre.V)))
	image = proofarith.DvTransform(pp.Xform, proofarith.DvAdd(proofarith.DyVec(pp.Frame.Origin()), local))
	axis = proofarith.DvSub(proofarith.DvTransform(pp.Xform, proofarith.DyVec(pp.Frame.N())), proofarith.DyVec(pp.Xform.Translation()))
	return image, axis, !proofarith.DvIsZero(axis)
}

// lengthUpper is an upper bound on the length of v, zero for the zero vector.
func lengthUpper(v proofarith.DyV3) float64 {
	if proofarith.DvIsZero(v) {
		return 0
	}
	var c [3]float64
	for i := range v {
		q := v[i].Rat()
		c[i] = proofbound.RatFloatUp(q.Abs(q))
	}
	return math.Hypot(math.Hypot(c[0], c[1]), c[2]) * (1 + 0x1p-48)
}

// upperSum is a + b rounded up, exactly a or b when the other is zero.
func upperSum(a, b float64) float64 {
	switch {
	case a == 0:
		return b
	case b == 0:
		return a
	}
	return proofbound.AbsSumUpper(a, b)
}
