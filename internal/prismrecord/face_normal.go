package prismrecord

import (
	"math"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// ExactFaceNormal returns, exactly and unnormalised, the direction the outward normal of a face of pp's own build has
// by pp's record: for a straight wall the recorded line, mapped through the held frame and placement, crossed with the
// held N of that frame, which is what the section is swept along; for a cap the cross of the two mapped in-plane axes.
// Frame and placement are read as exact numbers, as the record denotes them. kind, loop and segment are the face's
// PrismFaceToken.Place.
//
// It reports false for a displaced section, whose displacement states no direction, for a wall that is not a straight
// line, and for a direction that is zero.
func (pp Payload) ExactFaceNormal(kind topo.PrismFaceKind, loop, segment int) (proofarith.DyV3, bool) {
	if pp.SectionDelta != 0 {
		return proofarith.DyV3{}, false
	}
	return pp.recordedNormal(kind, loop, segment)
}

// RecordedFaceNormal is ExactFaceNormal for a face of body, whose payload pp is, with a bound on how far the unit
// normal the section denotes is from the unit normal the record states. The bound is zero for an undisplaced section
// and for a wall whose entry in the body's carrier record is zero, since that wall stands on its recorded line and only
// its ends are displaced. It reports false for a cap of a displaced section.
func (pp Payload) RecordedFaceNormal(body *topo.Body, kind topo.PrismFaceKind, loop, segment int) (proofarith.DyV3, float64, bool) {
	tilt := 0.0
	if pp.SectionDelta != 0 || pp.Rounded != nil && kind == topo.PrismFaceWall {
		if kind != topo.PrismFaceWall {
			return proofarith.DyV3{}, 0, false
		}
		var ok bool
		if tilt, ok = pp.wallTilt(body, loop, segment); !ok {
			return proofarith.DyV3{}, 0, false
		}
	}
	normal, ok := pp.recordedNormal(kind, loop, segment)
	return normal, tilt, ok
}

// wallTilt is lineTilt for a wall of body, whose payload pp is.
func (pp Payload) wallTilt(body *topo.Body, loop, segment int) (float64, bool) {
	line, ok := pp.recordedLine(loop, segment)
	if !ok {
		return 0, false
	}
	entry, stated := pp.carrierEntry(body, loop, segment)
	extra, total := pp.Rounded.Wall(line, pp.SectionDelta)
	if total {
		pp.SectionDelta, entry, stated, extra = 0, extra, true, 0
	}
	return pp.lineTilt(line, entry, stated, extra), true
}

// lineTilt bounds the turn of a straight wall of a displaced section away from its recorded line, as a distance between
// unit normals. Two points of the denoted line lie within a displacement e of two points of the recorded one that are a
// length L apart, so the two directions differ by at most 2·(2e)/L as unit vectors. The section displacement holds at
// the ends of the recorded range, and the carrier record's entry, where one is stated, at the recorded Start and End.
// Either reading is a bound and the smaller one is taken. extra is what a Rounding record adds to both. The lift to the world is a near-isometry, whose stretch
// LiftFactor bounds; its cube covers the ratio of the largest stretch to the smallest.
func (pp Payload) lineTilt(line sectionrecord.LineSeg, entry float64, stated bool, extra float64) float64 {
	stated = stated || pp.SectionDelta == 0
	if stated && entry == 0 && extra == 0 {
		return 0
	}
	length := math.Hypot(line.End.U-line.Start.U, line.End.V-line.Start.V) * (1 - 0x1p-50)
	tilt := math.Inf(1)
	if pp.SectionDelta != 0 {
		tilt = proofbound.DivUpper(proofbound.ProductUpper(4, widened(pp.SectionDelta, extra)), length*math.Abs(line.TEnd-line.TStart)*(1-0x1p-50))
	}
	if stated {
		tilt = math.Min(tilt, proofbound.DivUpper(proofbound.ProductUpper(4, widened(entry, extra)), length))
	}
	lift := pp.LiftFactor()
	tilt = proofbound.ProductUpper(tilt, proofbound.ProductUpper(lift, proofbound.ProductUpper(lift, lift)))
	if !(tilt < widestTurn) {
		return widestTurn
	}
	return tilt
}

// carrierEntry is the carrier record's displacement of segment of loop, when the record is bound to body and states the
// line pp holds there.
func (pp Payload) carrierEntry(body *topo.Body, loop, segment int) (float64, bool) {
	cr := pp.Carriers
	if cr == nil || body == nil || cr.owner != body || cr.SectionDelta != pp.SectionDelta ||
		loop < 0 || loop >= len(cr.Segment) || segment < 0 || segment >= len(cr.Segment[loop]) {
		return 0, false
	}
	entry := cr.Segment[loop][segment]
	recorded, ok := Payload{Profile: cr.Profile}.recordedLine(loop, segment)
	held, isLine := pp.recordedLine(loop, segment)
	return entry, ok && isLine && recorded == held && entry >= 0
}

// recordedNormal is the direction ExactFaceNormal answers, read off the record whatever its displacement.
func (pp Payload) recordedNormal(kind topo.PrismFaceKind, loop, segment int) (proofarith.DyV3, bool) {
	var none proofarith.DyV3
	basis := pp.Xform.Basis()
	for _, v := range [7]r3.Vec{pp.Frame.U(), pp.Frame.V(), pp.Frame.N(), basis.EX, basis.EY, basis.EZ, pp.Xform.Translation()} {
		if !proofbound.FiniteVec(v) {
			return none, false
		}
	}
	linear := func(v proofarith.DyV3) proofarith.DyV3 {
		return proofarith.DvSub(proofarith.DvTransform(pp.Xform, v), proofarith.DyVec(pp.Xform.Translation()))
	}
	u, v := proofarith.DyVec(pp.Frame.U()), proofarith.DyVec(pp.Frame.V())
	var normal proofarith.DyV3
	switch kind {
	case topo.PrismFaceWall:
		line, ok := pp.recordedLine(loop, segment)
		if !ok {
			return none, false
		}
		along := proofarith.DvSub(proofarith.DyVec(r3.Vec{X: line.End.U, Y: line.End.V}),
			proofarith.DyVec(r3.Vec{X: line.Start.U, Y: line.Start.V}))
		tangent := proofarith.DvAdd(proofarith.DvScale(u, along[0]), proofarith.DvScale(v, along[1]))
		// The walk runs from TStart to TEnd, and a reflected placement turns the cross below over, so either one turns
		// the tangent round.
		if (line.TEnd < line.TStart) != pp.Reflected() {
			tangent = proofarith.DvScale(tangent, proofarith.MustDyOf(-1))
		}
		normal = proofarith.DvCross(linear(tangent), linear(proofarith.DyVec(pp.Frame.N())))
	case topo.PrismFaceCapStart, topo.PrismFaceCapEnd:
		// CapFrame's own sides: the start cap swaps the in-plane axes, and a reflected placement swaps them again.
		if (kind == topo.PrismFaceCapStart) != pp.Reflected() {
			u, v = v, u
		}
		normal = proofarith.DvCross(linear(u), linear(v))
	default:
		return none, false
	}
	return normal, !proofarith.DvIsZero(normal)
}

// recordedLine returns segment of loop of pp's section, when it is a line with finite ends.
func (pp Payload) recordedLine(loop, segment int) (sectionrecord.LineSeg, bool) {
	var segments []sectionrecord.CurveSegment
	switch {
	case loop == 0:
		segments = pp.Profile.Outer.Segments
	case loop > 0 && loop <= len(pp.Profile.Holes):
		segments = pp.Profile.Holes[loop-1].Segments
	}
	if segment < 0 || segment >= len(segments) {
		return sectionrecord.LineSeg{}, false
	}
	normalized, err := sectionrecord.NormalizeSegment(segments[segment])
	line, ok := normalized.(sectionrecord.LineSeg)
	if err != nil || !ok {
		return sectionrecord.LineSeg{}, false
	}
	for _, x := range [6]float64{line.Start.U, line.Start.V, line.End.U, line.End.V, line.TStart, line.TEnd} {
		if proofbound.IsNonFinite(x) {
			return sectionrecord.LineSeg{}, false
		}
	}
	return line, true
}
