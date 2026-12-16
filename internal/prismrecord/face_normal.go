package prismrecord

import (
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
	var none proofarith.DyV3
	if pp.SectionDelta != 0 {
		return none, false
	}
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
