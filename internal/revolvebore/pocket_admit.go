package revolvebore

import (
	"context"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/classbgeom"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// Pocket is a blind pocket along the axis of a full Revolve: a straight-sided prism that enters one flat end over a
// coaxial hole and holds that hole's circle (agent-docs/coplanar-contact-design.md §29.15). Levels are axis
// coordinates that grow from the floor toward the end the pocket enters.
type Pocket struct {
	Floor, Top float64
	// Radius is the hole's, and Centre is where the axis meets the prism's section plane.
	Radius float64
	Centre sectionrecord.Point2
	// Wall and End are the meridian's segments that sweep the hole's wall and the flat end.
	Wall, End int
	// FloorHigh says that the floor is the prism's end cap, so that the prism's normal points into the body.
	FloorHigh bool
}

// PreparePocket admits a Cut of a full Revolve by a straight-sided prism that leaves a blind pocket over a coaxial hole.
// The candidate's Tool is the part of the prism from the floor to the end it enters. ok is false, with no error, where the
// pair is not of that class.
func PreparePocket(ctx context.Context, target, tool *topo.Body) (Candidate, bool, error) {
	var none Candidate
	if err := ctx.Err(); err != nil {
		return none, false, err
	}
	rp, pp, ok := pocketOperands(target, tool)
	if !ok || !rp.ProvesSimple(ctx) {
		return none, false, ctx.Err()
	}
	// SpanOf proves the frames at any two levels; the pocket's own are read by Build.
	span, ok := SpanOf(rp, 0, 1, pp)
	if !ok || span.Rounded() {
		return none, false, nil
	}
	polygon, ok := polygonAbout(pp.Profile.Outer, span.Centre)
	if !ok {
		return none, false, nil
	}
	u, exactU := span.Centre[0].Float64()
	v, exactV := span.Centre[1].Float64()
	if !exactU || !exactV {
		return none, false, nil
	}
	// low and high are the prism's two ends, and sign turns an axis coordinate into a level that grows with its normal.
	low, high, sign := span.Z0, span.Z1, 1.0
	if span.Reversed {
		low, high, sign = -span.Z1, -span.Z0, -1
	}
	// The floor is the end of the prism inside the body: its start cap, or else its end cap.
	pocket, ok := pocketMeridian(rp, sign, low, polygon)
	if !ok || !(high >= pocket.Top) {
		pocket, ok = pocketMeridian(rp, -sign, -high, polygon)
		if !ok || !(-low >= pocket.Top) {
			return none, false, nil
		}
		pocket.FloorHigh = true
	}
	pocket.Centre = sectionrecord.Point2{U: u, V: v}
	depth := new(big.Rat).Sub(proofarith.FloatRat(pocket.Top), proofarith.FloatRat(pocket.Floor))
	cut := pp
	if pocket.FloorHigh {
		z0, exact := new(big.Rat).Sub(proofarith.FloatRat(pp.Z1), depth).Float64()
		if !exact {
			return none, false, nil
		}
		cut.Z0, cut.Z0Denoted = z0, prismplacement.LevelDenotation{}
	} else {
		z1, exact := new(big.Rat).Add(proofarith.FloatRat(pp.Z0), depth).Float64()
		if !exact {
			return none, false, nil
		}
		cut.Z1, cut.Z1Denoted = z1, prismplacement.LevelDenotation{}
	}
	return Candidate{Revolve: rp, Tool: cut, OriginalTool: cut, Pocket: &pocket,
		TargetOrigins: revolveRoles(target), ToolOrigins: sourceOrigins(tool)}, true, ctx.Err()
}

// bore is the part of the pocket's prism that the hole has already emptied: a round prism of the hole's radius on the
// axis, over the pocket's own levels.
func (p Pocket) bore(cut prismrecord.Payload) prismrecord.Payload {
	cut.Profile = momentinput.Profile{Outer: sectionrecord.LoopRecord{Segments: []sectionrecord.CurveSegment{
		sectionrecord.CircleSeg{Center: p.Centre, Radius: units.Millimeters(p.Radius), CCW: true, TEnd: 1}}}}
	cut.Walks = nil
	return cut
}

// pocketOperands reads an unplaced full solid Revolve with an exact axis and no displaced section, and an unplaced solid
// prism of whole lines. A junction blend's rounding (BlendDelta) stays: the recorded meridian is what every gate reads,
// and the Revolve's own build charges it to the readings.
func pocketOperands(target, tool *topo.Body) (revolveplan.Payload, prismrecord.Payload, bool) {
	var noRevolve revolveplan.Payload
	var noPrism prismrecord.Payload
	if target == nil || tool == nil || !target.Solid || !tool.Solid ||
		target.Kind != topo.BodySolid || tool.Kind != topo.BodySolid {
		return noRevolve, noPrism, false
	}
	rp, ok := target.Payload.(revolveplan.Payload)
	if !ok || !rp.Full || rp.SurfaceResult || rp.OutlineDelta() != 0 || rp.SectionWhole ||
		rp.DraftCircleCaps || rp.DraftCircleShellRoles || len(rp.Profile.Holes) != 0 || rp.Xform != r3.Identity() ||
		rp.OriginRest != (r3.Vec{}) || rp.Ax.AUBound != 0 || rp.Ax.AVBound != 0 || rp.Ax.DUBound != 0 || rp.Ax.DVBound != 0 ||
		rp.Ax.Snap != (revolveaxis.SnapAllow{}) || rp.Ax.RadialAdmitAllow != 0 ||
		!classbgeom.NaturalRecord([]sectionrecord.LoopRecord{rp.Profile.Outer}) {
		return noRevolve, noPrism, false
	}
	pp, ok := toolOperand(tool)
	if !ok || pp.Xform != r3.Identity() {
		return noRevolve, noPrism, false
	}
	return rp, pp, true
}

// pocketPolygon is a tool section about the axis: every point nearer than inner is inside it, and every point of it is
// nearer than outer. Both are squares of distances.
type pocketPolygon struct{ inner, outer *big.Rat }

// polygonAbout proves that loop is a closed polygon whose every edge line has centre strictly on one side, and reads the
// square of the least distance from centre to an edge line and of the greatest to a corner. centre then sees the whole
// boundary, so the disk about it of the inner radius lies inside the loop.
func polygonAbout(loop sectionrecord.LoopRecord, centre [2]*big.Rat) (pocketPolygon, bool) {
	var none, out pocketPolygon
	if len(loop.Segments) < 3 || centre[0] == nil || centre[1] == nil {
		return none, false
	}
	side := 0
	var first, previous sectionrecord.Point2
	for i, segment := range loop.Segments {
		line, ok := segment.(sectionrecord.LineSeg)
		if !ok {
			return none, false
		}
		start, end := line.Start, line.End
		if line.TStart == 1 {
			start, end = end, start
		}
		if i == 0 {
			first = start
		} else if start != previous {
			return none, false
		}
		previous = end
		au, av, bu, bv := proofarith.FloatRat(start.U), proofarith.FloatRat(start.V), proofarith.FloatRat(end.U),
			proofarith.FloatRat(end.V)
		if au == nil || av == nil || bu == nil || bv == nil {
			return none, false
		}
		au.Sub(au, centre[0])
		av.Sub(av, centre[1])
		bu.Sub(bu, centre[0])
		bv.Sub(bv, centre[1])
		cross := new(big.Rat).Sub(new(big.Rat).Mul(au, bv), new(big.Rat).Mul(av, bu))
		if cross.Sign() == 0 || side != 0 && cross.Sign() != side {
			return none, false
		}
		side = cross.Sign()
		du, dv := new(big.Rat).Sub(bu, au), new(big.Rat).Sub(bv, av)
		length := new(big.Rat).Add(du.Mul(du, du), dv.Mul(dv, dv))
		if length.Sign() == 0 {
			return none, false
		}
		distance := new(big.Rat).Quo(cross.Mul(cross, cross), length)
		if out.inner == nil || distance.Cmp(out.inner) < 0 {
			out.inner = distance
		}
		corner := new(big.Rat).Add(au.Mul(au, au), av.Mul(av, av))
		if out.outer == nil || corner.Cmp(out.outer) > 0 {
			out.outer = corner
		}
	}
	return out, previous == first
}

// pocketMeridian finds the hole's wall that the floor crosses and the flat end at its head, and proves every other part
// of the meridian below the floor or farther from the axis than the tool reaches. A ray along the axis from a point
// between floor and end, within the tool's reach and outside the hole, then meets the boundary at the end alone, so the
// pocket removes exactly the tool's section less the hole, from floor to end.
func pocketMeridian(rp revolveplan.Payload, sign, floor float64, polygon pocketPolygon) (Pocket, bool) {
	var none Pocket
	segments := rp.Profile.Outer.Segments
	type line struct {
		t0, r0, t1, r1 float64
		ok             bool
	}
	lines := make([]line, len(segments))
	for i, segment := range segments {
		if s, ok := segment.(sectionrecord.LineSeg); ok {
			z0, r0, a := exactAxisPoint(rp, s.Start)
			z1, r1, b := exactAxisPoint(rp, s.End)
			if !a || !b || r0 < 0 || r1 < 0 {
				return none, false
			}
			lines[i] = line{sign * z0, r0, sign * z1, r1, true}
		}
	}
	square := func(r float64) *big.Rat {
		x := proofarith.FloatRat(r)
		return x.Mul(x, x)
	}
	// beyond reports that the radius r lies strictly farther from the axis than every point of the tool's section.
	beyond := func(r float64) bool { return r > 0 && square(r).Cmp(polygon.outer) > 0 }
	out := Pocket{Floor: floor, Wall: -1, End: -1}
	for i, s := range lines {
		if s.ok && s.r0 == s.r1 && s.r0 > 0 && min(s.t0, s.t1) < floor && max(s.t0, s.t1) > floor &&
			square(s.r0).Cmp(polygon.inner) < 0 {
			if out.Wall >= 0 {
				return none, false
			}
			out.Wall, out.Radius, out.Top = i, s.r0, max(s.t0, s.t1)
		}
	}
	if out.Wall < 0 {
		return none, false
	}
	work := freeform.NewFreeformWork()
	for i, s := range lines {
		switch {
		case i == out.Wall:
		case s.ok && s.t0 == out.Top && s.t1 == out.Top && min(s.r0, s.r1) == out.Radius && beyond(max(s.r0, s.r1)):
			if out.End >= 0 {
				return none, false
			}
			out.End = i
		case s.ok:
			if !(max(s.t0, s.t1) < floor || beyond(min(s.r0, s.r1))) {
				return none, false
			}
		default:
			if !arcClear(rp, segments[i], sign, floor, polygon, work) {
				return none, false
			}
		}
	}
	if out.End < 0 {
		return none, false
	}
	return out, true
}

// arcClear proves a circular segment's whole carrier below the floor or farther from the axis than the tool reaches.
func arcClear(rp revolveplan.Payload, segment sectionrecord.CurveSegment, sign, floor float64, polygon pocketPolygon,
	work *freeform.FreeformWork) bool {
	w, err := boundarywalk.WalkOf(segment, work)
	if err != nil || !w.IsCircular() {
		return false
	}
	z, r, ok := exactAxisPoint(rp, sectionrecord.Point2{U: w.CU, V: w.CV})
	if !ok {
		return false
	}
	reach := proofbound.AbsSumUpper(w.Radius, w.RadiusBound, proofbound.WalkEndBoundAllow(w.StartBound),
		proofbound.WalkEndBoundAllow(w.EndBound))
	if math.IsNaN(reach) || math.IsInf(reach, 0) {
		return false
	}
	t, c, d := proofarith.FloatRat(sign*z), proofarith.FloatRat(r), proofarith.FloatRat(reach)
	level := proofarith.FloatRat(floor)
	if new(big.Rat).Add(t, d).Cmp(level) < 0 {
		return true
	}
	near := c.Sub(c, d)
	return near.Sign() > 0 && near.Mul(near, near).Cmp(polygon.outer) > 0
}
