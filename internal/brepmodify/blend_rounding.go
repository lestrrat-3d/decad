package brepmodify

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// blendRounding is the prismrecord.Payload.Rounded of a corner rewrite: how far each line, arc centre and junction of
// profile, the rewritten section, lies from the exact fillet or chamfer of the section pp stands for. cr is the
// receiver's carrier record, nil for an undisplaced one, and delta the section displacement the result is given, which
// the entries include. size is the fillet radius; a chamfer's two setbacks are its cutbacks. sizeDelta is how far the
// size may be from the one asked for, whose conversion to millimetres rounds. seams is closeSeams' own report, nil
// without it.
//
// The corners are read as agent-docs/prism-boolean-design.md Part K §7.5 reads a displaced corner, with a zero entry for
// an exact carrier: Lemma T then bounds the rounding of the centre alone. A corner with no such bound does not refuse
// the blend: the result keeps the receiver's own record. The work is done when a normal or the next blend first asks.
func blendRounding(pp prismrecord.Payload, cr *prismrecord.CarrierRecord, delta float64, loops []survey2d.CornerLoop,
	blendAt []map[int]*offset2d.Blend, profile momentinput.Profile, size, sizeDelta float64, seams [][]seamMove) *prismrecord.Rounding {
	receiver := prismrecord.Payload{Profile: pp.Profile, SectionDelta: pp.SectionDelta, Rounded: pp.Rounded}
	return prismrecord.NewRounding(func() *prismrecord.RoundingTable {
		table, ok := blendTable(receiver, cr, delta, loops, blendAt, profile, size, sizeDelta, seams)
		if !ok {
			return receiver.Rounded.Restated()
		}
		return table
	})
}

func blendTable(pp prismrecord.Payload, cr *prismrecord.CarrierRecord, delta float64, loops []survey2d.CornerLoop,
	blendAt []map[int]*offset2d.Blend, profile momentinput.Profile, size, sizeDelta float64, seams [][]seamMove) (*prismrecord.RoundingTable, bool) {
	sections := append([]sectionrecord.LoopRecord{pp.Profile.Outer}, pp.Profile.Holes...)
	if len(loops) != len(sections) {
		return nil, false
	}
	rewritten := append([]sectionrecord.LoopRecord{profile.Outer}, profile.Holes...)
	record, ok := blendRecord(roundedReceiver(pp, cr), sections, loops, blendAt, profile, size, sizeDelta, seams)
	if !ok {
		return nil, false
	}
	out := prismrecord.NewRoundingTable(delta)
	for li, loop := range rewritten {
		for i, segment := range loop.Segments {
			out.NoteWall(segment, record.Segment[li][i])
			next := loop.Segments[(i+1)%len(loop.Segments)]
			if _, _, u, v, ok := seamEnds(segment); ok {
				out.NotePoint(sectionrecord.Point2{U: u, V: v}, segment, next, record.Junction[li][i])
			}
			if u, v, _, _, ok := seamEnds(next); ok {
				out.NotePoint(sectionrecord.Point2{U: u, V: v}, segment, next, record.Junction[li][i])
			}
		}
	}
	// Only a carrier route's record holds the receiver's own displacement, so only it states the loops' bound.
	if cr != nil {
		if finished, err := carrierFinishRecord(record); err == nil {
			out.NoteLoopBound(profile, finished.SectionDelta)
		}
	}
	return out, true
}

// blendRecord is the carrier record of profile, the corner rewrite blendAt of sections, whose own entries are base:
// each new point and arc centre is charged its distance from the exact blend, at a size within sizeDelta of size or of
// the cutbacks. seams is closeSeams' own report, nil without it. ok is false where no bound is proven.
func blendRecord(base prismrecord.CarrierRecord, sections []sectionrecord.LoopRecord, loops []survey2d.CornerLoop,
	blendAt []map[int]*offset2d.Blend, profile momentinput.Profile, size, sizeDelta float64, seams [][]seamMove) (prismrecord.CarrierRecord, bool) {
	corners := make([]map[int]*cbCorner, len(loops))
	for li := range loops {
		corners[li] = map[int]*cbCorner{}
		if len(blendAt[li]) == 0 {
			continue
		}
		walks, nseg := loops[li].Walks, len(sections[li].Segments)
		for _, w := range walks {
			if _, _, _, ok := walkEntries(base, li, w, nseg); !ok {
				return prismrecord.CarrierRecord{}, false
			}
		}
		n := len(walks)
		for ci, blend := range blendAt[li] {
			c := &cbCorner{arrive: walks[(ci+n-1)%n], leave: walks[ci]}
			epsA, _, endJ, _ := walkEntries(base, li, c.arrive, nseg)
			epsB, _, _, _ := walkEntries(base, li, c.leave, nseg)
			c.deltaJ = endJ
			var okA, okB bool
			c.a, okA = newCBCarrier(sections[li].Segments[c.arrive.Segs[len(c.arrive.Segs)-1]], c.arrive, epsA)
			c.b, okB = newCBCarrier(sections[li].Segments[c.leave.Segs[0]], c.leave, epsB)
			if !okA || !okB || !c.chargeRounding(blend, size, sizeDelta) {
				return prismrecord.CarrierRecord{}, false
			}
			corners[li][ci] = c
		}
	}
	if seams == nil {
		for _, loop := range append([]sectionrecord.LoopRecord{profile.Outer}, profile.Holes...) {
			seams = append(seams, make([]seamMove, len(loop.Segments)))
		}
	}
	record, err := carrierRewriteRecord(base, sections, loops, blendAt, corners, profile, seams)
	return record, err == nil
}

// roundedReceiver is cr, or a record of zeros without one, with what pp.Rounded adds to each segment and junction. A
// Boolean may have cut a rounded curve at a point the record does not name for its two curves. The exact point is then
// where the two exact curves meet, which is within twice the sum of their entries over the sine of their angle.
func roundedReceiver(pp prismrecord.Payload, cr *prismrecord.CarrierRecord) prismrecord.CarrierRecord {
	base := prismrecord.ZeroCarrierRecord(pp.Profile)
	if cr != nil {
		base = cr.Clone()
	}
	if pp.Rounded == nil {
		return base
	}
	for li, loop := range append([]sectionrecord.LoopRecord{pp.Profile.Outer}, pp.Profile.Holes...) {
		add := make([]float64, len(loop.Segments))
		total := make([]bool, len(loop.Segments))
		for i, segment := range loop.Segments {
			add[i], total[i] = pp.Rounded.Wall(segment, pp.SectionDelta)
		}
		for i, segment := range loop.Segments {
			next := (i + 1) % len(loop.Segments)
			_, _, u, v, ok := seamEnds(segment)
			point, named := pp.Rounded.Point(sectionrecord.Point2{U: u, V: v}, segment, loop.Segments[next])
			switch {
			case named && ok && total[i]:
				base.Junction[li][i] = math.Max(base.Junction[li][i], point)
			case named && ok:
				base.Junction[li][i] = proofbound.AbsSumUpper(base.Junction[li][i], point)
			case add[i] != 0 || add[next] != 0:
				base.Junction[li][i] = proofbound.AbsSumUpper(base.Junction[li][i],
					proofbound.DivUpper(proofbound.ProductUpper(2, proofbound.AbsSumUpper(add[i], add[next])), meetingSine(segment, loop.Segments[next])))
			}
			if total[i] {
				base.Segment[li][i] = math.Max(base.Segment[li][i], add[i])
			} else if add[i] != 0 {
				base.Segment[li][i] = proofbound.AbsSumUpper(base.Segment[li][i], add[i])
			}
		}
	}
	return base
}

// meetingSine is the sine of the angle at which next leaves segment, zero where they meet too flatly to say where.
func meetingSine(segment, next sectionrecord.CurveSegment) float64 {
	a, errA := boundarywalk.WalkOf(segment, nil)
	b, errB := boundarywalk.WalkOf(next, nil)
	if errA != nil || errB != nil {
		return 0
	}
	sine := math.Abs(a.TanOutU*b.TanInV-a.TanOutV*b.TanInU) / (math.Hypot(a.TanOutU, a.TanOutV) * math.Hypot(b.TanInU, b.TanInV))
	if !(sine > 1e-3) {
		return 0
	}
	return sine
}

// chargeRounding fills in how far the feet and the connector of blend, as the corner was given it, lie from the exact
// blend of the denoted carriers at a size within sizeDelta of r or of the cutbacks. A setback moves its foot by as
// much. A radius moves both offsets by as much, so the centre by at most twice that over the sine of the corner, and
// the feet by at most once more; four times covers both.
func (c *cbCorner) chargeRounding(blend *offset2d.Blend, r, sizeDelta float64) bool {
	if blend == nil {
		return false
	}
	arc, isArc := blend.Connector.(sectionrecord.ArcSeg)
	if !isArc {
		corner := [2]float64{c.leave.StartU, c.leave.StartV}
		rhoA, okA := c.a.chamferFootResidual([2]float64{blend.FA.U, blend.FA.V}, corner, proofbound.AbsSumUpper(proofbound.WalkEndBoundAllow(c.arrive.EndBound), c.cornerOff), blend.CutbackA, true)
		rhoB, okB := c.b.chamferFootResidual([2]float64{blend.FB.U, blend.FB.V}, corner, proofbound.AbsSumUpper(proofbound.WalkEndBoundAllow(c.leave.StartBound), c.cornerOff), blend.CutbackB, false)
		c.dfA, c.dfB = c.a.chamferFootDelta(rhoA, c.deltaJ, blend.CutbackA), c.b.chamferFootDelta(rhoB, c.deltaJ, blend.CutbackB)
		c.dfA, c.dfB = proofbound.AbsSumUpper(c.dfA, sizeDelta), proofbound.AbsSumUpper(c.dfB, sizeDelta)
		c.connEps = math.Max(c.dfA, c.dfB)
		return okA && okB && !proofbound.IsNonFinite(c.connEps)
	}
	cross, ok := offset2d.CornerCrossWithCarriers([]survey2d.SideWalk{c.arrive, c.leave}, 1, &c.a.ov, &c.b.ov)
	if !ok || cross == 0 {
		return false
	}
	held := [2]float64{arc.Center.U, arc.Center.V}
	ctr, ok := centreDisplacement(c.a, c.b, math.Copysign(1, cross), held, r)
	if !ok {
		return false
	}
	pu, pv, _ := ratOf2(held[0], held[1])
	p := [2]*big.Rat{pu, pv}
	foot := func(cc cbCarrier, at sectionrecord.Point2, e float64) (float64, bool) {
		rho, ok := cc.footResidual([2]float64{at.U, at.V}, p)
		if !ok {
			return 0, false
		}
		rc := 0.0
		if !cc.line {
			dist, ok := cc.centreDist(p)
			if !ok {
				return 0, false
			}
			rc = dist.loDown()
		}
		return cc.filletFootDelta(rho, ctr.d, e, r, rc), true
	}
	var okA, okB bool
	c.dfA, okA = foot(c.a, blend.FA, ctr.eA)
	c.dfB, okB = foot(c.b, blend.FB, ctr.eB)
	c.connEps = ctr.d
	if sizeDelta != 0 {
		move := proofbound.DivUpper(proofbound.ProductUpper(4, sizeDelta), math.Abs(cross))
		c.dfA, c.dfB, c.connEps = proofbound.AbsSumUpper(c.dfA, move), proofbound.AbsSumUpper(c.dfB, move), proofbound.AbsSumUpper(ctr.d, move)
	}
	return okA && okB && !proofbound.IsNonFinite(c.dfA) && !proofbound.IsNonFinite(c.dfB)
}

// CornerCharge bounds how far the feet and the connector of blend, the fillet of radius size or the chamfer at the
// corner where walks[ci] of loop begins, lie from the exact blend of the two lines or circles of loop there. off bounds
// how far the walked corner lies from the exact one. ok is false where no such bound is proven.
func CornerCharge(loop sectionrecord.LoopRecord, walks []survey2d.SideWalk, ci int, blend *offset2d.Blend, size, off float64) (float64, bool) {
	n := len(walks)
	c := &cbCorner{arrive: walks[(ci+n-1)%n], leave: walks[ci], deltaJ: off, cornerOff: off}
	var okA, okB bool
	c.a, okA = newCBCarrier(loop.Segments[c.arrive.Segs[len(c.arrive.Segs)-1]], c.arrive, 0)
	c.b, okB = newCBCarrier(loop.Segments[c.leave.Segs[0]], c.leave, 0)
	if !okA || !okB || !c.chargeRounding(blend, size, 0) {
		return 0, false
	}
	return max(c.dfA, c.dfB, c.connEps), true
}
