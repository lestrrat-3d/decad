package revolveshell

import (
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// exactCurveCarriers is the carrier record of a displaced meridian whose lines and circles are all exact, so that only
// its corners have an error (a flat cut's result). It answers an empty record for a meridian without an error, and
// RequireExactSection's refusal for any other displaced one.
func exactCurveCarriers(budget *proofbound.WorkBudget, rp revolveplan.Payload) (prismrecord.CarrierRecord, error) {
	if rp.SectionDelta == 0 {
		return prismrecord.CarrierRecord{}, nil
	}
	cr, ok, err := rp.CarrierRecord(budget)
	if err != nil {
		return prismrecord.CarrierRecord{}, err
	}
	for _, loop := range cr.Segment {
		for _, e := range loop {
			ok = ok && e == 0
		}
	}
	if !ok {
		return prismrecord.CarrierRecord{}, revolveplan.RequireExactSection(rp, "this evaluator's revolve shell")
	}
	return cr, nil
}

// widenCorners adds each corner's error to the bounds of the two walks that meet there. The offset's own proof encloses
// every moved line, circle and corner over those bounds (offset2d.SectionDeltaFromWalks), so its result then holds from
// the exact meridian. It reports false for a walk over several segments with an error between them: such a walk is one
// line in the record and two in the exact meridian.
func widenCorners(walks []survey2d.SideWalk, cr prismrecord.CarrierRecord) bool {
	at := cr.Junction[0]
	widen := func(b *proofbound.WalkEndBound, by float64) {
		if by != 0 {
			b.U, b.V = proofbound.AbsSumUpper(b.U, by), proofbound.AbsSumUpper(b.V, by)
		}
	}
	for i := range walks {
		segs := walks[i].Segs
		if len(segs) == 0 {
			return false
		}
		for _, s := range segs[:len(segs)-1] {
			if at[s] != 0 {
				return false
			}
		}
		widen(&walks[i].StartBound, at[(segs[0]+len(at)-1)%len(at)])
		widen(&walks[i].EndBound, at[segs[len(segs)-1]])
	}
	return true
}

// wallHolds reports that the wall the shell denotes is a simple region on the same side of the axis as the recorded one,
// where every point of either boundary lies within delta of the other. The audit has read the recorded wall only. With F
// the wall's contact floor and 4·delta below it, these hold (agent-docs/modify-design.md Part R §9.3.1):
//
//   - two segments that share no corner are more than F apart, and no segment is as short as F;
//   - each loop's area keeps its sign;
//   - a segment with no end on the axis is more than F away from it. One with such an end has its other end on the axis
//     too or more than F away, and where it is an arc its circle crosses the axis instead of touching it.
//
// onAxis holds the two ends of the receiver's own axis walk, nil for a receiver off the axis. An end is on the axis only
// where the construction puts it there: at one of these points, or at the far end of the wall's axis segment that starts
// from one. Any other point that comes to lie on the axis may leave it within delta. The held point must lie on the axis
// exactly as well (exactlyOn). An axis whose own line has an error is refused, so the held line is the axis, and the
// distance from it is read to a segment with both ends exactly on it.
func wallHolds(budget *proofbound.WorkBudget, wall momentinput.Profile, ax revolveaxis.Frame, onAxis []sectionrecord.Point2,
	delta float64) (bool, error) {
	if ax.AUBound != 0 || ax.AVBound != 0 || ax.DUBound != 0 || ax.DVBound != 0 {
		return false, nil
	}
	loops := append([]sectionrecord.LoopRecord{wall.Outer}, wall.Holes...)
	by := make([]float64, len(loops))
	for i := range by {
		by[i] = delta
	}
	if apart, _, err := prismcells.CertifiedContactLoops(budget, loops, by, by); err != nil || !apart {
		return false, err
	}
	floor, err := prismcells.ContactFloorOf(budget, loops)
	if err != nil {
		return false, err
	}
	var walks []survey2d.SegmentWalk
	low, high := math.Inf(1), math.Inf(-1)
	for _, loop := range loops {
		area, ok, err := prismcells.LoopAreaEnclosure(budget, loop, delta)
		if err != nil || !ok || area.Lo.Sign() <= 0 && area.Hi.Sign() >= 0 {
			return false, err
		}
		for _, seg := range loop.Segments {
			w, err := boundarywalk.WalkOf(seg, nil)
			if err != nil || !(w.Length > floor) {
				return false, nil //nolint:nilerr // an unreadable walk is a refusal
			}
			walks = append(walks, w)
			z0, _ := ax.ToAxis(w.StartU, w.StartV)
			z1, _ := ax.ToAxis(w.EndU, w.EndV)
			if w.IsCircular() {
				z, _ := ax.ToAxis(w.CU, w.CV)
				z0, z1 = min(z0, z-w.Radius), max(z1, z+w.Radius)
			}
			low, high = min(low, z0, z1), max(high, z0, z1)
		}
	}
	at := func(z float64) sectionrecord.Point2 {
		return sectionrecord.Point2{U: ax.AU + z*ax.DU, V: ax.AV + z*ax.DV}
	}
	reach := high - low
	from, to := at(low-reach), at(high+reach)
	axis, err := boundarywalk.WalkOf(sectionrecord.LineSeg{Start: from, End: to, TEnd: 1}, nil)
	if err != nil || !exactlyOn(ax, from.U, from.V) || !exactlyOn(ax, to.U, to.V) {
		return false, nil //nolint:nilerr // as above
	}
	made := make(map[sectionrecord.Point2]bool)
	for _, p := range onAxis {
		made[p] = exactlyOn(ax, p.U, p.V)
	}
	alongAxis := make([]bool, len(walks))
	for i, w := range walks {
		start, end := sectionrecord.Point2{U: w.StartU, V: w.StartV}, sectionrecord.Point2{U: w.EndU, V: w.EndV}
		alongAxis[i] = w.IsLine() && (slices.Contains(onAxis, start) || slices.Contains(onAxis, end)) &&
			exactlyOn(ax, w.StartU, w.StartV) && exactlyOn(ax, w.EndU, w.EndV)
		if alongAxis[i] {
			made[start], made[end] = true, true
		}
	}
	for i, w := range walks {
		if err := survey2d.WallBudgetStep(budget); err != nil {
			return false, err
		}
		if alongAxis[i] {
			continue
		}
		start, end := made[sectionrecord.Point2{U: w.StartU, V: w.StartV}], made[sectionrecord.Point2{U: w.EndU, V: w.EndV}]
		placed := ax.Walk(w)
		switch {
		case !start && !end:
			if !prismcells.GapAbove(w, axis, delta, delta, floor) {
				return false, nil
			}
		case !start && !(placed.StartV > floor), !end && !(placed.EndV > floor),
			w.IsCircular() && !(placed.Radius-math.Abs(placed.CV) > floor):
			return false, nil
		}
	}
	return true, nil
}

// exactlyOn reports that (u, v) lies on ax's held line, read as exact numbers.
func exactlyOn(ax revolveaxis.Frame, u, v float64) bool {
	var held [6]*big.Rat
	for i, x := range [6]float64{u, v, ax.AU, ax.AV, ax.DU, ax.DV} {
		if held[i] = proof.FloatRat(x); held[i] == nil {
			return false
		}
	}
	du, dv := new(big.Rat).Sub(held[0], held[2]), new(big.Rat).Sub(held[1], held[3])
	return du.Mul(du, held[5]).Cmp(dv.Mul(dv, held[4])) == 0
}
