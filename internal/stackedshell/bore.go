package stackedshell

import (
	"context"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/filletband"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/prismshell"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// blindPocket takes only the exact two-slab rectangular blind Cut, inward: open
// at its cap end (the face the pocket opens in), open at its cap start or, with
// no removed face, closed. A kept cap end puts a ceiling t below it, between
// the outer cavity walls and the wall around the pocket. A different stack
// retains route S's SG3 refusal.
func blindPocket(ctx context.Context, env topo.Env, sp stackedrecord.Payload, view breprecord.Payload,
	call Call) (*topo.Body, bool, error) {
	if !twoSlabs(sp) {
		return nil, false, nil
	}
	lower, upper := sp.Slabs[0], sp.Slabs[1]
	n := len(upper.Regions[0].Holes)
	if len(lower.Regions[0].Holes) != 0 || n == 0 ||
		len(sp.Interfaces[0].LowerExposed) != n || len(sp.Interfaces[0].UpperExposed) != 0 ||
		!brepgeom.LoopsEqual(lower.Regions[0].Outer, upper.Regions[0].Outer) {
		return nil, false, nil
	}
	outer, oOK := prismshell.RecordedBossRect(lower.Regions[0])
	if !oOK {
		return nil, false, nil
	}
	pockets := make([]prismshell.BossRect, n)
	for i, hole := range upper.Regions[0].Holes {
		loop, err := offset2d.ReverseLoopRecordContext(ctx, hole)
		if err != nil {
			return nil, true, err
		}
		pocket, ok := prismshell.RecordedBossRect(momentinput.Profile{Outer: loop})
		if !ok || !(pocket.U0 > outer.U0 && pocket.V0 > outer.V0 && pocket.U1 < outer.U1 && pocket.V1 < outer.V1) {
			return nil, false, nil
		}
		// The walls grown round two pockets meet where the pockets are no more than 2t apart.
		for _, o := range pockets[:i] {
			if gap := 2 * call.T; !(pocket.U0 > o.U1+gap || o.U0 > pocket.U1+gap ||
				pocket.V0 > o.V1+gap || o.V0 > pocket.V1+gap) {
				return nil, false, nil
			}
		}
		pockets[i] = pocket
	}
	closed, bottomOpen := call.Removed == 0, call.CapStart
	if !call.Inward || !closed && !call.CapEnd && !bottomOpen {
		return nil, false, nil
	}
	refuse := func(why string) (*topo.Body, bool, error) {
		return nil, true, fmt.Errorf("%w: rectangular blind-pocket shell %s", decaderr.ErrUnsupported, why)
	}
	if !exactSlabs(sp, call.TDelta) {
		return refuse("requires exact slab sections, levels, and thickness")
	}
	t := call.T
	if !(lower.Z1-lower.Z0 > 2*t && outer.Width() > 2*t && outer.Height() > 2*t &&
		!slices.ContainsFunc(pockets, func(p prismshell.BossRect) bool {
			return !(p.Width() > 2*t && p.Height() > 2*t &&
				p.U0 > outer.U0+2*t && p.V0 > outer.V0+2*t && p.U1 < outer.U1-2*t && p.V1 < outer.V1-2*t)
		})) {
		return refuse("has insufficient floor, outer-wall, pocket, or cavity clearance")
	}
	inner := outer.Inset(t)
	lowerZ := lower.Z1 - t
	cavityBottomZ, cavityTopZ := lower.Z0+t, upper.Z1
	if closed || bottomOpen {
		if upper.Z1-upper.Z0 <= t {
			return refuse("has a pocket no deeper than the kept top's wall")
		}
		cavityTopZ = upper.Z1 - t
		if proofbound.ExactSumRound(cavityTopZ, upper.Z1, -t) != 0 {
			return refuse("needs an exactly represented cavity ceiling")
		}
	}
	if proofbound.ExactSumRound(lowerZ, lower.Z1, -t) != 0 ||
		proofbound.ExactSumRound(lower.Z0+t, lower.Z0, t) != 0 ||
		proofbound.ExactSumRound(lower.Z1-lower.Z0, lower.Z1, -lower.Z0) != 0 ||
		proofbound.ExactSumRound(upper.Z1-upper.Z0, upper.Z1, -upper.Z0) != 0 ||
		!prismshell.BossRectArithmeticExact(outer, t) ||
		slices.ContainsFunc(pockets, func(p prismshell.BossRect) bool { return !prismshell.BossRectArithmeticExact(p, t) }) {
		return refuse("needs exactly represented offset coordinates")
	}
	budget := proofbound.NewWorkBudget(ctx)
	sites := make([]prismshell.PocketShellSite, n)
	for i, pocket := range pockets {
		rounded, why, err := pocketWall(budget, pocket, t)
		if err != nil {
			return nil, true, err
		}
		if why != "" {
			return refuse(why)
		}
		sites[i] = prismshell.PocketShellSite{Pocket: pocket, Rounded: rounded}
	}
	capIdx := -1
	if !closed {
		capZ, capName := upper.Z1, "top cap"
		if bottomOpen {
			capZ, capName = lower.Z0, "bottom cap"
		}
		var why string
		if capIdx, why = soleCap(view.Faces, sp.Frame, capZ, !bottomOpen, capName); why != "" {
			return refuse(why)
		}
	}
	outerRim, err := annulus(ctx, outer.Profile(), inner.Profile())
	if err != nil {
		return nil, true, err
	}
	r := newRecord(sp, view, capIdx, 6+14*n)
	outerFaceCount := len(r.p.Faces)
	if bottomOpen {
		cavityBottomZ = lower.Z0
		r.plane(outerRim, lower.Z0, false)
	} else {
		r.plane(inner.Profile(), cavityBottomZ, true)
	}
	r.walls(inner.Profile(), cavityBottomZ, cavityTopZ, true)
	if closed || bottomOpen {
		ceiling := inner.Profile()
		for _, site := range sites {
			hole, err := offset2d.ReverseLoopRecordContext(ctx, site.Rounded.Outer)
			if err != nil {
				return nil, true, err
			}
			ceiling.Holes = append(ceiling.Holes, hole)
		}
		r.plane(ceiling, cavityTopZ, false)
	} else {
		r.plane(outerRim, upper.Z1, true)
		for _, site := range sites {
			pocketRim, err := annulus(ctx, site.Rounded, site.Pocket.Profile())
			if err != nil {
				return nil, true, err
			}
			r.plane(pocketRim, upper.Z1, true)
		}
	}
	for i, site := range sites {
		r.walls(site.Rounded, lower.Z1, cavityTopZ, false)
		sites[i].FloorFace = r.plane(site.Pocket.Profile(), lowerZ, false)
	}
	r.p.PocketShell = &prismshell.PocketShellBand{Outer: outer, Pocket: sites[0].Pocket, Inner: inner,
		Rounded: sites[0].Rounded, FloorFace: sites[0].FloorFace, More: sites[1:],
		Z0: lower.Z0, FloorZ: lower.Z1, TopZ: upper.Z1, LowerZ: lowerZ, T: t,
		CavityBottomZ: cavityBottomZ, CavityTopZ: cavityTopZ, OuterFaceCount: outerFaceCount, Closed: closed,
		Frame: sp.Frame}
	return r.build(ctx, env)
}

// pocketWall is pocket's outline moved outward by t, the side of the wall kept round it. A non-empty second result
// is the refusal reason: the offset is inexact, or its floor rounding would not end on the pocket's own outline.
func pocketWall(budget *proofbound.WorkBudget, pocket prismshell.BossRect, t float64) (momentinput.Profile, string, error) {
	rounded, err := offset2d.OffsetProfile(budget, pocket.Profile(), -1, t, offset2d.ShellTol)
	if err != nil {
		return momentinput.Profile{}, "", err
	}
	delta, err := offset2d.OffsetSectionDelta(budget, pocket.Profile(), -1, t, 0, offset2d.ShellTol)
	if err != nil {
		return momentinput.Profile{}, "", err
	}
	if delta != 0 {
		return momentinput.Profile{}, "needs an exact rounded-pocket offset", nil
	}
	read, err := breprecord.FilletLoopOf(budget, rounded.Outer, t, 0, "pocket floor", freeform.NewFreeformWork())
	if err != nil {
		return momentinput.Profile{}, "", err
	}
	joins, err := filletband.OffsetJoins(budget, read.Walks, t, 0, offset2d.ShellTol)
	if err != nil {
		return momentinput.Profile{}, "", err
	}
	collapsed, err := filletband.OffsetLoop(budget, read.Walks, joins, t, offset2d.ShellTol)
	if err != nil {
		return momentinput.Profile{}, "", err
	}
	if len(read.Walks) != 8 ||
		!brepgeom.LoopsEqual(sectionrecord.LoopRecord{Segments: collapsed}, pocket.Profile().Outer) {
		return momentinput.Profile{}, "does not collapse to the source pocket floor", nil
	}
	for _, walk := range read.Walks {
		if walk.IsCircular() && !filletband.SphereWalk(walk, t) {
			return momentinput.Profile{}, "has a non-spherical floor corner", nil
		}
	}
	return rounded, "", nil
}

// counterbore accepts exactly two coaxial whole-circle holes in one
// rectangular plate, with the larger hole at the removed cap. It reads only
// the stacked Cut record and refuses any offset it cannot represent exactly.
func counterbore(ctx context.Context, env topo.Env, sp stackedrecord.Payload, view breprecord.Payload,
	call Call) (*topo.Body, bool, error) {
	if !twoSlabs(sp) {
		return nil, false, nil
	}
	a, b := sp.Slabs[0], sp.Slabs[1]
	lo, hi := a.Regions[0], b.Regions[0]
	if !brepgeom.LoopsEqual(lo.Outer, hi.Outer) {
		return nil, false, nil
	}
	plate, ok := prismshell.RecordedBossRect(momentinput.Profile{Outer: lo.Outer})
	if !ok {
		return nil, false, nil
	}
	lower, ok, err := prismshell.CounterboreHoleCircle(ctx, lo)
	if err != nil || !ok {
		return nil, false, err
	}
	upper, ok, err := prismshell.CounterboreHoleCircle(ctx, hi)
	if err != nil || !ok {
		return nil, false, err
	}
	if lower.Center != upper.Center || lower.Radius == upper.Radius || !call.Inward || call.Removed != 1 {
		return nil, false, nil
	}
	top := upper.Radius > lower.Radius
	if top && !call.CapEnd || !top && !call.CapStart {
		return nil, false, nil
	}
	refuse := func(why string) (*topo.Body, bool, error) {
		return nil, true, fmt.Errorf("%w: coaxial counterbore shell %s", decaderr.ErrUnsupported, why)
	}
	if !exactSlabs(sp, call.TDelta) {
		return refuse("requires exact slab sections, levels, and thickness")
	}
	small, large := lower, upper
	farZ, nearZ, sign := a.Z0, b.Z1, 1.0
	if !top {
		small, large = upper, lower
		farZ, nearZ, sign = b.Z1, a.Z0, -1
	}
	stepZ, t := a.Z1, call.T
	farH, nearH := sign*(stepZ-farZ), sign*(nearZ-stepZ)
	if !(t > 0 && farH > 2*t && nearH > 0 && plate.Width() > 2*t && plate.Height() > 2*t) {
		return refuse("has insufficient floor, counterbore depth, or outer wall")
	}
	inset := plate.Inset(t)
	smallR, largeR := small.Radius+t, large.Radius+t
	c := small.Center
	if !(smallR < large.Radius &&
		c.U-largeR > inset.U0 && c.U+largeR < inset.U1 &&
		c.V-largeR > inset.V0 && c.V+largeR < inset.V1) {
		return refuse("has insufficient shoulder or bore-to-wall clearance")
	}
	farInnerZ, capZ := farZ+sign*t, stepZ-sign*t
	if proofbound.ExactSumRound(smallR, small.Radius, t) != 0 ||
		proofbound.ExactSumRound(largeR, large.Radius, t) != 0 ||
		proofbound.ExactSumRound(farInnerZ, farZ, sign*t) != 0 ||
		proofbound.ExactSumRound(capZ, stepZ, -sign*t) != 0 ||
		proofbound.ExactSumRound(farH, stepZ*sign, -farZ*sign) != 0 ||
		proofbound.ExactSumRound(nearH, nearZ*sign, -stepZ*sign) != 0 ||
		!prismshell.BossRectArithmeticExact(plate, t) {
		return refuse("needs exactly represented offset coordinates")
	}
	for _, radius := range []float64{small.Radius, large.Radius, smallR, largeR} {
		if proofbound.ExactSumRound(c.U-radius, c.U, -radius) != 0 ||
			proofbound.ExactSumRound(c.U+radius, c.U, radius) != 0 ||
			proofbound.ExactSumRound(c.V-radius, c.V, -radius) != 0 ||
			proofbound.ExactSumRound(c.V+radius, c.V, radius) != 0 {
			return refuse("needs exactly represented circle extents")
		}
	}
	openingOutward := sign > 0
	openingIndex, why := soleCap(view.Faces, sp.Frame, nearZ, openingOutward, "opening cap")
	if why != "" {
		return refuse(why)
	}
	smallExpanded, ok := resizedCircle(small.Outer, smallR)
	if !ok {
		return refuse("has no authenticated smaller circle")
	}
	largeExpanded, ok := resizedCircle(large.Outer, largeR)
	if !ok {
		return refuse("has no authenticated larger circle")
	}
	r := newRecord(sp, view, openingIndex, 15)
	floor, err := annulus(ctx, inset.Profile(), smallExpanded)
	if err != nil {
		return nil, true, err
	}
	r.plane(floor, farInnerZ, openingOutward)
	r.walls(inset.Profile(), farInnerZ, nearZ, true)
	outerRim, err := annulus(ctx, plate.Profile(), inset.Profile())
	if err != nil {
		return nil, true, err
	}
	r.plane(outerRim, nearZ, openingOutward)
	r.walls(smallExpanded, farInnerZ, capZ, false)
	under, err := annulus(ctx, large.Outer, smallExpanded)
	if err != nil {
		return nil, true, err
	}
	floorFace := r.plane(under, capZ, !openingOutward)
	r.walls(largeExpanded, stepZ, nearZ, false)
	innerRim, err := annulus(ctx, largeExpanded, large.Outer)
	if err != nil {
		return nil, true, err
	}
	r.plane(innerRim, nearZ, openingOutward)
	r.p.PocketShell = &prismshell.PocketShellBand{Outer: plate, Inner: inset, Rounded: largeExpanded,
		FloorZ: stepZ, LowerZ: capZ, TopZ: nearZ, Z0: farZ, T: t, FloorFace: floorFace, Frame: sp.Frame,
		Round: &prismshell.CounterboreShellRound{Small: small, Large: large, Plate: plate, Inset: inset,
			FarZ: farZ, StepZ: stepZ, NearZ: nearZ, Sign: sign, T: t, Center: c, Frame: sp.Frame}}
	return r.build(ctx, env)
}
