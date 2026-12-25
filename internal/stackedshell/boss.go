package stackedshell

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/prismshell"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// rectBoss handles only the exact two-slab, nested rectangular case, open at
// its cap end, open at its cap start (the plate bottom) or, with no removed
// face, closed. An unrelated stack falls through to the ordinary Shell route.
func rectBoss(ctx context.Context, env topo.Env, sp stackedrecord.Payload, view breprecord.Payload,
	call Call) (*topo.Body, bool, error) {
	if !twoSlabs(sp) {
		return nil, false, nil
	}
	plate, pOK := prismshell.RecordedBossRect(sp.Slabs[0].Regions[0])
	boss, bOK := prismshell.RecordedBossRect(sp.Slabs[1].Regions[0])
	if !pOK || !bOK || !(boss.U0 > plate.U0 && boss.V0 > plate.V0 && boss.U1 < plate.U1 && boss.V1 < plate.V1) {
		return nil, false, nil
	}
	closed := call.Removed == 0
	bottomOpen := call.CapStart
	if !call.Inward || (!closed && !call.CapEnd && !bottomOpen) {
		return nil, false, nil
	}
	refuse := func(why string) (*topo.Body, bool, error) {
		return nil, true, fmt.Errorf("%w: stacked boss shell %s", decaderr.ErrUnsupported, why)
	}
	if !exactSlabs(sp, call.TDelta) {
		return refuse("requires exact slab sections, levels, and thickness")
	}
	a, b := sp.Slabs[0], sp.Slabs[1]
	t := call.T
	if !(a.Z1-a.Z0 > 2*t && boss.Width() > 2*t && boss.Height() > 2*t &&
		boss.U0 > plate.U0+t && boss.V0 > plate.V0+t && boss.U1 < plate.U1-t && boss.V1 < plate.V1-t) {
		// a.Z1-a.Z0 > 2t is stricter than the bottom-open geometry needs; it
		// is kept so every arm shares one exactness gate.
		return refuse("has insufficient plate thickness, wall, or root clearance")
	}
	if (closed || bottomOpen) && b.Z1-b.Z0 <= t {
		return refuse("has no cavity below the kept boss roof")
	}
	lower, upper := plate.Inset(t), boss.Inset(t)
	lowerZ := a.Z1 - t
	cavityTopZ, cavityBottomZ := b.Z1, a.Z0+t
	if bottomOpen {
		cavityBottomZ = a.Z0
	}
	if closed || bottomOpen {
		cavityTopZ = b.Z1 - t
		if proofbound.ExactSumRound(cavityTopZ, b.Z1, -t) != 0 {
			return refuse("needs an exactly represented cavity ceiling")
		}
	}
	if proofbound.ExactSumRound(lowerZ, a.Z1, -t) != 0 ||
		proofbound.ExactSumRound(a.Z0+t, a.Z0, t) != 0 ||
		proofbound.ExactSumRound(a.Z1-a.Z0, a.Z1, -a.Z0) != 0 ||
		proofbound.ExactSumRound(b.Z1-b.Z0, b.Z1, -b.Z0) != 0 ||
		proofbound.ExactSumRound(a.Z1-a.Z0-2*t, a.Z1, -a.Z0, -t, -t) != 0 ||
		!prismshell.BossRectArithmeticExact(plate, t) || !prismshell.BossRectArithmeticExact(boss, t) {
		return refuse("needs exactly represented offset coordinates")
	}
	// The source view has one top cap and one bottom cap. All faces but the
	// removed cap keep their recorded geometry; the result gets new
	// face(k)/wall(k) roles on rebuild. The removed cap is the top cap, the bottom cap when bottomOpen, and
	// none when closed.
	capZ, capOutward, capName := b.Z1, true, "top cap"
	if bottomOpen {
		capZ, capOutward, capName = a.Z0, false, "bottom cap"
	}
	capIdx, why := soleCap(view.Faces, capZ, capOutward, capName)
	if why != "" {
		return refuse(why)
	}
	if closed {
		capIdx = -1
	}
	r := newRecord(sp, view, capIdx, 16)
	outerFaceCount := len(r.p.Faces)
	if bottomOpen {
		// The cavity runs through the plate bottom: one annulus rim between
		// the plate outline and the lower inset replaces the cavity floor.
		rim, err := annulus(ctx, plate.Profile(), lower.Profile())
		if err != nil {
			return nil, true, err
		}
		r.plane(rim, a.Z0, false)
	} else {
		r.plane(lower.Profile(), cavityBottomZ, true)
	}
	r.walls(lower.Profile(), cavityBottomZ, lowerZ, true)
	ledge, err := annulus(ctx, lower.Profile(), boss.Profile())
	if err != nil {
		return nil, true, err
	}
	ledgeFace := r.plane(ledge, lowerZ, false)
	r.walls(upper.Profile(), b.Z0, cavityTopZ, true)
	if closed || bottomOpen {
		r.plane(upper.Profile(), cavityTopZ, false)
	} else {
		rim, err := annulus(ctx, boss.Profile(), upper.Profile())
		if err != nil {
			return nil, true, err
		}
		r.plane(rim, b.Z1, true)
	}
	r.p.BossShell = &prismshell.BossShellBand{Plate: plate, Boss: boss, Lower: lower, Upper: upper,
		Z0: a.Z0, InterfaceZ: a.Z1, TopZ: b.Z1, CavityTopZ: cavityTopZ,
		CavityBottomZ: cavityBottomZ, LowerZ: lowerZ, T: t, LedgeFace: ledgeFace, Frame: sp.Frame,
		OuterFaceCount: outerFaceCount, Closed: closed}
	return r.build(ctx, env)
}

// roundBoss admits whole-circle bosses of one height on a rectangular plate,
// open at a single boss's cap end or at the cap start (the plate bottom). Every
// offset and level must be exactly represented, and the bosses clear of each
// other.
func roundBoss(ctx context.Context, env topo.Env, sp stackedrecord.Payload, view breprecord.Payload,
	call Call) (*topo.Body, bool, error) {
	if len(sp.Slabs) != 2 || len(sp.Slabs[0].Regions) != 1 || len(sp.Slabs[1].Regions) == 0 {
		return nil, false, nil
	}
	plate, ok := prismshell.RecordedBossRect(sp.Slabs[0].Regions[0])
	if !ok {
		return nil, false, nil
	}
	circles := make([]prismshell.RoundBossCircle, len(sp.Slabs[1].Regions))
	for i, region := range sp.Slabs[1].Regions {
		if circles[i], ok = prismshell.RecordedBossCircle(region); !ok {
			return nil, false, nil
		}
	}
	bottomOpen := call.CapStart
	if !call.Inward || !call.CapEnd && !bottomOpen {
		return nil, false, nil
	}
	refuse := func(why string) (*topo.Body, bool, error) {
		return nil, true, fmt.Errorf("%w: round stacked-boss shell %s", decaderr.ErrUnsupported, why)
	}
	if !exactSlabs(sp, call.TDelta) {
		return refuse("requires exact slab sections, levels, and thickness")
	}
	a, b := sp.Slabs[0], sp.Slabs[1]
	t := call.T
	if !(t > 0 && a.Z1-a.Z0 > 2*t) {
		return refuse("has insufficient floor, wall, or root clearance")
	}
	lowerZ := a.Z1 - t
	cavityBottomZ, cavityTopZ := a.Z0+t, b.Z1
	capZ, capName := b.Z1, "top cap"
	if bottomOpen {
		if b.Z1-b.Z0 <= t {
			return refuse("has no cavity below the kept boss roof")
		}
		cavityBottomZ, cavityTopZ = a.Z0, b.Z1-t
		if proofbound.ExactSumRound(cavityTopZ, b.Z1, -t) != 0 {
			return refuse("needs an exactly represented cavity ceiling")
		}
		capZ, capName = a.Z0, "bottom cap"
	}
	if proofbound.ExactSumRound(lowerZ, a.Z1, -t) != 0 ||
		proofbound.ExactSumRound(a.Z0+t, a.Z0, t) != 0 ||
		proofbound.ExactSumRound(a.Z1-a.Z0, a.Z1, -a.Z0) != 0 ||
		proofbound.ExactSumRound(b.Z1-b.Z0, b.Z1, -b.Z0) != 0 ||
		proofbound.ExactSumRound(a.Z1-a.Z0-2*t, a.Z1, -a.Z0, -t, -t) != 0 ||
		!prismshell.BossRectArithmeticExact(plate, t) {
		return refuse("needs exactly represented offset coordinates")
	}
	for i := range circles {
		if err := ctx.Err(); err != nil {
			return nil, true, err
		}
		if why := insetRoundBoss(circles, i, plate, t); why != "" {
			return refuse(why)
		}
	}
	capIdx, why := soleCap(view.Faces, capZ, !bottomOpen, capName)
	if why != "" {
		return refuse(why)
	}
	r := newRecord(sp, view, capIdx, 8+3*len(circles))
	lower := plate.Inset(t)
	if bottomOpen {
		rim, err := annulus(ctx, plate.Profile(), lower.Profile())
		if err != nil {
			return nil, true, err
		}
		r.plane(rim, a.Z0, false)
	} else {
		r.plane(lower.Profile(), cavityBottomZ, true)
	}
	r.walls(lower.Profile(), cavityBottomZ, lowerZ, true)
	ledge := lower.Profile()
	for _, circle := range circles {
		hole, err := offset2d.ReverseLoopRecordContext(ctx, circle.Outer.Outer)
		if err != nil {
			return nil, true, err
		}
		ledge.Holes = append(ledge.Holes, hole)
	}
	ledgeFace := r.plane(ledge, lowerZ, false)
	for _, circle := range circles {
		r.walls(circle.Inner, b.Z0, cavityTopZ, true)
		if bottomOpen {
			r.plane(circle.Inner, cavityTopZ, false)
			continue
		}
		rim, err := annulus(ctx, circle.Outer, circle.Inner)
		if err != nil {
			return nil, true, err
		}
		r.plane(rim, b.Z1, true)
	}
	r.p.BossShell = &prismshell.BossShellBand{Plate: plate, Lower: lower, Rounds: circles,
		Z0: a.Z0, InterfaceZ: a.Z1, TopZ: b.Z1, CavityTopZ: cavityTopZ, LowerZ: lowerZ, CavityBottomZ: cavityBottomZ,
		T: t, LedgeFace: ledgeFace, Frame: sp.Frame}
	return r.build(ctx, env)
}

// insetRoundBoss sets circles[i].Inner, the circle's inset by t. A non-empty
// result is the refusal reason: the circle does not lie strictly inside the
// plate's inset rectangle and clear of every earlier circle, or its inset or its
// extents are not exactly represented.
func insetRoundBoss(circles []prismshell.RoundBossCircle, i int, plate prismshell.BossRect, t float64) string {
	rad, c := circles[i].Radius, circles[i].Center
	if !(rad > t && c.U-rad > plate.U0+t && c.U+rad < plate.U1-t &&
		c.V-rad > plate.V0+t && c.V+rad < plate.V1-t) {
		return "has insufficient floor, wall, or root clearance"
	}
	if proofbound.ExactSumRound(rad-t, rad, -t) != 0 {
		return "needs exactly represented offset coordinates"
	}
	for _, x := range []float64{c.U, c.V} {
		if proofbound.ExactSumRound(x-rad, x, -rad) != 0 || proofbound.ExactSumRound(x+rad, x, rad) != 0 {
			return "needs exactly represented circle extents"
		}
	}
	for _, o := range circles[:i] {
		// The extents are exact, so boxes that are apart prove the circles are.
		if o.Center.U+o.Radius < c.U-rad || c.U+rad < o.Center.U-o.Radius ||
			o.Center.V+o.Radius < c.V-rad || c.V+rad < o.Center.V-o.Radius {
			continue
		}
		if !circlesApart(o, circles[i]) {
			return "needs bosses clear of each other"
		}
	}
	inner, ok := resizedCircle(circles[i].Outer, rad-t)
	if !ok {
		return "has no recorded whole-circle boundary"
	}
	circles[i].Inner = inner
	return ""
}

// circlesApart reports whether the centres of a and b lie farther apart than
// the sum of their radii, exactly.
func circlesApart(a, b prismshell.RoundBossCircle) bool {
	diff := func(x, y float64) *big.Rat { return new(big.Rat).Sub(proofarith.FloatRat(x), proofarith.FloatRat(y)) }
	du, dv := diff(a.Center.U, b.Center.U), diff(a.Center.V, b.Center.V)
	reach := new(big.Rat).Add(proofarith.FloatRat(a.Radius), proofarith.FloatRat(b.Radius))
	return new(big.Rat).Add(du.Mul(du, du), dv.Mul(dv, dv)).Cmp(reach.Mul(reach, reach)) > 0
}
