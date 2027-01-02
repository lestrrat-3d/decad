package stackedshell

import (
	"context"
	"fmt"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/prismshell"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// rectBoss handles the exact two-slab case of rectangular bosses of one height strictly inside an orthogonal
// plate, open at a single boss's cap end, open at its cap start (the plate bottom) or, with no removed
// face, closed. The slab's regions are apart, so no two bosses' cavity walls meet. An unrelated stack falls through to
// the ordinary Shell route.
func rectBoss(ctx context.Context, env topo.Env, sp stackedrecord.Payload, view breprecord.Payload,
	call Call) (*topo.Body, bool, error) {
	if len(sp.Slabs) != 2 || len(sp.Slabs[0].Regions) != 1 || len(sp.Slabs[1].Regions) == 0 {
		return nil, false, nil
	}
	source := sp.Slabs[0].Regions[0]
	plate, rectangular := prismshell.RecordedBossRect(source)
	bosses := make([]prismshell.BossRect, len(sp.Slabs[1].Regions))
	for i, region := range sp.Slabs[1].Regions {
		var ok bool
		if bosses[i], ok = prismshell.RecordedBossRect(region); !ok {
			return nil, false, nil
		}
		if b := bosses[i]; rectangular && !(b.U0 > plate.U0 && b.V0 > plate.V0 && b.U1 < plate.U1 && b.V1 < plate.V1) {
			// One boss alone may stand flush with one side of the plate, or with two adjacent ones.
			if _, ok := flushSides(plate, b); !ok || len(bosses) != 1 {
				return nil, false, nil
			}
		}
		// Bosses that touch share a point of the ledge, which no face loop here records.
		for _, o := range bosses[:i] {
			b := bosses[i]
			if b.U0 <= o.U1 && o.U0 <= b.U1 && b.V0 <= o.V1 && o.V0 <= b.V1 {
				return nil, false, nil
			}
		}
	}
	closed := call.Removed == 0
	bottomOpen := call.CapStart
	if !call.Inward || (!closed && !call.CapEnd && !bottomOpen) {
		return nil, false, nil
	}
	var flush [4]bool
	isFlush := false
	if rectangular && len(bosses) == 1 {
		flush, isFlush = flushSides(plate, bosses[0])
	}
	refuse := func(why string) (*topo.Body, bool, error) {
		// A flush boss this construction does not hold keeps the next route's answer.
		if !rectangular || isFlush {
			return nil, false, nil
		}
		return nil, true, fmt.Errorf("%w: stacked boss shell %s", decaderr.ErrUnsupported, why)
	}
	if !exactSlabs(sp, call.TDelta) {
		return refuse("requires exact slab sections, levels, and thickness")
	}
	a, b := sp.Slabs[0], sp.Slabs[1]
	t := call.T
	// a.Z1-a.Z0 > 2t is stricter than the bottom-open geometry needs; it
	// is kept so every arm shares one exactness gate.
	if !(a.Z1-a.Z0 > 2*t) || slices.ContainsFunc(bosses, func(b prismshell.BossRect) bool {
		return !(b.Width() > 2*t && b.Height() > 2*t) ||
			rectangular && !isFlush && !(b.U0 > plate.U0+t && b.V0 > plate.V0+t && b.U1 < plate.U1-t && b.V1 < plate.V1-t)
	}) || isFlush && !flushRoom(plate, bosses[0], flush, t) {
		return refuse("has insufficient plate thickness, wall, or root clearance")
	}
	if (closed || bottomOpen) && b.Z1-b.Z0 <= t {
		return refuse("has no cavity below the kept boss roof")
	}
	lower := plate.Inset(t)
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
		rectangular && !prismshell.BossRectArithmeticExact(plate, t) ||
		slices.ContainsFunc(bosses, func(b prismshell.BossRect) bool { return !prismshell.BossRectArithmeticExact(b, t) }) {
		return refuse("needs exactly represented offset coordinates")
	}
	outside, inside := plate.Profile(), lower.Profile()
	if !rectangular {
		inset, ok, err := orthogonalBossInset(ctx, source, bosses, t)
		if err != nil || !ok {
			return nil, false, err
		}
		outside, inside = source, inset
	}
	// The source view has one top cap for each boss and one bottom cap. All faces but the
	// removed cap keep their recorded geometry; the result gets new
	// face(k)/wall(k) roles on rebuild. The removed cap is the top cap, the bottom cap when bottomOpen, and
	// none when closed.
	capZ, capOutward, capName := b.Z1, true, "top cap"
	if bottomOpen {
		capZ, capOutward, capName = a.Z0, false, "bottom cap"
	}
	// A top opening removes every boss top, a bottom one the one bottom cap.
	caps := 1
	if !bottomOpen {
		caps = len(bosses)
	}
	removed := func(f breprecord.Face) bool {
		return !closed && f.Planar() && f.Outward == capOutward && f.Z0 == capZ
	}
	found := 0
	for _, f := range view.Faces {
		if removed(f) {
			found++
		}
	}
	if !closed && found != caps {
		return refuse(fmt.Sprintf("has %d faces at its %s, expected %d", found, capName, caps))
	}
	r := newRecord(sp, view, -1, 6+10*len(bosses))
	r.p.Faces = slices.DeleteFunc(r.p.Faces, removed)
	outerFaceCount := len(r.p.Faces)
	if bottomOpen {
		// The cavity runs through the plate bottom: one annulus rim between
		// the plate outline and the lower inset replaces the cavity floor.
		rim, err := annulus(ctx, momentinput.Profile{Outer: outside.Outer}, momentinput.Profile{Outer: inside.Outer})
		if err != nil {
			return nil, true, err
		}
		r.plane(rim, a.Z0, false)
		for i, hole := range inside.Holes {
			post, err := offset2d.ReverseLoopRecordContext(ctx, hole)
			if err != nil {
				return nil, true, err
			}
			r.plane(momentinput.Profile{Outer: post, Holes: []sectionrecord.LoopRecord{outside.Holes[i]}}, a.Z0, false)
		}
	} else {
		r.plane(inside, cavityBottomZ, true)
	}
	for k, seg := range inside.Outer.Segments {
		// A flush side's wall is the notched face appended with its boss.
		if !isFlush || !flush[k] {
			r.walls(momentinput.Profile{Outer: sectionrecord.LoopRecord{Segments: []sectionrecord.CurveSegment{seg}}},
				cavityBottomZ, lowerZ, true)
		}
	}
	for _, hole := range inside.Holes {
		r.walls(momentinput.Profile{Outer: hole}, cavityBottomZ, lowerZ, true)
	}
	ledge := momentinput.Profile{Outer: inside.Outer}
	for _, boss := range bosses {
		hole, err := offset2d.ReverseLoopRecordContext(ctx, boss.Profile().Outer)
		if err != nil {
			return nil, true, err
		}
		ledge.Holes = append(ledge.Holes, hole)
	}
	ledge.Holes = append(ledge.Holes, inside.Holes...)
	var chain *prismshell.FlushBoss
	if isFlush {
		var ok bool
		var err error
		if chain, ok, err = flushChains(ctx, lower, bosses[0], flush, t); !ok || err != nil {
			return nil, false, err
		}
		first, n, _ := openRun(flush)
		gc := rectCorners(chain.Root)
		ledge = momentinput.Profile{Outer: besideCut(lower, chain.Side, gc[first], gc[(first+n)%4], first, n)}
	}
	ledgeFace := r.plane(ledge, lowerZ, false)
	rects := make([]prismshell.BossShellRect, len(bosses))
	for i, boss := range bosses {
		upper := boss.Inset(t)
		rects[i] = prismshell.BossShellRect{Boss: boss, Upper: upper, Flush: chain}
		if chain == nil {
			r.walls(upper.Profile(), b.Z0, cavityTopZ, true)
		} else if ok := r.flushWalls(sp, lower, upper, chain, flush,
			[4]float64{cavityBottomZ, lowerZ, b.Z0, cavityTopZ}, t); !ok {
			return nil, false, nil
		}
		if closed || bottomOpen {
			r.plane(upper.Profile(), cavityTopZ, false)
			continue
		}
		rim, err := annulus(ctx, boss.Profile(), upper.Profile())
		if err != nil {
			return nil, true, err
		}
		r.plane(rim, b.Z1, true)
	}
	r.p.BossShell = &prismshell.BossShellBand{Plate: plate, Lower: lower, Rects: rects,
		Z0: a.Z0, InterfaceZ: a.Z1, TopZ: b.Z1, CavityTopZ: cavityTopZ,
		CavityBottomZ: cavityBottomZ, LowerZ: lowerZ, T: t, LedgeFace: ledgeFace, Frame: sp.Frame,
		OuterFaceCount: outerFaceCount, Closed: closed}
	if !rectangular {
		r.p.BossShell.PlateSections = &prismshell.BossPlateSections{Outer: outside, Inner: inside}
	}
	return r.build(ctx, env)
}

// roundBoss admits whole-circle bosses of one height on a rectangular plate,
// open at a single boss's cap end, open at the cap start (the plate bottom) or,
// with no removed face, closed. The
// plate may have whole-circle through holes, each of which leaves a post in the
// cavity. Every offset radius and level must be exactly represented, and the bosses and
// posts clear of each other.
func roundBoss(ctx context.Context, env topo.Env, sp stackedrecord.Payload, view breprecord.Payload,
	call Call) (*topo.Body, bool, error) {
	if len(sp.Slabs) != 2 || len(sp.Slabs[0].Regions) != 1 || len(sp.Slabs[1].Regions) == 0 {
		return nil, false, nil
	}
	outline := sp.Slabs[0].Regions[0]
	holes := outline.Holes
	outline.Holes = nil
	plate, ok := prismshell.RecordedBossRect(outline)
	if !ok {
		return nil, false, nil
	}
	posts := make([]prismshell.RoundPost, len(holes))
	for i, hole := range holes {
		loop, err := offset2d.ReverseLoopRecordContext(ctx, hole)
		if err != nil {
			return nil, false, err
		}
		if posts[i].Hole, ok = prismshell.RecordedBossCircle(momentinput.Profile{Outer: loop}); !ok {
			return nil, false, nil
		}
	}
	circles := make([]prismshell.RoundBossCircle, len(sp.Slabs[1].Regions))
	for i, region := range sp.Slabs[1].Regions {
		if circles[i], ok = prismshell.RecordedBossCircle(region); !ok {
			return nil, false, nil
		}
	}
	closed, bottomOpen := call.Removed == 0, call.CapStart
	// Only one round boss's top opens here; several together are another route's.
	if !call.Inward || !closed && (!call.CapEnd || call.Removed != 1) && !bottomOpen {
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
	if closed || bottomOpen {
		if b.Z1-b.Z0 <= t {
			return refuse("has no cavity below the kept boss roof")
		}
		cavityTopZ = b.Z1 - t
		if proofbound.ExactSumRound(cavityTopZ, b.Z1, -t) != 0 {
			return refuse("needs an exactly represented cavity ceiling")
		}
	}
	if bottomOpen {
		cavityBottomZ, capZ, capName = a.Z0, a.Z0, "bottom cap"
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
	for i := range posts {
		if err := ctx.Err(); err != nil {
			return nil, true, err
		}
		if why := postAround(posts, i, circles, plate, t); why != "" {
			return refuse(why)
		}
	}
	capIdx := -1
	if !closed {
		var why string
		if capIdx, why = soleCap(view.Faces, sp.Frame, capZ, !bottomOpen, capName); why != "" {
			return refuse(why)
		}
	}
	r := newRecord(sp, view, capIdx, 8+3*len(circles)+2*len(posts))
	outerFaceCount := len(r.p.Faces)
	postHoles := make([]sectionrecord.LoopRecord, len(posts))
	for i, post := range posts {
		var err error
		if postHoles[i], err = offset2d.ReverseLoopRecordContext(ctx, post.Wall.Outer.Outer); err != nil {
			return nil, true, err
		}
	}
	lower := plate.Inset(t)
	if bottomOpen {
		rim, err := annulus(ctx, plate.Profile(), lower.Profile())
		if err != nil {
			return nil, true, err
		}
		r.plane(rim, a.Z0, false)
		for _, post := range posts {
			rim, err := annulus(ctx, post.Wall.Outer, post.Hole.Outer)
			if err != nil {
				return nil, true, err
			}
			r.plane(rim, a.Z0, false)
		}
	} else {
		floor := lower.Profile()
		floor.Holes = postHoles
		r.plane(floor, cavityBottomZ, true)
	}
	r.walls(lower.Profile(), cavityBottomZ, lowerZ, true)
	for _, post := range posts {
		r.walls(post.Wall.Outer, cavityBottomZ, lowerZ, false)
	}
	ledge := lower.Profile()
	for _, circle := range circles {
		hole, err := offset2d.ReverseLoopRecordContext(ctx, circle.Outer.Outer)
		if err != nil {
			return nil, true, err
		}
		ledge.Holes = append(ledge.Holes, hole)
	}
	ledge.Holes = append(ledge.Holes, postHoles...)
	ledgeFace := r.plane(ledge, lowerZ, false)
	for _, circle := range circles {
		r.walls(circle.Inner, b.Z0, cavityTopZ, true)
		if closed || bottomOpen {
			r.plane(circle.Inner, cavityTopZ, false)
			continue
		}
		rim, err := annulus(ctx, circle.Outer, circle.Inner)
		if err != nil {
			return nil, true, err
		}
		r.plane(rim, b.Z1, true)
	}
	r.p.BossShell = &prismshell.BossShellBand{Plate: plate, Lower: lower, Rounds: circles, Posts: posts,
		Z0: a.Z0, InterfaceZ: a.Z1, TopZ: b.Z1, CavityTopZ: cavityTopZ, LowerZ: lowerZ, CavityBottomZ: cavityBottomZ,
		T: t, LedgeFace: ledgeFace, Frame: sp.Frame, OuterFaceCount: outerFaceCount, Closed: closed}
	return r.build(ctx, env)
}

// insetRoundBoss sets circles[i].Inner, the circle's inset by t. A non-empty
// result is the refusal reason: the circle does not lie strictly inside the
// plate's inset rectangle and clear of every earlier circle, or its inset is not
// exactly represented.
func insetRoundBoss(circles []prismshell.RoundBossCircle, i int, plate prismshell.BossRect, t float64) string {
	rad, c := circles[i].Radius, circles[i].Center
	if !(rad > t && insideInset(c, rad, plate, t)) {
		return "has insufficient floor, wall, or root clearance"
	}
	if proofbound.ExactSumRound(rad-t, rad, -t) != 0 {
		return "needs exactly represented offset coordinates"
	}
	for _, o := range circles[:i] {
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

// postAround sets posts[i].Wall, the hole's circle grown by t. A non-empty
// result is the refusal reason: the wall does not lie strictly inside the
// plate's inset rectangle and clear of every boss and every earlier post, or its
// radius is not exactly represented. A cavity point beside the wall is
// then exactly t from the hole, and no boss's root band reaches the wall.
func postAround(posts []prismshell.RoundPost, i int, bosses []prismshell.RoundBossCircle, plate prismshell.BossRect, t float64) string {
	hole := posts[i].Hole
	rad, c := hole.Radius+t, hole.Center
	if proofbound.ExactSumRound(rad, hole.Radius, t) != 0 {
		return "needs exactly represented offset coordinates"
	}
	outer, ok := resizedCircle(hole.Outer, rad)
	if !ok {
		return "has no recorded whole-circle boundary"
	}
	wall := prismshell.RoundBossCircle{Outer: outer, Center: c, Radius: rad}
	if !insideInset(c, rad, plate, t) {
		return "needs a wall around each hole clear of the plate's walls"
	}
	for _, boss := range bosses {
		if !circlesApart(boss, wall) {
			return "needs a wall around each hole clear of the bosses"
		}
	}
	for _, post := range posts[:i] {
		if !circlesApart(post.Wall, wall) {
			return "needs the walls around the holes clear of each other"
		}
	}
	posts[i].Wall = wall
	return ""
}

// insideInset reports whether the circle of radius rad about c lies strictly
// inside the plate's rectangle moved inward by t, exactly.
func insideInset(c sectionrecord.Point2, rad float64, plate prismshell.BossRect, t float64) bool {
	room := new(big.Rat).Add(proofarith.FloatRat(rad), proofarith.FloatRat(t))
	for _, axis := range [][3]float64{{plate.U0, c.U, plate.U1}, {plate.V0, c.V, plate.V1}} {
		lo, x, hi := proofarith.FloatRat(axis[0]), proofarith.FloatRat(axis[1]), proofarith.FloatRat(axis[2])
		if lo.Sub(x, lo).Cmp(room) <= 0 || hi.Sub(hi, x).Cmp(room) <= 0 {
			return false
		}
	}
	return true
}

// circlesApart reports whether the centres of a and b lie farther apart than
// the sum of their radii, exactly.
func circlesApart(a, b prismshell.RoundBossCircle) bool {
	diff := func(x, y float64) *big.Rat { return new(big.Rat).Sub(proofarith.FloatRat(x), proofarith.FloatRat(y)) }
	du, dv := diff(a.Center.U, b.Center.U), diff(a.Center.V, b.Center.V)
	reach := new(big.Rat).Add(proofarith.FloatRat(a.Radius), proofarith.FloatRat(b.Radius))
	return new(big.Rat).Add(du.Mul(du, du), dv.Mul(dv, dv)).Cmp(reach.Mul(reach, reach)) > 0
}
