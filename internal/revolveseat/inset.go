package revolveseat

import (
	"context"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// Inset is a straight prism less turned holes and with turned bosses, each through its caps or through its side walls
// (agent-docs/coplanar-contact-design.md §29.6). Where Host is set the body is that turned body instead, with the same
// parts in it, through its caps alone, and Prism is the ring of it that OnRing found around them.
type Inset struct {
	Prism  prismrecord.Payload
	Host   *Host
	Voids  []Part
	Bosses []Part
}

// Parts are the holes and then the bosses.
func (in Inset) Parts() []Part { return append(slices.Clip(in.Voids), in.Bosses...) }

// Part is one turned part: a hole's tool between the prism's caps, or a boss beyond one of them. It opens each cap whose
// Discs entry names a segment of its outer loop, first the start cap and then the end cap. An entry of -1 leaves the cap
// whole, and a hole with two of them is a cavity. The axis meets the prism's plane at centre. Every point of the tool
// between the caps is within reach of the axis, and every point of the tool at all within whole.
type Part struct {
	Turned revolveplan.Payload
	// Tool is the whole tool, which holds the same points of the prism as Turned. Its meridian has no cut ends, so an exact
	// reading can take it where it cannot take Turned.
	Tool  revolveplan.Payload
	Discs [2]int
	// Host is the box inside the prism that the part is proven in, whose sweep runs along the part's axis, and Covers are the
	// roles of the prism's faces that Discs open. For a part through the prism's caps Host is nil and stands for the prism.
	Host   *prismrecord.Payload
	Covers [2]string
	foot   footprint
	centre point
	reach  *big.Rat
	whole  *big.Rat
	// Leans says that the axis is the prism's to rounding only, as after a turn of 30 degrees. Turned and Tool then have a
	// placement of their own, and the charge of Turned's cut ends holds at every angle about the axis, not the same at each.
	Leans bool
	// Blurred says that Tool itself stands only within the charge of the tool meant, as after a rounded rim blend, so no
	// exact point reading takes it.
	Blurred bool
	// box holds the whole tool, by the axes of the prism's frame.
	box [3][2]*big.Rat
}

// Opens returns the role of the prism's face that the disc in Discs[c] opens.
func (v Part) Opens(c int) string {
	if v.Host != nil {
		return v.Covers[c]
	}
	return [2]string{provenance.RoleCapStart, provenance.RoleCapEnd}[c]
}

// By returns the prism whose cap lies on the face that Opens names.
func (v Part) By(prism prismrecord.Payload) prismrecord.Payload {
	if v.Host != nil {
		return *v.Host
	}
	return prism
}

// AddVoid returns in less the full Revolve tool, whose axis is square to the faces it goes through. origins names the prism's faces by role. ok is
// false when a condition fails or is not decided.
func (in Inset) AddVoid(ctx context.Context, tool *topo.Body, origins func(role string) []provenance.Ref) (Inset, bool, error) {
	return in.AddChargedVoid(ctx, tool, origins, 0)
}

// AddChargedVoid is AddVoid for a tool whose recorded meridian lies within move of the one it stands for. The part keeps
// that charge, and is proven clear by that much more.
func (in Inset) AddChargedVoid(ctx context.Context, tool *topo.Body, origins func(role string) []provenance.Ref, move float64) (Inset, bool, error) {
	v, ok, err := in.anyPart(ctx, meshbool.OpIntersect, tool, origins)
	if err == nil && ok && move != 0 {
		// The outline was cleared by the recorded reach, so it is cleared again by the charged one.
		ok = v.charge(move) && holds(v.By(in.Prism).Profile, v.centre, v.reach)
	}
	if err != nil || !ok || !apart(v, in.Voids, v.reach, false) || !apart(v, in.Bosses, v.whole, true) ||
		in.Host != nil && !holds(in.Prism.Profile, v.centre, v.whole) { // beyond the caps too, the host is near
		return Inset{}, false, err
	}
	in.Voids = append(slices.Clip(in.Voids), v)
	return in, true, nil
}

// charge gives v's meridian the displacement move and widens its reach and boxes by as much.
func (v *Part) charge(move float64) bool {
	m := ratOf(move)
	if m == nil {
		return false
	}
	v.Turned.SectionDelta = proofbound.AbsSumUpper(v.Turned.SectionDelta, move)
	v.Turned.SectionWhole, v.Turned.SectionCutsOnly = true, false
	v.reach, v.whole = new(big.Rat).Add(v.reach, m), new(big.Rat).Add(v.whole, m)
	for k := range v.box {
		v.box[k] = [2]*big.Rat{new(big.Rat).Sub(v.box[k][0], m), new(big.Rat).Add(v.box[k][1], m)}
	}
	return true
}

// AddBoss returns in joined with the full Revolve tool, which stands out of one flat face. The rest of
// the tool lies in the prism, so the join takes its part beyond that face alone. The answers are AddVoid's.
func (in Inset) AddBoss(ctx context.Context, tool *topo.Body, origins func(role string) []provenance.Ref) (Inset, bool, error) {
	v, ok, err := in.anyPart(ctx, meshbool.OpCut, tool, origins)
	if err != nil || !ok || !apart(v, in.Voids, v.whole, false) || !apart(v, in.Bosses, v.whole, true) ||
		v.Host == nil && !holds(in.Prism.Profile, v.centre, v.whole) {
		return Inset{}, false, err
	}
	in.Bosses = append(slices.Clip(in.Bosses), v)
	return in, true, nil
}

// anyPart is capOrSide for a tool under any placement, or leaningPart where that is a miss. A tool that the prism's placement
// holds exactly, but which is written under another one, is a miss: OnePlacement writes it so.
func (in Inset) anyPart(ctx context.Context, op meshbool.OperationKind, tool *topo.Body, origins func(role string) []provenance.Ref) (Part, bool, error) {
	rp, ok := tool.Payload.(revolveplan.Payload)
	if !ok {
		return Part{}, false, nil
	}
	if rp.Xform != in.Prism.Xform {
		if _, exact := rp.Under(in.Prism.Xform); exact {
			return Part{}, false, nil
		}
	} else if v, ok, err := in.capOrSide(ctx, op, tool, origins, nil); err != nil || ok {
		return v, ok, err
	}
	return in.leaningPart(ctx, op, tool, rp, origins)
}

// capOrSide is part, or sidePart where tool does not go through the prism's caps.
func (in Inset) capOrSide(ctx context.Context, op meshbool.OperationKind, tool *topo.Body, origins func(role string) []provenance.Ref,
	l *lean) (Part, bool, error) {
	v, ok, err := in.part(ctx, op, tool, origins, l)
	if err != nil || ok {
		return v, ok, err
	}
	return in.sidePart(ctx, op, tool, origins, l)
}

// apart proves v clear of every other part. Two parts are clear where the boxes of their whole tools are. Two parts along one
// direction are clear too where the circle of radius r about v's axis is clear of that of the other part, which is that of its
// whole tool where whole says so.
func apart(v Part, others []Part, r *big.Rat, whole bool) bool {
	for _, w := range others {
		if slices.ContainsFunc([]int{0, 1, 2}, func(k int) bool { return v.box[k][1].Cmp(w.box[k][0]) < 0 || w.box[k][1].Cmp(v.box[k][0]) < 0 }) {
			continue
		}
		if v.foot.turn != w.foot.turn {
			return false
		}
		both := w.reach
		if whole {
			both = w.whole
		}
		both = new(big.Rat).Add(r, both)
		if v.centre.sub(w.centre).norm2().Cmp(new(big.Rat).Mul(both, both)) <= 0 {
			return false
		}
	}
	return true
}

// part reads the part of tool in the prism, for an Intersect, or outside it, for a Cut. Where l is not nil, tool is near's
// Revolve, and the part is that of the tool it stands for.
func (in Inset) part(ctx context.Context, op meshbool.OperationKind, tool *topo.Body, origins func(role string) []provenance.Ref,
	l *lean) (Part, bool, error) {
	prism := &topo.Body{Kind: topo.BodySolid, Solid: true, Payload: in.Prism}
	got, ok, empty, err := section(ctx, op, tool, prism, 0, origins, l)
	quarters := clearQuarter(got.part)
	if err == nil && ok && quarters != 0 {
		// The circle's parameter starts within the part, which would leave two walls there.
		got, ok, empty, err = section(ctx, op, tool, prism, quarters, origins, l)
	}
	// A turned part of a prism has no reading of a shifted arc.
	if err != nil || !ok || empty || !got.inside || got.part.ArcShift != 0 || len(got.part.Profile.Holes) != 0 {
		return Part{}, false, err
	}
	charge, err := got.part.TrimEndCharge()
	e := ratOf(charge)
	if err != nil || e == nil {
		//nolint:nilerr // A trim the record does not bound is an admission miss.
		return Part{}, false, nil
	}
	segs := make([]mseg, len(got.part.Profile.Outer.Segments))
	for i, seg := range got.part.Profile.Outer.Segments {
		switch s := seg.(type) {
		case sectionrecord.ArcSeg:
			segs[i], ok = got.chart.readArc(s), true
		case sectionrecord.CircleSeg:
			segs[i], ok = got.chart.readCircle(s), true
		default:
			segs[i], ok = got.chart.readSeg(seg)
		}
		if !ok || !segs[i].line && !segs[i].arc {
			return Part{}, false, nil
		}
	}
	low, high := ratOf(got.span.Z0), ratOf(got.span.Z1)
	got.part, segs = joinFlats(got.part, got.chart, segs, low, high)
	whole, ok, err := named(tool, got.turned)
	if err != nil || !ok {
		return Part{}, false, err
	}
	v := Part{Turned: got.part, Tool: whole, centre: got.centre, reach: got.band}
	if op == meshbool.OpIntersect {
		if enclosed(segs, low, high) {
			v.Discs, ok = [2]int{-1, -1}, true
		} else {
			v.Discs, ok = openings(segs, low, high, e)
		}
	} else if v.Discs, ok = openings(segs, high, nil, e); ok { // beyond the higher cap
		v.Discs = [2]int{-1, v.Discs[0]}
	} else if v.Discs, ok = openings(segs, nil, low, e); ok { // beyond the lower one
		v.Discs = [2]int{v.Discs[1], -1}
	}
	if !ok || !v.centre.ok() {
		return Part{}, false, nil
	}
	if v.whole, _, ok = got.chart.reach(nil, nil); !ok {
		return Part{}, false, nil
	}
	v.whole = new(big.Rat).Add(v.whole, l.room())
	for k, at := range []*big.Rat{v.centre.u, v.centre.v} {
		v.box[k] = [2]*big.Rat{new(big.Rat).Sub(at, v.whole), new(big.Rat).Add(at, v.whole)}
	}
	v.box[2] = widened(levels(got.chart, got.span.Low, got.span.High, got.span.Reversed, ratOf(in.Prism.Z0)), l.room())
	if got.rounded() || l != nil {
		move, ok := got.capCharge(l)
		if !ok || l != nil && !l.keep(&v, tool, quarters, segs, move) {
			return Part{}, false, nil
		}
		v.Turned.SectionDelta = proofbound.AbsSumUpper(v.Turned.SectionDelta, move)
		v.Turned.SectionWhole, v.Turned.SectionCutsOnly = true, false
	}
	if got.span.Reversed {
		v.Discs[0], v.Discs[1] = v.Discs[1], v.Discs[0]
	}
	return v, true, nil
}

// capCharge bounds how far an end of the part at a rounded cap lies from the same end at the true cap
// (agent-docs/coplanar-contact-design.md §29.6). The whole tool is exact and only the caps' levels round, so nothing else
// of the part moves. ok is false unless the meridian has no corner and no turning point from the rounded level to the true
// one. Each of its segments then crosses all those levels or none, so both cuts have the same segments in the same order,
// and an end runs along its segment by at most the levels' distance times one plus the segment's steepest slope there.
//
// With l, a cap leans in the tool's coordinates: at each angle about the axis its level is another one, within l.e of the true
// one. So the levels reach l.e further, and an end moves by at most that more. The lean itself is at most l.d, and with
// l.d·(1 + slope) < 1/2 the cap still crosses each segment once. Three times the move then also holds the rim's length
// and the area within it.
func (s sectioned) capCharge(l *lean) (float64, bool) {
	most, one := new(big.Rat), big.NewRat(1, 1)
	var last *big.Rat
	for _, level := range [2][2]*big.Rat{{ratOf(s.span.Z0), s.span.Low}, {ratOf(s.span.Z1), s.span.High}} {
		low, high := order(level[0], level[1])
		move := new(big.Rat).Sub(high, low)
		move.Add(move, l.room())
		if move.Sign() == 0 {
			continue
		}
		low, high = new(big.Rat).Sub(low, l.room()), new(big.Rat).Add(high, l.room())
		if l != nil && last != nil && low.Cmp(last) <= 0 {
			return 0, false
		}
		last = high
		for _, seg := range s.chart.segs {
			if !seg.whole || !seg.line && !seg.arc || holdsLevel(low, high, seg.start.z) || holdsLevel(low, high, seg.end.z) {
				return 0, false
			}
			slope := new(big.Rat)
			if seg.line {
				if (seg.start.z.Cmp(low) < 0) == (seg.end.z.Cmp(low) < 0) {
					continue
				}
				slope.Quo(new(big.Rat).Sub(seg.end.r, seg.start.r), new(big.Rat).Sub(seg.end.z, seg.start.z))
			} else {
				near, far := new(big.Rat).Sub(low, seg.cz), new(big.Rat).Sub(high, seg.cz)
				if near.Abs(near).Cmp(far.Abs(far)) > 0 {
					near, far = far, near
				}
				if !holdsLevel(low, high, seg.cz) && near.Mul(near, near).Cmp(seg.rMax2) > 0 {
					continue
				}
				half2 := new(big.Rat).Sub(seg.rMin2, new(big.Rat).Mul(far, far))
				if half2.Sign() <= 0 {
					return 0, false
				}
				half := ratOf(math.Nextafter(math.Sqrt(proofbound.RatFloatDown(half2)), 0))
				if half == nil || half.Sign() <= 0 {
					return 0, false
				}
				slope.Quo(far, half)
			}
			slope.Add(one, slope.Abs(slope))
			if l != nil && new(big.Rat).Mul(l.d, slope).Cmp(big.NewRat(1, 2)) >= 0 {
				return 0, false
			}
			if at := slope.Mul(move, slope); at.Cmp(most) > 0 {
				most = at
			}
		}
	}
	if l != nil {
		most.Mul(most, big.NewRat(3, 1))
	}
	return proofbound.RatFloatUp(most), true
}

// holdsLevel reports low <= z <= high.
func holdsLevel(low, high, z *big.Rat) bool { return z.Cmp(low) >= 0 && z.Cmp(high) <= 0 }

// clearQuarter returns how many quarters of a circle after its parameter start lie clear of rp's loop, for a loop with
// two arcs of one circle that meet at that start. It is zero for any other loop, and where no quarter is clear.
func clearQuarter(rp revolveplan.Payload) int {
	segs := rp.Profile.Outer.Segments
	for i := range segs {
		a, okA := segs[i].(sectionrecord.CircleSeg)
		b, okB := segs[(i+1)%len(segs)].(sectionrecord.CircleSeg)
		if !okA || !okB || a.Center != b.Center || a.Radius != b.Radius || a.CCW != b.CCW {
			continue
		}
		low, high := b.TEnd, a.TStart
		if !a.CCW {
			low, high = high, low
		}
		if natural(a.TEnd, b.TStart) {
			for k := 1; k < 4; k++ {
				if t := float64(k) / 4; low < t && t < high {
					return k
				}
			}
		}
	}
	return 0
}

// quarterTurned restates rp, whose meridian is made of circles, arcs and lines, on its plane's axes turned by quarters
// quarter turns, so that a circle's parameter starts that far round it. Every number only changes its place or its sign,
// so the body is the same one. It reports false for another meridian, or where the plane does not hold the turned axes
// exactly.
func quarterTurned(rp revolveplan.Payload, quarters int) (revolveplan.Payload, bool) {
	if quarters == 0 {
		return rp, true
	}
	segs := slices.Clone(rp.Profile.Outer.Segments)
	o, u, v := rp.Frame.Origin(), rp.Frame.U(), rp.Frame.V()
	turned := func(p sectionrecord.Point2) sectionrecord.Point2 { return sectionrecord.Point2{U: p.V, V: 0 - p.U} }
	for range quarters {
		u, v = v, r3.Vec{}.Sub(u)
		for i := range segs {
			switch s := segs[i].(type) {
			case sectionrecord.CircleSeg:
				s.Center = turned(s.Center)
				segs[i] = s
			case sectionrecord.ArcSeg:
				s.Center, s.Start, s.End = turned(s.Center), turned(s.Start), turned(s.End)
				segs[i] = s
			case sectionrecord.LineSeg:
				s.Start, s.End = turned(s.Start), turned(s.End)
				segs[i] = s
			default:
				return revolveplan.Payload{}, false
			}
		}
		rp.Ax.AU, rp.Ax.AV = rp.Ax.AV, 0-rp.Ax.AU
		rp.Ax.DU, rp.Ax.DV = rp.Ax.DV, 0-rp.Ax.DU
	}
	frame, err := r3.NewFrame(o, u, v)
	if err != nil || frame.Origin() != o || frame.U() != u || frame.V() != v {
		return revolveplan.Payload{}, false
	}
	rp.Frame, rp.AxisVec = frame, r3.Vec{}
	rp.Profile.Outer.Segments = segs
	return rp, true
}

// On returns in with prism in place of its own, which is its own prism less a straight tool whose outline is cutter. Both have
// the same frame, placement and levels. Each part through the caps must again lie strictly inside the section, a boss with its
// whole tool, so that no straight cut to this section meets it. Each part in a side wall is proven again on the new section,
// and a side boss, which stands outside of it, must be clear of the cutter.
func (in Inset) On(prism prismrecord.Payload, cutter sectionrecord.LoopRecord) (Inset, bool) {
	was := in.Prism
	if in.Host != nil || prism.Frame != was.Frame || prism.Xform != was.Xform || prism.Z0 != was.Z0 || prism.Z1 != was.Z1 || !ExactPrism(prism) {
		return Inset{}, false
	}
	in.Voids, in.Bosses = slices.Clone(in.Voids), slices.Clone(in.Bosses)
	for p, parts := range [][]Part{in.Voids, in.Bosses} {
		for i, v := range parts {
			reach := v.reach
			if p == 1 {
				reach = v.whole
			}
			if v.Host == nil {
				if !holds(prism.Profile, v.centre, reach) {
					return Inset{}, false
				}
				continue
			}
			covers, ok := v.foot.covers(prism.Profile)
			if !ok || p == 1 && !v.clearOf(cutter) {
				return Inset{}, false
			}
			parts[i].Covers = covers
		}
	}
	in.Prism = prism
	return in, true
}

// clearOf proves that no straight tool with the outline cutter meets v's whole tool.
func (v Part) clearOf(cutter sectionrecord.LoopRecord) bool {
	var low, high point
	for i, seg := range cutter.Segments {
		k, ok := readCarrier(seg)
		if !ok {
			return false
		}
		from, to := k.box()
		if i > 0 {
			from, to = corner(low, from, -1), corner(high, to, 1)
		}
		low, high = from, to
	}
	return len(cutter.Segments) != 0 && (high.u.Cmp(v.box[0][0]) < 0 || low.u.Cmp(v.box[0][1]) > 0 || high.v.Cmp(v.box[1][0]) < 0 || low.v.Cmp(v.box[1][1]) > 0)
}

// HoldsDisc proves the closed disc of circle strictly inside profile and clear of its holes. Both are in one plane frame.
func HoldsDisc(profile momentinput.Profile, circle sectionrecord.CircleSeg) bool {
	centre, reach := pointOf(circle.Center), ratOf(circle.Radius.Mag())
	return circle.Radius.Unit() == units.Millimeter && centre.ok() && reach != nil && reach.Sign() > 0 &&
		holds(profile, centre, reach)
}

// holds proves the closed disc of radius reach about centre strictly inside profile and clear of its holes.
func holds(profile momentinput.Profile, centre point, reach *big.Rat) bool {
	walls, ok := carriersAbout(profile.Outer.Segments, centre)
	if !ok {
		return false
	}
	turns, decided := insideLoop(walls)
	if !decided || turns == 0 {
		return false
	}
	if overhang, ok := clearance(walls, reach, turns); !ok || overhang != 0 {
		return false
	}
	// A hole that stays outside the disc takes nothing the Revolve holds between the levels.
	return !slices.ContainsFunc(profile.Holes, func(hole sectionrecord.LoopRecord) bool { return !outside(hole, centre, reach) })
}

// outside proves the closed disc of radius reach about centre outside the loop hole and clear of it.
func outside(hole sectionrecord.LoopRecord, centre point, reach *big.Rat) bool {
	rim, ok := carriersAbout(hole.Segments, centre)
	if !ok || slices.ContainsFunc(rim, func(k carrier) bool { return !k.clears(reach) }) {
		return false
	}
	around, decided := insideLoop(rim)
	return decided && around == 0
}

// carriersAbout reads a loop's carriers in coordinates about centre.
func carriersAbout(segs []sectionrecord.CurveSegment, centre point) ([]carrier, bool) {
	out := make([]carrier, len(segs))
	for i, seg := range segs {
		k, ok := readCarrier(seg)
		if !ok {
			return nil, false
		}
		if !k.circle {
			k.a, k.b = k.a.sub(centre), k.b.sub(centre)
		}
		if k.arc {
			k.c = k.c.sub(centre)
		}
		out[i] = k
	}
	return out, len(out) != 0 && len(out) <= maxSegments
}

// enclosed proves a turned part strictly between the levels low and high, with one piece of the axis in it. Its loop is a
// run of lines on the axis and a run of segments off it, which meets the axis at its two ends alone. No end may be a cut
// one.
func enclosed(segs []mseg, low, high *big.Rat) bool {
	n, runs, along := len(segs), 0, 0
	onAxis := func(s mseg) bool { return s.line && s.start.r.Sign() == 0 && s.end.r.Sign() == 0 }
	for i, s := range segs {
		if !s.start.natural || !s.end.natural || gap(s.start.z, low, 1).Sign() <= 0 || gap(s.start.z, high, -1).Sign() <= 0 {
			return false
		}
		next := segs[(i+1)%n]
		if onAxis(s) {
			along++
			if !onAxis(next) {
				runs++
			}
			continue
		}
		if !onAxis(next) && s.end.r.Sign() == 0 {
			return false // the part comes back to the axis in a point
		}
		if s.arc {
			// An arc counts by its carrier circle, which must miss both caps.
			d, f := gap(s.cz, low, 1), gap(s.cz, high, -1)
			if d.Sign() <= 0 || f.Sign() <= 0 || new(big.Rat).Mul(d, d).Cmp(s.rMax2) <= 0 || new(big.Rat).Mul(f, f).Cmp(s.rMax2) <= 0 {
				return false
			}
		}
	}
	return runs == 1 && along < n
}

// openings finds the flat segments of a turned part that lie in the caps at low and high, and proves the rest of the part
// strictly between them. A nil level stands for no cap on that side. An opening must run from the axis to a positive radius. The loop must keep to the axis in one
// run, which starts at an opening, and every other point must have a positive radius. charge bounds how far a cut end
// moves. The end that a segment shares with an opening is denoted on the cap itself, so a line from there to an end
// proven between the caps leaves the cap at a proven slope.
//
// A ring is the other kind of opening: both its radii are positive and proven unequal. Its part must be off the axis
// everywhere and open no second cap, since with two rings the prism would fall apart.
//
// The circle of an arc must miss each cap's level or cross it, by a proven distance. The part lies between the caps, and a
// circle that crosses a level is on both sides of it there, so an arc of the part meets a cap in its ends alone.
func openings(segs []mseg, low, high *big.Rat, charge *big.Rat) ([2]int, bool) {
	n, discs, first := len(segs), [2]int{-1, -1}, -1
	none := [2]int{-1, -1}
	for i, s := range segs {
		for c, level := range []*big.Rat{low, high} {
			if level != nil && s.line && s.start.z.Cmp(level) == 0 && s.end.z.Cmp(level) == 0 {
				if discs[c] >= 0 {
					return none, false
				}
				discs[c], first = i, i
			}
		}
	}
	if first < 0 || n < 2 {
		return none, false
	}
	between := func(e end) bool {
		least := new(big.Rat)
		if !e.natural {
			least = charge
		}
		return (low == nil || gap(e.z, low, 1).Cmp(least) > 0) && (high == nil || gap(e.z, high, -1).Cmp(least) > 0)
	}
	off := func(e end) bool {
		r := new(big.Rat).Abs(e.r)
		return e.natural && r.Sign() > 0 || r.Cmp(charge) > 0
	}
	clears := func(s mseg) bool {
		for c, level := range []*big.Rat{low, high} {
			if level == nil {
				continue
			}
			d := gap(s.cz, level, 1-2*c)
			d2 := new(big.Rat).Mul(d, d)
			if misses := d2.Cmp(s.rMax2) > 0; (misses && d.Sign() < 0 || !misses && d2.Cmp(s.rMin2) >= 0) && !s.touchesAtEnd(level, d) {
				return false
			}
		}
		return true
	}
	// Walk away from the first opening's axis end: forward when it ends on the axis, else backward.
	step, axis, rim := 1, segs[first].end, segs[first].start
	if axis.r.Sign() != 0 {
		step, axis, rim = n-1, rim, axis
	}
	ring := axis.r.Sign() != 0
	if ring {
		width := end{r: new(big.Rat).Sub(rim.r, axis.r), natural: rim.natural && axis.natural}
		width.r.Abs(width.r)
		if !width.natural {
			width.r.Sub(width.r, charge) // both ends may be cut
		}
		if discs[0] >= 0 && discs[1] >= 0 || !off(axis) || !off(width) {
			return none, false
		}
	}
	if !off(rim) || !ring && n < 3 {
		return none, false
	}
	onAxis, second := !ring, discs[0] >= 0 && discs[1] >= 0
	for k, i := 1, (first+step)%n; k < n; k, i = k+1, (i+step)%n {
		s, last := segs[i], k == n-1
		from, to := s.start, s.end
		if step != 1 {
			from, to = to, from
		}
		switch {
		case i == discs[0] || i == discs[1]:
			if !onAxis || last || from.r.Sign() != 0 || !off(to) {
				return none, false
			}
			onAxis, second = false, false
		case s.arc:
			// Only an end shared with an opening may be cut.
			prev := (i + n - step) % n
			if k == 1 && !ring || !clears(s) || !from.natural && prev != discs[0] && prev != discs[1] {
				return none, false
			}
			if last {
				return discs, !second
			}
			if !to.natural || !between(to) || !off(to) {
				return none, false
			}
			onAxis = false
		case last:
			// The segment that returns to the rim: its other end was read as the end of the one before.
			return discs, !second && k > 1
		case onAxis && from.r.Sign() == 0 && to.r.Sign() == 0:
			// The run may end on the other cap, where the opening in it must follow.
			next := (i + step) % n
			if !between(to) && (!second || (next != discs[0] && next != discs[1])) {
				return none, false
			}
		default:
			if k == 1 && !ring || !between(to) || !off(to) {
				return none, false
			}
			onAxis = false
		}
	}
	return none, false
}

// touchesAtEnd reports an arc that ends at level exactly over its centre, which lies d > 0 inside that level, with d its
// denoted radius: it leaves the flat face tangentially, as a rounded rim does, and every other point of its circle is
// strictly inside.
func (s mseg) touchesAtEnd(level, d *big.Rat) bool {
	if d.Sign() <= 0 || s.r2 == nil || s.r2.Cmp(new(big.Rat).Mul(d, d)) != 0 {
		return false
	}
	return slices.ContainsFunc([]end{s.start, s.end}, func(e end) bool {
		return e.natural && e.z.Cmp(level) == 0 && e.r.Cmp(s.cr) == 0
	})
}
