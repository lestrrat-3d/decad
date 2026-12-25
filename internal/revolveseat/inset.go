package revolveseat

import (
	"context"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/units"
)

// Inset is a straight prism less turned holes along its sweep (agent-docs/coplanar-contact-design.md §29.6).
type Inset struct {
	Prism prismrecord.Payload
	Voids []Void
}

// Void is one turned hole: the part of its tool between the prism's caps. It opens each cap whose Discs entry names a
// segment of its outer loop, first the start cap and then the end cap. An entry of -1 leaves the cap whole. Every point
// of the part is within reach of the axis, which meets the prism's plane at centre.
type Void struct {
	Turned revolveplan.Payload
	// Tool is the whole tool, which holds the same points of the prism as Turned. Its meridian has no cut ends, so an exact
	// reading can take it where it cannot take Turned.
	Tool   revolveplan.Payload
	Discs  [2]int
	centre point
	reach  *big.Rat
}

// AddVoid returns in less the full Revolve tool along the prism's sweep. origins names the prism's faces by role. ok is
// false when a condition fails or is not decided.
func (in Inset) AddVoid(ctx context.Context, tool *topo.Body, origins func(role string) []provenance.Ref) (Inset, bool, error) {
	prism := &topo.Body{Kind: topo.BodySolid, Solid: true, Payload: in.Prism}
	got, ok, empty, err := section(ctx, meshbool.OpIntersect, tool, prism, origins)
	if err != nil || !ok || empty || !got.inside || len(got.part.Profile.Holes) != 0 {
		return Inset{}, false, err
	}
	charge, err := got.part.TrimEndCharge()
	e := ratOf(charge)
	if err != nil || e == nil {
		//nolint:nilerr // A trim the record does not bound is an admission miss.
		return Inset{}, false, nil
	}
	segs := make([]mseg, len(got.part.Profile.Outer.Segments))
	for i, seg := range got.part.Profile.Outer.Segments {
		if arc, cut := seg.(sectionrecord.ArcSeg); cut {
			segs[i], ok = got.chart.readArc(arc), true
		} else {
			segs[i], ok = got.chart.readSeg(seg)
		}
		if !ok || !segs[i].line && !segs[i].arc {
			return Inset{}, false, nil
		}
	}
	v := Void{Turned: got.part, Tool: got.turned, centre: pointOf(got.prism.Centre), reach: got.band}
	if v.Discs, ok = openings(segs, ratOf(got.prism.Z0), ratOf(got.prism.Z1), e); !ok || !v.centre.ok() {
		return Inset{}, false, nil
	}
	if got.prism.Reversed() {
		v.Discs[0], v.Discs[1] = v.Discs[1], v.Discs[0]
	}
	for _, w := range in.Voids {
		both := new(big.Rat).Add(v.reach, w.reach)
		if v.centre.sub(w.centre).norm2().Cmp(new(big.Rat).Mul(both, both)) <= 0 {
			return Inset{}, false, nil
		}
	}
	return Inset{Prism: in.Prism, Voids: append(slices.Clip(in.Voids), v)}, true, nil
}

// On returns in with prism in place of its own, for a prism of the same frame, placement and levels. Each hole must again
// lie strictly inside the section.
func (in Inset) On(prism prismrecord.Payload) (Inset, bool) {
	was := in.Prism
	if prism.Frame != was.Frame || prism.Xform != was.Xform || prism.Z0 != was.Z0 || prism.Z1 != was.Z1 || !ExactPrism(prism) {
		return Inset{}, false
	}
	for _, v := range in.Voids {
		if !holds(prism.Profile, v.centre, v.reach) {
			return Inset{}, false
		}
	}
	return Inset{Prism: prism, Voids: in.Voids}, true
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

// openings finds the flat segments of a turned part that lie in the caps at low and high, and proves the rest of the part
// strictly between them. An opening must run from the axis to a positive radius. The loop must keep to the axis in one
// run, which starts at an opening, and every other point must have a positive radius. charge bounds how far a cut end
// moves. The end that a segment shares with an opening is denoted on the cap itself, so a line from there to an end
// proven between the caps leaves the cap at a proven slope.
//
// The circle of an arc must miss each cap's level or cross it, by a proven distance. The part lies between the caps, and a
// circle that crosses a level is on both sides of it there, so an arc of the part meets a cap in its ends alone.
func openings(segs []mseg, low, high *big.Rat, charge *big.Rat) ([2]int, bool) {
	n, discs, first := len(segs), [2]int{-1, -1}, -1
	none := [2]int{-1, -1}
	for i, s := range segs {
		for c, level := range []*big.Rat{low, high} {
			if s.line && s.start.z.Cmp(level) == 0 && s.end.z.Cmp(level) == 0 {
				if discs[c] >= 0 {
					return none, false
				}
				discs[c], first = i, i
			}
		}
	}
	if first < 0 || n < 3 {
		return none, false
	}
	between := func(e end) bool {
		least := new(big.Rat)
		if !e.natural {
			least = charge
		}
		return gap(e.z, low, 1).Cmp(least) > 0 && gap(e.z, high, -1).Cmp(least) > 0
	}
	off := func(e end) bool {
		r := new(big.Rat).Abs(e.r)
		return e.natural && r.Sign() > 0 || r.Cmp(charge) > 0
	}
	clears := func(s mseg) bool {
		for _, d := range []*big.Rat{gap(s.cz, low, 1), gap(s.cz, high, -1)} {
			d2 := new(big.Rat).Mul(d, d)
			if misses := d2.Cmp(s.rMax2) > 0; misses && d.Sign() < 0 || !misses && d2.Cmp(s.rMin2) >= 0 {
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
	if axis.r.Sign() != 0 || !off(rim) {
		return none, false
	}
	onAxis, second := true, discs[0] >= 0 && discs[1] >= 0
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
			if k == 1 || !clears(s) || !from.natural && prev != discs[0] && prev != discs[1] {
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
			if k == 1 || !between(to) || !off(to) {
				return none, false
			}
			onAxis = false
		}
	}
	return none, false
}
