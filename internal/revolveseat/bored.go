package revolveseat

import (
	"context"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// Bored is a turned body between two flat ends less straight holes that run from end to end
// (agent-docs/coplanar-contact-design.md §29.8).
type Bored struct {
	// Turned is the body without the holes. Tool is the whole Revolve it was cut from, which holds the same points between
	// the ends; its meridian has no cut ends.
	Turned, Tool revolveplan.Payload
	// Plate is the prism whose caps are the ends, without its holes. Posts are the holes, each between Plate's levels in
	// Plate's frame.
	Plate prismrecord.Payload
	Posts []prismrecord.Payload
	// Loops gives the hole of the holed prism that each post fills.
	Loops []int
	// Ends are the segments of Turned's outer loop that lie in Plate's start cap and end cap.
	Ends [2]int
}

// CommonBored reads the common part of a full Revolve and a straight prism with holes along its axis. Each hole must lie
// wholly outside what the Revolve reaches between the prism's caps, and is then left out, or wholly inside the least
// distance from the axis of the common part's wall. ok is false when a condition fails or is not decided, and when no hole
// lies inside, which Section answers.
func CommonBored(ctx context.Context, a, b *topo.Body) (Bored, bool, error) {
	host, prism := a, b
	_, pp, ok := operandsHoled(host, prism, true)
	if !ok {
		host, prism = b, a
		_, pp, ok = operandsHoled(host, prism, true)
	}
	if !ok || len(pp.Profile.Holes) == 0 {
		return Bored{}, false, nil
	}
	plate := pp
	plate.Profile = momentinput.Profile{Outer: pp.Profile.Outer}
	plate.Carriers = nil // its owner is the prism's body
	whole := &topo.Body{Kind: topo.BodySolid, Solid: true, Payload: plate}
	faces := topobuild.FacesByRole(prism)
	first, second := host, whole
	if host != a {
		first, second = whole, host
	}
	got, ok, empty, err := section(ctx, meshbool.OpIntersect, first, second, 0, func(role string) []provenance.Ref {
		if face := faces[role]; face != nil {
			return face.Origins
		}
		return nil
	}, nil)
	if err != nil || !ok || empty || got.inPartOnly() || len(got.part.Profile.Holes) != 0 {
		return Bored{}, false, err
	}
	ends, inner, ok := got.ends()
	if !ok {
		return Bored{}, false, nil
	}
	out := Bored{Turned: got.part, Tool: got.turned, Plate: plate, Ends: ends}
	for i, hole := range pp.Profile.Holes {
		if within(hole, got.centre, inner) {
			post := plate
			post.Profile = momentinput.Profile{Outer: reverseLoop(pp.Profile.Holes[i])}
			out.Posts, out.Loops = append(out.Posts, post), append(out.Loops, i)
		} else if !outside(hole, got.centre, got.band) {
			return Bored{}, false, nil
		}
	}
	return out, len(out.Posts) != 0, nil
}

// within proves every point of loop nearer to centre than reach. An arc is read over its whole carrier circle.
func within(loop sectionrecord.LoopRecord, centre point, reach *big.Rat) bool {
	rim, ok := carriersAbout(loop.Segments, centre)
	if !ok || reach.Sign() <= 0 {
		return false
	}
	reach2 := new(big.Rat).Mul(reach, reach)
	return !slices.ContainsFunc(rim, func(k carrier) bool {
		if k.arc {
			// reach > |c| + rMax
			return !farApart(new(big.Rat).Sub(new(big.Rat).Sub(reach2, k.c.norm2()), k.rMax2), k.rMax2, k.c.norm2())
		}
		return k.a.norm2().Cmp(reach2) >= 0 || k.b.norm2().Cmp(reach2) >= 0
	})
}

// ends finds the two flat ends of a part between the prism's caps, first the one in the start cap, and a radius that the
// rest of the part's wall keeps clear of. The loop must be one run along the axis, an end from each end of that run, and
// walls at a positive radius. The part then holds every point nearer to the axis than that radius between the caps.
func (s sectioned) ends() ([2]int, *big.Rat, bool) {
	none := [2]int{-1, -1}
	charge, err := s.part.TrimEndCharge()
	e := ratOf(charge)
	if err != nil || e == nil {
		return none, nil, false
	}
	levels, out := [2]*big.Rat{ratOf(s.span.Z0), ratOf(s.span.Z1)}, none
	var inner *big.Rat
	keep := func(r *big.Rat) {
		if r = new(big.Rat).Abs(r); inner == nil || r.Cmp(inner) < 0 {
			inner = r
		}
	}
	segs := s.part.Profile.Outer.Segments
	for i, seg := range segs {
		if arc, isArc := seg.(sectionrecord.ArcSeg); isArc {
			if !s.archesOut(arc, segs[(i+len(segs)-1)%len(segs)], segs[(i+1)%len(segs)]) {
				return none, nil, false
			}
			continue // each end is an end of the line beside it
		}
		m, ok := s.chart.readSeg(seg)
		if !ok || !m.line {
			return none, nil, false
		}
		from, to := m.start.r.Sign() == 0, m.end.r.Sign() == 0
		switch {
		case from && to:
		case from != to:
			c := slices.IndexFunc(levels[:], func(z *big.Rat) bool { return m.start.z.Cmp(z) == 0 && m.end.z.Cmp(z) == 0 })
			if c < 0 || out[c] >= 0 {
				return none, nil, false
			}
			out[c] = i
			keep(m.start.r.Add(m.start.r, m.end.r))
		default:
			keep(m.start.r)
			keep(m.end.r)
		}
	}
	if out[0] < 0 || out[1] < 0 || inner.Sub(inner, e).Sign() <= 0 {
		return none, nil, false
	}
	if s.span.Reversed {
		out[0], out[1] = out[1], out[0]
	}
	return out, inner, true
}

// archesOut reports an arc between two lines whose every point is at least as far from the axis as the nearer of its ends.
// The arc's circle reaches across the axis, so on the arc's side of it the distance has no other least value. The two ends
// must be equally far from the centre, which makes the circle exact.
func (s sectioned) archesOut(arc sectionrecord.ArcSeg, before, after sectionrecord.CurveSegment) bool {
	_, first := before.(sectionrecord.LineSeg)
	_, last := after.(sectionrecord.LineSeg)
	c, from, to := pointOf(arc.Center), pointOf(arc.Start), pointOf(arc.End)
	if !first || !last || !c.ok() || !from.ok() || !to.ok() {
		return false
	}
	r2 := from.sub(c).norm2()
	_, off := s.chart.chart(c)
	return r2.Cmp(to.sub(c).norm2()) == 0 && off.Mul(off, off).Cmp(r2) < 0
}

// reverseLoop is a hole's loop walked as an outline.
func reverseLoop(loop sectionrecord.LoopRecord) sectionrecord.LoopRecord {
	segs := make([]sectionrecord.CurveSegment, len(loop.Segments))
	for i, seg := range loop.Segments {
		segs[len(segs)-1-i] = brepgeom.ReverseSegment(seg)
	}
	return sectionrecord.LoopRecord{Segments: segs}
}
