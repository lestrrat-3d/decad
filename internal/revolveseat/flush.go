package revolveseat

import (
	"context"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// Within proves that the full Revolve tool lies in the straight prism, where it may touch a cap or a flat side wall from
// inside (agent-docs/prism-boolean-design.md Part L §1). Every comparison is between exact fractions, so a tool that sticks out
// by any amount is a miss. The map names, by the role of the prism's face, the faces of tool whose flat side lies in that face.
func Within(ctx context.Context, tool, prism *topo.Body) (map[string][]provenance.Ref, bool, error) {
	if t, p, restated := OnePlacement(ctx, tool, prism); restated {
		tool, prism = t, p
	}
	rp, pp, ok := operandsHoled(tool, prism, true)
	if !ok || rp.OutlineDelta() != 0 {
		return nil, false, ctx.Err()
	}
	caps := [2]string{provenance.RoleCapStart, provenance.RoleCapEnd}
	flat, ok := flushIn(rp, pp)
	if !ok {
		// A host lies in the prism, so a tool in the host does too.
		for _, h := range (Inset{Prism: pp}).hosts(tool, nil) {
			if flat, ok = flushIn(rp, h.prism); ok {
				caps = h.covers
				break
			}
		}
	}
	if !ok {
		return nil, false, ctx.Err()
	}
	flush := make(map[string][]provenance.Ref)
	for c, segments := range flat {
		for _, s := range segments {
			names, ok, err := revolveplan.SourceFace(tool, rp, prismcells.Origin{Segment: s, Hole: -1})
			if err != nil || !ok || caps[c] == "" {
				return nil, false, err
			}
			flush[caps[c]] = append(flush[caps[c]], names...)
		}
	}
	return flush, true, nil
}

// flushIn proves that rp, whose axis runs along pp's sweep, lies in pp: strictly inside its section, and between its caps or on
// them. It returns the meridian segments that lie flat in the start cap and in the end cap.
func flushIn(rp revolveplan.Payload, pp prismrecord.Payload) ([2][]int, bool) {
	var flat [2][]int
	m, span, ok := axialSpan(rp, pp)
	if !ok {
		return flat, false
	}
	widest, _, ok := m.reach(nil, nil)
	if !ok || !holds(pp.Profile, point{u: span.Centre[0], v: span.Centre[1]}, widest) {
		return flat, false
	}
	for c, level := range [2]*big.Rat{span.Low, span.High} {
		side := 1 - 2*c
		if span.Reversed {
			c = 1 - c
		}
		for i, seg := range rp.Profile.Outer.Segments {
			on, ok := m.beyond(seg, level, side)
			if !ok {
				return flat, false
			}
			if on {
				flat[c] = append(flat[c], i)
			}
		}
	}
	return flat, true
}

// beyond proves side·(z − level) >= 0 for every point of the whole segment seg. The first answer says that seg is a line on the
// level, the second that the proof holds.
func (m meridian) beyond(seg sectionrecord.CurveSegment, level *big.Rat, side int) (bool, bool) {
	s, ok := m.readSeg(seg)
	if !ok || !s.whole {
		return false, false
	}
	if s.line {
		a, b := gap(s.start.z, level, side).Sign(), gap(s.end.z, level, side).Sign()
		return a == 0 && b == 0, a >= 0 && b >= 0
	}
	d := gap(s.cz, level, side)
	if d.Sign() >= 0 && new(big.Rat).Mul(d, d).Cmp(s.rMax2) > 0 {
		return false, true // the carrier circle stays on that side, and touches nothing
	}
	arc, ok := seg.(sectionrecord.ArcSeg)
	if !ok {
		return false, false
	}
	// An arc that only touches the level, at its circle's lowest point, is a miss too: see Part L §1.
	// Where the arc does not pass its circle's lowest point, seen from the level, no point of it is lower than both its ends.
	// That needs one radius. With two, the ends' directions still keep the arc on its centre's side.
	from, to := m.about(arc.Center, arc.Start), m.about(arc.Center, arc.End)
	low := point{u: big.NewRat(int64(-side), 1), v: new(big.Rat)}
	if !from.ok() || !to.ok() || passes(from, to, low) {
		return false, false
	}
	up := func(p point) bool { return p.u.Sign()*side >= 0 }
	ends := gap(s.start.z, level, side).Sign() >= 0 && gap(s.end.z, level, side).Sign() >= 0
	return false, ends && s.rMin2.Cmp(s.rMax2) == 0 || d.Sign() >= 0 && up(from) && up(to)
}

// about is p seen from c, with the axis coordinate first. The chart is a turn, so it keeps the sense of an arc.
func (m meridian) about(c, p sectionrecord.Point2) point {
	from, at := pointOf(c), pointOf(p)
	if !from.ok() || !at.ok() {
		return point{}
	}
	z0, r0 := m.chart(from)
	z, r := m.chart(at)
	return point{u: z, v: r}.sub(point{u: z0, v: r0})
}

// passes reports whether the direction e lies on the turn from a to b against the clock, both included. Equal directions
// stand for a whole turn.
func passes(a, b, e point) bool {
	turn := a.cross(b).Sign()
	switch {
	case turn > 0:
		return a.cross(e).Sign() >= 0 && e.cross(b).Sign() >= 0
	case turn < 0:
		return b.cross(e).Sign() <= 0 || e.cross(a).Sign() <= 0
	}
	return a.dot(b).Sign() > 0 || a.cross(e).Sign() >= 0
}
