package revolveseat

import (
	"context"
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveangle"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/sweeprecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// cosPad is how far below zero a cosine may read for an end angle that lies within angleSlack past a quarter turn.
const cosPad, angleSlack = 1.0 / (1 << 20), 1e-9

// AxialClip is a Cut of a box from a partial Revolve, or their Intersect, where one face of the box alone enters the
// Revolve and that face is square to the axis (agent-docs/coplanar-contact-design.md §29.10). The result is the
// Revolve with its meridian clipped at that face's level. A miss leaves the pair to another route.
func AxialClip(ctx context.Context, op meshbool.OperationKind, target, tool *topo.Body) (revolveplan.Payload, bool, error) {
	none := revolveplan.Payload{}
	if op != meshbool.OpCut && op != meshbool.OpIntersect {
		return none, false, nil
	}
	rp, ok := partialRevolve(target)
	if !ok && op == meshbool.OpIntersect {
		target, tool = tool, target
		rp, ok = partialRevolve(target)
	}
	if !ok || !tool.Solid || tool.Kind != topo.BodySolid {
		return none, false, nil
	}
	pp, ok := tool.Payload.(prismrecord.Payload)
	if !ok || pp.Xform != rp.Xform || !ExactPrism(pp) || len(pp.Profile.Holes) != 0 {
		return none, false, nil
	}
	m, ok := readLoop(rp)
	if !ok {
		return none, false, nil
	}
	caps, ok := capNames(target)
	if !ok {
		return none, false, nil
	}
	low, high, reach, ok := m.extents()
	if !ok {
		return none, false, nil
	}
	box, ok := boxAlong(rp, pp)
	if !ok || !box.coversSweep(rp, reach) {
		return none, false, nil
	}
	// Exactly one end of the box along the axis lies strictly within the meridian's levels, and the other reaches the
	// meridian's end on its side. level is that end, and the box holds the part of the meridian above it where above.
	inside := func(z *big.Rat) bool { return z.Cmp(low) > 0 && z.Cmp(high) < 0 }
	var level *big.Rat
	above := false
	switch {
	case inside(box.lo[0]) && box.hi[0].Cmp(high) >= 0:
		level, above = box.lo[0], true
	case inside(box.hi[0]) && box.lo[0].Cmp(low) <= 0:
		level = box.hi[0]
	default:
		return none, false, nil
	}
	// The stand-in holds the box's part of the meridian and reaches past it on every other side.
	span := new(big.Rat).Sub(high, low)
	z0, z1 := level, new(big.Rat).Add(high, span)
	if !above {
		z0, z1 = new(big.Rat).Sub(low, span), level
	}
	f0, exact0 := z0.Float64()
	f1, exact1 := z1.Float64()
	rho, _ := reach.Float64()
	if !exact0 || !exact1 {
		return none, false, nil
	}
	stand, ok, err := m.standIn(ctx, rp, f0, f1, 0, 2*math.Ceil(rho))
	if err != nil || !ok {
		return none, false, err
	}
	// The stand-in's loop is its axis run, the end at f1, its outer wall and the end at f0. Only the end at level
	// reaches the result, and it lies on one face of the box.
	cut := 3
	if !above {
		cut = 1
	}
	names := box.faceAt(tool, !above)
	part, ok, empty, err := revolveplan.ClipSameSweep(ctx, op, rp, stand, func(origin prismcells.Origin) ([]provenance.Ref, bool, error) {
		if !origin.IsB {
			refs, ok := m.wallNames(target, origin)
			return refs, ok, nil
		}
		switch origin.Segment {
		case 0:
			return nil, true, nil
		case cut:
			return slices.Clone(names), names != nil, nil
		}
		return nil, false, nil
	})
	if err != nil || !ok || empty {
		return none, false, err
	}
	// The clip measures its points off its record (internal/pointquery), which reads a meridian clear of the axis.
	if part.Ax.RadialLower <= 0 {
		return none, false, nil
	}
	part.SourceCapOrigins = caps
	return part, true, nil
}

// partialRevolve reads a solid Revolve, or a Sweep along one open arc, that turns less than a full turn.
func partialRevolve(body *topo.Body) (revolveplan.Payload, bool) {
	if body == nil || !body.Solid || body.Kind != topo.BodySolid {
		return revolveplan.Payload{}, false
	}
	rp, ok := body.Payload.(revolveplan.Payload)
	if sp, swept := body.Payload.(sweeprecord.Payload); swept {
		rp, ok = sp.Revolve, sp.Arc && !sp.ClosedCircle && !sp.ClosedComposite && !sp.SurfaceResult &&
			len(sp.Spans) == 0 && sp.Off == (sweeprecord.OffPath{})
	}
	if !ok || rp.Full || rp.SurfaceResult || rp.OriginRest != (r3.Vec{}) {
		return revolveplan.Payload{}, false
	}
	full := rp
	full.Full = true
	return rp, plainRevolve(full) && rp.OutlineDelta() == 0
}

// capNames are the names of target's cap at its sweep's Phi0 and of the one at Phi1. A Sweep that runs against its
// Revolve's angle states the two the other way round (sweeprecord.FinishArc).
func capNames(target *topo.Body) ([2][]provenance.Ref, bool) {
	roles := [2]string{provenance.RoleCapStart, provenance.RoleCapEnd}
	if sp, swept := target.Payload.(sweeprecord.Payload); swept && sp.ReverseArcCaps {
		slices.Reverse(roles[:])
	}
	var out [2][]provenance.Ref
	for i, role := range roles {
		ref := provenance.Ref{Producer: target.Origin.Producer, Role: role}
		for _, face := range topobuild.Faces(target) {
			if slices.Contains(face.Origins, ref) {
				out[i] = slices.Clone(face.Origins)
			}
		}
	}
	return out, out[0] != nil && out[1] != nil
}

// wallNames names the faces of target that the meridian segment origin names sweeps: none for a segment on the axis.
// A Sweep numbers its walls by its one span ahead of the loop and the segment.
func (m meridian) wallNames(target *topo.Body, origin prismcells.Origin) ([]provenance.Ref, bool) {
	i := origin.Segment
	if origin.Region != 0 || origin.Hole != -1 || i < 0 || i >= len(m.segs) {
		return nil, false
	}
	if m.segs[i].start.r.Sign() == 0 && m.segs[i].end.r.Sign() == 0 {
		return nil, true
	}
	role := fmt.Sprintf("side(0,%d)", i)
	if _, swept := target.Payload.(sweeprecord.Payload); swept {
		role = fmt.Sprintf("side(0,0,%d)", i)
	}
	ref := provenance.Ref{Producer: target.Origin.Producer, Role: role}
	for _, face := range topobuild.Faces(target) {
		if slices.Contains(face.Origins, ref) {
			return slices.Clone(face.Origins), true
		}
	}
	return nil, false
}

// extents is the meridian's span of axis coordinates and the farthest it reaches from the axis, for a meridian of
// whole straight lines on one side of the axis.
func (m meridian) extents() (low, high, reach *big.Rat, ok bool) {
	reach = new(big.Rat)
	for _, s := range m.segs {
		if !s.line || !s.start.natural || !s.end.natural || s.start.r.Sign() < 0 || s.end.r.Sign() < 0 {
			return nil, nil, nil, false
		}
		for _, e := range [2]end{s.start, s.end} {
			if low == nil || e.z.Cmp(low) < 0 {
				low = e.z
			}
			if high == nil || e.z.Cmp(high) > 0 {
				high = e.z
			}
			if e.r.Cmp(reach) > 0 {
				reach = e.r
			}
		}
	}
	return low, high, reach, low != nil && low.Cmp(high) < 0 && reach.Sign() > 0
}

// axialBox is a box read along a Revolve's axis: its least and greatest coordinates along the axis (0), along the
// direction its sweep starts from (1) and across both (2), from the axis point. normals holds the box's section
// walls that lie square to the axis, low and high.
type axialBox struct {
	lo, hi [3]*big.Rat
	walls  [2]int
}

// boxAlong reads the prism pp as a box whose edges run along rp's axis basis, which must be exact.
func boxAlong(rp revolveplan.Payload, pp prismrecord.Payload) (axialBox, bool) {
	out := axialBox{walls: [2]int{-1, -1}}
	lift := rp.Lift()
	b := rp.Basis()
	anchor, ok := lift.ExactAnchor()
	if !ok || lift.BasisRound(b) != ([4]float64{}) {
		return out, false
	}
	one := proofarith.MustDyOf(1)
	// along reports the basis direction that v runs along, exactly.
	basis := [3]r3.Vec{b.W, b.E0, b.E1}
	unit := func(v r3.Vec) bool {
		d := proofarith.DyVec(v)
		n := 0
		for _, c := range [3]float64{v.X, v.Y, v.Z} {
			if c != 0 {
				n++
			}
		}
		return n == 1 && proofarith.DyCmp(proofarith.DvDot(d, d), one) == 0
	}
	for _, v := range [6]r3.Vec{basis[0], basis[1], basis[2], pp.Frame.U(), pp.Frame.V(), pp.Frame.N()} {
		if !unit(v) {
			return out, false
		}
	}
	if len(pp.Profile.Outer.Segments) != 4 {
		return out, false
	}
	at := func(p sectionrecord.Point2, z float64) [3]*big.Rat {
		w := prismPoint(pp, p, z)
		d := proofarith.DvSub(w, anchor)
		var c [3]*big.Rat
		for i := range c {
			c[i] = proofarith.DvDot(d, proofarith.DyVec(basis[i])).Rat()
		}
		return c
	}
	var corners [4][3]*big.Rat
	for i, seg := range pp.Profile.Outer.Segments {
		line, ok := seg.(sectionrecord.LineSeg)
		if !ok || !natural(line.TStart, line.TEnd) || !pointOf(line.Start).ok() || !pointOf(line.End).ok() {
			return out, false
		}
		s, e := line.Start, line.End
		if line.TStart == 1 {
			s, e = e, s
		}
		// Each wall runs along one section axis, so four closed walls bound a rectangle.
		if (s.U == e.U) == (s.V == e.V) {
			return out, false
		}
		corners[i] = at(s, pp.Z0)
		for _, c := range [3][3]*big.Rat{corners[i], at(e, pp.Z0), at(s, pp.Z1)} {
			for k := range c {
				if out.lo[k] == nil || c[k].Cmp(out.lo[k]) < 0 {
					out.lo[k] = c[k]
				}
				if out.hi[k] == nil || c[k].Cmp(out.hi[k]) > 0 {
					out.hi[k] = c[k]
				}
			}
		}
	}
	for i, seg := range pp.Profile.Outer.Segments {
		line, ok := seg.(sectionrecord.LineSeg)
		if !ok {
			return out, false
		}
		s, e := at(line.Start, pp.Z0), at(line.End, pp.Z0)
		if s[0].Cmp(e[0]) != 0 {
			continue
		}
		if s[0].Cmp(out.lo[0]) == 0 {
			out.walls[0] = i
		} else if s[0].Cmp(out.hi[0]) == 0 {
			out.walls[1] = i
		}
	}
	return out, true
}

// prismPoint is the exact point of pp at section point p and height z.
func prismPoint(pp prismrecord.Payload, p sectionrecord.Point2, z float64) proofarith.DyV3 {
	w := proofarith.DvAdd(proofarith.DyVec(pp.Frame.Origin()), proofarith.DvAdd(
		proofarith.DvScale(proofarith.DyVec(pp.Frame.U()), proofarith.MustDyOf(p.U)),
		proofarith.DvScale(proofarith.DyVec(pp.Frame.V()), proofarith.MustDyOf(p.V))))
	return proofarith.DvAdd(w, proofarith.DvScale(proofarith.DyVec(pp.Frame.N()), proofarith.MustDyOf(z)))
}

// faceAt names the box's side wall square to the axis at its low end, or at its high end where high is set. It is nil
// where the box's face there is a cap.
func (x axialBox) faceAt(tool *topo.Body, high bool) []provenance.Ref {
	i := x.walls[0]
	if high {
		i = x.walls[1]
	}
	if i < 0 {
		return nil
	}
	if face := topobuild.FacesByRole(tool)[fmt.Sprintf("side(0,%d)", i)]; face != nil {
		return face.Origins
	}
	return nil
}

// coversSweep proves that across the axis the box holds everything rp sweeps out to reach from the axis. A side of the
// box may lie exactly on the axis' own plane where the sweep starts or ends there and stays on one side of it.
func (x axialBox) coversSweep(rp revolveplan.Payload, reach *big.Rat) bool {
	phi0, phi1 := rp.Phi0, rp.Phi1
	zero := func(a revolveangle.Angle) bool {
		return a.Span == nil && a.Valid() && a.Rad.Sign() == 0 && a.Turn.Sign() == 0
	}
	cosLo, cosHi := -1.0, 1.0
	if phi0 >= -math.Pi/2-angleSlack && phi1 <= math.Pi/2+angleSlack {
		cosLo = -cosPad
	}
	sinLo, sinHi := -1.0, 1.0
	// halfTurn reports that the end, of magnitude phi, denotes at most a half turn. math.Pi lies below π, so a stated
	// angle that no float exceeds does; an end read from points is held only below three radians.
	halfTurn := func(a revolveangle.Angle, phi float64) bool { return phi <= 3 || a.Span == nil && phi <= math.Pi }
	if zero(rp.Den.Phi0) && phi0 == 0 && phi1 > 0 && halfTurn(rp.Den.Phi1, phi1) {
		sinLo = 0
	}
	if zero(rp.Den.Phi1) && phi1 == 0 && phi0 < 0 && halfTurn(rp.Den.Phi0, -phi0) {
		sinHi = 0
	}
	holds := func(k int, lo, hi float64) bool {
		a, b := new(big.Rat).Mul(reach, ratOf(lo)), new(big.Rat).Mul(reach, ratOf(hi))
		return x.lo[k].Cmp(a) <= 0 && x.hi[k].Cmp(b) >= 0
	}
	return holds(1, cosLo, cosHi) && holds(2, sinLo, sinHi)
}
