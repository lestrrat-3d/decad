package revolveseat

import (
	"context"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/pair/box"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
	"github.com/lestrrat-3d/decad/internal/revolvebore"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// Section reduces an Intersect of a full Revolve and a straight prism along its axis, or a Cut of the prism from the
// Revolve, to the common-axis reduction of the Revolve and a stand-in (agent-docs/coplanar-contact-design.md §29.5): the
// Revolve of the rectangle between the prism's two cap levels, out to a radius past everything the Revolve reaches
// between them. The Revolve's part between the levels must lie inside the prism's section, so the prism and the
// stand-in hold the same part of the Revolve, and neither holds anything of it outside the levels. The answers are
// revolveplan.PrepareCommonAxis's; a miss leaves the pair to another route.
func Section(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body) (revolveplan.Payload, bool, bool, error) {
	return SectionNamed(ctx, op, a, b, nil)
}

// SectionNamed is Section for a prism whose faces take their names from origins, by role. nil reads the prism's body.
func SectionNamed(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body, origins func(role string) []provenance.Ref) (revolveplan.Payload, bool, bool, error) {
	cut, ok, empty, err := section(ctx, op, a, b, 0, origins, nil)
	if cut.inPartOnly() {
		return revolveplan.Payload{}, false, false, err
	}
	return cut.part, ok, empty, err
}

// sectioned is Section's answer with what proved it: the Revolve as read, its meridian chart, the prism's caps along the
// axis, where the axis meets its section, a bound on how far from the axis the Revolve reaches between the levels, and whether the prism's section was
// proven to hold the Revolve's part between the levels strictly inside.
type sectioned struct {
	part   revolveplan.Payload
	turned revolveplan.Payload
	chart  meridian
	span   revolvebore.AxialSpan
	centre point
	band   *big.Rat
	inside bool
}

// rounded says that part is cut at floats beside the prism's caps, whose axis coordinates are none. Only a caller that
// charges capCharge may take such a part.
func (s sectioned) rounded() bool { return s.span.Low != nil && s.span.Rounded() }

// inPartOnly says that part may only become a turned part of a prism, whose readers take a rounded cap and a plane origin
// held as two floats. A result that is a Revolve of its own has neither.
func (s sectioned) inPartOnly() bool { return s.rounded() || s.turned.OriginRest != (r3.Vec{}) }

// section is Section, with the Revolve's circle restated by quarterTurned, and with the names of the prism's faces from
// origins, or from the prism's body where that is nil. l is the room that the Revolve needs.
func section(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body, quarters int, origins func(role string) []provenance.Ref, l *lean) (sectioned, bool, bool, error) {
	host, prism, hostFirst := a, b, true
	rp, pp, ok := operandsHoled(host, prism, true)
	if !ok {
		host, prism, hostFirst = b, a, false
		rp, pp, ok = operandsHoled(host, prism, true)
	}
	if ok {
		rp, ok = quarterTurned(rp, quarters)
	}
	if !ok {
		return sectioned{}, false, false, nil
	}
	m, span, ok := axialSpan(rp, pp)
	if l == nil && (!ok || span.Rounded()) {
		// A ball is the same solid about any line through its centre, so it is read about the prism's normal.
		if ball, isBall := ballAlong(rp, pp.Frame.N(), pp.Frame.U()); isBall {
			if bm, bs, read := axialSpan(ball, pp); read && (!ok || !bs.Rounded()) {
				rp, m, span, ok = ball, bm, bs, true
			}
		}
	}
	if !ok {
		return sectioned{}, false, false, nil
	}
	centre := point{u: span.Centre[0], v: span.Centre[1]}
	walls, ok := carriersAbout(pp.Profile.Outer.Segments, centre)
	if !ok {
		return sectioned{}, false, false, nil
	}
	low, _ := order(ratOf(span.Z0), span.Low)
	_, high := order(ratOf(span.Z1), span.High)
	// A wall of the Revolve can also lie rp.ArcShift off the one it denotes.
	room := ratOf(rp.ArcShift)
	if room == nil {
		return sectioned{}, false, false, nil
	}
	room.Add(room, l.room())
	band, side, ok := m.reach(new(big.Rat).Sub(low, room), new(big.Rat).Add(high, room))
	if !ok {
		return sectioned{}, false, false, nil
	}
	band = new(big.Rat).Add(band, room)
	// A circle about the axis is the stand-in's own outer wall, in any operation.
	circle, isCircle := pp.Profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	isCircle = isCircle && len(walls) == 1 && walls[0].circle && walls[0].c.norm2().Sign() == 0
	rho := circle.Radius.Mag()
	// A second circle about the axis is the stand-in's inner wall, so a ring stands in a Union too.
	inner, isRing := 0.0, false
	if isCircle && len(pp.Profile.Holes) != 0 {
		if inner, isRing = ringHole(pp.Profile.Holes, centre, rho); !isRing || op != meshbool.OpUnion || origins != nil || l != nil {
			return sectioned{}, false, false, nil
		}
	}
	if !isCircle {
		if op != meshbool.OpIntersect && (op != meshbool.OpCut || !hostFirst) || band.Sign() <= 0 {
			return sectioned{}, false, false, nil
		}
		if !holds(pp.Profile, centre, band) {
			return sectioned{}, false, false, nil
		}
		rho = 2 * proofbound.RatFloatUp(band)
	}
	stand, ok, err := m.standIn(ctx, rp, span.Z0, span.Z1, float64(side)*inner, float64(side)*rho)
	if err != nil || !ok {
		return sectioned{}, false, false, err
	}
	caps := [2]string{provenance.RoleCapStart, provenance.RoleCapEnd}
	if span.Reversed {
		slices.Reverse(caps[:])
	}
	if origins == nil {
		faces := topobuild.FacesByRole(prism)
		origins = func(role string) []provenance.Ref {
			if face := faces[role]; face != nil {
				return face.Origins
			}
			return nil
		}
	}
	first, second := rp, stand
	if !hostFirst {
		first, second = stand, rp
	}
	reduce := revolveplan.ReduceCommonAxis
	if isRing {
		reduce = revolveplan.ReduceRing
	}
	part, ok, empty, err := reduce(ctx, op, first, second, func(origin prismcells.Origin) ([]provenance.Ref, bool, error) {
		if origin.IsB != hostFirst {
			return revolveplan.SourceFace(host, rp, origin)
		}
		// The stand-in's loop is its axis run, the cap at Z1, its outer wall and the cap at Z0. Only a circle's wall is
		// the prism's own; any other stand-in's lies past the Revolve, where the result has no point.
		role := "side(0,0)"
		switch origin.Segment {
		case 0:
			// A ring's inner wall is the hole's; every other stand-in's run is its axis.
			if !isRing {
				return nil, true, nil
			}
			role = "side(1,0)"
		case 1, 3:
			role = caps[(3-origin.Segment)/2]
		case 2:
			if !isCircle {
				return nil, false, nil
			}
		default:
			return nil, false, nil
		}
		names := origins(role)
		return slices.Clone(names), names != nil, nil
	})
	if isRing && ok {
		// A ring's Union replaces a mesh result, so it is taken only where the record answers points and sections.
		if !exactRecord(part) {
			part, ok = revolveplan.Payload{}, false
		}
		part.ArcCapSides = ok
	}
	return sectioned{part: part, turned: rp, chart: m, span: span, centre: centre, band: band, inside: !isCircle}, ok, empty, err
}

// axialSpan reads rp's meridian and the prism pp along rp's axis.
func axialSpan(rp revolveplan.Payload, pp prismrecord.Payload) (meridian, revolvebore.AxialSpan, bool) {
	m, ok := readLoop(rp)
	if !ok {
		return meridian{}, revolvebore.AxialSpan{}, false
	}
	low, high := 0.0, 1.0 // any two levels prove the frame
	if m.axisFirst >= 0 {
		from, _ := m.runStart.z.Float64()
		to, _ := m.runEnd.z.Float64()
		if proofarith.RationalFloatError(m.runStart.z, from) != 0 || proofarith.RationalFloatError(m.runEnd.z, to) != 0 {
			return meridian{}, revolvebore.AxialSpan{}, false
		}
		low, high = min(from, to), max(from, to)
	}
	span, ok := revolvebore.SpanOf(rp, low, high, pp)
	return m, span, ok
}

// ballCentre returns the centre of the ball rp sweeps, in plane coordinates, for m read from rp. It reports false where
// the meridian is not the half disc ballAlong states, or where the plane is orthonormal to rounding alone: such a plane
// sweeps a body whose radius differs across the axis. readMeridian has proved the axis direction exactly unit in it.
func ballCentre(rp revolveplan.Payload, m meridian) (sectionrecord.Point2, bool) {
	var centre *sectionrecord.Point2
	for i, s := range m.segs {
		arc, isArc := rp.Profile.Outer.Segments[i].(sectionrecord.ArcSeg)
		switch {
		case s.line && s.start.r.Sign() == 0 && s.end.r.Sign() == 0:
		case isArc && s.arc && centre == nil && s.start.r.Sign() == 0 && s.end.r.Sign() == 0:
			c := pointOf(arc.Center)
			if _, cr := m.chart(c); cr.Sign() != 0 || pointOf(arc.Start).sub(c).norm2().Cmp(pointOf(arc.End).sub(c).norm2()) != 0 {
				return sectionrecord.Point2{}, false
			}
			centre = &arc.Center
		default:
			return sectionrecord.Point2{}, false
		}
	}
	if centre == nil || !unitFrame(rp) {
		return sectionrecord.Point2{}, false
	}
	return *centre, true
}

// planeAlong returns the plane axes that send rp's axis along the unit vector along, and the direction that its meridian leaves
// the axis in along across, a unit vector square to it. ok is false where they are no floats or the two are not exactly so.
func planeAlong(rp revolveplan.Payload, along, across r3.Vec) (u, v r3.Vec, ok bool) {
	// The old plane's axes are u and v, and its axis runs along du·u + dv·v.
	du, dv := proofarith.MustDyOf(rp.Ax.DU), proofarith.MustDyOf(rp.Ax.DV)
	al, ac := proofarith.DyVec(along), proofarith.DyVec(across)
	one := proofarith.MustDyOf(1)
	u, okU := exactVec(proofarith.DvSub(proofarith.DvScale(al, du), proofarith.DvScale(ac, dv)))
	v, okV := exactVec(proofarith.DvAdd(proofarith.DvScale(al, dv), proofarith.DvScale(ac, du)))
	return u, v, okU && okV && proofarith.DvDot(al, ac).IsZero() && proofarith.DyCmp(proofarith.DvDot(al, al), one) == 0 &&
		proofarith.DyCmp(proofarith.DvDot(ac, ac), one) == 0
}

// ballAlong restates a ball about the line through its centre along the unit vector along, with across, a unit vector
// square to it, as the direction the meridian leaves the axis in. rp must be the Revolve of a half disc about its own
// diameter: one whole arc whose centre and both ends lie on the axis, the ends equally far from the centre, closed along
// the axis. The record keeps its meridian and its axis in plane coordinates and takes a new plane, so every point of
// the plane keeps its distance from the centre. The plane is first turned so that the arc starts on its first axis, as
// seen from the centre: Sketch rounds an arc's end differently on each side, and only there does it keep the corner that
// the arc shares with the axis. It reports false where rp is no such ball or the new plane is not exact.
func ballAlong(rp revolveplan.Payload, along, across r3.Vec) (revolveplan.Payload, bool) {
	m, ok := readMeridian(rp)
	if !ok {
		return revolveplan.Payload{}, false
	}
	if _, ok = ballCentre(rp, m); !ok {
		return revolveplan.Payload{}, false
	}
	for quarters := range 4 {
		turned, okTurned := quarterTurned(rp, quarters)
		if okTurned && startsOnFirstAxis(turned) {
			rp = turned
			break
		}
	}
	if m, ok = readMeridian(rp); !ok {
		return revolveplan.Payload{}, false
	}
	centre, ok := ballCentre(rp, m)
	if !ok {
		return revolveplan.Payload{}, false
	}
	uf, vf, ok := planeAlong(rp, along, across)
	if !ok {
		return revolveplan.Payload{}, false
	}
	u, v, old := proofarith.DyVec(uf), proofarith.DyVec(vf), rp.Frame
	cu, cv := proofarith.MustDyOf(centre.U), proofarith.MustDyOf(centre.V)
	at := proofarith.DvAdd(proofarith.DvAdd(proofarith.DyVec(old.Origin()), proofarith.DyVec(rp.OriginRest)),
		proofarith.DvAdd(proofarith.DvScale(proofarith.DyVec(old.U()), cu), proofarith.DvScale(proofarith.DyVec(old.V()), cv)))
	origin := proofarith.DvSub(at, proofarith.DvAdd(proofarith.DvScale(u, cu), proofarith.DvScale(v, cv)))
	o, rest, okO := twoFloats(origin)
	if !okO {
		return revolveplan.Payload{}, false
	}
	frame, err := r3.NewFrame(o, uf, vf)
	if err != nil || frame.Origin() != o || frame.U() != uf || frame.V() != vf {
		return revolveplan.Payload{}, false
	}
	out := rp
	out.OriginRest = rest
	out.Frame, out.AxisVec = frame, r3.Vec{}
	return out, true
}

// twoFloats returns v as its nearest floats and the floats they leave. ok is false where two floats do not hold a
// coordinate.
func twoFloats(v proofarith.DyV3) (near, rest r3.Vec, ok bool) {
	var held [3]float64
	for i := range held {
		held[i], _ = v[i].Float64()
		if math.IsInf(held[i], 0) {
			return r3.Vec{}, r3.Vec{}, false
		}
	}
	near = r3.NewVec(held[0], held[1], held[2])
	rest, ok = exactVec(proofarith.DvSub(v, proofarith.DyVec(near)))
	return near, rest, ok
}

// startsOnFirstAxis reports whether the arc of a half disc starts from its centre along the plane's first axis.
func startsOnFirstAxis(rp revolveplan.Payload) bool {
	for _, seg := range rp.Profile.Outer.Segments {
		if arc, ok := seg.(sectionrecord.ArcSeg); ok {
			return arc.Start.V == arc.Center.V && arc.Start.U > arc.Center.U
		}
	}
	return false
}

// exactVec is v as floats, and whether they are v exactly.
func exactVec(v proofarith.DyV3) (r3.Vec, bool) {
	var f [3]float64
	for i := range f {
		var exact bool
		if f[i], exact = v[i].Float64(); !exact {
			return r3.Vec{}, false
		}
	}
	return r3.Vec{X: f[0], Y: f[1], Z: f[2]}, true
}

// reach bounds from above the distance from the axis of every meridian point whose axis coordinate lies between z0
// and z1, and reports the sign of the meridian's side of the axis. A line with two exact ends at different levels counts
// by its part between z0 and z1, whose radii lie between those at its ends. Another line counts with both ends and the
// charge of a cut end. Two nil levels stand for the whole meridian. A whole arc counts by its carrier circle: the centre's distance plus the half chord of the circle
// at the level between z0 and z1 nearest its centre. It reports false where a segment is of another kind.
func (m meridian) reach(z0, z1 *big.Rat) (*big.Rat, int, bool) {
	band, side := new(big.Rat), 0
	raise := func(r *big.Rat) {
		if r.Sign() != 0 && side == 0 {
			side = r.Sign()
		}
		if r = new(big.Rat).Abs(r); r.Cmp(band) > 0 {
			band = r
		}
	}
	for _, s := range m.segs {
		switch {
		case s.line:
			lo, hi := order(s.start.z, s.end.z) // a segment of another kind may have no ends read
			if z0 != nil && (new(big.Rat).Add(hi, m.charge).Cmp(z0) < 0 || new(big.Rat).Sub(lo, m.charge).Cmp(z1) > 0) {
				continue
			}
			if z0 != nil && s.start.natural && s.end.natural && lo.Cmp(hi) != 0 {
				for _, z := range []*big.Rat{z0, z1} {
					if z.Cmp(lo) < 0 {
						z = lo
					} else if z.Cmp(hi) > 0 {
						z = hi
					}
					t := new(big.Rat).Quo(new(big.Rat).Sub(z, s.start.z), new(big.Rat).Sub(s.end.z, s.start.z))
					raise(new(big.Rat).Add(s.start.r, t.Mul(t, new(big.Rat).Sub(s.end.r, s.start.r))))
				}
				continue
			}
			for _, e := range []end{s.start, s.end} {
				raise(e.r)
				if !e.natural {
					raise(new(big.Rat).Add(new(big.Rat).Abs(e.r), m.charge))
				}
			}
		case s.arc:
			raise(s.start.r)
			raise(s.end.r)
			// d is how far the centre's level lies outside [z0, z1].
			d := new(big.Rat)
			if z0 != nil && s.cz.Cmp(z0) < 0 {
				d.Sub(z0, s.cz)
			} else if z0 != nil && s.cz.Cmp(z1) > 0 {
				d.Sub(s.cz, z1)
			}
			half2 := new(big.Rat).Sub(s.rMax2, new(big.Rat).Mul(d, d))
			if half2.Sign() <= 0 {
				continue
			}
			half := ratOf(math.Nextafter(math.Sqrt(proofbound.RatFloatUp(half2)), math.Inf(1)))
			if half == nil {
				return nil, 0, false
			}
			raise(new(big.Rat).Add(new(big.Rat).Abs(s.cr), half))
		default:
			return nil, 0, false
		}
	}
	return band, side, side != 0
}

// ringHole returns the radius of a section's one hole where that hole is a whole circle about centre, inside outer.
func ringHole(holes []sectionrecord.LoopRecord, centre point, outer float64) (float64, bool) {
	if len(holes) != 1 || len(holes[0].Segments) != 1 {
		return 0, false
	}
	circle, ok := holes[0].Segments[0].(sectionrecord.CircleSeg)
	if !ok {
		return 0, false
	}
	walls, ok := carriersAbout(holes[0].Segments, centre)
	r := circle.Radius.Mag()
	return r, ok && walls[0].circle && walls[0].c.norm2().Sign() == 0 && r > 0 && r < outer
}

// exactRecord reports a full Revolve with no cut charge on axes that the point and section readers take exactly: a
// cardinal frame, a signed-axis placement and an exact axis along one plane axis.
func exactRecord(rp revolveplan.Payload) bool {
	ax := rp.Ax
	return rp.Full && rp.Den.OneTurn() && rp.OutlineDelta() == 0 && rp.OriginRest == (r3.Vec{}) &&
		box.CardinalBasis(rp.Frame.U(), rp.Frame.V(), rp.Frame.N()) && box.SignedAxisTransform(rp.Xform) &&
		ax.AUBound == 0 && ax.AVBound == 0 && ax.DUBound == 0 && ax.DVBound == 0 && ax.RadialAdmitAllow == 0 &&
		ax.Snap == (revolveaxis.SnapAllow{}) && (math.Abs(ax.DU) == 1 && ax.DV == 0 || ax.DU == 0 && math.Abs(ax.DV) == 1)
}

// standIn is the Revolve about rp's axis of the rectangle between the axis levels z0 and z1, from the signed distance
// inner out to rho, with rp's frame and placement. Its loop is the inner run, which is the axis run where inner is zero,
// the cap at z1, the outer wall and the cap at z0.
func (m meridian) standIn(ctx context.Context, rp revolveplan.Payload, z0, z1, inner, rho float64) (revolveplan.Payload, bool, error) {
	at := func(z, r float64) (sectionrecord.Point2, bool) {
		zr, rr := ratOf(z), ratOf(r)
		if zr == nil || rr == nil {
			return sectionrecord.Point2{}, false
		}
		// chart's inverse: the axis point at z, moved r across the axis.
		u := new(big.Rat).Add(m.au, new(big.Rat).Sub(new(big.Rat).Mul(zr, m.du), new(big.Rat).Mul(rr, m.dv)))
		v := new(big.Rat).Add(m.av, new(big.Rat).Add(new(big.Rat).Mul(zr, m.dv), new(big.Rat).Mul(rr, m.du)))
		uf, _ := u.Float64()
		vf, _ := v.Float64()
		return sectionrecord.Point2{U: uf, V: vf},
			proofarith.RationalFloatError(u, uf) == 0 && proofarith.RationalFloatError(v, vf) == 0
	}
	var p [4]sectionrecord.Point2
	for i, zr := range [4][2]float64{{z0, inner}, {z1, inner}, {z1, rho}, {z0, rho}} {
		var ok bool
		if p[i], ok = at(zr[0], zr[1]); !ok {
			return revolveplan.Payload{}, false, nil
		}
	}
	out := rp
	out.Profile.Outer.Segments = []sectionrecord.CurveSegment{seg(p[0], p[1]), seg(p[1], p[2]), seg(p[2], p[3]), seg(p[3], p[0])}
	line := revolveaxis.Line2{AU: rp.Ax.AU, AV: rp.Ax.AV, DU: rp.Ax.DU, DV: rp.Ax.DV}
	ax, side, err := revolveplan.ResolveAxisSide(ctx, out.Profile, line, freeform.NewFreeformWork())
	if err := ctx.Err(); err != nil {
		return revolveplan.Payload{}, false, err
	}
	if err != nil || side != 1 || ax != rp.Ax && !sameLine(ax, rp.Ax) {
		//nolint:nilerr // An unresolved axis side is an admission miss; cancellation returned above.
		return revolveplan.Payload{}, false, nil
	}
	out.Ax, out.RadialProof, out.AxisVec = ax, ax.RadialProof, rp.AxisVec
	out.SourceSideOrigins, out.SectionCutsOnly, out.Carriers = nil, false, nil
	out.ArcShift, out.ShiftedLines = 0, false
	return out, true, nil
}

// sameLine reports that two resolved axes are one recorded line with the same bounds, as the common-axis reduction
// requires.
func sameLine(a, b revolveaxis.Frame) bool {
	return a.AU == b.AU && a.AV == b.AV && a.DU == b.DU && a.DV == b.DV &&
		a.AUBound == b.AUBound && a.AVBound == b.AVBound && a.DUBound == b.DUBound && a.DVBound == b.DVBound
}
