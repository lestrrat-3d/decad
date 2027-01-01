package cavityrecord

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
	"github.com/lestrrat-3d/decad/internal/revolvebore"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

type vec [3]*big.Rat

// clearance is a proven distance between the surface of the turned solid that outer records and the prism that void
// records, where the prism lies strictly inside it. ok is false where that is not proven, or the pair is of another
// kind: a ring torus holds a straight-walled prism with no hole (torusClearance), and a ball a prism bounded by whole
// circles (ballClearance). Neither record holds a displacement.
func clearance(outer revolveplan.Payload, void prismrecord.Payload) (float64, bool) {
	if !wholeTurn(outer) {
		return 0, false
	}
	if center, radius, ok := ball(outer); ok {
		return ballClearance(outer, center, radius, void)
	}
	return torusClearance(outer, void)
}

// proven is the clearance of a pair of operands: a turned solid holding a prism (clearance), or a cylinder or a turned
// solid with straight walls holding a ring torus (hostClearance, turnedClearance). ok is false for any other pair.
func proven(outer, void topo.Payload) (float64, bool) {
	switch host := outer.(type) {
	case revolveplan.Payload:
		switch tool := void.(type) {
		case prismrecord.Payload:
			return clearance(host, tool)
		case revolveplan.Payload:
			return turnedClearance(host, tool)
		}
	case prismrecord.Payload:
		if tool, ok := void.(revolveplan.Payload); ok {
			return hostClearance(host, tool)
		}
	}
	return 0, false
}

// ring is a whole-turn ring torus under its placement: its centre and the direction of its axis in world coordinates, and
// its radii.
type ring struct {
	center, axis vec
	major, minor *big.Rat
	stretch      *big.Rat // of its placed frame
}

// ringOf reads the ring torus that p records, in exact rationals. ok is false where p is no such solid.
func ringOf(p revolveplan.Payload) (ring, bool) {
	if !wholeTurn(p) {
		return ring{}, false
	}
	tube, ok := torusCircle(p)
	if !ok {
		return ring{}, false
	}
	from, at, ok := placedPlane(p.Frame, p.Xform)
	if !ok {
		return ring{}, false
	}
	charge, err := massmoment.MapChargeOf(from)
	if err != nil {
		return ring{}, false
	}
	au, av := rat(p.Ax.AU), rat(p.Ax.AV)
	du, dv := rat(p.Ax.DU), rat(p.Ax.DV)
	tu, tv := rat(tube.Center.U), rat(tube.Center.V)
	out := ring{minor: rat(tube.Radius.Base()), stretch: rat(charge.Stretch)}
	out.major = sub(mul(sub(tv, av), du), mul(sub(tu, au), dv))
	out.major.Abs(out.major)
	if out.major.Cmp(out.minor) <= 0 {
		return ring{}, false // not a ring torus
	}
	height := add(mul(sub(tu, au), du), mul(sub(tv, av), dv))
	out.axis = apply(from, vec{du, dv, new(big.Rat)})
	out.center = apply(from, vec{add(au, mul(du, height)), add(av, mul(dv, height)), new(big.Rat)})
	for k := range out.center {
		out.center[k] = add(out.center[k], at[k])
	}
	return out, true
}

// hostPlane maps world coordinates into the plane coordinates and level of a placed plane.
type hostPlane struct {
	inverse [3][3]*big.Rat
	origin  vec
	stretch *big.Rat // of the placed frame
}

func hostPlaneOf(frame r3.Frame, xform r3.Transform) (hostPlane, bool) {
	from, at, ok := placedPlane(frame, xform)
	if !ok {
		return hostPlane{}, false
	}
	inverse, ok := invert(from)
	if !ok {
		return hostPlane{}, false
	}
	charge, err := massmoment.MapChargeOf(from)
	if err != nil {
		return hostPlane{}, false
	}
	return hostPlane{inverse: inverse, origin: at, stretch: rat(charge.Stretch)}, true
}

func (h hostPlane) point(at vec) vec {
	var rel vec
	for k := range rel {
		rel[k] = sub(at[k], h.origin[k])
	}
	return apply(h.inverse, rel)
}

// less is gap less what the host's and the torus's placed frames may take from it, where no length it was read from
// exceeds size. With defects a and b of at most a half, (1+b)/(1-a) is at most 1+2(a+b), so this covers every such
// length, whichever of the two frames it was read through. ok is false where nothing is left.
func (h hostPlane) less(gap *big.Rat, tool ring, size *big.Rat) (float64, bool) {
	slack := mul(big.NewRat(4, 1), mul(add(h.stretch, tool.stretch), size))
	out := proofbound.RatFloatDown(sub(gap, slack))
	return out, out > 0
}

// hostClearance is a proven distance between the surface of the cylinder that host records and the ring torus that void
// records, where the torus lies strictly inside it and its axis is exactly parallel to the cylinder's. ok is false where
// that is not proven, or the pair is of another kind. All coordinates are read as exact rationals in the host's plane.
func hostClearance(host prismrecord.Payload, void revolveplan.Payload) (float64, bool) {
	if !exactPrism(host) || len(host.Profile.Holes) != 0 {
		return 0, false
	}
	circle, ok1 := circlePrism(host)
	tool, ok2 := ringOf(void)
	if !ok1 || !ok2 {
		return 0, false
	}
	plane, ok := hostPlaneOf(host.Frame, host.Xform)
	if !ok {
		return 0, false
	}
	// The torus's axis runs along the cylinder's normal.
	along := apply(plane.inverse, tool.axis)
	if along[0].Sign() != 0 || along[1].Sign() != 0 {
		return 0, false
	}
	// q is the torus's centre in the cylinder's plane coordinates and level.
	q := plane.point(tool.center)
	wu, wv := sub(q[0], rat(circle.Center.U)), sub(q[1], rat(circle.Center.V))
	offset := proofbound.RatSqrtUp(add(mul(wu, wu), mul(wv, wv)))
	if math.IsInf(offset, 0) {
		return 0, false
	}
	radius := rat(circle.Radius.Base())
	reach := add(rat(offset), add(tool.major, tool.minor))
	gap := sub(radius, reach)
	for _, level := range []*big.Rat{sub(q[2], rat(host.Z0)), sub(rat(host.Z1), q[2])} {
		if room := sub(level, tool.minor); room.Cmp(gap) < 0 {
			gap = room
		}
	}
	return plane.less(gap, tool, add(radius, reach))
}

// turnedClearance is hostClearance for a whole turn of a meridian of straight lines (revolvebore.LinearMeridian), such
// as a cone frustum. With d the distance between the two axes, a point of the torus is at a radius of at most d + major
// + x and a level of center + y, where (x, y) is in the disc of the minor radius. The meridian's lines face away from the
// axis or along it, so that disc about (d + major, center) is as near to each line as the torus is. A disc on the inner
// side of every line is inside the meridian, convex or not. A turn recorded after rounding its stated sweep is declined,
// since contact and outline readings of such a solid take the mesh.
func turnedClearance(host, void revolveplan.Payload) (float64, bool) {
	if !wholeTurn(host) || host.Den.Snapped || void.Den.Snapped {
		return 0, false
	}
	mer, ok := revolvebore.LinearMeridian(host)
	if !ok {
		return 0, false
	}
	tool, ok := ringOf(void)
	if !ok {
		return 0, false
	}
	plane, ok := hostPlaneOf(host.Frame, host.Xform)
	if !ok {
		return 0, false
	}
	au, av := rat(host.Ax.AU), rat(host.Ax.AV)
	du, dv := rat(host.Ax.DU), rat(host.Ax.DV)
	// level is along the host's axis, and across is the in-plane direction square to it.
	level := func(u, v *big.Rat) *big.Rat { return add(mul(sub(u, au), du), mul(sub(v, av), dv)) }
	across := func(u, v *big.Rat) *big.Rat { return sub(mul(sub(v, av), du), mul(sub(u, au), dv)) }
	along := apply(plane.inverse, tool.axis)
	if along[2].Sign() != 0 || mul(along[1], du).Cmp(mul(along[0], dv)) != 0 {
		return 0, false
	}
	q := plane.point(tool.center)
	w := across(q[0], q[1])
	offset := proofbound.RatSqrtUp(add(mul(w, w), mul(q[2], q[2])))
	if math.IsInf(offset, 0) {
		return 0, false
	}
	z, r := level(q[0], q[1]), add(rat(offset), tool.major)

	type corner struct{ z, r *big.Rat }
	corners := make([]corner, len(host.Profile.Outer.Segments))
	for i, segment := range host.Profile.Outer.Segments {
		line, ok := segment.(sectionrecord.LineSeg)
		if !ok {
			return 0, false
		}
		start := line.Start
		if line.TStart == 1 {
			start = line.End
		}
		u, v := rat(start.U), rat(start.V)
		corners[i] = corner{z: level(u, v), r: across(u, v)}
	}
	// turn is twice the signed area, whose sign says on which side of each line the inside is.
	turn := new(big.Rat)
	for i, a := range corners {
		b := corners[(i+1)%len(corners)]
		turn.Add(turn, sub(mul(a.z, b.r), mul(b.z, a.r)))
	}
	var gap *big.Rat
	for i, a := range corners {
		b := corners[(i+1)%len(corners)]
		if a.r.Sign() == 0 && b.r.Sign() == 0 {
			continue // the axis
		}
		dz, dr := sub(b.z, a.z), sub(b.r, a.r)
		side := sub(mul(dz, sub(r, a.r)), mul(dr, sub(z, a.z)))
		if turn.Sign() < 0 {
			side.Neg(side)
		}
		length := proofbound.RatSqrtUp(add(mul(dz, dz), mul(dr, dr)))
		if side.Sign() <= 0 || math.IsInf(length, 0) {
			return 0, false
		}
		if room := sub(new(big.Rat).Quo(side, rat(length)), tool.minor); gap == nil || room.Cmp(gap) < 0 {
			gap = room
		}
	}
	if gap == nil {
		return 0, false
	}
	return plane.less(gap, tool, add(add(r, tool.minor), sub(rat(mer.High), rat(mer.Low))))
}

// torusClearance is clearance for a ring torus, one whole circle turned: the corners of the prism are mapped into the
// torus's plane coordinates in exact rationals, and every point of the prism lies in the hull of those corners.
func torusClearance(outer revolveplan.Payload, void prismrecord.Payload) (float64, bool) {
	circle, ok := torusCircle(outer)
	if !ok {
		return 0, false
	}
	corners, ok := prismCorners(void)
	if !ok {
		return 0, false
	}
	fromTool, toolAt, ok := placedPlane(void.Frame, void.Xform)
	if !ok {
		return 0, false
	}
	toHost, hostAt, ok := placedPlane(outer.Frame, outer.Xform)
	if !ok {
		return 0, false
	}
	inverse, ok := invert(toHost)
	if !ok {
		return 0, false
	}
	au, av := rat(outer.Ax.AU), rat(outer.Ax.AV)
	du, dv := rat(outer.Ax.DU), rat(outer.Ax.DV)
	// radial is the in-plane direction square to the axis.
	radial := func(u, v *big.Rat) *big.Rat { return sub(mul(sub(v, av), du), mul(sub(u, au), dv)) }
	axial := func(u, v *big.Rat) *big.Rat { return add(mul(sub(u, au), du), mul(sub(v, av), dv)) }
	cu, cv := rat(circle.Center.U), rat(circle.Center.V)
	major, height := radial(cu, cv), axial(cu, cv)
	major.Abs(major)
	minor := rat(circle.Radius.Base())
	if major.Cmp(minor) <= 0 {
		return 0, false // not a ring torus
	}

	type point struct{ w, n, z *big.Rat }
	points := make([]point, len(corners))
	sumW, sumN := new(big.Rat), new(big.Rat)
	for i, corner := range corners {
		at := apply(fromTool, corner)
		var rel vec
		for k := range rel {
			rel[k] = sub(add(at[k], toolAt[k]), hostAt[k])
		}
		q := apply(inverse, rel)
		points[i] = point{w: radial(q[0], q[1]), n: q[2], z: axial(q[0], q[1])}
		sumW.Add(sumW, points[i].w)
		sumN.Add(sumN, points[i].n)
	}
	// The distance from the axis is convex, so its largest value is at a corner. It is at least the component along any
	// one direction across the axis, which is linear: the corners' mean direction gives the least over the hull.
	far, high := new(big.Rat), new(big.Rat)
	var along *big.Rat
	for _, p := range points {
		if r2 := add(mul(p.w, p.w), mul(p.n, p.n)); r2.Cmp(far) > 0 {
			far = r2
		}
		if d := new(big.Rat).Abs(sub(p.z, height)); d.Cmp(high) > 0 {
			high = d
		}
		if a := add(mul(p.w, sumW), mul(p.n, sumN)); along == nil || a.Cmp(along) < 0 {
			along = a
		}
	}
	norm := add(mul(sumW, sumW), mul(sumN, sumN))
	if along == nil || along.Sign() <= 0 || norm.Sign() == 0 {
		return 0, false
	}
	nearest := proofbound.RatSqrtDown(new(big.Rat).Quo(mul(along, along), norm))
	farthest := proofbound.RatSqrtUp(far)
	if math.IsInf(farthest, 0) || math.IsInf(nearest, 0) {
		return 0, false
	}
	off := sub(rat(farthest), major)
	if other := sub(major, rat(nearest)); other.Cmp(off) > 0 {
		off = other
	}
	if off.Sign() < 0 {
		off.SetInt64(0)
	}
	reach := proofbound.RatSqrtUp(add(mul(off, off), mul(high, high)))
	if math.IsInf(reach, 0) {
		return 0, false
	}
	gap := sub(minor, rat(reach))
	if gap.Sign() <= 0 {
		return 0, false
	}
	// The gap is read in plane coordinates, and the placed frame may shorten it.
	charge, err := massmoment.MapChargeOf(toHost)
	if err != nil {
		return 0, false
	}
	gap = mul(gap, sub(big.NewRat(1, 1), rat(charge.Stretch)))
	out := proofbound.RatFloatDown(gap)
	return out, out > 0
}

// wholeTurn reports whether p is a solid Revolve through exactly one turn (Full also holds for a sweep short of a
// turn), about an axis along a plane axis, without a displacement.
func wholeTurn(p revolveplan.Payload) bool {
	return p.Full && p.Den.OneTurn() && !p.SurfaceResult && p.OutlineDelta() == 0 && !p.SectionWhole && p.OriginRest == (r3.Vec{}) &&
		len(p.BlendSegs) == 0 && p.BlendKind == "" && !p.DraftCircleCaps && !p.DraftCircleShellRoles &&
		len(p.Profile.Holes) == 0 &&
		p.Ax.AUBound == 0 && p.Ax.AVBound == 0 && p.Ax.DUBound == 0 && p.Ax.DVBound == 0 &&
		p.Ax.Snap == (revolveaxis.SnapAllow{}) && p.Ax.RadialAdmitAllow == 0 &&
		(p.Ax.DU == 0 && math.Abs(p.Ax.DV) == 1 || p.Ax.DV == 0 && math.Abs(p.Ax.DU) == 1)
}

// torusCircle is the meridian of a whole turn that is a torus.
func torusCircle(p revolveplan.Payload) (sectionrecord.CircleSeg, bool) {
	if len(p.Profile.Outer.Segments) != 1 {
		return sectionrecord.CircleSeg{}, false
	}
	circle, ok := p.Profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	return circle, ok && math.Abs(circle.TEnd-circle.TStart) == 1
}

// ball is the centre, in plane coordinates, and the radius of a whole turn that is a ball: a half disc, one whole arc
// and one whole line, whose centre and ends are on the axis.
func ball(p revolveplan.Payload) (vec, *big.Rat, bool) {
	segments := p.Profile.Outer.Segments
	if len(segments) != 2 {
		return vec{}, nil, false
	}
	arc, isArc := segments[0].(sectionrecord.ArcSeg)
	line, isLine := segments[1].(sectionrecord.LineSeg)
	if !isArc {
		arc, isArc = segments[1].(sectionrecord.ArcSeg)
		line, isLine = segments[0].(sectionrecord.LineSeg)
	}
	if !isArc || !isLine || math.Abs(arc.TEnd-arc.TStart) != 1 || math.Abs(line.TEnd-line.TStart) != 1 ||
		(line.Start != arc.Start || line.End != arc.End) && (line.Start != arc.End || line.End != arc.Start) {
		return vec{}, nil, false
	}
	// The axis runs along a plane axis, so a point is on it where one coordinate equals the axis's own.
	on := func(q sectionrecord.Point2) bool {
		return p.Ax.DV == 0 && q.V == p.Ax.AV || p.Ax.DU == 0 && q.U == p.Ax.AU
	}
	if !on(arc.Center) || !on(arc.Start) || !on(arc.End) {
		return vec{}, nil, false
	}
	center := vec{rat(arc.Center.U), rat(arc.Center.V), new(big.Rat)}
	from, to := vec{rat(arc.Start.U), rat(arc.Start.V)}, vec{rat(arc.End.U), rat(arc.End.V)}
	k := 0
	if p.Ax.DU == 0 {
		k = 1
	}
	if center[0] == nil || center[1] == nil || from[k] == nil || to[k] == nil {
		return vec{}, nil, false
	}
	radius := new(big.Rat).Abs(sub(from[k], center[k]))
	// The ends are on the two sides of the centre at the same distance.
	if radius.Sign() == 0 || add(from[k], to[k]).Cmp(add(center[k], center[k])) != 0 {
		return vec{}, nil, false
	}
	return center, radius, true
}

// ballClearance is clearance for a ball: every point of the prism is within the outer circle's radius of the line
// through its centre square to the prism's plane, and between the two levels.
func ballClearance(outer revolveplan.Payload, center vec, radius *big.Rat, void prismrecord.Payload) (float64, bool) {
	circle, ok := circlePrism(void)
	if !ok {
		return 0, false
	}
	fromTool, toolAt, ok := placedPlane(void.Frame, void.Xform)
	if !ok {
		return 0, false
	}
	toHost, hostAt, ok := placedPlane(outer.Frame, outer.Xform)
	if !ok {
		return 0, false
	}
	inverse, ok := invert(fromTool)
	if !ok {
		return 0, false
	}
	rel := apply(toHost, center)
	for k := range rel {
		rel[k] = sub(add(rel[k], hostAt[k]), toolAt[k])
	}
	// q is the ball's centre in the prism's plane coordinates and level.
	q := apply(inverse, rel)
	cu, cv, r := rat(circle.Center.U), rat(circle.Center.V), rat(circle.Radius.Base())
	z0, z1 := rat(void.Z0), rat(void.Z1)
	if cu == nil || cv == nil || r == nil || z0 == nil || z1 == nil {
		return 0, false
	}
	du, dv := sub(cu, q[0]), sub(cv, q[1])
	offset := proofbound.RatSqrtUp(add(mul(du, du), mul(dv, dv)))
	high := new(big.Rat).Abs(sub(z0, q[2]))
	if other := new(big.Rat).Abs(sub(z1, q[2])); other.Cmp(high) > 0 {
		high = other
	}
	if math.IsInf(offset, 0) {
		return 0, false
	}
	wide := add(rat(offset), r)
	far := proofbound.RatSqrtUp(add(mul(wide, wide), mul(high, high)))
	if math.IsInf(far, 0) {
		return 0, false
	}
	// Each placed frame may stretch or shorten a length: the ball's radius is read at its shortest and the prism's reach
	// at its longest.
	host, err := massmoment.MapChargeOf(toHost)
	if err != nil {
		return 0, false
	}
	tool, err := massmoment.MapChargeOf(fromTool)
	if err != nil {
		return 0, false
	}
	one := big.NewRat(1, 1)
	gap := sub(mul(radius, sub(one, rat(host.Stretch))), mul(rat(far), add(one, rat(tool.Stretch))))
	out := proofbound.RatFloatDown(gap)
	return out, out > 0
}

// circlePrism is the outer circle of a prism bounded by whole circles.
func circlePrism(p prismrecord.Payload) (sectionrecord.CircleSeg, bool) {
	if !exactPrism(p) {
		return sectionrecord.CircleSeg{}, false
	}
	var outer sectionrecord.CircleSeg
	for i, loop := range append([]sectionrecord.LoopRecord{p.Profile.Outer}, p.Profile.Holes...) {
		if len(loop.Segments) != 1 {
			return sectionrecord.CircleSeg{}, false
		}
		circle, ok := loop.Segments[0].(sectionrecord.CircleSeg)
		if !ok || math.Abs(circle.TEnd-circle.TStart) != 1 {
			return sectionrecord.CircleSeg{}, false
		}
		if i == 0 {
			outer = circle
		}
	}
	return outer, true
}

// exactPrism reports whether p is a solid straight-walled prism without a displacement.
func exactPrism(p prismrecord.Payload) bool {
	return !p.SurfaceResult && p.SectionDelta == 0 && p.Z0Delta == 0 && p.Z1Delta == 0 && p.BlendSegs == nil &&
		p.BlendCarriers == nil && p.Rounded == nil
}

// prismCorners are the corners of a straight-walled prism, in plane coordinates and its level.
func prismCorners(p prismrecord.Payload) ([]vec, bool) {
	if !exactPrism(p) || len(p.Profile.Holes) != 0 {
		return nil, false
	}
	z0, z1 := rat(p.Z0), rat(p.Z1)
	out := make([]vec, 0, 4*len(p.Profile.Outer.Segments))
	for _, segment := range p.Profile.Outer.Segments {
		line, ok := segment.(sectionrecord.LineSeg)
		if !ok || z0 == nil || z1 == nil {
			return nil, false
		}
		for _, end := range []sectionrecord.Point2{line.Start, line.End} {
			u, v := rat(end.U), rat(end.V)
			if u == nil || v == nil {
				return nil, false
			}
			out = append(out, vec{u, v, z0}, vec{u, v, z1})
		}
	}
	return out, len(out) != 0
}

// placedPlane is the exact map of a placed plane: its linear part and where its origin lands.
func placedPlane(frame r3.Frame, xform r3.Transform) ([3][3]*big.Rat, vec, bool) {
	linear, err := massmoment.PlaneMap(frame, xform)
	if err != nil {
		return linear, vec{}, false
	}
	turn, err := massmoment.PlacementRotation(xform)
	if err != nil {
		return linear, vec{}, false
	}
	origin, ok1 := massmoment.ExactVec(frame.Origin())
	move, ok2 := massmoment.ExactVec(xform.Translation())
	if !ok1 || !ok2 {
		return linear, vec{}, false
	}
	at := apply(turn, origin)
	for i := range at {
		at[i] = add(at[i], move[i])
	}
	return linear, at, true
}

// invert is the exact inverse of m, from its adjugate.
func invert(m [3][3]*big.Rat) ([3][3]*big.Rat, bool) {
	var out [3][3]*big.Rat
	det := massmoment.Determinant(m)
	if det.Sign() == 0 {
		return out, false
	}
	for i := range 3 {
		for j := range 3 {
			a, b := (i+1)%3, (i+2)%3
			c, d := (j+1)%3, (j+2)%3
			out[j][i] = new(big.Rat).Quo(sub(mul(m[a][c], m[b][d]), mul(m[a][d], m[b][c])), det)
		}
	}
	return out, true
}

func apply(m [3][3]*big.Rat, v vec) vec {
	var out vec
	for i := range out {
		out[i] = add(add(mul(m[i][0], v[0]), mul(m[i][1], v[1])), mul(m[i][2], v[2]))
	}
	return out
}

func rat(f float64) *big.Rat {
	if math.IsNaN(f) || math.IsInf(f, 0) {
		return nil
	}
	return new(big.Rat).SetFloat64(f)
}

func add(a, b *big.Rat) *big.Rat { return new(big.Rat).Add(a, b) }
func sub(a, b *big.Rat) *big.Rat { return new(big.Rat).Sub(a, b) }
func mul(a, b *big.Rat) *big.Rat { return new(big.Rat).Mul(a, b) }
