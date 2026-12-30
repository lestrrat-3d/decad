package cavityrecord

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
)

type vec [3]*big.Rat

// clearance is a proven distance between the surface of the turned solid that outer records and the prism that void
// records, where the prism lies strictly inside it. ok is false where that is not proven, or the pair is of another
// kind: a ring torus holds a straight-walled prism with no hole or a prism bounded by whole circles (torusClearance),
// and a ball a prism bounded by whole circles (ballClearance). Neither record holds a displacement.
func clearance(outer revolveplan.Payload, void prismrecord.Payload) (float64, bool) {
	if !wholeTurn(outer) {
		return 0, false
	}
	if center, radius, ok := ball(outer); ok {
		return ballClearance(outer, center, radius, void)
	}
	return torusClearance(outer, void)
}

// torusClearance is clearance for a ring torus, one whole circle turned. The prism is mapped into the torus's plane
// coordinates in exact rationals: every point of it lies in the hull of its corners, or of the two discs its outer
// circle makes at its levels.
func torusClearance(outer revolveplan.Payload, void prismrecord.Payload) (float64, bool) {
	circle, ok := torusCircle(outer)
	if !ok {
		return 0, false
	}
	// points are a straight-walled prism's corners, or the centres of a round one's two discs of the given radius.
	disc, round := circlePrism(void)
	var discRadius *big.Rat
	var corners []vec
	if round {
		u, v, z0, z1 := rat(disc.Center.U), rat(disc.Center.V), rat(void.Z0), rat(void.Z1)
		discRadius = rat(disc.Radius.Base())
		if u == nil || v == nil || z0 == nil || z1 == nil || discRadius == nil {
			return 0, false
		}
		corners = []vec{{u, v, z0}, {u, v, z1}}
	} else if corners, ok = prismCorners(void); !ok {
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
	if along == nil || norm.Sign() == 0 {
		return 0, false
	}
	farthest := proofbound.RatSqrtUp(far)
	if math.IsInf(farthest, 0) {
		return 0, false
	}
	outward := rat(farthest)
	if round {
		// The discs' two in-plane directions, in the torus's radial, normal and axial parts.
		var spread [2]point
		for i := range spread {
			q := apply(inverse, apply(fromTool, unit(i)))
			spread[i] = point{
				w: sub(mul(q[1], du), mul(q[0], dv)), n: q[2], z: add(mul(q[0], du), mul(q[1], dv)),
			}
		}
		a, c := spread[0], spread[1]
		// A linear reading f of a disc spans its radius times sqrt(f(a)^2 + f(c)^2) either side of the centre's.
		width := func(fa, fc *big.Rat) (*big.Rat, bool) {
			root := proofbound.RatSqrtUp(add(mul(fa, fa), mul(fc, fc)))
			if math.IsInf(root, 0) {
				return nil, false
			}
			return mul(discRadius, rat(root)), true
		}
		rise, ok1 := width(a.z, c.z)
		back, ok2 := width(add(mul(a.w, sumW), mul(a.n, sumN)), add(mul(c.w, sumW), mul(c.n, sumN)))
		// The farthest the disc reaches from the axis takes the largest stretch of its projection across the axis.
		aa, cc := add(mul(a.w, a.w), mul(a.n, a.n)), add(mul(c.w, c.w), mul(c.n, c.n))
		ac := add(mul(a.w, c.w), mul(a.n, c.n))
		half := big.NewRat(1, 2)
		mean, diff := mul(add(aa, cc), half), mul(sub(aa, cc), half)
		root := proofbound.RatSqrtUp(add(mul(diff, diff), mul(ac, ac)))
		if !ok1 || !ok2 || math.IsInf(root, 0) {
			return 0, false
		}
		stretch := proofbound.RatSqrtUp(add(mean, rat(root)))
		if math.IsInf(stretch, 0) {
			return 0, false
		}
		high = add(high, rise)
		along = sub(along, back)
		outward = add(outward, mul(discRadius, rat(stretch)))
	}
	if along.Sign() <= 0 {
		return 0, false
	}
	nearest := proofbound.RatSqrtDown(new(big.Rat).Quo(mul(along, along), norm))
	if math.IsInf(nearest, 0) {
		return 0, false
	}
	off := sub(outward, major)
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
	return p.Full && p.Den.OneTurn() && !p.SurfaceResult && p.SectionDelta == 0 && !p.SectionWhole && p.OriginRest == (r3.Vec{}) &&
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

// unit is the i-th coordinate direction.
func unit(i int) vec {
	v := vec{new(big.Rat), new(big.Rat), new(big.Rat)}
	v[i].SetInt64(1)
	return v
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
