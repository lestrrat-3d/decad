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

// clearance is a proven distance between the surface of the ring torus that outer records and the prism that void
// records, where the prism lies strictly inside the torus. ok is false where that is not proven, or a record is of
// another kind: outer is exactly one turn (Full also holds for a sweep short of a turn) of one whole circle about an axis along a plane axis, and void a straight-walled
// prism with no hole, both without a displacement. The corners of the prism are mapped into the torus's plane
// coordinates in exact rationals, and every point of the prism lies in the hull of those corners.
func clearance(outer revolveplan.Payload, void prismrecord.Payload) (float64, bool) {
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

// torusCircle is the meridian of a record that is a whole torus.
func torusCircle(p revolveplan.Payload) (sectionrecord.CircleSeg, bool) {
	if !p.Full || !p.Den.OneTurn() || p.SurfaceResult || p.SectionDelta != 0 || p.SectionWhole || p.OriginRest != (r3.Vec{}) ||
		len(p.BlendSegs) != 0 || p.BlendKind != "" || p.DraftCircleCaps || p.DraftCircleShellRoles ||
		len(p.Profile.Holes) != 0 || len(p.Profile.Outer.Segments) != 1 ||
		p.Ax.AUBound != 0 || p.Ax.AVBound != 0 || p.Ax.DUBound != 0 || p.Ax.DVBound != 0 ||
		p.Ax.Snap != (revolveaxis.SnapAllow{}) || p.Ax.RadialAdmitAllow != 0 ||
		!(p.Ax.DU == 0 && math.Abs(p.Ax.DV) == 1 || p.Ax.DV == 0 && math.Abs(p.Ax.DU) == 1) {
		return sectionrecord.CircleSeg{}, false
	}
	circle, ok := p.Profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	return circle, ok && math.Abs(circle.TEnd-circle.TStart) == 1
}

// prismCorners are the corners of a straight-walled prism, in plane coordinates and its level.
func prismCorners(p prismrecord.Payload) ([]vec, bool) {
	if p.SurfaceResult || p.SectionDelta != 0 || p.Z0Delta != 0 || p.Z1Delta != 0 || p.BlendSegs != nil ||
		p.BlendCarriers != nil || p.Rounded != nil || len(p.Profile.Holes) != 0 {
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
