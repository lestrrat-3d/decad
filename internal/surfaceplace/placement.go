package surfaceplace

import (
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/surfacenormal"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// TransformSurface carries a face's descriptive vectors through a rigid
// placement with Apply for positions and ApplyDir for directions. It uses the
// built geometry rather than re-deriving a surface from its source record.
// NURBSSurface and Faceted are opaque markers and pass through unchanged.
func TransformSurface(s surfacegeom.Surface, xf r3.Transform) (surfacegeom.Surface, error) {
	switch v := s.(type) {
	case surfacegeom.Plane:
		origin := xf.Apply(v.Frame.Origin())
		u := xf.ApplyDir(v.Frame.U())
		vv := xf.ApplyDir(v.Frame.V())
		f, err := r3.NewFrame(origin, u, vv)
		if err != nil {
			return nil, fmt.Errorf(`%w: a placed stitch face's plane is degenerate: %s`, decaderr.ErrUnsupported, err)
		}
		return surfacegeom.Plane{Frame: f}, nil
	case surfacegeom.Cylinder:
		return surfacegeom.Cylinder{Origin: xf.Apply(v.Origin), Axis: xf.ApplyDir(v.Axis), Radius: v.Radius}, nil
	case surfacegeom.Cone:
		return surfacegeom.Cone{Origin: xf.Apply(v.Origin), Axis: xf.ApplyDir(v.Axis), Radius: v.Radius, HalfAngle: v.HalfAngle}, nil
	case surfacegeom.Sphere:
		return surfacegeom.Sphere{Center: xf.Apply(v.Center), Radius: v.Radius}, nil
	case surfacegeom.Torus:
		return surfacegeom.Torus{Center: xf.Apply(v.Center), Axis: xf.ApplyDir(v.Axis), Major: v.Major, Minor: v.Minor}, nil
	case surfacegeom.NURBSSurface:
		return v, nil
	case surfacegeom.Faceted:
		return v, nil
	default:
		return nil, fmt.Errorf(`%w: Stitch cannot transform surface kind %T`, decaderr.ErrUnsupported, s)
	}
}

// TransformCurve carries an edge's geometry through a rigid placement. A
// reflection reverses the sense of rotation, so an arc of a circle or of an
// ellipse takes the negated axis and stays counter-clockwise about it from its
// start to its end. A full circle keeps its axis: MirrorUse reads that as its
// use already run back.
func TransformCurve(c surfacegeom.Curve, xf r3.Transform) (surfacegeom.Curve, error) {
	switch v := c.(type) {
	case surfacegeom.Line3:
		return surfacegeom.Line3{}, nil
	case surfacegeom.Circle3:
		return surfacegeom.Circle3{Center: xf.Apply(v.Center), Axis: xf.ApplyDir(v.Axis), Radius: v.Radius}, nil
	case surfacegeom.Arc3:
		return surfacegeom.Arc3{Center: xf.Apply(v.Center), Axis: turnedAxis(v.Axis, xf), Radius: v.Radius}, nil
	case surfacegeom.Ellipse3:
		return surfacegeom.Ellipse3{
			Center: xf.Apply(v.Center), Axis: turnedAxis(v.Axis, xf), Major: xf.ApplyDir(v.Major),
			SemiMajor: v.SemiMajor, SemiMinor: v.SemiMinor,
		}, nil
	case surfacegeom.FilletMiter3:
		return v, nil
	case surfacegeom.NURBSCurve:
		return v, nil
	case surfacegeom.FacetedCurve:
		return v, nil
	default:
		return nil, fmt.Errorf(`%w: Stitch cannot transform curve kind %T`, decaderr.ErrUnsupported, c)
	}
}

// turnedAxis is the axis of a placed arc that runs the image of the source's own
// way from start to end.
func turnedAxis(axis r3.Vec, xf r3.Transform) r3.Vec {
	placed := xf.ApplyDir(axis)
	if xf.IsReflection() {
		return placed.Scale(-1)
	}
	return placed
}

// CarriedReversed is the Reversed a copy under xf of a face of surface s takes. A
// reflected plane frame's U × V is the negation of the mirrored normal, so a
// plane takes the opposite side. A round surface's normal points from its axis
// or centre and takes none.
func CarriedReversed(s surfacegeom.Surface, reversed bool, xf r3.Transform) bool {
	if _, plane := s.(surfacegeom.Plane); plane && xf.IsReflection() {
		return !reversed
	}
	return reversed
}

// MirrorSide gives a face copied under a reflecting xf the mirrored outward
// normal, its surface already carried by TransformSurface: a plane takes the
// opposite side, its denoted cap direction with it. Any other placement leaves it
// alone. The copier places the uses of the loops by MirrorUse, so they keep the way
// the source's run about that normal, whichever way that is.
func MirrorSide(f *topo.Face, xf r3.Transform) {
	if !xf.IsReflection() {
		return
	}
	f.Reversed = CarriedReversed(f.Surface, f.Reversed, xf)
	if f.Denoted != nil && f.Denoted.Cap {
		denoted := *f.Denoted
		for i, c := range denoted.CapDir {
			denoted.CapDir[i] = proofbound.IntervalNeg(c)
		}
		f.Denoted = &denoted
	}
}

// MirrorUse places use i of a source loop of n uses in its copy, where mirrored
// tells that the placement reflects: it returns the use's place and its direction. A
// mirrored loop runs back from the same first use, so it keeps its sense about the
// mirrored normal. A full circle's use keeps its direction, wherever it stands: its
// axis is kept, so it already traverses the image backwards.
func MirrorUse(i, n int, forward bool, curve surfacegeom.Curve, mirrored bool) (int, bool) {
	if !mirrored {
		return i, forward
	}
	at, back := BackUse(i, n, forward)
	if _, circle := curve.(surfacegeom.Circle3); circle {
		return at, forward
	}
	return at, back
}

// BackUse places use i of a loop of n uses where the loop is run back from the same
// first use over the same edges, so every use changes direction, a full circle's too.
func BackUse(i, n int, forward bool) (int, bool) {
	if i > 0 {
		i = n - i
	}
	return i, !forward
}

// MirrorFit is the normal of a new face fitted from a walk that still runs in
// its source's sense over the placed edges, before MirrorUse: what that walk
// gives under a reflecting xf is the negated mirrored normal, except from a
// full circle's kept axis, where first is that circle.
func MirrorFit(fitted r3.Vec, first surfacegeom.Curve, xf r3.Transform) r3.Vec {
	if _, circle := first.(surfacegeom.Circle3); circle || !xf.IsReflection() {
		return fitted
	}
	return fitted.Scale(-1)
}

// PlacedCurveBound carries oldBound through xf onto the placed held circle.
// For old center c, axis a, radius ρ, placement basis B, and orthonormality
// defect e, a denoted point within κ of c+ρw maps within (1+e)κ of its held
// image. The held image lies within |B·c+t−c′|+2ρ|B·w·â′|+ρe of the placed
// circle, using |B·w·a′| ≤ (1+e)|a′−B·a|+e|a|. The identity placement
// returns oldBound unchanged. An unbounded old edge, a noncircular curve, or
// a bound that reaches half the radius returns false.
func PlacedCurveBound(old surfacegeom.Curve, oldBound float64, bounded bool, placed surfacegeom.Curve, xf r3.Transform) (float64, bool) {
	if !bounded {
		return 0, false
	}
	if xf == r3.Identity() {
		return oldBound, true
	}
	var oldCenter, oldAxis, newCenter, newAxis r3.Vec
	var radius float64
	switch c := old.(type) {
	case surfacegeom.Circle3:
		oldCenter, oldAxis, radius = c.Center, c.Axis, c.Radius.Base()
	case surfacegeom.Arc3:
		oldCenter, oldAxis, radius = c.Center, c.Axis, c.Radius.Base()
		// The placed arc's axis is the image of the negated one under a
		// reflection (turnedAxis), so the tilt is read against that.
		if xf.IsReflection() {
			oldAxis = oldAxis.Scale(-1)
		}
	default:
		return 0, false
	}
	switch c := placed.(type) {
	case surfacegeom.Circle3:
		newCenter, newAxis = c.Center, c.Axis
	case surfacegeom.Arc3:
		newCenter, newAxis = c.Center, c.Axis
	default:
		return 0, false
	}
	basis, err := massmoment.PlacementRotation(xf)
	if err != nil {
		return 0, false
	}
	charge, err := massmoment.MapChargeOf(basis)
	if err != nil {
		return 0, false
	}
	b := xf.Basis()
	for _, v := range [...]r3.Vec{oldCenter, oldAxis, newCenter, newAxis, b.EX, b.EY, b.EZ, xf.Translation()} {
		if !proofbound.FiniteVec(v) {
			return 0, false
		}
	}
	centerGap := proofbound.ExactRigidRound(b, xf.Translation(), proofarith.DyVec(oldCenter), newCenter)
	ex, ey, ez := proofarith.DyVec(b.EX), proofarith.DyVec(b.EY), proofarith.DyVec(b.EZ)
	a := proofarith.DyVec(oldAxis)
	var ba proofarith.DyV3
	for i := range 3 {
		ba[i] = proofarith.DyAdd(proofarith.DyAdd(proofarith.DyMul(ex[i], a[0]), proofarith.DyMul(ey[i], a[1])), proofarith.DyMul(ez[i], a[2]))
	}
	na := proofarith.DyVec(newAxis)
	diff := proofarith.DvSub(na, ba)
	newLow := proofarith.DySqrtDown(proofarith.DvDot(na, na))
	if !(newLow > 0) {
		return 0, false
	}
	onePlus := proofbound.AbsSumUpper(1, charge.Stretch)
	tilt := proofbound.AbsSumUpper(
		proofbound.ProductUpper(onePlus, proofarith.DySqrtUp(proofarith.DvDot(diff, diff))),
		proofbound.ProductUpper(charge.Stretch, proofarith.DySqrtUp(proofarith.DvDot(a, a))),
	)
	tilt = proofbound.UpRound(tilt / newLow)
	bound := proofbound.AbsSumUpper(
		proofbound.ProductUpper(onePlus, oldBound),
		centerGap,
		proofbound.ProductUpper(2, proofbound.ProductUpper(radius, tilt)),
		proofbound.ProductUpper(radius, charge.Stretch),
	)
	if proofbound.IsNonFinite(bound) || !(proofbound.ProductUpper(2, bound) < radius) {
		return 0, false
	}
	return bound, true
}

// CopySurface preserves an inset plane at identity, since NewFrame can
// round its normal again. Callers reject nonidentity copies of a face
// with a nonzero source normal bound before copying any topology.
func CopySurface(f *topo.Face, xf r3.Transform) (surfacegeom.Surface, float64, error) {
	if f.InsetPlane && xf == r3.Identity() {
		return f.Surface, f.NormalBound, nil
	}
	tag, err := TransformSurface(f.Surface, xf)
	if err != nil || !f.InsetPlane {
		return tag, f.NormalBound, err
	}
	from, sourcePlane := f.Surface.(surfacegeom.Plane)
	to, placedPlane := tag.(surfacegeom.Plane)
	if !sourcePlane || !placedPlane || f.NormalBound != 0 {
		return nil, 0, fmt.Errorf(`%w: the inset wall has no exact source direction`, decaderr.ErrUnsupported)
	}
	b := xf.Basis()
	for _, v := range [...]r3.Vec{b.EX, b.EY, b.EZ, from.Frame.N(), to.Frame.N()} {
		if !proofbound.FiniteVec(v) {
			return nil, 0, fmt.Errorf(`%w: a placed inset direction is not finite`, decaderr.ErrUnsupported)
		}
	}
	// A zero source allowance makes N the exact unit direction.
	// The cofactor maps oriented normals under the held linear map.
	// MirrorSide flips both outward signs on a reflection.
	n := proofarith.DyVec(from.Frame.N())
	cols := [3]proofarith.DyV3{proofarith.DyVec(b.EX), proofarith.DyVec(b.EY), proofarith.DyVec(b.EZ)}
	var dir proofarith.DyV3
	for i := range cols {
		cross := proofarith.DvCross(cols[(i+1)%3], cols[(i+2)%3])
		dir = proofarith.DvAdd(dir, proofarith.DvScale(cross, n[i]))
	}
	allow, status := surfacenormal.DirectionAllow(dir, to.Frame.N())
	if status != surfacenormal.Proven {
		return nil, 0, fmt.Errorf(`%w: cannot bound the placed inset normal`, decaderr.ErrUnsupported)
	}
	return tag, allow, nil
}
