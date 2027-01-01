// Package contactpoint proves that two carrier faces share a point
// (agent-docs/clearance-design.md §6.1). It gives a gap of zero to a pair whose
// interiors another proof has already found apart. It never proves that the
// interiors are apart, and it takes no point that is only close to a face.
package contactpoint

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/clearance"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// Shared reports that faces a and b hold one common point. The caller MUST have
// proven both carriers exact. Every surface equation is read in exact numbers.
// A point of a plane trim or of an angular window counts only when it is inside
// by more than tol, so false says nothing about the pair. A cylinder's axial
// window is a rounded difference of its levels, so a point of it counts only
// when it is inside by more than tol too, and a radius that carries a bound is
// refused.
func Shared(budget *proofbound.WorkBudget, tol float64, a, b *clearance.CFace) (bool, error) {
	if b.Kind == clearance.CkPlane {
		a, b = b, a
	}
	if a.RadiusBound != 0 || b.RadiusBound != 0 {
		return false, nil
	}
	switch {
	case a.Kind == clearance.CkPlane && b.Kind == clearance.CkPlane:
		return planes(budget, a, b)
	case a.Kind == clearance.CkPlane && b.Kind == clearance.CkCylinder:
		return planeCylinder(tol, a, b), nil
	case a.Kind == clearance.CkPlane && b.Kind == clearance.CkSphere:
		return planeSphere(tol, a, b), nil
	case a.Kind == clearance.CkSphere && b.Kind == clearance.CkSphere:
		return spheres(a, b), nil
	case a.Kind == clearance.CkCylinder && b.Kind == clearance.CkCylinder:
		return cylinders(tol, a, b), nil
	default:
		return false, nil
	}
}

// planes takes two exactly coplanar trims that overlap with positive area. The
// way their normals point does not matter: a shared point is all that is asked.
func planes(budget *proofbound.WorkBudget, a, b *clearance.CFace) (bool, error) {
	n, offset, ok := planeOf(a)
	if !ok {
		return false, nil
	}
	m, _, ok := planeOf(b)
	o, okO := clearance.DyVecOf(b.O)
	if !ok || !okO || !proofarith.DvIsZero(proofarith.DvCross(n, m)) ||
		proofarith.DyCmp(proofarith.DvDot(n, o), offset) != 0 {
		return false, nil
	}
	rel, _, err := clearance.CoplanarRelation(budget, a, b)
	return rel == 1, err
}

// planeOf is the exact signed axis normal and offset of a plane face.
func planeOf(f *clearance.CFace) (proofarith.DyV3, proofarith.Dyadic, bool) {
	n, okN := clearance.ExactSignedAxis(f.N)
	o, okO := clearance.DyVecOf(f.O)
	if !okN || !okO {
		return proofarith.DyV3{}, proofarith.Dyadic{}, false
	}
	return n, proofarith.DvDot(n, o), true
}

// insidePlaneTrim reports that p, a point of f's plane, is inside f's trim.
func insidePlaneTrim(tol float64, f *clearance.CFace, p proofarith.DyV3) bool {
	v := clearance.DyAxisVec(p)
	if !proofbound.FiniteVec(v) {
		return false
	}
	x, y := f.PlaneCoords(v)
	return f.Region.Classify(x, y, tol) == 1
}

// azimuthHeld reports that f's angular window holds the radial direction dir.
func azimuthHeld(tol float64, f *clearance.CFace, dir r3.Vec) bool {
	if f.Sweep.Full {
		return true
	}
	phi := math.Atan2(dir.Dot(f.RefV), dir.Dot(f.RefU))
	return f.Sweep.Classify(phi, tol/math.Max(f.Radius, 1e-30)) == 1
}

// planeCylinder takes a plane along a cylinder's axis at exactly its radius, and
// one point of the shared line: halfway along the cylinder's window, or halfway
// along the part of that window the plane face's box also covers.
func planeCylinder(tol float64, plane, cyl *clearance.CFace) bool {
	n, offset, okPlane := planeOf(plane)
	axis, okAxis := clearance.ExactSignedAxis(cyl.Axis)
	anchor, okAnchor := clearance.DyVecOf(cyl.Anchor)
	radius, okR := proofarith.DyOf(cyl.Radius)
	if !okPlane || !okAxis || !okAnchor || !okR || radius.Sign() <= 0 || !proofarith.DvDot(n, axis).IsZero() {
		return false
	}
	height := proofarith.DySubScalar(proofarith.DvDot(n, anchor), offset)
	if proofarith.DyCmp(proofarith.DyAbs(height), radius) != 0 {
		return false
	}
	toPlane := clearance.DyAxisVec(n)
	if height.Sign() > 0 {
		toPlane = toPlane.Scale(-1)
	}
	if !azimuthHeld(tol, cyl, toPlane) {
		return false
	}
	base := proofarith.DvSub(anchor, proofarith.DvScale(n, height))
	// The box only picks a candidate: the exact tests below decide it.
	at := cyl.Axis.Dot(plane.Box[0].Sub(cyl.Anchor))
	to := cyl.Axis.Dot(plane.Box[1].Sub(cyl.Anchor))
	lo, hi := math.Max(cyl.ZWin.Lo, math.Min(at, to)), math.Min(cyl.ZWin.Hi, math.Max(at, to))
	for _, z := range [2]float64{(cyl.ZWin.Lo + cyl.ZWin.Hi) / 2, (lo + hi) / 2} {
		along, ok := proofarith.DyOf(z)
		if !ok || !(z-cyl.ZWin.Lo > tol && cyl.ZWin.Hi-z > tol) {
			continue
		}
		if insidePlaneTrim(tol, plane, proofarith.DvAdd(base, proofarith.DvScale(axis, along))) {
			return true
		}
	}
	return false
}

// wholeSphere reports that f is a complete sphere, so that every point at its radius is on it.
func wholeSphere(f *clearance.CFace) bool {
	return f.Sweep.Full && (f.Merid.Full || f.Merid.Lo <= 0 && f.Merid.Hi >= math.Pi)
}

// planeSphere takes a plane at exactly the radius from a complete sphere's
// center, with the foot of the center inside the trim.
func planeSphere(tol float64, plane, sphere *clearance.CFace) bool {
	n, offset, okPlane := planeOf(plane)
	center, okC := clearance.DyVecOf(sphere.Anchor)
	radius, okR := proofarith.DyOf(sphere.Radius)
	if !okPlane || !okC || !okR || radius.Sign() <= 0 || !wholeSphere(sphere) {
		return false
	}
	height := proofarith.DySubScalar(proofarith.DvDot(n, center), offset)
	if proofarith.DyCmp(proofarith.DyAbs(height), radius) != 0 {
		return false
	}
	return insidePlaneTrim(tol, plane, proofarith.DvSub(center, proofarith.DvScale(n, height)))
}

// PointOnPlane reports that p, a point of some body, lies exactly on plane face f, inside its trim by more than tol.
func PointOnPlane(tol float64, f *clearance.CFace, p proofarith.DyV3) bool {
	if f.Kind != clearance.CkPlane {
		return false
	}
	n, offset, ok := planeOf(f)
	return ok && proofarith.DyCmp(proofarith.DvDot(n, p), offset) == 0 && insidePlaneTrim(tol, f, p)
}

// touchingRadii reports that two circles of radii ra and rb whose centers are
// the square root of distance2 apart touch, outside each other or one inside.
func touchingRadii(distance2, ra, rb proofarith.Dyadic) (outside, inside bool) {
	sum, diff := proofarith.DyAdd(ra, rb), proofarith.DySubScalar(ra, rb)
	return proofarith.DyCmp(distance2, proofarith.DyMul(sum, sum)) == 0,
		proofarith.DyCmp(distance2, proofarith.DyMul(diff, diff)) == 0
}

// spheres takes two complete spheres that touch exactly.
func spheres(a, b *clearance.CFace) bool {
	ca, okA := clearance.DyVecOf(a.Anchor)
	cb, okB := clearance.DyVecOf(b.Anchor)
	ra, okRA := proofarith.DyOf(a.Radius)
	rb, okRB := proofarith.DyOf(b.Radius)
	if !okA || !okB || !okRA || !okRB || ra.Sign() <= 0 || rb.Sign() <= 0 || !wholeSphere(a) || !wholeSphere(b) {
		return false
	}
	d := proofarith.DvSub(cb, ca)
	outside, inside := touchingRadii(proofarith.DvDot(d, d), ra, rb)
	return outside || inside
}

// cylinders takes two cylinders on parallel axes whose cross circles touch
// exactly, or are one circle, and whose axial windows overlap by more than tol.
func cylinders(tol float64, a, b *clearance.CFace) bool {
	axis, okAxis := clearance.ExactSignedAxis(a.Axis)
	other, okOther := clearance.ExactSignedAxis(b.Axis)
	ca, okA := clearance.DyVecOf(a.Anchor)
	cb, okB := clearance.DyVecOf(b.Anchor)
	ra, okRA := proofarith.DyOf(a.Radius)
	rb, okRB := proofarith.DyOf(b.Radius)
	loA, okLoA := proofarith.DyOf(a.ZWin.Lo)
	hiA, okHiA := proofarith.DyOf(a.ZWin.Hi)
	loB, okLoB := proofarith.DyOf(b.ZWin.Lo)
	hiB, okHiB := proofarith.DyOf(b.ZWin.Hi)
	if !okAxis || !okOther || !okA || !okB || !okRA || !okRB || !okLoA || !okHiA || !okLoB || !okHiB ||
		ra.Sign() <= 0 || rb.Sign() <= 0 || !proofarith.DvIsZero(proofarith.DvCross(axis, other)) {
		return false
	}
	delta := proofarith.DvSub(cb, ca)
	along := proofarith.DvDot(delta, axis)
	perp := proofarith.DvSub(delta, proofarith.DvScale(axis, along))
	lo, hi := proofarith.DyAdd(along, loB), proofarith.DyAdd(along, hiB)
	if proofarith.DvDot(axis, other).Sign() < 0 {
		lo, hi = proofarith.DySubScalar(along, hiB), proofarith.DySubScalar(along, loB)
	}
	margin, okTol := proofarith.DyOf(tol)
	overlap := proofarith.DySubScalar(proofarith.DyMin(hiA, hi), proofarith.DyMax(loA, lo))
	if !okTol || proofarith.DyCmp(overlap, margin) <= 0 {
		return false
	}
	outside, inside := touchingRadii(proofarith.DvDot(perp, perp), ra, rb)
	if proofarith.DvIsZero(perp) {
		// One circle: a full turn holds every direction the other face has.
		return inside && (a.Sweep.Full || b.Sweep.Full)
	}
	if !outside && !inside {
		return false
	}
	// toward points from a's axis to the contact, and from b's axis it points the other way, or the same way
	// where one circle holds the other.
	toward := clearance.DyAxisVec(perp)
	back := toward.Scale(-1)
	if !outside {
		if proofarith.DyCmp(ra, rb) < 0 {
			toward = toward.Scale(-1)
		}
		back = toward
	}
	return azimuthHeld(tol, a, toward) && azimuthHeld(tol, b, back)
}
