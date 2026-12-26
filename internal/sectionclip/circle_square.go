package sectionclip

import (
	"math"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// SquareCircleSectionRecord derives the circle where a cardinal plane square to a whole-circle prism's axis cuts it
// strictly between its two ends. The plane's origin may lie anywhere. ok is false for any other plane, and where the
// circle's centre is no binary64 point of the plane.
func SquareCircleSectionRecord(pp prismPayload, plane r3.Frame) (profileRecord, bool) {
	if len(pp.Profile.Holes) != 0 || len(pp.Profile.Outer.Segments) != 1 ||
		pp.BlendKind != "" || len(pp.BlendSegs) != 0 || pp.Z0 >= pp.Z1 {
		return profileRecord{}, false
	}
	circle, ok := pp.Profile.Outer.Segments[0].(circleSeg)
	if !ok || !circle.CCW || circle.TStart != 0 || circle.TEnd != 1 {
		return profileRecord{}, false
	}
	radius, err := circle.Radius.In(units.Millimeter)
	if err != nil || radius <= 0 || math.IsNaN(radius) || math.IsInf(radius, 0) {
		return profileRecord{}, false
	}
	source := proofarith.DyVec(pp.Frame.Origin())
	placed := proofarith.DvTransform(pp.Xform, source)
	image := func(direction r3.Vec) proofarith.DyV3 {
		return proofarith.DvSub(proofarith.DvTransform(pp.Xform, proofarith.DvAdd(source, proofarith.DyVec(direction))), placed)
	}
	radialU, radialV, axis := image(pp.Frame.U()), image(pp.Frame.V()), image(pp.Frame.N())
	requestU, requestV, requestN := proofarith.DyVec(plane.U()), proofarith.DyVec(plane.V()), proofarith.DyVec(plane.N())
	for _, direction := range []proofarith.DyV3{radialU, radialV, axis, requestU, requestV} {
		if !sectionCardinalDirection(direction) {
			return profileRecord{}, false
		}
	}
	if !sectionSignedDirection(proofarith.DvCross(radialU, radialV), axis) || !sectionSignedDirection(requestN, axis) ||
		!proofarith.DvEqual(requestN, proofarith.DvCross(requestU, requestV)) {
		return profileRecord{}, false
	}
	// from is the vector from the plane's origin to the bar's centre at the sweep level z.
	from := func(z float64) proofarith.DyV3 {
		at := proofarith.DvAdd(proofarith.DvScale(radialU, proofarith.DyOfFinite(circle.Center.U)),
			proofarith.DvAdd(proofarith.DvScale(radialV, proofarith.DyOfFinite(circle.Center.V)),
				proofarith.DvScale(axis, proofarith.DyOfFinite(z))))
		return proofarith.DvSub(proofarith.DvAdd(placed, at), proofarith.DyVec(plane.Origin()))
	}
	low, high := from(pp.Z0), from(pp.Z1)
	if proofarith.DvDot(low, requestN).Sign()*proofarith.DvDot(high, requestN).Sign() != -1 {
		return profileRecord{}, false
	}
	u, uExact := proofarith.DvDot(low, requestU).Float64()
	v, vExact := proofarith.DvDot(low, requestV).Float64()
	if !uExact || !vExact {
		return profileRecord{}, false
	}
	return profileRecord{Outer: loopRecord{Segments: []curveSegment{
		circleSeg{Center: planePoint{U: u, V: v}, Radius: circle.Radius, CCW: true, TStart: 0, TEnd: 1},
	}}}, true
}
