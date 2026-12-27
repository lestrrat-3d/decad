package contactround

import (
	"math"
	"math/big"

	vocab "github.com/lestrrat-3d/decad/report"

	"github.com/lestrrat-3d/decad/internal/contactbox"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/pair"
	pairbox "github.com/lestrrat-3d/decad/internal/pair/box"
	"github.com/lestrrat-3d/decad/internal/pair/sphere"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// SphereProof records the exact ball made by a full revolution
// of one semicircle and its on-axis diameter. A tagged spherical face alone
// cannot establish the occupied set: the axis resolver admits small snaps, and
// a sweep snapped to a turn must also denote exactly one.
type SphereProof struct {
	Center proofarith.DyV3
	Radius proofarith.Dyadic
	Face   *topo.Face
}

func SphereAtPose(b *topo.Body, pose r3.Transform) (SphereProof, bool) {
	proof, ok := SphereRecord(b)
	if !ok {
		return SphereProof{}, false
	}
	rp, ok := b.Payload.(revolveplan.Payload)
	if !ok || !pairbox.SignedAxisTransform(rp.Xform) || !pose.IsValid() || pose.IsReflection() {
		return SphereProof{}, false
	}
	center := proofarith.DvTransform(rp.Xform, proof.Center)
	if !pairbox.SignedAxisTransform(pose) {
		// A read rotation cannot move a ball centered at the query origin.
		// Other centers need an exact rotation of their offset before admission.
		for _, component := range center {
			if component.Sign() != 0 {
				return SphereProof{}, false
			}
		}
		proof.Center = proofarith.DyVec(pose.Translation())
		return proof, true
	}
	proof.Center = proofarith.DvTransform(pose, center)
	return proof, true
}

// SphereRecord proves the unplaced occupied solid is one complete ball.
// A rigid placement cannot change its radius or isotropic centroidal inertia.
func SphereRecord(b *topo.Body) (SphereProof, bool) {
	rp, arc, ok := turnedHalfDisc(b)
	if !ok {
		return SphereProof{}, false
	}
	along, across, ok := axisCoordinates(rp.Ax.DU, rp.Ax.DV)
	if !ok {
		return SphereProof{}, false
	}
	// The section lies left of the axis direction, so its counter-clockwise arc runs from the far end of the diameter to
	// the near one.
	start, center, end := along(arc.Start), along(arc.Center), along(arc.End)
	level := across(arc.Center)
	if level != across(sectionrecord.Point2{U: rp.Ax.AU, V: rp.Ax.AV}) ||
		across(arc.Start) != level || across(arc.End) != level ||
		start <= center || end >= center {
		return SphereProof{}, false
	}
	radius := proofarith.DySubScalar(proofarith.MustDyOf(start), proofarith.MustDyOf(center))
	if proofarith.DyCmp(radius, proofarith.DySubScalar(proofarith.MustDyOf(center), proofarith.MustDyOf(end))) != 0 {
		return SphereProof{}, false
	}
	face, ok := oneSphereFace(b)
	if !ok {
		return SphereProof{}, false
	}
	local := proofarith.DvAdd(proofarith.DyVec(rp.Frame.Origin()),
		proofarith.DvAdd(proofarith.DvScale(proofarith.DyVec(rp.Frame.U()), proofarith.MustDyOf(arc.Center.U)),
			proofarith.DvScale(proofarith.DyVec(rp.Frame.V()), proofarith.MustDyOf(arc.Center.V))))
	return SphereProof{
		Center: local,
		Radius: radius, Face: face,
	}, true
}

// turnedHalfDisc reads the arc of b's profile, where b is one exact full turn, on exact axes, of a whole arc closed by a
// whole line. The caller still has to prove that the arc is a half circle about a point of the axis.
func turnedHalfDisc(b *topo.Body) (revolveplan.Payload, sectionrecord.ArcSeg, bool) {
	rp, ok := b.Payload.(revolveplan.Payload)
	if !ok || !b.Solid || b.Kind != topo.BodySolid || rp.SurfaceResult || !rp.Full ||
		!rp.Den.OneTurn() ||
		rp.SectionDelta != 0 || len(rp.Profile.Holes) != 0 ||
		len(rp.Profile.Outer.Segments) != 2 ||
		!proofbound.FiniteVec(rp.Frame.Origin()) ||
		!pairbox.CardinalBasis(rp.Frame.U(), rp.Frame.V(), rp.Frame.N()) ||
		rp.Ax.AUBound != 0 || rp.Ax.AVBound != 0 ||
		rp.Ax.DUBound != 0 || rp.Ax.DVBound != 0 {
		return revolveplan.Payload{}, sectionrecord.ArcSeg{}, false
	}
	var arc sectionrecord.ArcSeg
	var line sectionrecord.LineSeg
	arcSeen, lineSeen := false, false
	for _, segment := range rp.Profile.Outer.Segments {
		switch s := segment.(type) {
		case sectionrecord.ArcSeg:
			arc, arcSeen = s, true
		case sectionrecord.LineSeg:
			line, lineSeen = s, true
		default:
			return revolveplan.Payload{}, sectionrecord.ArcSeg{}, false
		}
	}
	sameEnds := line.Start == arc.Start && line.End == arc.End ||
		line.Start == arc.End && line.End == arc.Start
	return rp, arc, arcSeen && lineSeen && sameEnds && arc.TStart == 0 && arc.TEnd == 1 &&
		line.TStart == 0 && line.TEnd == 1 &&
		measurement.FiniteValues(arc.Center.U, arc.Center.V, arc.Start.U, arc.Start.V, arc.End.U, arc.End.V)
}

// oneSphereFace is b's only face, where that is a whole outward sphere.
func oneSphereFace(b *topo.Body) (*topo.Face, bool) {
	faces := topobuild.Faces(b)
	if len(faces) != 1 || faces[0].NormalBound != 0 || faces[0].Reversed ||
		len(faces[0].Loops) != 0 || len(topobuild.Edges(b)) != 0 {
		return nil, false
	}
	_, ok := faces[0].Surface.(surfacegeom.Sphere)
	return faces[0], ok
}

// axisCoordinates returns a section point's coordinates along and across an axis of direction (du, dv). Along a sketch
// axis, either way round, both are the point's own coordinates up to sign, so they are exact. ok is false for any other
// direction.
func axisCoordinates(du, dv float64) (along, across func(sectionrecord.Point2) float64, ok bool) {
	u := func(p sectionrecord.Point2) float64 { return p.U }
	v := func(p sectionrecord.Point2) float64 { return p.V }
	switch {
	case math.Abs(du) == 1 && dv == 0:
		return func(p sectionrecord.Point2) float64 { return du * p.U }, v, true
	case du == 0 && math.Abs(dv) == 1:
		return func(p sectionrecord.Point2) float64 { return dv * p.V }, u, true
	}
	return nil, nil, false
}

// ClassifySphereBox binds the neutral complete-ball result to the
// source faces and the contact report.
func ClassifySphereBox(report *contactReport, sphere SphereProof,
	boxProof contactbox.SourceBox, sphereFirst bool) {
	result := pairbox.ClassifyAxisSphere(
		pairbox.AxisSphere{Center: sphere.Center, Radius: sphere.Radius},
		boxProof.AxisBox(), report.Request.PointResolution.Base(),
	)
	switch result.Relation {
	case pair.Separated:
		report.Relation = vocab.ContactSeparated
	case pair.Touching:
		report.Relation = vocab.ContactTouching
	case pair.Overlapping:
		report.Relation = vocab.ContactOverlapping
	}
	report.Reason = pair.ContactReasonOf(result.Reason)
	if result.Gap != nil {
		gap := result.Gap.Measurement()
		report.Gap = &gap
	}
	if result.Witness == nil {
		return
	}
	witness := result.Witness
	face := boxProof.Faces[witness.Face.Axis][witness.Face.Side]
	if face == nil {
		report.Reason = vocab.ContactNoNormalProof
		return
	}
	sign := witness.NormalSign
	if sphereFirst {
		sign = -sign
	}
	normal := r3.Vec{}
	switch witness.NormalAxis {
	case 0:
		normal.X = float64(sign)
	case 1:
		normal.Y = float64(sign)
	case 2:
		normal.Z = float64(sign)
	}
	onSphere := witness.SpherePoint.Measurement()
	onBox := witness.BoxPoint.Measurement()
	featureSphere, featureBox := contactFeature{Face: sphere.Face}, contactFeature{Face: face}
	onA, onB := onBox, onSphere
	featureA, featureB := featureBox, featureSphere
	if sphereFirst {
		onA, onB = onSphere, onBox
		featureA, featureB = featureSphere, featureBox
	}
	report.Manifold = &contactManifold{Points: []contactPoint{{
		OnA: onA, OnB: onB, Normal: measurement.VecMeasurement{
			Value: normal, Bound: units.Scalar(0), Exactness: measurement.Exact},
		NormalAngle: units.Radians(0), Separation: witness.Separation.Measurement(),
		FaceA: featureA.Face, FaceB: featureB.Face, FeatureA: featureA, FeatureB: featureB,
	}}}
}

func signIfBoxSide(side int) float64 {
	if side == 1 {
		return 1
	}
	return -1
}

func TranslatedSphere(s SphereProof, delta [3]proofarith.Dyadic, f *big.Rat) (SphereProof, bool) {
	fraction, ok := proofarith.DyOfRat(f)
	if !ok {
		return SphereProof{}, false
	}
	for i := range 3 {
		s.Center[i] = proofarith.DyAdd(s.Center[i], proofarith.DyMul(delta[i], fraction))
	}
	return s, true
}

// ClassifySpherePair binds the neutral complete-ball result to the
// original source faces and the contact report.
func ClassifySpherePair(report *contactReport, a, b SphereProof) {
	result := sphere.Classify(
		sphere.Ball{Center: a.Center, Radius: a.Radius},
		sphere.Ball{Center: b.Center, Radius: b.Radius},
		report.Request.PointResolution.Base(), report.Request.NormalResolution.Base(),
	)
	switch result.Relation {
	case pair.Separated:
		report.Relation = vocab.ContactSeparated
	case pair.Touching:
		report.Relation = vocab.ContactTouching
	case pair.Overlapping:
		report.Relation = vocab.ContactOverlapping
	}
	report.Reason = pair.ContactReasonOf(result.Reason)
	if result.Gap != nil {
		gap := result.Gap.Measurement()
		report.Gap = &gap
	}
	if result.Witness == nil {
		return
	}
	witness := result.Witness
	normal := measurement.VecMeasurement{Value: witness.Normal.Value,
		Bound:     units.Scalar(witness.Normal.Bound),
		Exactness: measurement.ExactnessOf(witness.Normal.Bound)}
	report.Manifold = &contactManifold{Points: []contactPoint{{
		OnA: witness.OnA.Measurement(), OnB: witness.OnB.Measurement(),
		Normal: normal, NormalAngle: units.Radians(witness.Normal.Angle),
		Separation: witness.Separation.Measurement(),
		FaceA:      a.Face, FaceB: b.Face,
		FeatureA: contactFeature{Face: a.Face}, FeatureB: contactFeature{Face: b.Face},
	}}}
}

// ClassifySphereOrientedBox maps the box kernel's bounded response to
// the original source faces and the contact report's measurements.
func ClassifySphereOrientedBox(report *contactReport, sphere SphereProof,
	box contactbox.OrientedSourceBox, sphereFirst bool) {
	result := pairbox.ClassifyOrientedSphere(
		pairbox.AxisSphere{Center: sphere.Center, Radius: sphere.Radius}, box.OrientedBox, sphereFirst,
		report.Request.PointResolution.Base(), report.Request.NormalResolution.Base(),
	)
	switch result.Relation {
	case pair.Separated:
		report.Relation = vocab.ContactSeparated
	case pair.Touching:
		report.Relation = vocab.ContactTouching
	case pair.Overlapping:
		report.Relation = vocab.ContactOverlapping
	}
	report.Reason = pair.ContactReasonOf(result.Reason)
	if result.Gap != nil {
		gap := result.Gap.Measurement()
		report.Gap = &gap
	}
	if result.Witness == nil {
		return
	}
	witness := result.Witness
	face := box.Faces[witness.Face.Axis][witness.Face.Side]
	if face == nil {
		report.Reason = vocab.ContactNoNormalProof
		return
	}
	normal := measurement.VecMeasurement{Value: witness.Normal.Value,
		Bound: units.Scalar(witness.Normal.Bound), Exactness: measurement.ExactnessOf(witness.Normal.Bound)}
	point := contactPoint{Normal: normal, NormalAngle: units.Radians(witness.Normal.Angle),
		Separation: witness.Separation.Measurement()}
	boxPoint := witness.BoxPoint.Measurement()
	spherePoint := witness.SpherePoint.Measurement()
	if sphereFirst {
		point.OnA, point.OnB = spherePoint, boxPoint
		point.FeatureA, point.FeatureB = contactFeature{Face: sphere.Face}, contactFeature{Face: face}
	} else {
		point.OnA, point.OnB = boxPoint, spherePoint
		point.FeatureA, point.FeatureB = contactFeature{Face: face}, contactFeature{Face: sphere.Face}
	}
	point.FaceA, point.FaceB = point.FeatureA.Face, point.FeatureB.Face
	report.Manifold = &contactManifold{Points: []contactPoint{point}}
}
