package revolvebore

import (
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// ApplyMeasurements subtracts a fully contained, flush tool from a fresh
// target. AddBoundary must have already attached the new faces.
func ApplyMeasurements(body, tool *topo.Body, mer Meridian) error {
	faces := resultFacesByRole(body)
	low := faces[fmt.Sprintf("side(0,%d)", mer.LowCapSegment)]
	high := faces[fmt.Sprintf("side(0,%d)", mer.HighCapSegment)]
	toolFaces := topobuild.FacesByRole(tool)
	toolCap := toolFaces["capStart"]
	if low == nil || high == nil || toolCap == nil {
		return fmt.Errorf("%w: bore measurements need both end faces", decaderr.ErrUnsupported)
	}
	holeArea := proofbound.MeasuredScalar(toolCap.Area, toolCap.AreaBound)
	for _, end := range []*topo.Face{low, high} {
		area := proofbound.BoundedSub(proofbound.MeasuredScalar(end.Area, end.AreaBound), holeArea)
		if proofbound.AdmitAbove(area, 0) != proofbound.SurvAdmit {
			return fmt.Errorf("%w: bore end area is not proven positive", decaderr.ErrUnsupported)
		}
		end.Area, end.AreaBound = area.Value, area.Bound
	}
	return Subtract(body, tool)
}

// Subtract restates body's volume, area and centroid for its own solid less parts, which it holds and which are apart.
// body already has the result's faces.
func Subtract(body *topo.Body, parts ...*topo.Body) error {
	return Combine(body, parts, nil)
}

// Add is Subtract for parts that lie outside body and join it.
func Add(body *topo.Body, parts ...*topo.Body) error {
	return Combine(body, nil, parts)
}

// Combine is Subtract for the parts less and Add for the parts more, which are all apart. It takes them in one step: a
// centroid states one bound for its three coordinates together, so each further step would read that sum back for every
// one of them.
func Combine(body *topo.Body, less, more []*topo.Body) error {
	area := proofbound.BoundedScalar{}
	for _, face := range topobuild.Faces(body) {
		area = proofbound.BoundedAdd(area, proofbound.MeasuredScalar(face.Area, face.AreaBound))
	}
	volume, moment := moments(body)
	for i, part := range slices.Concat(less, more) {
		op := proofbound.BoundedSub
		if i >= len(less) {
			op = proofbound.BoundedAdd
		}
		other, turn := moments(part)
		volume = op(volume, other)
		for i := range moment {
			moment[i] = op(moment[i], turn[i])
		}
	}
	if proofbound.AdmitAbove(volume, 0) != proofbound.SurvAdmit {
		return fmt.Errorf("%w: result volume is not proven positive", decaderr.ErrUnsupported)
	}
	var centroid [3]proofbound.BoundedScalar
	for i := range centroid {
		centroid[i] = proofbound.BoundedDiv(moment[i], volume)
	}
	bound := proofbound.AbsSumUpper(centroid[0].Bound, centroid[1].Bound, centroid[2].Bound)
	if proofbound.IsNonFinite(bound) {
		return fmt.Errorf("%w: result centroid has no finite bound", decaderr.ErrUnsupported)
	}
	body.Volume = measurement.Measurement{Value: units.CubicMillimeters(volume.Value),
		Bound: units.CubicMillimeters(volume.Bound), Exactness: measurement.ExactnessOf(volume.Bound)}
	body.Area = measurement.Measurement{Value: units.SquareMillimeters(area.Value),
		Bound: units.SquareMillimeters(area.Bound), Exactness: measurement.ExactnessOf(area.Bound)}
	body.Centroid = measurement.VecMeasurement{Value: r3.Vec{X: centroid[0].Value, Y: centroid[1].Value, Z: centroid[2].Value},
		Bound: units.Millimeters(bound), Exactness: measurement.ExactnessOf(bound)}
	return topobuild.ValidateAnalyticMeasurements(body)
}

// moments are a body's volume and that volume's first moment along each axis.
func moments(body *topo.Body) (proofbound.BoundedScalar, [3]proofbound.BoundedScalar) {
	volume := proofbound.MeasuredScalar(body.Volume.Value.Base(), body.Volume.Bound.Base())
	at, bound := body.Centroid.Value, body.Centroid.Bound.Base()
	return volume, [3]proofbound.BoundedScalar{
		proofbound.BoundedMul(volume, proofbound.MeasuredScalar(at.X, bound)),
		proofbound.BoundedMul(volume, proofbound.MeasuredScalar(at.Y, bound)),
		proofbound.BoundedMul(volume, proofbound.MeasuredScalar(at.Z, bound)),
	}
}
