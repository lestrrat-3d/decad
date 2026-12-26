package sweeprecord

import (
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// OffPath bounds how far a body whose path misses the exact rules by rounding lies from the one the given numbers state
// (agent-docs/sweep-design.md §3.6). Distance joins every point to its partner. Relative bounds the change of an area,
// a length or a radius as a share of it, and the change of a unit normal. The denoted pieces share one exact section at
// every joint, so no inner cap is surface of the denoted body. The built pieces may overlap or gap there: the volume is
// the sum of the pieces' own, each compared with its denoted piece as a closed solid, and Joints is the area of all the
// inner caps this counts, two at every joint. The zero value says the path is the given one. A record holds the values
// before its placement (PlacedOff).
type OffPath struct{ Distance, Relative, Joints float64 }

// PlacedOff is Off after the record's placement, whose rounded directions can stretch every length a little. An area's
// share changes by the stretch of the sizes as well.
func (sp Payload) PlacedOff() OffPath {
	off := sp.Off
	if off.Distance == 0 {
		return off
	}
	stretch := math.Inf(1)
	if world, err := r3.NewFrame(r3.Vec{}, r3.NewVec(1, 0, 0), r3.NewVec(0, 1, 0)); err == nil {
		stretch = prismrecord.Payload{Frame: world, Xform: sp.Transform()}.LiftFactor()
	}
	off.Distance = proofbound.ProductUpper(off.Distance, stretch)
	off.Relative = proofbound.ProductUpper(off.Relative, proofbound.ProductUpper(stretch, stretch))
	return off
}

// chargeOff states relative in the Off of body, a sweep built with its distance alone, and charges the body with it.
func chargeOff(body *topo.Body, relative float64) (*topo.Body, error) {
	payload, ok := body.Payload.(Payload)
	if !ok {
		return nil, fmt.Errorf(`%w: a sweep carries no sweep record`, decaderr.ErrUnsupported)
	}
	payload.Off.Relative = relative
	body.Payload = payload
	return body, payload.PlacedOff().charge(body)
}

// charge adds the distance to every bound of body.
func (off OffPath) charge(body *topo.Body) error {
	if off.Distance == 0 {
		return nil
	}
	share := func(value, bound float64) float64 {
		return proofbound.AbsSumUpper(bound, proofbound.ProductUpper(off.Relative, proofbound.AbsSumUpper(value, bound)))
	}
	area := proofbound.AbsSumUpper(body.Area.Value.Base(), body.Area.Bound.Base())
	shell := off.shell(area)
	volume, bound := body.Volume.Value.Base(), body.Volume.Bound.Base()
	least := math.Nextafter(math.Nextafter(volume-bound, math.Inf(-1))-shell, math.Inf(-1))
	if body.Solid && !(least > 0) {
		return fmt.Errorf(`%w: the sweep's volume is not proven positive beside its path's rounding`, decaderr.ErrUnsupported)
	}
	if body.Solid {
		reach := proofbound.AbsSumUpper(body.Bounds.Max.Sub(body.Bounds.Min).Len(), body.Bounds.Bound.Base()*4, off.Distance)
		body.Volume = widened(body.Volume, proofbound.AbsSumUpper(bound, shell), units.CubicMillimeter)
		body.Centroid.Bound = units.Millimeters(proofbound.AbsSumUpper(body.Centroid.Bound.Base(),
			proofbound.DivUpper(proofbound.ProductUpper(reach, shell), least)))
		body.Centroid.Exactness = measurement.Approximate
	}
	body.Area = widened(body.Area, share(body.Area.Value.Base(), body.Area.Bound.Base()), units.SquareMillimeter)
	body.Bounds.Bound = units.Millimeters(proofbound.AbsSumUpper(body.Bounds.Bound.Base(), off.Distance))
	body.Bounds.Exactness = measurement.Approximate
	for _, face := range topobuild.Faces(body) {
		face.AreaBound = share(face.Area, face.AreaBound)
		face.NormalBound = min(2, proofbound.AbsSumUpper(face.NormalBound, off.Relative))
		if face.Denoted != nil {
			face.HeldNormalBound = min(2, proofbound.AbsSumUpper(face.HeldNormalBound, off.Relative))
		}
		// The held planes are not the stated ones, so no face says that its plane is exact.
		face.TruePlane, face.CapRecord, face.AxialDelta, face.HasAxialDelta = nil, nil, 0, false
	}
	for _, edge := range topobuild.Edges(body) {
		edge.LengthBound = share(edge.Length, edge.LengthBound)
	}
	for _, vertex := range topobuild.Vertices(body) {
		vertex.Bound = units.Millimeters(proofbound.AbsSumUpper(vertex.Bound.Base(), off.Distance))
	}
	return nil
}

// shell bounds the volume of the points within Distance of a surface of this area. The two sides of the faces need half
// of it, and the rest holds the bends' curvature, the edges and the corners, which are all small beside it because
// BuildRounded refuses a distance above 2^-20 of the least size.
func (off OffPath) shell(area float64) float64 {
	return proofbound.ProductUpper(4, proofbound.ProductUpper(off.Distance, proofbound.AbsSumUpper(area, off.Joints)))
}

func widened(m measurement.Measurement, bound float64, unit units.Unit) measurement.Measurement {
	return measurement.Measurement{Value: m.Value, Exactness: measurement.Approximate, Bound: units.New(bound, unit)}
}

// Chord is what the caller's tolerance leaves for the mesh of the recorded body.
func (off OffPath) Chord(chord float64) float64 {
	if off.Distance == 0 {
		return chord
	}
	return math.Nextafter(chord-off.Distance, math.Inf(-1))
}

// ChargeMesh adds the distance to every bound of a mesh of the placed body, whose surface has the given area.
func (off OffPath) ChargeMesh(mesh *topo.Mesh, area float64) error {
	if off.Distance == 0 {
		return nil
	}
	bounds, err := topobuild.VertexBounds(mesh)
	if err != nil {
		return err
	}
	for i := range bounds {
		bounds[i] = proofbound.AbsSumUpper(bounds[i], off.Distance)
	}
	topobuild.SetVertexBounds(mesh, bounds)
	mesh.CoordBound = proofbound.AbsSumUpper(mesh.CoordBound, off.Distance)
	mesh.AreaSlack = proofbound.AbsSumUpper(mesh.AreaSlack, proofbound.ProductUpper(off.Relative, area))
	mesh.VolSymDiff = proofbound.AbsSumUpper(mesh.VolSymDiff, off.shell(area))
	return nil
}
