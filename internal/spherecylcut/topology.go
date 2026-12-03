package spherecylcut

import (
	"context"
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

const (
	capFace = iota
	wallFace
	floorFace
)

func (r Record) build(ctx context.Context, env topo.Env, work *freeform.FreeformWork) (*topo.Body, error) {
	faces, err := r.buildFaces(env)
	if err != nil {
		return nil, err
	}
	if err := r.buildEdges(ctx, env, work, faces); err != nil {
		return nil, err
	}
	body := env.Alloc.NewBody()
	body.Kind, body.Solid, body.Doc, body.Payload = topo.BodySolid, true, env.Doc, r
	body.Origin = provenance.Ref{Producer: env.Ref, Role: provenance.RoleBody}
	body.Volume, body.Centroid, body.Bounds = r.volume, r.centroid, r.box
	var area intervaljet.Interval
	for _, f := range faces {
		f.Body = body
		value := intervaljet.Point(f.Area)
		bound := intervaljet.Interval{Lo: -f.AreaBound, Hi: f.AreaBound}
		area = area.Add(value.Add(bound))
	}
	total := readInterval(area)
	if !total.within(math.MaxFloat64) {
		return nil, errGraphMeasurement
	}
	body.Area = measurement.Measurement{
		Value: units.SquareMillimeters(total.value), Bound: units.SquareMillimeters(total.bound),
		Exactness: measurement.Approximate,
	}
	shell, lump := env.Alloc.NewFaceShell(), env.Alloc.NewLump()
	shell.Faces = faces[:]
	lump.Shells = []*topo.FaceShell{shell}
	body.Lumps = []*topo.Lump{lump}
	return body, nil
}

func (r Record) buildFaces(env topo.Env) ([3]*topo.Face, error) {
	s := r.source
	zero := new(big.Rat)
	bottom, round, ok := roundedPoint(s.point([3]*big.Rat{zero, zero, s.bottom}))
	if !ok || round != 0 {
		return [3]*topo.Face{}, errGraphPlacement
	}
	center, round, ok := roundedPoint(s.point(s.center))
	if !ok || round != 0 {
		return [3]*topo.Face{}, errGraphPlacement
	}
	plane, err := r3.NewFrame(bottom, s.axis[0], s.axis[1].Scale(-1))
	if err != nil {
		return [3]*topo.Face{}, err
	}
	radius, exact := s.radius.Float64()
	if !exact {
		return [3]*topo.Face{}, errGraphPlacement
	}
	sphereRadius := proofbound.RatSqrtUp(s.radicalMax)
	surfaces := [3]surfacegeom.Surface{
		surfacegeom.Sphere{Center: center, Radius: units.Millimeters(sphereRadius)},
		surfacegeom.Cylinder{Origin: bottom, Axis: s.axis[2], Radius: units.Millimeters(radius)},
		surfacegeom.Plane{Frame: plane},
	}
	var faces [3]*topo.Face
	for i, area := range [3]areaReading{r.areas.cap, r.areas.wall, r.areas.floor} {
		faces[i] = topobuild.NewFace(env.Alloc, topo.Face{
			Surface: surfaces[i], Reversed: i == capFace, BoundedTrim: i != floorFace,
			Area: area.value, AreaBound: area.bound,
			Origins:  []provenance.Ref{{Producer: env.Ref, Role: [3]string{"cut-cap", "cut-wall", "cut-floor"}[i]}},
			Upstream: slices.Clone(r.upstream[i]),
		})
	}
	return faces, nil
}

func (r Record) buildEdges(ctx context.Context, env topo.Env, work *freeform.FreeformWork, faces [3]*topo.Face) error {
	zero := new(big.Rat)
	var top, floor [4]*topo.Vertex
	for i, rim := range r.charts.rims {
		point, err := rim.At(ctx, work, zero)
		if err != nil {
			return err
		}
		held, round, ok := roundedPoint(r.source.point(point))
		if !ok {
			return errGraphPlacement
		}
		top[i] = topobuild.NewVertex(env.Alloc, topo.Vertex{
			Position: held, Bound: units.Millimeters(proofbound.AbsSumUpper(r.bound, round)),
		})
		point[2] = r.source.bottom
		held, round, ok = roundedPoint(r.source.point(point))
		if !ok {
			return errGraphPlacement
		}
		floor[i] = topobuild.NewVertex(env.Alloc, topo.Vertex{Position: held, Bound: units.Millimeters(round)})
	}
	var capUses, ceilingUses, wallFloorUses, floorUses [4]topo.CoEdge
	cylinder, ok := faces[wallFace].Surface.(surfacegeom.Cylinder)
	if !ok {
		return fmt.Errorf("%w: the spherical graph wall lost its cylinder carrier", decaderr.ErrBooleanFailed)
	}
	quarterPi := intervaljet.Interval{Lo: proofbound.RatFloatDown(proofbound.PiLower), Hi: proofbound.RatFloatUp(proofbound.PiUpper)}
	floorLength := readInterval(encloseRat(r.source.radius).Mul(quarterPi).Mul(intervaljet.Point(0.5)))
	for i := range top {
		j := (i + 1) % 4
		length := readInterval(r.lengths[i])
		rim := topobuild.NewEdge(env.Alloc, topo.Edge{
			Start: top[i], End: top[j], Faces: []*topo.Face{faces[capFace], faces[wallFace]},
			Curve:  surfacegeom.BoundedSplineCurve{Bound: units.Millimeters(r.bound)},
			Length: length.value, LengthBound: length.bound, Convex: true,
		})
		bottom := topobuild.NewEdge(env.Alloc, topo.Edge{
			Start: floor[i], End: floor[j], Faces: []*topo.Face{faces[wallFace], faces[floorFace]},
			Curve:  surfacegeom.Arc3{Center: cylinder.Origin, Axis: cylinder.Axis, Radius: cylinder.Radius},
			Length: floorLength.value, LengthBound: floorLength.bound,
			Convex: true,
		})
		capUses[i], ceilingUses[3-i] = topo.CoEdge{Edge: rim, Forward: true}, topo.CoEdge{Edge: rim}
		wallFloorUses[i], floorUses[3-i] = topo.CoEdge{Edge: bottom, Forward: true}, topo.CoEdge{Edge: bottom}
	}
	faces[capFace].Loops = []*topo.Loop{topobuild.NewLoop(env.Alloc, topo.Loop{Outer: true, CoEdges: capUses[:]})}
	faces[wallFace].Loops = []*topo.Loop{
		topobuild.NewLoop(env.Alloc, topo.Loop{Outer: true, CoEdges: ceilingUses[:]}),
		topobuild.NewLoop(env.Alloc, topo.Loop{CoEdges: wallFloorUses[:]}),
	}
	faces[floorFace].Loops = []*topo.Loop{topobuild.NewLoop(env.Alloc, topo.Loop{Outer: true, CoEdges: floorUses[:]})}
	return nil
}

// point maps the exact chart through a signed permutation and translation.
func (s source) point(p [3]*big.Rat) [3]*big.Rat {
	var out [3]*big.Rat
	for i, axis := range s.axis {
		for j, sign := range [3]float64{axis.X, axis.Y, axis.Z} {
			switch sign {
			case 1:
				out[j] = new(big.Rat).Add(s.origin[j], p[i])
			case -1:
				out[j] = new(big.Rat).Sub(s.origin[j], p[i])
			}
		}
	}
	return out
}

func roundedPoint(p [3]*big.Rat) (r3.Vec, float64, bool) {
	var held [3]float64
	var round, gap, raw big.Rat
	for i, coord := range p {
		f, _ := coord.Float64()
		if proofbound.IsNonFinite(f) {
			return r3.Vec{}, 0, false
		}
		held[i] = f
		raw.SetFloat64(f)
		round.Add(&round, gap.Sub(coord, &raw).Abs(&gap))
	}
	err := proofbound.RatFloatUp(&round)
	return r3.NewVec(held[0], held[1], held[2]), err, !proofbound.IsNonFinite(err)
}

var errGraphPlacement = fmt.Errorf("%w: cannot certify placement of the spherical graph", decaderr.ErrUnsupported)
