package helicalsweep

import (
	"context"
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/coil"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/helicalpath"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	b "github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// attachTopology builds the faces. wall is the stated distance of the walls' mesh from them.
func attachTopology(ctx context.Context, env topo.Env, body *topo.Body, wall float64,
	shape shapeReadings, place placementMap, wire b.RatInterval) ([]*topo.Face, error) {
	capArea, okCap := coil.Held(place.charge.AreaInterval(shape.cap))
	rimLength, okRim := coil.Held(shape.rim)
	radius, okRadius := coil.Held(wire)
	if !okCap || !okRim || !okRadius {
		return nil, fmt.Errorf("%w: unrepresentable helical sweep cap measurements", decaderr.ErrUnsupported)
	}
	rimLength = b.BoundedStretch(rimLength, place.charge.Stretch)
	edges := make([]*topo.Edge, len(shape.rings))
	frames := make([]r3.Frame, len(shape.rings))
	normalBounds := make([]float64, len(shape.rings))
	for i, ring := range shape.rings {
		u, v := place.vector(ring.Radial), place.vector(ring.Across)
		center, centerBound, centerOK := helicalpath.Held(place.point(ring.Center))
		heldU, _, uOK := helicalpath.Held(u)
		heldV, _, vOK := helicalpath.Held(v)
		corner, cornerBound, cornerOK := helicalpath.Held(place.point(b.IvVec3Add(ring.Center, b.IvVec3Mul(ring.Radial, wire))))
		if !centerOK || !uOK || !vOK || !cornerOK {
			return nil, fmt.Errorf("%w: unrepresentable helical sweep rim frame", decaderr.ErrUnsupported)
		}
		frame, err := r3.NewFrame(center, heldU, heldV)
		if err != nil {
			return nil, fmt.Errorf("%w: helical sweep rim frame: %v", decaderr.ErrUnsupported, err)
		}
		if i == 0 || i == len(shape.rings)-1 {
			tagU, _ := b.IvVec3Of(frame.U())
			tagV, _ := b.IvVec3Of(frame.V())
			tag, tagOK := planeNormal(tagU, tagV)
			normal, normalOK := planeNormal(u, v)
			if !tagOK || !normalOK {
				return nil, fmt.Errorf("%w: cannot bound a helical sweep cap normal", decaderr.ErrUnsupported)
			}
			normalBounds[i] = vectorNormUpper(b.IvVec3Sub(normal, tag))
			if b.IsNonFinite(normalBounds[i]) {
				return nil, fmt.Errorf("%w: unrepresentable helical sweep cap normal bound", decaderr.ErrUnsupported)
			}
		}
		frames[i] = frame

		uGap := vectorDeparture(u, frame.U())
		vGap := vectorDeparture(v, frame.V())
		rimGap := b.AbsSumUpper(centerBound, b.ProductUpper(radius.Value, b.AbsSumUpper(uGap, vGap)),
			b.ProductUpper(radius.Bound, b.AbsSumUpper(1, place.charge.Stretch)))
		if b.IsNonFinite(rimGap) || rimGap >= radius.Value/2 {
			return nil, fmt.Errorf("%w: cannot resolve the helical sweep rim within its radius", decaderr.ErrUnsupported)
		}
		vertex := topobuild.NewVertex(env.Alloc, topo.Vertex{Position: corner, Bound: units.Millimeters(cornerBound)})
		// The rim follows the outer circle at each span end. Its walk is
		// convex, including where two tangent spans share it.
		edges[i] = topobuild.NewEdge(env.Alloc, topo.Edge{
			Start: vertex, End: vertex, Length: rimLength.Value, LengthBound: rimLength.Bound,
			Curve:      surfacegeom.Circle3{Center: center, Axis: frame.N(), Radius: units.Millimeters(radius.Value)},
			CurveBound: rimGap, CurveBounded: true, Convex: true,
		})
	}

	makeLoop := func(edge *topo.Edge, forward bool) *topo.Loop {
		return topobuild.NewLoop(env.Alloc, topo.Loop{Outer: true, CoEdges: []topo.CoEdge{
			{Edge: edge, Forward: forward != place.reversed},
		}})
	}
	faces := make([]*topo.Face, 0, len(shape.walls)+2)
	for i, reading := range shape.walls {
		area, ok := coil.Held(place.charge.AreaInterval(reading))
		if !ok {
			return nil, fmt.Errorf("%w: unrepresentable helical sweep wall area", decaderr.ErrUnsupported)
		}
		faces = append(faces, topobuild.NewFace(env.Alloc, topo.Face{
			Body: body, Area: area.Value, AreaBound: area.Bound,
			Surface: surfacegeom.Faceted{Bound: units.Millimeters(wall)},
			Origins: []provenance.Ref{{Producer: env.Ref, Role: fmt.Sprintf("side(%d,0,0)", i)}},
			Loops:   []*topo.Loop{makeLoop(edges[i], true), makeLoop(edges[i+1], false)},
		}))
	}
	for _, endCap := range []struct {
		role  string
		index int
		start bool
	}{{provenance.RoleCapStart, 0, true}, {provenance.RoleCapEnd, len(shape.rings) - 1, false}} {
		normalGap := normalBounds[endCap.index]
		planeGap := edges[endCap.index].CurveBound
		faces = append(faces, topobuild.NewFace(env.Alloc, topo.Face{
			Body: body, Area: capArea.Value, AreaBound: capArea.Bound, Reversed: endCap.start != place.reversed,
			Surface:     surfacegeom.Plane{Frame: frames[endCap.index]},
			NormalBound: normalGap, TagDeparture: normalGap, ExtentDelta: planeGap,
			Origins: []provenance.Ref{{Producer: env.Ref, Role: endCap.role}},
			Loops:   []*topo.Loop{makeLoop(edges[endCap.index], !endCap.start)},
		}))
	}
	if err := topobuild.AttachFaceLoops(ctx, faces); err != nil {
		return nil, err
	}
	shell := env.Alloc.NewFaceShell()
	shell.Faces = faces
	lump := env.Alloc.NewLump()
	lump.Shells = []*topo.FaceShell{shell}
	body.Lumps = []*topo.Lump{lump}
	return faces, nil
}

func vectorDeparture(v b.IvVec3, held r3.Vec) float64 {
	if exact, ok := b.IvVec3Of(held); ok {
		return vectorNormUpper(b.IvVec3Sub(v, exact))
	}
	return math.Inf(1)
}

func vectorNormUpper(v b.IvVec3) float64 {
	sum := new(big.Rat)
	for _, coordinate := range v {
		proofarith.AddRat(sum, sum, b.IntervalAbsUpper(coordinate))
	}
	return b.RatFloatUp(sum)
}

func planeNormal(u, v b.IvVec3) (b.IvVec3, bool) {
	normal := b.IvVec3Cross(u, v)
	norm, ok := b.SqrtInterval(b.IvVec3NormSq(normal))
	if !ok {
		return b.IvVec3{}, false
	}
	inverse, ok := b.IntervalQuo(helicalpath.Const(1, 1), norm)
	if !ok {
		return b.IvVec3{}, false
	}
	return b.IvVec3Mul(normal, inverse), true
}
