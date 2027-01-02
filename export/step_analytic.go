package export

import (
	"context"
	"errors"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad"
	"github.com/lestrrat-3d/decad/internal/facedeparture"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/step"
	"github.com/lestrrat-3d/step/ap214"
	"github.com/lestrrat-3d/units"
)

// admitAnalyticSTEP selects the complete face set before writing any faces. It has two ways in. The first is by record:
// no face states a departure from its tag and every face passes the shape checks of admitAnalyticFaces, on a sheet or a
// solid of one shell. The second is by proof: every face is proven to keep within statedUncertainty of what the file
// states for it (admitStatedSTEP). Only a body that allKeepStated lets the file state that uncertainty.
func admitAnalyticSTEP(ctx context.Context, body *decad.Body) (map[*decad.Face]cylinderWallOrientation, bool, error) {
	shells := body.Shells()
	if (body.Kind() == decad.BodySheet || len(shells) == 1 && !shells[0].IsVoid()) && tagsUndeparted(body) {
		cylinders, ok, err := admitAnalyticFaces(ctx, body)
		if err != nil {
			return nil, false, err
		}
		if ok {
			// A whole torus wall whose two circles run one way round has no walk the writer can state.
			agree, err := wholeToriAgree(body)
			if err != nil {
				return nil, false, err
			}
			if agree {
				return cylinders, true, nil
			}
		}
	}
	// The way by proof takes no body with a hole that runs the way its outer loop does.
	if !planeHolesRunRight(body) {
		return nil, false, nil
	}
	return admitStatedSTEP(ctx, body)
}

// allKeepStated reports whether every face of body keeps within statedUncertainty.
func allKeepStated(body *decad.Body) bool {
	for _, face := range body.Faces() {
		if !keepsStated(face) {
			return false
		}
	}
	return true
}

// wholeToriAgree reports whether each whole torus wall of body has circles the writer can walk.
func wholeToriAgree(body *decad.Body) (bool, error) {
	for _, face := range body.Faces() {
		torus, ok := face.Surface().(decad.Torus)
		if !ok || !isWholeTorusWall(face) {
			continue
		}
		if _, agree, err := orientWholeTorus(face, torus); err != nil || !agree {
			return false, err
		}
	}
	return true, nil
}

// tagsUndeparted reports whether no face of body states a departure from its
// surface tag (a nonzero NormalBound or HeldNormalBound, read through
// facedeparture). It only refuses: the analytic arm writes each tag's float
// image as the face's surface, and a face that states a departure is not
// proven to lie on that surface.
func tagsUndeparted(body *decad.Body) bool {
	for _, face := range body.Faces() {
		if facedeparture.Stated(face) {
			return false
		}
	}
	return true
}

// admitAnalyticFaces is admitAnalyticSTEP's admission of each face's
// surface, loops and edges and of the patch walks, without the tag gate.
func admitAnalyticFaces(ctx context.Context, body *decad.Body) (map[*decad.Face]cylinderWallOrientation, bool, error) {
	var cylinders map[*decad.Face]cylinderWallOrientation
	for _, face := range body.Faces() {
		if err := ctx.Err(); err != nil {
			return nil, false, err
		}
		loops := face.Loops()
		switch surface := face.Surface().(type) {
		case decad.Plane:
			if len(loops) == 0 || !loops[0].IsOuter() {
				return nil, false, nil
			}
			for i, loop := range loops {
				if loop.IsOuter() != (i == 0) || !supportsAnalyticPlanarLoop(loop) {
					return nil, false, nil
				}
			}
		case decad.Cylinder:
			if len(loops) == 1 {
				if !supportsAnalyticPartialWall(loops[0], surface) {
					return nil, false, nil
				}
				continue
			}
			if len(loops) != 2 {
				return nil, false, nil
			}
			for _, loop := range loops {
				if !supportsAnalyticCircleLoop(loop) {
					return nil, false, nil
				}
			}
			if loops[0].CoEdges()[0].Start().Position().Value == loops[1].CoEdges()[0].Start().Position().Value {
				return nil, false, nil
			}
			orientation, ok, err := orientFullCylinderWall(face, surface)
			if err != nil || !ok {
				return nil, false, err
			}
			if cylinders == nil {
				cylinders = make(map[*decad.Face]cylinderWallOrientation)
			}
			cylinders[face] = orientation
		case decad.Torus:
			if !supportsAnalyticTorus(loops, surface) {
				return nil, false, nil
			}
		case decad.Cone:
			if !supportsAnalyticCone(loops, surface) {
				return nil, false, nil
			}
		case decad.Sphere:
			if len(loops) != 1 || !supportsAnalyticSpherePatch(loops[0], surface) {
				return nil, false, nil
			}
		default:
			return nil, false, nil
		}
	}
	walks, err := patchWalks(ctx, body, cylinders)
	if err != nil {
		if errors.Is(err, errPatchUnoriented) {
			return nil, false, nil
		}
		return nil, false, err
	}
	oriented, err := pipeBendsOriented(body, walks)
	if err != nil || !oriented {
		return nil, false, err
	}
	return cylinders, true, nil
}

func supportsAnalyticPlanarLoop(loop *decad.Loop) bool {
	if supportsAnalyticCircleLoop(loop) {
		return true
	}
	coedges := loop.CoEdges()
	arcs := 0
	for _, ce := range coedges {
		switch ce.Edge().Curve().(type) {
		case decad.Line3:
		case decad.Arc3:
			arcs++
		default:
			if _, ok := hyperbolaOf(ce.Edge()); !ok {
				return false
			}
			arcs++
		}
	}
	// Two lines cannot close a region; a line and an arc (a D) can.
	return len(coedges) >= 3 || (len(coedges) == 2 && arcs > 0)
}

// axesAlign reports whether two unit axes are equal or exact negations.
func axesAlign(a, b r3.Vec) bool {
	return a == b || a == b.Scale(-1)
}

// keepsStated reports whether face is proven to lie within statedUncertainty of what the file states for it, its edges and its
// vertices included.
func keepsStated(face *decad.Face) bool {
	written, ok := writtenSurface(face)
	if !ok {
		return false
	}
	gap, ok := facedeparture.Gap(face, written)
	return ok && gap <= statedUncertainty
}

// writtenSurface is the surface the file states for face: its tag, except that a plane is placed on its outer loop
// (planarSTEPPlacement) and a cone bounded by whole circles on the first of them (writtenCone).
func writtenSurface(face *decad.Face) (surfacegeom.Surface, bool) {
	loops := face.Loops()
	switch surface := face.Surface().(type) {
	case decad.Plane:
		if len(loops) == 0 {
			return nil, false
		}
		origin, axis, reference, err := planarSTEPPlacement(face, loops[0])
		if err != nil {
			return nil, false
		}
		frame, err := r3.NewFrame(origin, reference, axis.Cross(reference))
		return surfacegeom.Plane{Frame: frame}, err == nil
	case decad.Cylinder:
		return surfacegeom.Cylinder(surface), true
	case decad.Cone:
		return surfacegeom.Cone(writtenCone(loops, surface)), true
	case decad.Sphere:
		return surfacegeom.Sphere(surface), true
	case decad.Torus:
		return surfacegeom.Torus(surface), true
	}
	return nil, false
}

// supportsAnalyticPartialWall admits a cylinder face bounded by one loop of
// at least four edges, each an Arc3 about the cylinder's own axis (its Axis
// equal to the cylinder's or its negation, exactly), an Ellipse3 or a Line3
// along the axis (an exactly zero cross product with it), with lines and at
// least one arc or ellipse present: the wall a prism sweeps from an arc,
// whose side lines may be split into several edges where neighbouring faces
// put vertices on them, or a loop fillet's straight-walk patch, whose two
// ends are the meridian arcs or mitre ellipses it shares with its neighbours.
func supportsAnalyticPartialWall(loop *decad.Loop, cylinder decad.Cylinder) bool {
	coedges := loop.CoEdges()
	if len(coedges) < 4 {
		return false
	}
	curved, lines := 0, 0
	for _, ce := range coedges {
		edge := ce.Edge()
		switch c := edge.Curve().(type) {
		case decad.Ellipse3:
			curved++
		case decad.Arc3:
			if !axesAlign(c.Axis, cylinder.Axis) {
				return false
			}
			curved++
		case decad.Line3:
			run := edge.End().Position().Value.Sub(edge.Start().Position().Value)
			if run == (r3.Vec{}) || run.Cross(cylinder.Axis) != (r3.Vec{}) {
				return false
			}
			lines++
		default:
			return false
		}
	}
	return curved > 0 && lines > 0
}

func supportsAnalyticCircleLoop(loop *decad.Loop) bool {
	coedges := loop.CoEdges()
	if len(coedges) != 1 {
		return false
	}
	edge := coedges[0].Edge()
	if edge.Start() != edge.End() {
		return false
	}
	_, ok := edge.Curve().(decad.Circle3)
	return ok
}

type analyticSTEPBuilder struct {
	*fileBuilder
	points   map[*decad.Vertex]step.Reference
	vertices map[*decad.Vertex]step.Reference
	edges    map[*decad.Edge]step.Reference
	walks    map[*decad.Face]bool
}

func (b *fileBuilder) addAnalyticFaces(ctx context.Context, body *decad.Body, cylinders map[*decad.Face]cylinderWallOrientation) ([]step.Reference, error) {
	walks, err := patchWalks(ctx, body, cylinders)
	if err != nil {
		return nil, fmt.Errorf("export: STEP analytic faces: %w", err)
	}
	a := &analyticSTEPBuilder{
		walks:       walks,
		fileBuilder: b,
		points:      make(map[*decad.Vertex]step.Reference),
		vertices:    make(map[*decad.Vertex]step.Reference),
		edges:       make(map[*decad.Edge]step.Reference),
	}
	faces := make([]step.Reference, 0, len(body.Faces()))
	for i, face := range body.Faces() {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		var ref step.Reference
		var err error
		switch surface := face.Surface().(type) {
		case decad.Plane:
			ref, err = a.addPlanarFace(ctx, face)
		case decad.Cylinder:
			ref, err = a.addCylinderFace(ctx, face, surface, cylinders[face])
		case decad.Torus:
			ref, err = a.addTorusFace(ctx, face, surface)
		case decad.Cone:
			ref, err = a.addConeFace(ctx, face, surface)
		case decad.Sphere:
			ref, err = a.addSphereFace(ctx, face, surface)
		}
		if err != nil {
			return nil, fmt.Errorf("export: STEP analytic face %d: %w", i, err)
		}
		faces = append(faces, ref)
	}
	return faces, nil
}

func (b *analyticSTEPBuilder) addPoint(p r3.Vec) step.Reference {
	return b.Add(ap214.CartesianPoint("", real3(p)))
}

func (b *analyticSTEPBuilder) addDirection(v r3.Vec) step.Reference {
	return b.Add(ap214.Direction("", real3(v)))
}

func (b *analyticSTEPBuilder) addPlacement(origin, axis, reference r3.Vec) step.Reference {
	p := b.addPoint(origin)
	z := b.addDirection(axis)
	x := b.addDirection(reference)
	return b.Add(ap214.Axis2Placement3D("", p, z, x))
}

func (b *analyticSTEPBuilder) addVertex(v *decad.Vertex) step.Reference {
	if ref, ok := b.vertices[v]; ok {
		return ref
	}
	point := b.addPoint(v.Position().Value)
	ref := b.Add(ap214.VertexPoint("", point))
	b.points[v] = point
	b.vertices[v] = ref
	return ref
}

func (b *analyticSTEPBuilder) addEdge(edge *decad.Edge) (step.Reference, error) {
	if ref, ok := b.edges[edge]; ok {
		return ref, nil
	}
	start := b.addVertex(edge.Start())
	end := b.addVertex(edge.End())
	var curve step.Reference
	sameSense := true
	switch geometry := edge.Curve().(type) {
	case decad.Line3:
		origin := edge.Start().Position().Value
		tangent, ok := edge.End().Position().Value.Sub(origin).Normalize()
		if !ok {
			return 0, fmt.Errorf("%w: line edge has no direction", decad.ErrDegenerate)
		}
		vector := b.Add(ap214.Vector("", b.addDirection(tangent), 1))
		curve = b.Add(ap214.Line("", b.points[edge.Start()], vector))
	case decad.Circle3:
		radial, ok := edge.Start().Position().Value.Sub(geometry.Center).Normalize()
		if !ok {
			return 0, fmt.Errorf("%w: circle edge has no reference direction", decad.ErrDegenerate)
		}
		radius, err := geometry.Radius.In(units.Millimeter)
		if err != nil {
			return 0, err
		}
		placement := b.addPlacement(geometry.Center, geometry.Axis, radial)
		curve = b.Add(ap214.Circle("", placement, step.Real(radius)))
	case decad.Arc3:
		// An arc is its circle trimmed by the edge's own two vertices: the
		// circle's placement turns about the arc's Axis, which the arc sweeps
		// counter-clockwise from Start to End, so the edge runs with the
		// circle's own sense.
		radial, ok := edge.Start().Position().Value.Sub(geometry.Center).Normalize()
		if !ok {
			return 0, fmt.Errorf("%w: arc edge has no reference direction", decad.ErrDegenerate)
		}
		radius, err := geometry.Radius.In(units.Millimeter)
		if err != nil {
			return 0, err
		}
		placement := b.addPlacement(geometry.Center, geometry.Axis, radial)
		curve = b.Add(ap214.Circle("", placement, step.Real(radius)))
	case decad.Ellipse3:
		// An ellipse arc is its ellipse trimmed by the edge's own two
		// vertices. Ellipse3 is swept counter-clockwise about its Axis from
		// Major, as STEP's ELLIPSE is about its placement axis from its
		// reference direction, so the edge keeps the curve's sense.
		semiMajor, err := geometry.SemiMajor.In(units.Millimeter)
		if err != nil {
			return 0, err
		}
		semiMinor, err := geometry.SemiMinor.In(units.Millimeter)
		if err != nil {
			return 0, err
		}
		placement := b.addPlacement(geometry.Center, geometry.Axis, geometry.Major)
		curve = b.Add(ap214.Ellipse("", placement, step.Real(semiMajor), step.Real(semiMinor)))
	case decad.NURBSCurve:
		h, ok := hyperbolaOf(edge)
		if !ok {
			return 0, fmt.Errorf("%w: an edge between two surfaces states no curve", decad.ErrUnsupported)
		}
		curve = b.addHyperbola(h)
		sameSense = h.Param(edge.End().Position().Value) > h.Param(edge.Start().Position().Value)
	default:
		return 0, fmt.Errorf("%w: unsupported analytic edge %T", decad.ErrUnsupported, geometry)
	}
	ref := b.Add(ap214.EdgeCurve("", start, end, curve, sameSense))
	b.edges[edge] = ref
	return ref, nil
}

// planarSTEPPlacement is a planar face's STEP placement from its outer loop:
// a full circle's own centre and seam direction with its axis, negated when
// its coedge walks the circle backward, or, for a chain of
// lines and arcs, areaLoopPlacement's plane normal turned to the loop's
// sense.
func planarSTEPPlacement(face *decad.Face, loop *decad.Loop) (r3.Vec, r3.Vec, r3.Vec, error) {
	coedges := loop.CoEdges()
	if supportsAnalyticCircleLoop(loop) {
		circle, ok := coedges[0].Edge().Curve().(decad.Circle3)
		if !ok {
			return r3.Vec{}, r3.Vec{}, r3.Vec{}, fmt.Errorf("%w: planar circle has no curve", decad.ErrDegenerate)
		}
		reference, ok := coedges[0].Start().Position().Value.Sub(circle.Center).Normalize()
		if !ok {
			return r3.Vec{}, r3.Vec{}, r3.Vec{}, fmt.Errorf("%w: circle has no radial direction", decad.ErrDegenerate)
		}
		// The STEP circle runs counter-clockwise about its Axis, so a coedge
		// that walks the edge backward runs counter-clockwise about -Axis.
		axis := circle.Axis
		if !coedges[0].IsForward() {
			axis = axis.Scale(-1)
		}
		return circle.Center, axis, reference, nil
	}
	return areaLoopPlacement(face, loop)
}

func (b *analyticSTEPBuilder) addPlanarFace(ctx context.Context, face *decad.Face) (step.Reference, error) {
	loops := face.Loops()
	origin, axis, reference, err := planarSTEPPlacement(face, loops[0])
	if err != nil {
		return 0, err
	}
	normal, err := face.NormalAt(loops[0].CoEdges()[0].Start().Position().Value)
	if err != nil {
		return 0, err
	}
	sameSense := normal.Value.Dot(axis) > 0
	reversed, err := planeLoopsReversed(face)
	if err != nil {
		return 0, err
	}
	surface := b.Add(ap214.Plane("", b.addPlacement(origin, axis, reference)))
	bounds := make([]step.Reference, 0, len(loops))
	for l, loop := range loops {
		if err := ctx.Err(); err != nil {
			return 0, err
		}
		coedges := loop.CoEdges()
		oriented := make([]step.Reference, 0, len(coedges))
		for i := range coedges {
			if err := ctx.Err(); err != nil {
				return 0, err
			}
			ce := coedges[i]
			if reversed[l] {
				ce = coedges[len(coedges)-1-i]
			}
			edge, err := b.addEdge(ce.Edge())
			if err != nil {
				return 0, err
			}
			oriented = append(oriented, b.Add(ap214.OrientedEdge("", edge, ce.IsForward() != reversed[l])))
		}
		edgeLoop := b.Add(ap214.EdgeLoop("", oriented...))
		if loop.IsOuter() {
			bounds = append(bounds, b.Add(ap214.FaceOuterBound("", edgeLoop, true)))
		} else {
			bounds = append(bounds, b.Add(ap214.FaceBound("", edgeLoop, true)))
		}
	}
	return b.Add(ap214.AdvancedFace("", surface, sameSense, bounds...)), nil
}

func (b *analyticSTEPBuilder) addCylinderFace(ctx context.Context, face *decad.Face, cylinder decad.Cylinder, orientation cylinderWallOrientation) (step.Reference, error) {
	loops := face.Loops()
	if len(loops) == 1 {
		return b.addPartialCylinderFace(ctx, face, cylinder, loops[0])
	}
	first := loops[0].CoEdges()[0]
	second := loops[1].CoEdges()[0]
	start := first.Start().Position().Value
	end := second.Start().Position().Value
	radius, err := cylinder.Radius.In(units.Millimeter)
	if err != nil {
		return 0, err
	}
	surface := b.Add(ap214.CylindricalSurface("", b.addPlacement(cylinder.Origin, cylinder.Axis, orientation.reference),
		step.Real(radius)))
	sameSense, reverse := orientation.sameSense, orientation.reverse
	if len(loops[0].CoEdges()) > 1 || len(loops[1].CoEdges()) > 1 {
		return b.addSplitRimWall(ctx, surface, orientation, loops)
	}
	firstEdge, err := b.addEdge(first.Edge())
	if err != nil {
		return 0, err
	}
	secondEdge, err := b.addEdge(second.Edge())
	if err != nil {
		return 0, err
	}
	if err := ctx.Err(); err != nil {
		return 0, err
	}
	// A full periodic face needs no seam when its original circles are kept as
	// separate bounds. This also avoids inventing a seam through rounded starts
	// that are not exactly parallel to the axis.
	seamRun := end.Sub(start)
	if seamRun == (r3.Vec{}) {
		return 0, fmt.Errorf("%w: cylinder bounds share a seam point", decad.ErrDegenerate)
	}
	if seamRun.Cross(cylinder.Axis) != (r3.Vec{}) {
		return b.addTwoCircleWall(surface, orientation, [2]step.Reference{firstEdge, secondEdge}, [2]bool{first.IsForward(), second.IsForward()}), nil
	}
	seamStart := b.addVertex(first.Start())
	seamEnd := b.addVertex(second.Start())
	seamDirection, ok := end.Sub(start).Normalize()
	if !ok {
		return 0, fmt.Errorf("%w: cylinder seam has no direction", decad.ErrDegenerate)
	}
	seamVector := b.Add(ap214.Vector("", b.addDirection(seamDirection), 1))
	seamLine := b.Add(ap214.Line("", b.points[first.Start()], seamVector))
	seam := b.Add(ap214.EdgeCurve("", seamStart, seamEnd, seamLine, true))
	oriented := []step.Reference{
		b.Add(ap214.OrientedEdge("", firstEdge, first.IsForward() != reverse)),
		b.Add(ap214.OrientedEdge("", seam, true)),
		b.Add(ap214.OrientedEdge("", secondEdge, second.IsForward() != reverse)),
		b.Add(ap214.OrientedEdge("", seam, false)),
	}
	edgeLoop := b.Add(ap214.EdgeLoop("", oriented...))
	bound := b.Add(ap214.FaceOuterBound("", edgeLoop, true))
	return b.Add(ap214.AdvancedFace("", surface, sameSense, bound)), nil
}

// addTwoCircleWall writes a full round wall with its two circles as separate bounds and no seam. forward is how each circle's
// source coedge runs along its edge.
func (b *analyticSTEPBuilder) addTwoCircleWall(surface step.Reference, wall cylinderWallOrientation, edges [2]step.Reference, forward [2]bool) step.Reference {
	bounds := make([]step.Reference, 0, 2)
	for i, edge := range edges {
		oriented := b.Add(ap214.OrientedEdge("", edge, forward[i] != wall.reverse))
		loop := b.Add(ap214.EdgeLoop("", oriented))
		bounds = append(bounds, b.Add(ap214.FaceBound("", loop, true)))
	}
	return b.Add(ap214.AdvancedFace("", surface, wall.sameSense, bounds...))
}

// addSplitRimWall is addTwoCircleWall for a wall with a rim split into arcs: each rim is its own bound, and there is no seam.
func (b *analyticSTEPBuilder) addSplitRimWall(
	ctx context.Context, surface step.Reference, wall cylinderWallOrientation, loops []*decad.Loop,
) (step.Reference, error) {
	bounds := make([]step.Reference, 0, len(loops))
	for _, loop := range loops {
		coedges := loop.CoEdges()
		oriented := make([]step.Reference, 0, len(coedges))
		for i := range coedges {
			if err := ctx.Err(); err != nil {
				return 0, err
			}
			ce := coedges[i]
			if wall.reverse {
				ce = coedges[len(coedges)-1-i]
			}
			edge, err := b.addEdge(ce.Edge())
			if err != nil {
				return 0, err
			}
			oriented = append(oriented, b.Add(ap214.OrientedEdge("", edge, ce.IsForward() != wall.reverse)))
		}
		bounds = append(bounds, b.Add(ap214.FaceBound("", b.Add(ap214.EdgeLoop("", oriented...)), true)))
	}
	return b.Add(ap214.AdvancedFace("", surface, wall.sameSense, bounds...)), nil
}

// onOneMeridian reports whether p and q lie on one side of the line (origin, axis) and in one plane through it, within
// statedUncertainty: then a synthetic seam between them keeps to the surface about that line.
func onOneMeridian(origin, axis, p, q r3.Vec) bool {
	a, okA := radialAbout(origin, axis, p)
	b, okB := radialAbout(origin, axis, q)
	if !okA || !okB || a.Dot(b) <= 0 {
		return false
	}
	reach := max(p.Sub(origin).Cross(axis).Len(), q.Sub(origin).Cross(axis).Len())
	return a.Cross(b).Len()*reach <= statedUncertainty
}

type cylinderWallOrientation struct {
	reference r3.Vec
	sameSense bool
	reverse   bool
}

// orientFullCylinderWall selects the radial reference and face sense for
// a full cylinder wall. The reversal applies to both source coedges so each runs
// counter-clockwise about the face's outward normal: the lower circle
// counter-clockwise about the cylinder's Axis and the upper clockwise, the
// other way round for a wall whose outward normal points at the axis. The
// STEP circle runs counter-clockwise about its own Axis, so a source coedge
// is read against that Axis. ok is false when the two circles' source coedges
// do not both agree or both disagree with that walk; only refusing, the body
// then takes the faceted writer.
func orientFullCylinderWall(face *decad.Face, cylinder decad.Cylinder) (cylinderWallOrientation, bool, error) {
	return orientFullWall(face, cylinder.Origin, cylinder.Axis)
}

// orientFullWall is orientFullCylinderWall for any wall of two circles about the axis through origin.
func orientFullWall(face *decad.Face, origin, axis r3.Vec) (cylinderWallOrientation, bool, error) {
	loops := face.Loops()
	coedges := [2]decad.CoEdge{loops[0].CoEdges()[0], loops[1].CoEdges()[0]}
	start := coedges[0].Start().Position().Value
	radial := start.Sub(origin)
	radial = radial.Sub(axis.Scale(radial.Dot(axis)))
	reference, found := radial.Normalize()
	if !found {
		return cylinderWallOrientation{}, false, fmt.Errorf("%w: a round wall has no radial reference", decad.ErrDegenerate)
	}
	normal, err := face.NormalAt(start)
	if err != nil {
		return cylinderWallOrientation{}, false, err
	}
	sameSense := normal.Value.Dot(reference) > 0
	height := func(ce decad.CoEdge) float64 {
		return ce.Start().Position().Value.Sub(origin).Dot(axis)
	}
	var mismatch [2]bool
	for i, ce := range coedges {
		counterClockwise, ok := rimRunsCounterClockwise(loops[i], origin, axis)
		if !ok {
			return cylinderWallOrientation{}, false, nil
		}
		lower := height(ce) < height(coedges[1-i])
		wantCounterClockwise := lower == sameSense
		mismatch[i] = counterClockwise != wantCounterClockwise
	}
	orientation := cylinderWallOrientation{reference: reference, sameSense: sameSense, reverse: mismatch[0]}
	return orientation, mismatch[0] == mismatch[1], nil
}

// rimRunsCounterClockwise reads a wall's end loop as one turn about axis and says which way its coedges walk it. The loop is
// one full circle, or a chain of arcs and hyperbolas that all run the same way and whose sweeps add to one turn: a rim that neighbouring
// faces split. ok is false for any other loop. How far the arcs lie off the wall is keepsStated's to bound.
func rimRunsCounterClockwise(loop *decad.Loop, origin, axis r3.Vec) (bool, bool) {
	coedges := loop.CoEdges()
	if circle, whole := coedges[0].Edge().Curve().(decad.Circle3); whole && len(coedges) == 1 {
		return coedges[0].IsForward() == (circle.Axis.Dot(axis) > 0), true
	}
	counterClockwise, total := false, 0.0
	for i, ce := range coedges {
		runs, sweep, ok := rimTurn(ce, origin, axis)
		if !ok {
			return false, false
		}
		if i > 0 && runs != counterClockwise {
			return false, false
		}
		counterClockwise, total = runs, total+sweep
	}
	// A closed chain that runs one way turns a whole number of times, so half a turn either side of one turn settles it.
	return counterClockwise, math.Abs(total-2*math.Pi) < math.Pi
}

// rimTurn is how far a coedge on a wall's rim turns about the axis through origin, and whether it runs counter-clockwise. The
// edge is an arc or a hyperbola, which turns by less than half a turn. ok is false for any other edge.
func rimTurn(ce decad.CoEdge, origin, axis r3.Vec) (counterClockwise bool, sweep float64, ok bool) {
	if arc, isArc := ce.Edge().Curve().(decad.Arc3); isArc {
		if !(math.Abs(arc.Axis.Dot(axis)) > 0.5) {
			return false, 0, false
		}
		sweep, ok = arcSweep(ce.Edge(), arc)
		return ce.IsForward() == (arc.Axis.Dot(axis) > 0), sweep, ok
	}
	if _, ok := hyperbolaOf(ce.Edge()); !ok {
		return false, 0, false
	}
	from, okFrom := radialAbout(origin, axis, ce.Start().Position().Value)
	to, okTo := radialAbout(origin, axis, ce.End().Position().Value)
	turn := math.Atan2(from.Cross(to).Dot(axis), from.Dot(to))
	return turn > 0, math.Abs(turn), okFrom && okTo && turn != 0
}

// arcSweep is an arc edge's counter-clockwise sweep about its own Axis from
// its start vertex to its end vertex, in (0, 2π].
func arcSweep(edge *decad.Edge, arc decad.Arc3) (float64, bool) {
	u, ok := edge.Start().Position().Value.Sub(arc.Center).Normalize()
	if !ok {
		return 0, false
	}
	v := arc.Axis.Cross(u)
	rel := edge.End().Position().Value.Sub(arc.Center)
	sweep := math.Atan2(rel.Dot(v), rel.Dot(u))
	if sweep <= 0 {
		sweep += 2 * math.Pi
	}
	return sweep, true
}

// loopAreaAbout is a planar loop's signed area about the unit normal n: the
// shoelace sum over each coedge's chord in the plane's (u, v), plus, for an
// arc, the circular segment between its chord and itself, ½r²(φ − sin φ),
// counted positive when the coedge walks the arc counter-clockwise about n.
// Positive means the loop runs counter-clockwise about n. Only its sign is
// read, to orient the loop's STEP placement; the area of a face that closes
// a region is never near zero.
func loopAreaAbout(loop *decad.Loop, u, v, n r3.Vec) (float64, bool) {
	// Coordinates are taken from the first vertex, so the rounding follows the loop's size, not its place.
	area, first := 0.0, loop.CoEdges()[0].Start().Position().Value
	for _, ce := range loop.CoEdges() {
		a, b := ce.Start().Position().Value.Sub(first), ce.End().Position().Value.Sub(first)
		area += (a.Dot(u)*b.Dot(v) - b.Dot(u)*a.Dot(v)) / 2
		arc, ok := ce.Edge().Curve().(decad.Arc3)
		if !ok {
			if bulge, ok := hyperbolaBulge(ce, n); ok {
				area += bulge
			}
			continue
		}
		sweep, ok := arcSweep(ce.Edge(), arc)
		if !ok {
			return 0, false
		}
		r, err := arc.Radius.In(units.Millimeter)
		if err != nil {
			return 0, false
		}
		segment := r * r * (sweep - math.Sin(sweep)) / 2
		if ce.IsForward() != (arc.Axis.Dot(n) > 0) {
			segment = -segment
		}
		area += segment
	}
	return area, true
}

// areaLoopPlacement is the plane placement of a face whose outer loop is a
// chain of lines and arcs: the face's own plane normal, turned so the loop
// runs counter-clockwise about it (loopAreaAbout), with the loop's first
// vertex as origin and the plane's own U as the reference direction. The
// sense is read off the whole loop, never off the turn at its first vertex,
// which a reflex corner reverses.
func areaLoopPlacement(face *decad.Face, loop *decad.Loop) (r3.Vec, r3.Vec, r3.Vec, error) {
	plane, ok := face.Surface().(decad.Plane)
	if !ok {
		return r3.Vec{}, r3.Vec{}, r3.Vec{}, fmt.Errorf("%w: a plane loop's face is not a plane", decad.ErrUnsupported)
	}
	u, v, n := plane.Frame.U(), plane.Frame.V(), plane.Frame.N()
	area, ok := loopAreaAbout(loop, u, v, n)
	if !ok || area == 0 {
		return r3.Vec{}, r3.Vec{}, r3.Vec{}, fmt.Errorf("%w: a plane loop has no orientation", decad.ErrDegenerate)
	}
	if area < 0 {
		n = n.Scale(-1)
	}
	return loop.CoEdges()[0].Start().Position().Value, n, u, nil
}

// partialWallArea is a partial cylinder wall loop's signed area in the
// cylinder's (θ, z) parameter plane, θ counter-clockwise about the axis from
// reference and z along it. A loop counter-clockwise in (θ, z) runs
// counter-clockwise about the outward radial direction, since ∂θ × ∂z is the
// radial direction. An arc advances θ by its sweep, signed by whether the
// coedge walks it counter-clockwise about the cylinder's axis; a line along
// the axis keeps θ and moves z. An ellipse advances θ by the signed angle
// between its end vertices' radial directions and is taken as the chord
// between them in the (θ, z) plane: only the sign of the area is read, and a
// patch's chord polygon is simple, so it has the sign of the curved loop.
func partialWallArea(loop *decad.Loop, cylinder decad.Cylinder) (float64, bool) {
	theta, area := 0.0, 0.0
	for _, ce := range loop.CoEdges() {
		z0 := ce.Start().Position().Value.Sub(cylinder.Origin).Dot(cylinder.Axis)
		z1 := ce.End().Position().Value.Sub(cylinder.Origin).Dot(cylinder.Axis)
		next := theta
		switch curve := ce.Edge().Curve().(type) {
		case decad.Arc3:
			sweep, ok := arcSweep(ce.Edge(), curve)
			if !ok {
				return 0, false
			}
			if ce.IsForward() == (curve.Axis.Dot(cylinder.Axis) > 0) {
				next += sweep
			} else {
				next -= sweep
			}
		case decad.Ellipse3:
			advance, ok := radialAdvance(cylinder, ce.Start().Position().Value, ce.End().Position().Value)
			if !ok {
				return 0, false
			}
			next += advance
		}
		area += (theta*z1 - next*z0) / 2
		theta = next
	}
	return area, true
}

// radialAdvance is the signed angle about the cylinder's axis from the radial
// direction of a to that of b, in (−π, π].
func radialAdvance(cylinder decad.Cylinder, a, b r3.Vec) (float64, bool) {
	ra, ok := radialAbout(cylinder.Origin, cylinder.Axis, a)
	if !ok {
		return 0, false
	}
	rb, ok := radialAbout(cylinder.Origin, cylinder.Axis, b)
	if !ok {
		return 0, false
	}
	return math.Atan2(cylinder.Axis.Dot(ra.Cross(rb)), ra.Dot(rb)), true
}

// radialAbout is the unit direction from the line (origin, axis) to p. A point within statedUncertainty of the line has none:
// an apex vertex lies there up to its rounding.
func radialAbout(origin, axis, p r3.Vec) (r3.Vec, bool) {
	v := p.Sub(origin)
	across := v.Sub(axis.Scale(v.Dot(axis)))
	if !(across.Len() > statedUncertainty) {
		return r3.Vec{}, false
	}
	return across.Normalize()
}

// partialWallSense is a partial cylinder face's STEP face sense (its outward
// normal against the radial reference at the loop's first vertex) and
// whether the loop must be walked in reverse to run counter-clockwise about
// the STEP face normal.
func partialWallSense(face *decad.Face, cylinder decad.Cylinder, loop *decad.Loop, reference r3.Vec) (bool, bool, error) {
	normal, err := face.NormalAt(loop.CoEdges()[0].Start().Position().Value)
	if err != nil {
		return false, false, err
	}
	sameSense := normal.Value.Dot(reference) > 0
	area, ok := partialWallArea(loop, cylinder)
	if !ok || area == 0 {
		return false, false, fmt.Errorf("%w: a partial cylinder loop has no orientation", decad.ErrDegenerate)
	}
	return sameSense, (area > 0) != sameSense, nil
}

// addPartialCylinderFace writes a cylinder face bounded by one loop
// (supportsStatedPartialWall). The face sense follows its outward normal
// against the radial direction, and the loop is walked counter-clockwise
// about the STEP face normal: reversed when its (θ, z) orientation
// (partialWallArea) disagrees with that sense.
func (b *analyticSTEPBuilder) addPartialCylinderFace(ctx context.Context, face *decad.Face, cylinder decad.Cylinder, loop *decad.Loop) (step.Reference, error) {
	coedges := loop.CoEdges()
	start := coedges[0].Start().Position().Value
	radial := start.Sub(cylinder.Origin)
	radial = radial.Sub(cylinder.Axis.Scale(radial.Dot(cylinder.Axis)))
	reference, ok := radial.Normalize()
	if !ok {
		return 0, fmt.Errorf("%w: cylinder has no radial reference", decad.ErrDegenerate)
	}
	radius, err := cylinder.Radius.In(units.Millimeter)
	if err != nil {
		return 0, err
	}
	surface := b.Add(ap214.CylindricalSurface("", b.addPlacement(cylinder.Origin, cylinder.Axis, reference),
		step.Real(radius)))
	sameSense, reverse, err := partialWallSense(face, cylinder, loop, reference)
	if err != nil {
		return 0, err
	}
	oriented := make([]step.Reference, 0, len(coedges))
	for i := range coedges {
		if err := ctx.Err(); err != nil {
			return 0, err
		}
		ce := coedges[i]
		if reverse {
			ce = coedges[len(coedges)-1-i]
		}
		edge, err := b.addEdge(ce.Edge())
		if err != nil {
			return 0, err
		}
		oriented = append(oriented, b.Add(ap214.OrientedEdge("", edge, ce.IsForward() != reverse)))
	}
	bound := b.Add(ap214.FaceOuterBound("", b.Add(ap214.EdgeLoop("", oriented...)), true))
	return b.Add(ap214.AdvancedFace("", surface, sameSense, bound)), nil
}
