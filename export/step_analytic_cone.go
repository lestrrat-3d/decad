package export

import (
	"context"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/step"
	"github.com/lestrrat-3d/step/ap214"
	"github.com/lestrrat-3d/units"
)

// supportsAnalyticCone reports whether a cone face is a full wall of two circles, a wall of one circle that ends in its tip,
// or a patch of one loop of at least three edges, arcs and generator lines with both kinds present. A
// chamfer's corner patch is such a loop: two arcs and two generators at a
// convex corner, or one arc and two generators meeting at the apex vertex at
// a reflex one.
func supportsAnalyticCone(face *decad.Face, cone decad.Cone) bool {
	loops := face.Loops()
	for _, loop := range loops {
		if !supportsAnalyticCircleLoop(loop) {
			return len(loops) == 1 && supportsAnalyticConePatch(loop)
		}
		// The wall must keep clear of its tip, or end in it.
		radius, ok := loopCircleRadius(loop)
		if !ok || !(radius > statedUncertainty) {
			return false
		}
	}
	if len(loops) != 2 {
		return len(loops) == 1
	}
	_, agree, err := orientFullWall(face, cone.Origin, cone.Axis)
	return err == nil && agree
}

// loopCircleRadius is the radius of a one-circle loop's circle, in millimetres.
func loopCircleRadius(loop *decad.Loop) (float64, bool) {
	circle, ok := loop.CoEdges()[0].Edge().Curve().(decad.Circle3)
	if !ok {
		return 0, false
	}
	radius, err := circle.Radius.In(units.Millimeter)
	return radius, err == nil
}

// supportsAnalyticConePatch is supportsAnalyticCone for a patch.
func supportsAnalyticConePatch(loop *decad.Loop) bool {
	arcs, lines := 0, 0
	for _, ce := range loop.CoEdges() {
		switch ce.Edge().Curve().(type) {
		case decad.Arc3:
			arcs++
		case decad.Line3:
			lines++
		default:
			return false
		}
	}
	return arcs+lines >= 3 && arcs > 0 && lines > 0
}

// writtenCone is the cone the file states for a cone face with these loops. One bounded by whole circles is placed on the
// first, so its placement has a radius above zero; a patch keeps its tag.
func writtenCone(loops []*decad.Loop, cone decad.Cone) decad.Cone {
	if len(loops) == 0 || !supportsAnalyticCircleLoop(loops[0]) {
		return cone
	}
	if rim, ok := loops[0].CoEdges()[0].Edge().Curve().(decad.Circle3); ok {
		cone.Origin, cone.Radius = rim.Center, rim.Radius
	}
	return cone
}

// coneTip is a cone's tip.
func coneTip(cone decad.Cone) (r3.Vec, error) {
	if cone.Radius.Mag() == 0 {
		return cone.Origin, nil
	}
	radius, err := cone.Radius.In(units.Millimeter)
	if err != nil {
		return r3.Vec{}, err
	}
	angle, err := cone.HalfAngle.In(units.Radian)
	if err != nil {
		return r3.Vec{}, err
	}
	return cone.Origin.Sub(cone.Axis.Scale(radius / math.Tan(angle))), nil
}

// conicalSurface writes the cone as a CONICAL_SURFACE placed at its Origin
// about its Axis, with reference the radial direction there, its Radius at
// Origin and its HalfAngle. The STEP surface's normal has a positive
// component along the radial direction at every point off the axis.
func (b *analyticSTEPBuilder) conicalSurface(cone decad.Cone, reference r3.Vec) (step.Reference, error) {
	radius, err := cone.Radius.In(units.Millimeter)
	if err != nil {
		return 0, err
	}
	halfAngle, err := cone.HalfAngle.In(units.Radian)
	if err != nil {
		return 0, err
	}
	return b.Add(step.NewEntity("CONICAL_SURFACE",
		step.String(""), b.addPlacement(cone.Origin, cone.Axis, reference), step.Real(radius), step.Real(halfAngle),
	)), nil
}

// addConePatchFace writes a cone patch (supportsAnalyticConePatch). Its sense
// is its outward normal against the radial direction at its first vertex off
// the axis, the apex being the only vertex on it, and its loop is walked as
// patchWalks decided.
func (b *analyticSTEPBuilder) addConePatchFace(ctx context.Context, face *decad.Face, cone decad.Cone) (step.Reference, error) {
	for _, ce := range face.Loops()[0].CoEdges() {
		p := ce.Start().Position().Value
		reference, ok := radialAbout(cone.Origin, cone.Axis, p)
		if !ok {
			continue
		}
		surface, err := b.conicalSurface(cone, reference)
		if err != nil {
			return 0, err
		}
		normal, err := face.NormalAt(p)
		if err != nil {
			return 0, err
		}
		return b.addWalkedLoopFace(ctx, face, surface, normal.Value.Dot(reference) > 0)
	}
	return 0, fmt.Errorf("%w: cone patch has no vertex off its axis", decad.ErrDegenerate)
}

// addConeFace writes a cone patch (addConePatchFace), or a full conical wall as
// a CONICAL_SURFACE bounded by its two circles and a seam along the generator
// between their start vertices, the way addCylinderFace writes a cylinder. A
// wall whose starts lie on no one generator keeps its circles as two bounds,
// as addCylinderFace does.
func (b *analyticSTEPBuilder) addConeFace(ctx context.Context, face *decad.Face, cone decad.Cone) (step.Reference, error) {
	loops := face.Loops()
	if len(loops) == 1 {
		if supportsAnalyticCircleLoop(loops[0]) {
			return b.addPointedConeFace(ctx, face, cone)
		}
		return b.addConePatchFace(ctx, face, cone)
	}
	cone = writtenCone(loops, cone)
	first := loops[0].CoEdges()[0]
	second := loops[1].CoEdges()[0]
	start := first.Start().Position().Value
	end := second.Start().Position().Value
	wall, _, err := orientFullWall(face, cone.Origin, cone.Axis)
	if err != nil {
		return 0, err
	}
	surface, err := b.conicalSurface(cone, wall.reference)
	if err != nil {
		return 0, err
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
	if !onOneMeridian(cone.Origin, cone.Axis, start, end) {
		return b.addTwoCircleWall(surface, wall, [2]step.Reference{firstEdge, secondEdge}, [2]bool{first.IsForward(), second.IsForward()}), nil
	}
	seamStart := b.addVertex(first.Start())
	seamEnd := b.addVertex(second.Start())
	seamDirection, ok := end.Sub(start).Normalize()
	if !ok {
		return 0, fmt.Errorf("%w: cone seam has no direction", decad.ErrDegenerate)
	}
	seamVector := b.Add(ap214.Vector("", b.addDirection(seamDirection), 1))
	seamLine := b.Add(ap214.Line("", b.points[first.Start()], seamVector))
	seam := b.Add(ap214.EdgeCurve("", seamStart, seamEnd, seamLine, true))
	oriented := []step.Reference{
		b.Add(ap214.OrientedEdge("", firstEdge, first.IsForward() != wall.reverse)),
		b.Add(ap214.OrientedEdge("", seam, true)),
		b.Add(ap214.OrientedEdge("", secondEdge, second.IsForward() != wall.reverse)),
		b.Add(ap214.OrientedEdge("", seam, false)),
	}
	edgeLoop := b.Add(ap214.EdgeLoop("", oriented...))
	bound := b.Add(ap214.FaceOuterBound("", edgeLoop, true))
	return b.Add(ap214.AdvancedFace("", surface, wall.sameSense, bound)), nil
}

// addPointedConeFace writes a wall of one circle that ends in its tip: a vertex
// at the tip and a seam along the generator from the circle's start to it, used
// once each way. The circle is walked as patchWalks decided.
func (b *analyticSTEPBuilder) addPointedConeFace(ctx context.Context, face *decad.Face, tag decad.Cone) (step.Reference, error) {
	reverse, ok := b.walks[face]
	if !ok {
		return 0, fmt.Errorf("%w: a pointed cone has no decided walk", decad.ErrUnsupported)
	}
	rim := face.Loops()[0].CoEdges()[0]
	start := rim.Start().Position().Value
	apex, err := coneTip(tag)
	if err != nil {
		return 0, err
	}
	cone := writtenCone(face.Loops(), tag)
	reference, ok := radialAbout(cone.Origin, cone.Axis, start)
	if !ok {
		return 0, fmt.Errorf("%w: cone has no radial reference", decad.ErrDegenerate)
	}
	direction, ok := apex.Sub(start).Normalize()
	if !ok {
		return 0, fmt.Errorf("%w: cone seam has no direction", decad.ErrDegenerate)
	}
	surface, err := b.conicalSurface(cone, reference)
	if err != nil {
		return 0, err
	}
	normal, err := face.NormalAt(start)
	if err != nil {
		return 0, err
	}
	edge, err := b.addEdge(rim.Edge())
	if err != nil {
		return 0, err
	}
	if err := ctx.Err(); err != nil {
		return 0, err
	}
	seamStart := b.addVertex(rim.Start())
	tip := b.Add(ap214.VertexPoint("", b.addPoint(apex)))
	line := b.Add(ap214.Line("", b.points[rim.Start()], b.Add(ap214.Vector("", b.addDirection(direction), 1))))
	seam := b.Add(ap214.EdgeCurve("", seamStart, tip, line, true))
	loop := b.Add(ap214.EdgeLoop("",
		b.Add(ap214.OrientedEdge("", edge, rim.IsForward() != reverse)),
		b.Add(ap214.OrientedEdge("", seam, true)),
		b.Add(ap214.OrientedEdge("", seam, false)),
	))
	bound := b.Add(ap214.FaceOuterBound("", loop, true))
	return b.Add(ap214.AdvancedFace("", surface, normal.Value.Dot(reference) > 0, bound)), nil
}
