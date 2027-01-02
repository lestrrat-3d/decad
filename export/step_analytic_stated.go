package export

import (
	"context"
	"errors"
	"math"

	"github.com/lestrrat-3d/decad"
)

// admitAnalyticSTEP selects the complete face set before writing any faces, by one rule for every face: its true patch, edges
// and vertices are proven to lie within statedUncertainty of the surface, curves and points the file states for them
// (keepsStated). Before that a face must have a shape the writer writes, which only its surface kind and the kinds and number of
// its edges decide:
//   - a plane, loops that are a single full circle or a chain of lines, arcs and hyperbolas;
//   - a cylinder, two loops that each go once round (a full circle, or arcs), or one loop of lines closed by arcs or ellipses;
//   - a cone, two one-circle loops, one that ends in its tip, a ring between a circle and hyperbolas, or a patch of arcs and
//     generators or of an arc and hyperbolas;
//   - a sphere, one circle, or a patch of arcs of great circles;
//   - a torus, a whole turn, a pipe bend, a patch of parallels and meridians, or a horn torus's three-edge patch.
//
// Every patch's walk must follow from its neighbours' (patchWalks). A face with another shape or no such proof
// sends the entire body through the faceted writer, so one file never mixes two unrelated boundary constructions.
func admitStatedSTEP(ctx context.Context, body *decad.Body) (map[*decad.Face]cylinderWallOrientation, bool, error) {
	var cylinders map[*decad.Face]cylinderWallOrientation
	for _, face := range body.Faces() {
		if err := ctx.Err(); err != nil {
			return nil, false, err
		}
		loops := face.Loops()
		if !keepsStated(face) {
			return nil, false, nil
		}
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
				if !supportsStatedPartialWall(loops[0]) {
					return nil, false, nil
				}
				continue
			}
			if len(loops) != 2 {
				return nil, false, nil
			}
			// orientFullCylinderWall refuses a loop that is not one turn about the axis.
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
			if !supportsStatedTorus(loops, surface) {
				return nil, false, nil
			}
			if isWholeTorusWall(face) {
				if _, agree, err := orientWholeTorus(face, surface); err != nil || !agree {
					return nil, false, err
				}
			}
		case decad.Cone:
			if !supportsStatedCone(face, surface) {
				return nil, false, nil
			}
		case decad.Sphere:
			if len(loops) != 1 || !supportsStatedSpherePatch(loops[0], surface) {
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

// supportsStatedPartialWall admits a cylinder face bounded by one loop of
// at least four edges, lines along its axis and arcs about it or ellipses, both kinds present: the wall a prism sweeps from an arc,
// whose side lines may be split into several edges where neighbouring faces
// put vertices on them, or a loop fillet's straight-walk patch, whose two
// ends are the meridian arcs or mitre ellipses it shares with its neighbours.
func supportsStatedPartialWall(loop *decad.Loop) bool {
	coedges := loop.CoEdges()
	curved, lines := 0, 0
	for _, ce := range coedges {
		switch ce.Edge().Curve().(type) {
		case decad.Ellipse3, decad.Arc3:
			curved++
		case decad.Line3:
			lines++
		default:
			return false
		}
	}
	return len(coedges) >= 4 && curved > 0 && lines > 0
}

// supportsStatedCone reports whether a cone face is a full wall of two circles, a wall of one circle that ends in its tip,
// or a patch of one loop of at least three edges, arcs and generator lines with both kinds present. A
// chamfer's corner patch is such a loop: two arcs and two generators at a
// convex corner, or one arc and two generators meeting at the apex vertex at
// a reflex one.
func supportsStatedCone(face *decad.Face, cone decad.Cone) bool {
	loops := face.Loops()
	if supportsStatedConeRing(loops) {
		_, agree, err := orientFullWall(face, cone.Origin, cone.Axis)
		return err == nil && agree
	}
	for _, loop := range loops {
		if !supportsAnalyticCircleLoop(loop) {
			return len(loops) == 1 && supportsStatedConePatch(loop)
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

// supportsStatedConePatch is supportsStatedCone for a patch. A patch that flat sides along the axis cut off a cone, such as the
// nick at one corner of a prism, has one arc and, from its one end to its other, hyperbolas.
func supportsStatedConePatch(loop *decad.Loop) bool {
	arcs, lines, hyperbolas := 0, 0, 0
	for _, ce := range loop.CoEdges() {
		switch ce.Edge().Curve().(type) {
		case decad.Arc3:
			arcs++
		case decad.Line3:
			lines++
		default:
			if _, ok := hyperbolaOf(ce.Edge()); !ok {
				return false
			}
			hyperbolas++
		}
	}
	if hyperbolas > 0 {
		return arcs == 1 && lines == 0
	}
	return arcs+lines >= 3 && arcs > 0 && lines > 0
}

// supportsStatedSpherePatch admits a sphere face of one loop that is either
// one full circle, of any size, or at least three arcs of great circles, centred on the
// sphere within statedUncertainty. A box corner's fillet ball is three quarter arcs
// about the corner's three axes; a ball that sinks into a flat wall, and a revolved hemisphere, are bounded by one
// circle. A sphere with no loop is
// the complete-surface arm's (admitClosedSTEP).
func supportsStatedSpherePatch(loop *decad.Loop, sphere decad.Sphere) bool {
	if supportsAnalyticCircleLoop(loop) {
		return true
	}
	coedges := loop.CoEdges()
	for _, ce := range coedges {
		arc, ok := ce.Edge().Curve().(decad.Arc3)
		if !ok || !(arc.Center.Sub(sphere.Center).Len() <= statedUncertainty) {
			return false
		}
	}
	return len(coedges) >= 3
}

// supportsStatedTorus selects a torus face the writer states exactly: a
// whole turn (two one-circle loops, see supportsStatedWholeTorus), a pipe
// bend (two tube circles, see supportsStatedPipeBend), a patch
// of one loop of at least four Arc3 edges (supportsStatedTorusPatch), or a
// horn torus's patch of three, closing on the axis at a vertex
// (supportsStatedHornPatch).
func supportsStatedTorus(loops []*decad.Loop, torus decad.Torus) bool {
	if _, _, ok := torusRadii(torus); !ok {
		return false
	}
	switch len(loops) {
	case 1:
		if isHornPatch(loops[0]) {
			return supportsStatedHornPatch(loops[0], torus)
		}
		return supportsStatedTorusPatch(loops[0], torus)
	case 2:
		if rims, ok := statedBendRims(loops, torus); ok {
			return supportsStatedPipeBend(rims, torus)
		}
		return supportsStatedWholeTorus(loops, torus)
	}
	return false
}

// supportsStatedWholeTorus admits two one-circle loops whose start
// vertices lie on one azimuth about the axis (onOneMeridian), so a synthetic seam, a meridian
// circle of the tube through both, joins them. That seam changes STEP topology, not the body's geometry.
func supportsStatedWholeTorus(loops []*decad.Loop, torus decad.Torus) bool {
	for _, loop := range loops {
		if !supportsAnalyticCircleLoop(loop) {
			return false
		}
	}
	if !onOneMeridian(torus.Center, torus.Axis, loops[0].CoEdges()[0].Start().Position().Value, loops[1].CoEdges()[0].Start().Position().Value) {
		return false
	}
	_, _, ok := torusSeam(torus, loops)
	return ok
}

// torusArcRunsAbout reports whether an arc of a torus runs about the torus's own axis, a parallel, rather than round the
// tube, a meridian. How far it lies off either is keepsStated's to bound.
func torusArcRunsAbout(arc decad.Arc3, torus decad.Torus) bool {
	return math.Abs(arc.Axis.Dot(torus.Axis)) > 0.5
}

// supportsStatedTorusPatch admits one loop of at least four Arc3 edges,
// parallels of the torus and meridians of its tube, with both kinds present: the pipe patch
// of a round corner, bounded by its top and side contours and the two
// meridians it shares with its neighbours.
func supportsStatedTorusPatch(loop *decad.Loop, torus decad.Torus) bool {
	coedges := loop.CoEdges()
	if len(coedges) < 4 {
		return false
	}
	parallels, meridians := 0, 0
	for _, ce := range coedges {
		arc, ok := ce.Edge().Curve().(decad.Arc3)
		if !ok {
			return false
		}
		if torusArcRunsAbout(arc, torus) {
			parallels++
		} else {
			meridians++
		}
	}
	return parallels > 0 && meridians > 0
}

// supportsStatedHornPatch admits a horn torus's patch: a torus whose Minor
// equals its Major, exactly, so its tube touches its axis at its Center, and
// one loop of three Arc3 edges, exactly one
// vertex at the torus's Center within statedUncertainty (the apex), every edge at the apex a meridian
// of the tube, and exactly one parallel. A pocket mouth fillet's reflex corner
// (loop fillet LF6) is such a patch: its connector arc and the two meridians
// that run down from the arc's ends to the apex. Every leg only refuses.
func supportsStatedHornPatch(loop *decad.Loop, torus decad.Torus) bool {
	major, minor, ok := torusRadii(torus)
	coedges := loop.CoEdges()
	if !ok || major != minor || len(coedges) != 3 {
		return false
	}
	atApex := func(v *decad.Vertex) bool {
		return v.Position().Value.Sub(torus.Center).Len() <= statedUncertainty
	}
	apexes, parallels := 0, 0
	for _, ce := range coedges {
		arc, ok := ce.Edge().Curve().(decad.Arc3)
		if !ok {
			return false
		}
		parallel := torusArcRunsAbout(arc, torus)
		if parallel {
			parallels++
		}
		if atApex(ce.Start()) {
			apexes++
		}
		if parallel && (atApex(ce.Start()) || atApex(ce.End())) {
			return false
		}
	}
	return apexes == 1 && parallels == 1
}

// statedBendRims reads a torus face's two loops as the ends of a pipe bend: one
// full circle each, about an axis across the torus's. The two circles of a
// whole turn run about the axis instead (supportsStatedWholeTorus).
func statedBendRims(loops []*decad.Loop, torus decad.Torus) ([2]bendRim, bool) {
	var rims [2]bendRim
	if len(loops) != 2 {
		return rims, false
	}
	for i, loop := range loops {
		if !supportsAnalyticCircleLoop(loop) {
			return rims, false
		}
		use := loop.CoEdges()[0]
		circle, ok := use.Edge().Curve().(decad.Circle3)
		if !ok || math.Abs(circle.Axis.Dot(torus.Axis)) > 0.5 {
			return rims, false
		}
		rims[i] = bendRim{use: use, forward: use.IsForward(), circle: circle, start: use.Start().Position().Value}
	}
	return rims, true
}

// supportsStatedPipeBend admits a pipe bend: two circles round the tube, a tube that clears the axis, and start vertices at one
// height and one distance from the axis within statedUncertainty, so an arc about the axis joins them as the synthetic seam.
// How far the circles lie off the torus is keepsStated's to bound.
func supportsStatedPipeBend(rims [2]bendRim, torus decad.Torus) bool {
	major, minor, ok := torusRadii(torus)
	if !ok || major <= minor {
		return false
	}
	a, b := rims[0].start.Sub(torus.Center), rims[1].start.Sub(torus.Center)
	apart := math.Hypot(a.Dot(torus.Axis)-b.Dot(torus.Axis), a.Cross(torus.Axis).Len()-b.Cross(torus.Axis).Len())
	return a != b && apart <= statedUncertainty
}
