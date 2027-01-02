package export

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/decad"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// planeHolesRunRight is true when every plane face of body has each hole whose written direction is proven: a hole the
// writer turns by itself (holeTurnsAlone) has a readable direction, and any other runs the other way round from its outer
// loop, with the direction Circle3.Axis, Arc3.Axis and each coedge's orientation give. The writer turns the other loops of
// a face together, to run the outer one counter-clockwise about the outward normal, and takes its neighbours' walks from
// what it writes. A loop's direction is read where its area is clear of zero by more than its rounding. The check only
// rejects.
func planeHolesRunRight(body *decad.Body) bool {
	for _, face := range body.Faces() {
		loops := face.Loops()
		plane, ok := face.Surface().(decad.Plane)
		if !ok || len(loops) < 2 {
			continue
		}
		areas, readable := make([]float64, len(loops)), make([]bool, len(loops))
		outer := 0
		for i, loop := range loops {
			area, margin, ok := loopSignedArea(loop, plane.Frame)
			areas[i], readable[i] = area, ok && math.Abs(area) > margin
			if math.Abs(area) > math.Abs(areas[outer]) {
				outer = i
			}
		}
		if marked := slices.IndexFunc(loops, (*decad.Loop).IsOuter); marked >= 0 {
			outer = marked
		}
		for i := range loops {
			if i == outer {
				continue
			}
			if holeTurnsAlone(loops[outer], loops[i]) && readable[i] {
				continue
			}
			if !(readable[i] && readable[outer] && areas[i]*areas[outer] < 0) {
				return false
			}
		}
	}
	return true
}

// holeTurnsAlone reports whether the writer takes hole's direction from hole's own area: a chain of lines and arcs inside
// an outer loop of one whole circle. That circle's coedge may run either way against the hole, since a lofted cap states
// it against the outward normal and a Boolean's hole with it, and the writer places the circle from its own coedge.
func holeTurnsAlone(outer, hole *decad.Loop) bool {
	return supportsAnalyticCircleLoop(outer) && !supportsAnalyticCircleLoop(hole)
}

// planeLoopsReversed says for each loop of a plane face whether it is written against its source walk. The face turns as
// one, against its walk where its outward normal opposes the placement axis of its first loop, except a hole that turns
// alone (holeTurnsAlone) and whose area decides its direction: it is written clockwise about the outward normal. A hole
// whose area is inside its rounding turns with the face, as the face's record states it.
func planeLoopsReversed(face *decad.Face) ([]bool, error) {
	loops := face.Loops()
	_, axis, _, err := planarSTEPPlacement(face, loops[0])
	if err != nil {
		return nil, err
	}
	normal, err := face.NormalAt(loops[0].CoEdges()[0].Start().Position().Value)
	if err != nil {
		return nil, err
	}
	reversed := make([]bool, len(loops))
	for i, loop := range loops {
		reversed[i] = normal.Value.Dot(axis) <= 0
		if i == 0 || !holeTurnsAlone(loops[0], loop) {
			continue
		}
		plane, ok := face.Surface().(decad.Plane)
		if !ok {
			continue
		}
		if area, margin, ok := loopSignedArea(loop, plane.Frame); ok && math.Abs(area) > margin {
			reversed[i] = (area > 0) == (normal.Value.Dot(plane.Frame.N()) > 0)
		}
	}
	return reversed, nil
}

// loopSignedArea is the area loop encloses about frame's normal, positive when it runs counter-clockwise, and a margin
// above its rounding: the disc's for one whole circle, else the shoelace sum over its chords plus, for each arc, the
// circular segment between its chord and itself, ½r²(φ − sin φ), signed by the way the coedge walks it, and the same for a
// hyperbola. ok is false for
// a loop with any other curve.
func loopSignedArea(loop *decad.Loop, frame r3.Frame) (area, margin float64, ok bool) {
	u, v, n := frame.U(), frame.V(), frame.N()
	coedges := loop.CoEdges()
	counter := func(ce decad.CoEdge, axis r3.Vec) float64 {
		if ce.IsForward() == (axis.Dot(n) > 0) {
			return 1
		}
		return -1
	}
	if circle, whole := coedges[0].Edge().Curve().(decad.Circle3); whole && len(coedges) == 1 {
		radius, err := circle.Radius.In(units.Millimeter)
		if err != nil || !(radius > 0) {
			return 0, 0, false
		}
		return math.Copysign(math.Pi*radius*radius, counter(coedges[0], circle.Axis)), 0, true
	}
	// Coordinates are taken from the first vertex, so the rounding follows the loop's size, not its place.
	first := coedges[0].Start().Position().Value
	terms, lengths := 0.0, 0.0
	for _, ce := range coedges {
		a, b := ce.Start().Position().Value.Sub(first), ce.End().Position().Value.Sub(first)
		x, y := a.Dot(u)*b.Dot(v)/2, b.Dot(u)*a.Dot(v)/2
		area += x - y
		terms += math.Abs(x) + math.Abs(y)
		lengths += a.Len() + b.Len()
		switch curve := ce.Edge().Curve().(type) {
		case decad.Line3:
		case decad.Arc3:
			sweep, ok := arcSweep(ce.Edge(), curve)
			if !ok {
				return 0, 0, false
			}
			r, err := curve.Radius.In(units.Millimeter)
			if err != nil {
				return 0, 0, false
			}
			segment := r * r * (sweep - math.Sin(sweep)) / 2
			area += counter(ce, curve.Axis) * segment
			terms += segment
		default:
			bulge, ok := hyperbolaBulge(ce, n)
			if !ok {
				return 0, 0, false
			}
			area += bulge
			terms += math.Abs(bulge)
		}
	}
	return area, 1e-9*terms + 0x1p-50*first.Len()*lengths, true
}
