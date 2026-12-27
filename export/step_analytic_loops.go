package export

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/decad"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// planeHolesRunRight is true when every plane face of body has each hole proven to run the other way round from its outer
// loop, with the direction Circle3.Axis, Arc3.Axis and each coedge's orientation give. The writer turns a whole face's
// loops to run counter-clockwise about its outward normal and takes its holes and its neighbours' walks from them. A
// loop's direction is read where its area is clear of zero by more than its rounding. The check only rejects.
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
			if i != outer && !(readable[i] && readable[outer] && areas[i]*areas[outer] < 0) {
				return false
			}
		}
	}
	return true
}

// loopSignedArea is the area loop encloses about frame's normal, positive when it runs counter-clockwise, and a margin
// above its rounding: the disc's for one whole circle, else the shoelace sum over its chords plus, for each arc, the
// circular segment between its chord and itself, ½r²(φ − sin φ), signed by the way the coedge walks it. ok is false for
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
			return 0, 0, false
		}
	}
	return area, 1e-9*terms + 0x1p-50*first.Len()*lengths, true
}
