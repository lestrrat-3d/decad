package export

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/decad"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// planeHolesRunRight is false when a plane face of body has a hole that runs the same way round as its outer loop, with
// the direction Circle3.Axis, Arc3.Axis and each coedge's orientation give. The writer turns a whole face's loops to run
// counter-clockwise about its outward normal and takes its holes and its neighbours' walks from that, so such a body is
// written as facets. The check only rejects. A loop with any other curve is left to the writer's own checks.
func planeHolesRunRight(body *decad.Body) (bool, error) {
	for _, face := range body.Faces() {
		loops := face.Loops()
		if _, plane := face.Surface().(decad.Plane); !plane || len(loops) < 2 {
			continue
		}
		areas := make([]float64, len(loops))
		outer := 0
		for i, loop := range loops {
			normal, err := face.NormalAt(loop.CoEdges()[0].Start().Position().Value)
			if err != nil {
				return false, err
			}
			areas[i] = loopArea(loop, normal.Value)
			if math.Abs(areas[i]) > math.Abs(areas[outer]) {
				outer = i
			}
		}
		if marked := slices.IndexFunc(loops, (*decad.Loop).IsOuter); marked >= 0 {
			outer = marked
		}
		for i := range loops {
			if i != outer && areas[i]*areas[outer] > 0 {
				return false, nil
			}
		}
	}
	return true, nil
}

// loopArea is the area loop's walk encloses about normal, positive when it runs counter-clockwise: the disc's for one
// whole circle, else that of the polygon through its vertices and the middle of each arc. It is zero, which decides
// nothing, for a loop with a curve other than a line, an arc or a whole circle.
func loopArea(loop *decad.Loop, normal r3.Vec) float64 {
	coedges := loop.CoEdges()
	if circle, whole := coedges[0].Edge().Curve().(decad.Circle3); whole && len(coedges) == 1 {
		radius, err := circle.Radius.In(units.Millimeter)
		if err != nil {
			return 0
		}
		turn := circle.Axis.Dot(normal)
		if !coedges[0].IsForward() {
			turn = -turn
		}
		return math.Copysign(math.Pi*radius*radius, turn)
	}
	var points []r3.Vec
	for _, ce := range coedges {
		points = append(points, ce.Start().Position().Value)
		switch curve := ce.Edge().Curve().(type) {
		case decad.Line3:
		case decad.Arc3:
			middle, ok := arcMiddle(ce.Edge(), curve)
			if !ok {
				return 0
			}
			points = append(points, middle)
		default:
			return 0
		}
	}
	var twice r3.Vec
	for i := 1; i+1 < len(points); i++ {
		twice = twice.Add(points[i].Sub(points[0]).Cross(points[i+1].Sub(points[0])))
	}
	return twice.Dot(normal) / 2
}

// arcMiddle is the point halfway along edge's arc, which runs counter-clockwise about the arc's Axis from the edge's
// start to its end.
func arcMiddle(edge *decad.Edge, arc decad.Arc3) (r3.Vec, bool) {
	from := edge.Start().Position().Value
	a, b := from.Sub(arc.Center), edge.End().Position().Value.Sub(arc.Center)
	sweep := math.Atan2(arc.Axis.Dot(a.Cross(b)), a.Dot(b))
	if sweep <= 0 {
		sweep += 2 * math.Pi
	}
	turn, err := r3.RotationAround(arc.Center, arc.Axis, units.Radians(sweep/2))
	if err != nil {
		return r3.Vec{}, false
	}
	return turn.Apply(from), true
}
