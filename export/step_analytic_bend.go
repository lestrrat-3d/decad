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

// bendRim is one end of a pipe bend: the tube circle that bounds it, the use
// its loop makes of it, and its start vertex's position.
type bendRim struct {
	use     decad.CoEdge
	forward bool // whether use runs along its edge
	circle  decad.Circle3
	start   r3.Vec
	bound   float64 // how far start may lie from the vertex it denotes, in millimetres
}

// moveGapMax is the most, in millimetres, by which an edge may lie off the
// written surface, its vertices' own bounds included, where a move rounded them (agent-docs/step-export-design.md "Geometry contract").
const moveGapMax = 1e-11

// pipeBendRims reads a torus face's two loops as the ends of a pipe bend: one
// full circle each, about an axis across the torus's. The two circles of a
// whole turn run about the axis instead (supportsAnalyticWholeTorus).
func pipeBendRims(loops []*decad.Loop, torus decad.Torus) ([2]bendRim, bool) {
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
		start := use.Start().Position()
		bound, err := start.Bound.In(units.Millimeter)
		if err != nil {
			return rims, false
		}
		rims[i] = bendRim{use: use, forward: use.IsForward(), circle: circle, start: start.Value, bound: bound}
	}
	return rims, true
}

// supportsAnalyticPipeBend admits a pipe bend whose two rims are circles of
// the torus's own tube: the torus's Minor as radius, exactly, the centre on the
// tube's centre circle and the start vertex in the circle's plane. The start
// vertices lie at one height and one distance from the axis, up to their own
// stated bounds, so an arc about the axis joins them as the synthetic seam.
// The rims are compared with the torus as the file states both (bendRimGap):
// exactly, or within moveGapMax where the start vertices are placed that well
// too. Every leg only refuses. The tube must clear the axis.
func supportsAnalyticPipeBend(rims [2]bendRim, torus decad.Torus) bool {
	major, minor, ok := torusRadii(torus)
	if !ok || major <= minor {
		return false
	}
	for _, rim := range rims {
		radius, err := rim.circle.Radius.In(units.Millimeter)
		centre := rim.circle.Center.Sub(torus.Center)
		if err != nil || radius != minor {
			return false
		}
		if gap := bendRimGap(rim, torus, centre, major, minor); gap != 0 && !(gap+rim.bound <= moveGapMax) {
			return false
		}
	}
	a, b := rims[0].start.Sub(torus.Center), rims[1].start.Sub(torus.Center)
	slack := rims[0].bound + rims[1].bound
	if slack <= moveGapMax {
		// Rounded starts of a moved bend: the seam's arc leaves the torus by no more than they do.
		slack = max(slack, moveGapMax)
	}
	return a != b && math.Abs(a.Dot(torus.Axis)-b.Dot(torus.Axis)) <= slack && math.Abs(a.Len()-b.Len()) <= slack
}

// bendRimGap adds up how far a rim lies off the torus: its centre off the
// centre circle, along the torus axis and across it, its plane's turn from one
// that holds the axis, and its start vertex off its plane. It is zero for a rim
// that lies on the torus by exact float comparison.
func bendRimGap(rim bendRim, torus decad.Torus, centre r3.Vec, major, minor float64) float64 {
	turn := math.Abs(rim.circle.Axis.Dot(torus.Axis)) + math.Abs(centre.Dot(rim.circle.Axis))/major
	return math.Abs(centre.Len()-major) + math.Abs(centre.Dot(torus.Axis)) + turn*minor +
		math.Abs(rim.start.Sub(rim.circle.Center).Dot(rim.circle.Axis))
}

// bendSeamAxis is the direction about which the seam turns counter-clockwise
// from the first rim's start to the second's, through the face. A loop walked
// counter-clockwise about the face's outward normal has the face on its left,
// which at a tube circle is along the circle's Axis or against it. ok is false
// where the two rims do not have the face between them; it only refuses.
func bendSeamAxis(rims [2]bendRim, torus decad.Torus, sameSense, reverse bool) (r3.Vec, bool) {
	var turns [2]float64
	for i, rim := range rims {
		inward := rim.circle.Axis
		if (rim.forward != reverse) != sameSense {
			inward = inward.Scale(-1)
		}
		turns[i] = torus.Axis.Cross(rim.circle.Center.Sub(torus.Center)).Dot(inward)
	}
	switch {
	case turns[0] > 0 && turns[1] < 0:
		return torus.Axis, true
	case turns[0] < 0 && turns[1] > 0:
		return torus.Axis.Scale(-1), true
	}
	return r3.Vec{}, false
}

// pipeBendsOriented reports whether every pipe bend of body has its seam
// decided by its walk (bendSeamAxis).
func pipeBendsOriented(body *decad.Body, walks map[*decad.Face]bool) (bool, error) {
	for _, face := range body.Faces() {
		torus, ok := face.Surface().(decad.Torus)
		if !ok {
			continue
		}
		rims, ok := pipeBendRims(face.Loops(), torus)
		if !ok {
			continue
		}
		major, _, ok := torusRadii(torus)
		if !ok {
			return false, nil
		}
		sameSense, err := torusFaceSense(face, torus, major, rims[0].start)
		if err != nil {
			return false, err
		}
		if _, ok := bendSeamAxis(rims, torus, sameSense, walks[face]); !ok {
			return false, nil
		}
	}
	return true, nil
}

// addPipeBendFace writes a pipe bend on surface: its two rims, walked as
// patchWalks decided, joined by a synthetic seam used twice in opposite
// directions. The seam is the arc about the torus axis through both start
// vertices. It changes STEP topology, not the body's geometry.
func (b *analyticSTEPBuilder) addPipeBendFace(
	ctx context.Context, face *decad.Face, torus decad.Torus, rims [2]bendRim, surface step.Reference, sameSense bool,
) (step.Reference, error) {
	reverse, ok := b.walks[face]
	if !ok {
		return 0, fmt.Errorf("%w: a pipe bend has no decided walk", decad.ErrUnsupported)
	}
	axis, ok := bendSeamAxis(rims, torus, sameSense, reverse)
	if !ok {
		return 0, fmt.Errorf("%w: a pipe bend has no seam", decad.ErrDegenerate)
	}
	var uses [2]step.Reference
	for i, rim := range rims {
		if err := ctx.Err(); err != nil {
			return 0, err
		}
		edge, err := b.addEdge(rim.use.Edge())
		if err != nil {
			return 0, err
		}
		uses[i] = b.Add(ap214.OrientedEdge("", edge, rim.forward != reverse))
	}
	start := rims[0].start.Sub(torus.Center)
	height := torus.Axis.Scale(start.Dot(torus.Axis))
	radial := start.Sub(height)
	reference, ok := radial.Normalize()
	if !ok {
		return 0, fmt.Errorf("%w: a pipe bend's seam has no reference direction", decad.ErrDegenerate)
	}
	circle := b.Add(ap214.Circle("", b.addPlacement(torus.Center.Add(height), axis, reference), step.Real(radial.Len())))
	seam := b.Add(ap214.EdgeCurve("", b.addVertex(rims[0].use.Start()), b.addVertex(rims[1].use.Start()), circle, true))
	bound := b.Add(ap214.FaceOuterBound("", b.Add(ap214.EdgeLoop("",
		uses[0], b.Add(ap214.OrientedEdge("", seam, true)),
		uses[1], b.Add(ap214.OrientedEdge("", seam, false)))), true))
	return b.Add(ap214.AdvancedFace("", surface, sameSense, bound)), nil
}
