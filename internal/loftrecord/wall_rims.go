package loftrecord

import (
	"math"

	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"

	"github.com/lestrrat-3d/decad/internal/loftmesh"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// stateWallRims gives each wall of a loft of lines and arcs the curves its true patch meets the two section planes in
// (topo.TrueWall.Rims): the recorded segment of each section, which the ruled patch starts and ends on. p is a payload
// originalLineArcSections accepts. A curve that a held vertex of the wall in its plane does not lie on within the vertex's
// own bound is not stated, so a cell paired with another segment states nothing. The two planes must be parallel: each ruling
// of the patch then meets a plane in its own end only.
func stateWallRims(p Payload, pairs []loftmesh.LoopPair, a loftmesh.Assembly, walls []*topo.Face) {
	profiles := [2][]momentinput.CurveSegment{p.Profile0.Outer.Segments, p.Profile1.Outer.Segments}
	frames := [2]r3.Frame{p.Frame0, p.Frame1}
	if !proof.DvIsZero(proof.DvCross(proof.DyVec(p.Frame0.N()), proof.DyVec(p.Frame1.N()))) {
		return
	}
	for k, wall := range walls {
		loop, cell := a.Cell[k][0], a.Cell[k][1]
		segment := pairs[loop].Segment[cell]
		next := (cell + 1) % len(a.VIdx[loop])
		ends := [2][2]int{{a.VIdx[loop][cell], a.VIdx[loop][next]}, {a.WIdx[loop][cell], a.WIdx[loop][next]}}
		var rims []topo.WallRim
		for s, segs := range profiles {
			if segment >= len(segs) {
				continue
			}
			rim, ok := wallRim(frames[s], segs[segment])
			rim.Delta = a.Delta
			if ok && rim.holds(a.Verts[ends[s][0]]) && rim.holds(a.Verts[ends[s][1]]) {
				rims = append(rims, rim.WallRim)
			}
		}
		if len(rims) > 0 {
			wall.TrueWall = &topo.TrueWall{Rims: rims}
		}
	}
}

// sectionCurve is a WallRim with the distance of a point from its curve.
type sectionCurve struct {
	topo.WallRim
	off func(r3.Vec) float64
}

func (c sectionCurve) holds(v r3.Vec) bool {
	return c.off(v) <= proofbound.AbsSumUpper(c.Delta, 0x1p-44*(1+v.Len()))
}

// wallRim is the curve of segment in the plane of frame, as the surface that stands on it square to the plane.
func wallRim(frame r3.Frame, segment momentinput.CurveSegment) (sectionCurve, bool) {
	at := func(p momentinput.Point2) r3.Vec {
		return frame.Origin().Add(frame.U().Scale(p.U)).Add(frame.V().Scale(p.V))
	}
	out := sectionCurve{WallRim: topo.WallRim{Plane: surfacegeom.Plane{Frame: frame}}}
	switch s := segment.(type) {
	case momentinput.LineSeg:
		start := at(s.Start)
		along, ok := at(s.End).Sub(start).Normalize()
		if !ok {
			return out, false
		}
		stand, err := r3.NewFrame(start, along, frame.N())
		out.Curve = surfacegeom.Plane{Frame: stand}
		out.off = func(v r3.Vec) float64 { return math.Abs(stand.N().Dot(v.Sub(start))) }
		return out, err == nil
	case momentinput.ArcSeg:
		center, axis := at(s.Center), frame.N()
		radius := math.Hypot(s.Start.U-s.Center.U, s.Start.V-s.Center.V)
		out.Curve = surfacegeom.Cylinder{Origin: center, Axis: axis, Radius: units.Millimeters(radius)}
		out.off = func(v r3.Vec) float64 { return math.Abs(axis.Cross(v.Sub(center)).Len() - radius) }
		return out, radius > 0
	}
	return out, false
}
