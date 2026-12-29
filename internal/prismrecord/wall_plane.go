package prismrecord

import (
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/surfacenormal"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// RecordedWallTag is surf, the tag BuildWallGeometry gives straight wall w of pp, turned onto the recorded line of the
// wall. The tag takes its direction from the walk's two held ends. The end of a cut line is rounded, so far from the
// plane origin those ends name a direction the record does not have. picked are the recorded segments the wall covers.
//
// surf comes back unchanged for a wall that is not a plane, for held ends that are the recorded ends or lie along the
// recorded line exactly, and for a wall merged from several lines that are not all parallel to the first.
func (pp Payload) RecordedWallTag(surf surfacegeom.Surface, w survey2d.SegmentWalk, segments []sectionrecord.CurveSegment, picked []int) surfacegeom.Surface {
	tag, ok := surf.(surfacegeom.Plane)
	if !ok || !w.IsLine() || len(picked) == 0 {
		return surf
	}
	var first sectionrecord.LineSeg
	for k, i := range picked {
		segment, err := sectionrecord.NormalizeSegment(segments[i])
		line, ok := segment.(sectionrecord.LineSeg)
		if err != nil || !ok {
			return surf
		}
		if k == 0 {
			first = line
		} else if !exactlyParallel(first.Start, first.End, line.Start, line.End) {
			return surf
		}
	}
	start, end := sectionrecord.Point2{U: w.StartU, V: w.StartV}, sectionrecord.Point2{U: w.EndU, V: w.EndV}
	if start == first.Start && end == first.End || start == first.End && end == first.Start || exactlyParallel(first.Start, first.End, start, end) {
		return surf
	}
	du, dv := first.End.U-first.Start.U, first.End.V-first.Start.V
	if (first.TEnd < first.TStart) != pp.Reflected() {
		du, dv = -du, -dv
	}
	turned, err := r3.NewFrame(tag.Frame.Origin(), pp.Dir(du, dv, 0), pp.Dir(0, 0, 1))
	if err != nil {
		return surf
	}
	return surfacegeom.Plane{Frame: turned}
}

// exactlyParallel reports whether a to b and c to d have a zero cross product, exactly. A coordinate that is not finite
// answers false.
func exactlyParallel(a, b, c, d sectionrecord.Point2) bool {
	for _, x := range [8]float64{a.U, a.V, b.U, b.V, c.U, c.V, d.U, d.V} {
		if proofbound.IsNonFinite(x) {
			return false
		}
	}
	at := func(p sectionrecord.Point2) proofarith.DyV3 { return proofarith.DyVec(r3.Vec{X: p.U, Y: p.V}) }
	return proofarith.DvIsZero(proofarith.DvCross(proofarith.DvSub(at(b), at(a)), proofarith.DvSub(at(d), at(c))))
}

// wallPlaneWork is the flat work a bounded replay charges for one HoldsWall decision: a fixed number of products of float
// leaves.
const wallPlaneWork = 64

// StateWallPlane sets face.TruePlane to the exact statement (topo.ExactTruePlane) when face is a straight wall of pp whose
// tag holds the plane of every picked segment exactly (HoldsWall), so that a mesh Boolean need not read that plane off
// rounded corners (agent-docs/faceted-source-retention-design.md §3.7). It asks nothing of a wall whose corners are all
// exact, since those say the same, unless StateExactWalls is set, and then it states only the exact plane. face has its
// loops.
func (pp Payload) StateWallPlane(face *topo.Face, segments []sectionrecord.CurveSegment, picked []int) {
	if !pp.wallPlaneAsked(face) {
		return
	}
	tag, ok := face.Surface.(surfacegeom.Plane)
	if !ok || len(picked) == 0 {
		return
	}
	for _, i := range picked {
		segment, err := sectionrecord.NormalizeSegment(segments[i])
		line, ok := segment.(sectionrecord.LineSeg)
		if err != nil || !ok {
			return
		}
		if !pp.HoldsWall(tag.Frame, line) {
			if len(picked) == 1 && hasRoundedCorner(face) {
				t := face.Truth()
				t.Drawn = &topo.DrawnPlane{Frame: pp.Frame, Move: pp.Xform,
					Start: [2]float64{line.Start.U, line.Start.V}, End: [2]float64{line.End.U, line.End.V}}
				face.SetTruth(t)
			}
			return
		}
	}
	face.TruePlane = topo.ExactTruePlane(tag)
}

// wallPlaneAsked reports whether face is a planar wall of an undisplaced section whose plane is worth stating: one with a
// rounded corner, or any one under StateExactWalls.
func (pp Payload) wallPlaneAsked(face *topo.Face) bool {
	if _, ok := face.Surface.(surfacegeom.Plane); !ok || pp.SectionDelta != 0 {
		return false
	}
	return pp.StateExactWalls || hasRoundedCorner(face)
}

// hasRoundedCorner reports whether some corner of face has a bound above zero and every bound is finite.
func hasRoundedCorner(face *topo.Face) bool {
	rounded := false
	for _, loop := range face.Loops {
		for _, ce := range loop.CoEdges {
			for _, v := range [2]*topo.Vertex{ce.Edge.Start, ce.Edge.End} {
				if v == nil || proofbound.IsNonFinite(v.Bound.Base()) {
					return false
				}
				rounded = rounded || v.Bound.Base() != 0
			}
		}
	}
	return rounded
}

// HoldsWall reports whether the plane of tag, through its origin along its U and V, is exactly the plane of the wall pp
// sweeps from line: the one through the images of both recorded ends, along the image of the frame's normal. Frame and
// placement are read as exact numbers, as the record denotes them, and every test is an equality in exact arithmetic. The
// wall's own levels do not matter, since they move along the sweep.
func (pp Payload) HoldsWall(tag r3.Frame, line sectionrecord.LineSeg) bool {
	for _, x := range [4]float64{line.Start.U, line.Start.V, line.End.U, line.End.V} {
		if proofbound.IsNonFinite(x) {
			return false
		}
	}
	basis := pp.Xform.Basis()
	for _, v := range [11]r3.Vec{tag.Origin(), tag.U(), tag.V(), pp.Frame.Origin(), pp.Frame.U(), pp.Frame.V(), pp.Frame.N(),
		basis.EX, basis.EY, basis.EZ, pp.Xform.Translation()} {
		if !proofbound.FiniteVec(v) {
			return false
		}
	}
	origin, u, v := proofarith.DyVec(pp.Frame.Origin()), proofarith.DyVec(pp.Frame.U()), proofarith.DyVec(pp.Frame.V())
	image := func(at sectionrecord.Point2) proofarith.DyV3 {
		local := proofarith.DvAdd(proofarith.DvScale(u, proofarith.MustDyOf(at.U)), proofarith.DvScale(v, proofarith.MustDyOf(at.V)))
		return proofarith.DvTransform(pp.Xform, proofarith.DvAdd(origin, local))
	}
	start, end := image(line.Start), image(line.End)
	sweep := proofarith.DvSub(proofarith.DvTransform(pp.Xform, proofarith.DyVec(pp.Frame.N())),
		proofarith.DyVec(pp.Xform.Translation()))
	if proofarith.DvIsZero(proofarith.DvCross(proofarith.DvSub(end, start), sweep)) {
		return false
	}
	normal := proofarith.DvCross(proofarith.DyVec(tag.U()), proofarith.DyVec(tag.V()))
	if proofarith.DvIsZero(normal) || !proofarith.DvDot(normal, sweep).IsZero() {
		return false
	}
	at := proofarith.DyVec(tag.Origin())
	return proofarith.DvDot(normal, proofarith.DvSub(start, at)).IsZero() &&
		proofarith.DvDot(normal, proofarith.DvSub(end, at)).IsZero()
}

// The inset is parallel to the source wall and has the opposite
// orientation. Cover both directions without certifying the held plane.
func (pp Payload) boundInsetNormal(face *topo.Face, i int) {
	tag, ok := face.Surface.(surfacegeom.Plane)
	if !ok {
		return
	}
	n := tag.Frame.N()
	for loop, index := range [2]int{3 - i, i} {
		exact, ok := pp.ExactFaceNormal(topo.PrismFaceWall, loop, index)
		if loop == 0 {
			n = n.Scale(-1)
		} else {
			n = tag.Frame.N()
		}
		allow, status := surfacenormal.DirectionAllow(exact, n)
		if !ok || status != surfacenormal.Proven {
			face.NormalBound = 3
			return
		}
		face.NormalBound = max(face.NormalBound, allow)
	}
}
