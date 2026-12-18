package prismrecord

import (
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/surfacenormal"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// wallPlaneWork is the flat work a bounded replay charges for one HoldsWall decision: a fixed number of products of float
// leaves.
const wallPlaneWork = 64

// StateWallPlane sets face.TruePlane to the exact statement (topo.ExactTruePlane) when face is a straight wall of pp whose
// tag holds the plane of every picked segment exactly (HoldsWall), so that a mesh Boolean need not read that plane off
// rounded corners (agent-docs/faceted-source-retention-design.md §3.7). It asks nothing of a wall whose corners are all
// exact, since those say the same. face has its loops.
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
		if err != nil || !ok || !pp.HoldsWall(tag.Frame, line) {
			return
		}
	}
	face.TruePlane = topo.ExactTruePlane(tag)
}

// wallPlaneAsked reports whether face is a planar wall of an undisplaced section with a rounded corner.
func (pp Payload) wallPlaneAsked(face *topo.Face) bool {
	if _, ok := face.Surface.(surfacegeom.Plane); !ok || pp.SectionDelta != 0 {
		return false
	}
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
