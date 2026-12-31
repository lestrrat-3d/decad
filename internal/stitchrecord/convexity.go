package stitchrecord

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/edgewedge"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// This file decides Edge.IsConvex on the edges a Stitch reads anew beside fixWeldedEdgeConvexity (agent-docs/surface-design.md §6.4): the edges it
// welded on a body with a curved face, and the edges a source sheet already held between two of its faces when the sheet came out with its other
// side outwards. Every other edge keeps the flag of its source.

// settleConvexity runs after the last change of any face's side. newFaces[i] is the copy of srcFaces[i] under xform. With weldedDone,
// fixWeldedEdgeConvexity has settled the welded edges already.
func settleConvexity(srcFaces, newFaces []*topo.Face, welded map[*topo.Edge]struct{}, xform r3.Transform, weldedDone bool) {
	var wedges edgewedge.Reader
	if !weldedDone {
		for e := range welded {
			if len(e.Faces) == 2 {
				settleWelded(&wedges, e)
			}
		}
	}
	var settled map[*topo.Edge]struct{}
	for i, f := range newFaces {
		if !sideTurned(srcFaces[i], f, xform) {
			continue
		}
		for _, l := range f.Loops {
			for _, ce := range l.CoEdges {
				e := ce.Edge
				if len(e.Faces) != 2 {
					continue
				}
				if _, ok := welded[e]; ok {
					continue
				}
				if _, ok := settled[e]; ok {
					continue
				}
				if settled == nil {
					settled = map[*topo.Edge]struct{}{}
				}
				settled[e] = struct{}{}
				settleTurned(&wedges, e)
			}
		}
	}
}

// sideTurned reports whether now, the copy of src under xform, has its outward normal on the other side of its surface than the image of src has.
// A plane states its side by its frame and Reversed together, so the two normals are compared and the answer does not depend on how the placement
// maps a frame. A round surface's normal points away from its axis or centre under every placement, so there Reversed alone turns it.
func sideTurned(src, now *topo.Face, xform r3.Transform) bool {
	turned := src.Reversed != now.Reversed
	a, okA := src.Surface.(surfacegeom.Plane)
	b, okB := now.Surface.(surfacegeom.Plane)
	if okA && okB && xform.ApplyDir(a.Frame.N()).Dot(b.Frame.N()) < 0 {
		return !turned
	}
	return turned
}

// settleWelded decides the flag of a welded edge by the material angle, where wedges decides that. Every other welded edge keeps the flag it
// carries, which is the rim flag of the first sheet: a smooth joint, and a joint of surfaces wedges does not read.
func settleWelded(wedges *edgewedge.Reader, e *topo.Edge) {
	switch wedges.Of(e) {
	case edgewedge.Salient:
		e.Convex, e.ConvexityUndecided, e.Tangent = true, false, false
	case edgewedge.Reflex:
		e.Convex, e.ConvexityUndecided, e.Tangent = false, false, false
	}
}

// settleTurned decides the flag of an edge between two faces of one source sheet whose side turned. Where wedges does not decide the material angle
// and the edge is a line, the source's flag and the turn decide it together: the material now fills the other side, so a convex line becomes concave,
// and a concave one convex when the two faces are proven to meet at an angle. A curved edge wedges does not decide keeps its flag.
func settleTurned(wedges *edgewedge.Reader, e *topo.Edge) {
	switch wedges.Of(e) {
	case edgewedge.Salient:
		e.Convex, e.ConvexityUndecided, e.Tangent = true, false, false
	case edgewedge.Reflex:
		e.Convex, e.ConvexityUndecided, e.Tangent = false, false, false
	default:
		if _, line := e.Curve.(surfacegeom.Line3); line {
			e.Convex = !e.Convex && !e.Tangent && facesMeetAtAnAngle(e)
		}
	}
}

// facesMeetAtAnAngle reports whether the normals of the two faces of a line edge are proven not parallel where the line starts.
func facesMeetAtAnAngle(e *topo.Edge) bool {
	n0, err := topobuild.NormalAt(e.Faces[0], e.Start.Position)
	if err != nil {
		return false
	}
	n1, err := topobuild.NormalAt(e.Faces[1], e.Start.Position)
	if err != nil {
		return false
	}
	// Each held normal lies within its bound of the true unit one, so the cross product of the two lies within this of the true one.
	e0, e1 := n0.Bound.Base(), n1.Bound.Base()
	slack := proofbound.AbsSumUpper(e0, e1, proofbound.ProductUpper(e0, e1), 64*0x1p-53)
	turn := n0.Value.Cross(n1.Value).Len()
	return !math.IsNaN(slack) && turn > slack
}
