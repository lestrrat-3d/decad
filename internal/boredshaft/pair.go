package boredshaft

import (
	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/cutshape"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// PairEdges maps each edge of cut, the mesh of the body own, to the edge of own
// it stands for: the one between the same two faces, and of a bore's two mouths
// the one on the same side. An edge of own that several edges of cut stand for,
// or none, is in no pair.
func PairEdges(cut, own *topo.Body) map[*topo.Edge]*topo.Edge {
	faces, ok := cutshape.Pair(cut, own)
	if !ok {
		return nil
	}
	found := map[*topo.Edge][]*topo.Edge{}
	edges := topobuild.Edges(own)
	for _, c := range topobuild.Edges(cut) {
		if len(c.Faces) != 2 {
			continue
		}
		a, b := faces[c.Faces[0]], faces[c.Faces[1]]
		for _, o := range edges {
			if len(o.Faces) != 2 || (o.Faces[0] != a || o.Faces[1] != b) && (o.Faces[0] != b || o.Faces[1] != a) {
				continue
			}
			if x, isMouth := o.Curve.(surfacegeom.CylinderCrossing3); isMouth && x.Far != past(x, c.Start.Position) {
				continue
			}
			found[o] = append(found[o], c)
		}
	}
	out := map[*topo.Edge]*topo.Edge{}
	for o, c := range found {
		if len(c) == 1 {
			out[c[0]] = o
		}
	}
	return out
}

// past reports whether p, a point of one of x's two mouths, is on the far one.
// Across the shaft's axis, a mouth's point lies sqrt(R² − (e + x)²) along the
// bore's direction from the plane of the shaft's axis and the common normal, or
// as far against it.
func past(x surfacegeom.CylinderCrossing3, p r3.Vec) bool {
	across := x.Bore.Axis.Sub(x.Shaft.Axis.Scale(x.Bore.Axis.Dot(x.Shaft.Axis)))
	return p.Sub(x.Shaft.Origin).Dot(across) > 0
}
