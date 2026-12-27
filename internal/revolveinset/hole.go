package revolveinset

import (
	"slices"

	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// equatorialOpening reports whether h is a spherical part with one equatorial opening outside the start cap.
func (h Hole) equatorialOpening() bool {
	var disc *topo.Face
	for i, face := range h.Discs {
		if face == nil {
			continue
		}
		if disc != nil || h.At[i] == 0 {
			return false
		}
		disc = face
	}
	if disc == nil || len(disc.Loops) != 1 || len(disc.Loops[0].CoEdges) != 1 {
		return false
	}
	edge := disc.Loops[0].CoEdges[0].Edge
	rim, ok := edge.Curve.(surfacegeom.Circle3)
	if !ok {
		return false
	}
	for _, face := range edge.Faces {
		if sphere, ok := face.Surface.(surfacegeom.Sphere); ok {
			return rim.Center == sphere.Center && rim.Radius.Base() == sphere.Radius.Base()
		}
	}
	return false
}

// copied returns h with nodes of its own for its faces, loops, edges and vertices. The copy stands for the same points, so
// it keeps every reading and certificate. Its body has the topology, the origin, the volume, the centroid and the bounds alone.
func (h Hole) copied(alloc topo.Alloc, reverseWalk bool) Hole {
	body := alloc.NewBody()
	body.Kind, body.Solid, body.Origin, body.Doc = h.Body.Kind, h.Body.Solid, h.Body.Origin, h.Body.Doc
	body.Volume, body.Centroid, body.Bounds = h.Body.Volume, h.Body.Centroid, h.Body.Bounds
	faces := make(map[*topo.Face]*topo.Face)
	for _, face := range topobuild.Faces(h.Body) {
		faces[face] = topobuild.NewFace(alloc, *face)
	}
	vertices := make(map[*topo.Vertex]*topo.Vertex)
	vertex := func(old *topo.Vertex) *topo.Vertex {
		if old != nil && vertices[old] == nil {
			vertices[old] = topobuild.NewVertex(alloc, *old)
		}
		return vertices[old]
	}
	edges := make(map[*topo.Edge]*topo.Edge)
	for _, old := range topobuild.Edges(h.Body) {
		edge := topobuild.NewEdge(alloc, *old)
		edge.Start, edge.End, edge.Faces = vertex(old.Start), vertex(old.End), slices.Clone(old.Faces)
		for i, face := range edge.Faces {
			edge.Faces[i] = faces[face]
		}
		edges[old] = edge
	}
	for _, face := range faces {
		face.Body, face.Loops = body, slices.Clone(face.Loops)
		for i, loop := range face.Loops {
			face.Loops[i] = topobuild.NewLoop(alloc, *loop)
			face.Loops[i].CoEdges = slices.Clone(loop.CoEdges)
			for k, use := range loop.CoEdges {
				face.Loops[i].CoEdges[k].Edge = edges[use.Edge]
			}
			face.Loops[i].CoEdges = topobuild.LoftLoopCoedges(face.Loops[i].CoEdges, reverseWalk)
		}
	}
	for _, old := range h.Body.Lumps {
		lump := alloc.NewLump()
		for _, was := range old.Shells {
			shell := alloc.NewFaceShell()
			shell.Void, shell.Open = was.Void, was.Open
			for _, face := range was.Faces {
				shell.Faces = append(shell.Faces, faces[face])
			}
			lump.Shells = append(lump.Shells, shell)
		}
		body.Lumps = append(body.Lumps, lump)
	}
	out := Hole{Body: body, At: h.At, Joined: h.Joined}
	for c, disc := range h.Discs {
		out.Discs[c] = faces[disc]
	}
	return out
}
