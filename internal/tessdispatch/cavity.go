package tessdispatch

import (
	"context"
	"errors"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/cavityrecord"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveboretess"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// cavityMesh puts the outer mesh and, turned inward, the cavity's mesh side by side. The chord is no coarser than the
// mesh Boolean's where the facet limit allows it, and under half the clearance, so the two bounds together cannot close it.
func cavityMesh(ctx context.Context, b *topo.Body, p cavityrecord.Payload, chord float64, verify Verify, opts Options) (*topo.Mesh, error) {
	parts, err := p.Bodies(ctx, topo.Env{Doc: &topo.Document{}, Alloc: revolveboretess.ScratchAlloc{}}, false)
	if err != nil {
		return nil, err
	}
	// The mesh Boolean doubles its chord until the torus fits the facet limit, and so does this.
	limit := min(chord, p.Clearance/2)
	fine := min(limit, p.MeshChord)
	out, bounds, _, err := joinMeshes(ctx, b, parts, fine, verify, opts, 1)
	for errors.Is(err, decaderr.ErrUnsupported) && fine > 0 && fine < limit {
		fine = min(2*fine, limit)
		out, bounds, _, err = joinMeshes(ctx, b, parts, fine, verify, opts, 1)
	}
	if err != nil {
		return nil, err
	}
	if !(p.Clearance > proofbound.AbsSumUpper(bounds[0], bounds[1])) {
		return nil, fmt.Errorf("%w: the meshes of this body's surface and cavity are not proven apart", decaderr.ErrUnsupported)
	}
	return out, nil
}

// joinMeshes meshes parts, whose faces are those of b in order, and joins the meshes. The triangles of a part at or
// after reversed are turned over, which makes its boundary a cavity's. It also returns each part's bound and its number
// of vertices.
func joinMeshes(ctx context.Context, b *topo.Body, parts []*topo.Body, chord float64, verify Verify, opts Options,
	reversed int) (*topo.Mesh, []float64, []int, error) {
	faces := topobuild.Faces(b)
	out := &topo.Mesh{SymDiffOK: true, BoundaryOK: true, FaceBound: make(map[*topo.Face]float64, len(faces))}
	bounds, counts := make([]float64, 0, len(parts)), make([]int, 0, len(parts))
	for index, part := range parts {
		mesh, err := Body(ctx, part, chord, verify, opts)
		if err != nil {
			return nil, nil, nil, err
		}
		own := topobuild.Faces(part)
		if len(own) > len(faces) {
			return nil, nil, nil, fmt.Errorf("%w: the faces of a body do not match its parts", decaderr.ErrUnsupported)
		}
		image := make(map[*topo.Face]*topo.Face, len(own))
		for i, face := range own {
			image[face] = faces[i]
		}
		faces = faces[len(own):]
		vertex, err := topobuild.VertexBounds(mesh)
		if err != nil {
			return nil, nil, nil, err
		}
		base := len(out.Vertices)
		out.Vertices = append(out.Vertices, mesh.Vertices...)
		out.VertexBound = append(out.VertexBound, vertex...)
		for i, t := range mesh.Triangles {
			if index >= reversed {
				t[1], t[2] = t[2], t[1]
			}
			out.Triangles = append(out.Triangles, [3]int{t[0] + base, t[1] + base, t[2] + base})
			out.Source = append(out.Source, image[mesh.Source[i]])
		}
		for face, bound := range mesh.FaceBound {
			out.FaceBound[image[face]] = bound
		}
		out.CoordBound = math.Max(out.CoordBound, mesh.CoordBound)
		out.AreaSlack = proofbound.AbsSumUpper(out.AreaSlack, mesh.AreaSlack)
		out.VolSymDiff = proofbound.AbsSumUpper(out.VolSymDiff, mesh.VolSymDiff)
		out.SymDiffOK, out.BoundaryOK = out.SymDiffOK && mesh.SymDiffOK, out.BoundaryOK && mesh.BoundaryOK
		out.Bound = math.Max(out.Bound, mesh.Bound)
		bounds, counts = append(bounds, mesh.Bound), append(counts, len(mesh.Vertices))
	}
	if len(faces) != 0 {
		return nil, nil, nil, fmt.Errorf("%w: the faces of a body do not match its parts", decaderr.ErrUnsupported)
	}
	return out, bounds, counts, nil
}
