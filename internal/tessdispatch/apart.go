package tessdispatch

import (
	"context"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/apartrecord"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveboretess"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// apartMesh puts the meshes of the solids of p side by side. Each lies within its bound of its own solid, so two of them
// cannot meet where the solids are further apart than both bounds together. The chord is lowered to keep them so.
func apartMesh(ctx context.Context, b *topo.Body, p apartrecord.Payload, chord float64, verify Verify, opts Options) (*topo.Mesh, error) {
	parts, err := p.Bodies(ctx, topo.Env{Doc: &topo.Document{}, Alloc: revolveboretess.ScratchAlloc{}}, false)
	if err != nil {
		return nil, err
	}
	chord = math.Min(chord, p.Gap/4)
	faces := topobuild.Faces(b)
	out := &topo.Mesh{SymDiffOK: true, BoundaryOK: true, FaceBound: make(map[*topo.Face]float64, len(faces))}
	first, second := 0.0, 0.0 // the two largest bounds
	for _, part := range parts {
		mesh, err := Body(ctx, part, chord, verify, opts)
		if err != nil {
			return nil, err
		}
		own := topobuild.Faces(part)
		if len(own) > len(faces) {
			return nil, fmt.Errorf("%w: the faces of a body do not match its parts", decaderr.ErrUnsupported)
		}
		image := make(map[*topo.Face]*topo.Face, len(own))
		for i, face := range own {
			image[face] = faces[i]
		}
		faces = faces[len(own):]
		bounds, err := topobuild.VertexBounds(mesh)
		if err != nil {
			return nil, err
		}
		base := len(out.Vertices)
		out.Vertices = append(out.Vertices, mesh.Vertices...)
		out.VertexBound = append(out.VertexBound, bounds...)
		for i, t := range mesh.Triangles {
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
		if mesh.Bound > first {
			first, second = mesh.Bound, first
		} else {
			second = math.Max(second, mesh.Bound)
		}
	}
	if len(faces) != 0 {
		return nil, fmt.Errorf("%w: the faces of a body do not match its parts", decaderr.ErrUnsupported)
	}
	if out.Bound = first; !(p.Gap > proofbound.AbsSumUpper(first, second)) {
		return nil, fmt.Errorf("%w: the meshes of two solids of this body are not proven apart", decaderr.ErrUnsupported)
	}
	return out, nil
}
