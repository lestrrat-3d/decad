package alledgechamfermesh

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// piercedFaceEmbedded reports whether the loops of one pierced face, the inset
// outline and then the rims as vertex indices, are simple and clear of each
// other as the mesh holds them, and every triangle of the face faces outward
// exactly. agent-docs/modify-design.md Part G §4.3b shows why that, on both
// pierced faces, leaves no crossing in a closed mesh. False proves nothing.
func piercedFaceEmbedded(ctx context.Context, mesh *topo.Mesh, p breprecord.AllEdgeChamferPayload,
	side int, face *topo.Face, loops [][]int) (bool, error) {
	across := func(v r3.Vec) (float64, float64) {
		c := [3]float64{v.X, v.Y, v.Z}
		return c[(p.BoreAxis+1)%3], c[(p.BoreAxis+2)%3]
	}
	// The points are the mesh's own coordinates, read without a frame. The
	// sagittae are zero: this asks about the held chords, not the circles.
	var points []tessellation.SectionPoint
	section, sags := make([][]int, len(loops)), make([][]float64, len(loops))
	for i, loop := range loops {
		// SectionWalkClearance skips a loop of three chords.
		if len(loop) < 4 {
			return false, nil
		}
		sags[i] = make([]float64, len(loop))
		for _, index := range loop {
			u, v := across(mesh.Vertices[index])
			section[i] = append(section[i], len(points))
			points = append(points, tessellation.SectionPoint{U: u, V: v})
		}
	}
	if _, failed, err := tessellation.SectionLoopClearance(ctx, points, section, make([]float64, len(loops))); err != nil || failed {
		return false, err
	}
	if _, failed, err := tessellation.SectionWalkClearance(ctx, points, section, sags); err != nil || failed {
		return false, err
	}
	for i, tri := range mesh.Triangles {
		if mesh.Source[i] != face {
			continue
		}
		a, b, c := mesh.Vertices[tri[0]], mesh.Vertices[tri[1]], mesh.Vertices[tri[2]]
		u, v := across(a)
		if proof.OrientSign(a, b, c, p.BorePoint(p.Box[p.BoreAxis][1-side], u, v)) >= 0 {
			return false, nil
		}
	}
	return true, ctx.Err()
}
