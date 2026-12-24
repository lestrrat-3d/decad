package facetedrecord

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// BindMeshPlaneSlabs uses the exact coplanarity already established by
// meshplane.Groups. The source and the tag share the first corner. Therefore
// every point of this group is within diameter times the sine of the angle
// between planes of the tag. Trimming that face can only remove points.
func BindMeshPlaneSlabs(ctx context.Context, body *topo.Body) error {
	payload, ok := body.Payload.(Payload)
	if !ok || payload.MeshBound != 0 {
		return nil
	}
	faces := topobuild.Faces(body)
	slabs := make([]*topo.MeshPlaneSlab, len(payload.Groups))
	for i, tri := range payload.Tris {
		if err := ctx.Err(); err != nil {
			return err
		}
		id := payload.Src[i]
		if payload.Groups[id].Retained || !payload.Groups[id].Planar {
			continue
		}
		if slabs[id] == nil {
			slabs[id] = topo.NewMeshPlaneSlab(payload.Verts[tri[0]], payload.Verts[tri[1]], payload.Verts[tri[2]], payload.DPair)
		}
		faces[payload.FaceOf[i]].SetMeshPlaneSlab(slabs[id])
	}
	return nil
}
