package facetproof

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/exactrotation"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// PlaceRotatedMesh rounds the affine approximation d of rotation and charges
// each vertex's displacement from the image that rotation denotes.
func PlaceRotatedMesh(ctx context.Context, budget *proofbound.WorkBudget, verts []r3.Vec, tris [][3]int,
	beta []float64, vol, area float64, d r3.Transform, rotation *exactrotation.Rotation) (PlacedMesh, error) {
	linearGap, translationGap, ok := rotation.Gap(d)
	if !ok {
		return PlacedMesh{}, fmt.Errorf("%w: the exact rotation has no finite gap to the float placement", decaderr.ErrUnsupported)
	}
	return PlaceMeshDenoting(ctx, budget, verts, tris, beta, vol, area, d, linearGap, translationGap)
}
