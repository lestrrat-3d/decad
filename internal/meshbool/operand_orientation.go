package meshbool

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/tessellation"
)

// RequireOutwardOperand refuses bm, operand number operand of op, with ErrUnsupported when its mesh does not enclose a
// positive signed volume. The classification takes each facet's normal to leave its operand (ClassifyRegion reads the
// direction of the partner facet), and neither the stitch nor the result audit sees a mesh that faces inward: with every
// facet cut it can build a closed, positive and wrong body. It reads the sign of the whole mesh only, so one inward
// shell among several is left to topobuild.RequireShellWinding. Its only other error is that of ctx. It reads every
// facet, so a caller on a work meter charges them first.
func RequireOutwardOperand(ctx context.Context, op OperationKind, operand int, bm *BoolMesh) error {
	ok, err := facesOutward(ctx, bm)
	if err != nil || ok {
		return err
	}
	return fmt.Errorf(`%w: %s's %s does not enclose a positive volume, so its facets cannot be taken to face outward`,
		decaderr.ErrUnsupported, op, operandRole(op, operand))
}

// facesOutward reports that m encloses a positive signed volume. Its only error is that of ctx.
func facesOutward(ctx context.Context, m *BoolMesh) (bool, error) {
	if len(m.Verts) == 0 {
		return false, ctx.Err()
	}
	sign, err := tessellation.OrientationSignContext(ctx, m.Verts, m.Tris, m.Verts[0])
	if err != nil {
		return false, err
	}
	return sign > 0, nil
}
