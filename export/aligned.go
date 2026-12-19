package export

import (
	"context"
	"io"

	"github.com/lestrrat-3d/decad"
	"github.com/lestrrat-3d/decad/internal/prismtess"
	"github.com/lestrrat-3d/units"
)

// STLAlignedCircles writes a verified native prism, optionally matching
// reversed circular hole stations to a forward circle. It returns true only
// after writing the complete alternative. A matching cache hit or missing
// geometric proof writes the ordinary VerifyAll mesh and returns false.
// Deferred placements and unsupported history return an error before writing.
// A writer failure can leave a prefix. No write is retried.
func STLAlignedCircles(ctx context.Context, w io.Writer, body *decad.Body, tol units.Value) (bool, error) {
	if ctx == nil || w == nil {
		return false, decad.ErrDegenerate
	}
	var result prismtess.STLResult
	if err := prismtess.PrepareAlignedSTL(ctx, body, tol, &result); err != nil {
		return false, err
	}
	if err := ctx.Err(); err != nil {
		return false, err
	}
	if err := writeSTL(ctx, w, result.Mesh); err != nil {
		return false, err
	}
	return result.Aligned, nil
}
