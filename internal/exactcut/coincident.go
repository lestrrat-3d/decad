package exactcut

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proof"
)

// CoincidentCutKeeps reports whether a coincident cell supplies the oriented
// boundary of A minus B. Side zero is the stock and side one the tool. The
// caller must establish outward shell orientations, the complete covering
// list, cell coverage, and the incident sectors before accepting the result.
// Coplanar cells are emitted only from the stock to avoid duplicate patches.
func CoincidentCutKeeps(ctx context.Context, side int, own [3]proof.Xpt, covering [][3]proof.Xpt) (bool, error) {
	if ctx == nil || side < 0 || side > 1 || len(covering) == 0 {
		return false, fmt.Errorf("%w: invalid coincident cell", decaderr.ErrUnsupported)
	}
	valid := func(p proof.Xpt) bool {
		return p.X != nil && p.Y != nil && p.Z != nil && p.W != nil && p.W.Sign() > 0 &&
			p.X.BitLen() <= 4096 && p.Y.BitLen() <= 4096 && p.Z.BitLen() <= 4096 && p.W.BitLen() <= 4096
	}
	for _, p := range own {
		if !valid(p) {
			return false, fmt.Errorf("%w: invalid coincident triangle", decaderr.ErrUnsupported)
		}
	}
	n := proof.Xcross(proof.Xsub(own[1], own[0]), proof.Xsub(own[2], own[0]))
	if n.X.Sign() == 0 && n.Y.Sign() == 0 && n.Z.Sign() == 0 {
		return false, fmt.Errorf("%w: degenerate coincident triangle", decaderr.ErrUnsupported)
	}
	orientation := 0
	for _, tri := range covering {
		if err := ctx.Err(); err != nil {
			return false, err
		}
		for _, p := range tri {
			if !valid(p) || proof.XdotDiffSign(n, p, own[0]) != 0 {
				return false, fmt.Errorf("%w: noncoplanar covering triangle", decaderr.ErrUnsupported)
			}
		}
		other := proof.Xcross(proof.Xsub(tri[1], tri[0]), proof.Xsub(tri[2], tri[0]))
		sign := proof.XdotSign(n, other)
		if sign == 0 || orientation != 0 && sign != orientation {
			return false, fmt.Errorf("%w: ambiguous coincident orientation", decaderr.ErrUnsupported)
		}
		orientation = sign
	}
	if err := ctx.Err(); err != nil {
		return false, err
	}
	return side == 0 && orientation < 0, nil
}
