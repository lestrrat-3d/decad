package exactcut

import (
	"context"
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/r3"
)

// PointClassifier owns a copied rational triangle shell. Its caller must prove
// the shell is an embedded closed boundary before using its parity as solid
// membership. It does not establish source identity or certify a Cut.
type PointClassifier struct {
	facets []facet
}

// NewPointClassifier copies and validates a shell for exact point queries.
func NewPointClassifier(ctx context.Context, shell Shell) (*PointClassifier, error) {
	if ctx == nil {
		return nil, fmt.Errorf("%w: nil context", decaderr.ErrUnsupported)
	}
	copied, err := copyShell(ctx, shell)
	if err != nil {
		return nil, err
	}
	facets, err := prepare(ctx, copied)
	if err != nil {
		return nil, err
	}
	return &PointClassifier{facets: facets}, ctx.Err()
}

// Classify returns crossing parity and boundary membership. A ray that meets
// an edge or lies in a facet plane is discarded. If all directions are
// ambiguous, the query refuses rather than guessing.
func (c *PointClassifier) Classify(ctx context.Context, p proof.Xpt) (bool, bool, error) {
	if c == nil || ctx == nil || p.X == nil || p.Y == nil || p.Z == nil || p.W == nil || p.W.Sign() <= 0 {
		return false, false, fmt.Errorf("%w: invalid point classification", decaderr.ErrUnsupported)
	}
	for _, n := range []*big.Int{p.X, p.Y, p.Z, p.W} {
		if n.BitLen() > 4096 {
			return false, false, fmt.Errorf("%w: point coordinate width", decaderr.ErrUnsupported)
		}
	}
	for k := 1; k <= 32; k++ {
		d := r3.NewVec(1, float64(k), float64(k*k+1))
		inside, boundary, ambiguous, err := c.ray(ctx, p, d)
		if err != nil || boundary {
			return false, boundary, err
		}
		if !ambiguous {
			return inside, false, nil
		}
	}
	return false, false, fmt.Errorf("%w: every exact parity ray is ambiguous", decaderr.ErrUnsupported)
}

func (c *PointClassifier) ray(ctx context.Context, p proof.Xpt, direction r3.Vec) (bool, bool, bool, error) {
	d := proof.XptOf(direction)
	x, y, z := proof.XhpRat(proof.Xhp(p))
	q := proof.XptFromRats(new(big.Rat).Add(x, proof.FloatRat(direction.X)),
		new(big.Rat).Add(y, proof.FloatRat(direction.Y)), new(big.Rat).Add(z, proof.FloatRat(direction.Z)))
	approx := p.Vec()
	lower := [3]float64{math.Nextafter(approx.X, math.Inf(-1)), math.Nextafter(approx.Y, math.Inf(-1)), math.Nextafter(approx.Z, math.Inf(-1))}
	crossings := 0
	for i, f := range c.facets {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return false, false, false, err
			}
		}
		// Every chosen direction is positive. Outward boxes therefore exclude
		// facets wholly behind the query on any axis, even for rational points.
		if lower[0] > f.hi[0] || lower[1] > f.hi[1] || lower[2] > f.hi[2] {
			continue
		}
		den := proof.XdotRat(f.n, d)
		num := proof.XdotRat(f.n, proof.Xsub(f.x[0], p))
		if den.Sign() == 0 {
			if num.Sign() != 0 {
				continue
			}
			if meshbool.PointOnTri(p, f.x, f.n) {
				return false, true, false, nil
			}
			return false, false, true, nil
		}
		t := new(big.Rat).Quo(num, den)
		if t.Sign() < 0 {
			continue
		}
		hit := proof.Xlerp(p, q, t.Num(), t.Denom())
		if !meshbool.PointOnTri(hit, f.x, f.n) {
			continue
		}
		if t.Sign() == 0 {
			return false, true, false, nil
		}
		for j := range 3 {
			a, b := f.x[j], f.x[(j+1)%3]
			cross := proof.Xcross(proof.Xsub(b, a), proof.Xsub(hit, a))
			if cross.X.Sign() == 0 && cross.Y.Sign() == 0 && cross.Z.Sign() == 0 {
				return false, false, true, nil
			}
		}
		crossings++
	}
	if err := ctx.Err(); err != nil {
		return false, false, false, err
	}
	return crossings%2 == 1, false, false, nil
}
