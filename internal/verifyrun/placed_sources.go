package verifyrun

import (
	"context"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/booleaneval"
	"github.com/lestrrat-3d/decad/internal/boundaryaudit"
	"github.com/lestrrat-3d/decad/internal/clearance/pairkernel"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/verifiedmesh"
	"github.com/lestrrat-3d/r3"
)

// maxPlacedSourceDepth bounds how many shared placement steps one pair walks back through.
const maxPlacedSourceDepth = 8

// placedSourcesSeparated proves the interiors of a and b disjoint from their immediate placement sources
// (agent-docs/interference-design.md §3.2). Each placed faceted body's true solid is the exact reading of the
// float delta it applied to its source's true solid. When both bodies applied bit-identical deltas they are images
// of their sources under one invertible affine map D, and D(A) ∩ D(B) = D(A ∩ B) maps interiors to interiors, so
// disjoint source interiors prove disjoint placed interiors. It only moves the question to the sources: a false
// return proves nothing, and it never reports a gap or a contact.
func placedSourcesSeparated(ctx context.Context, alloc topo.Alloc, a, b *topo.Body, meshes booleaneval.OperandMesher,
	mesher verifiedmesh.Mesher) (bool, error) {
	return placedSourcesSeparatedAt(ctx, alloc, a, b, meshes, mesher, maxPlacedSourceDepth)
}

func placedSourcesSeparatedAt(ctx context.Context, alloc topo.Alloc, a, b *topo.Body,
	meshes booleaneval.OperandMesher, mesher verifiedmesh.Mesher, depth int) (bool, error) {
	if depth <= 0 {
		return false, nil
	}
	ra, rb := placementSourceOf(a), placementSourceOf(b)
	if ra == nil || rb == nil || ra.Delta != rb.Delta || !exactlyInvertible(ra.Delta) {
		return false, nil
	}
	return sourceInteriorsDisjoint(ctx, alloc, ra.Body, rb.Body, meshes, mesher, depth-1)
}

func placementSourceOf(b *topo.Body) *facetedrecord.PlacementSource {
	if b == nil {
		return nil
	}
	fp, ok := b.Payload.(facetedrecord.Payload)
	if !ok {
		return nil
	}
	return fp.PlacementSourceRecord()
}

// sourceInteriorsDisjoint runs the read-only steps of Verify's pair walk that prove disjoint interiors: the pair
// kernel, the exact planar relation, a further shared placement, and an unshifted empty read-only Intersect.
func sourceInteriorsDisjoint(ctx context.Context, alloc topo.Alloc, a, b *topo.Body,
	meshes booleaneval.OperandMesher, mesher verifiedmesh.Mesher, depth int) (bool, error) {
	if a == nil || b == nil || a == b || a.Doc == nil || a.Doc != b.Doc {
		return false, nil
	}
	res, fast := pairkernel.AxisBoxes(a, b)
	if !fast {
		var err error
		res, err = pairkernel.Pair(ctx, a, b, false, nil)
		if err != nil {
			return false, err
		}
	}
	if res.Verdict == boundaryaudit.PairUndecided {
		planar, ok, err := PlanarPairVerdict(ctx, mesher, a, b, false)
		if err != nil {
			return false, err
		}
		if ok {
			res = planar
		}
	}
	switch res.Verdict {
	case boundaryaudit.PairDisjoint, boundaryaudit.PairTouching:
		return true, nil
	case boundaryaudit.PairUndecided:
	default:
		return false, nil
	}
	separated, err := placedSourcesSeparatedAt(ctx, alloc, a, b, meshes, mesher, depth)
	if err != nil || separated {
		return separated, err
	}
	_, outcome, err := MeasuredInterference(ctx, alloc, a, b, res, meshes)
	if err != nil {
		return false, err
	}
	return outcome == boundaryaudit.InterferenceProvenDisjoint, nil
}

// exactlyInvertible reports whether t's linear part, read as exact rationals, has a nonzero determinant.
func exactlyInvertible(t r3.Transform) bool {
	if !t.IsValid() {
		return false
	}
	basis := t.Basis()
	var m [3][3]*big.Rat
	for j, col := range [3]r3.Vec{basis.EX, basis.EY, basis.EZ} {
		for i, x := range [3]float64{col.X, col.Y, col.Z} {
			m[i][j] = new(big.Rat).SetFloat64(x)
			if m[i][j] == nil {
				return false
			}
		}
	}
	minor := func(r0, r1, c0, c1 int) *big.Rat {
		p := new(big.Rat).Mul(m[r0][c0], m[r1][c1])
		return p.Sub(p, new(big.Rat).Mul(m[r0][c1], m[r1][c0]))
	}
	det := new(big.Rat).Mul(m[0][0], minor(1, 2, 1, 2))
	det.Sub(det, new(big.Rat).Mul(m[0][1], minor(1, 2, 0, 2)))
	det.Add(det, new(big.Rat).Mul(m[0][2], minor(1, 2, 0, 1)))
	return det.Sign() != 0
}
