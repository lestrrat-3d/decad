package verifyrun

import (
	"context"
	"errors"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/booleaneval"
	"github.com/lestrrat-3d/decad/internal/boundaryaudit"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/clearance/pairkernel"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/loftcylinder"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/verifiedmesh"
	"github.com/lestrrat-3d/r3"
)

// maxPlacedSourceDepth bounds how many shared placement steps one pair walks back through.
const maxPlacedSourceDepth = 8

// placedSourcesSeparated proves the interiors of a and b disjoint from their placement sources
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
	sa, sb, err := sharedPlacementSources(ctx, alloc, a, b)
	if err != nil || sa == nil || sb == nil {
		return false, err
	}
	return sourceInteriorsDisjoint(ctx, alloc, sa, sb, meshes, mesher, depth-1)
}

// sharedPlacementSources returns two bodies whose images under one exactly invertible map are a and b, or nils.
// Two faceted bodies share their last delta. An exact body is its record under its held placement, so two of them
// share that placement, and one shares it with a faceted body whose recorded deltas multiply to it exactly.
func sharedPlacementSources(ctx context.Context, alloc topo.Alloc, a, b *topo.Body) (*topo.Body, *topo.Body, error) {
	xa, exactA := exactPlacement(a)
	xb, exactB := exactPlacement(b)
	switch {
	case exactA && exactB:
		if xa != xb || !exactlyInvertible(xa) {
			return nil, nil, nil
		}
		sa, err := unplacedRecord(ctx, alloc, a)
		if err != nil || sa == nil {
			return nil, nil, err
		}
		sb, err := unplacedRecord(ctx, alloc, b)
		return sa, sb, err
	case exactB:
		sb, sa, err := sharedPlacementSources(ctx, alloc, b, a)
		return sa, sb, err
	case exactA:
		sb := sourceUnderMotion(b, xa)
		if sb == nil || !exactlyInvertible(xa) {
			return nil, nil, nil
		}
		sa, err := unplacedRecord(ctx, alloc, a)
		return sa, sb, err
	}
	ra, rb := placementSourceOf(a), placementSourceOf(b)
	if ra == nil || rb == nil || ra.Delta != rb.Delta || !exactlyInvertible(ra.Delta) {
		return nil, nil, nil
	}
	return ra.Body, rb.Body, nil
}

// exactPlacement is the placement an exact body holds: its true solid is its record under exactly that map, since
// Placed keeps the record and rebuilds under the composed placement. The identity leaves nothing to undo.
func exactPlacement(b *topo.Body) (r3.Transform, bool) {
	if b == nil || !ordinaryRecord(b.Payload) {
		return r3.Transform{}, false
	}
	x := b.Payload.Transform()
	return x, x != r3.Identity()
}

// ordinaryRecord reports whether p is a prism, stacked prism or brep whose whole geometry is local to its record. A
// blend, shell, inset or rounded section derives part of its geometry or its allowance under the placement, so
// none of those is taken.
func ordinaryRecord(p topo.Payload) bool {
	switch p := p.(type) {
	case prismrecord.Payload:
		return !p.SurfaceResult && !p.InsetBlend && p.BlendKind == "" && len(p.BlendSegs) == 0 && p.Rounded == nil &&
			!prismrecord.HasInset(p)
	case stackedrecord.Payload:
		return !p.ClosedShell && p.RepeatInsetLocal == 0 && p.Rounded == nil
	case breprecord.Payload:
		return !p.InsetRim && len(p.LoopBands) == 0 && len(p.Junctions) == 0 && p.BossShell == nil && p.PocketShell == nil &&
			!slices.ContainsFunc(p.Faces, func(f breprecord.Face) bool {
				return f.InsetWall || f.Blend != "" || f.Rounded != nil
			})
	}
	return false
}

// unplacedRecord builds an exact body's record at the identity, with ids from ctx's transient source, so the document's
// counters stay as they were. It is nil when the build refuses.
func unplacedRecord(ctx context.Context, alloc topo.Alloc, b *topo.Body) (*topo.Body, error) {
	out, err := b.Payload.Placed(ctx, topo.Env{Doc: b.Doc, Ref: b.Origin.Producer, Alloc: alloc}, r3.Identity())
	if err != nil {
		if errors.Is(err, decaderr.ErrUnsupported) || errors.Is(err, decaderr.ErrDegenerate) {
			return nil, ctx.Err()
		}
		return nil, err
	}
	return out, nil
}

// sourceUnderMotion walks a faceted body's placement sources back to the one whose recorded deltas, multiplied in
// exact rationals, are motion. It is nil when no recorded step reaches motion.
func sourceUnderMotion(b *topo.Body, motion r3.Transform) *topo.Body {
	want, product := loftcylinder.AffineOf(motion), loftcylinder.AffineOf(r3.Identity())
	for range maxPlacedSourceDepth {
		rec := placementSourceOf(b)
		if rec == nil {
			return nil
		}
		product = loftcylinder.AffineOf(rec.Delta).Then(product)
		if product.Equals(want) {
			return rec.Body
		}
		b = rec.Body
	}
	return nil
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
	if errors.Is(err, decaderr.ErrBooleanFailed) {
		// An overlap thinner than the mesh Boolean resolves fails its audit. That proves nothing about the placed
		// pair, which Verify still measures itself.
		return false, ctx.Err()
	}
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
