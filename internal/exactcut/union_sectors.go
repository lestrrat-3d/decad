package exactcut

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proof"
)

// AuditUnionCandidateSectors checks material sides at each emitted union
// facet's centroid against two exact source shells. The caller must
// authenticate and audit all three shells as embedded oriented solids and
// prove source boundaries do not cross a facet interior. This does not check
// for omitted source cells or establish equality of the occupied sets.
func AuditUnionCandidateSectors(ctx context.Context, sources [2]Shell, candidate *Candidate) error {
	if ctx == nil || candidate == nil || len(candidate.Triangles) == 0 || len(candidate.Triangles) > 500000 {
		return fmt.Errorf("%w: invalid union sector audit", decaderr.ErrUnsupported)
	}
	var classifiers [2]*PointClassifier
	for side := range 2 {
		var err error
		classifiers[side], err = NewPointClassifier(ctx, sources[side])
		if err != nil {
			return err
		}
	}
	for _, tri := range candidate.Triangles {
		if err := ctx.Err(); err != nil {
			return err
		}
		var points [3]proof.Xpt
		for i, id := range tri {
			if id < 0 || id >= len(candidate.Vertices) || !validSectorPoint(candidate.Vertices[id]) {
				return fmt.Errorf("%w: invalid union facet vertex", decaderr.ErrUnsupported)
			}
			points[i] = candidate.Vertices[id]
		}
		normal := proof.Xcross(proof.Xsub(points[1], points[0]), proof.Xsub(points[2], points[0]))
		n := [3]*big.Int{normal.X, normal.Y, normal.Z}
		axis := 0
		for axis < 3 && n[axis].Sign() == 0 {
			axis++
		}
		if axis == 3 {
			return fmt.Errorf("%w: degenerate union facet", decaderr.ErrUnsupported)
		}
		var coords [3]*big.Rat
		for j := range 3 {
			coords[j] = new(big.Rat)
			for _, p := range points {
				x := [3]*big.Int{p.X, p.Y, p.Z}
				coords[j].Add(coords[j], new(big.Rat).SetFrac(x[j], p.W))
			}
			coords[j].Quo(coords[j], big.NewRat(3, 1))
		}
		point := proof.XptFromRats(coords[0], coords[1], coords[2])
		var step *big.Rat
		for _, classifier := range classifiers {
			delta, err := sectorStep(ctx, classifier.facets, point, axis)
			if err != nil {
				return err
			}
			if step == nil || delta.Cmp(step) < 0 {
				step = delta
			}
		}
		for _, direction := range []int{-1, 1} {
			q := [3]*big.Rat{new(big.Rat).Set(coords[0]), new(big.Rat).Set(coords[1]), new(big.Rat).Set(coords[2])}
			delta := new(big.Rat).Set(step)
			if direction*n[axis].Sign() < 0 {
				delta.Neg(delta)
			}
			q[axis].Add(q[axis], delta)
			sample := proof.XptFromRats(q[0], q[1], q[2])
			material := false
			for _, classifier := range classifiers {
				inside, boundary, err := classifier.Classify(ctx, sample)
				if err != nil {
					return err
				}
				if boundary {
					return fmt.Errorf("%w: union sector on source boundary", decaderr.ErrUnsupported)
				}
				material = material || inside
			}
			if material != (direction < 0) {
				return fmt.Errorf("%w: union facet has wrong material side", decaderr.ErrUnsupported)
			}
		}
	}
	return ctx.Err()
}
