package decad

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/booleaneval"
	"github.com/lestrrat-3d/decad/internal/booloperand"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/units"
)

// stackedScaleSource takes a solid stack. Its own tessellator proves the
// recorded sections and their occupied volume. A line-only stack with no
// displacement is held at one coarse chord, with its facets audited for contact
// here. Any other is held like a BRep with round walls (roundScaleSource).
func stackedScaleSource(ctx context.Context, b *Body, source stackedPrismPayload) (facetedPayload, error) {
	if b.Kind() != BodySolid || !b.IsSolid() || !source.Xform.IsValid() || len(source.Slabs) == 0 {
		return facetedPayload{}, fmt.Errorf("%w: scale needs a solid stack", ErrUnsupported)
	}
	budget := proofbound.NewWorkBudget(ctx)
	straight, err := source.StraightAndExact(budget)
	if err != nil {
		return facetedPayload{}, err
	}
	if straight {
		return certifiedLineStackScaleSource(ctx, b)
	}
	return roundScaleSource(ctx, b, budget)
}

// brepScaleSource takes a solid BRep that breprecord.Payload.ScaleSource
// admits. A line-only stack with no displacement is held at one coarse chord.
// Any other takes roundScaleSource. A transformed source is accepted through its
// own certified mesh, which already includes placement error.
func brepScaleSource(ctx context.Context, b *Body, source brepPayload) (facetedPayload, error) {
	if b.Kind() != BodySolid || !b.IsSolid() {
		return facetedPayload{}, fmt.Errorf("%w: scale needs a solid BRep", ErrUnsupported)
	}
	budget := proofbound.NewWorkBudget(ctx)
	straight, err := source.ScaleSource(budget)
	if err != nil {
		return facetedPayload{}, err
	}
	if straight {
		return certifiedLineStackScaleSource(ctx, b)
	}
	return roundScaleSource(ctx, b, budget)
}

// roundScaleSource holds a BRep or a stack with a round wall or a displacement
// at brepScaleChord: its VerifyAll mesh charges the displacement and the chords
// in each face bound. That source carries no contact audit, so
// facetedrecord.ScaleImage leaves the crossing audit of its held mesh to Verify.
func roundScaleSource(ctx context.Context, b *Body, budget *proofbound.WorkBudget) (facetedPayload, error) {
	chord, err := brepScaleChord(budget, b)
	if err != nil {
		return facetedPayload{}, err
	}
	mesh, err := tessellateContext(ctx, b.operand(), units.Millimeters(chord), VerifyAll)
	if err != nil {
		return facetedPayload{}, err
	}
	fp, err := meshScaleSource(ctx, b, mesh)
	if err != nil {
		return facetedPayload{}, err
	}
	// The held mesh is one a Boolean could keep, so each face carries the tag a Boolean would copy from it, curved ones too
	// (agent-docs/faceted-source-retention-design.md §3). A face without such a tag keeps its scale group.
	groups, err := booleaneval.FaceGroups(ctx, bodyNode(b), &mesh.n)
	if err != nil {
		return facetedPayload{}, err
	}
	for i, group := range groups {
		if group.Surface != nil {
			fp.Groups[i] = group
		}
	}
	if fp, err = facetedrecord.SplitFlat(ctx, budget, fp); err != nil {
		return facetedPayload{}, err
	}
	fp.SimilaritySource, fp.ContactAudited = false, false
	fp.FaceOf = fp.Src // certifiedScaleSource makes one group of each face, in face order; neither slice is written
	return fp, nil
}

// brepScaleChordShare is the part of the chord a Boolean of the body with
// itself would use that a scale source is held at. A later scale or placement
// cannot refine the held mesh. The volume and centroid come from the source
// (heldmass.ScaledFrom) and a later Boolean charges the chords near its cut
// alone, so the share serves the area and the wall readings.
const brepScaleChordShare = 4

// brepScaleChord is the chord b is meshed at to be scaled.
func brepScaleChord(budget *proofbound.WorkBudget, b *Body) (float64, error) {
	share, err := booloperand.ChordShareWithin(budget, bodyNode(b))
	if err != nil {
		return 0, err
	}
	tol, _, ok := meshbool.PairChordFrom(share, share)
	if !ok {
		return 0, fmt.Errorf("%w: the body has no extent to chord", ErrUnsupported)
	}
	chord := max(tol/brepScaleChordShare, share.Floor)
	if !(chord > 0) || proofbound.IsNonFinite(chord) {
		return 0, fmt.Errorf("%w: the body leaves no representable chord", ErrUnsupported)
	}
	return chord, nil
}

func certifiedLineStackScaleSource(ctx context.Context, b *Body) (facetedPayload, error) {
	fp, err := certifiedScaleSource(ctx, b, 0.1)
	if err != nil {
		return facetedPayload{}, err
	}
	// A stack/BRep's structural audit proves its analytic boundary; the held
	// facet pairs are audited too.
	if err := auditHeldScaleContact(ctx, fp); err != nil {
		return facetedPayload{}, err
	}
	return fp, nil
}
