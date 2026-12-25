package decad

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/booloperand"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// stackedScaleSource converts only exact line-section stacks. The stack's
// own tessellator proves the recorded sections and their occupied volume;
// the additional facet audit proves the held mesh is embedded before its
// positive similarity reuses that mesh.
func stackedScaleSource(ctx context.Context, b *Body, source stackedPrismPayload) (facetedPayload, error) {
	if b.Kind() != BodySolid || !b.IsSolid() || !source.Xform.IsValid() ||
		source.SectionDelta != 0 || len(source.Slabs) == 0 {
		return facetedPayload{}, fmt.Errorf("%w: scale needs an exact line-section solid stack", ErrUnsupported)
	}
	for _, slab := range source.Slabs {
		if slab.Z0Delta != 0 || slab.Z1Delta != 0 {
			return facetedPayload{}, fmt.Errorf("%w: a stack level carries displacement", ErrUnsupported)
		}
		for _, region := range slab.Regions {
			if !region.AllLines() {
				return facetedPayload{}, fmt.Errorf("%w: a stack section is not line-only", ErrUnsupported)
			}
		}
	}
	for _, boundary := range source.Interfaces {
		for _, exposed := range append(append([]profileRecord(nil), boundary.LowerExposed...), boundary.UpperExposed...) {
			if !exposed.AllLines() {
				return facetedPayload{}, fmt.Errorf("%w: a stack interface is not line-only", ErrUnsupported)
			}
		}
	}
	return certifiedLineStackScaleSource(ctx, b)
}

// brepScaleSource takes a solid BRep that breprecord.Payload.ScaleSource
// admits. A line-only stack with no displacement is held at one coarse chord.
// Any other, with a round wall or a displaced corner, is held at
// brepScaleChord: its VerifyAll mesh charges the displacement and the chords in
// each face bound. That source carries no contact audit, so
// facetedrecord.ScaleImage leaves the crossing audit of its held mesh to Verify.
// A transformed source is accepted through its own certified mesh, which
// already includes placement error.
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
	chord, err := brepScaleChord(budget, b)
	if err != nil {
		return facetedPayload{}, err
	}
	fp, err := certifiedScaleSource(ctx, b, chord)
	if err != nil {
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
