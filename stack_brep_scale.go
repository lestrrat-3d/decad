package decad

import (
	"context"
	"errors"
	"fmt"
	"math"
	"slices"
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

// brepScaleSource takes a solid BRep with no blend face and no loop or shell
// band. A line-only stack with no displacement is held at one coarse chord. Any
// other, with a round wall or a displaced corner, is held at the finest chord
// that fits: its VerifyAll mesh charges the displacement and the chords in each
// face bound, and its facet pairs are audited like a stack's. A transformed
// source is accepted through its own certified mesh, which already includes
// placement error.
func brepScaleSource(ctx context.Context, b *Body, source brepPayload, factor float64) (facetedPayload, error) {
	if b.Kind() != BodySolid || !b.IsSolid() || !source.Xform.IsValid() || len(source.Faces) == 0 ||
		len(source.LoopBands) != 0 || source.BossShell != nil || source.PocketShell != nil {
		return facetedPayload{}, fmt.Errorf("%w: scale needs a solid BRep with no loop or shell band", ErrUnsupported)
	}
	for _, face := range source.Faces {
		if face.Blend != "" {
			return facetedPayload{}, fmt.Errorf("%w: scale needs a BRep with no blend face", ErrUnsupported)
		}
	}
	if lineOnlyStack(source) {
		return certifiedLineStackScaleSource(ctx, b)
	}
	var last error
	for _, chord := range [...]float64{0.001, 0.002, 0.005, 0.01, 0.015, 0.02, 0.03, 0.05} {
		fp, err := certifiedScaleSource(ctx, b, math.Nextafter(chord/math.Max(1, factor), 0))
		if err == nil {
			err = auditHeldScaleContact(ctx, fp)
		}
		if err == nil {
			return fp, nil
		}
		if last = err; !errors.Is(err, ErrUnsupported) {
			break
		}
	}
	return facetedPayload{}, last
}

// lineOnlyStack reports whether source is A1's recorded stack with straight
// walls alone and no displacement anywhere.
func lineOnlyStack(source brepPayload) bool {
	if source.Stack == nil || source.Stack.Delta != 0 || len(source.Stack.Slabs) == 0 {
		return false
	}
	for _, slab := range source.Stack.Slabs {
		if slab.Z0Delta != 0 || slab.Z1Delta != 0 ||
			slices.ContainsFunc(slab.Regions, func(r profileRecord) bool { return !r.AllLines() }) {
			return false
		}
	}
	for _, face := range source.Faces {
		if face.Delta != 0 || face.Z0Delta != 0 || face.Z1Delta != 0 {
			return false
		}
		if face.Planar() {
			if !face.Region.AllLines() {
				return false
			}
		} else if _, ok := face.Wall.(lineSeg); !ok {
			return false
		}
		moved := func(split brepSplit) bool { return split.ZDelta != 0 }
		if slices.ContainsFunc(face.Side0, moved) || slices.ContainsFunc(face.Side1, moved) {
			return false
		}
	}
	return true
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
