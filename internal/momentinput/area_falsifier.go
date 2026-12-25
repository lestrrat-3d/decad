package momentinput

import (
	"context"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
)

// FalsifyRecordedArea is evaluator-design §1's one live-profile read: the
// recorded region's closed-form area is compared against sketch's own Area
// answer, and a LARGE mismatch rejects the call — the record and the profile
// disagree, which is a bug somewhere. A small residual proves nothing and
// admits nothing; the check can only reject, the same one-sided shape as the
// seam's range falsifier.
//
// It returns the record's own area integral it compared, never sketch's
// answer, so a caller that needs the record's area (Loft's chord target,
// agent-docs/loft-gear-bounds-design.md §5) reads it here instead of integrating
// the record a second time.
func (profile Profile) FalsifyRecordedArea(sketchArea float64, work *freeform.FreeformWork) (float64, error) {
	ig, err := profile.EvaluatorIntegrals(freeform.MomentAreaOrder, work)
	if err != nil {
		return 0, err
	}
	return compareRecordedArea(ig.Area, sketchArea)
}

// FalsifyRecordedAreaKeeping is FalsifyRecordedArea for a caller that builds from the same record next. It polls ctx, and
// a canceled ctx returns ctx.Err() unchanged. It integrates once, to the order the build reads, and returns the record's
// walks with that integration for the build to reuse (ProfileWalks.EvaluatorIntegralsUncheckedContext). The area, its
// comparison and every refusal are those of FalsifyRecordedArea: only an area that overflows is refused here, never a
// higher moment, which the build does not refuse either. The walks are nil for a record they cannot be kept for, and the
// build then integrates again.
func (profile Profile) FalsifyRecordedAreaKeeping(ctx context.Context, sketchArea float64,
	order freeform.MomentIntegralOrder, work *freeform.FreeformWork) (*ProfileWalks, error) {
	capture := analyticWalkCapture{source: profile}
	defer capture.disable()
	pre, err := validateFieldsWithCapture(ctx.Err, profile, work, &capture)
	if err != nil {
		return nil, err
	}
	if !capture.active() {
		order = freeform.MomentAreaOrder
	}
	ig, err := integrateMomentRecordWithPoll(ctx.Err, pre, order, freeform.MomentAreaOrder, true, false)
	if err != nil {
		return nil, err
	}
	if _, err := compareRecordedArea(ig.Area, sketchArea); err != nil {
		return nil, err
	}
	walks := capture.take(pre.Record)
	if !walks.Reusable(profile) {
		return nil, nil //nolint:nilnil // no walks is an answer: the build resolves its own
	}
	walks.Profile = profile
	return walks.WithIntegrals(ig, order), nil
}

// FalsifyLoftRecordedArea compares the recorded area's own reading against
// sketch's authenticated area. Loft needs only area from the integral.
func (profile Profile) FalsifyLoftRecordedArea(sketchArea float64, work *freeform.FreeformWork) (float64, error) {
	area, err := profile.EvaluatorArea(work)
	if err != nil {
		return 0, err
	}
	return compareRecordedArea(area, sketchArea)
}

// compareRecordedArea rejects a recorded area that differs from sketch's by
// more than 1e-9 of the larger of 1 and sketch's magnitude, and returns the
// recorded area otherwise.
func compareRecordedArea(recorded, sketchArea float64) (float64, error) {
	scale := math.Max(1, math.Abs(sketchArea))
	if math.Abs(recorded-sketchArea) > 1e-9*scale {
		return 0, fmt.Errorf(`%w: the recorded boundary's area %v does not reproduce sketch's %v; report upstream as a bug`,
			decaderr.ErrUnrecordableProfile, recorded, sketchArea)
	}
	return recorded, nil
}
