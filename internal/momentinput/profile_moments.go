package momentinput

import (
	"context"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// WithIntegrals returns a new walk-cache snapshot that also owns this
// successful plane-local integration. pw must not be nil. The caller supplies
// the result it just computed for pw.Profile at order.
// Existing snapshots and their immutable walks are never changed.
func (pw *ProfileWalks) WithIntegrals(ig Integrals, order freeform.MomentIntegralOrder) *ProfileWalks {
	out := *pw
	ig = cloneProfileIntegrals(ig)
	out.integrals, out.integralOrder = &ig, order
	out.integralProfile = Profile{Outer: sectionrecord.CloneLoopRecord(pw.Profile.Outer)}
	if pw.Profile.Holes != nil {
		out.integralProfile.Holes = make([]LoopRecord, len(pw.Profile.Holes))
		for i, hole := range pw.Profile.Holes {
			out.integralProfile.Holes[i] = sectionrecord.CloneLoopRecord(hole)
		}
	}
	return &out
}

// Kept is WithIntegrals for a set a payload holds on to: Profile is the set's own snapshot of the record too, so an
// edit through a slice the source record shares cannot make the walks match a record they were not resolved from.
func (pw *ProfileWalks) Kept(ig Integrals, order freeform.MomentIntegralOrder) *ProfileWalks {
	out := pw.WithIntegrals(ig, order)
	out.Profile = out.integralProfile
	return out
}

// EvaluatorIntegralsUncheckedContext reads a bit-identical record's integration
// where pw keeps one to the same order, and integrates the profile otherwise.
// Where resolving the record's walks charged nothing, which only a record of
// lines, arcs and circles does, a kept integration is read at once: its record
// passed the field validation when it was integrated, and validating it again
// charges nothing. Otherwise the original field validation and work charges
// come first. A nil pw keeps none. The cache owns a separate record snapshot so
// aliased source edits cannot change its key. Returned rationals are owned. See
// agent-docs/evaluator-design.md §8.
func (pw *ProfileWalks) EvaluatorIntegralsUncheckedContext(ctx context.Context, profile Profile,
	order freeform.MomentIntegralOrder, work *freeform.FreeformWork) (Integrals, error) {
	// Deciding whether the kept integrals are this profile's compares it segment by segment, so a canceled context is
	// refused before that, and again before they are copied.
	if pw != nil && pw.integrals != nil {
		if err := ctx.Err(); err != nil {
			return Integrals{}, err
		}
	}
	kept := pw != nil && pw.integrals != nil && pw.integralOrder == order && pw.Reusable(profile) &&
		sectionrecord.IdenticalRecord(pw.integralProfile, profile)
	var pre FieldPreflight
	if !kept || pw.Spent != 0 || pw.ReconstructionSpent != 0 {
		var err error
		if pre, err = ValidateFieldsWithPoll(ctx.Err, profile, work); err != nil {
			return Integrals{}, err
		}
	}
	if !kept {
		return integrateMomentRecordUncheckedContext(ctx, pre, order)
	}
	if err := ctx.Err(); err != nil {
		return Integrals{}, err
	}
	return cloneProfileIntegrals(*pw.integrals), nil
}

func cloneProfileIntegrals(ig Integrals) Integrals {
	fields := [6]**big.Rat{&ig.Exact.Area, &ig.Exact.Mu, &ig.Exact.Mv, &ig.Exact.Muu, &ig.Exact.Muv, &ig.Exact.Mvv}
	for _, field := range fields {
		if *field != nil {
			*field = new(big.Rat).Set(*field)
		}
	}
	for i := range ig.Third {
		if ig.Third[i].Lo != nil {
			ig.Third[i].Lo = new(big.Rat).Set(ig.Third[i].Lo)
		}
		if ig.Third[i].Hi != nil {
			ig.Third[i].Hi = new(big.Rat).Set(ig.Third[i].Hi)
		}
	}
	return ig
}
