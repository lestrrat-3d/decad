package planarband

import (
	"context"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/pair/planar"
	"github.com/lestrrat-3d/decad/internal/planarsnapshot"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	vocab "github.com/lestrrat-3d/decad/report"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// Local is one body's local displacement figures and the query pose that places them. A nil Bounds says the body's
// whole displacement holds everywhere.
type Local struct {
	Bounds *planarsnapshot.LocalBounds
	Pose   r3.Transform
}

// localGap publishes a held separated pair of a static query as Separated where its gap clears the displacements read
// near the other body only (agent-docs/multibody-dynamics-design.md §10.4, "Far patches"). It requires the held gap's
// lower end to exceed each body's whole displacement, and then their local sum. It reports whether it published.
func (p *bandPair) localGap(ctx context.Context, budget *proofbound.WorkBudget, report *contactReport,
	result planar.PlanarResult) (bool, error) {
	if !Static(ctx) || p.locals[0].Bounds == nil && p.locals[1].Bounds == nil {
		return false, nil
	}
	value, bound := proofarith.MustDyOf(result.Gap.ValueMM), proofarith.MustDyOf(result.Gap.BoundMM)
	lower := proofarith.DySubScalar(value, bound)
	if proofarith.DyCmp(lower, p.deltaA) <= 0 || proofarith.DyCmp(lower, p.deltaB) <= 0 {
		return false, nil
	}
	upper := proofarith.DyAdd(value, bound)
	nearA, err := nearDelta(budget, result, p.locals[0], p.deltaA, p.b, p.deltaB, upper)
	if err != nil {
		return false, err
	}
	nearB, err := nearDelta(budget, result, p.locals[1], p.deltaB, p.a, p.deltaA, upper)
	if err != nil {
		return false, err
	}
	delta := proofarith.DyAdd(nearA, nearB)
	if proofarith.DyCmp(lower, delta) <= 0 {
		return false, nil
	}
	published := proofbound.RatFloatUp(new(big.Rat).Add(bound.Rat(), delta.Rat()))
	if !measurement.FiniteValues(published) || result.Gap.ValueMM <= published {
		return false, nil
	}
	report.Relation, report.Reason = vocab.ContactSeparated, vocab.ContactNoReason
	report.Gap = &measurement.Measurement{Value: units.Millimeters(result.Gap.ValueMM),
		Bound: units.Millimeters(published), Exactness: measurement.ExactnessOf(published)}
	return true, nil
}

// nearDelta is a body's displacement over the patches that can reach other: at most whole, its displacement everywhere.
// A patch is far where its segment lies farther than gap + Reach + 2·Bound + deltaOther from other's held boundary.
func nearDelta(budget *proofbound.WorkBudget, result planar.PlanarResult, local Local, whole proofarith.Dyadic,
	other *planar.PlanarSolid, deltaOther, gap proofarith.Dyadic) (proofarith.Dyadic, error) {
	if local.Bounds == nil {
		return whole, nil
	}
	stretch := planarsnapshot.PoseScale(local.Pose)
	near := proofarith.DyMul(local.Bounds.Base, stretch)
	for _, patch := range local.Bounds.Patches {
		if err := budget.Step(); err != nil {
			return whole, err
		}
		bound := proofarith.DyMul(patch.Bound, stretch)
		if proofarith.DyCmp(bound, near) <= 0 {
			continue
		}
		reach := proofarith.DyAdd(proofarith.DyAdd(gap, deltaOther),
			proofarith.DyAdd(proofarith.DyMul(patch.Reach, stretch), proofarith.DyAdd(bound, bound)))
		if result.FacetNear(other, proofarith.DvTransform(local.Pose, patch.A), proofarith.DvTransform(local.Pose, patch.B),
			reach) {
			near = bound
		}
	}
	return proofarith.DyMin(near, whole), nil
}

// farBand is the half-width of a static query's held touch or held gap within the summed displacement d, with far
// patches left out (agent-docs/multibody-dynamics-design.md §10.4, "Bands without far patches"): the larger of
// max(δA, δB) + max(δ'A, δ'B) and gap + δ'A + δ'B, and never more than width. gap is the held gap's upper end, zero at
// a touch.
func (p *bandPair) farBand(ctx context.Context, budget *proofbound.WorkBudget, result planar.PlanarResult,
	gap, width proofarith.Dyadic) (proofarith.Dyadic, error) {
	if !Static(ctx) || p.locals[0].Bounds == nil && p.locals[1].Bounds == nil {
		return width, nil
	}
	sum := proofarith.DyAdd(p.deltaA, p.deltaB)
	nearA, err := nearDelta(budget, result, p.locals[0], p.deltaA, p.b, sum, gap)
	if err != nil {
		return width, err
	}
	nearB, err := nearDelta(budget, result, p.locals[1], p.deltaB, p.a, sum, gap)
	if err != nil {
		return width, err
	}
	larger := func(x, y proofarith.Dyadic) proofarith.Dyadic {
		if proofarith.DyCmp(x, y) < 0 {
			return y
		}
		return x
	}
	far := larger(proofarith.DyAdd(larger(p.deltaA, p.deltaB), larger(nearA, nearB)),
		proofarith.DyAdd(gap, proofarith.DyAdd(nearA, nearB)))
	return proofarith.DyMin(far, width), nil
}
