package verifyrun

import (
	"context"
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/booleaneval"
	"github.com/lestrrat-3d/decad/internal/clearance/pairkernel"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/gaptol"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// ConfirmEmpty returns err unless it is the empty result that the facets of a Cut or an Intersect of a and b gave
// (meshbool.BooleanExpectedError.Missed). Facets lie off their solids, so such a result says nothing of an overlap or a
// skin thinner than that. It stands where the solids are proven to leave no volume, and is otherwise the refusal
// meshbool.BooleanExpectedUnprovenEmpty, which states the most volume that may be left
// (agent-docs/evaluator-design.md §9.2). An Intersect that the facets' contact refused is empty where the records and
// history of a and b prove their interiors apart.
func ConfirmEmpty(ctx context.Context, h Hooks, op meshbool.OperationKind, a, b *topo.Body, err error) error {
	expected, ok := asExpectedBoolean(err)
	if ok && op == meshbool.OpIntersect && expected.Kind == meshbool.BooleanExpectedContact && h.History != nil {
		apart, herr := historySeparated(ctx, h.History, a, b)
		if ctxErr := ctx.Err(); ctxErr != nil {
			return ctxErr
		}
		if herr != nil || !apart {
			return err
		}
		return meshbool.ExpectedBoolean(meshbool.BooleanExpectedEmpty,
			fmt.Errorf("%w: the intersect result is empty", decaderr.ErrBooleanFailed))
	}
	if !ok || expected.Kind != meshbool.BooleanExpectedEmpty || expected.Missed == nil {
		return err
	}
	// The operation leaves the checks of its result to Verify. An empty result has nobody to check it.
	ctx = topo.WithoutAssumedChecks(ctx)
	proof, most := provenApart, sharedBoxVolume(a.StatedBounds(ctx), b.StatedBounds(ctx))
	what := "the bodies touch or overlap by less than this evaluator can tell: they share at most %.2g mm³. " +
		"Move them clearly apart, or let them overlap more"
	if op == meshbool.OpCut {
		proof, most = provenInside, math.Inf(1)
		what = "the tool covers the target up to a skin thinner than this evaluator can tell: at most %.2g mm³ is left. " +
			"Let the tool reach clearly past the target, or leave more of it"
	}
	proven, perr := proof(ctx, h, a, b)
	if ctxErr := ctx.Err(); ctxErr != nil {
		return ctxErr
	}
	if perr == nil && proven {
		return err
	}
	most = min(most, *expected.Missed)
	return meshbool.UnprovenEmpty(fmt.Errorf(`%w: `+what, decaderr.ErrUnsupported, 1.06*most), most) // rounding to two digits takes off less than 6 percent
}

// provenApart reports whether Verify's proof of a pair shows that the interiors of a and b share no point.
func provenApart(ctx context.Context, h Hooks, a, b *topo.Body) (bool, error) {
	if measurement.BoxesDisjoint(a.StatedBounds(ctx), b.StatedBounds(ctx)) {
		return true, ctx.Err()
	}
	job := verifyPairJob{a: a, b: b}
	meshes, err := newVerifyMeshCache(ctx, h, []verifyPairJob{job})
	if err != nil {
		return false, err
	}
	out, err := proveVerifyPair(ctx, job, verifyConfig{}, nil, meshes, h.Mesher, h.Alloc, h.History)
	return err == nil && !out.undecided && len(out.interferences) == 0 && len(out.diagnostics) == 0, err
}

// provenInside reports whether a is proven to lie in b, their boundaries touching or not.
func provenInside(ctx context.Context, h Hooks, a, b *topo.Body) (bool, error) {
	if pairkernel.AxisBox(b) && boxInside(a.StatedBounds(ctx), b.Bounds) {
		return true, ctx.Err()
	}
	walk := historyWalk{ctx: ctx, history: h.History, budget: proofbound.NewWorkBudget(ctx)}
	if in, err := walk.within(walkBody{n: a}, walkBody{n: b}, 0); err != nil || in {
		return in, err
	}
	res, err := pairkernel.Pair(ctx, a, b, false, nil)
	if err != nil {
		return false, err
	}
	if res.Containment != nil {
		return res.Containment.Inner == a, nil
	}
	// The argument of agent-docs/interference-design.md §6.1 holds for a and the outside of b: a Cut that passed the
	// proximity gate with no part moved, and kept no facet, leaves nothing of the true solid.
	_, err = booleaneval.Evaluate(gaptol.With(ctx, 0), meshbool.OpCut, a, b, h.Operand, 1, nil, nil)
	expected, ok := asExpectedBoolean(err)
	return ok && expected.Kind == meshbool.BooleanExpectedEmpty && expected.AppliedShift == nil, nil
}

// boxInside reports whether inner, widened by its bound, lies in the exact box outer. The sums are exact.
func boxInside(inner, outer measurement.Box) bool {
	bound := inner.Bound.Base()
	if outer.Bound.Base() != 0 || !(bound < math.Inf(1)) {
		return false
	}
	least := func(x, y float64) bool { // x <= y - bound
		return new(big.Rat).Add(ratOf(x), ratOf(bound)).Cmp(ratOf(y)) <= 0
	}
	return least(outer.Min.X, inner.Min.X) && least(outer.Min.Y, inner.Min.Y) && least(outer.Min.Z, inner.Min.Z) &&
		least(inner.Max.X, outer.Max.X) && least(inner.Max.Y, outer.Max.Y) && least(inner.Max.Z, outer.Max.Z)
}

// sharedBoxVolume is an upper bound on the volume that the boxes a and b, each widened by its bound, have in common.
func sharedBoxVolume(a, b measurement.Box) float64 {
	wide := proofbound.AbsSumUpper(a.Bound.Base(), b.Bound.Base())
	lo := r3.Vec{X: max(a.Min.X, b.Min.X), Y: max(a.Min.Y, b.Min.Y), Z: max(a.Min.Z, b.Min.Z)}
	hi := r3.Vec{X: min(a.Max.X, b.Max.X), Y: min(a.Max.Y, b.Max.Y), Z: min(a.Max.Z, b.Max.Z)}
	up := func(x float64) float64 { return math.Nextafter(x, math.Inf(1)) }
	side := func(hi, lo float64) float64 { return max(0, up(up(hi-lo)+2*wide)) }
	return up(up(side(hi.X, lo.X)*side(hi.Y, lo.Y)) * side(hi.Z, lo.Z))
}
