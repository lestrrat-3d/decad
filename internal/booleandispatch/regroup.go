package booleandispatch

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/boolchain"
	"github.com/lestrrat-3d/decad/internal/booleaneval"
	"github.com/lestrrat-3d/decad/internal/booloperand"
	"github.com/lestrrat-3d/decad/internal/boolshift"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// Regroup evaluates chain's plan (boolchain.Run). Step k builds under producer env.Ref+k.
// It returns the result, the number of producer identities its steps used, and ok.
// A non-nil error is cancellation, or a step error for which surface reports true.
// Regroup never writes the document (agent-docs/prism-boolean-design.md Part R,
// Execution in booleandispatch). hooks and surface must not be nil.
func Regroup(ctx context.Context, chain boolchain.Chain, env topo.Env, hooks Hooks,
	surface func(error) bool) (*topo.Body, provenance.Producer, bool, error) {
	return regroup(ctx, env, hooks, surface, false, func(steps boolchain.Steps) (*topo.Body, bool, error) {
		return boolchain.Run(ctx, chain, steps)
	})
}

// RegroupUnionThree tries A union (B union C) through two ordinary dispatches.
// Each dispatch retains its own limits; no whole-call meter is shared. It
// rejects every warning, including geometry adjustments. It writes no document.
// bodies, hooks and surface must not contain nil values.
func RegroupUnionThree(ctx context.Context, bodies [3]*topo.Body, env topo.Env, hooks Hooks,
	surface func(error) bool) (*topo.Body, provenance.Producer, bool, error) {
	return regroup(ctx, env, hooks, surface, false, func(steps boolchain.Steps) (*topo.Body, bool, error) {
		return boolchain.UnionThree(ctx, bodies, steps.Full)
	})
}

// RegroupCommonStock intersects stock with the union of two masks. History
// must already prove the requested Union is the union of the two Intersects
// with stock. Each private dispatch must preserve the denoted set.
func RegroupCommonStock(ctx context.Context, stock *topo.Body, masks [2]*topo.Body, env topo.Env, hooks Hooks,
	surface func(error) bool) (*topo.Body, provenance.Producer, bool, error) {
	return regroup(ctx, env, hooks, surface, true, func(steps boolchain.Steps) (*topo.Body, bool, error) {
		if err := ctx.Err(); err != nil {
			return nil, false, err
		}
		joined, ok, err := steps.Full(ctx, meshbool.OpUnion, masks[0], masks[1])
		if err != nil || !ok {
			return nil, false, err
		}
		if err := ctx.Err(); err != nil {
			return nil, false, err
		}
		return steps.Full(ctx, meshbool.OpIntersect, stock, joined)
	})
}

// RegroupShiftedUnion joins the exact Union of every source of chain but the first to that first source by one mesh
// Union, whose bounds and gap-shift warning also cover the distance earlier shifts moved the sources
// (boolshift.EarlierMove). A step that does not build is a miss. It writes no document.
func RegroupShiftedUnion(ctx context.Context, chain boolchain.Chain, distance float64, env topo.Env, hooks Hooks,
	surface func(error) bool) (*topo.Body, provenance.Producer, bool, error) {
	tool, used, ok, err := regroup(ctx, env, hooks, surface, false, func(steps boolchain.Steps) (*topo.Body, bool, error) {
		steps.Full = steps.Exact // the sources join exactly or not at all
		return boolchain.Run(ctx, boolchain.Chain{Disjunction: true, Literals: chain.Literals[1:]}, steps)
	})
	if err != nil || !ok {
		return nil, 0, false, err
	}
	env.Ref += used
	body, err := shiftedUnion(ctx, chain, distance, tool, env, hooks)
	if cerr := ctx.Err(); cerr != nil {
		return nil, 0, false, cerr
	}
	if err != nil && surface(err) {
		return nil, 0, false, err
	}
	return body, used + 1, err == nil, nil
}

// shiftedUnion is RegroupShiftedUnion's mesh step. The swept volume sums the moved sources' own boundaries, because
// two that touch can part along a face the boundary of tool does not hold.
func shiftedUnion(ctx context.Context, chain boolchain.Chain, distance float64, tool *topo.Body, env topo.Env,
	hooks Hooks) (*topo.Body, error) {
	first, move := chain.Literals[0].Body, boolshift.EarlierMove{Distance: distance}
	for _, l := range chain.Literals[1:] {
		chord, _, err := booloperand.PairChord(ctx, first, l.Body)
		if err != nil {
			return nil, err
		}
		m, _, err := hooks.Mesher.TessellateOperand(ctx, l.Body, chord)
		if err != nil {
			return nil, err
		}
		area, err := proofbound.PerturbedAreaUpperContext(ctx, m.Vertices, m.Triangles, proofbound.AbsSumUpper(m.Bound, distance))
		if err != nil {
			return nil, err
		}
		move.Volume = proofbound.AbsSumUpper(move.Volume, proofbound.SweptVolumeAllow(distance, proofbound.AbsSumUpper(area, m.AreaSlack)))
	}
	ctx = boolshift.WithEarlierMove(booleaneval.WithoutOverlapChord(ctx), move)
	return meshBody(ctx, meshbool.OpUnion, env, first, tool, hooks, 1)
}

// regroup supplies private producer identities and maps dispatch outcomes for
// plans whose steps must not change their operands' denoted sets.
func regroup(ctx context.Context, env topo.Env, hooks Hooks, surface func(error) bool, allowChainWarnings bool,
	plan func(boolchain.Steps) (*topo.Body, bool, error)) (*topo.Body, provenance.Producer, bool, error) {
	var used provenance.Producer
	envAt := func() topo.Env {
		e := env
		e.Ref += used
		return e
	}
	// outcome maps one step's result to the boolchain contract: a canceled context or
	// a surfaced error is returned, any other failure or a rejected result is a miss.
	outcome := func(ctx context.Context, body *topo.Body, ok bool, err error, exact bool) (*topo.Body, bool, error) {
		if cerr := ctx.Err(); cerr != nil {
			return nil, false, cerr
		}
		if err != nil {
			if surface(err) {
				return nil, false, err
			}
			return nil, false, nil
		}
		if !ok || len(body.OperationWarnings) > 0 && (!allowChainWarnings || !boolchain.WarningsMoveNoGeometry(body)) {
			return nil, false, nil
		}
		if _, held := booloperand.HeldFloor(body); exact && held {
			return nil, false, nil
		}
		used++
		return body, true, nil
	}
	steps := boolchain.Steps{
		Exact: func(ctx context.Context, op meshbool.OperationKind, x, y *topo.Body) (*topo.Body, bool, error) {
			body, ok, err := Analytic(ctx, op, envAt(), x, y, hooks)
			return outcome(ctx, body, ok, err, true)
		},
		Full: func(ctx context.Context, op meshbool.OperationKind, x, y *topo.Body) (*topo.Body, bool, error) {
			body, err := Body(ctx, op, envAt(), x, y, hooks)
			return outcome(ctx, body, err == nil, err, false)
		},
	}
	body, ok, err := plan(steps)
	if cerr := ctx.Err(); cerr != nil {
		return nil, 0, false, cerr
	}
	if err != nil || !ok {
		return nil, 0, false, err
	}
	return body, used, true, nil
}
