package booleaneval

import (
	"context"
	"errors"
	"fmt"
	"maps"

	"github.com/lestrrat-3d/decad/internal/booloperand"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// gateRunKey marks an evaluate call that runs the gates itself. A true value
// stops the call once the proximity gate has answered.
type gateRunKey struct{}

func gateOnly(ctx context.Context) bool { return ctx.Value(gateRunKey{}) == true }

// leavesGates reports whether an attempt leaves the proximity and chain-depth
// gates, and the fold scan of a moved operand, to verification: a modeling operation does, and a pair that Verify
// reads runs them, because no body would carry their answer.
func leavesGates(ctx context.Context, replay *proofbound.ReplayBudget, fixed *FixedShiftedTool) bool {
	return replay == nil && fixed == nil && ctx.Value(gateRunKey{}) == nil && topo.AssumesChecks(ctx)
}

// gateAttempt is one attempt whose gates verification runs. It holds the
// attempt's inputs and no mesh of its own, so a chain of results stays small.
type gateAttempt struct {
	values            context.Context //nolint:containedctx // only its values are read: the operation's tolerances and source records
	op                meshbool.OperationKind
	a, b              *topo.Body
	meshes            OperandMesher
	chordScale        float64
	capFace, coneFace *topo.Face
	shifts            map[int]pieceShift
	chain             error // the chain-depth gate's refusal, nil when it passed
	thinned           bool  // an operand mesh was thinned, so a refusal is decided on the held meshes
}

// attemptContext reads values from the operation and cancellation from the
// verification that runs the gate. The number of contact workers is the
// verification's too where it sets one, because its pool shares the cores.
type attemptContext struct {
	context.Context                 //nolint:containedctx // it is a context itself
	values          context.Context //nolint:containedctx // it answers Value for the attempt
}

func (c attemptContext) Value(key any) any {
	if _, ok := key.(meshbool.ContactWorkerContextKey); ok {
		if workers := c.Context.Value(key); workers != nil {
			return workers
		}
	}
	return c.values.Value(key)
}

func (g gateAttempt) heldCheck() *topo.HeldCheck {
	g.shifts = maps.Clone(g.shifts)
	return topo.NewHeldCheck(g.run)
}

// run answers as the attempt would have, had it run both gates itself.
func (g gateAttempt) run(ctx context.Context) error {
	ctx, done := withPreparedMeshes(attemptContext{Context: ctx, values: g.values})
	defer done()
	attempt := func(ctx context.Context, only bool) error {
		_, err := evaluate(context.WithValue(ctx, gateRunKey{}, only), g.op, g.a, g.b, g.meshes, g.chordScale,
			g.capFace, g.coneFace, &operandTwins{}, g.shifts, nil, nil, nil, 0)
		// The attempt itself was made, so only the scan it left can decline it.
		if errors.Is(err, errShiftDeclined) {
			return fmt.Errorf("%w: the operand moved by the gap tolerance folds through itself", decaderr.ErrUnsupported)
		}
		return err
	}
	if g.thinned {
		if g.chain == nil && attempt(ctx, true) == nil { //nolint:contextcheck // ctx joins the operation's values to the verification
			return nil
		}
		if err := ctx.Err(); err != nil {
			return err
		}
		return g.runHeld(booloperand.WithHeldMesh(ctx), attempt) //nolint:contextcheck // ctx joins the operation's values to the verification
	}
	if err := attempt(ctx, true); err != nil || g.chain == nil { //nolint:contextcheck // ctx joins the operation's values to the verification
		return err
	}
	// A source record may prove a tighter bound where the pair meets.
	if trial := coarseTrial(ctx, g.op, g.a, g.b); trial != nil {
		return attempt(trial, false) //nolint:contextcheck // trial derives from ctx
	}
	return g.chain
}

// runHeld answers on the meshes the bodies hold what thinned ones could not. A
// chain-depth refusal of a thinned mesh stands only when the held meshes state it.
func (g gateAttempt) runHeld(ctx context.Context, attempt func(context.Context, bool) error) error {
	err := attempt(ctx, g.chain == nil)
	if _, coarse := errors.AsType[*meshbool.CoarseHeldContactError](err); coarse && g.chain != nil {
		if trial := coarseTrial(ctx, g.op, g.a, g.b); trial != nil {
			return attempt(trial, false)
		}
	}
	return err
}

// coarseTrial returns the context of the attempt that answers a chain-depth
// refusal from source records: the cut of a whole recorded wall, or a Union
// with the directional bound of authenticated torus patches. It is nil when
// neither applies.
func coarseTrial(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body) context.Context {
	switch {
	case op == meshbool.OpCut && ctx.Value(wholeCutKey{}) != nil:
		return context.WithValue(ctx, wholeCutTrialKey{}, true)
	case op == meshbool.OpUnion && !retainedPlaneSlabDisabled(ctx) && (hasFilletTorus(a) || hasFilletTorus(b)):
		return context.WithValue(ctx, torusSlabTrialKey{}, proofbound.NewReplayTrialBudget())
	}
	return nil
}
