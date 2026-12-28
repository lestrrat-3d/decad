package decad

import (
	"context"
	"slices"

	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/opdiagnostic"
	"github.com/lestrrat-3d/decad/internal/prismboolean"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// combineTools applies op between b and each tool in order and commits the
// final body in place of b. When merge is set the tools are first united with
// one another in order, and b meets the single merged tool: tools that share
// planes meet each other on the prism path before they meet b. Nothing is registered until every step has
// succeeded and accept, when not nil, has approved the result, so a failure
// leaves b live and the document unchanged. The tools remain private to this call.
// Additional inputs marked InputConsumed retire with b only at that commit.
func combineTools(ctx context.Context, d *Document, kind OperationKind, b *Body, op meshbool.OperationKind,
	tools []*Body, merge bool,
	accept func(result *Body) error, capture *operationHistoryCapture,
	additionalInputs ...OperationInput) (*Body, error) {
	consumed := []*Body{b.public()}
	for _, input := range additionalInputs {
		if input.Use == InputConsumed && !slices.Contains(consumed, input.Body.public()) {
			consumed = append(consumed, input.Body.public())
		}
	}
	if err := d.requireSameContainer(consumed); err != nil {
		return nil, err
	}
	privateSpan := capture.producerSpan(ctx, d)
	start := d.producerAt(ctx) + privateSpan
	ref := start
	var warnings opdiagnostic.CompositeSummaries
	acc := b
	if merge && op == meshbool.OpCut && len(tools) > 1 {
		cut, ok, err := cutTogether(ctx, d, b, tools, ref, prismboolean.CutStackedMany)
		if err != nil {
			return nil, err
		}
		if ok {
			acc, tools = cut, nil
			ref++
		}
	}
	if !merge && op == meshbool.OpCut && len(tools) > 1 {
		// The numbers of the cuts between stay reserved, so the result has the one the loop below gives it.
		last := ref + producerID(len(tools)-1)
		cut, ok, err := cutTogether(ctx, d, b, tools, last, prismboolean.CutInTurn)
		if err != nil {
			return nil, err
		}
		if ok {
			acc, tools = cut, nil
			ref = last + 1
		}
	}
	if merge && len(tools) > 1 {
		merged := tools[0]
		for _, tool := range tools[1:] {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
			next, err := booleanBody(ctx, meshbool.OpUnion, merged, tool, ref)
			if err != nil {
				return nil, err
			}
			warnings.Add(next.n.OperationWarnings, int(kind))
			merged = next
			ref++
		}
		tools = []*Body{merged}
	}
	if kind == OperationHole && op == meshbool.OpCut && len(tools) == 1 {
		// A round hole across a round shaft keeps exact faces, as the same Cut does (agent-docs/bored-shaft-design.md).
		cut, ok, err := deferredBars(ctx, d, op, acc, tools[0], ref)
		if err != nil {
			return nil, err
		}
		if ok {
			acc, tools = cut, nil
			ref++
		}
	}
	for _, tool := range tools {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		next, err := booleanBody(ctx, op, acc, tool, ref)
		if err != nil {
			return nil, err
		}
		warnings.Add(next.n.OperationWarnings, int(kind))
		acc = next
		ref++
	}
	acc.n.OperationWarnings = warnings.Records()
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	if accept != nil {
		if err := accept(acc); err != nil {
			return nil, err
		}
	}
	for _, body := range consumed {
		if err := d.requireLive(body); err != nil {
			return nil, err
		}
	}
	inputs := append([]OperationInput{{Body: b, Role: operationRoleTarget, Use: InputConsumed}}, additionalInputs...)
	if err := d.commitOperationSpanPrefixIn(ctx, nil, kind, inputs, acc, privateSpan, ref-start, consumed...); err != nil {
		return nil, err
	}
	return acc, nil
}

// cutTogether removes every tool from b in one exact build where cut admits
// them: prismboolean.CutStackedMany before the tools are united pair by pair, or
// CutInTurn before b is cut by one after another. It is in root to read the
// bodies' nodes and d's evaluation context.
func cutTogether(ctx context.Context, d *Document, b *Body, tools []*Body, ref producerID,
	cut func(context.Context, topo.Env, *topo.Body, []*topo.Body) (*topo.Body, bool, error)) (*Body, bool, error) {
	ctx, err := d.evalContext(ctx)
	if err != nil {
		return nil, false, err
	}
	nodes := make([]*topo.Body, len(tools))
	for i, tool := range tools {
		nodes[i] = bodyNode(tool)
	}
	node, ok, err := cut(ctx, envOf(documentNode(d), ref), bodyNode(b), nodes)
	if err != nil || !ok {
		return nil, false, err
	}
	return bodyHandle(node), true, nil
}

// toolStep is one boolean of a combineToolSteps chain: op applies tool to the
// running result.
type toolStep struct {
	op   meshbool.OperationKind
	tool *Body
	// merge, when it holds a body, replaces tool: the bodies are
	// united with one another in order first, and the step applies the united
	// body. A chain of mesh steps can refuse a second cut whose target already
	// holds a coarse mesh, which one cut by the united tool does not meet.
	merge []*Body
}

// combineToolSteps applies each step to b in order, with the running result as
// the target, and commits the final body in place of b. It is combineTools for a
// chain whose steps differ in kind, such as a union followed by a cut. Nothing is
// registered until every step has succeeded, so a failure leaves b live and the
// document unchanged. The tools remain private to this call.
func combineToolSteps(ctx context.Context, d *Document, kind OperationKind, b *Body, steps []toolStep,
	capture *operationHistoryCapture) (*Body, error) {
	if err := d.requireSameContainer([]*Body{b}); err != nil {
		return nil, err
	}
	privateSpan := capture.producerSpan(ctx, d)
	start := d.producerAt(ctx) + privateSpan
	ref := start
	var warnings opdiagnostic.CompositeSummaries
	acc := b
	for _, step := range steps {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		tool := step.tool
		if len(step.merge) > 0 {
			tool = step.merge[0]
			for _, member := range step.merge[1:] {
				united, err := booleanBody(ctx, meshbool.OpUnion, tool, member, ref)
				if err != nil {
					return nil, err
				}
				warnings.Add(united.n.OperationWarnings, int(kind))
				tool = united
				ref++
			}
		}
		next, err := booleanBody(ctx, step.op, acc, tool, ref)
		if err != nil {
			return nil, err
		}
		warnings.Add(next.n.OperationWarnings, int(kind))
		acc = next
		ref++
	}
	acc.n.OperationWarnings = warnings.Records()
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	if err := d.requireLive(b); err != nil {
		return nil, err
	}
	inputs := []OperationInput{{Body: b, Role: operationRoleTarget, Use: InputConsumed}}
	if err := d.commitOperationSpanPrefixIn(ctx, nil, kind, inputs, acc, privateSpan, ref-start, b); err != nil {
		return nil, err
	}
	return acc, nil
}

// removeTools retires the tool bodies a feature registered. A tool is
// live until the feature returns, so a removal cannot fail except on a body
// already gone. A body a step may not retire (one live before the run, or
// built by another step) stays live and fails the run; see removeConsumed.
func removeTools(ctx context.Context, tools []*Body) {
	for _, t := range tools {
		_ = removeConsumed(ctx, t) // a refusal already marked the run failed
	}
}

// removeConsumed retires b, a body a feature consumes, after stepGate has checked that the caller may retire it:
// inside a step only a body the step built. A refusal is ErrStepScope, marks the run failed and leaves b live.
// A nil or document-less b, or one that is not live, is skipped.
func removeConsumed(ctx context.Context, b *Body) error {
	if b == nil || b.n.Doc == nil {
		return nil
	}
	d := documentHandle(b.n.Doc)
	if journal := unionFoldJournalOf(ctx, d); journal != nil {
		return journal.remove(ctx, b)
	}
	// A private tool never enters the live set and carries no step tag, so only a live body goes through the gate.
	d.n.LiveMu.RLock()
	live := slices.Contains(d.n.LiveSet, bodyIdentityNode(b))
	d.n.LiveMu.RUnlock()
	if !live {
		return nil
	}
	st, err := d.stepGate(ctx, nil, []*Body{b})
	if err != nil {
		return err
	}
	if st != nil {
		if err := st.BeginMutation(); err != nil {
			return err
		}
		defer st.EndMutation()
	}
	d.n.LiveMu.Lock()
	defer d.n.LiveMu.Unlock()
	if slices.Contains(d.n.LiveSet, bodyIdentityNode(b)) {
		d.retire(b)
	}
	return nil
}
