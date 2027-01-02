package decad

import (
	"context"
	"slices"

	"github.com/lestrrat-3d/decad/internal/apartrecord"
	"github.com/lestrrat-3d/decad/internal/booloperand"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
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
	built, err := buildCombined(ctx, d, kind, b, op, tools, merge, accept, capture, additionalInputs...)
	if err != nil {
		return nil, err
	}
	if err := d.commitOperationSpanPrefixIn(ctx, nil, kind, built.inputs, built.result, built.prefix, built.span,
		built.consumed...); err != nil {
		return nil, err
	}
	return built.result, nil
}

// combinedResult is what buildCombined hands to a commit: the result, the inputs the operation records, the bodies
// it retires, and the producer numbers it took, prefix of them for private tools and span for its booleans.
type combinedResult struct {
	result       *Body
	inputs       []OperationInput
	consumed     []*Body
	prefix, span producerID
}

// buildCombined is combineTools up to its commit: it builds the result and changes nothing in d. It is in root for
// the reason combineTools is.
func buildCombined(ctx context.Context, d *Document, kind OperationKind, b *Body, op meshbool.OperationKind,
	tools []*Body, merge bool,
	accept func(result *Body) error, capture *operationHistoryCapture,
	additionalInputs ...OperationInput) (combinedResult, error) {
	var none combinedResult
	consumed := []*Body{b.public()}
	for _, input := range additionalInputs {
		if input.Use == InputConsumed && !slices.Contains(consumed, input.Body.public()) {
			consumed = append(consumed, input.Body.public())
		}
	}
	if err := d.requireSameContainer(consumed); err != nil {
		return none, err
	}
	privateSpan := capture.producerSpan(ctx, d)
	start := d.producerAt(ctx) + privateSpan
	ref := start
	var warnings opdiagnostic.CompositeSummaries
	acc := b
	if merge && op == meshbool.OpCut && len(tools) > 1 {
		cut, ok, err := cutTogether(ctx, d, b, tools, ref, prismboolean.CutStackedMany)
		if err != nil {
			return none, err
		}
		if ok {
			acc, tools = cut, nil
			ref++
		}
	}
	if merge && kind == OperationCutExtrude && len(tools) > 1 {
		// Tools that lie apart keep the exact result of one cut each, under the number the united cut gives it.
		last := ref + producerID(len(tools)-1)
		cut, ok, err := cutTogether(ctx, d, b, tools, last, prismboolean.CutApartInTurn)
		if err != nil {
			return none, err
		}
		if ok {
			acc, tools = cut, nil
			ref = last + 1
		}
	}
	if !merge && op == meshbool.OpCut && len(tools) > 1 {
		// The numbers of the cuts between stay reserved, so the result has the one the loop below gives it.
		last := ref + producerID(len(tools)-1)
		cut, ok, err := cutTogether(ctx, d, b, tools, last, prismboolean.CutInTurn)
		if err != nil {
			return none, err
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
				return none, err
			}
			next, err := booleanBody(ctx, meshbool.OpUnion, merged, tool, ref)
			if err != nil {
				return none, err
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
			return none, err
		}
		if ok {
			acc, tools = cut, nil
			ref++
		}
	}
	together := kind == OperationEmboss
	for i := 0; i < len(tools); i++ {
		if err := ctx.Err(); err != nil {
			return none, err
		}
		if together && len(tools)-i > 1 {
			next, n, err := applyApart(ctx, d, op, acc, tools[i:], ref)
			if err != nil {
				return none, err
			}
			if n > 0 {
				acc = next
				ref += producerID(n)
				i += n - 1
				continue
			}
			_, faceted := ownNode(acc).ReadPayload().(facetedrecord.Payload)
			together = !faceted // one miss on a mesh is enough: the steps left go one by one
		}
		next, err := booleanBody(ctx, op, acc, tools[i], ref)
		if err != nil {
			return none, err
		}
		warnings.Add(next.n.OperationWarnings, int(kind))
		acc = next
		ref++
	}
	acc.n.OperationWarnings = warnings.Records()
	if err := ctx.Err(); err != nil {
		return none, err
	}
	if accept != nil {
		if err := accept(acc); err != nil {
			return none, err
		}
	}
	for _, body := range consumed {
		if err := d.requireLive(body); err != nil {
			return none, err
		}
	}
	inputs := append([]OperationInput{{Body: b, Role: operationRoleTarget, Use: InputConsumed}}, additionalInputs...)
	return combinedResult{result: acc, inputs: inputs, consumed: consumed, prefix: privateSpan, span: ref - start}, nil
}

// applyApart does op on acc and the first n tools in one mesh Boolean, where acc is a mesh result already and those tools
// are proven apart (apartrecord), so joining them takes no Boolean. An exact acc keeps the steps one by one, which may keep
// it exact. n is zero where the tools are not proven apart, where a tool alone takes other chord limits than all joined, or where the one Boolean refuses or warns: the steps one by one
// then give the result or the refusal. The result has the producer number of the last of the n steps. It is in root to read
// the bodies' nodes and d's evaluation context.
func applyApart(ctx context.Context, d *Document, op meshbool.OperationKind, acc *Body, tools []*Body,
	ref producerID) (*Body, int, error) {
	if _, faceted := ownNode(acc).ReadPayload().(facetedrecord.Payload); !faceted {
		return nil, 0, nil
	}
	n := min(len(tools), apartrecord.MaxParts)
	evalCtx, err := d.evalContext(ctx)
	if err != nil {
		return nil, 0, err
	}
	nodes := make([]*topo.Body, n)
	for i, tool := range tools[:n] {
		nodes[i] = bodyNode(tool)
	}
	joined, ok, err := apartrecord.UnionAll(evalCtx, envOf(documentNode(d), ref), nodes)
	if err != nil || !ok {
		return nil, 0, ctx.Err()
	}
	// A Cut shrinks and a Union grows the result, so a tool that reads the joined pair at both ends does so at each step.
	if !booloperand.SamePair(evalCtx, bodyNode(acc), joined, nodes) {
		return nil, 0, ctx.Err()
	}
	out, err := booleanBody(ctx, op, acc, bodyHandle(joined), ref+producerID(n-1))
	if err != nil || len(out.n.OperationWarnings) != 0 || !booloperand.SamePair(evalCtx, bodyNode(out), joined, nodes) {
		return nil, 0, ctx.Err()
	}
	return out, n, nil
}

// cutTogether removes every tool from b in one exact build where cut admits
// them: prismboolean.CutStackedMany before the tools are united pair by pair, or
// CutInTurn before b is cut by one after another. It is in root to read the
// bodies' nodes and d's evaluation context.
func cutTogether(ctx context.Context, d *Document, b *Body, tools []*Body, ref producerID,
	cut func(context.Context, topo.Env, *topo.Body, []*topo.Body) (*topo.Body, bool, error)) (*Body, bool, error) {
	if b.turned() || slices.ContainsFunc(tools, (*Body).turned) {
		return nil, false, nil // the build in one step keeps no mesh, which a later placement of the result would read
	}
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
