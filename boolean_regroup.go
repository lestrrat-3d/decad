package decad

import (
	"context"
	"errors"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boolchain"
	"github.com/lestrrat-3d/decad/internal/booleandispatch"
	"github.com/lestrrat-3d/decad/internal/booleaneval"
	"github.com/lestrrat-3d/decad/internal/booloperand"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/loftrecord"
	"github.com/lestrrat-3d/decad/internal/lyingpair"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/pointquery"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/rimsplit"
	"github.com/lestrrat-3d/decad/internal/topo"
)

type pairedCutAncestry struct {
	sources      [2]*Body
	firstTool    *Body
	union, prior *Operation
}

// pairedCutSources authenticates the exact public operations whose set identity
// permits the private plan. The snapshot owns the producer map and operations.
func pairedCutSources(ctx context.Context, d *Document, target, tool *Body) (pairedCutAncestry, bool) {
	if _, suppressed := ctx.Value(operationHistorySuppressedKey{}).(*operationHistoryCapture); suppressed {
		return pairedCutAncestry{}, false
	}
	if d.requireMemberIn(ctx, target) != nil || d.requireMemberIn(ctx, tool) != nil || target == tool {
		return pairedCutAncestry{}, false
	}
	return pairedCutSnapshot(d.historyAt(ctx), target, tool)
}

func pairedCutSnapshot(h *OperationHistory, target, tool *Body) (pairedCutAncestry, bool) {
	var result pairedCutAncestry
	src := pairedHistorySource{h: h}
	if !src.authenticated(target) || !src.authenticated(tool) {
		return result, false
	}
	kind, inputs, ok := boolchain.Expandable(src, bodyNode(target))
	if !ok {
		return result, false
	}
	unionBody := target
	if kind == meshbool.OpCut {
		if len(inputs) != 2 {
			return result, false
		}
		unionBody, result.firstTool = operandHandle(inputs[0]), operandHandle(inputs[1])
		result.prior = h.producers[target.public()]
		if !src.authenticated(result.firstTool) {
			return pairedCutAncestry{}, false
		}
		kind, inputs, ok = boolchain.Expandable(src, bodyNode(unionBody))
	}
	if !ok || kind != meshbool.OpUnion || len(inputs) != 2 {
		return pairedCutAncestry{}, false
	}
	result.union = h.producers[unionBody.public()]
	result.sources = [2]*Body{operandHandle(inputs[0]), operandHandle(inputs[1])}
	if result.sources[0] == result.sources[1] || !src.authenticated(result.sources[0]) ||
		!src.authenticated(result.sources[1]) {
		return pairedCutAncestry{}, false
	}
	return result, true
}

// commitPairedCut rechecks the public sources while holding the same lock as
// Remove, then publishes the operation and retires its original operands.
// Like other document mutation, concurrent modeling calls are not supported.
func commitPairedCut(ctx context.Context, d *Document, target, tool, body *Body, span, base producerID,
	ancestry pairedCutAncestry, original error) error {
	inputs, consumed := operationInputsForBoolean(meshbool.OpCut, target, tool), []*Body{target, tool}
	publicOperands(ctx, inputs, consumed, body)
	inheritHeldChecks(ctx, inputs, body)
	operation := d.operation(OperationCut, inputs, body)
	if err := d.validateOperation(operation, consumed); err != nil {
		return err
	}
	if err := ctx.Err(); err != nil {
		return err
	}
	st, err := d.stepGate(ctx, inputs, consumed)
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
	if err := ctx.Err(); err != nil {
		return err
	}
	if !slices.Contains(d.n.LiveSet, bodyIdentityNode(target)) || !slices.Contains(d.n.LiveSet, bodyIdentityNode(tool)) ||
		d.producerAt(ctx) != base {
		return original
	}
	h := &OperationHistory{doc: &d.n, operations: d.operations, producers: d.producers, consumers: d.consumers}
	current, ok := pairedCutSnapshot(h, target, tool)
	if !ok || current != ancestry {
		return original
	}
	if err := d.advanceProducer(ctx, span); err != nil {
		return err
	}
	operation.step = stepIndex(st)
	d.n.TagLocked(st, bodyIdentityNode(body))
	dest := d.destinationLocked(ctx, nil, []*Body{target, tool})
	d.retire(target)
	d.retire(tool)
	d.n.LiveSet = append(d.n.LiveSet, bodyIdentityNode(body))
	d.placeLocked(bodyIdentityNode(body), dest)
	stampOperationWarningKind(body, OperationCut)
	d.appendOperationLocked(operation)
	return nil
}

type pairedHistorySource struct{ h *OperationHistory }

// withJoinedLoftSource binds the tool's public operation history to the
// node-only proof in booleaneval. Root owns the authenticated history snapshot.
func withJoinedLoftSource(ctx context.Context, d *Document, tool *Body) context.Context {
	if _, suppressed := ctx.Value(operationHistorySuppressedKey{}).(*operationHistoryCapture); suppressed || tool == nil {
		return ctx
	}
	if _, ok := bodyNode(tool).ReadPayload().(facetedrecord.Payload); !ok {
		return ctx
	}
	var op *Operation
	if journal := unionFoldJournalOf(ctx, d); journal != nil {
		op = journal.historySnapshot().producers[tool.public()]
	} else {
		d.n.LiveMu.RLock()
		op = d.producers[tool.public()]
		d.n.LiveMu.RUnlock()
	}
	isUnion := false
	if op != nil && op.kind == OperationUnion && len(op.inputs) == 2 && op.inputs[0].Body != nil && op.inputs[1].Body != nil {
		_, firstLoft := bodyNode(op.inputs[0].Body).ReadPayload().(loftrecord.Payload)
		_, secondLoft := bodyNode(op.inputs[1].Body).ReadPayload().(loftrecord.Payload)
		_, firstPrism := bodyNode(op.inputs[0].Body).ReadPayload().(prismrecord.Payload)
		_, secondPrism := bodyNode(op.inputs[1].Body).ReadPayload().(prismrecord.Payload)
		isUnion = firstLoft && secondPrism || secondLoft && firstPrism
	}
	if !isUnion {
		return ctx
	}
	source := pairedHistorySource{h: d.historyAt(ctx)}
	if !source.authenticated(tool) {
		return ctx
	}
	kind, inputs, ok := boolchain.Expandable(source, bodyNode(tool))
	if !ok || kind != meshbool.OpUnion || len(inputs) != 2 {
		return ctx
	}
	for i := range 2 {
		if _, ok := inputs[i].ReadPayload().(loftrecord.Payload); !ok {
			continue
		}
		if _, ok := inputs[1-i].ReadPayload().(prismrecord.Payload); ok {
			return booleaneval.WithLoftUnionSource(ctx, bodyNode(tool), inputs[i], inputs[1-i])
		}
	}
	return ctx
}

type loftContinuationAncestry struct {
	stock, loft *Body
	prior       *Operation
}

// loftContinuationSnapshot authenticates the previous Cut and its consumed
// inputs. Root owns the operation history and its identity seals.
func loftContinuationSnapshot(h *OperationHistory, target, tool *Body) (loftContinuationAncestry, bool) {
	source := pairedHistorySource{h: h}
	if !source.authenticated(target) || !source.authenticated(tool) {
		return loftContinuationAncestry{}, false
	}
	kind, inputs, ok := boolchain.Expandable(source, bodyNode(target))
	if !ok || kind != meshbool.OpCut || len(inputs) != 2 {
		return loftContinuationAncestry{}, false
	}
	if _, ok := inputs[1].ReadPayload().(loftrecord.Payload); !ok {
		return loftContinuationAncestry{}, false
	}
	if _, ok := bodyNode(tool).ReadPayload().(prismrecord.Payload); !ok {
		return loftContinuationAncestry{}, false
	}
	return loftContinuationAncestry{stock: operandHandle(inputs[0]), loft: operandHandle(inputs[1]), prior: h.producers[target.public()]}, true
}

// loftCutContinuation binds authenticated public history to the node-only
// two-step plan in booleandispatch. It does not publish either private step.
func loftCutContinuation(ctx context.Context, d *Document, target, tool *Body, cfg booleanConfig) (*Body, loftContinuationAncestry, bool, error) {
	var empty loftContinuationAncestry
	if _, suppressed := ctx.Value(operationHistorySuppressedKey{}).(*operationHistoryCapture); suppressed {
		return nil, empty, false, nil
	}
	if _, ok := bodyNode(target).ReadPayload().(facetedrecord.Payload); !ok {
		return nil, empty, false, nil
	}
	if _, ok := bodyNode(tool).ReadPayload().(prismrecord.Payload); !ok {
		return nil, empty, false, nil
	}
	ancestry, ok := loftContinuationSnapshot(d.historyAt(ctx), target, tool)
	if !ok {
		return nil, empty, false, nil
	}
	base := d.producerAt(ctx)
	if base < 0 || base > producerID(math.MaxInt)-2 {
		return nil, empty, false, nil
	}
	evalCtx, err := d.evalContext(ctx)
	if err != nil {
		return nil, empty, false, err
	}
	n, ok, err := booleandispatch.ContinueLoftCut(evalCtx, envOf(documentNode(d), base),
		bodyNode(ancestry.stock), bodyNode(ancestry.loft), bodyNode(tool), booleanHooks(cfg), regroupSurfaces)
	if err != nil || !ok {
		return nil, empty, false, err
	}
	return bodyHandle(n), ancestry, true, nil
}

// commitLoftContinuation rechecks the history and public inputs before
// publishing the requested Cut with the private plan's producer span.
func commitLoftContinuation(ctx context.Context, d *Document, target, tool, body *Body, base producerID,
	ancestry loftContinuationAncestry) error {
	inputs, consumed := operationInputsForBoolean(meshbool.OpCut, target, tool), []*Body{target, tool}
	publicOperands(ctx, inputs, consumed, body)
	inheritHeldChecks(ctx, inputs, body)
	operation := d.operation(OperationCut, inputs, body)
	if err := d.validateOperation(operation, consumed); err != nil {
		return err
	}
	if err := ctx.Err(); err != nil {
		return err
	}
	st, err := d.stepGate(ctx, inputs, consumed)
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
	if err := ctx.Err(); err != nil {
		return err
	}
	if !slices.Contains(d.n.LiveSet, bodyIdentityNode(target)) || !slices.Contains(d.n.LiveSet, bodyIdentityNode(tool)) || d.producerAt(ctx) != base {
		return ErrBooleanFailed
	}
	h := &OperationHistory{doc: &d.n, operations: d.operations, producers: d.producers, consumers: d.consumers}
	current, ok := loftContinuationSnapshot(h, target, tool)
	if !ok || current != ancestry {
		return ErrBooleanFailed
	}
	if err := d.advanceProducer(ctx, 2); err != nil {
		return err
	}
	operation.step = stepIndex(st)
	d.n.TagLocked(st, bodyIdentityNode(body))
	dest := d.destinationLocked(ctx, nil, []*Body{target, tool})
	d.retire(target)
	d.retire(tool)
	d.n.LiveSet = append(d.n.LiveSet, bodyIdentityNode(body))
	d.placeLocked(bodyIdentityNode(body), dest)
	stampOperationWarningKind(body, OperationCut)
	d.appendOperationLocked(operation)
	return nil
}

func (s pairedHistorySource) authenticated(body *Body) bool {
	body = body.public()
	if body == nil || body.n.Doc != s.h.doc {
		return false
	}
	op := s.h.producers[body]
	if op == nil || op.doc != s.h.doc || !op.matchesIdentitySeal() || !slices.Contains(s.h.operations, op) {
		return false
	}
	_, ok := op.eachOf(body)
	return ok
}

func (s pairedHistorySource) BooleanProducer(body *topo.Body) (meshbool.OperationKind, []*topo.Body, bool) {
	handle := bodyHandle(body)
	if !s.authenticated(handle) {
		return 0, nil, false
	}
	op := s.h.producers[handle]
	var kind meshbool.OperationKind
	var roles [2]string
	switch op.kind {
	case OperationUnion:
		kind, roles = meshbool.OpUnion, [2]string{"first", "others"}
	case OperationCut:
		kind, roles = meshbool.OpCut, [2]string{operationRoleTarget, operationRoleTool}
	case OperationIntersect:
		kind, roles = meshbool.OpIntersect, [2]string{"a", "b"}
	default:
		return 0, nil, false
	}
	if len(op.inputs) != 2 {
		return 0, nil, false
	}
	var inputs []*topo.Body
	for i, input := range op.inputs {
		if input.Body == nil || input.Body.n.Doc != s.h.doc || input.Use != InputConsumed || input.Role != roles[i] ||
			!s.authenticated(input.Body) || !slices.Contains(s.h.consumers[input.Body], op) {
			return 0, nil, false
		}
		inputs = append(inputs, recordedSource(body, input.Body))
	}
	return kind, inputs, true
}

// UnchangedCopy binds Copy's root-owned operation record and body handles to
// the identity placement proof in facetedrecord.
func (s pairedHistorySource) UnchangedCopy(image, source *topo.Body) bool {
	if !boolchain.WarningsMoveNoGeometry(image) || !facetedrecord.IsDirectUnchangedCopy(image, source) {
		return false
	}
	handle := bodyHandle(image)
	if !s.authenticated(handle) {
		return false
	}
	op := s.h.producers[handle]
	inputs, _ := op.eachOf(handle)
	return op.kind == OperationCopy && len(inputs) == 1 &&
		inputs[0] == (OperationInput{Body: bodyHandle(source), Role: operationRoleSource, Use: InputReferenced})
}

// pairedCutContinuation uses distributivity of regularized difference over
// union: (L union U) minus H equals (L minus H) union (U minus H). Applying
// the same identity a second time gives the five-step plan. Public history
// authenticates every operand; no geometric sample establishes this identity.
// After the original refusal, the plan makes three or five ordinary calls.
// Those calls share no replay meter and expose no work, record or byte counts.
// This adapter stays in root to bind Document.producers and Body.n handles;
// booleandispatch.RunPairedCutPlan owns the node-only private call sequence.
func pairedCutContinuation(ctx context.Context, d *Document, target, tool *Body, cfg booleanConfig,
	cause error) (*Body, producerID, pairedCutAncestry, bool, error) {
	var empty pairedCutAncestry
	if err := ctx.Err(); err != nil {
		return nil, 0, empty, false, err
	}
	if !coarseTargetCut(meshbool.OpCut, cfg, cause) {
		return nil, 0, empty, false, nil
	}
	ancestry, ok := pairedCutSources(ctx, d, target, tool)
	if !ok {
		return nil, 0, empty, false, nil
	}
	span := producerID(3)
	firstTool := tool
	if ancestry.firstTool != nil {
		span, firstTool = 5, ancestry.firstTool
	}
	base := d.producerAt(ctx)
	if base < 0 || base > producerID(math.MaxInt)-span {
		return nil, 0, empty, false, nil
	}
	ectx, err := d.evalContext(ctx)
	if err != nil {
		return nil, 0, empty, false, err
	}
	hooks := booleanHooks(cfg)
	step := producerID(0)
	run := func(op meshbool.OperationKind, a, b *topo.Body, scale float64) (*topo.Body, error) {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		n, err := booleandispatch.BodyScaled(ectx, op, envOf(documentNode(d), base+step), a, b, hooks, scale)
		if err != nil {
			return nil, err
		}
		step++
		if len(n.OperationWarnings) != 0 {
			return nil, ErrUnsupported
		}
		return n, ctx.Err()
	}
	sources := [2]*topo.Body{bodyNode(ancestry.sources[0]), bodyNode(ancestry.sources[1])}
	var secondTool *topo.Body
	if ancestry.firstTool != nil {
		secondTool = bodyNode(tool)
	}
	n, err := booleandispatch.RunPairedCutPlan(ctx, sources, bodyNode(firstTool), secondTool, run)
	if err != nil {
		return pairedCutFailure(ctx, err)
	}
	if step != span {
		return nil, 0, empty, false, ErrBooleanFailed
	}
	body := bodyHandle(n)
	chord, _, err := booloperand.PairChord(ctx, bodyNode(target), bodyNode(tool))
	if err != nil {
		return pairedCutFailure(ctx, err)
	}
	mesh, _, err := tessellateBooleanOperand(ctx, body, chord)
	if err != nil {
		return pairedCutFailure(ctx, err)
	}
	volume, bound := body.n.Volume.Value.Base(), body.n.Volume.Bound.Base()
	if !mesh.BoundaryVerified() || !mesh.VolumeVerified() || bound < 0 || !(volume > bound) ||
		math.IsInf(volume, 0) || math.IsInf(bound, 0) {
		return nil, 0, empty, false, nil
	}
	return body, span, ancestry, true, ctx.Err()
}

func pairedCutFailure(ctx context.Context, err error) (*Body, producerID, pairedCutAncestry, bool, error) {
	if ctx.Err() != nil {
		return nil, 0, pairedCutAncestry{}, false, ctx.Err()
	}
	if errors.Is(err, context.Canceled) || errors.Is(err, context.DeadlineExceeded) || regroupSurfaces(err) {
		return nil, 0, pairedCutAncestry{}, false, err
	}
	return nil, 0, pairedCutAncestry{}, false, nil
}

// coarseTargetCut unwraps the private booleanConfig.matchingFaces field for
// booleandispatch's generic refusal classifier. Root owns the option codec.
func coarseTargetCut(op meshbool.OperationKind, cfg booleanConfig, cause error) bool {
	return booleandispatch.CoarseTargetCut(op, cfg.matchingFaces, cause)
}

// putBackUnion answers a Union that puts a Cut's tool back into its mesh result (lyingpair.PutBack). Root reads the Cut's
// operands from Document.producers. A Cut that moved an operand to close a gap is admitted too: the answer is built
// from the operands as recorded, and no moved shape enters it.
func putBackUnion(ctx context.Context, d *Document, a, b *Body) (*Body, bool, error) {
	source := historySourceIn(ctx, d)
	for _, pair := range [2][2]*Body{{a, b}, {b, a}} {
		cut := bodyNode(pair[0])
		op, in, ok := source.BooleanProducer(cut)
		if !ok || op != meshbool.OpCut {
			continue
		}
		ectx, err := d.evalContext(ctx)
		if err != nil {
			return nil, false, err
		}
		n, ok, err := lyingpair.PutBack(ectx, envOf(documentNode(d), d.producerAt(ctx)), cut, bodyNode(pair[1]), in[0], in[1])
		if err != nil || !ok {
			if err != nil {
				return nil, false, err
			}
			continue
		}
		return bodyHandle(n), true, nil
	}
	return nil, false, nil
}

// regroupBoolean tries the chain regroup for a refused two-body Boolean
// (agent-docs/prism-boolean-design.md Part R). ok=false means the caller returns cause
// unchanged. A non-nil error is cancellation or a surfaced invariant break. It stays
// in root because it reads Document.producers and maps BooleanError codes, both
// root-only.
func regroupBoolean(ctx context.Context, d *Document, op meshbool.OperationKind, a, b *Body,
	cfg booleanConfig, cause error) (*Body, producerID, bool, error) {
	if !errors.Is(cause, ErrUnsupported) || errors.Is(cause, context.Canceled) ||
		errors.Is(cause, context.DeadlineExceeded) || cfg.matchingFaces {
		return nil, 0, false, nil
	}
	if op == meshbool.OpUnion {
		if contact, ok := errors.AsType[*BooleanError](cause); ok && contact.Code == BooleanUnsupportedContact {
			if result, span, matched, err := regroupCommonStockUnion(ctx, d, a, b, cfg); matched || err != nil {
				return result, span, matched, err
			}
		}
	}
	var source boolchain.Source = historyProducers{d}
	if journal := unionFoldJournalOf(ctx, d); journal != nil {
		source = foldHistoryProducers{journal}
	}
	ectx, err := d.evalContext(ctx)
	if err != nil {
		return nil, 0, false, err
	}
	env := envOf(documentNode(d), d.producerAt(ctx))
	if chain, ok := boolchain.Flatten(op, bodyNode(a), bodyNode(b), source); ok {
		n, span, ok, err := booleandispatch.Regroup(ectx, chain, env, booleanHooks(cfg), regroupSurfaces)
		if err != nil {
			return nil, 0, false, err
		}
		if ok {
			return bodyHandle(n), span, true, nil
		}
	}
	if op != meshbool.OpUnion {
		return nil, 0, false, nil
	}
	chain, distance, ok := boolchain.FlattenShiftedUnion(bodyNode(a), bodyNode(b), source,
		func(result, a, b *topo.Body) bool { return booleaneval.TranslatedUnion(ectx, result, a, b) })
	if !ok {
		return nil, 0, false, ctx.Err()
	}
	n, span, ok, err := booleandispatch.RegroupShiftedUnion(ectx, chain, distance, env, booleanHooks(cfg),
		regroupSurfaces)
	if err != nil || !ok {
		return nil, 0, false, err
	}
	return bodyHandle(n), span, true, nil
}

// regroupCommonStockUnion supplies visible public history, the current
// producer identity and the Boolean hooks to the private common-stock plan.
func regroupCommonStockUnion(ctx context.Context, d *Document, a, b *Body, cfg booleanConfig) (*Body, producerID, bool, error) {
	if err := ctx.Err(); err != nil {
		return nil, 0, false, err
	}
	if _, suppressed := ctx.Value(operationHistorySuppressedKey{}).(*operationHistoryCapture); suppressed ||
		unionFoldJournalOf(ctx, d) != nil {
		return nil, 0, false, nil
	}
	if _, ok := bodyNode(a).ReadPayload().(facetedrecord.Payload); !ok {
		return nil, 0, false, nil
	}
	if _, ok := bodyNode(b).ReadPayload().(facetedrecord.Payload); !ok {
		return nil, 0, false, nil
	}
	base := d.producerAt(ctx)
	if base < 0 || base > producerID(math.MaxInt)-2 {
		return nil, 0, false, nil
	}
	h := d.historyAt(ctx)
	if h.madeAfter(a.public(), b.public()) {
		a, b = b, a
	}
	src := pairedHistorySource{h: h}
	stock, masks, ok := boolchain.CommonStock(src, bodyNode(a), bodyNode(b))
	if !ok {
		return nil, 0, false, nil
	}
	ectx, err := d.evalContext(ctx)
	if err != nil {
		return nil, 0, false, err
	}
	n, span, ok, err := booleandispatch.RegroupCommonStock(ectx, stock, masks, envOf(documentNode(d), base),
		booleanHooks(cfg), regroupSurfaces)
	if err != nil || !ok {
		return nil, 0, false, err
	}
	return bodyHandle(n), span, true, nil
}

// rimSplitRebuild retries a two-body Union that the local chain-depth gate refused on
// an operand's held facets: booleandispatch.RebuildUnionSplit rebuilds the recorded
// Union history beneath both operands with rim splitting on, then joins them
// (agent-docs/prism-boolean-design.md Part R, "Rim-split rebuild"). ok=false means
// the caller returns cause unchanged. A non-nil error is cancellation or a surfaced
// invariant break. It stays in root because it reads Document.producers through
// historyProducers and the document's rim-split option, and maps BooleanError codes
// (regroupSurfaces), all root-only.
func rimSplitRebuild(ctx context.Context, d *Document, op meshbool.OperationKind, a, b *Body,
	cfg booleanConfig, cause error) (*Body, producerID, bool, error) {
	if op != meshbool.OpUnion || cfg.matchingFaces || d.rimSplit || rimsplit.Of(ctx) {
		return nil, 0, false, nil
	}
	operand, ok := booleandispatch.CoarseHeldOperand(cause)
	if !ok {
		return nil, 0, false, nil
	}
	coarse := bodyNode(a)
	if operand == 1 {
		coarse = bodyNode(b)
	}
	var src boolchain.Source = historyProducers{d}
	if journal := unionFoldJournalOf(ctx, d); journal != nil {
		src = foldHistoryProducers{journal}
	}
	if _, _, ok := boolchain.Expandable(src, coarse); !ok {
		return nil, 0, false, nil
	}
	ectx, err := d.evalContext(ctx)
	if err != nil {
		return nil, 0, false, err
	}
	n, span, ok, err := booleandispatch.RebuildUnionSplit(ectx, bodyNode(a), bodyNode(b), src,
		envOf(documentNode(d), d.producerAt(ctx)), booleanHooks(cfg), regroupSurfaces)
	if err != nil || !ok {
		return nil, 0, false, err
	}
	return bodyHandle(n), span, true, nil
}

// regroupSurfaces reports whether a private step's error is an invariant break that
// must surface instead of falling back to the caller's refusal.
func regroupSurfaces(err error) bool {
	if be, ok := errors.AsType[*BooleanError](err); ok {
		return be.Code == BooleanEvaluatorFailure
	}
	return errors.Is(err, ErrBooleanFailed)
}

// historyProducers implements boolchain.Source over d's operation records.
type historyProducers struct{ d *Document }

// BooleanProducer reports the Cut, Union or Intersect record that produced n and its
// consumed inputs: a Cut's target then its tool, otherwise in recorded order.
func (h historyProducers) BooleanProducer(n *topo.Body) (meshbool.OperationKind, []*topo.Body, bool) {
	h.d.n.LiveMu.RLock()
	op := h.d.producers[bodyHandle(n)]
	h.d.n.LiveMu.RUnlock()
	return booleanHistoryOperation(n, op)
}

// RecordedProducer is BooleanProducer that charges budget for each input.
func (h historyProducers) RecordedProducer(budget *proofbound.WorkBudget, n *topo.Body) (meshbool.OperationKind, []*topo.Body, bool, error) {
	h.d.n.LiveMu.RLock()
	op := h.d.producers[bodyHandle(n)]
	h.d.n.LiveMu.RUnlock()
	return booleanHistoryInputs(budget.Step, n, op)
}

type foldHistoryProducers struct{ journal *unionFoldJournal }

// historySourceIn supplies the root-owned operation records for boolchain's view.
func historySourceIn(ctx context.Context, d *Document) boolchain.RecordedSource {
	if journal := unionFoldJournalOf(ctx, d); journal != nil {
		return foldHistoryProducers{journal}
	}
	return historyProducers{d}
}

func (h foldHistoryProducers) BooleanProducer(n *topo.Body) (meshbool.OperationKind, []*topo.Body, bool) {
	return booleanHistoryOperation(n, h.producer(n))
}

// RecordedProducer is BooleanProducer that charges budget for each input.
func (h foldHistoryProducers) RecordedProducer(budget *proofbound.WorkBudget, n *topo.Body) (meshbool.OperationKind, []*topo.Body, bool, error) {
	return booleanHistoryInputs(budget.Step, n, h.producer(n))
}

// producer is n's recorded operation, noted as read unless this fold staged n.
func (h foldHistoryProducers) producer(n *topo.Body) *Operation {
	body := bodyHandle(n)
	h.journal.historyMu.Lock()
	defer h.journal.historyMu.Unlock()
	op := h.journal.history.producers[body]
	if _, staged := h.journal.staged[body]; !staged {
		h.journal.readProducers[body] = op
	}
	return op
}

func booleanHistoryOperation(n *topo.Body, op *Operation) (meshbool.OperationKind, []*topo.Body, bool) {
	kind, in, ok, _ := booleanHistoryInputs(func() error { return nil }, n, op)
	return kind, in, ok
}

// booleanHistoryInputs reads the Boolean kind and consumed inputs of op, which made n, calling step
// before it reads each recorded input. The error is step's.
func booleanHistoryInputs(step func() error, n *topo.Body, op *Operation) (meshbool.OperationKind, []*topo.Body, bool, error) {
	if op == nil {
		return 0, nil, false, nil
	}
	var kind meshbool.OperationKind
	switch op.kind {
	case OperationCut:
		kind = meshbool.OpCut
	case OperationUnion:
		kind = meshbool.OpUnion
	case OperationIntersect:
		kind = meshbool.OpIntersect
	default:
		return 0, nil, false, nil
	}
	var in []*topo.Body
	for _, input := range op.inputs {
		if err := step(); err != nil {
			return 0, nil, false, err
		}
		if input.Use == InputConsumed {
			in = append(in, recordedSource(n, input.Body))
		}
	}
	if kind == meshbool.OpCut {
		if len(in) != 2 || op.inputs[0].Role != operationRoleTarget || op.inputs[1].Role != operationRoleTool {
			return 0, nil, false, nil
		}
	}
	return kind, in, true, nil
}

// SameSetProducer reports the source of n when n's producer denotes the same
// true solid as its one consumed input: a Refine, which moves no vertex and
// changes only the bound it publishes (refine.go), or a Transform whose motion
// was exactly the identity. The history walk of Verify reads n as that source
// (agent-docs/interference-design.md §3.2).
func (h historyProducers) SameSetProducer(n *topo.Body) (*topo.Body, bool) {
	h.d.n.LiveMu.RLock()
	defer h.d.n.LiveMu.RUnlock()
	op := h.d.producers[bodyHandle(n)]
	if op == nil || len(op.inputs) != 1 || len(op.outputs) != 1 || op.outputs[0] != bodyHandle(n) {
		return nil, false
	}
	switch op.kind {
	case OperationRefine:
	case OperationTransform, OperationQuarterTurn:
		if _, ok := h.d.identityPlacements[bodyHandle(n)]; !ok {
			return nil, false
		}
	default:
		return nil, false
	}
	in := op.inputs[0]
	if in.Body == nil || in.Use != InputConsumed || in.Role != operationRoleSource || in.Body.n.Doc != n.Doc {
		return nil, false
	}
	return recordedSource(n, in.Body), true
}

// PlacementMove reports the source of n when one Transform, quarter turn, mirror or copy produced it. A mirrored join is recorded as a
// mirror too, and pointquery tells it by its map.
func (h historyProducers) PlacementMove(n *topo.Body) (pointquery.Move, bool) {
	h.d.n.LiveMu.RLock()
	defer h.d.n.LiveMu.RUnlock()
	op := h.d.producers[bodyHandle(n)]
	if op == nil {
		return pointquery.Move{}, false
	}
	inputs, ok := op.eachOf(bodyHandle(n))
	if !ok || len(inputs) == 0 {
		return pointquery.Move{}, false
	}
	move := pointquery.Move{Mirrored: op.kind == OperationMirrored || op.kind == OperationMirroredCopy,
		Copied: op.kind == OperationCopy || op.kind == OperationMirroredCopy}
	in := inputs[0] // the source, before the body that a mirror plane names
	if !move.Mirrored && !move.Copied && !movesRigidly(op.kind) || in.Body == nil || in.Role != operationRoleSource ||
		in.Body.n.Doc != n.Doc {
		return pointquery.Move{}, false
	}
	move.Source = recordedSource(n, in.Body)
	return move, true
}

// SplitTarget reports the solid that n is a piece of when one Split produced n
// and no private shift or warning marks it. The piece lies in that solid and
// shares no interior with the Split's other pieces
// (agent-docs/interference-design.md §3.2).
func (h historyProducers) SplitTarget(n *topo.Body) (*topo.Body, bool) {
	h.d.n.LiveMu.RLock()
	defer h.d.n.LiveMu.RUnlock()
	op := h.d.producers[bodyHandle(n)]
	if op == nil || op.kind != OperationSplit || len(n.OperationWarnings) != 0 || n.PrivateShift != nil {
		return nil, false
	}
	target := op.inputs[0] // split records the target first
	return recordedSource(n, target.Body), true
}

// CutTarget reports the solid that n was cut from when one CutExtrude or
// CutRevolve of one body produced n and no private shift or warning marks it. n
// lies in that solid (agent-docs/interference-design.md §3.2).
func (h historyProducers) CutTarget(n *topo.Body) (*topo.Body, bool) {
	h.d.n.LiveMu.RLock()
	defer h.d.n.LiveMu.RUnlock()
	op := h.d.producers[bodyHandle(n)]
	if op == nil || op.kind != OperationCutExtrude && op.kind != OperationCutRevolve ||
		len(op.inputs) != 1 || len(op.outputs) != 1 || op.inputs[0].Use != InputConsumed ||
		len(n.OperationWarnings) != 0 || n.PrivateShift != nil {
		return nil, false
	}
	return recordedSource(n, op.inputs[0].Body), true
}

// ExactShiftProducer reports the source of n and the exact world translation
// when n is a direct copy made by CopyLiftTranslation: the true solid of n
// is the source's moved by exactly that vector. The operation record, the
// referenced source and the source's producer must all agree with the copy's
// lineage, and the copy must hold no private shift or operation warning. A
// copy made with CopyTransform or CopyRotation, a copy of a copy and a
// Transform of a copy are not read (agent-docs/interference-design.md §3.2).
func (h historyProducers) ExactShiftProducer(n *topo.Body) (*topo.Body, [3]*big.Rat, bool) {
	h.d.n.LiveMu.RLock()
	defer h.d.n.LiveMu.RUnlock()
	op := h.d.producers[bodyHandle(n)]
	if op == nil || op.kind != OperationCopy {
		return nil, [3]*big.Rat{}, false
	}
	inputs, ok := op.eachOf(bodyHandle(n))
	if !ok || len(inputs) != 1 {
		return nil, [3]*big.Rat{}, false
	}
	in := inputs[0]
	if in.Body == nil || in.Use != InputReferenced || in.Role != operationRoleSource || in.Body.n.Doc != n.Doc ||
		len(n.OperationWarnings) != 0 || n.PrivateShift != nil {
		return nil, [3]*big.Rat{}, false
	}
	payload, ok := n.ReadPayload().(facetedrecord.Payload)
	if !ok {
		return nil, [3]*big.Rat{}, false
	}
	lineage := payload.CopyLineage
	if lineage == nil || !lineage.Direct || lineage.Exact == nil || !lineage.Exact.IsTranslation() ||
		lineage.Source != recordedSource(n, in.Body) || lineage.SourceProducer != lineage.Source.Origin.Producer {
		return nil, [3]*big.Rat{}, false
	}
	return lineage.Source, lineage.Exact.Translation(), true
}

// madeAfter reports whether a was made after b: by a later operation, or as a
// later output of the same one.
func (h *OperationHistory) madeAfter(a, b *Body) bool {
	pa, pb := h.producers[a], h.producers[b]
	if pa != nil && pa == pb {
		return slices.Index(pa.outputs, a) > slices.Index(pa.outputs, b)
	}
	return slices.Index(h.operations, pa) > slices.Index(h.operations, pb)
}
