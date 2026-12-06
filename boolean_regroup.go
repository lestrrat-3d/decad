package decad

import (
	"context"
	"errors"
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boolchain"
	"github.com/lestrrat-3d/decad/internal/booleandispatch"
	"github.com/lestrrat-3d/decad/internal/booleaneval"
	"github.com/lestrrat-3d/decad/internal/booloperand"
	"github.com/lestrrat-3d/decad/internal/exactcut"
	"github.com/lestrrat-3d/decad/internal/exactunion"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/loftrecord"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/rimsplit"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/sketch/geom"
)

type pairedCutAncestry struct {
	sources      [2]*Body
	firstTool    *Body
	union, prior *Operation
}

// exactCutHistory binds a live second Cut to the actual first Cut and the
// immutable producers of its stock and tools. It does not certify their
// geometry or authorize publication of an exact Cut result.
type exactCutHistory struct {
	stock, firstTool, secondTool      *Body
	prior, stockOp, firstOp, secondOp *Operation
}

func (h exactCutHistory) producers() exactcut.SourceProducers {
	return exactcut.SourceProducers{
		Stock: h.stock.n.Origin.Producer, FirstTool: h.firstTool.n.Origin.Producer, SecondTool: h.secondTool.n.Origin.Producer,
	}
}

// exactCutHistoryLocked reads Document.producers and operation identity seals
// under LiveMu; source geometry and final publication need separate checks.
func exactCutHistoryLocked(ctx context.Context, d *Document, target, tool *Body) (exactCutHistory, bool) {
	var empty exactCutHistory
	if ctx == nil || ctx.Err() != nil || d == nil || target == nil || tool == nil || target == tool ||
		target.n.Doc != &d.n || tool.n.Doc != &d.n ||
		!slices.Contains(d.n.LiveSet, &target.n) || !slices.Contains(d.n.LiveSet, &tool.n) {
		return empty, false
	}
	if _, suppressed := ctx.Value(operationHistorySuppressedKey{}).(*operationHistoryCapture); suppressed {
		return empty, false
	}
	if unionFoldJournalOf(ctx, d) != nil {
		return empty, false
	}
	h := d.historyAtLocked(ctx)
	source := pairedHistorySource{h: h}
	if !source.authenticated(target) || !source.authenticated(tool) {
		return empty, false
	}
	kind, inputs, ok := boolchain.Expandable(source, &target.n)
	if !ok || kind != meshbool.OpCut || len(inputs) != 2 {
		return empty, false
	}
	stock, firstTool := bodyHandle(inputs[0]), bodyHandle(inputs[1])
	if stock == firstTool || stock == tool || firstTool == tool {
		return empty, false
	}
	return exactCutHistory{stock: stock, firstTool: firstTool, secondTool: tool, prior: h.producers[target],
		stockOp: h.producers[stock], firstOp: h.producers[firstTool], secondOp: h.producers[tool]}, ctx.Err() == nil
}

// exactCutHistoryOf takes the live/history snapshot under the document lock.
func exactCutHistoryOf(ctx context.Context, d *Document, target, tool *Body) (exactCutHistory, bool) {
	if d == nil {
		return exactCutHistory{}, false
	}
	d.n.LiveMu.RLock()
	defer d.n.LiveMu.RUnlock()
	return exactCutHistoryLocked(ctx, d, target, tool)
}

// captureExactCutSources binds Document.producers to the internal source
// replay. A later publication must recheck this history under LiveMu.
func captureExactCutSources(ctx context.Context, d *Document, target, tool *Body, op *geom.ExactOperation) (*exactcut.Snapshot, exactCutHistory, error) {
	var empty exactCutHistory
	if ctx == nil || d == nil || op == nil {
		return nil, empty, ErrUnsupported
	}
	if err := ctx.Err(); err != nil {
		return nil, empty, err
	}
	history, ok := exactCutHistoryOf(ctx, d, target, tool)
	if !ok || history.stockOp.kind != OperationSolidFromMesh || history.firstOp.kind != OperationExtrude || history.secondOp.kind != OperationExtrude {
		return nil, empty, ErrUnsupported
	}
	snapshot, err := exactunion.CaptureChained(ctx, op, &history.stock.n, &history.firstTool.n, &history.secondTool.n)
	if err != nil {
		return nil, empty, err
	}
	current, ok := exactCutHistoryOf(ctx, d, target, tool)
	if err := ctx.Err(); err != nil {
		snapshot.Close()
		return nil, empty, err
	}
	if !ok || current != history {
		snapshot.Close()
		return nil, empty, ErrUnsupported
	}
	return snapshot, history, nil
}

type exactCutStage struct {
	body, target, tool     *Body
	history                exactCutHistory
	container, destination *Container
	producer               producerID
}

// stageExactCutRefusal is the private fallback after an ordinary contact
// refusal. A source or geometry miss leaves the original refusal available to
// the caller. Cancellation and evaluator failures surface independently.
func stageExactCutRefusal(ctx context.Context, d *Document, target, tool *Body, cfg booleanConfig, cause error) (exactCutStage, error) {
	var empty exactCutStage
	if err := ctx.Err(); err != nil {
		return empty, err
	}
	contact, ok := errors.AsType[*BooleanError](cause)
	if cfg.matchingFaces || !ok || contact.op != meshbool.OpCut ||
		contact.Code != BooleanUnsupportedContact || !errors.Is(cause, ErrUnsupported) {
		return empty, nil
	}
	op, err := geom.NewExactOperation(ctx, geom.ExactLimits{Work: 1 << 34, Records: 1 << 24, Bytes: 1 << 29})
	if err != nil {
		return empty, err
	}
	stage, err := stageExactCut(ctx, d, target, tool, op)
	closeErr := op.Close()
	if ctxErr := ctx.Err(); ctxErr != nil {
		return empty, ctxErr
	}
	if closeErr != nil {
		return empty, fmt.Errorf("%w: exact Cut operation did not close: %w", ErrBooleanFailed, closeErr)
	}
	if err != nil {
		if regroupSurfaces(err) {
			return empty, err
		}
		return empty, nil
	}
	return stage, nil
}

// stageExactCut binds the prepared geometry to the root's operand history,
// container and next producer ID. The stage remains outside the document.
func stageExactCut(ctx context.Context, d *Document, target, tool *Body, op *geom.ExactOperation) (exactCutStage, error) {
	var stage exactCutStage
	snapshot, history, err := captureExactCutSources(ctx, d, target, tool, op)
	if err != nil {
		return stage, err
	}
	defer snapshot.Close()
	d.n.LiveMu.RLock()
	container := d.groups.ofBody[&target.n]
	sameContainer := container == d.groups.ofBody[&tool.n]
	producer := d.producerAt(ctx)
	d.n.LiveMu.RUnlock()
	if !sameContainer {
		return stage, ErrCrossContainer
	}
	if producer < 0 || producer == math.MaxInt {
		return stage, ErrUnsupported
	}
	result, err := exactcut.PrepareResult(ctx, op, snapshot)
	if err != nil {
		return stage, err
	}
	node, err := result.StageBody(ctx, envOf(documentNode(d), producer), history.producers())
	if err != nil {
		return stage, err
	}
	if err := ctx.Err(); err != nil {
		return stage, err
	}
	return exactCutStage{body: bodyHandle(node), target: target, tool: tool, history: history,
		container: container, destination: d.resultInOf(ctx), producer: producer}, nil
}

// commitExactCutStage owns the locked transition for the prepared Cut. It
// checks the current root operation seals and container state before advancing
// the producer counter or changing any live body.
func commitExactCutStage(ctx context.Context, d *Document, stage exactCutStage) error {
	if err := ctx.Err(); err != nil {
		return err
	}
	if stage.body == nil || stage.body.n.Doc != &d.n || stage.body.n.Origin.Producer != stage.producer {
		return ErrBooleanFailed
	}
	payload, ok := stage.body.n.Payload.(exactcut.ResultPayload)
	if !ok {
		return ErrBooleanFailed
	}
	consumed := []*Body{stage.target, stage.tool}
	inputs := operationInputsForBoolean(meshbool.OpCut, stage.target, stage.tool)
	operation := d.operation(OperationCut, inputs, stage.body)
	if err := d.validateOperation(operation, consumed); err != nil {
		return err
	}
	step, err := d.stepGate(ctx, inputs, consumed)
	if err != nil {
		return err
	}
	if step != nil {
		if err := step.BeginMutation(); err != nil {
			return err
		}
		defer step.EndMutation()
	}
	d.n.LiveMu.Lock()
	defer d.n.LiveMu.Unlock()
	current, ok := exactCutHistoryLocked(ctx, d, stage.target, stage.tool)
	if err := ctx.Err(); err != nil {
		return err
	}
	if !ok || current != stage.history || !payload.MatchesProducers(current.producers()) || d.producerAt(ctx) != stage.producer ||
		d.groups.ofBody[&stage.target.n] != stage.container || d.groups.ofBody[&stage.tool.n] != stage.container ||
		d.resultInOf(ctx) != stage.destination {
		return ErrBooleanFailed
	}
	if err := d.advanceProducer(ctx, 1); err != nil {
		return err
	}
	operation.step = stepIndex(step)
	d.n.TagLocked(step, &stage.body.n)
	dest := d.destinationLocked(ctx, nil, consumed)
	d.retire(stage.target)
	d.retire(stage.tool)
	d.n.LiveSet = append(d.n.LiveSet, &stage.body.n)
	d.placeLocked(&stage.body.n, dest)
	stampOperationWarningKind(stage.body, OperationCut)
	d.appendOperationLocked(operation)
	return nil
}

// pairedCutSources authenticates the exact public operations whose set identity
// permits the private plan. The snapshot owns the producer map and operations.
func pairedCutSources(ctx context.Context, d *Document, target, tool *Body) (pairedCutAncestry, bool) {
	if _, suppressed := ctx.Value(operationHistorySuppressedKey{}).(*operationHistoryCapture); suppressed {
		return pairedCutAncestry{}, false
	}
	if d.requireLiveIn(ctx, target) != nil || d.requireLiveIn(ctx, tool) != nil || target == tool {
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
	kind, inputs, ok := boolchain.Expandable(src, &target.n)
	if !ok {
		return result, false
	}
	unionBody := target
	if kind == meshbool.OpCut {
		if len(inputs) != 2 {
			return result, false
		}
		unionBody, result.firstTool = bodyHandle(inputs[0]), bodyHandle(inputs[1])
		result.prior = h.producers[target]
		if !src.authenticated(result.firstTool) {
			return pairedCutAncestry{}, false
		}
		kind, inputs, ok = boolchain.Expandable(src, &unionBody.n)
	}
	if !ok || kind != meshbool.OpUnion || len(inputs) != 2 {
		return pairedCutAncestry{}, false
	}
	result.union = h.producers[unionBody]
	result.sources = [2]*Body{bodyHandle(inputs[0]), bodyHandle(inputs[1])}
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
	inputs := operationInputsForBoolean(meshbool.OpCut, target, tool)
	operation := d.operation(OperationCut, inputs, body)
	if err := d.validateOperation(operation, []*Body{target, tool}); err != nil {
		return err
	}
	if err := ctx.Err(); err != nil {
		return err
	}
	st, err := d.stepGate(ctx, inputs, []*Body{target, tool})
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
	if !slices.Contains(d.n.LiveSet, &target.n) || !slices.Contains(d.n.LiveSet, &tool.n) ||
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
	d.n.TagLocked(st, &body.n)
	dest := d.destinationLocked(ctx, nil, []*Body{target, tool})
	d.retire(target)
	d.retire(tool)
	d.n.LiveSet = append(d.n.LiveSet, &body.n)
	d.placeLocked(&body.n, dest)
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
	if _, ok := tool.n.Payload.(facetedrecord.Payload); !ok {
		return ctx
	}
	var op *Operation
	if journal := unionFoldJournalOf(ctx, d); journal != nil {
		op = journal.historySnapshot().producers[tool]
	} else {
		d.n.LiveMu.RLock()
		op = d.producers[tool]
		d.n.LiveMu.RUnlock()
	}
	isUnion := false
	if op != nil && op.kind == OperationUnion && len(op.inputs) == 2 && op.inputs[0].Body != nil && op.inputs[1].Body != nil {
		_, firstLoft := op.inputs[0].Body.n.Payload.(loftrecord.Payload)
		_, secondLoft := op.inputs[1].Body.n.Payload.(loftrecord.Payload)
		_, firstPrism := op.inputs[0].Body.n.Payload.(prismrecord.Payload)
		_, secondPrism := op.inputs[1].Body.n.Payload.(prismrecord.Payload)
		isUnion = firstLoft && secondPrism || secondLoft && firstPrism
	}
	if !isUnion {
		return ctx
	}
	source := pairedHistorySource{h: d.historyAt(ctx)}
	if !source.authenticated(tool) {
		return ctx
	}
	kind, inputs, ok := boolchain.Expandable(source, &tool.n)
	if !ok || kind != meshbool.OpUnion || len(inputs) != 2 {
		return ctx
	}
	for i := range 2 {
		if _, ok := inputs[i].Payload.(loftrecord.Payload); !ok {
			continue
		}
		if _, ok := inputs[1-i].Payload.(prismrecord.Payload); ok {
			return booleaneval.WithLoftUnionSource(ctx, &tool.n, inputs[i], inputs[1-i])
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
	kind, inputs, ok := boolchain.Expandable(source, &target.n)
	if !ok || kind != meshbool.OpCut || len(inputs) != 2 {
		return loftContinuationAncestry{}, false
	}
	if _, ok := inputs[1].Payload.(loftrecord.Payload); !ok {
		return loftContinuationAncestry{}, false
	}
	if _, ok := tool.n.Payload.(prismrecord.Payload); !ok {
		return loftContinuationAncestry{}, false
	}
	return loftContinuationAncestry{stock: bodyHandle(inputs[0]), loft: bodyHandle(inputs[1]), prior: h.producers[target]}, true
}

// loftCutContinuation binds authenticated public history to the node-only
// two-step plan in booleandispatch. It does not publish either private step.
func loftCutContinuation(ctx context.Context, d *Document, target, tool *Body, cfg booleanConfig) (*Body, loftContinuationAncestry, bool, error) {
	var empty loftContinuationAncestry
	if _, suppressed := ctx.Value(operationHistorySuppressedKey{}).(*operationHistoryCapture); suppressed {
		return nil, empty, false, nil
	}
	if _, ok := target.n.Payload.(facetedrecord.Payload); !ok {
		return nil, empty, false, nil
	}
	if _, ok := tool.n.Payload.(prismrecord.Payload); !ok {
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
		&ancestry.stock.n, &ancestry.loft.n, &tool.n, booleanHooks(cfg), regroupSurfaces)
	if err != nil || !ok {
		return nil, empty, false, err
	}
	return bodyHandle(n), ancestry, true, nil
}

// commitLoftContinuation rechecks the history and public inputs before
// publishing the requested Cut with the private plan's producer span.
func commitLoftContinuation(ctx context.Context, d *Document, target, tool, body *Body, base producerID,
	ancestry loftContinuationAncestry) error {
	inputs := operationInputsForBoolean(meshbool.OpCut, target, tool)
	operation := d.operation(OperationCut, inputs, body)
	if err := d.validateOperation(operation, []*Body{target, tool}); err != nil {
		return err
	}
	if err := ctx.Err(); err != nil {
		return err
	}
	st, err := d.stepGate(ctx, inputs, []*Body{target, tool})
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
	if !slices.Contains(d.n.LiveSet, &target.n) || !slices.Contains(d.n.LiveSet, &tool.n) || d.producerAt(ctx) != base {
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
	d.n.TagLocked(st, &body.n)
	dest := d.destinationLocked(ctx, nil, []*Body{target, tool})
	d.retire(target)
	d.retire(tool)
	d.n.LiveSet = append(d.n.LiveSet, &body.n)
	d.placeLocked(&body.n, dest)
	stampOperationWarningKind(body, OperationCut)
	d.appendOperationLocked(operation)
	return nil
}

func (s pairedHistorySource) authenticated(body *Body) bool {
	if body == nil || body.n.Doc != s.h.doc {
		return false
	}
	op := s.h.producers[body]
	return op != nil && op.doc == s.h.doc && op.matchesIdentitySeal() && slices.Contains(s.h.operations, op) &&
		len(op.outputs) == 1 && op.outputs[0] == body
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
		inputs = append(inputs, &input.Body.n)
	}
	return kind, inputs, true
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
	sources := [2]*topo.Body{&ancestry.sources[0].n, &ancestry.sources[1].n}
	var secondTool *topo.Body
	if ancestry.firstTool != nil {
		secondTool = &tool.n
	}
	n, err := booleandispatch.RunPairedCutPlan(ctx, sources, &firstTool.n, secondTool, run)
	if err != nil {
		return pairedCutFailure(ctx, err)
	}
	if step != span {
		return nil, 0, empty, false, ErrBooleanFailed
	}
	body := bodyHandle(n)
	chord, _, err := booloperand.PairChord(ctx, &target.n, &tool.n)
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
	var source boolchain.Source = historyProducers{d}
	if journal := unionFoldJournalOf(ctx, d); journal != nil {
		source = foldHistoryProducers{journal}
	}
	chain, ok := boolchain.Flatten(op, &a.n, &b.n, source)
	if !ok {
		return nil, 0, false, nil
	}
	ectx, err := d.evalContext(ctx)
	if err != nil {
		return nil, 0, false, err
	}
	n, span, ok, err := booleandispatch.Regroup(ectx, chain, envOf(documentNode(d), d.producerAt(ctx)),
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
	coarse := &a.n
	if operand == 1 {
		coarse = &b.n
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
	n, span, ok, err := booleandispatch.RebuildUnionSplit(ectx, &a.n, &b.n, src,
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
	return booleanHistoryOperation(op)
}

type foldHistoryProducers struct{ journal *unionFoldJournal }

// historySourceIn supplies the root-owned operation records for boolchain's view.
func historySourceIn(ctx context.Context, d *Document) boolchain.Source {
	if journal := unionFoldJournalOf(ctx, d); journal != nil {
		return foldHistoryProducers{journal}
	}
	return historyProducers{d}
}

func (h foldHistoryProducers) BooleanProducer(n *topo.Body) (meshbool.OperationKind, []*topo.Body, bool) {
	body := bodyHandle(n)
	h.journal.historyMu.Lock()
	defer h.journal.historyMu.Unlock()
	op := h.journal.history.producers[body]
	if _, staged := h.journal.staged[body]; !staged {
		h.journal.readProducers[body] = op
	}
	return booleanHistoryOperation(op)
}

func booleanHistoryOperation(op *Operation) (meshbool.OperationKind, []*topo.Body, bool) {
	if op == nil {
		return 0, nil, false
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
		return 0, nil, false
	}
	var in []*topo.Body
	for _, input := range op.inputs {
		if input.Use == InputConsumed {
			in = append(in, &input.Body.n)
		}
	}
	if kind == meshbool.OpCut {
		if len(in) != 2 || op.inputs[0].Role != operationRoleTarget || op.inputs[1].Role != operationRoleTool {
			return 0, nil, false
		}
	}
	return kind, in, true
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
	case OperationTransform:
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
	return &in.Body.n, true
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
	if op == nil || op.kind != OperationCopy || len(op.inputs) != 1 || len(op.outputs) != 1 ||
		op.outputs[0] != bodyHandle(n) {
		return nil, [3]*big.Rat{}, false
	}
	in := op.inputs[0]
	if in.Body == nil || in.Use != InputReferenced || in.Role != operationRoleSource || in.Body.n.Doc != n.Doc ||
		len(n.OperationWarnings) != 0 || n.PrivateShift != nil {
		return nil, [3]*big.Rat{}, false
	}
	payload, ok := n.Payload.(facetedrecord.Payload)
	if !ok {
		return nil, [3]*big.Rat{}, false
	}
	lineage := payload.CopyLineage
	if lineage == nil || !lineage.Direct || lineage.Exact == nil || !lineage.Exact.IsTranslation() ||
		lineage.Source != &in.Body.n || lineage.SourceProducer != lineage.Source.Origin.Producer {
		return nil, [3]*big.Rat{}, false
	}
	return lineage.Source, lineage.Exact.Translation(), true
}
