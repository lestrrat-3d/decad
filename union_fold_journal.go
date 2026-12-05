package decad

import (
	"context"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/topo"
)

type unionFoldJournalKey struct{}

type unionFoldEntry struct {
	operation *Operation
	output    *Body
	consumed  []*Body
	container *Container
	removed   *Body
}

// unionFoldJournal binds private pair builds to root-owned document history,
// handle liveness and container placement until the whole fold commits.
type unionFoldJournal struct {
	doc        *Document
	ids        *topo.IdentityJournal
	step       *topo.Step
	live       map[*Body]struct{}
	containers map[*Body]*Container
	tags       map[*Body]int
	history    *OperationHistory
	entries    []unionFoldEntry
	originals  []*Body
}

func unionFoldJournalOf(ctx context.Context, d *Document) *unionFoldJournal {
	journal, _ := ctx.Value(unionFoldJournalKey{}).(*unionFoldJournal)
	if journal == nil || journal.doc != d {
		return nil
	}
	return journal
}

// beginUnionFoldJournal snapshots the root-owned live, container and history
// views, and starts the internal identity source while LiveMu is held.
func beginUnionFoldJournal(ctx context.Context, d *Document, bodies []*Body) (context.Context, *unionFoldJournal, error) {
	inputs := make([]OperationInput, len(bodies))
	for i, body := range bodies {
		inputs[i] = OperationInput{Body: body, Role: operationRoleOperand, Use: InputConsumed}
	}
	step, err := d.stepGate(ctx, inputs, bodies)
	if err != nil {
		return ctx, nil, err
	}
	d.n.LiveMu.Lock()
	defer d.n.LiveMu.Unlock()
	for _, body := range bodies {
		if !slices.Contains(d.n.LiveSet, bodyNode(body)) {
			return ctx, nil, ErrRetiredBody
		}
		if step != nil {
			index, ok := d.n.StepTag[bodyNode(body)]
			if !ok || index != step.Index() {
				step.Run().Fail("a step consumed a body it did not build")
				return ctx, nil, fmt.Errorf("%w: a step consumed a body it did not build", ErrStepScope)
			}
		}
	}
	stageCtx, ids, err := d.n.BeginIdentityJournal(ctx)
	if err != nil {
		return ctx, nil, err
	}
	j := &unionFoldJournal{
		doc: d, ids: ids, step: step, history: d.historyAtLocked(ctx), originals: slices.Clone(bodies),
		live: make(map[*Body]struct{}), containers: make(map[*Body]*Container), tags: make(map[*Body]int),
	}
	for _, node := range d.n.LiveSet {
		if !d.n.VisibleLocked(ctx, node) {
			continue
		}
		body := bodyHandle(node)
		j.live[body] = struct{}{}
		j.containers[body] = d.bodyContainerLocked(node)
		if index, ok := d.n.StepTag[node]; ok {
			j.tags[body] = index
		}
	}
	return context.WithValue(stageCtx, unionFoldJournalKey{}, j), j, nil
}

func (j *unionFoldJournal) requireLive(body *Body) error {
	if body == nil {
		return fmt.Errorf("%w: a nil body names nothing to operate on", ErrDegenerate)
	}
	if body.n.Doc != &j.doc.n {
		return ErrForeignBody
	}
	if _, ok := j.live[body]; !ok {
		return ErrRetiredBody
	}
	return nil
}

func (j *unionFoldJournal) sameContainer(bodies []*Body) error {
	var first *Container
	for _, body := range bodies {
		if body == nil || body.n.Doc != &j.doc.n {
			continue
		}
		container := j.containers[body]
		if first == nil {
			first = container
		} else if first != container {
			return ErrCrossContainer
		}
	}
	return nil
}

func (j *unionFoldJournal) stepGate(inputs []OperationInput, consumed []*Body) error {
	if j.step == nil {
		return nil
	}
	for _, input := range inputs {
		if index, ok := j.tags[input.Body]; ok && index != j.step.Index() {
			j.step.Run().Fail("an input body was built by another step")
			return fmt.Errorf("%w: an input body was built by another step", ErrStepScope)
		}
	}
	for _, body := range consumed {
		if index, ok := j.tags[body]; !ok || index != j.step.Index() {
			j.step.Run().Fail("a step consumed a body it did not build")
			return fmt.Errorf("%w: a step consumed a body it did not build", ErrStepScope)
		}
	}
	return nil
}

// record prepares one ordinary Copy or Union publication using root operation
// records and the view's live and container state.
func (j *unionFoldJournal) record(ctx context.Context, c *Container, kind OperationKind, inputs []OperationInput,
	produced *Body, span producerID, consumed []*Body) error {
	operation := j.doc.operation(kind, inputs, produced)
	if err := j.doc.validateOperation(operation, consumed); err != nil {
		return err
	}
	if err := ctx.Err(); err != nil {
		return err
	}
	if err := j.ids.Err(); err != nil {
		return err
	}
	if err := j.stepGate(inputs, consumed); err != nil {
		return err
	}
	for _, body := range consumed {
		if err := j.requireLive(body); err != nil {
			return err
		}
	}
	if err := j.ids.AdvanceProducer(span); err != nil {
		return err
	}
	if c == nil && len(consumed) != 0 {
		c = j.containers[consumed[0]]
	}
	if result := j.doc.resultInOf(ctx); result != nil {
		c = result
	}
	if c == nil {
		c = j.doc.groups.root
	}
	for _, body := range consumed {
		delete(j.live, body)
		delete(j.containers, body)
	}
	j.live[produced] = struct{}{}
	j.containers[produced] = c
	if j.step != nil {
		j.tags[produced] = j.step.Index()
	}
	operation.step = stepIndex(j.step)
	stampOperationWarningKind(produced, kind)
	j.history.operations = append(j.history.operations, operation)
	j.history.producers[produced] = operation
	for _, input := range inputs {
		if input.Use == InputConsumed {
			j.history.consumers[input.Body] = append(j.history.consumers[input.Body], operation)
		}
	}
	j.entries = append(j.entries, unionFoldEntry{operation: operation, output: produced,
		consumed: slices.Clone(consumed), container: c})
	return nil
}

func (j *unionFoldJournal) remove(body *Body) {
	if _, ok := j.live[body]; !ok {
		return
	}
	delete(j.live, body)
	delete(j.containers, body)
	j.entries = append(j.entries, unionFoldEntry{removed: body})
}

// publish revalidates original handles under LiveMu and applies the prepared
// root-owned history and liveness updates in one identity publication.
func (j *unionFoldJournal) publish(ctx context.Context) error {
	d := j.doc
	d.n.LiveMu.Lock()
	defer d.n.LiveMu.Unlock()
	if err := ctx.Err(); err != nil {
		return err
	}
	for _, body := range j.originals {
		if !slices.Contains(d.n.LiveSet, bodyNode(body)) {
			return ErrRetiredBody
		}
		if j.step != nil {
			index, ok := d.n.StepTag[bodyNode(body)]
			if !ok || index != j.step.Index() {
				j.step.Run().Fail("a step consumed a body it did not build")
				return fmt.Errorf("%w: a step consumed a body it did not build", ErrStepScope)
			}
		}
	}
	return j.ids.Publish(func() {
		for _, entry := range j.entries {
			if entry.removed != nil {
				d.retire(entry.removed)
				continue
			}
			d.n.TagLocked(j.step, bodyNode(entry.output))
			for _, body := range entry.consumed {
				d.retire(body)
			}
			d.n.LiveSet = append(d.n.LiveSet, bodyNode(entry.output))
			d.placeLocked(bodyNode(entry.output), entry.container)
			d.appendOperationLocked(entry.operation)
		}
	})
}
