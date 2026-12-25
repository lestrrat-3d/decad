package decad

import (
	"context"
	"errors"
	"fmt"
	"maps"
	"math"
	"slices"
	"sync"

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

type unionFoldPublication struct {
	live       []*topo.Body
	operations []*Operation
	consumers  map[*Body][]*Operation
}

// unionFoldJournal binds private pair builds to root-owned document history,
// handle liveness and container placement until the whole fold commits.
type unionFoldJournal struct {
	doc                *Document
	root               *Container
	ids                *topo.IdentityJournal
	step               *topo.Step
	live               map[*Body]struct{}
	liveMu             sync.RWMutex
	order              []*topo.Body
	containers         map[*Body]*Container
	tags               map[*Body]int
	historyMu          sync.RWMutex
	history            *OperationHistory
	entries            []unionFoldEntry
	originals          []*Body
	originalContainers map[*Body]*Container
	readProducers      map[*Body]*Operation
	staged             map[*Body]struct{}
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
		if !slices.Contains(d.n.LiveSet, bodyIdentityNode(body)) {
			return ctx, nil, ErrRetiredBody
		}
		if step != nil {
			index, ok := d.n.StepTag[bodyIdentityNode(body)]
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
		originalContainers: make(map[*Body]*Container), readProducers: make(map[*Body]*Operation),
		staged: make(map[*Body]struct{}),
	}
	for _, node := range d.n.LiveSet {
		if !d.n.VisibleLocked(ctx, node) {
			continue
		}
		body := bodyHandle(node)
		j.live[body] = struct{}{}
		j.order = append(j.order, node)
		j.containers[body] = d.bodyContainerLocked(node)
		if index, ok := d.n.StepTag[node]; ok {
			j.tags[body] = index
		}
	}
	j.root = d.groups.root
	for _, body := range bodies {
		j.originalContainers[body] = j.containers[body]
		j.readProducers[body] = j.history.producers[body]
	}
	stageCtx = topo.WithLiveView(stageCtx, &d.n, j)
	return context.WithValue(stageCtx, unionFoldJournalKey{}, j), j, nil
}

// LiveNodes returns the staged live set for internal Boolean admission reads.
func (j *unionFoldJournal) LiveNodes() []*topo.Body {
	j.liveMu.RLock()
	defer j.liveMu.RUnlock()
	return slices.Clone(j.order)
}

func (j *unionFoldJournal) requireLive(body *Body) error {
	if body == nil {
		return fmt.Errorf("%w: a nil body names nothing to operate on", ErrDegenerate)
	}
	if body.n.Doc != &j.doc.n {
		return ErrForeignBody
	}
	j.liveMu.RLock()
	_, ok := j.live[body.public()]
	j.liveMu.RUnlock()
	if !ok {
		return ErrRetiredBody
	}
	return nil
}

func (j *unionFoldJournal) sameContainer(bodies []*Body) error {
	j.liveMu.RLock()
	defer j.liveMu.RUnlock()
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

func (j *unionFoldJournal) bodyContainer(body *Body) *Container {
	j.liveMu.RLock()
	defer j.liveMu.RUnlock()
	return j.containers[body]
}

// historySnapshot binds history readers to the private operations and records
// their source dependencies for the root-owned publication check.
func (j *unionFoldJournal) historySnapshot() *OperationHistory {
	j.historyMu.Lock()
	defer j.historyMu.Unlock()
	h := &OperationHistory{doc: j.history.doc, operations: slices.Clone(j.history.operations),
		producers: maps.Clone(j.history.producers), consumers: make(map[*Body][]*Operation, len(j.history.consumers))}
	for body, op := range j.history.producers {
		if _, staged := j.staged[body]; !staged {
			j.readProducers[body] = op
		}
	}
	for body, operations := range j.history.consumers {
		h.consumers[body] = slices.Clone(operations)
	}
	return h
}

func (j *unionFoldJournal) stepGate(inputs []OperationInput, consumed []*Body) error {
	if j.step == nil {
		return nil
	}
	j.liveMu.RLock()
	defer j.liveMu.RUnlock()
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
	resultContainer := j.doc.resultInOf(ctx)
	if err := j.ids.LockMutation(ctx); err != nil {
		return err
	}
	defer j.ids.UnlockMutation()
	if err := j.stepGate(inputs, consumed); err != nil {
		return err
	}
	for _, body := range consumed {
		if err := j.requireLive(body); err != nil {
			return err
		}
	}
	if err := j.ids.AdvanceProducerLocked(ctx, span); err != nil {
		return err
	}
	j.liveMu.Lock()
	if c == nil && len(consumed) != 0 {
		c = j.containers[consumed[0]]
	}
	if resultContainer != nil {
		c = resultContainer
	}
	if c == nil {
		c = j.root
	}
	for _, body := range consumed {
		delete(j.live, body)
		delete(j.containers, body)
	}
	for _, body := range consumed {
		j.order = slices.DeleteFunc(j.order, func(node *topo.Body) bool { return node == bodyIdentityNode(body) })
	}
	j.order = append(j.order, bodyIdentityNode(produced))
	j.live[produced] = struct{}{}
	j.containers[produced] = c
	if j.step != nil {
		j.tags[produced] = j.step.Index()
	}
	j.liveMu.Unlock()
	operation.step = stepIndex(j.step)
	stampOperationWarningKind(produced, kind)
	j.historyMu.Lock()
	j.staged[produced] = struct{}{}
	j.history.operations = append(j.history.operations, operation)
	j.history.producers[produced] = operation
	for _, input := range inputs {
		if input.Use == InputConsumed {
			j.history.consumers[input.Body] = append(j.history.consumers[input.Body], operation)
		}
	}
	j.historyMu.Unlock()
	j.entries = append(j.entries, unionFoldEntry{operation: operation, output: produced,
		consumed: slices.Clone(consumed), container: c})
	return nil
}

func (j *unionFoldJournal) remove(ctx context.Context, body *Body) error {
	body = body.public()
	if err := j.ids.LockMutation(ctx); err != nil {
		return err
	}
	defer j.ids.UnlockMutation()
	j.liveMu.Lock()
	defer j.liveMu.Unlock()
	if err := ctx.Err(); err != nil {
		return err
	}
	if _, ok := j.live[body]; !ok {
		return nil
	}
	delete(j.live, body)
	delete(j.containers, body)
	j.order = slices.DeleteFunc(j.order, func(node *topo.Body) bool { return node == bodyIdentityNode(body) })
	j.entries = append(j.entries, unionFoldEntry{removed: body})
	return nil
}

// publish revalidates original handles under LiveMu and applies the prepared
// root-owned history and liveness updates in one identity publication.
func (j *unionFoldJournal) publish(ctx context.Context) error {
	d := j.doc
	if err := ctx.Err(); err != nil {
		return err
	}
	done := ctx.Done()
	if !j.ids.LockPublication(done) {
		if err := ctx.Err(); err != nil {
			return err
		}
		return context.Canceled
	}
	d.n.LiveMu.Lock()
	err := j.publishLocked(done) //nolint:contextcheck // The done channel avoids calling ctx under LiveMu.
	d.n.LiveMu.Unlock()
	j.ids.UnlockPublication()
	if errors.Is(err, topo.ErrIdentityJournalCanceled) {
		if err := ctx.Err(); err != nil {
			return err
		}
		return context.Canceled
	}
	return err
}

func (j *unionFoldJournal) publishLocked(done <-chan struct{}) error {
	d := j.doc
	if err := j.stepGateLocked(); err != nil {
		return err
	}
	j.historyMu.RLock()
	for body, operation := range j.readProducers {
		if d.producers[body] != operation {
			j.historyMu.RUnlock()
			return fmt.Errorf("%w: a source operation changed during Union", ErrUnsupported)
		}
	}
	j.historyMu.RUnlock()
	publication, err := j.preparePublicationLocked()
	if err != nil {
		return err
	}
	return j.ids.Publish(done, func() {
		d.n.LiveSet = publication.live
		d.operations = publication.operations
		for _, entry := range j.entries {
			if entry.removed != nil {
				delete(d.groups.ofBody, bodyIdentityNode(entry.removed))
				continue
			}
			d.n.TagLocked(j.step, bodyIdentityNode(entry.output))
			for _, body := range entry.consumed {
				delete(d.groups.ofBody, bodyIdentityNode(body))
			}
			d.placeLocked(bodyIdentityNode(entry.output), entry.container)
			d.producers[entry.output] = entry.operation
		}
		maps.Copy(d.consumers, publication.consumers)
	})
}

// preparePublicationLocked builds the replacement slices that root readers
// consume. LiveMu is held, so other steps' completed work is included.
func (j *unionFoldJournal) preparePublicationLocked() (unionFoldPublication, error) {
	d := j.doc
	if len(j.entries) > math.MaxInt-len(d.n.LiveSet) || len(j.entries) > math.MaxInt-len(d.operations) {
		return unionFoldPublication{}, fmt.Errorf("%w: the Union journal is too large", ErrUnsupported)
	}
	p := unionFoldPublication{
		live:       make([]*topo.Body, len(d.n.LiveSet), len(d.n.LiveSet)+len(j.entries)),
		operations: make([]*Operation, len(d.operations), len(d.operations)+len(j.entries)),
		consumers:  make(map[*Body][]*Operation),
	}
	copy(p.live, d.n.LiveSet)
	copy(p.operations, d.operations)
	for _, entry := range j.entries {
		if entry.removed != nil {
			p.live = slices.DeleteFunc(p.live, func(node *topo.Body) bool { return node == bodyIdentityNode(entry.removed) })
			continue
		}
		for _, body := range entry.consumed {
			p.live = slices.DeleteFunc(p.live, func(node *topo.Body) bool { return node == bodyIdentityNode(body) })
		}
		p.live = append(p.live, bodyIdentityNode(entry.output))
		p.operations = append(p.operations, entry.operation)
		for i, input := range entry.operation.inputs {
			if input.Use != InputConsumed {
				continue
			}
			duplicate := false
			for _, earlier := range entry.operation.inputs[:i] {
				if earlier.Use == InputConsumed && earlier.Body == input.Body {
					duplicate = true
					break
				}
			}
			if duplicate {
				continue
			}
			consumers, ok := p.consumers[input.Body]
			if !ok {
				consumers = slices.Clone(d.consumers[input.Body])
			}
			p.consumers[input.Body] = append(consumers, entry.operation)
		}
	}
	return p, nil
}

// stepGateLocked rechecks consumed sources while the root LiveMu is held.
func (j *unionFoldJournal) stepGateLocked() error {
	d := j.doc
	for _, body := range j.originals {
		if !slices.Contains(d.n.LiveSet, bodyIdentityNode(body)) {
			return ErrRetiredBody
		}
		if d.bodyContainerLocked(bodyIdentityNode(body)) != j.originalContainers[body] {
			return ErrCrossContainer
		}
		if j.step != nil {
			index, ok := d.n.StepTag[bodyIdentityNode(body)]
			if !ok || index != j.step.Index() {
				j.step.Run().Fail("a step consumed a body it did not build")
				return fmt.Errorf("%w: a step consumed a body it did not build", ErrStepScope)
			}
		}
	}
	return nil
}
