package decad

import (
	"context"
	"fmt"
	"maps"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boolupstream"
	"github.com/lestrrat-3d/decad/internal/exactrotation"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/massdispatch"
	"github.com/lestrrat-3d/decad/internal/opcommand"
	"github.com/lestrrat-3d/decad/internal/parambind"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolvecontactmemo"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/sketch/param"
	"github.com/lestrrat-3d/units"
	"github.com/lestrrat-go/option/v3"
)

// Document is the mutable root of a model: it owns the live body set and the
// producer identities used for topology provenance. It is immediate-mode —
// the caller's Go function is the feature tree (core §6) — and it is NOT
// safe for concurrent mutation (core §12), with one guarded exception: the
// live body set sits behind its node's LiveMu, so Bodies, Remove and Verify may run
// concurrently with one another. The bodies it hands out are immutable and
// safe to read from anywhere.
type Document struct {
	// n is the node data internal packages read and build (internal/topo).
	n topo.Document
	// gapReach is the gap tolerance in millimetres its operations carry
	// (gap_tolerance.go), and gapErr the error an invalid option named.
	gapReach float64
	gapErr   error
	// chainTol is the chain tolerance in millimetres its booleans carry
	// (chain_tolerance.go), and chainErr the error an invalid option named.
	chainTol float64
	chainErr error
	// rimSplit is whether its mesh booleans split pieces beside their rims
	// (rim_split.go).
	rimSplit bool
	// params is the parameter table Param and Expr read (params.go), and
	// ledger the reads they have made.
	params *param.Table
	ledger parambind.Ledger
	// groups is the container tree and the placement of its members
	// (container.go), guarded by the node's LiveMu.
	groups containerState
	// operations and their indexes are published under n.LiveMu with body
	// retirement and registration.
	operations       []*Operation
	producers        map[*Body]*Operation
	consumers        map[*Body][]*Operation
	circleBuilds     map[*Body]*prismrecord.CircleBuildWitness
	circlePlacements map[*Body]*circlePlacementWitness
	// identityPlacements names the Transform results whose motion was exactly
	// the identity, so each denotes its source's own set (SameSetProducer).
	identityPlacements map[*Body]struct{}
	revolveContact     revolvecontactmemo.Memo // Replays the original contact verdict and charges.
}

// DocumentOption configures New. WithGapTolerance, ExactOnly,
// WithChainTolerance, WithRimSplit and WithParams are its options. An option from another package cannot implement this sealed tier.
type DocumentOption interface {
	option.Interface
	documentOption()
}

// New returns an empty document.
func New(opts ...DocumentOption) *Document {
	d := bornDocument(&Document{})
	d.producers = make(map[*Body]*Operation)
	d.consumers = make(map[*Body][]*Operation)
	d.circleBuilds = make(map[*Body]*prismrecord.CircleBuildWitness)
	d.circlePlacements = make(map[*Body]*circlePlacementWitness)
	d.gapReach, d.gapErr = gapReachOf(opts)
	d.chainTol, d.chainErr = chainToleranceOf(opts)
	d.rimSplit = rimSplitOf(opts)
	d.params = paramsOf(opts)
	return d
}

// Bodies returns the live bodies — the model as it stands. The slice is a
// copy; the elements are the live (immutable) bodies.
func (d *Document) Bodies() []*Body {
	return d.liveBodies()
}

// liveBodies is the handle snapshot every root reader of the live set walks:
// the node's Live copy, taken under LiveMu, mapped to its handles.
func (d *Document) liveBodies() []*Body {
	return bodyHandles(d.n.LiveOutside())
}

// Remove returns the command that takes b out of the live model by the caller's own hand: after Do, b leaves
// Bodies() and Verify stops reporting on it, exactly as a body a feature consumed (core §6). A removed body IS a
// retired body. It stays readable — its measurements, topology, selectors and Origin still answer — but no
// operation takes it (ErrRetiredBody), and nothing returns it to the model. Remove produces no body, so no
// producer identity advances, and every other body, including one built from b, keeps its geometry and provenance.
//
// b MUST NOT be nil (ErrDegenerate), and a body that belongs to no document is ErrDegenerate. The document is the
// one b names; a body already retired — consumed by a feature or removed before — is ErrRetiredBody. A refused
// call leaves the document unchanged, and so does a Do whose ctx is already canceled, which returns ctx.Err().
// A cleanup that removes bodies after a canceled call needs a ctx that is not canceled, such as
// context.WithoutCancel(ctx).
// Do may run concurrently with Bodies and Verify; a Verify already under way
// reports on the set as it stood when the call began. Every error carries [OperationRemove].
func Remove(b *Body) *RemoveCommand {
	c := &RemoveCommand{b: b}
	if b == nil {
		c.state.Record("body", errRemoveNilBody)
	}
	return c
}

// errRemoveNilBody is the refusal of a nil body, which Remove records because the operation reports it before
// it reads anything else.
var errRemoveNilBody = fmt.Errorf(`%w: a nil body names nothing to remove`, ErrDegenerate)

// RemoveCommand takes a body out of the live model. Build it with [Remove].
type RemoveCommand struct {
	state opcommand.State // consumed flag and first recorded fault
	b     *Body           // stored as given
}

// Do removes the body, or returns the error of the first gate that refuses. A nil ctx is ErrDegenerate, and a
// second call returns ErrConsumed.
//
//go:noinline
func (c *RemoveCommand) Do(ctx context.Context) error {
	_, err := runCommand(ctx, &c.state, OperationRemove, c.run)
	return err
}

func (c *RemoveCommand) run(ctx context.Context) (struct{}, error) {
	if err := ctx.Err(); err != nil {
		return struct{}{}, err
	}
	return struct{}{}, remove(ctx, c.b)
}

// remove is Remove's implementation. The errors it returns carry no operation tag
// (agent-docs/command-api-design.md §11).
func remove(ctx context.Context, b *Body) error {
	if b == nil {
		return errRemoveNilBody
	}
	d := documentHandle(b.n.Doc)
	if d == nil {
		return fmt.Errorf(`%w: the body belongs to no document`, ErrDegenerate)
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
	operation := d.operation(OperationRemove, []OperationInput{{Body: b, Role: "body", Use: InputConsumed}})
	operation.faceSuccessors = make(map[*Face]FaceHistory)
	for _, face := range b.Faces() {
		operation.faceSuccessors[face] = FaceHistory{coverage: HistoryComplete}
	}
	if err := d.validateOperation(operation, []*Body{b}); err != nil {
		return err
	}
	d.n.LiveMu.Lock()
	defer d.n.LiveMu.Unlock()
	if !slices.Contains(d.n.LiveSet, bodyIdentityNode(b)) {
		return ErrRetiredBody
	}
	d.retire(b)
	operation.step = stepIndex(st)
	d.appendOperationLocked(operation)
	return nil
}

// commitOperationIn publishes one public operation with its output and input
// retirement under the same lock.
func (d *Document) commitOperationIn(ctx context.Context, c *Container, kind OperationKind, inputs []OperationInput,
	produced *Body, consumed ...*Body) error {
	return d.commitOperationSpanIn(ctx, c, kind, inputs, produced, 1, consumed...)
}

func (d *Document) commitOperationSpanIn(ctx context.Context, c *Container, kind OperationKind, inputs []OperationInput,
	produced *Body, span producerID, consumed ...*Body) error {
	return d.commitOperationSpanPrefixIn(ctx, c, kind, inputs, produced, 0, span, consumed...)
}

func (d *Document) commitOperationSpanPrefixIn(ctx context.Context, c *Container, kind OperationKind,
	inputs []OperationInput, produced *Body, prefix, span producerID, consumed ...*Body) error {
	return d.commitOperationSpanPrefixTransformIn(ctx, c, kind, inputs, produced, prefix, span, nil, consumed...)
}

// inheritHeldChecks gives each produced body the unrun held checks its
// geometry rests on: the ones this operation assumed while it built, those of
// every input it consumes, whatever its role, and those of an input it reads
// geometry from and leaves in place. A consumed input is not filtered by role,
// because a new role that the filter does not list would drop its body's
// checks, and Verify would read the result as proven. An input that only guides
// the result, as a mirror plane or a stop face does, passes nothing on.
func inheritHeldChecks(ctx context.Context, inputs []OperationInput, produced ...*Body) {
	var sources []*topo.Body
	for _, in := range inputs {
		if in.Body == nil || (in.Use != InputConsumed && !readsGeometry(in.Role)) {
			continue
		}
		if len(produced) == 1 && produced[0].cut != nil && produced[0].cut.exact && in.Body.cut != nil {
			sources = append(sources, in.Body.cut.parts...) // its mesh rests on these, and on no earlier mesh
			continue
		}
		var o *Body
		if len(produced) == 1 && produced[0].cut != nil {
			o = in.Body // an image of its own shape; the produced body's cut inherits when built
		} else if len(produced) != 0 && produced[0].fromMeshes && in.Body.meshFor(produced[0]) != nil {
			o = in.Body.meshFor(produced[0])
		} else {
			o = in.Body.operand()
		}
		sources = append(sources, shapeNode(o))
	}
	for _, body := range produced {
		topo.InheritHeldChecks(ctx, bodyIdentityNode(body), sources)
	}
}

// readsGeometry reports whether an input of this role that stays in place
// gives the result part of its geometry.
func readsGeometry(role string) bool {
	switch role {
	case operationRoleSource, operationRoleTarget, operationRoleTool, operationRoleOperand, operationRoleSection:
		return true
	}
	return false
}

type transformPublication struct {
	source           *Body
	motion, composed r3.Transform
}

func (d *Document) commitOperationSpanPrefixTransformIn(ctx context.Context, c *Container, kind OperationKind,
	inputs []OperationInput, produced *Body, prefix, span producerID, transform *transformPublication,
	consumed ...*Body) error {
	publicOperands(ctx, inputs, consumed, produced)
	inheritHeldChecks(ctx, inputs, produced)
	namePublic(inputs, consumed)
	if stage := outputStageOf(ctx, d); stage != nil {
		return stage.hold(ctx, c, inputs, produced)
	}
	if journal := unionFoldJournalOf(ctx, d); journal != nil {
		if transform != nil {
			return fmt.Errorf("%w: a staged transform has no publication record", ErrUnsupported)
		}
		return journal.record(ctx, c, kind, inputs, produced, prefix+span, consumed)
	}
	if !operationHistoryInputs(ctx, inputs) {
		if err := ctx.Err(); err != nil {
			return err
		}
		capture, ok := ctx.Value(operationHistorySuppressedKey{}).(*operationHistoryCapture)
		if !ok {
			return fmt.Errorf("decad: private construction is missing its history capture")
		}
		capture.advanceProducerSpan(span)
		return nil
	}
	operation := d.operation(kind, inputs, produced)
	if err := d.validateOperation(operation, consumed); err != nil {
		return err
	}
	if err := ctx.Err(); err != nil {
		return err
	}
	if produced.blindProof != nil && !produced.blindProof.acceptsOperation(operation, produced) {
		return fmt.Errorf("%w: blind Cut history does not match its witness", ErrUnsupported)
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
	if err := d.advanceProducer(ctx, prefix+span); err != nil {
		return err
	}
	operation.step = stepIndex(st)
	d.n.LiveMu.Lock()
	defer d.n.LiveMu.Unlock()
	d.n.TagLocked(st, bodyIdentityNode(produced))
	if produced.blindProof != nil {
		produced.blindProof.cut = operation
	}
	dest := d.destinationLocked(ctx, c, consumed)
	for _, gone := range consumed {
		d.retire(gone)
	}
	d.n.LiveSet = append(d.n.LiveSet, bodyIdentityNode(produced))
	d.placeLocked(bodyIdentityNode(produced), dest)
	stampOperationWarningKind(produced, kind)
	d.appendOperationLocked(operation)
	if kind == OperationExtrude || movesRigidly(kind) {
		if witness := prismrecord.SealCircleBuildWitness(ownNode(produced)); witness != nil {
			if d.circleBuilds == nil {
				d.circleBuilds = make(map[*Body]*prismrecord.CircleBuildWitness)
			}
			d.circleBuilds[produced] = witness
		}
	}
	if transform != nil {
		if d.circleBuilds[transform.source] != nil && d.circleBuilds[produced] != nil {
			if d.circlePlacements == nil {
				d.circlePlacements = make(map[*Body]*circlePlacementWitness)
			}
			d.circlePlacements[produced] = &circlePlacementWitness{
				source: transform.source, placed: produced, motion: transform.motion, composed: transform.composed,
			}
		}
		if exactIdentity(transform.motion) {
			if d.identityPlacements == nil {
				d.identityPlacements = make(map[*Body]struct{})
			}
			d.identityPlacements[produced] = struct{}{}
		}
	}
	return nil
}

func (d *Document) commitOperationManyIn(ctx context.Context, c *Container, kind OperationKind, inputs []OperationInput,
	produced []*Body, consumed ...*Body) error {
	return d.commitOperationManyFacesIn(ctx, c, kind, inputs, produced, nil, producerID(len(produced)), consumed...)
}

// commitOperationManyFacesIn publishes one operation with several outputs. span is how many producers the operation
// took: at least one for each output, and more where it also built private bodies.
func (d *Document) commitOperationManyFacesIn(ctx context.Context, c *Container, kind OperationKind,
	inputs []OperationInput, produced []*Body, faceSuccessors map[*Face]FaceHistory, span producerID, consumed ...*Body) error {
	publicOperands(ctx, inputs, consumed, produced...)
	inheritHeldChecks(ctx, inputs, produced...)
	namePublic(inputs, consumed)
	if stage := outputStageOf(ctx, d); stage != nil {
		return stage.hold(ctx, c, inputs, produced...)
	}
	if !operationHistoryInputs(ctx, inputs) {
		if err := ctx.Err(); err != nil {
			return err
		}
		capture, ok := ctx.Value(operationHistorySuppressedKey{}).(*operationHistoryCapture)
		if !ok {
			return fmt.Errorf("decad: private construction is missing its history capture")
		}
		capture.advanceProducerSpan(span)
		return nil
	}
	operation := d.operation(kind, inputs, produced...)
	operation.faceSuccessors = cloneFaceSuccessors(faceSuccessors)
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
	if err := d.advanceProducer(ctx, span); err != nil {
		return err
	}
	operation.step = stepIndex(st)
	d.n.LiveMu.Lock()
	defer d.n.LiveMu.Unlock()
	nodes := make([]*topo.Body, len(produced))
	for i, body := range produced {
		nodes[i] = bodyIdentityNode(body)
	}
	d.n.TagLocked(st, nodes...)
	dest := d.destinationLocked(ctx, c, consumed)
	for _, gone := range consumed {
		d.retire(gone)
	}
	d.n.LiveSet = append(d.n.LiveSet, nodes...)
	for _, body := range produced {
		d.placeLocked(bodyIdentityNode(body), dest)
		stampOperationWarningKind(body, kind)
	}
	d.appendOperationLocked(operation)
	return nil
}

func (d *Document) validateOperation(operation *Operation, consumed []*Body) error {
	if operation.kind == OperationUnknown || len(operation.outputs) == 0 && operation.kind != OperationRemove {
		return fmt.Errorf("%w: operation record has no public kind or output", ErrBooleanFailed)
	}
	// Most modeling calls consume one body. Validate that common case without
	// allocating two temporary maps on every successful feature evaluation.
	if len(consumed) <= 1 {
		var consumedBody *Body
		if len(consumed) == 1 {
			consumedBody = consumed[0]
			if consumedBody == nil || consumedBody.n.Doc != &d.n {
				return fmt.Errorf("%w: operation record names a foreign consumed body", ErrForeignBody)
			}
		}
		matchedConsumedInput := false
		for _, input := range operation.inputs {
			if input.Body == nil || input.Body.n.Doc != &d.n || input.Role == "" {
				return fmt.Errorf("%w: operation record has an invalid body input", ErrForeignBody)
			}
			switch input.Use {
			case InputConsumed:
				if consumedBody == nil || input.Body != consumedBody {
					return fmt.Errorf("%w: operation record inputs do not match the consumed bodies", ErrBooleanFailed)
				}
				matchedConsumedInput = true
			case InputReferenced:
			default:
				return fmt.Errorf("%w: operation record has an unknown input use", ErrBooleanFailed)
			}
		}
		if consumedBody != nil && !matchedConsumedInput {
			return fmt.Errorf("%w: operation record omits a consumed body", ErrBooleanFailed)
		}
	} else {
		consumedSet := make(map[*Body]struct{}, len(consumed))
		for _, body := range consumed {
			if body == nil || body.n.Doc != &d.n {
				return fmt.Errorf("%w: operation record names a foreign consumed body", ErrForeignBody)
			}
			consumedSet[body] = struct{}{}
		}
		inputsConsumed := make(map[*Body]struct{}, len(consumedSet))
		for _, input := range operation.inputs {
			if input.Body == nil || input.Body.n.Doc != &d.n || input.Role == "" {
				return fmt.Errorf("%w: operation record has an invalid body input", ErrForeignBody)
			}
			switch input.Use {
			case InputConsumed:
				inputsConsumed[input.Body] = struct{}{}
			case InputReferenced:
			default:
				return fmt.Errorf("%w: operation record has an unknown input use", ErrBooleanFailed)
			}
		}
		if len(inputsConsumed) != len(consumedSet) {
			return fmt.Errorf("%w: operation record inputs do not match the consumed bodies", ErrBooleanFailed)
		}
		for body := range consumedSet {
			if _, ok := inputsConsumed[body]; !ok {
				return fmt.Errorf("%w: operation record omits a consumed body", ErrBooleanFailed)
			}
		}
	}
	for _, output := range operation.outputs {
		if output == nil || output.n.Doc != &d.n {
			return fmt.Errorf("%w: operation record has a foreign output", ErrBooleanFailed)
		}
	}
	if len(operation.faceSuccessors) > 0 {
		inputFaces := make(map[*topo.Face]struct{})
		for _, input := range operation.inputs {
			for _, lump := range heldLumps(input.Body) {
				for _, shell := range lump.Shells {
					for _, face := range shell.Faces {
						inputFaces[face] = struct{}{}
					}
				}
			}
		}
		outputFaces := make(map[*topo.Face]struct{})
		for _, output := range operation.outputs {
			for _, lump := range heldLumps(output) {
				for _, shell := range lump.Shells {
					for _, face := range shell.Faces {
						outputFaces[face] = struct{}{}
					}
				}
			}
		}
		for face, history := range operation.faceSuccessors {
			if face == nil {
				return fmt.Errorf("%w: operation face mapping names a face outside its inputs", ErrBooleanFailed)
			}
			if _, ok := inputFaces[&face.n]; !ok {
				return fmt.Errorf("%w: operation face mapping names a face outside its inputs", ErrBooleanFailed)
			}
			if history.coverage != HistoryUnknown && history.coverage != HistoryComplete {
				return fmt.Errorf("%w: operation face mapping has unknown coverage", ErrBooleanFailed)
			}
			var seen map[*Face]struct{}
			if len(history.faces) > 1 {
				seen = make(map[*Face]struct{}, len(history.faces))
			}
			for _, successor := range history.faces {
				if successor == nil {
					return fmt.Errorf("%w: operation face mapping names a face outside its outputs", ErrBooleanFailed)
				}
				if _, ok := outputFaces[&successor.n]; !ok {
					return fmt.Errorf("%w: operation face mapping names a face outside its outputs", ErrBooleanFailed)
				}
				if seen != nil {
					if _, duplicate := seen[successor]; duplicate {
						return fmt.Errorf("%w: operation face mapping repeats a successor", ErrBooleanFailed)
					}
					seen[successor] = struct{}{}
				}
			}
		}
	}
	return nil
}

// commit registers the produced body, advances its private producer identity,
// and retires the consumed inputs — the atomic tail of every feature call
// (agent-docs/evaluator-design.md §8): a failed evaluation never reaches here, so
// a rejected operation leaves the document untouched.
func (d *Document) commit(ctx context.Context, produced *Body, consumed ...*Body) error {
	return d.commitIn(ctx, nil, produced, consumed...)
}

// commitIn is commit placing the produced body in c. A nil c reads the container
// of the first consumed body, and the root when nothing is consumed
// (agent-docs/container-design.md §2).
func (d *Document) commitIn(ctx context.Context, c *Container, produced *Body, consumed ...*Body) error {
	st, err := d.stepGate(ctx, nil, consumed)
	if err != nil {
		return err
	}
	if st != nil {
		if err := st.BeginMutation(); err != nil {
			return err
		}
		defer st.EndMutation()
	}
	if err := d.advanceProducer(ctx, 1); err != nil {
		return err
	}
	d.n.LiveMu.Lock()
	defer d.n.LiveMu.Unlock()
	d.n.TagLocked(st, bodyIdentityNode(produced))
	dest := d.destinationLocked(ctx, c, consumed)
	for _, gone := range consumed {
		d.retire(gone)
	}
	d.n.LiveSet = append(d.n.LiveSet, bodyIdentityNode(produced))
	d.placeLocked(bodyIdentityNode(produced), dest)
	return nil
}

// documentSnapshot is the publication state of a document at one moment: the
// live set with its order, the producer counter, the operation history length,
// the container placement of bodies and the witness maps commits write. Inside
// a build step it holds only the step's own publications (steps.go), and for a
// caller without a step while a run is active it holds nothing, because no
// call of such a caller publishes.
type documentSnapshot struct {
	live               []*topo.Body
	nextProducer       producerID
	operations         int
	ofBody             map[*topo.Body]*Container
	circleBuilds       map[*Body]*prismrecord.CircleBuildWitness
	circlePlacements   map[*Body]*circlePlacementWitness
	identityPlacements map[*Body]struct{}
	step               *stepSnapshot
	inert              bool
}

// snapshot records the publication state so restore can return the document to
// it. A composite operation that publishes several results through the public
// calls takes one before its first publication and restores it on failure, so
// a failed or canceled call leaves the document as it found it
// (agent-docs/api-design.md section 2). The caller MUST be the only mutator of
// d between snapshot and restore (agent-docs/command-api-design.md section 8),
// where inside a run each step is the only mutator of its own publications.
func (d *Document) snapshot(ctx context.Context) *documentSnapshot {
	d.n.LiveMu.RLock()
	defer d.n.LiveMu.RUnlock()
	if run := d.n.ActiveRun(); run != nil {
		if s := d.n.StepOf(ctx); s != nil && s.Run() == run {
			return &documentSnapshot{step: d.stepSnapshotLocked(s)}
		}
		return &documentSnapshot{inert: true}
	}
	d.n.CounterMu.RLock()
	next := d.n.NextProducer
	d.n.CounterMu.RUnlock()
	return &documentSnapshot{
		live:               slices.Clone(d.n.LiveSet),
		nextProducer:       next,
		operations:         len(d.operations),
		ofBody:             maps.Clone(d.groups.ofBody),
		circleBuilds:       maps.Clone(d.circleBuilds),
		circlePlacements:   maps.Clone(d.circlePlacements),
		identityPlacements: maps.Clone(d.identityPlacements),
	}
}

// restore returns d to the state s recorded: it unpublishes every operation
// recorded since, with its producer and consumer index entries, and puts back
// the live set, the producer counter and the placement state.
func (d *Document) restore(s *documentSnapshot) {
	if s.inert {
		return
	}
	if s.step != nil {
		if !s.step.step.BeginRestore() {
			return
		}
		defer s.step.step.EndMutation()
	}
	d.n.LiveMu.Lock()
	defer d.n.LiveMu.Unlock()
	if s.step != nil {
		d.restoreStepLocked(s.step)
		return
	}
	if r := d.n.ActiveRun(); r != nil {
		// A snapshot of the whole document, restored while steps run, would wipe their work: refuse and leave it.
		r.Fail("a full document snapshot was restored while steps run")
		return
	}
	for i := len(d.operations) - 1; i >= s.operations; i-- {
		d.unpublishOperationLocked(d.operations[i])
		d.operations[i] = nil
	}
	d.operations = d.operations[:s.operations]
	d.n.LiveSet = s.live
	d.n.CounterMu.Lock()
	d.n.NextProducer = s.nextProducer
	d.n.CounterMu.Unlock()
	d.groups.ofBody = s.ofBody
	d.circleBuilds = s.circleBuilds
	d.circlePlacements = s.circlePlacements
	d.identityPlacements = s.identityPlacements
}

// unpublishOperationLocked removes operation from the producer and consumer indexes. The caller holds LiveMu.
func (d *Document) unpublishOperationLocked(operation *Operation) {
	for _, output := range operation.outputs {
		delete(d.producers, output)
	}
	for _, input := range operation.inputs {
		if input.Use != InputConsumed {
			continue
		}
		recorded := d.consumers[input.Body]
		if n := len(recorded); n > 0 && recorded[n-1] == operation {
			recorded = slices.Delete(recorded, n-1, n)
		}
		if len(recorded) == 0 {
			delete(d.consumers, input.Body)
			continue
		}
		d.consumers[input.Body] = recorded
	}
}

// destinationLocked is the container a commit places its results in. The caller
// holds LiveMu, and has not yet retired the consumed bodies.
func (d *Document) destinationLocked(ctx context.Context, c *Container, consumed []*Body) *Container {
	if c != nil {
		return c
	}
	if r := d.resultInOf(ctx); r != nil {
		return r
	}
	if len(consumed) > 0 && consumed[0] != nil {
		return d.bodyContainerLocked(bodyIdentityNode(consumed[0]))
	}
	return d.rootLocked()
}

// retire removes a body from the live set. The body itself is untouched —
// retiring is a change of document membership, not of the body (core §6).
// The caller holds LiveMu.
func (d *Document) retire(b *Body) {
	n := bodyIdentityNode(b)
	for i, live := range d.n.LiveSet {
		if live != n {
			continue
		}
		d.n.LiveSet = append(d.n.LiveSet[:i], d.n.LiveSet[i+1:]...)
		delete(d.groups.ofBody, n)
		return
	}
}

// producerAt is the identity the next successful operation called with ctx
// will occupy. Every read of the producer counter goes through it, so the
// counter's source is one place (see TestRbe8543ddc801705e).
func (d *Document) producerAt(ctx context.Context) producerID {
	return d.n.ProducerAt(ctx)
}

// advanceProducer moves the producer counter past the n identities that an
// operation called with ctx has just occupied. It is the only writer of the
// counter and takes no document lock. Inside a build step it moves the step's
// cursor and returns ErrStepIdentities when the step's block cannot hold n
// more. While a run is active, a call without a step's ctx marks the run
// failed and returns ErrStepScope, and the counter stays as it was.
func (d *Document) advanceProducer(ctx context.Context, n producerID) error {
	if s := d.n.StepOf(ctx); s != nil {
		return s.AdvanceProducer(n)
	}
	if r := d.n.ActiveRun(); r != nil {
		r.Fail("an operation changed the document without its step's context")
		return fmt.Errorf("%w: an operation changed the document while steps run, without its step's context",
			ErrStepScope)
	}
	d.n.CounterMu.Lock()
	d.n.NextProducer += n
	d.n.CounterMu.Unlock()
	return nil
}

func (d *Document) producerID(ctx context.Context) producerID {
	if capture, ok := ctx.Value(operationHistorySuppressedKey{}).(*operationHistoryCapture); ok {
		return capture.nextProducer(ctx, d)
	}
	return d.producerAt(ctx)
}

// requireLive gates a body-consuming operation: the body must belong to this
// document (ErrForeignBody) and still be part of the model (ErrRetiredBody).
func (d *Document) requireLive(b *Body) error {
	if b == nil {
		return fmt.Errorf(`%w: a nil body names nothing to operate on`, ErrDegenerate)
	}
	if b.n.Doc != documentNode(d) {
		return ErrForeignBody
	}
	if !d.n.IsLive(bodyIdentityNode(b)) {
		return ErrRetiredBody
	}
	return nil
}

// requireMemberIn is requireLive under a union fold's journal where ctx carries one.
func (d *Document) requireMemberIn(ctx context.Context, b *Body) error {
	if journal := unionFoldJournalOf(ctx, d); journal != nil {
		return journal.requireLive(b)
	}
	return d.requireLive(b)
}

// Transform returns the command that places body under the rigid motion t.
// Do returns a new body carrying body's geometry under t and retires body
// (core §8). body MUST NOT be nil. The zero transform is invalid and is
// ErrDegenerate. A canceled context stops the rebuild before the document
// changes. Rounding a faceted body's placed vertices can fold its held mesh
// through itself; Transform leaves that check to Verify, as [Copy] does.
// The motion composes onto the placement body already carries, and it
// is that ACCUMULATED placement, never t alone, that the analytic booleans and
// interference reading compare against a coplanar partner's: where the two
// differ, the partner's coordinates are re-expressed and every crossing they
// cut is charged that rounding over the crossing angle
// (agent-docs/prism-boolean-design.md §3.4), while motions composing back to the
// partner's own placement leave the re-expression the identity.
//
// Where a face of body inherited a name from an operand of a Boolean, each face of
// the new body also answers to the names of body's own face, so a selection by
// CapEnd(body) finds the moved face. The caps and walls of a moved [Extrude]
// result answer to the new body's names alone.
func Transform(body *Body, t r3.Transform) *TransformCommand {
	c := &TransformCommand{body: body, t: t}
	if body == nil {
		c.state.Record("body", errNilBody)
	}
	return c
}

// TransformCommand places a body under a rigid motion. Build it with
// [Transform].
type TransformCommand struct {
	state opcommand.State // consumed flag and first recorded fault
	body  *Body           // stored as given
	t     r3.Transform    // the motion, gated at Do
}

// Do places the body and retires it, or returns the error of the first gate
// that refuses, leaving the body live. A nil ctx is ErrDegenerate, and a
// second call returns ErrConsumed.
//
//go:noinline
func (c *TransformCommand) Do(ctx context.Context) (*Body, error) {
	return runCommand(ctx, &c.state, OperationTransform, c.run)
}

func (c *TransformCommand) run(ctx context.Context) (*Body, error) {
	return transform(ctx, c.body, c.t, OperationTransform)
}

// transform is Transform's implementation. ctx is not nil, and the errors it
// returns carry no operation tag (agent-docs/command-api-design.md §11).
func transform(ctx context.Context, body *Body, t r3.Transform, kind OperationKind,
	additionalInputs ...OperationInput) (*Body, error) {
	if body == nil || body.n.Doc == nil {
		return nil, fmt.Errorf(`%w: the body belongs to no document`, ErrDegenerate)
	}
	d := documentHandle(body.n.Doc)
	if err := d.requireLive(body); err != nil {
		return nil, err
	}
	if !t.IsValid() {
		return nil, fmt.Errorf(`%w: an invalid transform names no placement`, ErrDegenerate)
	}
	payload := ownNode(body).ReadPayload()
	if payload == nil {
		return nil, fmt.Errorf(`%w: this evaluator cannot place a body it did not build`, ErrUnsupported)
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}

	composed, err := payload.Transform().Then(t)
	if err != nil {
		return nil, fmt.Errorf(`decad: composing the placement failed: %w`, err)
	}
	shape, err := body.posed(ctx, composed)
	if err != nil {
		return nil, err
	}
	ref := d.producerAt(ctx)
	place := func(ctx context.Context, shape *Body) (*Body, error) {
		shape, composed, err := shape.composed(ctx, t)
		if err != nil {
			return nil, err
		}
		placed, err := placeBodyPayload(ctx, shape, d, ref, composed, movesRigidly(kind))
		if err != nil {
			return nil, err
		}
		if source, ok := ownNode(shape).ReadPayload().(facetedPayload); ok && source.CopyLineage != nil {
			facetedrecord.BindCopyLineage(ownNode(placed), source.CopyLineage.Source, composed, false, nil)
		}
		carryCorners(placed, shape, t)
		if movesRigidly(kind) && boolupstream.Named(ownNode(shape)) {
			boolupstream.AttachMoved(ownNode(placed), ownNode(shape))
		}
		return placed, nil
	}
	var placed *Body
	if shape != body {
		placed, err = place(ctx, shape)
	} else {
		var moved bool
		if placed, moved, err = movedBores(ctx, d, body, t, place); err == nil && !moved {
			placed, err = body.image(ctx, d, 1, 0, place)
		}
	}
	if err != nil {
		return nil, err
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	inputs := append([]OperationInput{{Body: body, Role: operationRoleSource, Use: InputConsumed}}, additionalInputs...)
	var publication *transformPublication
	if movesRigidly(kind) {
		publication = &transformPublication{source: body, motion: t, composed: composed}
	}
	if err := d.commitOperationSpanPrefixTransformIn(ctx, nil, kind, inputs, placed, 0, 1, publication, body); err != nil {
		return nil, err
	}
	return placed, nil
}

// composed is the shape of b that stands under its placement followed by motion (Body.posed), with that placement. A mesh
// can hold another placement than the record.
func (b *Body) composed(ctx context.Context, motion r3.Transform) (*Body, r3.Transform, error) {
	at, err := ownNode(b).ReadPayload().Transform().Then(motion)
	if err != nil {
		return nil, at, fmt.Errorf(`decad: composing the placement failed: %w`, err)
	}
	shape, err := b.posed(ctx, at)
	if err != nil || shape == b {
		return shape, at, err
	}
	if at, err = ownNode(shape).ReadPayload().Transform().Then(motion); err != nil {
		return nil, at, fmt.Errorf(`decad: composing the placement failed: %w`, err)
	}
	return shape, at, nil
}

// movesRigidly reports whether an operation of this kind places its one source under a rigid motion, so that
// whatever follows a move follows it: a [QuarterTurn] is a [Transform] by an exact matrix.
func movesRigidly(kind OperationKind) bool {
	return kind == OperationTransform || kind == OperationQuarterTurn
}

// exactIdentity reports whether t is exactly the identity motion: unit axes
// and a zero translation, bit for bit up to the sign of zero.
func exactIdentity(t r3.Transform) bool {
	b := t.Basis()
	return b.EX == (r3.Vec{X: 1}) && b.EY == (r3.Vec{Y: 1}) && b.EZ == (r3.Vec{Z: 1}) && t.Translation() == (r3.Vec{})
}

// CopyPlacement is how [CopyCommand.Place] places a copy: a [CopyTransform], a
// [CopyRotation] or a [CopyLiftTranslation]. The set is sealed, so a copy takes
// one placement (agent-docs/command-api-design.md rule M3).
type CopyPlacement interface{ copyPlacement() }

// CopyTransform places a new copy under Transform. A zero or otherwise invalid
// transform is ErrDegenerate when Do evaluates the placement.
type CopyTransform struct {
	Transform r3.Transform
}

// CopyRotation places a new copy by a rotation about the axis through Center
// along Axis, by Angle. The rotation a faceted copy denotes is an exactly
// orthogonal rational rotation about exactly that axis, chosen near Angle: it
// agrees with Angle to within a few float steps, but it is not in general the
// rotation by exactly that transcendental angle. The held placement's rounding
// is charged against that exact rotation. Other payloads are placed by
// r3.RotationAround(Center, Axis, Angle), exactly as a [CopyTransform] of that
// transform.
//
// A faceted copy made this way keeps the analytic tag of a face that a mesh
// Boolean retained from its operands (a plane, cylinder, sphere or torus), with
// a NormalAt bound that charges the float image of the tag against the exact
// rotation; a retained cone keeps the bound 2. Every other face reads as
// Faceted with its held bound, so Face.NormalAt refuses it and ToFace stops
// refuse it. A rotated plane tag is a float image, so MirrorFace refuses it.
// The copy also stops being a point-loft source. Use a [CopyTransform] for a
// copy that needs those readings.
//
// A zero or non-finite Axis is ErrDegenerate, a non-finite Center or Angle is
// ErrNotFinite, and an Angle that is not an angle is ErrUnitKind, all when Do
// evaluates the placement. A zero Angle is the identity.
type CopyRotation struct {
	Center, Axis r3.Vec
	Angle        units.Value
}

// CopyLiftTranslation places a new copy by moving the point From to the point
// To, both given in Lift's local coordinates. The exact world translation is
// the lift's linear part times To minus From, formed in exact rationals: the
// subtraction and the product round nothing. A faceted copy denotes its
// source's true solid moved by exactly that vector, and its held vertices are
// charged for the rounding of the held placement to the nearest float
// translation. Other payloads are placed by that float translation alone,
// exactly as a [CopyTransform] of it.
//
// The copy is marked as exactly placed like every exact copy, so VerifyMotion
// and VerifyLinkage refuse to re-place it. Only a copy made directly from its
// source records the translation: Transform and a copy of a copy record none.
// Verify reads a direct copy as its source moved by the exact vector, so a
// copy that stays inside a body the lift-local source stayed inside (a pin
// moved from one bore sketched on the lift to another) is decided from the
// recorded history.
//
// An invalid Lift is ErrDegenerate and a non-finite From or To is
// ErrNotFinite, both when Do evaluates the placement. A To that equals From is
// the identity.
type CopyLiftTranslation struct {
	Lift     r3.Transform
	From, To r3.Vec
}

func (CopyTransform) copyPlacement()       {}
func (CopyRotation) copyPlacement()        {}
func (CopyLiftTranslation) copyPlacement() {}

// copyMotion is a placement resolved to the motion a copy composes onto its
// source's, and the exact record a faceted source places by, which is nil for
// a plain transform.
type copyMotion struct {
	motion r3.Transform
	exact  *exactrotation.Rotation
}

// rotationMotion resolves a rotation placement.
func rotationMotion(center, axis r3.Vec, angle units.Value) (copyMotion, error) {
	record, t, err := exactrotation.New(center, axis, angle)
	if err != nil {
		return copyMotion{}, err
	}
	return copyMotion{motion: t, exact: record}, nil
}

func liftTranslationMotion(v CopyLiftTranslation) (copyMotion, error) {
	record, t, err := exactrotation.NewLiftTranslation(v.Lift, v.From, v.To)
	if err != nil {
		return copyMotion{}, err
	}
	return copyMotion{motion: t, exact: record}, nil
}

// resolveCopyPlacement validates p and returns the motion it places a copy by.
// A nil placement, or a nil pointer to a variant, names nothing to apply.
func resolveCopyPlacement(p CopyPlacement) (copyMotion, error) {
	errNil := fmt.Errorf(`%w: a nil copy placement names nothing to apply`, ErrDegenerate)
	switch v := p.(type) {
	case CopyTransform:
		return copyMotion{motion: v.Transform}, nil
	case *CopyTransform:
		if v == nil {
			return copyMotion{}, errNil
		}
		return copyMotion{motion: v.Transform}, nil
	case CopyRotation:
		return rotationMotion(v.Center, v.Axis, v.Angle)
	case *CopyRotation:
		if v == nil {
			return copyMotion{}, errNil
		}
		return rotationMotion(v.Center, v.Axis, v.Angle)
	case CopyLiftTranslation:
		return liftTranslationMotion(v)
	case *CopyLiftTranslation:
		if v == nil {
			return copyMotion{}, errNil
		}
		return liftTranslationMotion(*v)
	default:
		// The interface is sealed, so the only value left is nil.
		return copyMotion{}, errNil
	}
}

// Copy returns the command that copies source. Do returns a new live body
// carrying source's geometry and leaves source live. With no
// [CopyCommand.Place] call, the copy has source's placement. The copy gets a
// new body identity and reproduces source provenance. source MUST NOT be nil.
// A body this evaluator did not build is ErrUnsupported. A canceled context
// stops the rebuild before the document changes.
func Copy(source *Body) *CopyCommand {
	return &CopyCommand{source: source}
}

// CopyCommand copies a body. Build it with [Copy].
type CopyCommand struct {
	state  opcommand.State            // consumed flag and first recorded fault
	source *Body                      // stored as given
	place  opcommand.Slot[copyMotion] // set by Place, with the fault of its validation
}

// Place composes a rigid motion onto the copy's placement: p is a
// [CopyTransform], a [CopyRotation] or a [CopyLiftTranslation]. A fault of p is
// returned by Do ahead of the source's own gates, naming Place as its subject:
// a nil p or an invalid rotation or lift translation is ErrDegenerate, a
// non-finite one ErrNotFinite and a wrong unit kind ErrUnitKind. A
// CopyTransform is not checked here: the source's own gate checks it after the
// retired-body check, and the fault names no subject. A second call replaces
// the first.
func (c *CopyCommand) Place(p CopyPlacement) *CopyCommand {
	c.place.Set(resolveCopyPlacement(p))
	return c
}

// Do copies the body, or returns the error of the first gate that refuses. A
// nil ctx is ErrDegenerate, and a second call returns ErrConsumed.
//
//go:noinline
func (c *CopyCommand) Do(ctx context.Context) (*Body, error) {
	return runCommand(ctx, &c.state, OperationCopy, c.run)
}

func (c *CopyCommand) run(ctx context.Context) (*Body, error) {
	m := copyMotion{motion: r3.Identity()}
	if c.place.IsSet() {
		placed, err := c.place.Get()
		if err != nil {
			return nil, subjectError(OperationCopy, "Place", err)
		}
		m = placed
	}
	return copyBody(ctx, c.source, m)
}

// copyAsIs is copyBody under the source's own placement, the probe copy a
// composite builds and retires again. The copy is ready for an operation to read.
func copyAsIs(ctx context.Context, source *Body) (*Body, error) {
	out, err := copyBody(ctx, source, copyMotion{motion: r3.Identity()})
	if err != nil {
		return nil, err
	}
	if err := readOperands(ctx, &out); err != nil {
		removeTools(ctx, []*Body{out})
		return nil, err
	}
	return out, nil
}

// copyBody is Copy's implementation. ctx is not nil, and the errors it returns
// carry no operation tag (agent-docs/command-api-design.md §11).
func copyBody(ctx context.Context, source *Body, m copyMotion) (*Body, error) {
	return source.copyUnder(ctx, m.motion, m.exact, OperationCopy)
}

// copyUnder leaves its source live while re-evaluating at a new identity.
// It mirrors Transform's gate order and commit (core §8, agent-docs/api-design.md H4).
// A non-nil exact record asks a faceted payload for the exact-rotation
// placement; every other payload places by motion alone.
func (b *Body) copyUnder(ctx context.Context, motion r3.Transform, exact *exactrotation.Rotation,
	kind OperationKind, additionalInputs ...OperationInput) (*Body, error) {
	if b == nil || b.n.Doc == nil {
		return nil, fmt.Errorf(`%w: the body belongs to no document`, ErrDegenerate)
	}
	d := documentHandle(b.n.Doc)
	if err := d.requireMemberIn(ctx, b); err != nil {
		return nil, err
	}
	if !motion.IsValid() {
		return nil, fmt.Errorf(`%w: an invalid transform names no placement`, ErrDegenerate)
	}
	if kind == OperationMirroredCopy && exact == nil && b.placement != nil &&
		ctx.Value(operationHistorySuppressedKey{}) == nil {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		if placement := b.placement.mirrorPlacement(ctx, motion); placement != nil {
			if _, err := d.evalContext(ctx); err != nil {
				return nil, err
			}
			if reflected := reservePrismPlacement(ctx, d, d.producerAt(ctx), placement); reflected != nil {
				if err := ctx.Err(); err != nil {
					return nil, err
				}
				carryCorners(reflected, b, motion)
				return b.publishCopy(ctx, d, kind, reflected, additionalInputs)
			}
		}
	}
	node := ownNode(b)
	if node.ReadPayload() == nil {
		return nil, fmt.Errorf(`%w: this evaluator cannot copy a body it did not build`, ErrUnsupported)
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	held := node.ReadPayload().Transform()
	posed, _, err := b.composed(ctx, motion)
	if err != nil {
		return nil, err
	}
	ref := d.producerAt(ctx)
	place := func(ctx context.Context, shape *Body) (*Body, error) {
		shape, composed, err := shape.composed(ctx, motion)
		if err != nil {
			return nil, err
		}
		node := ownNode(shape)
		exact := exact
		if !b.turned() && b.inRunOnMeshes(shape) && !onMeshes(ctx) && !b.spare.booleans {
			// This is the mesh of the copied record, which moves by the float motion whatever exact says. The two are one solid
			// only where both held one placement.
			if node.ReadPayload().Transform() != held {
				return nil, ErrUnsupported
			}
			exact = nil
		}
		var copied *Body
		faceted, isFaceted := node.ReadPayload().(facetedPayload)
		unchanged := isFaceted && exact == nil && motion == r3.Identity()
		if (kind == OperationCopy || kind == OperationMirroredCopy) && exact == nil && ctx.Value(operationHistorySuppressedKey{}) == nil {
			source := prismrecord.PlacementShapeOf(node)
			if source != nil && source.AdmitsCopyMotion(motion) && source.Admits(composed) {
				if _, err := d.evalContext(ctx); err != nil {
					return nil, err
				}
				copied = reservePrismPlacement(ctx, d, ref, &prismPlacement{source: source, motion: composed})
				if copied != nil {
					copied.n.UnionSources = node.UnionSources
				}
			}
		}
		if copied == nil {
			switch {
			case isFaceted && exact != nil:
				copied, err = bodyResult(faceted.PlacedWith(ctx, envOf(documentNode(d), ref), composed, exact))
			case unchanged:
				copied, err = bodyResult(faceted.CopyUnchanged(ctx, envOf(documentNode(d), ref), node))
			default:
				copied, err = placeBodyPayload(ctx, shape, d, ref, composed, false)
			}
		}
		if err != nil {
			return nil, err
		}
		carryCorners(copied, shape, motion)
		if isFaceted && !unchanged {
			source := node
			if record := faceted.CopyLineage; record != nil {
				source = record.Source
			}
			facetedrecord.BindCopyLineage(ownNode(copied), source, composed, faceted.CopyLineage == nil, exact)
		}
		if isFaceted && exact != nil {
			if err := facetedrecord.ExactCopyMass(ownNode(copied), node, exact); err != nil {
				return nil, err
			}
		}
		if kind == OperationCopy && isFaceted && exact != nil {
			evidence, err := massdispatch.CaptureExactCopyMoments(ctx, node, ownNode(copied), exact)
			if err != nil {
				return nil, err
			}
			if evidence != nil {
				copiedPayload, ok := ownNode(copied).ReadPayload().(facetedPayload)
				if !ok {
					return nil, fmt.Errorf("faceted exact-copy rebuild returned %T", ownNode(copied).ReadPayload())
				}
				copiedPayload.ExactCopyMoments = evidence
				copied.n.Payload = copiedPayload
			}
		}
		return copied, nil
	}
	var copied *Body
	switch {
	case posed != b:
		copied, err = place(ctx, posed)
	case exact == nil:
		copied, _, err = movedBores(ctx, d, b, motion, place)
	}
	if err == nil && copied == nil {
		copied, err = b.image(ctx, d, 1, 0, place)
	}
	if err != nil {
		return nil, err
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	return b.publishCopy(ctx, d, kind, copied, additionalInputs)
}

func (b *Body) publishCopy(ctx context.Context, d *Document, kind OperationKind, copied *Body,
	additionalInputs []OperationInput) (*Body, error) {
	// The source is depended on, not consumed: commit with no consumed inputs,
	// so the retire rule never touches it.
	inputs := append([]OperationInput{{Body: b, Role: operationRoleSource, Use: InputReferenced}}, additionalInputs...)
	container := d.bodyContainer(b)
	if journal := unionFoldJournalOf(ctx, d); journal != nil {
		container = journal.bodyContainer(b)
	}
	if err := d.commitOperationIn(ctx, container, kind, inputs, copied); err != nil {
		return nil, err
	}
	return copied, nil
}

// originProducer returns the private identity of the operation that produced this body.
func (b *Body) originProducer() producerID { return b.n.Origin.Producer }

// producerID is the root spelling of provenance.Producer: the document-local
// identity assigned to one successful model operation. It supports provenance
// while keeping the model's execution bookkeeping private.
type producerID = provenance.Producer

func zeroVec(v r3.Vec) bool { return v == (r3.Vec{}) }
