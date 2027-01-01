package decad

import (
	"context"
	"errors"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/opcommand"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// This file is CopyEach, MirroredCopyEach and PatternCopiesEach
// (agent-docs/mirror-pattern-design.md §4.7): one call that copies, mirrors or
// patterns several bodies. Each body goes through the single-body
// implementation, with its publication held back, and the results are then
// published together as one operation. It is in root because it drives the
// root commit and the command's retry on meshes.

type outputStageKey struct{}

// outputStage holds the publications of single-body calls made under one
// call on several bodies.
type outputStage struct {
	doc     *Document
	results []stagedResult
}

type stagedResult struct {
	container *Container
	inputs    []OperationInput // the source first, then any input shared by every body
	outputs   []*Body
}

func outputStageOf(ctx context.Context, d *Document) *outputStage {
	stage, _ := ctx.Value(outputStageKey{}).(*outputStage)
	if stage == nil || stage.doc != d {
		return nil
	}
	return stage
}

// hold keeps one single-body publication for publishStage.
func (s *outputStage) hold(ctx context.Context, c *Container, inputs []OperationInput, produced ...*Body) error {
	if err := ctx.Err(); err != nil {
		return err
	}
	s.results = append(s.results, stagedResult{container: c, inputs: inputs, outputs: produced})
	return nil
}

// severalBodies gates the operands of a call on several bodies and returns
// their document.
func severalBodies(bodies []*Body) (*Document, error) {
	if len(bodies) == 0 {
		return nil, fmt.Errorf(`%w: no body to copy`, ErrDegenerate)
	}
	var d *Document
	seen := make(map[*Body]struct{}, len(bodies))
	for i, b := range bodies {
		if b == nil || b.n.Doc == nil {
			return nil, fmt.Errorf(`%w: body %d belongs to no document`, ErrDegenerate, i)
		}
		if d == nil {
			d = documentHandle(b.n.Doc)
		}
		if err := d.requireLive(b); err != nil {
			return nil, fmt.Errorf(`body %d: %w`, i, err)
		}
		if _, ok := seen[b]; ok {
			return nil, fmt.Errorf(`%w: body %d is named twice`, ErrDegenerate, i)
		}
		seen[b] = struct{}{}
	}
	return d, nil
}

// buildEach runs one, the single-body implementation, for each body, with its
// own retry on meshes, under the producer identities that begin at
// base + k*span, and publishes nothing.
func buildEach[T any](ctx context.Context, d *Document, bodies []*Body, span producerID,
	one func(context.Context, *Body) (T, error)) (*outputStage, error) {
	stage := &outputStage{doc: d, results: make([]stagedResult, 0, len(bodies))}
	base := d.producerAt(ctx)
	staged := context.WithValue(ctx, outputStageKey{}, stage)
	for k, b := range bodies {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		pinned := topo.WithProducer(staged, base+producerID(k)*span)
		_, err := runOnShapes(pinned, func(ctx context.Context) (T, error) { return one(ctx, b) })
		if err != nil {
			if errors.Is(err, context.Canceled) || errors.Is(err, context.DeadlineExceeded) {
				return nil, err
			}
			return nil, fmt.Errorf(`body %d: %w`, k, err)
		}
	}
	return stage, nil
}

// publishStage publishes outputs as one operation of kind with inputs, and advances the producer by span. consumed
// is nil, or names for each output the body that it replaces and whose container takes it. containers is nil, or names
// each output's container.
func (d *Document) publishStage(ctx context.Context, kind OperationKind, inputs []OperationInput,
	outputs, consumed []*Body, containers []*Container, span producerID) error {
	operation := d.operation(kind, inputs, outputs...)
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
	nodes := make([]*topo.Body, len(outputs))
	for i, body := range outputs {
		nodes[i] = bodyIdentityNode(body)
	}
	d.n.TagLocked(st, nodes...)
	for i, body := range outputs {
		var container *Container
		if containers != nil {
			container = containers[i]
		}
		var gone []*Body
		if consumed != nil {
			gone = consumed[i : i+1]
		}
		dest := d.destinationLocked(ctx, container, gone)
		if consumed != nil {
			d.retire(consumed[i])
		}
		d.n.LiveSet = append(d.n.LiveSet, nodes[i])
		d.placeLocked(nodes[i], dest)
		stampOperationWarningKind(body, kind)
	}
	d.appendOperationLocked(operation)
	return nil
}

// inputs returns every held source in call order, then the inputs that the results share.
func (s *outputStage) inputs() []OperationInput {
	inputs := make([]OperationInput, 0, len(s.results)+1)
	for _, r := range s.results {
		inputs = append(inputs, r.inputs[0])
	}
	return append(inputs, s.results[0].inputs[1:]...)
}

// eachOf returns the inputs a single-body call that returned out would have
// recorded, and false where o did not return out. An operation of [CopyEach] or
// [MirroredCopyEach] pairs its k-th output with its k-th input and shares the
// inputs after the sources with every output.
func (o *Operation) eachOf(out *Body) ([]OperationInput, bool) {
	if len(o.outputs) == 1 {
		return o.inputs, o.outputs[0] == out
	}
	if o.kind != OperationCopy && o.kind != OperationMirroredCopy || len(o.inputs) < len(o.outputs) {
		return nil, false
	}
	k := slices.Index(o.outputs, out)
	if k < 0 {
		return nil, false
	}
	return append([]OperationInput{o.inputs[k]}, o.inputs[len(o.outputs):]...), true
}

// runSeveralCommand is runCommand without the retry on meshes, which buildEach
// makes body by body.
func runSeveralCommand(ctx context.Context, s *opcommand.State, kind OperationKind,
	run func(context.Context) ([]*Body, error)) ([]*Body, error) {
	if !s.Consume() {
		return nil, operationError(kind, fmt.Errorf(`%w: build a new %s command to run it again`, ErrConsumed, kind))
	}
	if ctx == nil {
		return nil, operationError(kind, fmt.Errorf(`%w: a nil context cannot control a %s command`, ErrDegenerate, kind))
	}
	if subject, err := s.Fault(); err != nil {
		return nil, subjectError(kind, subject, err)
	}
	out, err := run(ctx)
	if err != nil {
		return nil, operationError(kind, err)
	}
	return out, nil
}

// recordBodies records the fault of an empty or nil operand list.
func recordBodies(s *opcommand.State, bodies []*Body) {
	if len(bodies) == 0 || slices.Contains(bodies, nil) {
		s.Record("bodies", errNilBody)
	}
}

// publishCopies builds one copy per body with one and publishes them as one operation.
func publishCopies(ctx context.Context, bodies []*Body, kind OperationKind,
	one func(context.Context, *Body) (*Body, error)) ([]*Body, error) {
	d, err := severalBodies(bodies)
	if err != nil {
		return nil, err
	}
	stage, err := buildEach(ctx, d, bodies, 1, one)
	if err != nil {
		return nil, err
	}
	out := make([]*Body, len(bodies))
	containers := make([]*Container, len(bodies))
	for k, r := range stage.results {
		out[k], containers[k] = r.outputs[0], r.container
	}
	if err := d.publishStage(ctx, kind, stage.inputs(), out, nil, containers, producerID(len(out))); err != nil {
		return nil, err
	}
	return out, nil
}

// CopyEach returns the command that copies several bodies at once. Do returns
// one new live body for each of bodies, in order, and leaves every source live.
// Each is the body [Copy] of that source gives, placed by
// [CopyEachCommand.Place] where it is called. The whole call is one operation
// of [OperationHistory], with kind [OperationCopy].
//
// An empty list, a nil body or a body named twice is ErrDegenerate, and every
// body must be a live body of one document. A refusal of any body is returned
// naming its index, with nothing committed.
func CopyEach(bodies []*Body) *CopyEachCommand {
	c := &CopyEachCommand{bodies: slices.Clone(bodies)}
	recordBodies(&c.state, c.bodies)
	return c
}

// CopyEachCommand copies several bodies. Build it with [CopyEach].
type CopyEachCommand struct {
	state  opcommand.State            // consumed flag and first recorded fault
	bodies []*Body                    // copied at CopyEach
	place  opcommand.Slot[copyMotion] // set by Place, with the fault of its validation
}

// Place composes one rigid motion onto every copy's placement, as
// [CopyCommand.Place] does for one.
func (c *CopyEachCommand) Place(p CopyPlacement) *CopyEachCommand {
	c.place.Set(resolveCopyPlacement(p))
	return c
}

// Do copies the bodies, or returns the error of the first gate that refuses,
// with nothing committed. A nil ctx is ErrDegenerate, and a second call
// returns ErrConsumed.
//
//go:noinline
func (c *CopyEachCommand) Do(ctx context.Context) ([]*Body, error) {
	return runSeveralCommand(ctx, &c.state, OperationCopy, c.run)
}

func (c *CopyEachCommand) run(ctx context.Context) ([]*Body, error) {
	m := copyMotion{motion: r3.Identity()}
	if c.place.IsSet() {
		placed, err := c.place.Get()
		if err != nil {
			return nil, subjectError(OperationCopy, "Place", err)
		}
		m = placed
	}
	return publishCopies(ctx, c.bodies, OperationCopy, func(ctx context.Context, b *Body) (*Body, error) {
		return copyBody(ctx, b, m)
	})
}

// MirroredCopyEach returns the command that mirrors several bodies across one
// plane at once. Do returns one new live body for each of bodies, in order, and
// leaves every source live. Each is the body [MirroredCopy] of that source
// across plane gives. The whole call is one operation of [OperationHistory],
// with kind [OperationMirroredCopy]. The operands are gated as [CopyEach] gates
// them, and plane as [Mirrored] gates it.
func MirroredCopyEach(bodies []*Body, plane MirrorPlane) *MirroredCopyEachCommand {
	c := &MirroredCopyEachCommand{bodies: slices.Clone(bodies), plane: copyMirrorPlane(plane)}
	recordBodies(&c.state, c.bodies)
	return c
}

// MirroredCopyEachCommand mirrors copies of several bodies. Build it with
// [MirroredCopyEach].
type MirroredCopyEachCommand struct {
	state  opcommand.State // consumed flag and first recorded fault
	bodies []*Body         // copied at MirroredCopyEach
	plane  MirrorPlane     // copied at MirroredCopyEach
}

// Do mirrors copies of the bodies, or returns the error of the first gate that
// refuses, with nothing committed. A nil ctx is ErrDegenerate, and a second
// call returns ErrConsumed.
//
//go:noinline
func (c *MirroredCopyEachCommand) Do(ctx context.Context) ([]*Body, error) {
	return runSeveralCommand(ctx, &c.state, OperationMirroredCopy, c.run)
}

func (c *MirroredCopyEachCommand) run(ctx context.Context) ([]*Body, error) {
	return publishCopies(ctx, c.bodies, OperationMirroredCopy, func(ctx context.Context, b *Body) (*Body, error) {
		return (&MirroredCopyCommand{b: b, plane: c.plane}).run(ctx)
	})
}

// PatternCopiesEach returns the command that repeats several bodies by one spec
// at once. Do returns Count−1 new live bodies for each of bodies and leaves
// every source live, ordered by instance and then by body: instance i of
// bodies[k] is at (i−1)·len(bodies)+k. Each is the body [PatternCopies] of
// that source gives at that instance. The whole call is one operation of
// [OperationHistory], with kind [OperationPatternCopies]. The operands are
// gated as [CopyEach] gates them, and spec as [PatternCopies] gates it.
func PatternCopiesEach(bodies []*Body, spec PatternSpec) *PatternCopiesEachCommand {
	c := &PatternCopiesEachCommand{bodies: slices.Clone(bodies), spec: copyPatternSpec(spec)}
	recordBodies(&c.state, c.bodies)
	return c
}

// PatternCopiesEachCommand repeats several bodies as separate live copies.
// Build it with [PatternCopiesEach].
type PatternCopiesEachCommand struct {
	state  opcommand.State // consumed flag and first recorded fault
	bodies []*Body         // copied at PatternCopiesEach
	spec   PatternSpec     // copied at PatternCopiesEach
}

// Do builds the copies and returns them, or returns the error of the first gate
// that refuses, with nothing committed. A nil ctx is ErrDegenerate, and a
// second call returns ErrConsumed.
//
//go:noinline
func (c *PatternCopiesEachCommand) Do(ctx context.Context) ([]*Body, error) {
	return runSeveralCommand(ctx, &c.state, OperationPatternCopies, c.run)
}

func (c *PatternCopiesEachCommand) run(ctx context.Context) ([]*Body, error) {
	d, err := severalBodies(c.bodies)
	if err != nil {
		return nil, err
	}
	spec, err := resolvePatternSpec(c.spec)
	if err != nil {
		return nil, err
	}
	stage, err := buildEach(ctx, d, c.bodies, producerID(spec.Count-1), func(ctx context.Context, b *Body) ([]*Body, error) {
		return patternCopies(ctx, b, c.spec)
	})
	if err != nil {
		return nil, err
	}
	n := len(c.bodies)
	out := make([]*Body, n*(spec.Count-1))
	containers := make([]*Container, len(out))
	for k, r := range stage.results {
		for i, body := range r.outputs {
			out[i*n+k], containers[i*n+k] = body, r.container
		}
	}
	if err := d.publishStage(ctx, OperationPatternCopies, stage.inputs(), out, nil, containers, producerID(len(out))); err != nil {
		return nil, err
	}
	return out, nil
}
