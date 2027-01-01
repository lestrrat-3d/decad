package decad

import (
	"context"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/featureoption"
	"github.com/lestrrat-3d/decad/internal/opcommand"
	"github.com/lestrrat-3d/sketch"
	"github.com/lestrrat-3d/units"
)

// errNoCutTargets is the refusal of an empty target list.
var errNoCutTargets = fmt.Errorf(`%w: a profile cut of several bodies needs at least one body`, ErrDegenerate)

// CutExtrudeBodies removes from each of targets the volume that sweeping
// profiles of s along the sketch normal per e would fill, as one feature
// (agent-docs/cut-profile-design.md §2). Do returns the results in the order of
// targets and retires every target. Each result is the body [CutExtrude] gives
// for that target alone, read against the document as it was before the call,
// and stays in that target's container. A ThroughAll or ToFace stop therefore
// reads no other target's result.
//
// Every target MUST be a live solid of one document, each named once. An empty
// list, a nil target or a repeated target is ErrDegenerate, ahead of any
// target's own refusal. Every other refusal is CutExtrude's, for the first
// target in the list that refuses. A refusal leaves every target live and the
// document unchanged. The history records one OperationCutExtrude
// whose consumed inputs are targets and whose outputs are the results.
func CutExtrudeBodies(targets []*Body, s *sketch.Sketch, profiles []*sketch.Profile,
	e Extent) *CutExtrudeBodiesCommand {
	c := &CutExtrudeBodiesCommand{targets: slices.Clone(targets), s: s, profiles: slices.Clone(profiles),
		e: copyExtent(e)}
	recordCutTargets(&c.state, c.targets)
	return c
}

// CutExtrudeBodiesCommand removes the volume a profile extrude would fill from
// several bodies. Build it with [CutExtrudeBodies].
type CutExtrudeBodiesCommand struct {
	state    opcommand.State             // consumed flag and first recorded fault
	targets  []*Body                     // copied at CutExtrudeBodies
	s        *sketch.Sketch              // stored as given
	profiles []*sketch.Profile           // copied at CutExtrudeBodies
	e        Extent                      // copied at CutExtrudeBodies, with the selector of a ToFace stop
	taper    opcommand.Slot[units.Value] // set by Taper
	start    opcommand.Slot[units.Value] // set by StartOffset
}

// Taper leans the tool's walls as [CutExtrudeCommand.Taper] does. A second call
// replaces the first.
func (c *CutExtrudeBodiesCommand) Taper(a units.Value) *CutExtrudeBodiesCommand {
	c.taper.Set(a, featureoption.ValidateTaper(a))
	return c
}

// StartOffset starts each tool's sweep on an offset plane, as
// [CutExtrudeCommand.StartOffset] does. A second call replaces the first.
func (c *CutExtrudeBodiesCommand) StartOffset(d units.Value) *CutExtrudeBodiesCommand {
	c.start.Set(d, featureoption.ValidateStartOffset(d))
	return c
}

// Do cuts the targets and retires them, or returns the error of the first gate
// that refuses, leaving every target live and the document unchanged. A nil ctx
// is ErrDegenerate, and a second call returns ErrConsumed.
//
//go:noinline
func (c *CutExtrudeBodiesCommand) Do(ctx context.Context) ([]*Body, error) {
	return runCommandEach(ctx, &c.state, OperationCutExtrude, c.run)
}

func (c *CutExtrudeBodiesCommand) run(ctx context.Context) ([]*Body, error) {
	return cutBodies(ctx, OperationCutExtrude, c.targets, c.s, c.profiles, extrudeCutTool(c.s, c.e, c.taper, c.start))
}

// CutRevolveBodies removes from each of targets the volume that revolving
// profiles of s about axis through a would fill, as one feature. It has the
// results, gates and failure behaviour of [CutExtrudeBodies], with each result
// the body [CutRevolve] gives for that target alone. The history records one
// OperationCutRevolve.
func CutRevolveBodies(targets []*Body, s *sketch.Sketch, profiles []*sketch.Profile, axis Axis,
	a AngularExtent) *CutRevolveBodiesCommand {
	c := &CutRevolveBodiesCommand{targets: slices.Clone(targets), s: s, profiles: slices.Clone(profiles),
		axis: copyAxis(axis), a: copyAngularExtent(a)}
	recordCutTargets(&c.state, c.targets)
	return c
}

// CutRevolveBodiesCommand removes the volume a profile revolve would fill from
// several bodies. Build it with [CutRevolveBodies]. It has no method.
type CutRevolveBodiesCommand struct {
	state    opcommand.State   // consumed flag and first recorded fault
	targets  []*Body           // copied at CutRevolveBodies
	s        *sketch.Sketch    // stored as given
	profiles []*sketch.Profile // copied at CutRevolveBodies
	axis     Axis              // copied at CutRevolveBodies, with the selector of an EdgeAxis
	a        AngularExtent     // copied at CutRevolveBodies, with the selector of a ToFaceAngular stop
}

// Do cuts the targets as [CutExtrudeBodiesCommand.Do] does.
//
//go:noinline
func (c *CutRevolveBodiesCommand) Do(ctx context.Context) ([]*Body, error) {
	return runCommandEach(ctx, &c.state, OperationCutRevolve, c.run)
}

func (c *CutRevolveBodiesCommand) run(ctx context.Context) ([]*Body, error) {
	return cutBodies(ctx, OperationCutRevolve, c.targets, c.s, c.profiles, revolveCutTool(c.s, c.axis, c.a))
}

func recordCutTargets(s *opcommand.State, targets []*Body) {
	if len(targets) == 0 {
		s.Record("targets", errNoCutTargets)
	}
	if slices.Contains(targets, nil) {
		s.Record("targets", errNilBody)
	}
}

// cutTargetResult is one target's cut before the commit: the built result and the producer numbers taken once it is
// built, counted from the first of the call.
type cutTargetResult struct {
	combinedResult
	taken producerID
}

// cutBodies cuts each target by its own tools, as a cut of that target alone does, and publishes every result in one
// commit. It is in root because it reads the bodies' private document handle and publishes the operation.
func cutBodies(ctx context.Context, kind OperationKind, targets []*Body, s *sketch.Sketch,
	profiles []*sketch.Profile, build profileTool) ([]*Body, error) {
	if targets[0].n.Doc == nil {
		return nil, fmt.Errorf(`%w: the body belongs to no document`, ErrDegenerate)
	}
	if err := checkCutSection(s, profiles); err != nil {
		return nil, err
	}
	d := documentHandle(targets[0].n.Doc)
	for i, target := range targets { // a fault of the list comes ahead of any target's refusal
		if slices.Contains(targets[:i], target) {
			return nil, fmt.Errorf(`%w: targets[%d] names a body the list already holds`, ErrDegenerate, i)
		}
	}

	var taken producerID
	results := make([]*Body, len(targets))
	inputs := make([]OperationInput, 0, len(targets))
	consumed := make([]*Body, 0, len(targets))
	for i, target := range targets {
		// A target is checked at its own turn, so the call reports the first target that refuses.
		if err := d.checkCutTarget(target); err != nil {
			return nil, fmt.Errorf(`targets[%d]: %w`, i, err)
		}
		// Each target takes its own retries, so it is cut by the route a cut of it alone takes.
		attempt := func(inTurn bool) func(context.Context) (cutTargetResult, error) {
			return func(ctx context.Context) (cutTargetResult, error) {
				return cutOneOfBodies(ctx, d, kind, target, profiles, inTurn, build, taken)
			}
		}
		var inTurn func(context.Context) (cutTargetResult, error)
		if len(profiles) > 1 {
			inTurn = attempt(true)
		}
		cut, err := orElse(ctx, attempt(false), inTurn)
		if err != nil {
			if ctxErr := ctx.Err(); ctxErr != nil {
				return nil, ctxErr
			}
			return nil, fmt.Errorf(`targets[%d]: %w`, i, err)
		}
		taken = cut.taken
		results[i] = cut.result
		inputs = append(inputs, cut.inputs...)
		consumed = append(consumed, cut.consumed...)
	}
	if err := d.publishCutBodies(ctx, kind, inputs, results, consumed, taken); err != nil {
		return nil, err
	}
	return results, nil
}

// cutOneOfBodies builds one target's cut, numbering its private bodies and booleans after the taken numbers of the
// targets before it. Its tools are gone when it returns, so a stop of the next target's tool does not read them. What
// a commit does with the run's context happens here, under the context of the run that built the result.
func cutOneOfBodies(ctx context.Context, d *Document, kind OperationKind, target *Body, profiles []*sketch.Profile,
	inTurn bool, build profileTool, taken producerID) (cutTargetResult, error) {
	toolCtx, capture := privateConstructionContext(ctx)
	capture.advanceProducerSpan(taken)
	var tools []*Body
	defer func() { removeTools(ctx, tools) }()
	built, err := buildProfileCut(ctx, toolCtx, d, kind, target, profiles, inTurn, build, capture, &tools)
	if err != nil {
		return cutTargetResult{}, err
	}
	publicOperands(ctx, built.inputs, built.consumed, built.result)
	inheritHeldChecks(ctx, built.inputs, built.result)
	return cutTargetResult{combinedResult: built, taken: built.prefix + built.span}, nil
}

// publishCutBodies publishes one operation that replaces each of consumed by the result at the same place in produced,
// each result in its own target's container. It is in root because it writes the document's live set and history.
func (d *Document) publishCutBodies(ctx context.Context, kind OperationKind, inputs []OperationInput,
	produced, consumed []*Body, span producerID) error {
	operation := d.operation(kind, inputs, produced...)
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
	for i, gone := range consumed {
		body := bodyIdentityNode(produced[i])
		d.n.TagLocked(st, body)
		dest := d.destinationLocked(ctx, nil, []*Body{gone})
		d.retire(gone)
		d.n.LiveSet = append(d.n.LiveSet, body)
		d.placeLocked(body, dest)
		stampOperationWarningKind(produced[i], kind)
	}
	d.appendOperationLocked(operation)
	return nil
}
