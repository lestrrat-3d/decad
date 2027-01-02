package decad

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/booleandispatch"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/opcommand"
	"github.com/lestrrat-3d/decad/internal/opdiagnostic"
	"github.com/lestrrat-3d/decad/internal/orderedwork"
	"github.com/lestrrat-3d/decad/internal/patternassembly"
	"github.com/lestrrat-3d/decad/internal/patternrecord"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// This file is PatternCopies (agent-docs/mirror-pattern-design.md §4.3, §6.2):
// repeating a body along a line or about an axis, each instance a new live
// body. Where the receiver is a straight or stacked prism and the motion
// keeps it co-directional, an instance keeps the receiver's frame and
// placement and moves its RECORD in the plane, with the motion's rounding
// charged into its section displacement; every other instance is a
// Copy under the composed rigid motion.

// PatternSpec is how a pattern lays out its instances: a [LinearPattern] or
// a [CircularPattern]. The set is sealed.
type PatternSpec interface{ patternSpec() }

// LinearPattern places instance i at i·Step along Dir, i = 0..Count-1.
// Instance 0 is the receiver itself. Dir is a direction (dimensionless,
// non-zero, not normalised by the caller); Step is a length magnitude, and
// its sense is Dir's.
type LinearPattern struct {
	Dir   r3.Vec
	Step  units.Value
	Count int
}

// CircularPattern places instance i rotated by i/Count of a turn, right-handed
// about the axis through Center along Axis, i = 0..Count-1. The step angle is
// denoted by Count, never by a float, so a quarter turn is exactly a quarter
// turn. Center need not lie on the receiver's own sweep axis.
type CircularPattern struct {
	Center, Axis r3.Vec
	Count        int
}

func (LinearPattern) patternSpec()   {}
func (CircularPattern) patternSpec() {}

func resolvePatternSpec(spec PatternSpec) (patternrecord.Spec, error) {
	errNil := fmt.Errorf(`%w: a nil pattern spec names no pattern`, ErrDegenerate)
	switch s := spec.(type) {
	case *LinearPattern:
		if s == nil {
			return patternrecord.Spec{}, errNil
		}
		value := *s
		return patternrecord.ResolveLinear(value.Dir, value.Step, value.Count)
	case *CircularPattern:
		if s == nil {
			return patternrecord.Spec{}, errNil
		}
		value := *s
		return patternrecord.ResolveCircular(value.Center, value.Axis, value.Count)
	case LinearPattern:
		return patternrecord.ResolveLinear(s.Dir, s.Step, s.Count)
	case CircularPattern:
		return patternrecord.ResolveCircular(s.Center, s.Axis, s.Count)
	default:
		return patternrecord.Spec{}, errNil
	}
}

// copyPatternSpec copies spec at the call that stores it
// (agent-docs/command-api-design.md rule A3): a pointer to a variant is
// replaced by a pointer to a copy of its value, so a later write through the
// caller's pointer does not reach the command.
func copyPatternSpec(spec PatternSpec) PatternSpec {
	switch s := spec.(type) {
	case *LinearPattern:
		if s != nil {
			cp := *s
			return &cp
		}
	case *CircularPattern:
		if s != nil {
			cp := *s
			return &cp
		}
	}
	return spec
}

// PatternCopies returns the command that repeats b by spec. Do returns Count−1
// new live bodies, instances 1..Count−1 of spec in order, and leaves b live
// (agent-docs/mirror-pattern-design.md §4.3).
//
// The gates are Copy's — a nil context or a nil b is ErrDegenerate, a body
// this evaluator did not build is ErrUnsupported, a retired or foreign b is
// refused — plus the spec's own: a nil spec or a Count below 2 is
// ErrDegenerate; a non-finite Dir, Axis or Center is ErrNotFinite and a zero
// Dir or Axis ErrDegenerate; a Step that is not a length is ErrUnitKind, a
// negative one ErrNegativeMagnitude and a zero one ErrDegenerate. Every
// instance is built before any is registered, so a refusal or a canceled
// context leaves the document unchanged.
//
// A straight or stacked prism patterned along a direction exactly
// perpendicular to its sweep, or about an axis bit-identical to its sweep
// normal, keeps one frame: each instance is the receiver's own record moved
// in its plane, so a pattern of integer-millimetre holes stays Exact. Its
// readings carry the motion's rounding as a section displacement.
//
// To join the instances to a base, pass the base, b and the result to one
// [Union]: Union(append([]*Body{base, b}, copies...)...).Do(ctx). A refused
// Union leaves every operand live, the copies included; [Remove] them.
func PatternCopies(b *Body, spec PatternSpec) *PatternCopiesCommand {
	c := &PatternCopiesCommand{b: b, spec: copyPatternSpec(spec)}
	if b == nil {
		c.state.Record("body", errNilBody)
	}
	return c
}

// PatternCopiesCommand repeats a body as separate live copies. Build it with
// [PatternCopies].
type PatternCopiesCommand struct {
	state opcommand.State // consumed flag and first recorded fault
	b     *Body           // stored as given
	spec  PatternSpec     // copied at PatternCopies
}

// Do builds the copies and returns them, or returns the error of the first
// gate that refuses, with nothing committed. A nil ctx is ErrDegenerate, and a
// second call returns ErrConsumed.
//
//go:noinline
func (c *PatternCopiesCommand) Do(ctx context.Context) ([]*Body, error) {
	return runCommand(ctx, &c.state, OperationPatternCopies, c.run)
}

func (c *PatternCopiesCommand) run(ctx context.Context) ([]*Body, error) {
	return patternCopies(ctx, c.b, c.spec)
}

// patternCopies is PatternCopies' implementation. ctx is not nil, and the
// errors it returns carry no operation tag
// (agent-docs/command-api-design.md §11).
func patternCopies(ctx context.Context, b *Body, spec PatternSpec) ([]*Body, error) {
	d, b, rp, keeping, err := b.patternReceiver(ctx, spec)
	if err != nil {
		return nil, err
	}
	if err := askBooleans(ctx, b); err != nil {
		return nil, err
	}
	out, err := sharedPatternPlacements(ctx, d, rp, b, keeping)
	if err != nil {
		return nil, err
	}
	if out == nil {
		out, err = rp.buildInstances(ctx, d, d.producerAt(ctx), bodyNode(b).ReadPayload(), keeping)
		if err != nil {
			return nil, err
		}
	}
	for i, instance := range out {
		motion, err := rp.WorldMotion(i + 1)
		if err != nil {
			return nil, err
		}
		carryCorners(instance, b, motion)
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	if err := d.commitOperationManyIn(ctx, d.bodyContainer(b), OperationPatternCopies,
		[]OperationInput{{Body: b, Role: operationRoleSource, Use: InputReferenced}}, out); err != nil {
		return nil, err
	}
	return out, nil
}

// patternReceiver runs the gates PatternCopies and Patterned share, then
// decides §4.3's frame-keeping arm for the receiver.
func (b *Body) patternReceiver(ctx context.Context, spec PatternSpec) (*Document, *Body, resolvedPattern, bool, error) {
	if b == nil || b.n.Doc == nil {
		return nil, nil, resolvedPattern{}, false, fmt.Errorf(`%w: the body belongs to no document`, ErrDegenerate)
	}
	d := documentHandle(b.n.Doc)
	if err := d.requireLive(b); err != nil {
		return nil, nil, resolvedPattern{}, false, err
	}
	resolved, err := resolvePatternSpec(spec)
	if err != nil {
		return nil, nil, resolvedPattern{}, false, err
	}
	rp := resolvedPattern{Spec: resolved}
	if err := readOperands(ctx, &b); err != nil {
		return nil, nil, resolvedPattern{}, false, err
	}
	payload := bodyNode(b).ReadPayload()
	if payload == nil {
		return nil, nil, resolvedPattern{}, false, fmt.Errorf(`%w: this evaluator cannot copy a body it did not build`, ErrUnsupported)
	}
	if err := ctx.Err(); err != nil {
		return nil, nil, resolvedPattern{}, false, err
	}
	keeping, err := patternassembly.KeepsFrame(proofbound.NewWorkBudget(ctx), rp.Spec, payload)
	if err != nil {
		return nil, nil, resolvedPattern{}, false, err
	}
	// A turned Cut's instances all come from its mesh where any of them leaves an exact placement.
	if !keeping && b.spare != nil && b.spare.turned && rp.leavesExact(payload.Transform()) {
		if b, err = b.turnedMesh(ctx); err != nil {
			return nil, nil, resolvedPattern{}, false, err
		}
	}
	return d, b, rp, keeping, nil
}

// leavesExact reports whether any instance places a source at source off an exact placement. A motion that refuses
// counts for nothing here: buildInstances refuses it.
func (rp resolvedPattern) leavesExact(source r3.Transform) bool {
	exact := func(i int) bool {
		m, err := rp.WorldMotion(i)
		if err != nil {
			return true
		}
		composed, err := composePatternMotion(source, m)
		return err != nil || booleandispatch.MovedExactly(composed)
	}
	for i := 1; i < rp.Count; i++ {
		if !exact(i) {
			return true
		}
	}
	return false
}

// buildInstances builds instances 1..Count−1 under the producer identities
// base, base+1, ..., registering none of them.
func (rp resolvedPattern) buildInstances(ctx context.Context, d *Document, base producerID, payload topo.Payload, keeping bool) ([]*Body, error) {
	if p, ok := payload.(prismrecord.Payload); ok && p.Walks != nil && p.Walks.Metered && p.Walks.Spent != 0 && rp.Count > 2 {
		// Placed builds check the record match before reusing these controls.
		spans := make([]freeform.BezierSpan, 0, 128)
		for _, walk := range p.Walks.Outer[:min(cap(spans), len(p.Walks.Outer))] {
			spans = append(spans, walk.Spans[:min(len(walk.Spans), cap(spans)-len(spans))]...)
		}
		ctx = freeform.WithSpanConvexityMemo(ctx, spans)
	}
	out := make([]*Body, rp.Count-1)
	build := func(i int) error {
		if err := ctx.Err(); err != nil {
			return err
		}
		ref := base + producerID(i-1)
		var body *Body
		var err error
		if keeping {
			var node *topo.Body
			var fallback bool
			node, fallback, err = patternassembly.FrameKeepingInstance(ctx,
				envOf(documentNode(d), ref), rp.Spec, payload, i)
			if err != nil {
				return err
			}
			if fallback {
				body, err = rp.placedInstance(ctx, d, ref, payload, i)
			} else {
				body, err = bodyResult(node, nil)
			}
		} else {
			body, err = rp.placedInstance(ctx, d, ref, payload, i)
		}
		out[i-1] = body
		return err
	}
	// Instance 1 is built alone, so whatever the receiver computes on first use is in place before the rest.
	if err := build(1); err != nil {
		return nil, err
	}
	rest := rp.Count - 2
	// Each takes no poll: a poll's error replaces one an instance has already returned, which the one-goroutine order
	// would report. build reads ctx before each instance, so cancellation still stops the rest.
	if _, err := orderedwork.Each(rest, patternassembly.InstanceWorkers(ctx, payload, keeping, rest), 1, nil,
		func(k int) error { return build(k + 2) }); err != nil {
		return nil, err
	}
	return out, nil
}

// resolvedPattern adds body construction to a validated neutral pattern spec.
type resolvedPattern struct{ patternrecord.Spec }

// placedInstance is the Copy arm: the payload re-evaluated under its
// placement composed with instance i's motion.
func (rp resolvedPattern) placedInstance(ctx context.Context, d *Document, ref producerID, payload topo.Payload, i int) (*Body, error) {
	if body, ok := rp.quarterTurnedInstance(ctx, d, ref, payload, i); ok {
		return body, nil
	}
	m, err := rp.WorldMotion(i)
	if err != nil {
		return nil, fmt.Errorf(`%w: pattern instance %d has no rigid motion: %s`, ErrDegenerate, i, err)
	}
	composed, err := composePatternMotion(payload.Transform(), m)
	if err != nil {
		return nil, fmt.Errorf(`decad: composing the placement failed: %w`, err)
	}
	return placePayload(ctx, payload, d, ref, composed)
}

// composePatternMotion preserves the world motion's bits for an unplaced source.
func composePatternMotion(source, motion r3.Transform) (r3.Transform, error) {
	if source == r3.Identity() {
		return motion, nil
	}
	return source.Then(motion)
}

// Patterned returns the command that joins every instance of spec into one
// body. Do returns ONE body holding every instance of spec, b included, and
// retires b (agent-docs/mirror-pattern-design.md §4.3, §6.1). Its gates are
// PatternCopies'. The instances combine by the first rule that applies:
//
//  1. A straight prism or a prism group on the frame-keeping arm, or whose
//     turn in its own section plane is exactly the pattern's turn, whose
//     instances sketch proves pairwise disjoint becomes one prism group: a
//     one-slab stacked prism holding every instance's regions on the
//     receiver's frame and interval. No boolean runs. Instances that touch
//     at one point, such as tangent discs, are not disjoint.
//  2. Any other receiver whose instances are proven disjoint is
//     ErrUnsupported: no payload holds disjoint lumps of it. Use
//     PatternCopies and keep the instances as separate bodies.
//  3. Otherwise the instances combine by Union in index order,
//     Union(Union(b0, b1), b2) …, each with that boolean's own gates and
//     refusals, and a refusal is returned as that Union's error.
//
// Every instance and every intermediate result is built before anything is
// registered, so a refusal or a canceled context leaves the document
// unchanged and b live.
func Patterned(b *Body, spec PatternSpec) *PatternedCommand {
	c := &PatternedCommand{b: b, spec: copyPatternSpec(spec)}
	if b == nil {
		c.state.Record("body", errNilBody)
	}
	return c
}

// PatternedCommand repeats a body and joins the instances into one body.
// Build it with [Patterned].
type PatternedCommand struct {
	state opcommand.State // consumed flag and first recorded fault
	b     *Body           // stored as given
	spec  PatternSpec     // copied at Patterned
}

// Do builds the joined body and retires the receiver, or returns the error of
// the first gate that refuses, with nothing committed. A nil ctx is
// ErrDegenerate, and a second call returns ErrConsumed.
//
//go:noinline
func (c *PatternedCommand) Do(ctx context.Context) (*Body, error) {
	return runCommand(ctx, &c.state, OperationPatterned, c.run)
}

func (c *PatternedCommand) run(ctx context.Context) (*Body, error) {
	return patterned(ctx, c.b, c.spec)
}

// patterned is Patterned's implementation. ctx is not nil, and the errors it
// returns carry no operation tag (agent-docs/command-api-design.md §11).
func patterned(ctx context.Context, b *Body, spec PatternSpec) (*Body, error) {
	d, b, rp, keeping, err := b.patternReceiver(ctx, spec)
	if err != nil {
		return nil, err
	}
	if err := askBooleans(ctx, b); err != nil {
		return nil, err
	}
	base := d.producerAt(ctx)
	if b.Kind() != BodySheet {
		group := patternassembly.ParallelGroup
		if keeping {
			group = patternassembly.Group
		}
		sp, ok, err := group(ctx, rp.Spec, bodyNode(b).ReadPayload())
		if err != nil {
			return nil, err
		}
		if ok {
			body, err := bodyResult(stackedrecord.Build(ctx, envOf(documentNode(d), base), sp, stackedrecord.OwnPlan{}))
			if err != nil {
				return nil, err
			}
			if err := ctx.Err(); err != nil {
				return nil, err
			}
			if err := d.commitOperationSpanIn(ctx, nil, OperationPatterned,
				[]OperationInput{{Body: b, Role: operationRoleSource, Use: InputConsumed}}, body, 1, b); err != nil {
				return nil, err
			}
			return body, nil
		}
	}
	instances, err := rp.buildInstances(ctx, d, base, bodyNode(b).ReadPayload(), keeping)
	if err != nil {
		return nil, err
	}
	ref := base + producerID(len(instances))
	acc := b
	var warnings opdiagnostic.CompositeSummaries
	for _, inst := range instances {
		warnings.Add(inst.n.OperationWarnings, int(OperationPatterned))
	}
	for _, inst := range instances {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		acc, err = booleanBody(ctx, meshbool.OpUnion, acc, inst, ref)
		if err != nil {
			return nil, err
		}
		warnings.Add(acc.n.OperationWarnings, int(OperationPatterned))
		ref++
	}
	acc.n.OperationWarnings = warnings.Records()
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	if err := d.commitOperationSpanIn(ctx, nil, OperationPatterned,
		[]OperationInput{{Body: b, Role: operationRoleSource, Use: InputConsumed}}, acc, ref-base, b); err != nil {
		return nil, err
	}
	return acc, nil
}

// quarterTurnedInstance is instance i of a circular pattern of a faceted solid that holds no vertex bound, when the
// instance is a whole number of quarter turns about a world axis (a count of 2 or 4, the axis exactly +X, +Y or +Z or a
// negative one): the turn only exchanges and negates coordinates, so the instance is exact where the 90 degree
// rotation is not, and the instances stay on the exact routes of an axis-square solid
// (agent-docs/orthogonal-design.md B14). ok is false when the instance is not such a turn, or its coordinates
// cannot be held exactly, and the placed copy takes it.
func (rp resolvedPattern) quarterTurnedInstance(ctx context.Context, d *Document, ref producerID, payload topo.Payload, i int) (*Body, bool) {
	held, isFaceted := payload.(facetedPayload)
	if !rp.Circular || !isFaceted || len(held.Tris) == 0 || (4*i)%rp.Count != 0 {
		return nil, false
	}
	for _, beta := range held.VertexBound {
		if beta != 0 {
			return nil, false
		}
	}
	index, sign, ok := unitAxis(rp.Axis)
	if !ok {
		return nil, false
	}
	quarters := ((int(sign)*(4*i/rp.Count))%4 + 4) % 4
	if quarters == 0 {
		return nil, false
	}
	verts, err := quarterTurnVerts(held.Verts, index, quarters, rp.Center)
	if err != nil {
		return nil, false
	}
	mesh, err := NewMeshBody(ctx, verts, held.Tris)
	if err != nil {
		return nil, false
	}
	var body *Body
	if held.ContactAudited {
		body, err = solidFromExactQuarterTurnMeshBodyAt(ctx, d, mesh, ref)
	} else {
		body, err = solidFromMeshBodyAt(ctx, d, mesh, ref)
	}
	if err != nil {
		return nil, false
	}
	facetedrecord.CarryGridBoolean(bodyNode(body), held)
	return body, true
}
