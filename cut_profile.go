package decad

import (
	"context"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/featureoption"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/opcommand"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/sketch"
	"github.com/lestrrat-3d/units"
)

// CutExtrude removes from target the volume that sweeping profiles of s along
// the sketch normal per e would fill, and returns the result, retiring target
// (agent-docs/cut-profile-design.md). It is the feature form of Extrude
// followed by Cut: the swept tool exists only inside the call, is never
// registered, and leaves no body in the document.
//
// Every profile obeys Extrude's gates and Taper, and the extent resolves
// exactly as Extrude resolves it, so a ToFace or ThroughAll stop reads live
// bodies, target among them. Several profiles are one feature: their tools are
// removed together, and profiles whose tools touch or overlap are removed as
// one volume. Where the cut by the united tools is refused as unsupported,
// target is cut by each tool in turn.
//
// target MUST be a live solid. A nil context, target or sketch, or an empty
// or nil profile list, is ErrDegenerate. A tool that removes everything is
// ErrBooleanFailed, and every other refusal is Extrude's or Cut's own. Every
// failure leaves target live and the document unchanged. The history records
// one OperationCutExtrude whose consumed input is target.
func CutExtrude(target *Body, s *sketch.Sketch, profiles []*sketch.Profile, e Extent) *CutExtrudeCommand {
	c := &CutExtrudeCommand{target: target, s: s, profiles: slices.Clone(profiles), e: copyExtent(e)}
	if target == nil {
		c.state.Record("target", errNilBody)
	}
	return c
}

// CutExtrudeCommand removes the volume a profile extrude would fill. Build it
// with [CutExtrude]. It has no SurfaceResult: a cut has no sheet form.
type CutExtrudeCommand struct {
	state    opcommand.State             // consumed flag and first recorded fault
	target   *Body                       // stored as given
	s        *sketch.Sketch              // stored as given
	profiles []*sketch.Profile           // copied at CutExtrude
	e        Extent                      // copied at CutExtrude, with the selector of a ToFace stop
	taper    opcommand.Slot[units.Value] // set by Taper
	start    opcommand.Slot[units.Value] // set by StartOffset
}

// Taper leans the tool's walls as [ExtrudeCommand.Taper] does for each
// profile. A second call replaces the first.
func (c *CutExtrudeCommand) Taper(a units.Value) *CutExtrudeCommand {
	c.taper.Set(a, featureoption.ValidateTaper(a))
	return c
}

// StartOffset starts each tool's sweep on the plane offset from the sketch
// plane by d, as [ExtrudeCommand.StartOffset] does. A second call replaces the
// first.
func (c *CutExtrudeCommand) StartOffset(d units.Value) *CutExtrudeCommand {
	c.start.Set(d, featureoption.ValidateStartOffset(d))
	return c
}

// Do cuts the target and retires it, or returns the error of the first gate
// that refuses, leaving the target live and the document unchanged. A nil ctx
// is ErrDegenerate, and a second call returns ErrConsumed.
//
//go:noinline
func (c *CutExtrudeCommand) Do(ctx context.Context) (*Body, error) {
	var inTurn func(context.Context) (*Body, error)
	if len(c.profiles) > 1 {
		inTurn = c.runInTurn
	}
	return runCommandOr(ctx, &c.state, OperationCutExtrude, c.run, inTurn)
}

func (c *CutExtrudeCommand) run(ctx context.Context) (*Body, error) {
	return c.cut(ctx, false)
}

// runInTurn is the command's second form (orElse): it cuts target by one tool after another.
func (c *CutExtrudeCommand) runInTurn(ctx context.Context) (*Body, error) {
	return c.cut(ctx, true)
}

func (c *CutExtrudeCommand) cut(ctx context.Context, inTurn bool) (*Body, error) {
	return cutProfiles(ctx, OperationCutExtrude, c.target, c.s, c.profiles, inTurn,
		extrudeCutTool(c.s, c.e, c.taper, c.start))
}

func extrudeCutTool(s *sketch.Sketch, e Extent, taper, start opcommand.Slot[units.Value]) profileTool {
	st := extrudeSettings{taper: taper, taperSubject: "Taper", start: start}
	return func(ctx context.Context, d *Document, p *sketch.Profile) (*Body, error) {
		return extrudeTool(ctx, d, s, p, e, st)
	}
}

// CutRevolve removes from target the volume that revolving profiles of s about
// axis through a would fill, and returns the result, retiring target
// (agent-docs/cut-profile-design.md). It is the feature form of Revolve
// followed by Cut, with the gates, grouping and failure behaviour of
// [CutExtrude]. The history records one OperationCutRevolve. It has no
// SurfaceResult: a cut has no sheet form.
func CutRevolve(target *Body, s *sketch.Sketch, profiles []*sketch.Profile, axis Axis,
	a AngularExtent) *CutRevolveCommand {
	c := &CutRevolveCommand{target: target, s: s, profiles: slices.Clone(profiles), axis: copyAxis(axis),
		a: copyAngularExtent(a)}
	if target == nil {
		c.state.Record("target", errNilBody)
	}
	return c
}

// CutRevolveCommand removes the volume a profile revolve would fill. Build it
// with [CutRevolve]. It has no method.
type CutRevolveCommand struct {
	state    opcommand.State   // consumed flag and first recorded fault
	target   *Body             // stored as given
	s        *sketch.Sketch    // stored as given
	profiles []*sketch.Profile // copied at CutRevolve
	axis     Axis              // copied at CutRevolve, with the selector of an EdgeAxis
	a        AngularExtent     // copied at CutRevolve, with the selector of a ToFaceAngular stop
}

// Do cuts the target and retires it, or returns the error of the first gate
// that refuses, leaving the target live and the document unchanged. A nil ctx
// is ErrDegenerate, and a second call returns ErrConsumed.
//
//go:noinline
func (c *CutRevolveCommand) Do(ctx context.Context) (*Body, error) {
	var inTurn func(context.Context) (*Body, error)
	if len(c.profiles) > 1 {
		inTurn = c.runInTurn
	}
	return runCommandOr(ctx, &c.state, OperationCutRevolve, c.run, inTurn)
}

func (c *CutRevolveCommand) run(ctx context.Context) (*Body, error) {
	return c.cut(ctx, false)
}

// runInTurn is the command's second form (orElse): it cuts target by one tool after another.
func (c *CutRevolveCommand) runInTurn(ctx context.Context) (*Body, error) {
	return c.cut(ctx, true)
}

func (c *CutRevolveCommand) cut(ctx context.Context, inTurn bool) (*Body, error) {
	return cutProfiles(ctx, OperationCutRevolve, c.target, c.s, c.profiles, inTurn,
		revolveCutTool(c.s, c.axis, c.a))
}

func revolveCutTool(s *sketch.Sketch, axis Axis, a AngularExtent) profileTool {
	return func(ctx context.Context, d *Document, p *sketch.Profile) (*Body, error) {
		return revolve(ctx, d, s, p, axis, a, false)
	}
}

// cutProfiles builds one private tool per profile with build and cuts target
// by their union in one commit, or by each in turn where inTurn is set.
func cutProfiles(ctx context.Context, kind OperationKind, target *Body, s *sketch.Sketch,
	profiles []*sketch.Profile, inTurn bool, build profileTool) (*Body, error) {
	if target == nil || target.n.Doc == nil {
		return nil, fmt.Errorf(`%w: the body belongs to no document`, ErrDegenerate)
	}
	if err := checkCutSection(s, profiles); err != nil {
		return nil, err
	}
	d := documentHandle(target.n.Doc)
	if err := d.checkCutTarget(target); err != nil {
		return nil, err
	}
	toolCtx, capture := privateConstructionContext(ctx)
	var tools []*Body
	defer func() { removeTools(ctx, tools) }()
	built, err := buildProfileCut(ctx, toolCtx, d, kind, target, profiles, inTurn, build, capture, &tools)
	if err != nil {
		return nil, err
	}
	if err := d.commitOperationSpanPrefixIn(ctx, nil, kind, built.inputs, built.result, built.prefix, built.span,
		built.consumed...); err != nil {
		return nil, err
	}
	return built.result, nil
}

// profileTool builds the private tool one profile sweeps.
type profileTool func(context.Context, *Document, *sketch.Profile) (*Body, error)

func checkCutSection(s *sketch.Sketch, profiles []*sketch.Profile) error {
	if s == nil {
		return fmt.Errorf(`%w: a profile cut requires a non-nil sketch`, ErrDegenerate)
	}
	if len(profiles) == 0 {
		return fmt.Errorf(`%w: a profile cut needs at least one profile`, ErrDegenerate)
	}
	return nil
}

// checkCutTarget is the gate a profile cut puts each target through: a live solid of d.
func (d *Document) checkCutTarget(target *Body) error {
	if err := d.requireLive(target); err != nil {
		return err
	}
	if target.Kind() != BodySolid {
		return fmt.Errorf(`%w: a profile cut needs a solid target`, ErrNotSolid)
	}
	return nil
}

// buildProfileCut cuts target by the tools of profiles and commits nothing. It adds every tool it registers to
// tools, on a refusal too, and the caller removes them. It stays in root because it reads the body's private document
// handle and owns the private tool bodies' registration; the cut itself is buildCombined.
func buildProfileCut(ctx, toolCtx context.Context, d *Document, kind OperationKind, target *Body,
	profiles []*sketch.Profile, inTurn bool, build profileTool, capture *operationHistoryCapture,
	tools *[]*Body) (combinedResult, error) {
	var none combinedResult
	for _, p := range profiles {
		if p == nil {
			return none, fmt.Errorf(`%w: a profile cut was given a nil profile`, ErrDegenerate)
		}
		tool, err := build(toolCtx, d, p)
		if err != nil {
			return none, err
		}
		*tools = append(*tools, tool)
	}
	if len(*tools) != 1 || !target.turnedHoles() { // one tool may be one more hole of that record, and buildCombined reads on
		if err := readOperands(ctx, &target); err != nil {
			return none, err
		}
	}
	ordered := *tools
	merge := false // the tools in turn keep the order of the profiles
	if !inTurn {
		var err error
		if ordered, merge, err = planTools(ctx, target, ordered); err != nil {
			return none, err
		}
	}
	return buildCombined(ctx, d, kind, target, meshbool.OpCut, ordered, merge, nil, capture)
}

// planTools reports whether a profile cut unites its tools before cutting, and
// the tools in the order it applies them. Several tools are united unless they
// are prisms with an order in which each cuts target alone
// (prismcells.OrderApartTools).
func planTools(ctx context.Context, target *Body, tools []*Body) ([]*Body, bool, error) {
	if len(tools) < 2 {
		return tools, false, nil
	}
	base, ok := bodyNode(target).ReadPayload().(prismrecord.Payload)
	if !ok {
		return tools, true, nil
	}
	prisms := make([]prismrecord.Payload, len(tools))
	for i, tool := range tools {
		p, ok := bodyNode(tool).ReadPayload().(prismrecord.Payload)
		if !ok {
			return tools, true, nil
		}
		prisms[i] = p
	}
	order, ok, err := prismcells.OrderApartTools(proofbound.NewWorkBudget(ctx), base, prisms)
	if err != nil || !ok {
		return tools, true, err
	}
	ordered := make([]*Body, len(order))
	for i, j := range order {
		ordered[i] = tools[j]
	}
	return ordered, false, nil
}
