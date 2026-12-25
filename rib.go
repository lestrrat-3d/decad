package decad

import (
	"context"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/opcommand"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/ribplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/sketch"
	"github.com/lestrrat-3d/units"
)

// ribTolerance is the slack, in millimetres, within which WebPath treats a tool
// and the body as touching when it compares their bounding boxes.
const ribTolerance = 1e-9

// ribSetup is what WebPath reads from its common arguments.
type ribSetup struct {
	d              *Document
	thick, overrun float64
	frame          r3.Frame
}

// newRibSetup runs the gates WebPath applies before it reads its path: a
// live solid body, a sketch, a thickness and an overrun.
func newRibSetup(ctx context.Context, b *Body, s *sketch.Sketch, thickness units.Value, set webSettings) (ribSetup, error) {
	var rs ribSetup
	if b == nil || b.n.Doc == nil {
		return rs, fmt.Errorf(`%w: the body belongs to no document`, ErrDegenerate)
	}
	rs.d = documentHandle(b.n.Doc)
	if err := rs.d.requireLive(b); err != nil {
		return rs, err
	}
	if b.Kind() != BodySolid {
		return rs, fmt.Errorf(`%w: a rib needs a solid body`, ErrNotSolid)
	}
	if s == nil {
		return rs, fmt.Errorf(`%w: a rib needs a sketch`, ErrDegenerate)
	}
	var err error
	if rs.thick, err = sectionrecord.MagnitudeIn(thickness, units.Length, units.Millimeter, "the rib thickness"); err != nil {
		return rs, err
	}
	if set.overrunErr != nil {
		return rs, subjectError(OperationWeb, "Overrun", set.overrunErr)
	}
	rs.overrun = set.overrun
	if rs.frame, err = s.Plane().Frame(); err != nil {
		return rs, fmt.Errorf(`%w: the sketch plane has no frame: %s`, ErrDegenerate, err)
	}
	return rs, nil
}

// WebPath adds one rib along each entity of path, a run of lines and arcs of s in
// the order given, and returns the result, retiring b (agent-docs/rib-design.md).
// A path of one entity is one rib.
//
// A *sketch.Line rib is the line thickened across its width by thickness,
// centred on the line. A *sketch.Arc rib is the arc, which sweeps
// counter-clockwise from its Start to its End, thickened the same way into an
// annular band. The arc's end points MUST lie on one circle about its centre.
// Each outline is extruded by e from the plane of s, where e is any Extent that
// Extrude accepts, resolved against that plane exactly as for an Extrude of the
// outline. The ribs share one thickness, extent and overrun, and may cross or
// meet. They are united with one another in path order and joined to b with
// Union in one commit, which records one OperationWeb entry. The result has the
// exactness Union gives for the same bodies.
//
// Ribs that meet end to end, as the legs of a polyline or an arc and the lines
// either side of it do, need an overrun to overlap at the joint: with the
// default of zero, two ribs that only touch end faces meet in coplanar contact,
// which Union refuses.
//
// b MUST be a live solid. A nil context, sketch or body, an empty path, an
// entity that is nil, neither a line nor an arc, not an entity of s or stale, a
// line with no length, a zero thickness, an arc rib so thick that its inner edge
// reaches the arc's centre, and an overrun that would wrap an arc rib a full
// turn are ErrDegenerate. A negative thickness or overrun is
// ErrNegativeMagnitude, and either of the wrong unit kind is ErrUnitKind. A rib
// whose bounding box is disjoint from b's, and ribs that Union certifies add no
// volume to b, are ErrDegenerate. A union the evaluator cannot decide is the
// union's own error. Every failure leaves the document unchanged and b live.
func WebPath(b *Body, s *sketch.Sketch, path []sketch.Entity, thickness units.Value, e Extent) *WebPathCommand {
	c := &WebPathCommand{b: b, s: s, path: slices.Clone(path), thickness: thickness, e: copyExtent(e)}
	if b == nil {
		c.state.Record("body", errNilBody)
	}
	return c
}

// WebPathCommand adds a rib along each entity of a path. Build it with
// [WebPath].
type WebPathCommand struct {
	state     opcommand.State             // consumed flag and first recorded fault
	b         *Body                       // stored as given
	s         *sketch.Sketch              // stored as given
	path      []sketch.Entity             // copied at WebPath
	thickness units.Value                 // gated at Do
	e         Extent                      // copied at WebPath, with the selector of a ToFace stop
	draft     opcommand.Slot[units.Value] // set by Draft
	overrun   opcommand.Slot[float64]     // set by Overrun; millimetres
}

// Draft leans the rib's walls by a draft angle
// (agent-docs/rib-design.md §7). A positive angle makes the rib thinner as it
// rises from the plane of the sketch, the way a moulded or cast rib releases
// from its tool, and a negative one thicker. The angle is
// [ExtrudeCommand.Taper]'s, so the lean is measured from the sketch plane, the
// ends lean too, and a draft at or past a right angle is ErrDegenerate. The
// last call wins and the default is a straight wall. A rib whose outline has a
// corner that an arc meets, such as an arc rib of [WebPath], takes the
// refusals of the drafted [Extrude] it builds.
func (c *WebPathCommand) Draft(angle units.Value) *WebPathCommand {
	c.draft.Set(angle, nil)
	return c
}

// Overrun lengthens every rib by overrun beyond both ends of its line or
// arc, measured along the arc for an arc rib. A rib whose ends only touch a wall of the body is a coplanar contact that
// the union refuses, so a rib that spans a cavity draws its line wall to wall
// and adds an overrun to bury both ends in the walls. overrun is a
// non-negative length, and the last call wins. The default is zero.
func (c *WebPathCommand) Overrun(overrun units.Value) *WebPathCommand {
	var mm float64
	var err error
	if overrun != (units.Value{}) {
		mm, err = sectionrecord.MagnitudeIn(overrun, units.Length, units.Millimeter, "the rib overrun")
	}
	c.overrun.Set(mm, err)
	return c
}

// Do adds the ribs and retires the body, or returns the error of the first
// gate that refuses, leaving the body live and the document unchanged. A nil
// ctx is ErrDegenerate, and a second call returns ErrConsumed.
func (c *WebPathCommand) Do(ctx context.Context) (*Body, error) {
	return runCommand(ctx, &c.state, OperationWeb, c.run)
}

func (c *WebPathCommand) run(ctx context.Context) (*Body, error) {
	var set webSettings
	if c.draft.IsSet() {
		angle, _ := c.draft.Get()
		set.taper = withTaper(angle, "Draft")
	}
	set.overrun, set.overrunErr = c.overrun.Get()
	return webEntities(ctx, c.b, c.s, c.path, c.thickness, c.e, set)
}

// webSettings is what WebPath's implementation reads of its methods: the
// overrun in millimetres with the error validating it, and the extrude
// settings of the draft.
type webSettings struct {
	overrun    float64
	overrunErr error
	taper      extrudeSettings
}

// webEntities builds the outline of each entity, a line or an arc of s, and
// joins the ribs to b.
func webEntities(ctx context.Context, b *Body, s *sketch.Sketch, entities []sketch.Entity,
	thickness units.Value, e Extent, set webSettings) (*Body, error) {
	rs, err := newRibSetup(ctx, b, s, thickness, set)
	if err != nil {
		return nil, err
	}
	if len(entities) == 0 {
		return nil, fmt.Errorf(`%w: a rib needs at least one line or arc`, ErrDegenerate)
	}
	var outlines []ribOutline
	for _, entity := range entities {
		if entity == nil || !slices.Contains(s.Entities(), entity) {
			return nil, fmt.Errorf(`%w: a rib entity is nil or is not an entity of the sketch`, ErrDegenerate)
		}
		switch v := entity.(type) {
		case *sketch.Line:
			if v.IsStale() {
				return nil, fmt.Errorf(`%w: a rib line is stale`, ErrDegenerate)
			}
			corners, err := ribplan.Footprint(v.Start.X(), v.Start.Y(), v.End.X(), v.End.Y(), rs.thick, rs.overrun)
			if err != nil {
				return nil, err
			}
			outlines = append(outlines, ribOutline{corners: &corners})
		case *sketch.Arc:
			if v.IsStale() {
				return nil, fmt.Errorf(`%w: a rib arc is stale`, ErrDegenerate)
			}
			band, err := ribplan.ArcBand(v.Center.X(), v.Center.Y(), v.Start.X(), v.Start.Y(),
				v.End.X(), v.End.Y(), rs.thick, rs.overrun)
			if err != nil {
				return nil, err
			}
			outlines = append(outlines, ribOutline{band: &band})
		default:
			return nil, fmt.Errorf(`%w: a rib follows a line or an arc, not a %T`, ErrDegenerate, entity)
		}
	}
	return joinRibs(ctx, rs, b, s, outlines, e, set.taper)
}

// ribOutline is the footprint of one rib on the sketch plane: the four corners
// of a thickened line, or the band of a thickened arc.
type ribOutline struct {
	corners *[4][2]float64
	band    *ribplan.Band
}

// joinRibs builds a tool for each outline and joins the tools to b.
func joinRibs(ctx context.Context, rs ribSetup, b *Body, s *sketch.Sketch,
	outlines []ribOutline, e Extent, taper extrudeSettings) (*Body, error) {
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	if err := rs.d.requireSameContainer([]*Body{b}, s); err != nil {
		return nil, err
	}
	var tools []*Body
	defer func() { removeTools(ctx, tools) }()
	toolCtx, history := privateConstructionContext(ctx)
	for _, outline := range outlines {
		tool, err := ribTool(toolCtx, rs.d, rs.frame, outline, e, taper)
		if err != nil {
			return nil, err
		}
		tools = append(tools, tool)
		if err := readOperands(ctx, b); err != nil {
			return nil, err
		}
		if err := requireRibTouches(b, tool); err != nil {
			return nil, err
		}
	}
	return combineTools(ctx, rs.d, OperationWeb, b, meshbool.OpUnion, tools, true, func(result *Body) error {
		return requireRibAddsVolume(b, result)
	}, history, history.snapshot()...)
}

// ribTool extrudes one rib outline on the plane of frame.
func ribTool(ctx context.Context, d *Document, frame r3.Frame, outline ribOutline, e Extent, taper extrudeSettings) (*Body, error) {
	w := sketch.NewWorld()
	pl, err := w.CreatePlaneFromFrame(frame)
	if err != nil {
		return nil, err
	}
	rs, err := w.CreateSketch(pl)
	if err != nil {
		return nil, err
	}
	fixed := func(u, v float64) *sketch.Point {
		p := rs.CreatePoint(u, v)
		rs.Fix(p)
		return p
	}
	switch {
	case outline.corners != nil:
		var points [4]*sketch.Point
		for i, c := range outline.corners {
			points[i] = fixed(c[0], c[1])
		}
		for i := range points {
			rs.CreateLine(points[i], points[(i+1)%len(points)])
		}
	default:
		band := outline.band
		centre := fixed(band.CentreU, band.CentreV)
		u0, v0 := band.Point(band.Inner, band.Start)
		u1, v1 := band.Point(band.Inner, band.End)
		u2, v2 := band.Point(band.Outer, band.End)
		u3, v3 := band.Point(band.Outer, band.Start)
		innerStart, innerEnd, outerEnd, outerStart := fixed(u0, v0), fixed(u1, v1), fixed(u2, v2), fixed(u3, v3)
		rs.CreateArc(centre, innerStart, innerEnd)
		rs.CreateLine(innerEnd, outerEnd)
		rs.CreateArc(centre, outerStart, outerEnd)
		rs.CreateLine(outerStart, innerStart)
	}
	if _, err := rs.Solve(ctx); err != nil {
		return nil, err
	}
	return extrudeTool(ctx, d, rs, rs.Profiles()[0], e, taper)
}

// requireRibTouches refuses a rib whose bounding box certifiably misses b's.
func requireRibTouches(b, tool *Body) error {
	disjoint, err := boundsDisjoint(b, tool)
	if err != nil {
		return err
	}
	if disjoint {
		return fmt.Errorf(`%w: the rib lies outside the body, so it would not attach`, ErrDegenerate)
	}
	return nil
}

// boundsDisjoint reports whether the bounding boxes of a and b certifiably
// share no point. Each box is grown by its own bound, so a true answer is
// certain and a false answer proves nothing.
func boundsDisjoint(a, b *Body) (bool, error) {
	ab, err := a.heldBounds()
	if err != nil {
		return false, err
	}
	bb, err := b.heldBounds()
	if err != nil {
		return false, err
	}
	aBound, err := ab.Bound.In(units.Millimeter)
	if err != nil {
		return false, fmt.Errorf(`%w: the bounds are not representable: %s`, ErrNotFinite, err)
	}
	bBound, err := bb.Bound.In(units.Millimeter)
	if err != nil {
		return false, fmt.Errorf(`%w: the bounds are not representable: %s`, ErrNotFinite, err)
	}
	return ribplan.Disjoint(ab.Min, ab.Max, bb.Min, bb.Max, aBound+bBound+ribTolerance), nil
}

// requireRibAddsVolume refuses a union whose volume certifiably does not
// exceed b's: the ribs lie inside the material already.
func requireRibAddsVolume(before, after *Body) error {
	vb, err := before.operand().Volume()
	if err != nil {
		return err
	}
	va, err := after.Volume()
	if err != nil {
		return err
	}
	volumeBefore := proofbound.MeasuredScalar(vb.Value.Base(), vb.Bound.Base())
	volumeAfter := proofbound.MeasuredScalar(va.Value.Base(), va.Bound.Base())
	if proofbound.ProvesAtMost(volumeAfter, volumeBefore) {
		return fmt.Errorf(`%w: the rib lies inside the body and adds no material`, ErrDegenerate)
	}
	return nil
}
