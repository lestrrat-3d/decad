package decad

import (
	"context"
	"errors"
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/coneaxis"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/opcommand"
	"github.com/lestrrat-3d/decad/internal/revolveangle"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectioncert"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/sketch"
	"github.com/lestrrat-3d/units"
)

// This file is the revolve of agent-docs/evaluator-design.md §6: the
// sealed Axis vocabulary of agent-docs/api-design.md §6.2, the §6 axis-contact
// gates, angular-extent resolution to a sweep interval (the body-relative
// ToFaceAngular stop resolves through stops.go and leaves its body live), and the analytic revolve
// evaluator — Cylinder, Cone, planar-annulus, Sphere and Torus side faces
// per boundary segment kind, caps on partial sweeps (both closing the solid
// and, under SurfaceResult, omitted from a sheet), and Pappus
// measurements with proven float-evaluation bounds.
//
// That evaluator is spread over several files, each with its own doc
// comment: revolveplan.ResolveAxisSide (internal/revolveplan/axis_side.go)
// handles the profile and axis, internal/revolveplan/build.go builds the body, and internal/revolveplan/extent.go
// answers the extent questions asked of the result.

// Axis is what a revolve may spin about (agent-docs/api-design.md §6.2). Sealed:
// the variants are SketchLine, ConstructionAxis and EdgeAxis.
type Axis interface{ axis() }

// SketchLine is a line in the source sketch: its endpoints in the sketch
// plane's own (u, v), millimetres — the §5.2 coordinate carve-out. The axis
// direction, which Along is right-handed
// about, runs from Start toward End. The evaluator lifts it into world space
// through the call's PlaneRecord, so it is coplanar with the profile
// plane by construction.
type SketchLine struct {
	Start Point2 `json:"start"`
	End   Point2 `json:"end"`
}

// ConstructionAxis is an explicit axis in the document: a world-space point
// on the axis (millimetres) and its direction (dimensionless, non-zero —
// the sense Along is right-handed about). A revolve axis must be coplanar
// with the profile plane; one that is not is ErrDegenerate at the call.
type ConstructionAxis struct {
	Origin r3.Vec `json:"origin"`
	Dir    r3.Vec `json:"dir"`
}

// EdgeAxis is a linear edge, selected — never a pointer. Body is what Edge
// resolves against: a Revolve is handed no body, so the axis must name its
// own. Edge MUST resolve to exactly one linear edge of Body — any other
// count is ErrCardinality, zero included (the implicit exactly-one of
// core §12), and a non-linear edge named as an axis is ErrDegenerate. Body
// must be a live body of the same document at the call and is not consumed or
// retired. The axis
// runs from the resolved edge's start vertex toward its end vertex, the
// sense Along is right-handed about.
type EdgeAxis struct {
	Body *Body
	Edge EdgeSelector
}

// The sealed set.
func (SketchLine) axis() {}

func (ConstructionAxis) axis() {}

func (EdgeAxis) axis() {}

// errNilAxis rejects a nil variant pointer: it names no axis to spin about.
// It wraps ErrDegenerate so a typed nil pointer is branchable exactly like
// an untyped nil axis.
var errNilAxis = fmt.Errorf(`%w: nil axis`, ErrDegenerate)

// normalizeAxis returns the value form of a: the variants seal with value
// receivers, so a *SketchLine satisfies Axis as readily as a SketchLine does
// and the call copies the value the pointer names. A nil
// pointer is rejected.
func normalizeAxis(a Axis) (Axis, error) {
	switch a := a.(type) {
	case *SketchLine:
		if a == nil {
			return nil, errNilAxis
		}
		return *a, nil
	case *ConstructionAxis:
		if a == nil {
			return nil, errNilAxis
		}
		return *a, nil
	case *EdgeAxis:
		if a == nil {
			return nil, errNilAxis
		}
		return *a, nil
	case nil:
		return nil, errNilAxis
	default:
		return a, nil
	}
}

// Revolve spins the section sec of sketch s about axis per the angular
// extent a, registers the new body, and returns it. sec is a closed
// [*sketch.Profile], which revolves to a solid (sheet under
// SurfaceResult), or an open [*sketch.Chain], which revolves to a
// sheet. Both are recorded from s; the type argument S is inferred.
//
// A profile section MUST be a profile of s (ErrForeignProfile) and a
// current, unaltered snapshot (ErrStaleProfile or ErrInvalidProfile); an
// invalid profile is also ErrInvalidProfile, and a boundary decad cannot
// record exactly is ErrUnrecordableProfile (core §7). The axis must be
// non-degenerate and coplanar with the profile plane, and it must not pass
// through the region's interior: the region lies in one closed half-plane of
// the axis, and boundary contact is allowed in exactly two forms — a segment
// endpoint on the axis, and a whole line segment lying along it; anything
// else is ErrDegenerate (agent-docs/evaluator-design.md §6). A fitted-spline or
// other Tier A free-form boundary requires proven strict clearance from the
// axis; a free-form contact is ErrUnsupported. SurfaceResult omits the
// two caps a partial sweep closes with and publishes a sheet instead of a
// solid; a full revolution already closes with no cap to omit, so the method
// there yields a closed sheet rather than a refusal (agent-docs/surface-design.md
// §4, Table W).
//
// A chain section MUST be a chain of s and a current, unaltered snapshot,
// with the same sentinels (ErrForeignProfile, ErrStaleProfile,
// ErrInvalidProfile, ErrUnrecordableProfile; agent-docs/sketch-seam-design.md
// §2.2). The axis rules are the profile's, applied to the walk: it lies in
// one closed half-plane of the axis. One free end may lie on the resolved
// axis when its incident wall leaves the axis; it sweeps to a pole rather than
// a rim. Both free ends on the axis, or an on-axis free end whose incident
// walk lies along the axis, are ErrUnsupported (Table R, R22). The result is
// always a sheet — Kind() == BodySheet — one swept wall per off-axis recorded
// segment (agent-docs/surface-design.md §13.4, Table G), with no cap and no closing
// face. A full revolution of the chain is still OPEN: each off-axis free end
// sweeps one free circle, so a chain with one pole has one free rim. A chain
// section therefore returns ErrUnsupported for SurfaceResult, which has
// no solid to toggle. That refusal follows the chain's seam gate and precedes
// the axis, extent and build work (agent-docs/surface-design.md §13.2).
//
// A nil context, document, sketch or section returns ErrDegenerate. The
// context is checked at entry, between recording the section, resolving the
// axis and extent and building the body, and inside the evaluators; a
// canceled context returns ctx.Err() unchanged. Every failure and
// cancellation leaves the document unchanged.
func Revolve[S Section](d *Document, s *sketch.Sketch, sec S, axis Axis, a AngularExtent) *RevolveCommand {
	c := &RevolveCommand{d: d, s: s, sec: any(sec), axis: copyAxis(axis), a: copyAngularExtent(a)}
	recordNilFaults(&c.state, "Revolve", d, sketchArg(s), sectionArg("sec", any(sec)))
	return c
}

// RevolveCommand spins a section about an axis. Build it with [Revolve].
type RevolveCommand struct {
	state   opcommand.State      // consumed flag and first recorded fault
	d       *Document            // stored as given
	s       *sketch.Sketch       // stored as given
	sec     any                  // the *sketch.Profile or *sketch.Chain given
	axis    Axis                 // copied at Revolve, with the selector of an EdgeAxis
	a       AngularExtent        // copied at Revolve, with the selector of a ToFaceAngular stop
	surface surfaceResultSetting // set by SurfaceResult
}

// SurfaceResult omits the two caps a partial sweep closes with and publishes a
// sheet instead of a solid (agent-docs/surface-design.md §4). A full
// revolution mints no closing face to omit, so there it changes no face and
// returns a CLOSED sheet with no free edge (Table W). A chain section always
// revolves to a sheet, so it returns [ErrUnsupported] for it. Calling it twice
// is the same as calling it once.
func (c *RevolveCommand) SurfaceResult() *RevolveCommand { c.surface.set(); return c }

// Do spins the section, registers the new body and returns it, or returns the
// error of the first gate that refuses, leaving the document unchanged. A nil
// ctx is ErrDegenerate, and a second call returns ErrConsumed.
//
//go:noinline
func (c *RevolveCommand) Do(ctx context.Context) (*Body, error) {
	return runCommand(ctx, &c.state, OperationRevolve, c.run)
}

func (c *RevolveCommand) run(ctx context.Context) (*Body, error) {
	return revolve(ctx, c.d, c.s, c.sec, c.axis, c.a, c.surface.on)
}

// revolve is Revolve's implementation. ctx is not nil, and the errors it
// returns carry no operation tag (agent-docs/command-api-design.md §11). sec
// is a *sketch.Profile or a *sketch.Chain.
func revolve(ctx context.Context, d *Document, s *sketch.Sketch, sec any, axis Axis, a AngularExtent,
	surfaceResult bool) (*Body, error) {
	switch v := sec.(type) {
	case *sketch.Profile:
		return revolveProfile(ctx, d, s, v, axis, a, surfaceResult)
	case *sketch.Chain:
		return revolveChain(ctx, d, s, v, axis, a, surfaceResult)
	default:
		return nil, fmt.Errorf(`%w: Revolve section %T is not a profile or chain`, ErrDegenerate, sec)
	}
}

// revolveProfile is the profile-fed Revolve body (agent-docs/evaluator-design.md
// §6, agent-docs/surface-design.md §4). Its refusals run in this order: the record
// and its seam gates, the recorded-area falsifier, then the axis
// and extent gates.
func revolveProfile(ctx context.Context, d *Document, s *sketch.Sketch, p *sketch.Profile, axis Axis, a AngularExtent,
	surfaceResult bool) (*Body, error) {
	body, err := revolveProfileBuild(ctx, d, s, p, axis, a, surfaceResult)
	if err != nil {
		return nil, err
	}
	inputs := append(axisOperationInputs(axis), angularExtentOperationInputs(a)...)
	if err := d.commitOperationIn(ctx, d.ContainerOfSketch(s), OperationRevolve, inputs, body); err != nil {
		return nil, err
	}
	return body, nil
}

// revolveProfileBuild runs every gate and the build of revolveProfile and
// returns the body without registering it in d, so a caller can refuse the
// result before the document changes.
func revolveProfileBuild(ctx context.Context, d *Document, s *sketch.Sketch, p *sketch.Profile, axis Axis,
	a AngularExtent, surfaceResult bool) (*Body, error) {
	if d == nil {
		return nil, fmt.Errorf(`%w: a nil document owns no model`, ErrDegenerate)
	}
	if s == nil || p == nil {
		return nil, fmt.Errorf(`%w: Revolve requires a non-nil sketch and profile`, ErrDegenerate)
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	profile, plane, profileArea, err := sectioncert.RecordProfile(s, p)
	if err != nil {
		return nil, err
	}
	// ONE free-form work counter for this whole operation over this record: the
	// area falsifier's preflight opens it, the axis gates and the revolve build's
	// own preflight continue it, and every walkOf under them spends what is left
	// (agent-docs/spline-design.md §5.2).
	work := freeform.NewFreeformWork()
	work.RaiseLimit(revolveplan.WorkLimit(profile))
	walks, err := profile.FalsifyRecordedAreaKeeping(ctx, profileArea, freeform.MomentSecondOrder, work)
	if err != nil {
		return nil, err
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	axis, err = normalizeAxis(axis)
	if err != nil {
		return nil, err
	}
	// The evaluator spins about a resolved line; for an EdgeAxis that line
	// comes from the one edge the selector names. The named body stays live.
	evalAxis := axis
	if ea, ok := axis.(EdgeAxis); ok {
		line, err := d.resolveEdgeAxis(ctx, ea)
		if err != nil {
			return nil, err
		}
		evalAxis = line
	}

	a, err = normalizeAngularExtent(a)
	if err != nil {
		return nil, err
	}

	frame, err := r3.NewFrame(plane.Origin, plane.U, plane.V)
	if err != nil {
		return nil, fmt.Errorf(`%w: the recorded plane is degenerate: %s`, ErrDegenerate, err)
	}
	input, err := axisInput(evalAxis)
	if err != nil {
		return nil, err
	}
	line, err := revolveaxis.AxisInPlane(input, frame)
	if err != nil {
		return nil, err
	}
	profile, ax, side, err := revolveplan.ResolveDrawnProfile(ctx, profile, line, work, walks)
	if err != nil {
		return nil, err
	}
	axisVec := coneaxis.RecordedVec(frame, input, ax, side)
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	// The angular extent resolves in the caller's frame — a ToFaceAngular
	// stop needs the resolved axis, which is why the axis gates run first.
	phi0, phi1, full, den, _, err := d.resolveAngularExtent(ctx, a, d.angularStopCtx(frame, line, ax))
	if err != nil {
		return nil, err
	}
	if side < 0 {
		// The axis frame was flipped to put the region on its non-negative
		// side; a rotation by φ about the given axis is a rotation by −φ
		// about the flipped one, so the interval flips with it — and so does
		// what it denotes, exactly: negate and swap both ends.
		phi0, phi1 = -phi1, -phi0
		den.Phi0, den.Phi1 = den.Phi1.Neg(), den.Phi0.Neg()
	}

	ref := d.producerID(ctx)
	rp := revolvePayload{
		Profile:       profile,
		Frame:         frame,
		Ax:            ax,
		Phi0:          phi0,
		Phi1:          phi1,
		Full:          full,
		Den:           den,
		Xform:         r3.Identity(),
		SurfaceResult: surfaceResult,
		RadialProof:   ax.RadialProof,
		AxisVec:       axisVec,
	}
	if err := rp.RefusePinch(ctx, walks); err != nil {
		return nil, err
	}
	body, err := bodyResult(revolveplan.BuildKept(ctx, envOf(documentNode(d), ref), rp, walks, work))
	if err != nil {
		return nil, err
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	return body, nil
}

// resolveEdgeAxis runs the EdgeAxis gates and resolves the named edge into
// the construction axis the evaluator spins about: the named body must be a
// live body of this document, and the selector must resolve to exactly one
// LINEAR edge of it — any other count is ErrCardinality, zero included (the
// implicit exactly-one of core §12 takes precedence over ErrNoMatch), and a
// non-linear edge named as a revolve axis is ErrDegenerate. The axis runs
// from the edge's start vertex toward its end vertex. It returns the derived
// axis and the private producer identity used to track its dependency.
func (d *Document) resolveEdgeAxis(ctx context.Context, ea EdgeAxis) (ConstructionAxis, error) {
	body := ea.Body
	if body == nil {
		return ConstructionAxis{}, fmt.Errorf(`%w: an edge axis names no body to resolve against`, ErrDegenerate)
	}
	if err := d.requireLive(body); err != nil {
		return ConstructionAxis{}, err
	}
	// A typed nil query is as empty a selector as an untyped nil: malformed
	// input (errNilSelector, branchable ErrDegenerate). decad owns the selector
	// vocabulary, so the only valid EdgeSelector is the built-in *EdgeQuery the
	// constructors return; a foreign implementation — including one that embeds
	// *EdgeQuery to promote the sealed selector() marker — is malformed input,
	// rejected as ErrDegenerate before SelectEdges runs, so every count-not-one
	// that reaches impliedOneEdge is a concrete query and cannot miss its
	// SelectionError.
	q, ok := ea.Edge.(*EdgeQuery)
	switch {
	case ea.Edge == nil:
		return ConstructionAxis{}, fmt.Errorf(`%w: an edge axis names no edge selector`, ErrDegenerate)
	case !ok:
		return ConstructionAxis{}, fmt.Errorf(`%w: an edge axis's edge selector is not a decad edge query (%T)`, ErrDegenerate, ea.Edge)
	case q == nil:
		return ConstructionAxis{}, errNilSelector
	}
	if err := readOperands(ctx, &body); err != nil {
		return ConstructionAxis{}, err
	}
	edges, err := selectEdges(q, body)
	if err != nil {
		// The selector's own explicit assertion failed: SelectEdges already
		// returned its SelectionError, and the caller gets it unchanged.
		if errors.Is(err, ErrCardinality) {
			return ConstructionAxis{}, err
		}
		// An unasserted resolution that matched nothing: the implicit
		// exactly-one rewrites it to ErrCardinality, Expected "exactly 1".
		if errors.Is(err, ErrNoMatch) {
			return ConstructionAxis{}, impliedOneEdge(body, q, 0)
		}
		return ConstructionAxis{}, err
	}
	if len(edges) != 1 {
		// A successful resolution the implicit exactly-one turns into
		// Expected "exactly 1" / Actual len(edges).
		return ConstructionAxis{}, impliedOneEdge(body, q, len(edges))
	}
	e := edges[0]
	if _, ok := e.n.Curve.(surfacegeom.Line3); !ok {
		return ConstructionAxis{}, fmt.Errorf(`%w: a non-linear edge named as a revolve axis spins about no line`, ErrDegenerate)
	}
	dir := e.n.End.Position.Sub(e.n.Start.Position)
	if zeroVec(dir) {
		return ConstructionAxis{}, fmt.Errorf(`%w: a zero-length edge names no axis`, ErrDegenerate)
	}
	return ConstructionAxis{Origin: e.n.Start.Position, Dir: dir}, nil
}

// angFullEps separates "a full turn" from "past a full turn": an angular
// magnitude that lands on 2π within floating-point conversion noise IS a
// full revolution — the two caps would coincide — and one beyond it sweeps
// a self-overlapping solid, which is rejected.
const angFullEps = 1e-12

// resolveAngularExtent turns an angular extent into the signed sweep
// interval [phi0, phi1] about the axis, radians, Along positive
// (agent-docs/evaluator-design.md §6), reports whether the sweep is a full
// revolution, and returns the exact angle each end DENOTES (§6, the angular
// twin of extrude's axial displacement) beside the private producer identities
// of the bodies the extent's stops resolved against — in extent order,
// deduplicated with the axis ref by the caller. A sweep the full-turn snap below
// takes denotes exactly one turn from its start; every other sweep denotes what the caller said,
// and the displacement between the two is what every consumer charges. Magnitudes
// are validated per core §8.1/§12; a zero-angle sweep is ErrDegenerate, as is one
// past a full turn.
func (d *Document) resolveAngularExtent(ctx context.Context, a AngularExtent, st angularStops) (float64, float64, bool, revolveangle.Sweep, []producerID, error) { //nolint:unparam // the stop refs have no consumer yet in either caller (the profile and chain forms of Revolve), matching resolveLinearExtent's own untracked linearSweep.inputs field — dependency tracking for a ToFaceAngular stop is not wired to the document.
	var phi0, phi1 float64
	var den revolveangle.Sweep
	var refs []producerID
	full := false
	switch a := a.(type) {
	case AngleExtent:
		m, err := sectionrecord.MagnitudeIn(a.A, units.Angle, units.Radian, "the extent angle")
		if err != nil {
			return 0, 0, false, revolveangle.Sweep{}, nil, err
		}
		if m == 0 {
			return 0, 0, false, revolveangle.Sweep{}, nil, fmt.Errorf(`%w: a zero-angle extent sweeps no solid`, ErrDegenerate)
		}
		stated := revolveangle.FromValue(a.A)
		// An unknown Direction is malformed input, never silently Along.
		switch a.Dir {
		case Along:
			phi0, phi1 = 0, m
			den = revolveangle.Sweep{Phi0: revolveangle.Zero(), Phi1: stated}
		case Against:
			phi0, phi1 = -m, 0
			den = revolveangle.Sweep{Phi0: stated.Neg(), Phi1: revolveangle.Zero()}
		default:
			return 0, 0, false, revolveangle.Sweep{}, nil, fmt.Errorf(`%w: unknown direction %d`, ErrDegenerate, int(a.Dir))
		}
	case FullRevolution:
		return 0, 2 * math.Pi, true, revolveangle.FullTurn(), nil, nil
	case SymmetricAngle:
		m, err := sectionrecord.MagnitudeIn(a.A, units.Angle, units.Radian, "the symmetric angle")
		if err != nil {
			return 0, 0, false, revolveangle.Sweep{}, nil, err
		}
		if m == 0 {
			return 0, 0, false, revolveangle.Sweep{}, nil, fmt.Errorf(`%w: a zero-angle extent sweeps no solid`, ErrDegenerate)
		}
		half := m
		stated := revolveangle.FromValue(a.A)
		if a.FullLength {
			half = m / 2
			stated = stated.Scale(big.NewRat(1, 2))
		}
		phi0, phi1 = -half, half
		den = revolveangle.Sweep{Phi0: stated.Neg(), Phi1: stated}
	case TwoSidedAngle:
		along, alongDen, oneRefs, err := d.resolveAngleSide(ctx, a.One, st, 1, "the along side")
		if err != nil {
			return 0, 0, false, revolveangle.Sweep{}, nil, err
		}
		against, againstDen, twoRefs, err := d.resolveAngleSide(ctx, a.Two, st, -1, "the against side")
		if err != nil {
			return 0, 0, false, revolveangle.Sweep{}, nil, err
		}
		if along == 0 && against == 0 {
			return 0, 0, false, revolveangle.Sweep{}, nil, fmt.Errorf(`%w: a zero-angle extent sweeps no solid`, ErrDegenerate)
		}
		phi0, phi1 = against, along
		// Each side denotes its own end independently; a side this evaluator
		// cannot denote exactly (a ToFaceAngular stop) leaves the WHOLE
		// sweep's denotation nil, never half of it — a nil end mixed with a
		// stated one would let one end's zero charge stand for a sweep whose
		// other end the resolver cannot prove at all.
		if againstDen.Valid() && alongDen.Valid() {
			den = revolveangle.Sweep{Phi0: againstDen, Phi1: alongDen}
		}
		refs = append(oneRefs, twoRefs...)
	case ToFaceAngular:
		stop, ref, err := st.resolveToFaceAngular(ctx, a, 0, "a to-face extent")
		if err != nil {
			return 0, 0, false, revolveangle.Sweep{}, nil, err
		}
		refs = []producerID{ref}
		if stop > 0 {
			phi0, phi1 = 0, stop
		} else {
			phi0, phi1 = stop, 0
		}
	case nil:
		return 0, 0, false, revolveangle.Sweep{}, nil, fmt.Errorf(`%w: a nil extent sweeps nothing`, ErrDegenerate)
	default:
		return 0, 0, false, revolveangle.Sweep{}, nil, fmt.Errorf(`%w: angular extent %T is not supported by this evaluator`, ErrUnsupported, a)
	}
	total := phi1 - phi0
	if total > 2*math.Pi+angFullEps {
		return 0, 0, false, revolveangle.Sweep{}, nil, fmt.Errorf(`%w: a sweep past a full turn overlaps itself`, ErrDegenerate)
	}
	if total >= 2*math.Pi-angFullEps {
		full = true
		// The body is closed, with no cap, so a stated sweep the snap took ends
		// one turn from where it starts: the stated end would describe a slit the
		// body does not have, and readings taken from both would not agree. The
		// start is kept, so the mesh starts where the stated sweep does.
		if den.Phi0.Valid() && den.Phi1.Valid() && !den.OneTurn() {
			den.Phi1, den.Snapped = den.Phi0.PlusTurn(), true
		}
		phi1 = phi0 + 2*math.Pi
	}
	return phi0, phi1, full, den, refs, nil
}

// resolveAngleSide resolves one side of a TwoSidedAngle to its signed
// boundary angle and the exact angle it denotes (§6); travel is +1 for the
// along side, −1 for the against side, and the denotation is scaled by the
// same sign — exact, since travel is always ±1.
func (d *Document) resolveAngleSide(ctx context.Context, s SideAngular, st angularStops, travel float64, what string) (float64, revolveangle.Angle, []producerID, error) {
	s, err := normalizeSideAngular(s)
	if err != nil {
		return 0, revolveangle.Angle{}, nil, err
	}
	switch s := s.(type) {
	case AngleSide:
		m, err := sectionrecord.MagnitudeIn(s.A, units.Angle, units.Radian, what)
		if err != nil {
			return 0, revolveangle.Angle{}, nil, err
		}
		travelR := big.NewRat(1, 1)
		if travel < 0 {
			travelR = big.NewRat(-1, 1)
		}
		return travel * m, revolveangle.FromValue(s.A).Scale(travelR), nil, nil
	case ToFaceAngular:
		stop, ref, err := st.resolveToFaceAngular(ctx, s, travel, what)
		if err != nil {
			return 0, revolveangle.Angle{}, nil, err
		}
		return stop, revolveangle.Angle{}, []producerID{ref}, nil
	case nil:
		return 0, revolveangle.Angle{}, nil, fmt.Errorf(`%w: a two-sided extent requires both sides`, ErrDegenerate)
	default:
		return 0, revolveangle.Angle{}, nil, fmt.Errorf(`%w: side angular %T is not supported by this evaluator`, ErrUnsupported, s)
	}
}

// This section is the chain-fed Revolve of agent-docs/surface-design.md §13: the open
// sketch chain's own spin into a shell with no cap. It reuses
// revolve.go's axis resolution and internal/revolveplan's per-kind wall
// construction and extent readings unchanged — the same
// evaluator Revolve runs, over an open rather than a closed walk — and reads
// its recorded walk through recordChain (seam.go) rather than sectioncert.RecordProfile.

// revolveChain is the chain-fed Revolve body (agent-docs/surface-design.md §13).
// Its refusals run in this order: the seam gates, the
// method refusal, then the axis and extent gates.
func revolveChain(ctx context.Context, d *Document, s *sketch.Sketch, ch *sketch.Chain, axis Axis, a AngularExtent,
	surfaceResult bool) (*Body, error) {
	if d == nil {
		return nil, fmt.Errorf(`%w: a nil document owns no model`, ErrDegenerate)
	}
	if s == nil || ch == nil {
		return nil, fmt.Errorf(`%w: Revolve requires a non-nil sketch and chain`, ErrDegenerate)
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}

	chain, plane, err := recordChain(s, ch)
	if err != nil {
		return nil, err
	}
	// The method refusal follows the seam gate and precedes the axis and
	// extent work, so a repair the caller makes in the sketch is named first.
	if err := refuseChainRevolveSettings(surfaceResult); err != nil {
		return nil, err
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}

	axis, err = normalizeAxis(axis)
	if err != nil {
		return nil, err
	}
	evalAxis := axis
	if ea, ok := axis.(EdgeAxis); ok {
		line, err := d.resolveEdgeAxis(ctx, ea)
		if err != nil {
			return nil, err
		}
		evalAxis = line
	}

	a, err = normalizeAngularExtent(a)
	if err != nil {
		return nil, err
	}

	frame, err := r3.NewFrame(plane.Origin, plane.U, plane.V)
	if err != nil {
		return nil, fmt.Errorf(`%w: the recorded plane is degenerate: %s`, ErrDegenerate, err)
	}
	input, err := axisInput(evalAxis)
	if err != nil {
		return nil, err
	}
	line, err := revolveaxis.AxisInPlane(input, frame)
	if err != nil {
		return nil, err
	}

	// ONE free-form work counter for this whole call, exactly as Revolve
	// opens for its own profile-fed build (agent-docs/spline-design.md §5.2): the
	// axis gates below, the chain wall build and the final bounds reading all
	// spend from the same ceiling.
	work := freeform.NewFreeformWork()
	chainProfile := profileRecord{Outer: loopRecord(chain)}
	ax, side, err := revolveplan.ResolveAxisSide(ctx, chainProfile, line, work)
	if err != nil {
		return nil, err
	}
	axisVec := coneaxis.RecordedVec(frame, input, ax, side)
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	phi0, phi1, full, den, _, err := d.resolveAngularExtent(ctx, a, d.angularStopCtx(frame, line, ax))
	if err != nil {
		return nil, err
	}
	if side < 0 {
		phi0, phi1 = -phi1, -phi0
		den.Phi0, den.Phi1 = den.Phi1.Neg(), den.Phi0.Neg()
	}

	ref := d.producerID(ctx)
	body, err := bodyResult(revolveplan.BuildChain(ctx, envOf(documentNode(d), ref), chainRevolvePayload{
		Chains: []chainRecord{chain},
		Frame:  frame,
		Ax:     ax,
		Phi0:   phi0, Phi1: phi1,
		Full:    full,
		Den:     den,
		Xform:   r3.Identity(),
		AxisVec: axisVec,
	}, work))
	if err != nil {
		return nil, err
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	inputs := append(axisOperationInputs(axis), angularExtentOperationInputs(a)...)
	if err := d.commitOperationIn(ctx, d.ContainerOfSketch(s), OperationRevolve, inputs, body); err != nil {
		return nil, err
	}
	return body, nil
}

func axisOperationInputs(axis Axis) []OperationInput {
	switch axis := axis.(type) {
	case EdgeAxis:
		return []OperationInput{{Body: axis.Body, Role: "axis", Use: InputReferenced}}
	case *EdgeAxis:
		if axis != nil {
			return []OperationInput{{Body: axis.Body, Role: "axis", Use: InputReferenced}}
		}
	}
	return nil
}

func angularExtentOperationInputs(extent AngularExtent) []OperationInput {
	var inputs []OperationInput
	add := func(stop ToFaceAngular) {
		inputs = append(inputs, OperationInput{Body: stop.Body, Role: operationRoleStop, Use: InputReferenced})
	}
	switch extent := extent.(type) {
	case *ToFaceAngular:
		if extent != nil {
			add(*extent)
		}
	case ToFaceAngular:
		add(extent)
	case *TwoSidedAngle:
		if extent != nil {
			inputs = append(inputs, angularSideOperationInputs(extent.One)...)
			inputs = append(inputs, angularSideOperationInputs(extent.Two)...)
		}
	case TwoSidedAngle:
		inputs = append(inputs, angularSideOperationInputs(extent.One)...)
		inputs = append(inputs, angularSideOperationInputs(extent.Two)...)
	}
	return inputs
}

func angularSideOperationInputs(side SideAngular) []OperationInput {
	switch side := side.(type) {
	case ToFaceAngular:
		return angularExtentOperationInputs(side)
	case *ToFaceAngular:
		return angularExtentOperationInputs(side)
	default:
		return nil
	}
}

// refuseChainRevolveSettings refuses SurfaceResult on a chain section with
// ErrUnsupported: a chain revolve always returns a sheet, so there is no solid
// to toggle.
func refuseChainRevolveSettings(surfaceResult bool) error {
	if surfaceResult {
		return fmt.Errorf(`%w: a chain revolve always returns a sheet; SurfaceResult has no solid to toggle`,
			ErrUnsupported)
	}
	return nil
}

// This file holds axisInPlane, the axisFrame alias,
// and the wall constants used by root callers. The profile gates live in
// revolveplan.ResolveAxisSide
// (internal/revolveplan/axis_side.go). See agent-docs/evaluator-design.md §6.

// axisInput reads the public axis variant into the numeric record
// revolveaxis resolves.
func axisInput(a Axis) (revolveaxis.AxisInput, error) {
	switch value := a.(type) {
	case SketchLine:
		return revolveaxis.SketchLine{
			StartU: value.Start.U, StartV: value.Start.V,
			EndU: value.End.U, EndV: value.End.V,
		}, nil
	case ConstructionAxis:
		return revolveaxis.ConstructionAxis{Origin: value.Origin, Dir: value.Dir}, nil
	default:
		return nil, fmt.Errorf(`%w: axis %T is not supported by this evaluator`, ErrUnsupported, a)
	}
}

// axisInPlane reads the public axis variant and resolves its coordinates
// through revolveaxis.AxisInPlane.
func axisInPlane(a Axis, frame r3.Frame) (revolveaxis.Line2, error) {
	input, err := axisInput(a)
	if err != nil {
		return revolveaxis.Line2{}, err
	}
	return revolveaxis.AxisInPlane(input, frame)
}

// The payload holds the internal axis frame and its profile proof charges.
type axisFrame = revolveaxis.Frame

// copyAxis copies the edge selector an EdgeAxis holds at the call that stores
// it (agent-docs/command-api-design.md rule A3), directly or as a non-nil
// pointer. An axis that holds no selector is stored as given.
func copyAxis(a Axis) Axis {
	switch v := a.(type) {
	case EdgeAxis:
		v.Edge = copyEdgeSelector(v.Edge)
		return v
	case *EdgeAxis:
		if v == nil {
			return v
		}
		cp := *v
		cp.Edge = copyEdgeSelector(cp.Edge)
		return &cp
	}
	return a
}
