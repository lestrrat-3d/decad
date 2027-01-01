package decad

import (
	"context"
	"errors"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/extent"
	"github.com/lestrrat-3d/decad/internal/featureoption"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectioncert"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"

	"github.com/lestrrat-3d/decad/internal/chainrecord"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/opcommand"

	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/sketch"
	"github.com/lestrrat-3d/units"
)

// This file is the extrude of agent-docs/evaluator-design.md §5: the feature call
// gates its live inputs, converts the profile to structural records, evaluates
// from those records, and commits atomically. The body-relative stops
// (ThroughAll/ThroughAllSide/ToFace) resolve through stops.go: the stop
// bodies are resolved at the call and tracked by private producer identities.
//
// The evaluation this call drives is spread over three sibling files, each
// with its own doc comment: internal/prismrecord holds the record and the
// coordinate readings taken off it, internal/prismrecord/build.go builds the body, and
// internal/prismrecord/extent.go answers the extent questions asked of the result. The
// prism they produce is analytic — Plane and Cylinder faces — for every
// line/circle/arc boundary segment, and a NURBSSurface
// (agent-docs/spline-design.md §7) for a Tier A free-form one, with bounded mass
// measurements throughout. Exactly representable results retain zero bounds.
// A nonzero taper leaves this file for draft.go's extrudeDraft.

// Extrude sweeps the section sec of sketch s along the sketch plane's normal
// per the linear extent e, registers the new body, and returns it. sec is a
// closed [*sketch.Profile], which extrudes to a solid (sheet under
// SurfaceResult), or an open [*sketch.Chain], which extrudes to a
// ribbon sheet. Both are recorded from s; the type argument S is inferred.
//
// A profile section MUST be a profile of s (ErrForeignProfile) and a
// current, unaltered snapshot (ErrStaleProfile or ErrInvalidProfile); an
// invalid profile is also ErrInvalidProfile, and a boundary decad cannot
// record exactly is ErrUnrecordableProfile (core §7). This evaluator builds a
// bounded oblique Body.Section profile only as a solid straight prism with an
// independent Distance extent, carrying its certified source displacement.
// Its private Sketch certificate and marked reference loop must still match.
// Other bounded-section consumers and methods return [ErrUnsupported].
// Otherwise this evaluator builds a
// straight prism from a profile of line, circle, arc and Tier A free-form
// segments (a spline, a closed spline, a fit spline, or a unit-weight NURBS
// curve — agent-docs/spline-design.md Table F); a Tier B or Tier C free-form
// segment (a conic, a whole ellipse, or a NURBS curve with unequal weights) is
// [ErrUnsupported]. A Tier A kind is admitted but not thereby built: each
// free-form wall edge must also be proven free of cusps and of joints that double
// back (agent-docs/spline-design.md §6.5), and the whole profile's free-form work
// must fit its budget, which grows with the pieces of its splines up to a fixed
// end. A chain with a cusp is [ErrUnsupported] (Table R row R19), as is a profile
// past the budget (row R7). A wall that bends both ways builds, and its rim edges
// report [Edge.ConvexityUndecided]. A free-form curve must meet its neighbours at shared
// endpoints unless sketch certifies a fit-spline/circle trim
// (agent-docs/spline-design.md §2.1). Other crossing fragments are rejected as
// ErrUnrecordableProfile before this runs. SurfaceResult omits the two
// caps and publishes a sheet body instead of a solid (agent-docs/surface-design.md
// §4).
//
// A nonzero [ExtrudeCommand.Taper] on a profile builds a draft body instead
// (agent-docs/modify-design.md Part D): the far cap is the profile offset by h·tan α with
// every straight corner mitered, each straight wall a Plane leaning by the
// taper and each circular wall a Cone. Its profile must hold line, arc and
// circle segments only, and a circular wall must meet each neighbour
// tangentially; anything else, and every other row of that design's Table SD,
// is [ErrUnsupported] or [ErrDegenerate] as the row states. Every measurement
// of a draft body is Approximate, since the taper's tangent is only ever
// enclosed.
//
// A chain section MUST be a chain of s and a current, unaltered snapshot,
// with the same sentinels (ErrForeignProfile, ErrStaleProfile,
// ErrInvalidProfile, ErrUnrecordableProfile; an invalid or self-intersecting
// chain is also ErrInvalidProfile; agent-docs/sketch-seam-design.md §2.2). The
// result is always a sheet — Kind() == BodySheet — one wall face per recorded
// segment (agent-docs/surface-design.md §13.4, Table G), with no cap and no closing
// face. A chain of any segment count and kind builds — a line wall Exact, an
// arc or circle fragment wall carrying rθ's own bound, a Tier A free-form
// wall carrying internal/freeform/spline_length.go's proven bracket
// (agent-docs/spline-design.md); a Tier B or Tier C free-form segment is
// ErrUnsupported, exactly as a profile's own wall refuses it. A chain section
// returns ErrUnsupported for SurfaceResult, which has no solid to
// toggle, and for [ExtrudeCommand.Taper] of any angle, zero included, since a chain
// extrude has no draft build. Both refusals follow the chain's seam gate and
// precede extent resolution (agent-docs/surface-design.md §13.2).
//
// A nil context, document, sketch or section returns ErrDegenerate. The
// context is checked at entry, between recording the section, resolving the
// extent and building the body, and inside the evaluators; a canceled context
// returns ctx.Err() unchanged. Every failure and cancellation leaves the
// document unchanged.
func Extrude[S Section](d *Document, s *sketch.Sketch, sec S, e Extent) *ExtrudeCommand {
	c := &ExtrudeCommand{d: d, s: s, sec: any(sec), e: copyExtent(e)}
	recordNilFaults(&c.state, "Extrude", d, sketchArg(s), sectionArg("sec", any(sec)))
	return c
}

// ExtrudeCommand sweeps a section along a sketch plane's normal. Build it with
// [Extrude].
type ExtrudeCommand struct {
	state   opcommand.State             // consumed flag and first recorded fault
	d       *Document                   // stored as given
	s       *sketch.Sketch              // stored as given
	sec     any                         // the *sketch.Profile or *sketch.Chain given
	e       Extent                      // copied at Extrude, with the selector of a ToFace stop
	taper   opcommand.Slot[units.Value] // set by Taper
	surface surfaceResultSetting        // set by SurfaceResult
	start   opcommand.Slot[units.Value] // set by StartOffset
}

// Taper sets the extrude taper: a SIGNED displacement angle — which way
// the wall leans. A positive taper leans every wall into the material as it
// leaves the sketch plane, so the body narrows toward the far end; a negative
// one widens it (agent-docs/modify-design.md Part D §2). An angle at or past a right angle
// is [ErrDegenerate]. A nonzero taper builds over Distance, ToFace,
// ThroughAll, Symmetric or TwoSided. Taper with [ExtrudeCommand.SurfaceResult]
// is [ErrUnsupported], returned before commit. A zero taper builds the straight
// prism. A chain section returns [ErrUnsupported] for Taper at any angle, zero
// included. A second call replaces the first.
//
// An arc that meets a line at an angle builds with a parabolic corner edge, on
// one side of the sketch plane only. That body tessellates, but mesh Booleans
// refuse it, and STEP writes it as facets. Two arcs meeting at an angle are
// [ErrUnsupported].
func (c *ExtrudeCommand) Taper(a units.Value) *ExtrudeCommand {
	c.taper.Set(a, featureoption.ValidateTaper(a))
	return c
}

// StartOffset starts the extrude on the plane offset from the sketch plane by
// d, a SIGNED length along the sketch plane's normal: positive is the Along
// side. The extent is measured from that plane — a distance runs from it, and
// a ThroughAll or ToFace stop lies beyond it — and a Taper leans the walls
// from it. A zero offset is the sketch plane. The section keeps its place in
// the plane, so the body is the one a sketch on a plane offset by d would
// extrude.
//
// With StartOffset, a ToFace stop whose face is not one the perpendicular cap
// can take (a face tilted from the sweep, or a face of a faceted body) is
// [ErrUnsupported], and so is a bounded Body.Section profile. A second call
// replaces the first.
func (c *ExtrudeCommand) StartOffset(d units.Value) *ExtrudeCommand {
	c.start.Set(d, featureoption.ValidateStartOffset(d))
	return c
}

// SurfaceResult builds the wall set and omits the two caps, publishing a sheet
// body instead of a solid (agent-docs/surface-design.md §4). A chain section
// returns [ErrUnsupported] for it, since a chain extrude always returns a
// sheet. Calling it twice is the same as calling it once.
func (c *ExtrudeCommand) SurfaceResult() *ExtrudeCommand { c.surface.set(); return c }

// Do sweeps the section, registers the new body and returns it, or returns the
// error of the first gate that refuses, leaving the document unchanged. A nil
// ctx is ErrDegenerate, and a second call returns ErrConsumed.
//
//go:noinline
func (c *ExtrudeCommand) Do(ctx context.Context) (*Body, error) {
	return runCommand(ctx, &c.state, OperationExtrude, c.run)
}

func (c *ExtrudeCommand) run(ctx context.Context) (*Body, error) {
	st := extrudeSettings{surface: c.surface.on, taperSubject: "Taper", taper: c.taper, start: c.start}
	return extrude(ctx, c.d, c.s, c.sec, c.e, st)
}

// extrude is Extrude's implementation. ctx is not nil, and the errors it
// returns carry no operation tag, except the refusal of a stored method value
// (agent-docs/command-api-design.md §11). sec is a *sketch.Profile or a
// *sketch.Chain.
func extrude(ctx context.Context, d *Document, s *sketch.Sketch, sec any, e Extent, st extrudeSettings) (*Body, error) {
	switch v := sec.(type) {
	case *sketch.Profile:
		body, err := extrudeProfile(ctx, d, s, v, e, st)
		if err != nil && errors.Is(err, ErrUnsupported) && st.startsOnSketchPlane() {
			// A stop face tilted from the sweep, on a faceted solid with exact vertices, is cut to
			// (agent-docs/orthogonal-design.md B19).
			if tf, ok := any(e).(ToFace); ok {
				if out, handled, _ := extrudeToTiltedFace(ctx, d, s, v, tf, st); handled {
					return out, nil
				}
			}
		}
		return body, err
	case *sketch.Chain:
		return extrudeChain(ctx, d, s, v, e, st)
	default:
		return nil, fmt.Errorf(`%w: Extrude section %T is not a profile or chain`, ErrDegenerate, sec)
	}
}

// extrudeTool is Extrude's implementation for a root composite that sweeps a
// private tool or probe from a profile. It tags the error with OperationExtrude.
// A public command that calls it re-tags the error's non-selection diagnostics
// with its own kind (operationError), so this tag decides a diagnostic's kind
// only for a caller inside the root that applies no outer tag.
func extrudeTool(ctx context.Context, d *Document, s *sketch.Sketch, p *sketch.Profile, e Extent,
	st extrudeSettings) (*Body, error) {
	body, err := extrude(ctx, d, s, p, e, st)
	return body, operationError(OperationExtrude, err)
}

// extrudeProfile is the profile-fed Extrude body (agent-docs/evaluator-design.md
// §5). Its refusals run in this order: the record, the recorded-area
// falsifier, the stored method faults, the taper checks, then the extent.
func extrudeProfile(ctx context.Context, d *Document, s *sketch.Sketch, p *sketch.Profile, e Extent,
	st extrudeSettings) (*Body, error) {
	if d == nil {
		return nil, fmt.Errorf(`%w: a nil document owns no model`, ErrDegenerate)
	}
	if s == nil || p == nil {
		return nil, fmt.Errorf(`%w: Extrude requires a non-nil sketch and profile`, ErrDegenerate)
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	if err := d.requireSameContainer(extentBodies(e), s); err != nil {
		return nil, err
	}
	ctx = d.resultIn(ctx, d.ContainerOfSketch(s))
	profile, plane, profileArea, certificate, err := sectioncert.RecordExtrudeProfile(s, p)
	if err != nil {
		return nil, err
	}
	// ONE free-form work counter for this whole operation over this record: the
	// area falsifier's preflight opens it, the prism build's own preflight
	// continues it, and every walkOf under that build spends what is left
	// (agent-docs/spline-design.md §5.2). A counter per phase would give the same
	// record a fresh full ceiling in each.
	work := freeform.NewFreeformWork()
	// A spline section costs about 70000 units per cubic piece, so the
	// ceiling scales with the piece count, as a loft's does with its stations.
	loops := append([]sectionrecord.LoopRecord{profile.Outer}, profile.Holes...)
	work.RaiseLimit(freeform.SpanWorkLimit(sectionrecord.SplinePieces(loops...)))
	// The profile is a live Sketch region that sketch authenticated, so its
	// reconstruction may use the larger ceiling an authenticated loft does.
	work.RaiseReconstructionLimit(freeform.LoftReconstructionWorkLimit)
	walks, err := profile.FalsifyRecordedAreaKeeping(ctx, profileArea, freeform.MomentFirstOrder, work)
	if err != nil {
		return nil, err
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}

	cfg, err := st.config()
	if err != nil {
		return nil, err
	}
	taper, surfaceResult := cfg.Taper, cfg.SurfaceResult
	var alpha, alphaDelta float64
	if taper.Mag() != 0 {
		if alpha, alphaDelta, err = draftAngle(taper); err != nil {
			return nil, err
		}
	}
	start, err := st.startLevel()
	if err != nil {
		return nil, err
	}
	var frame r3.Frame
	if certificate != nil {
		// The authenticated Sketch plane has this exact held frame. Rebuilding
		// it may change an oblique basis by one bit and move the source plane.
		frame = certificate.Frame
	} else {
		frame, err = r3.NewFrame(plane.Origin, plane.U, plane.V)
		if err != nil {
			return nil, fmt.Errorf(`%w: the recorded plane is degenerate: %s`, ErrDegenerate, err)
		}
	}
	if certificate != nil {
		if taper.Mag() != 0 || surfaceResult {
			return nil, fmt.Errorf(`%w: bounded Section needs its original frame and a solid straight Extrude`, ErrUnsupported)
		}
		if _, ok := e.(Distance); !ok {
			return nil, fmt.Errorf(`%w: bounded Section needs an independent Distance extent`, ErrUnsupported)
		}
		if start.IsSet() {
			return nil, fmt.Errorf(`%w: bounded Section starts on its sketch plane; omit StartOffset`, ErrUnsupported)
		}
	}

	e, err = normalizeExtent(e)
	if err != nil {
		return nil, err
	}
	if taper.Mag() != 0 {
		// A nonzero taper builds a draft body (agent-docs/modify-design.md Part D), never a
		// straight prism.
		return d.extrudeDraft(ctx, profile, frame, e, start, alpha, alphaDelta, surfaceResult)
	}
	sweep, err := d.resolveLinearExtent(ctx, e, frame, start)
	if err != nil {
		// The slanted and tilted cuts sweep from the sketch plane, so a start offset keeps the refusal.
		if tf, ok := e.(ToFace); ok && !start.IsSet() && !surfaceResult && taper.Mag() == 0 && errors.Is(err, ErrUnsupported) {
			return d.extrudeToSlantedFace(ctx, s, tf, slantedSection{profile: profile, frame: frame, walks: walks, work: work}, err)
		}
		return nil, err
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}

	ref := d.producerID(ctx)
	var sectionDelta float64
	if certificate != nil && certificate.Inset == nil {
		sectionDelta = certificate.Delta
	}
	payload := prismrecord.Payload{
		Profile:       profile,
		Frame:         frame,
		SectionDelta:  sectionDelta,
		Z0:            sweep.z0,
		Z1:            sweep.z1,
		Z0Delta:       sweep.z0Delta,
		Z1Delta:       sweep.z1Delta,
		Z0Denoted:     prismplacement.DenoteLevel(sweep.z0Exact, sweep.z0, sweep.z0Delta),
		Z1Denoted:     prismplacement.DenoteLevel(sweep.z1Exact, sweep.z1, sweep.z1Delta),
		Xform:         r3.Identity(),
		SurfaceResult: surfaceResult,
		Walks:         walks,
	}
	if certificate != nil && certificate.Inset != nil {
		payload.Walks = nil // Bind gives the payload another section
		ok, err := certificate.Inset.Bind(&payload, work)
		if err != nil {
			return nil, err
		}
		if !ok {
			return nil, fmt.Errorf(`%w: an inset Section needs exact sweep levels`, ErrUnsupported)
		}
	}
	if st.placement != nil {
		payload.Xform = *st.placement
	}
	body, err := bodyResult(prismrecord.Build(ctx, envOf(documentNode(d), ref), payload, work))
	if err != nil {
		return nil, err
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	if err := d.commitOperationIn(ctx, d.ContainerOfSketch(s), OperationExtrude,
		sweep.operationInputs, body); err != nil {
		return nil, err
	}
	return body, nil
}

// linearSweep is a resolved linear extent: the signed sweep interval [z0, z1]
// along the plane normal, each end's own proven axial displacement, and the
// private producer identities of the bodies the extent's stops resolved against. A level the
// caller stated denotes itself and reports a zero displacement; a level the
// resolution COMPUTED reports the rounding that computation committed, which is
// what the prism payload carries into every level-derived reading. z0Exact and
// z1Exact are the exact levels a converted distance, or a to-face or
// through-all stop on a cap that records its denoted level, denotes, nil
// where the resolution does not know one (agent-docs/prism-boolean-design.md Part S §2.1).
type linearSweep struct {
	z0, z1          float64
	z0Delta         float64
	z1Delta         float64
	z0Exact         *big.Rat
	z1Exact         *big.Rat
	inputs          []producerID
	bodyInputs      []*Body
	operationInputs []OperationInput
}

// resolveLinearExtent turns a linear extent into that sweep
// (agent-docs/evaluator-design.md §5). The refs are ordered named-extent refs in
// extent order first, through-all stop bodies after them in stop order along
// the sweep, deduplicated. Magnitudes are validated per core
// §8.1/§12; a zero-thickness sweep is ErrDegenerate.
//
// The extent is measured from start: a distance runs from it, a stop is read
// from it, and an end the extent does not state sits on it.
func (d *Document) resolveLinearExtent(ctx context.Context, e Extent, frame r3.Frame, start extent.Start) (linearSweep, error) {
	if err := start.OnFrame(frame); err != nil {
		return linearSweep{}, err
	}
	switch e := e.(type) {
	case Distance:
		m, delta, err := extent.MagnitudeInBounded(e.D, units.Length, units.Millimeter, "the extent distance")
		if err != nil {
			return linearSweep{}, err
		}
		exact := extent.ExactConversion(e.D, units.Millimeter)
		if m == 0 {
			return linearSweep{}, fmt.Errorf(`%w: a zero-distance extent sweeps no solid`, ErrDegenerate)
		}
		// An unknown Direction is malformed input, never silently Along. The
		// sketch plane is the end the caller did NOT state, so it stays exact
		// and the swept end takes the distance's own displacement.
		switch e.Dir {
		case Along:
			return linearSweep{}.between(start, extent.Level{}, extent.Level{Z: m, Delta: delta, Exact: exact, FromStart: true})
		case Against:
			return linearSweep{}.between(start,
				extent.Level{Z: -m, Delta: delta, Exact: extent.ScaledExact(exact, -1, 1), FromStart: true}, extent.Level{})
		default:
			return linearSweep{}, fmt.Errorf(`%w: unknown direction %d`, ErrDegenerate, int(e.Dir))
		}
	case Symmetric:
		m, delta, err := extent.MagnitudeInBounded(e.D, units.Length, units.Millimeter, "the symmetric distance")
		if err != nil {
			return linearSweep{}, err
		}
		exact := extent.ExactConversion(e.D, units.Millimeter)
		if m == 0 {
			return linearSweep{}, fmt.Errorf(`%w: a zero-distance extent sweeps no solid`, ErrDegenerate)
		}
		half := m
		if e.FullLength {
			half = m / 2
			exact = extent.ScaledExact(exact, 1, 2)
		}
		// Halving is exact in binary, so each end sits within the distance's own
		// displacement of the level it denotes; charging the whole displacement
		// to each end rather than half of it is the conservative reading.
		return linearSweep{}.between(start,
			extent.Level{Z: -half, Delta: delta, Exact: extent.ScaledExact(exact, -1, 1), FromStart: true},
			extent.Level{Z: half, Delta: delta, Exact: exact, FromStart: true})
	case TwoSided:
		one, err := d.resolveLinearSide(ctx, e.One, frame, start, 1, "the along side")
		if err != nil {
			return linearSweep{}, err
		}
		two, err := d.resolveLinearSide(ctx, e.Two, frame, start, -1, "the against side")
		if err != nil {
			return linearSweep{}, err
		}
		if one.z == start.Z && two.z == start.Z {
			return linearSweep{}, fmt.Errorf(`%w: a zero-distance extent sweeps no solid`, ErrDegenerate)
		}
		named := append(append([]producerID(nil), one.named...), two.named...)
		refs := provenance.DedupProducers(append(append(named, one.through...), two.through...))
		bodyInputs := append(append([]*Body(nil), one.bodyInputs...), two.bodyInputs...)
		operationInputs := append(append([]OperationInput(nil), one.operationInputs...), two.operationInputs...)
		if err := start.Thick(two.z, one.z); err != nil {
			return linearSweep{}, err
		}
		return linearSweep{z0: two.z, z1: one.z, z0Delta: two.delta, z1Delta: one.delta,
			z0Exact: two.exact, z1Exact: one.exact, inputs: refs, bodyInputs: bodyInputs, operationInputs: operationInputs}, nil
	case ThroughAll:
		// An unknown Direction is malformed input, never silently Along.
		var travel float64
		switch e.Dir {
		case Along:
			travel = 1
		case Against:
			travel = -1
		default:
			return linearSweep{}, fmt.Errorf(`%w: unknown direction %d`, ErrDegenerate, int(e.Dir))
		}
		live, err := operandNodes(ctx, d.n.LiveIn(ctx))
		if err != nil {
			return linearSweep{}, err
		}
		stop, delta, refs, exact, err := extent.ThroughAll(frame, travel, start, live)
		if err != nil {
			return linearSweep{}, err
		}
		bodies := bodyHandles(live)
		return linearSweep{inputs: refs, bodyInputs: bodies, operationInputs: referencedInputs(bodies, "throughAll")}.
			to(start, extent.Level{Z: stop, Delta: delta, Exact: exact}, travel > 0)
	case ToFace:
		stop, delta, exact, ref, err := d.resolveToFace(ctx, e, frame, start, 0, "a to-face extent")
		if err != nil {
			return linearSweep{}, err
		}
		return linearSweep{inputs: []producerID{ref}, bodyInputs: []*Body{e.Body},
			operationInputs: []OperationInput{{Body: e.Body, Role: operationRoleStop, Use: InputReferenced}}}.
			to(start, extent.Level{Z: stop, Delta: delta, Exact: exact}, stop > start.Z)
	case nil:
		return linearSweep{}, fmt.Errorf(`%w: a nil extent sweeps nothing`, ErrDegenerate)
	default:
		return linearSweep{}, fmt.Errorf(`%w: extent %T is not supported by this evaluator`, ErrUnsupported, e)
	}
}

// between sets s's interval to the one from end lo to end hi of an extent
// measured from start.
func (s linearSweep) between(start extent.Start, lo, hi extent.Level) (linearSweep, error) {
	lo, hi, err := start.Between(lo, hi)
	if err != nil {
		return linearSweep{}, err
	}
	return s.over(lo, hi), nil
}

// to is between for a one-sided sweep from start to stop, which lies ahead of
// the start along the plane normal or behind it.
func (s linearSweep) to(start extent.Start, stop extent.Level, ahead bool) (linearSweep, error) {
	lo, hi, err := start.To(stop, ahead)
	if err != nil {
		return linearSweep{}, err
	}
	return s.over(lo, hi), nil
}

// over sets s's interval to the levels lo and hi.
func (s linearSweep) over(lo, hi extent.Level) linearSweep {
	s.z0, s.z0Delta, s.z0Exact = lo.Z, lo.Delta, lo.Exact
	s.z1, s.z1Delta, s.z1Exact = hi.Z, hi.Delta, hi.Exact
	return s
}

// linearSide is one resolved side of a TwoSided: its signed boundary
// coordinate along the plane normal, that coordinate's own axial displacement,
// and the stop refs it resolved — named-extent and through-all kept apart so
// the enclosing extent can order them deterministically.
type linearSide struct {
	z               float64
	delta           float64
	exact           *big.Rat
	named           []producerID
	through         []producerID
	bodyInputs      []*Body
	operationInputs []OperationInput
}

// resolveLinearSide resolves one side of a TwoSided; travel is +1 for the
// along side, −1 for the against side. The side's level counts from the sketch
// plane.
func (d *Document) resolveLinearSide(ctx context.Context, s SideExtent, frame r3.Frame, start extent.Start,
	travel float64, what string) (linearSide, error) {
	s, err := normalizeSideExtent(s)
	if err != nil {
		return linearSide{}, err
	}
	switch s := s.(type) {
	case DistanceSide:
		m, delta, err := extent.MagnitudeInBounded(s.D, units.Length, units.Millimeter, what)
		if err != nil {
			return linearSide{}, err
		}
		// travel is ±1, so the signed level is the magnitude itself and its
		// displacement carries across unchanged.
		exact := extent.ScaledExact(extent.ExactConversion(s.D, units.Millimeter), int64(travel), 1)
		z, delta, exact, err := start.Shift(travel*m, delta, exact)
		if err != nil {
			return linearSide{}, err
		}
		return linearSide{z: z, delta: delta, exact: exact}, nil
	case ThroughAllSide:
		live, err := operandNodes(ctx, d.n.LiveIn(ctx))
		if err != nil {
			return linearSide{}, err
		}
		stop, delta, refs, exact, err := extent.ThroughAll(frame, travel, start, live)
		if err != nil {
			return linearSide{}, err
		}
		bodies := bodyHandles(live)
		return linearSide{z: stop, delta: delta, exact: exact, through: refs, bodyInputs: bodies,
			operationInputs: referencedInputs(bodies, "throughAll")}, nil
	case ToFace:
		stop, delta, exact, ref, err := d.resolveToFace(ctx, s, frame, start, travel, what)
		if err != nil {
			return linearSide{}, err
		}
		return linearSide{z: stop, delta: delta, exact: exact, named: []producerID{ref}, bodyInputs: []*Body{s.Body},
			operationInputs: []OperationInput{{Body: s.Body, Role: operationRoleStop, Use: InputReferenced}}}, nil
	case nil:
		return linearSide{}, fmt.Errorf(`%w: a two-sided extent requires both sides`, ErrDegenerate)
	default:
		return linearSide{}, fmt.Errorf(`%w: side extent %T is not supported by this evaluator`, ErrUnsupported, s)
	}
}

// This section is the chain-fed Extrude of agent-docs/surface-design.md §13: the open sketch
// chain's own sweep into a ribbon. It reuses resolveLinearExtent unchanged —
// the extent vocabulary and the frame it resolves against are identical to
// Extrude's — and reads its recorded walk through recordChain (seam.go)
// rather than sectioncert.RecordProfile. It builds a chain of any segment count and kind
// Table G's per-kind construction admits, through chainrecord.Build
// (internal/chainrecord/build.go, which calls prismrecord.BuildWallGeometry, shared with the profile-fed prism
// build) — the same evaluator, over an open rather than a closed walk.

// extrudeChain is the chain-fed Extrude body (agent-docs/surface-design.md §13).
// Its refusals run in this order: the seam gates, the
// method refusal, then the extent.
func extrudeChain(ctx context.Context, d *Document, s *sketch.Sketch, ch *sketch.Chain, e Extent,
	st extrudeSettings) (*Body, error) {
	if d == nil {
		return nil, fmt.Errorf(`%w: a nil document owns no model`, ErrDegenerate)
	}
	if s == nil || ch == nil {
		return nil, fmt.Errorf(`%w: Extrude requires a non-nil sketch and chain`, ErrDegenerate)
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	if err := d.requireSameContainer(extentBodies(e), s); err != nil {
		return nil, err
	}
	ctx = d.resultIn(ctx, d.ContainerOfSketch(s))

	chain, plane, err := recordChain(s, ch)
	if err != nil {
		return nil, err
	}
	// The method refusal follows the seam gate and precedes the extent work,
	// so a repair the caller makes in the sketch is named first.
	if err := refuseChainExtrudeSettings(st); err != nil {
		return nil, err
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}

	frame, err := r3.NewFrame(plane.Origin, plane.U, plane.V)
	if err != nil {
		return nil, fmt.Errorf(`%w: the recorded plane is degenerate: %s`, ErrDegenerate, err)
	}

	e, err = normalizeExtent(e)
	if err != nil {
		return nil, err
	}
	start, err := st.startLevel()
	if err != nil {
		return nil, err
	}
	sweep, err := d.resolveLinearExtent(ctx, e, frame, start)
	if err != nil {
		return nil, err
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}

	// ONE free-form work counter for this whole call, exactly as the profile
	// form opens for its own build (agent-docs/spline-design.md §5.2):
	// buildSides' own walkOf calls and the final bounds reading below
	// spend from the same ceiling rather than each opening a fresh one.
	work := freeform.NewFreeformWork()
	ref := d.producerID(ctx)
	body, err := bodyResult(chainrecord.Build(ctx, envOf(documentNode(d), ref), chainPayload{
		Chains:    []chainRecord{chain},
		Frame:     frame,
		Z0:        sweep.z0,
		Z1:        sweep.z1,
		Z0Delta:   sweep.z0Delta,
		Z1Delta:   sweep.z1Delta,
		Z0Denoted: prismplacement.DenoteLevel(sweep.z0Exact, sweep.z0, sweep.z0Delta),
		Z1Denoted: prismplacement.DenoteLevel(sweep.z1Exact, sweep.z1, sweep.z1Delta),
		Xform:     r3.Identity(),
	}, work))
	if err != nil {
		return nil, err
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	if err := d.commitOperationIn(ctx, d.ContainerOfSketch(s), OperationExtrude, sweep.operationInputs, body); err != nil {
		return nil, err
	}
	return body, nil
}

// refuseChainExtrudeSettings refuses every method a chain section cannot
// honour with ErrUnsupported. A chain extrude always returns a sheet, so
// SurfaceResult has no solid to toggle, and it has no draft build, so Taper is
// refused at any angle, zero included.
func refuseChainExtrudeSettings(st extrudeSettings) error {
	if st.surface {
		return fmt.Errorf(`%w: a chain extrude always returns a sheet; SurfaceResult has no solid to toggle`,
			ErrUnsupported)
	}
	if st.taper.IsSet() {
		return fmt.Errorf(`%w: a chain extrude has no draft build; Taper builds a solid from a profile only`,
			ErrUnsupported)
	}
	return nil
}
