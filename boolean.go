package decad

import (
	"context"
	"errors"
	"fmt"
	"math"
	"math/big"
	"slices"
	"strings"

	"github.com/lestrrat-3d/decad/internal/apartrecord"
	"github.com/lestrrat-3d/decad/internal/boolchain"
	"github.com/lestrrat-3d/decad/internal/booleandispatch"
	"github.com/lestrrat-3d/decad/internal/booleaneval"
	"github.com/lestrrat-3d/decad/internal/booloperand"
	"github.com/lestrrat-3d/decad/internal/boolupstream"
	"github.com/lestrrat-3d/decad/internal/boxball"
	"github.com/lestrrat-3d/decad/internal/coilshell"
	"github.com/lestrrat-3d/decad/internal/contactfaceted"
	"github.com/lestrrat-3d/decad/internal/facetproof"
	"github.com/lestrrat-3d/decad/internal/loftdirect"
	"github.com/lestrrat-3d/decad/internal/loftrecord"
	"github.com/lestrrat-3d/decad/internal/massdispatch"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/opcommand"
	"github.com/lestrrat-3d/decad/internal/opdiagnostic"
	"github.com/lestrrat-3d/decad/internal/pipejoin"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolvebore"
	"github.com/lestrrat-3d/decad/internal/revolveinset"
	"github.com/lestrrat-3d/decad/internal/revolveseat"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/verifyrun"
	"github.com/lestrrat-3d/units"
)

// This file is the public boolean surface of core §8. Admitted prism and
// common-axis Revolve pairs use their source records; other pairs use the
// exact-predicate mesh boolean of agent-docs/evaluator-design.md §9. The mesh path
// tessellates both operands at an internal chord tolerance derived from the
// pair's diameter and produces a Faceted body with proven measurement bounds.
// The signatures follow core §3 invariant #4: no operand is
// mutated, no target-out parameter exists — each call retires its operands
// from their document and registers the result, reached through the operands'
// own owning document.

// Union returns the command that builds the body enclosing the volume of two
// or more operands, retiring them together from their document on Do (core §8).
// A nil operand or a repeated body is ErrDegenerate; fewer than two bodies is
// ErrDegenerate, returned by Do.
// Three or more bodies admit a one-scene exact union of equal-interval,
// same-placement, hole-free whole-line prisms with distinct source line
// carriers, plus certified straight bevel tooth patterns. Other
// prism inputs use the two-body evaluator in order, with one final commit.
// A three-source chain whose second pair refuses on its first operand's held
// bound can try the other grouping (prism-boolean §4.7). A two-body Union
// refused because a facet it touches holds an earlier rim's bound is rebuilt
// from its operands' recorded Union history with rim splitting on, as under
// WithRimSplit, and then joined (prism-boolean Part R, "Rim-split rebuild").
// Each pair must pass its own proof. Failure or cancellation leaves every
// input live. A two-body result from the mesh path is a Faceted body:
// its faces are grouped by the operands' source faces, with adjacent exactly
// coplanar same-facing faces of the two operands merged into one face
// (agent-docs/union-face-merge-design.md), so provenance
// (FaceCreatedBy) survives, and its measurements are Approximate with proven
// bounds (agent-docs/evaluator-design.md §9) — except that an all-planar pair whose
// contact points round exactly keeps an Exact VOLUME (the volume integral is
// computed in exact arithmetic); the surface area always carries at least an
// ulp-scale float-summation bound, so it reads Approximate with a bound tiny
// against any real tolerance. An admitted co-directional, coplanar analytic
// prism pair instead returns an analytic prism. Its faces have fresh roles under
// the Union step, including CapStart and CapEnd, and do not retain the operands'
// origins. A pair of full Revolves about one authenticated axis can instead
// return an analytic Revolve with the source-face origins of its kept walls.
// Two exact rectangular prisms with perpendicular sweeps can also join across
// a positive-area planar face patch as one analytic body. Operands from
// different documents are ErrForeignBody; retired operands ErrRetiredBody. A boolean
// that fails on the geometry returns a typed [BooleanError] wrapping the §12
// sentinel: a valid but unclassifiable contact — an exact
// coplanar / face-on-face overlap, a grazing edge, an isolated-point pinch, or
// an analytic prism-arrangement refusal wrapping ErrUnsupported —
// is BooleanUnsupportedContact, never ErrDegenerate;
// a result with no volume is BooleanEmpty (wrapping ErrBooleanFailed); an
// internal invariant break is BooleanEvaluatorFailure (wrapping
// ErrBooleanFailed). errors.As(err, &be) reads the Code.
// Every pair outside those analytic paths tessellates both operands at a chord
// tolerance derived from the pair's diameter, so an operand no boolean may
// consume — a cap-loop chamfer body whose band has a corner this evaluator
// cannot prove a line-line miter or an exactly tangent join, or a reflex
// corner, so its mesh carries no proof of the volume it and the body it stands
// for differ by (agent-docs/tessellation-reach-design.md §7) — surfaces a plain
// ErrUnsupported before any contact is examined: a capability limit, not a
// BooleanError. A cap-loop chamfer whose
// every band is a whole turn or joins only line-line miters and exactly tangent
// corners — a filleted plate with drilled holes among them — is an ordinary
// operand, as is a tapered extrude whose line–arc and arc–arc joins turn by
// an angle whose sine is at most 2⁻³² (agent-docs/modify-design.md Part D §9.1.1). The
// matching axial loft's held-polygon cap band also has its own
// occupied-volume proof for reflex corners (loft §18). A valid operand whose
// boolean OUTPUT
// cannot be chorded finely enough to tessellate surfaces the retryable
// coarse-chording ErrDegenerate on that operand — a finer chord tolerance may
// clear it — not a BooleanError.
//
// A mesh result is not checked. [Document.Verify] leaves its validity undecided
// in three cases: its rounded facets pass through each other; the operands'
// curved faces come so close that their facets cannot tell a touch from a gap or
// a crossing; or the pair meets a held mesh (a Faceted boolean result or a
// mitred sweep) on facets whose bounds are coarser than the pair's chord
// tolerance. That last comparison limits how far booleans chain, and it reads
// only the facets that the pair touches (agent-docs/api-design.md §8 "The chain
// depth"). [WithChainTolerance] raises its limit. Each [Vertex], edge and face of
// a Faceted body reports its own bound.
//
// A two-body call refused with ErrUnsupported on a mesh result of earlier Union
// calls is retried from the source bodies of that chain
// (agent-docs/prism-boolean-design.md Part R); only a failure of that retry too
// returns the refusal.
//
// A Union of three or more bodies that no certified route takes as a set joins
// the bodies two at a time, left to right, after trying the whole chain on copies
// (agent-docs/prism-boolean-design.md Part U): a chain whose step refuses returns the
// many-body refusal and leaves every body live.
//
// Do returns ctx.Err() unchanged when ctx is canceled before the document
// commit.
func Union(bodies ...*Body) *UnionCommand {
	c := &UnionCommand{bodies: slices.Clone(bodies)}
	if len(bodies) < 2 {
		c.state.Record("bodies", fmt.Errorf("%w: Union needs at least two bodies", ErrDegenerate))
	}
	return c
}

// UnionCommand joins bodies. Build it with [Union].
type UnionCommand struct {
	state    opcommand.State // consumed flag and first recorded fault
	bodies   []*Body         // copied at Union
	refine   bool            // set by RefineTo
	bound    float64         // the RefineTo bound in millimetres
	boundErr error           // the fault of the latest RefineTo bound, refused at Do
}

// RefineTo builds the union directly at the refinement bound maxBound, in one
// build (agent-docs/body-refine-design.md §7.1). It returns the join that
// [Union] followed by [Refine] returns.
//
// The bodies MUST hold a revolved blank and two or more copies of one
// point-Loft tooth — a straight-bevel sector join, as [Union] takes a bevel
// gear join. The join is built once at the bound min(maxBound, 0.1 mm). Union
// builds and audits the join at 0.1 mm, and Refine then discards that join and
// builds it again from the same sources at maxBound, so the single build saves
// the first. The result has the vertices, triangles, topology, bounds, Volume
// and Area that the pair returns, bit for bit. It differs from the pair's
// result in these ways. Its faces keep the producer and face identities the
// Union gives, where Refine makes fresh ones. The document's operation history
// holds one Union entry and no Refine entry, so the producer identities of
// later operations are one lower than after the pair. LocatePoint, a two-body
// Section and the regroup of a later Cut or Union read the result as a Union of
// its operands through that history, where they read the pair's refined body
// as a leaf. A join that cannot meet maxBound is refused and commits nothing,
// where the pair keeps the 0.1 mm join of its Union.
//
// Do returns the joined body, or an error with nothing committed: the document
// is unchanged and every operand stays live. A set that is not a sector join
// the direct build takes is ErrUnsupported, refused before anything is built,
// and its message says to call Union, then Refine. That covers a pair of
// bodies, a union of any other kind, and a join that Union folds two bodies at
// a time. A join that cannot meet maxBound is ErrUnsupported too, with the same
// advice. Union's own gates on the operands apply. Every error carries
// [OperationUnion].
//
// maxBound is a length: wrong kind is ErrUnitKind, non-finite ErrNotFinite,
// negative ErrNegativeMagnitude and zero ErrDegenerate, each returned by Do
// before anything is built and naming RefineTo as its subject. A second call
// replaces the first.
func (c *UnionCommand) RefineTo(maxBound units.Value) *UnionCommand {
	c.refine = true
	c.bound, c.boundErr = refinementBound(maxBound)
	return c
}

// Do runs the union once and returns the joined body. A second Do returns
// [ErrConsumed].
//
//go:noinline
func (c *UnionCommand) Do(ctx context.Context) (*Body, error) {
	return runCommand(ctx, &c.state, OperationUnion, c.run)
}

func (c *UnionCommand) run(ctx context.Context) (*Body, error) {
	if c.refine {
		if c.boundErr != nil {
			return nil, subjectError(OperationUnion, "RefineTo", c.boundErr)
		}
		return unionRefined(ctx, c.bodies, c.bound)
	}
	return union(ctx, c.bodies)
}

// union is Union's implementation; its errors carry no operation tag.
func union(ctx context.Context, bodies []*Body) (*Body, error) {
	if len(bodies) == 2 {
		return performBoolean(ctx, meshbool.OpUnion, bodies[0], bodies[1], booleanConfig{})
	}
	body, err := performUnionMany(ctx, bodies)
	if errors.Is(err, ErrUnsupported) && isManyUnionRefusal(err) {
		// No certified route takes the set as a whole: join the bodies two at a time
		// (agent-docs/prism-boolean-design.md Part U).
		if folded, ferr := unionFoldAtomic(ctx, bodies); ferr == nil {
			return folded, nil
		} else if errors.Is(ferr, context.Canceled) || errors.Is(ferr, context.DeadlineExceeded) ||
			errors.Is(ferr, ErrStepScope) || errors.Is(ferr, ErrStepIdentities) {
			return nil, ferr
		} else {
			err = withFoldStep(err, ferr)
		}
	}
	return body, err
}

// Cut returns the command that subtracts tool from target, retiring both
// operands from their document on Do (core §8). The target and tool roles are
// asymmetric. A cut that removes everything is ErrBooleanFailed;
// the other gates match Union's.
// A call refused with ErrUnsupported on a mesh result of earlier Cut and
// Intersect calls is retried from the source bodies of that chain
// (agent-docs/prism-boolean-design.md Part R); only a failure of that retry too
// returns the refusal.
// Do returns ctx.Err() unchanged when ctx is canceled before the document commit.
func Cut(target, tool *Body) *CutCommand {
	return &CutCommand{target: target, tool: tool}
}

// CutCommand subtracts one body from another. Build it with [Cut].
type CutCommand struct {
	state  opcommand.State
	target *Body
	tool   *Body
	cfg    booleanConfig
}

// MatchingFaces tells the cut that the operands' faces are meant to match
// where they meet; see [IntersectCommand.MatchingFaces].
func (c *CutCommand) MatchingFaces() *CutCommand {
	c.cfg.matchingFaces = true
	return c
}

// Do runs the cut once and returns the result body. A second Do returns
// [ErrConsumed].
//
//go:noinline
func (c *CutCommand) Do(ctx context.Context) (*Body, error) {
	return runCommand(ctx, &c.state, OperationCut, c.run)
}

func (c *CutCommand) run(ctx context.Context) (*Body, error) {
	return cut(ctx, c.target, c.tool, c.cfg)
}

func cut(ctx context.Context, target, tool *Body, cfg booleanConfig) (*Body, error) {
	return performBoolean(ctx, meshbool.OpCut, target, tool, cfg)
}

// Intersect returns the command that builds the volume common to a and b,
// retiring both operands from their document on Do (core §8). Disjoint
// operands share nothing, so the empty result is ErrBooleanFailed; the other
// gates match Union's.
// A call refused with ErrUnsupported on a mesh result of earlier Cut and
// Intersect calls is retried from the source bodies of that chain
// (agent-docs/prism-boolean-design.md Part R); only a failure of that retry too
// returns the refusal.
// Do returns ctx.Err() unchanged when ctx is canceled before the document commit.
func Intersect(a, b *Body) *IntersectCommand {
	return &IntersectCommand{a: a, b: b}
}

// IntersectCommand builds the common volume of two bodies. Build it with
// [Intersect].
type IntersectCommand struct {
	state opcommand.State
	a, b  *Body
	cfg   booleanConfig
}

// MatchingFaces tells the intersection that the operands' faces are meant to
// match where they meet: a cap drawn to touch the tool's cone, say, or two
// faces meant to coincide. Faces drawn in floating point seldom match exactly;
// each rounds on its own, so a design that matches on paper can miss by a few
// last-place steps and be refused for it. With this method a miss of that size
// is taken as the match the design intends, and its effect is charged into
// the result's error bounds. A miss larger than rounding disproves the
// declaration, and the operation refuses as it would without it. It never
// admits a shape that would otherwise be refused for another reason, and it has
// no effect on a pair whose faces do not meet.
func (c *IntersectCommand) MatchingFaces() *IntersectCommand {
	c.cfg.matchingFaces = true
	return c
}

// Do runs the intersection once and returns the result body. A second Do
// returns [ErrConsumed].
//
//go:noinline
func (c *IntersectCommand) Do(ctx context.Context) (*Body, error) {
	return runCommand(ctx, &c.state, OperationIntersect, c.run)
}

func (c *IntersectCommand) run(ctx context.Context) (*Body, error) {
	return intersect(ctx, c.a, c.b, c.cfg)
}

func intersect(ctx context.Context, a, b *Body, cfg booleanConfig) (*Body, error) {
	return performBoolean(ctx, meshbool.OpIntersect, a, b, cfg)
}

// booleanConfig is the folded form of a call's methods.
type booleanConfig struct {
	matchingFaces bool
	// ordinary leaves out the exact routes whose records some operations cannot read (booleandispatch.Hooks.Ordinary).
	ordinary bool
	// splitPiece marks the Cut that Split by a plane builds a piece with (booleandispatch.Hooks.SplitPiece).
	splitPiece bool
	// boredRecord marks a Cut that reads the record of a bore past its tool's ends (bored_record.go).
	boredRecord bool
	// noMesh asks for an exact route or booleandispatch.ErrNoRoute (booleandispatch.Hooks.NoMesh).
	noMesh bool
}

// tessellateBooleanOperand meshes one boolean operand at its own request
// tolerance: the pair tolerance, raised to a restating operand's held floor
// (booloperand.HeldFloor) so that the restatement never refuses
// (agent-docs/faceted-vertex-bounds-design.md §5). It reports whether the operand
// restates, which arms the local gate. It stays in the root because it
// returns a root *Mesh built by the root's tessellateContext.
func tessellateBooleanOperand(ctx context.Context, b *Body, tolMM float64) (*Mesh, bool, error) {
	floor, restating := booloperand.HeldFloor(ownNode(b))
	want := max(tolMM, floor)
	if mm, ok := booleaneval.ChordCeiling(ctx); ok && want > mm {
		return nil, restating, fmt.Errorf(`%w: an operand's mesh floor %g mm is past the chord ceiling %g mm`, ErrUnsupported, want, mm)
	}
	m, err := tessellateContext(ctx, b, units.Millimeters(want), VerifyAll)
	return m, restating, err
}

func asExpectedBoolean(err error) (*meshbool.BooleanExpectedError, bool) {
	var expected *meshbool.BooleanExpectedError
	return expected, errors.As(err, &expected)
}

// booleanEvaluation is the geometry-only result shared by public booleans and
// interference verification. It contains no document reference or public model
// state and cannot make the transient result live.
type booleanEvaluation struct {
	payload   facetedPayload
	volume    Measurement
	volumeRat *big.Rat
	audit     *facetproof.MeshAudit
}

// performBoolean gates the operands, runs the read-only geometry evaluator
// (buildBoolean), then commits the public result atomically (commitBoolean). A
// failure before the commit leaves the live-body set, and operands unchanged.
func performBoolean(ctx context.Context, op meshbool.OperationKind, a, b *Body, cfg booleanConfig) (*Body, error) {
	if a == nil || a.n.Doc == nil {
		return nil, fmt.Errorf(`%w: the first operand belongs to no document`, ErrDegenerate)
	}
	d := documentHandle(a.n.Doc)
	if err := d.requireMemberIn(ctx, a); err != nil {
		return nil, err
	}
	if err := d.requireMemberIn(ctx, b); err != nil {
		return nil, err
	}
	if err := d.requireSameContainerIn(ctx, []*Body{a, b}); err != nil {
		return nil, err
	}
	if a == b {
		return nil, fmt.Errorf(`%w: a boolean needs two distinct bodies`, ErrDegenerate)
	}
	var flats *steppedFlats
	if op != meshbool.OpCut {
		// A record of a Union or an Intersect would cost its own build and, once placed, the mesh's too (Body.turned).
		pair := []*Body{a, b}
		if err := readTurned(ctx, pair); err != nil {
			return nil, err
		}
		a, b = pair[0], pair[1]
	}
	if cfg == (booleanConfig{}) {
		ctx, flats = withSteppedFlats(ctx)
		if out, ok, err := directBars(ctx, d, op, a, b); ok || err != nil {
			return out, err
		}
		cfg.noMesh = flats.asked
	}
	if body, err := extendRecord(ctx, op, a, b, d.producerAt(ctx), cfg); err != nil {
		return nil, err
	} else if body != nil {
		return commitBoolean(d, op, a, b, booleanBuild{ctx: ctx, route: routeSpan, body: body, span: 1})
	}
	if err := askMeshes(ctx, a, b); err != nil {
		return nil, err
	}
	if err := readOperands(ctx, &a, &b); err != nil {
		return nil, err
	}
	build, err := buildBoolean(ctx, d, op, a, b, cfg)
	if errors.Is(err, booleandispatch.ErrNoRoute) {
		flats.missed = true
		if out, ok, err := directBars(ctx, d, op, a, b); ok || err != nil {
			return out, err
		}
		cfg.noMesh = false
		build, err = buildBoolean(ctx, d, op, a, b, cfg)
	}
	if err != nil {
		return nil, err
	}
	if body := build.body; (a.turned() || b.turned()) && !body.turned() && !isFaceted(body) {
		body.keepMesh(ctx, op, a, b, body.n.Origin.Producer, cfg) // a route of its own built a record that has no mesh yet
	}
	return commitBoolean(d, op, a, b, build)
}

// booleanRoute names the way buildBoolean produced its result, which decides
// how commitBoolean writes it.
type booleanRoute int

const (
	// routeSpan is the general route: the result commits with the producer span
	// it occupies, or as a paired Cut when paired is set.
	routeSpan booleanRoute = iota
	// routeOrthogonal is the exact grid route, committed with a single producer.
	routeOrthogonal
	// routeBlindCut is a blind group Cut, committed with its replay budget.
	routeBlindCut
)

// booleanBuild is the uncommitted result of buildBoolean. Nothing in it is
// registered in the document, so dropping it leaves the live set, the history,
// the tables and the identity counters as they were, provided the build ran
// under a query context.
type booleanBuild struct {
	// ctx is the build's context, as buildBoolean narrowed it for the commit.
	// It lives for one synchronous performBoolean call.
	ctx    context.Context //nolint:containedctx // The commit of this build runs in the same call.
	route  booleanRoute
	body   *Body
	span   producerID
	paired pairedCutAncestry
	// pairedUsed reports that the paired Cut continuation built body; cause is
	// the refusal that led to it.
	pairedUsed bool
	cause      error
	budget     *proofbound.ReplayBudget
	loftUsed   bool
	loftSource loftContinuationAncestry
}

// buildBoolean runs the geometry evaluation of a boolean on gated operands and
// returns the uncommitted result, or the error the operation reports. It
// registers nothing and retires nothing; under a query context it mints no
// document identity. a and b MUST be distinct live bodies of d. Both
// performBoolean and IntersectionVolume take this route, so a query answers as
// the operation does.
func buildBoolean(ctx context.Context, d *Document, op meshbool.OperationKind, a, b *Body,
	cfg booleanConfig) (booleanBuild, error) {
	bodyNode(a)
	bodyNode(b)
	if body, err := boredRecordCut(ctx, d, op, a, b, cfg); err != nil {
		return booleanBuild{}, err
	} else if body != nil {
		return booleanBuild{ctx: ctx, route: routeSpan, body: body, span: 1}, nil
	}
	if err := readBored(ctx, &a, &b); err != nil {
		return booleanBuild{}, err
	}
	if op == meshbool.OpCut && !cfg.matchingFaces {
		ctx = withJoinedLoftSource(ctx, d, b)
	}
	if op == meshbool.OpCut && cheekCutCandidate(d, a) && directCheekLoft(b) {
		ctx = withNativeCutBounds(ctx, a, b)
	}
	if body, ok := orthogonalBoolean(ctx, d, op, a, b); ok {
		return booleanBuild{ctx: ctx, route: routeOrthogonal, body: body}, nil
	}
	if op == meshbool.OpUnion && !cfg.matchingFaces {
		if body, ok, err := putBackUnion(ctx, d, a, b); err != nil {
			return booleanBuild{}, err
		} else if ok {
			return booleanBuild{ctx: ctx, route: routeSpan, body: body, span: 1}, nil
		}
	}
	_, privateHistory := ctx.Value(operationHistorySuppressedKey{}).(*operationHistoryCapture)
	if op == meshbool.OpCut && !cfg.matchingFaces && !privateHistory && a.public() == a && b.public() == b { // a mesh is no blind Cut
		evalCtx, err := d.evalContext(ctx)
		if err != nil {
			return booleanBuild{}, err
		}
		budget := proofbound.NewReplayTrialBudget()
		candidate, admitted, err := groupBlindCutBodyWithBudget(evalCtx, a, b, d.producerAt(ctx), budget)
		if err != nil {
			return booleanBuild{}, err
		}
		if admitted {
			return booleanBuild{ctx: ctx, route: routeBlindCut, body: candidate, budget: budget}, nil
		}
	}
	body, err := booleanBodyWith(ctx, op, a, b, d.producerAt(ctx), cfg)
	if errors.Is(err, booleandispatch.ErrNoRoute) {
		return booleanBuild{}, err
	}
	cfg.noMesh = false
	if err == nil {
		body, err = rewallRefused(ctx, d, op, a, b, cfg, body)
		if err != nil {
			return booleanBuild{}, err
		}
	}
	// A history regrouping can discard the lining or rim marker. Keep
	// its mesh refusal instead of replaying a different trim.
	if err != nil && (booleaneval.HasInsetRim(bodyNode(a)) || booleaneval.HasInsetRim(bodyNode(b))) {
		return booleanBuild{}, err
	}
	span := producerID(1)
	if op == meshbool.OpUnion && err == nil && body != nil && !cfg.matchingFaces &&
		slices.ContainsFunc(body.n.OperationWarnings, func(w opdiagnostic.Record) bool {
			return w.Code == opdiagnostic.CodeGapShiftApplied
		}) {
		candidate, used, ok, regroupErr := regroupCommonStockUnion(ctx, d, a, b, cfg)
		if regroupErr != nil {
			return booleanBuild{}, regroupErr
		}
		if ok {
			body, span = candidate, used
		}
	}
	var loftSource loftContinuationAncestry
	loftUsed := false
	if op == meshbool.OpCut && !cfg.matchingFaces &&
		(errors.Is(err, ErrUnsupported) ||
			err == nil && body != nil && !body.apartSolids() && !boolchain.WarningsMoveNoGeometry(bodyNode(body))) {
		candidate, source, ok, continuationErr := loftCutContinuation(ctx, d, a, b, cfg)
		if continuationErr != nil {
			return booleanBuild{}, continuationErr
		}
		if ok {
			body, loftSource, loftUsed, span, err = candidate, source, true, 2, nil
		}
	}
	var paired pairedCutAncestry
	pairedUsed := false
	if err != nil && coarseTargetCut(op, cfg, err) {
		var used bool
		var rerr error
		body, span, paired, used, rerr = pairedCutContinuation(ctx, d, a, b, cfg, err)
		if rerr != nil {
			return booleanBuild{}, rerr
		}
		pairedUsed = used
	}
	if err != nil && !pairedUsed {
		rescued, used, ok, rerr := regroupBoolean(ctx, d, op, a, b, cfg, err)
		if rerr != nil {
			return booleanBuild{}, rerr
		}
		if !ok {
			rescued, used, ok, rerr = rimSplitRebuild(ctx, d, op, a, b, cfg, err)
			if rerr != nil {
				return booleanBuild{}, rerr
			}
		}
		if !ok {
			if op == meshbool.OpCut && !privateHistory && ctx.Err() == nil {
				var contact *BooleanError
				if errors.As(err, &contact) && contact.Code == BooleanUnsupportedContact {
					if rebuilt, built := rectangularSourceCut(ctx, d, a, b); built {
						return booleanBuild{ctx: ctx, route: routeOrthogonal, body: rebuilt}, nil
					}
				}
			}
			if ctxErr := ctx.Err(); ctxErr != nil {
				return booleanBuild{}, ctxErr
			}
			return booleanBuild{}, err
		}
		body, span = rescued, used
	}
	// Solids that are apart are exact, and reading their node builds the kept mesh, so neither step below reads them.
	// The build of that mesh takes the quantities of a Cut itself (keepBoolean).
	apart := body.apartSolids()
	// A rectangular cut rebuilt from its sources moves no operand, so it goes before a result that moved one.
	if op == meshbool.OpCut && !apart && !privateHistory && !pairedUsed && !loftUsed &&
		!boolchain.WarningsMoveNoGeometry(bodyNode(body)) {
		if rebuilt, built := rectangularSourceCut(ctx, d, a, b); built {
			return booleanBuild{ctx: ctx, route: routeOrthogonal, body: rebuilt}, nil
		}
	}
	if op == meshbool.OpCut && !apart {
		if err := containedCutQuantities(ctx, body, a, b); err != nil {
			return booleanBuild{}, err
		}
	}
	if err := ctx.Err(); err != nil {
		return booleanBuild{}, err
	}
	return booleanBuild{ctx: ctx, route: routeSpan, body: body, span: span, paired: paired, pairedUsed: pairedUsed,
		cause: err, loftUsed: loftUsed, loftSource: loftSource}, nil
}

// commitBoolean writes a built boolean result into the document, retiring both
// operands. A failure leaves the live-body set and operands unchanged.
func commitBoolean(d *Document, op meshbool.OperationKind, a, b *Body, build booleanBuild) (*Body, error) {
	ctx, body := build.ctx, build.body
	switch build.route {
	case routeOrthogonal:
		kind := operationKindForBoolean(op)
		if err := d.commitOperationIn(ctx, nil, kind, operationInputsForBoolean(op, a, b), body, a, b); err != nil {
			return nil, err
		}
		return body, nil
	case routeBlindCut:
		if err := commitBlindGroupCut(ctx, d, a, b, body, build.budget); err != nil {
			return nil, err
		}
		return body, nil
	}
	if build.pairedUsed {
		base := body.n.Origin.Producer - build.span + 1
		if err := commitPairedCut(ctx, d, a, b, body, build.span, base, build.paired, build.cause); err != nil {
			return nil, err
		}
		return body, nil
	}
	if build.loftUsed {
		base := body.n.Origin.Producer - build.span + 1
		if err := commitLoftContinuation(ctx, d, a, b, body, base, build.loftSource); err != nil {
			return nil, err
		}
		return body, nil
	}
	kind := operationKindForBoolean(op)
	if err := d.commitOperationSpanIn(ctx, nil, kind, operationInputsForBoolean(op, a, b), body, build.span, a, b); err != nil {
		return nil, err
	}
	return body, nil
}

func operationInputsForBoolean(op meshbool.OperationKind, a, b *Body) []OperationInput {
	first := OperationInput{Body: a, Use: InputConsumed}
	second := OperationInput{Body: b, Use: InputConsumed}
	switch op {
	case meshbool.OpCut:
		first.Role, second.Role = operationRoleTarget, operationRoleTool
	case meshbool.OpUnion:
		first.Role, second.Role = "first", "others"
	case meshbool.OpIntersect:
		first.Role, second.Role = "a", "b"
	default:
		first.Role, second.Role = "operand", "operand"
	}
	return []OperationInput{first, second}
}

func operationKindForBoolean(op meshbool.OperationKind) OperationKind {
	switch op {
	case meshbool.OpCut:
		return OperationCut
	case meshbool.OpUnion:
		return OperationUnion
	case meshbool.OpIntersect:
		return OperationIntersect
	default:
		return OperationUnknown
	}
}

// containedCutQuantities unwraps private Body.n fields for massdispatch's
// quantity capture and maps its derivation failures to public BooleanError.
func containedCutQuantities(ctx context.Context, result, target, tool *Body) error {
	err := massdispatch.CaptureContainedCutQuantities(ctx, bodyNode(result), bodyNode(target), bodyNode(tool))
	if evidence, ok := errors.AsType[*massdispatch.ContainedCutEvidenceError](err); ok {
		return newBooleanError(meshbool.OpCut, BooleanEvaluatorFailure, ErrBooleanFailed, evidence.Unwrap())
	}
	return err
}

// booleanBody builds a boolean's result body under producer identity ref
// without touching the document: no operand is retired and nothing is
// registered. performBoolean commits what it returns; Patterned's Union
// fallback (pattern.go) chains it over instances not yet registered and
// commits only the last result. a and b MUST belong to one document.
//
// Two axis-square faceted solids, or one beside an extruded rectilinear body, combine exactly on a grid first
// (agent-docs/orthogonal-design.md), so a feature built from tool bodies reads exactly on a mesh solid.
func booleanBody(ctx context.Context, op meshbool.OperationKind, a, b *Body, ref producerID) (*Body, error) {
	if body, ok := orthogonalBooleanAt(ctx, documentHandle(a.n.Doc), op, a, b, ref); ok {
		return body, nil
	}
	return booleanBodyWith(ctx, op, a, b, ref, booleanConfig{})
}

// confirmEmpty asks the pair proof of Verify over d's bodies whether an empty mesh result holds.
func confirmEmpty(d *Document) func(context.Context, meshbool.OperationKind, *topo.Body, *topo.Body, error) error {
	return func(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body, err error) error {
		return verifyrun.ConfirmEmpty(ctx, verifyHooks(ctx, d), op, a, b, err)
	}
}

// booleanHooks supplies the root-owned parts of booleandispatch for one call's options.
func booleanHooks(cfg booleanConfig) booleandispatch.Hooks {
	return booleandispatch.Hooks{
		MatchingFaces:    cfg.matchingFaces,
		Ordinary:         cfg.ordinary,
		SplitPiece:       cfg.splitPiece,
		Mesher:           pairMeshes{},
		Verified:         verifyAllMesher{},
		AsBooleanError:   asBooleanError,
		DirectShellUnion: loftdirect.DirectShellUnion,
		LowerSupport: func(ctx context.Context, result, first, second *topo.Body) error {
			return contactfaceted.CertifyUnionLowerSupport(ctx, result, first, second)
		},
	}
}

func booleanBodyWith(ctx context.Context, op meshbool.OperationKind, a, b *Body, ref producerID,
	cfg booleanConfig) (*Body, error) {
	if body, err := extendRecord(ctx, op, a, b, ref, cfg); body != nil || err != nil {
		return body, err
	}
	if err := askMeshes(ctx, a, b); err != nil {
		return nil, err
	}
	if err := readOperands(ctx, &a, &b); err != nil { // an earlier step of the same operation can have kept two shapes
		return nil, err
	}
	if !cfg.ordinary && !cfg.boredRecord { // a kept mesh's own build chooses its operands (keepMesh)
		if err := readClipped(ctx, &a, &b); err != nil {
			return nil, err
		}
	}
	noMesh := cfg.noMesh
	cfg.noMesh = false // the builds kept for later make meshes
	d := documentHandle(a.n.Doc)
	ctx, err := d.evalContext(ctx)
	if err != nil {
		return nil, err
	}
	var ceiling, partial, finer bool
	hooks := booleanHooks(cfg)
	hooks.ConfirmEmpty, hooks.NoMesh = confirmEmpty(d), noMesh
	var mitre, blendOnMesh, blendFirst, turned bool
	hooks.Turned = &turned
	var selects booleandispatch.Selects
	hooks.Selects = &selects
	hooks.Partial, hooks.FinerMesh, hooks.MitreOnMesh, hooks.BlendOnMesh = &partial, &finer, &mitre, &blendOnMesh
	var meet bool
	hooks.BlendFirst, hooks.MeetOnMesh = &blendFirst, &meet
	hooks.Mesher = pairMeshes{ceiling: &ceiling}
	hooks.Inset = !cfg.matchingFaces && (d.defersBoolean(ctx) || d.stagesPipe(ctx, op, a, b))
	ofStored := false
	if !cfg.ordinary && !onMeshes(ctx) && (a.storedMesh(op) || b.storedMesh(op)) {
		hooks.StoredMeshes, hooks.OfStored = storedMeshes(op, a, b), &ofStored
	}
	result, err := bodyResult(booleandispatch.Body(ctx, op, envOf(documentNode(d), ref), bodyNode(a), bodyNode(b), hooks))
	if ctxErr := ctx.Err(); ctxErr != nil {
		return nil, ctxErr
	}
	keep := func(result *Body) {
		if ofStored {
			result.fromMeshes = true // it is the ordinary result already
		} else if result.sewnRecord() {
			result.keepBoolean(ctx, op, a, b, ref, cfg)
		} else if !cfg.ordinary && (turned || a.turned() || b.turned() || !cfg.boredRecord && (partial || a.spare != nil || b.spare != nil)) {
			result.keepMesh(ctx, op, a, b, ref, cfg)
			result.spare.missed = turned && !partial && !finer && !mitre && !blendOnMesh && !blendFirst && !result.spare.turned
			result.spare.turned = result.spare.turned || turned
			result.spare.finer = finer || a.finerSpare() || b.finerSpare()
			result.spare.meet = meet || a.meetSpare() || b.meetSpare()
			result.spare.blendOnMesh = blendOnMesh
			result.spare.selects = max(selects, a.selectsSpare(), b.selectsSpare())
			result.spare.blendFirst = blendFirst || a.blendFirst() || b.blendFirst()
			result.spare.notches = heldNotches(op, ownNode(result), a, b, mitre)
			// Every later operation on a bore past its tool's ends answers as on the mesh Boolean of its pair.
			if revolvebore.Overrun(ownNode(result)) {
				result.spare.booleans, result.spare.blendFirst = true, true
			}
		} else if !cfg.ordinary && op == meshbool.OpCut {
			result.keepWritten(ctx, a, b, ref)
		}
	}
	if err == nil {
		keep(result)
	}
	if err == nil || !ceiling || ctx.Value(noCoarseningKey{}) != nil {
		return result, err
	}
	// A revolve-meshed operand ran into a work ceiling at the pair tolerance. The pair is
	// retried with both operands requested at 2, 4 and 8 times it, the first rung
	// that answers winning; each mesh publishes the chording it actually took,
	// so every bound is the coarser one. A pair no rung answers reports the
	// refusal the pair tolerance itself hit
	// (agent-docs/revolve-loft-design.md, Operand coarsening §2).
	first := err
	for rung := 1; rung <= booloperand.MaxOperandCoarsenings; rung++ {
		hooks.Mesher = pairMeshes{rung: rung}
		result, err = bodyResult(booleandispatch.Body(ctx, op, envOf(documentNode(d), ref), bodyNode(a), bodyNode(b), hooks))
		if ctxErr := ctx.Err(); ctxErr != nil {
			return nil, ctxErr
		}
		if err == nil {
			keep(result)
			return result, nil
		}
	}
	return nil, first
}

// turnedHoles reports that b's own shape is the record of a prism or a turned body with turned holes and bosses
// (agent-docs/coplanar-contact-design.md §29.6).
func (b *Body) turnedHoles() bool {
	_, ok := ownNode(b).ReadPayload().(revolveinset.Payload)
	return ok
}

// joinedPipe reports that b's own shape is the record of a pipe joined to prisms, bored or both
// (agent-docs/coplanar-contact-design.md §29.7).
func (b *Body) joinedPipe() bool {
	_, ok := ownNode(b).ReadPayload().(pipejoin.Payload)
	return ok
}

// severalPipes reports that b's own shape is the record of several bent bars on one prism. It is in root to read b's own
// node.
func (b *Body) severalPipes() bool {
	p, ok := ownNode(b).ReadPayload().(pipejoin.Payload)
	return ok && len(p.More) > 0
}

// stagesPipe reports that op is a step of a Union of several bodies whose pair a bent bar's record may take
// (agent-docs/coplanar-contact-design.md §29.7). Other records are not kept in such a step. It is in root to read the
// bodies' own nodes, and pipejoin.Pair reads what they are.
func (d *Document) stagesPipe(ctx context.Context, op meshbool.OperationKind, a, b *Body) bool {
	return op == meshbool.OpUnion && d.n.StagesBuild(ctx) && pipejoin.Pair(ownNode(a), ownNode(b))
}

// sewnRecord reports that b's own shape is one of the records of parts sewn together at their flat faces: a prism or
// a turned body with turned holes, a prism with a joined pipe, or a turned part with straight holes (agent-docs/coplanar-contact-design.md §29.8). The
// ordinary Boolean is then its second shape. So it is for a box and ball joined at a support and for solids that are apart.
func (b *Body) sewnRecord() bool {
	_, ok := ownNode(b).ReadPayload().(revolveinset.Bored)
	_, floored := ownNode(b).ReadPayload().(revolveinset.Floored)
	return ok || floored || b.boxBall() || b.filledHoles() || b.turnedHoles() || b.joinedPipe() || b.apartSolids()
}

func (b *Body) boxBall() bool {
	_, ok := ownNode(b).ReadPayload().(boxball.Payload)
	return ok
}

// boxCarved reports that b's own shape is the record of a box less a ball, of their common part or of a ball less an
// octant.
func (b *Body) boxCarved() bool {
	p, ok := ownNode(b).ReadPayload().(boxball.Payload)
	return ok && p.Carved()
}

// boxBite reports that b's own shape is the record of a ball less the octant a box covers.
func (b *Body) boxBite() bool {
	p, ok := ownNode(b).ReadPayload().(boxball.Payload)
	return ok && p.Bite()
}

// filledHoles reports that b's own shape is the record of a Loft whose holes a cylinder fills (internal/loftfill).
func (b *Body) filledHoles() bool {
	loft, ok := ownNode(b).ReadPayload().(loftrecord.Payload)
	return ok && loft.FaceNames != nil
}

// apartSolids reports that b's own shape is the record of solids that are apart (agent-docs/prism-boolean-design.md Part L).
func (b *Body) apartSolids() bool {
	_, ok := ownNode(b).ReadPayload().(apartrecord.Payload)
	return ok
}

// booleanApart does op on x and y one solid at a time where one of them is a record of solids that are apart, and keeps the
// result in such a record. It returns no body where the result is none.
func booleanApart(ctx context.Context, op meshbool.OperationKind, x, y *Body, ref producerID, cfg booleanConfig) (*Body, error) {
	d := documentHandle(x.n.Doc)
	if cfg != (booleanConfig{}) || !x.apartSolids() && !y.apartSolids() || !d.defersBoolean(ctx) {
		return nil, nil //nolint:nilnil // the caller takes the ordinary route
	}
	if x.cut != nil && x.cut.exact || y.cut != nil && y.cut.exact || x.meshRead() || y.meshRead() || // they read the cuts
		x.spare != nil && x.spare.booleans || y.spare != nil && y.spare.booleans { // and they read the meshes
		return nil, nil //nolint:nilnil // as above
	}
	evalCtx, err := d.evalContext(ctx)
	if err != nil {
		return nil, err
	}
	hooks := booleanHooks(cfg)
	hooks.Inset = true
	n, ok, err := booleandispatch.Apart(evalCtx, op, envOf(documentNode(d), ref), ownNode(x), ownNode(y), hooks)
	if err != nil || !ok {
		return nil, err
	}
	out := bodyHandle(n)
	out.keepBoolean(evalCtx, op, x, y, ref, cfg)
	return out, nil
}

// extendRecord runs op on the record that an operand's own shape is: a further cut in a prism or a turned body with turned
// holes or a boss on it, or a further prism at a joined pipe or a bore along it. It hands a record of solids that are apart to
// booleanApart. It returns no body where no operand is such a record or the result is none, and the caller then reads the
// ordinary shapes. It must run before readOperands builds an operand's. It is in root to read the private cut of both.
func extendRecord(ctx context.Context, op meshbool.OperationKind, target, tool *Body, ref producerID, cfg booleanConfig) (*Body, error) {
	if out, err := booleanApart(ctx, op, target, tool, ref, cfg); out != nil || err != nil {
		return out, err
	}
	d := documentHandle(target.n.Doc)
	extend, first, second := revolveinset.Cut, target, tool
	if op == meshbool.OpUnion && (tool.turnedHoles() || tool.joinedPipe()) {
		first, second = second, first
	}
	switch {
	case cfg.matchingFaces || second.cut != nil || !d.n.DefersBuild(ctx) && !d.stagesPipe(ctx, op, first, second):
		return nil, nil //nolint:nilnil // the caller takes the ordinary route
	case op == meshbool.OpCut && first.turnedHoles():
	case op == meshbool.OpCut && first.joinedPipe():
		extend = pipejoin.Bore
	case op == meshbool.OpUnion && first.turnedHoles():
		extend = revolveinset.Union
	case op == meshbool.OpUnion && first.joinedPipe():
		extend = pipejoin.Join
	default:
		return nil, nil //nolint:nilnil // as above
	}
	evalCtx, err := d.evalContext(ctx)
	if err != nil {
		return nil, err
	}
	n, ok, err := extend(evalCtx, envOf(documentNode(d), ref), ownNode(first), ownNode(second))
	if err == nil && !ok { // a part placed otherwise than the record
		if x, y, moved := revolveseat.OnePlacement(evalCtx, ownNode(first), ownNode(second)); moved {
			n, ok, err = extend(evalCtx, envOf(documentNode(d), ref), x, y)
		}
	}
	if err != nil || !ok {
		return nil, err
	}
	out := bodyHandle(n)
	out.keepBoolean(evalCtx, op, target, tool, ref, cfg)
	return out, nil
}

// blendTurned blends the edges of b that q selects in the record that b's own shape is, as extendRecord cuts it. They must be
// upright edges of its prism, away from its turned holes. The result keeps the same blend of b's second shape as its own.
// It must run before readOperands builds that one, and is in root to read the private cut.
func blendTurned(ctx context.Context, kind OperationKind, b *Body, q *EdgeQuery, asym *asymmetricChamferOpts, blend blendFunc,
	name string, corner revolveinset.CornerBlend) (*Body, error) {
	d := documentHandle(b.n.Doc)
	p, ok := ownNode(b).ReadPayload().(revolveinset.Payload)
	if !ok || b.cut == nil || !d.n.DefersBuild(ctx) {
		return nil, nil //nolint:nilnil // the caller takes the ordinary route
	}
	evalCtx, err := d.evalContext(ctx)
	if err != nil {
		return nil, err
	}
	// What the record cannot do, a refused selection too, is left to the ordinary route, which says why.
	edges, err := selectSeenEdges(q, b)
	if err != nil {
		return nil, ctx.Err()
	}
	var refs map[*topo.Edge]*topo.Face
	if asym != nil {
		faces := func(sel FaceSelector) ([]*Face, error) { return selectSeenFaces(sel, b) }
		if refs, err = resolveAsymmetricReference(faces, asym, edges); err != nil {
			return nil, ctx.Err()
		}
	}
	if rim, ok := rimEdges(edges); ok && corner != nil {
		return blendTurnedRim(ctx, kind, b, q, p, edges, rim, blend, name, corner)
	}
	ref := d.producerAt(ctx)
	env := envOf(documentNode(d), ref)
	base, err := p.Base(evalCtx, env)
	if err != nil {
		return nil, ctx.Err()
	}
	at, ok := pickAt(q, edges, refs, base)
	if !ok {
		return nil, ctx.Err()
	}
	next, err := blend(evalCtx, bodyHandle(base), at, true)
	if err != nil || next.Span > 1 {
		return nil, ctx.Err()
	}
	// The blend takes the edges it says it took, which a tangent chain grows past the picked ones.
	n, ok, err := p.Blended(evalCtx, env, base, edgeNodes(next.edges), next.Body)
	if err != nil || !ok {
		return nil, err
	}
	out := bodyHandle(n)
	onShape := func(ctx context.Context, o *Body) (*Body, error) {
		at, ok := pickAt(q, edges, refs, ownNode(o))
		if !ok {
			return nil, ErrUnsupported
		}
		r, err := blend(ctx, o, at, true)
		if err != nil {
			return nil, err
		}
		// Later operations have the identities after the first by now, and a shift makes another solid.
		// Neither may other edges, which make another solid than the record.
		if r.Span > 1 || r.Body.Origin != n.Origin || !boolchain.WarningsMoveNoGeometry(r.Body) ||
			len(r.edges) != len(next.edges) || !sameSelection(bodyHandle(base), o, next, r) {
			return nil, ErrUnsupported
		}
		if err := boolupstream.AttachBlended(ctx, r.Body, ownNode(o)); err != nil {
			return nil, err
		}
		topo.InheritHeldChecks(ctx, r.Body, []*topo.Body{ownNode(o)})
		return bodyHandle(r.Body), nil
	}
	out.cut = &cutShape{values: evalCtx, room: math.Inf(1), turned: b.turned(),
		build: func(ctx context.Context) (*Body, error) {
			ctx, release := topo.WithRecipeIDs(topo.WithProducer(ctx, ref), b.n.Doc)
			defer release()
			o, err := b.operandIn(ctx)
			if err != nil {
				return nil, err
			}
			if o == b {
				return nil, ErrUnsupported
			}
			r, err := onShape(ctx, o)
			if err == nil && o.spare != nil && o.turned() && !isFaceted(r) {
				o.keepMeshImage(ctx, r, ref, onShape) // r is a record of a turned cut too
			}
			return r, err
		},
		floor: func(context.Context) (float64, error) { return 0, nil }}
	return commitModifyResult(ctx, kind, b, out)
}

// keepBoolean gives b, the exact record of op on x and y, the ordinary result as its second shape
// (agent-docs/coplanar-contact-design.md §29.6). Every other operation reads that one, so it does all it did without the
// record.
func (b *Body) keepBoolean(ctx context.Context, op meshbool.OperationKind, x, y *Body, ref producerID, cfg booleanConfig) {
	b.cut = &cutShape{values: ctx, room: math.Inf(1), turned: x.turned() || y.turned(),
		build: func(ctx context.Context) (*Body, error) {
			// A build under private identities takes no such record.
			ctx, release := topo.WithRecipeIDs(topo.WithProducer(ctx, ref), x.n.Doc)
			defer release()
			out, err := booleanBodyWith(ctx, op, x, y, ref, cfg)
			if err == nil && op == meshbool.OpCut {
				err = containedCutQuantities(ctx, out, x, y)
			}
			if err == nil {
				// The result stands in for the record, so it rests on every check the record rests on.
				topo.InheritHeldChecks(ctx, ownNode(out), []*topo.Body{ownNode(b)})
			}
			return out, err
		},
		floor: func(context.Context) (float64, error) { return 0, nil }}
	b.strictCut(ctx)
}

// strictCut makes the second shape of b strict where b is a record of solids that are apart.
func (b *Body) strictCut(ctx context.Context) {
	if b.apartSolids() {
		b.cut.strict = true
		b.cut.ready = func() (*Body, error) { return b.operandIn(context.WithoutCancel(ctx)) }
	}
}

// asBooleanError maps an evaluateBoolean or facetedrecord.BuildWithProof error to the
// public typed BooleanError (agent-docs/api-design.md §8 / H2). The private
// expected-outcome kinds decide the Code and the wrapped sentinel: an empty
// result is BooleanEmpty; a valid but unclassifiable coplanar / tangent /
// grazing / isolated-point contact, and an in-pipeline reach of the boolean
// geometry on operands that DID tessellate (a proximity refusal, a collapsed or
// welded-away facet, a trim amplification past the pair diameter), are
// BooleanUnsupportedContact — the model is real and the refusal is the
// evaluator's contact reach, so the wrapped sentinel is ErrUnsupported, never
// ErrDegenerate. A capability/staging limit of one operand — an operand no
// boolean may consume (a cap-loop chamfer body whose
// band has a mitered circular wall or a reflex corner, so its mesh proves no
// occupied volume), or a held-mesh operand whose facets where the pair meets
// are coarser than the pair tolerance — is NOT a contact refusal and passes
// through unwrapped as a plain ErrUnsupported, not a BooleanError. A
// coarse-chording tessellation refusal is a retryable ErrDegenerate on a valid
// operand and likewise passes through unwrapped. An ordinary ErrBooleanFailed
// with no expected-outcome tag is an internal invariant break:
// BooleanEvaluatorFailure. Anything else — a nil, self, or extent-less operand,
// a cancelled context — passes through unchanged.
func asBooleanError(op meshbool.OperationKind, err error) error {
	if expected, ok := asExpectedBoolean(err); ok {
		switch expected.Kind {
		case meshbool.BooleanExpectedEmpty:
			return newBooleanError(op, BooleanEmpty, ErrBooleanFailed, err)
		case meshbool.BooleanExpectedContact, meshbool.BooleanExpectedUnsupported, meshbool.BooleanExpectedUnprovenEmpty:
			return newBooleanError(op, BooleanUnsupportedContact, ErrUnsupported, err)
		case meshbool.BooleanExpectedStaging, meshbool.BooleanExpectedVolumeProof, meshbool.BooleanExpectedCoarseTessellation:
			return err
		}
	}
	if errors.Is(err, ErrBooleanFailed) {
		return newBooleanError(op, BooleanEvaluatorFailure, ErrBooleanFailed, err)
	}
	return err
}

// newBooleanError builds a *BooleanError carrying the operation, branchable
// Code, and the human text of the underlying error (its
// "decad: " sentinel prefix trimmed so BooleanError.Error does not repeat it).
func newBooleanError(op meshbool.OperationKind, code BooleanErrorCode, sentinel, orig error) error {
	result := &BooleanError{
		op:   op,
		Code: code,
		msg:  strings.TrimPrefix(orig.Error(), "decad: "),
		err:  sentinel,
	}
	var expected *meshbool.BooleanExpectedError
	if errors.As(orig, &expected) && expected.Kind == meshbool.BooleanExpectedUnprovenEmpty {
		result.most = expected.Missed
	}
	if expected != nil && expected.AppliedShift != nil {
		result.shift = &OperationChange{
			Mechanism:         OperationChangeGapShift,
			DisplacementBound: units.Millimeters(expected.AppliedShift.DisplacementBound),
			AllowedReach:      units.Millimeters(expected.AppliedShift.AllowedReach),
		}
	}
	return result
}

// evaluateBoolean runs the complete geometry pipeline without writing the
// document. It deliberately does not gate liveness or mint a producerID: the
// public wrapper owns those actions, while Verify already walks live bodies.
// Both operands are meshed at the pair's own chord tolerance (pairMeshes).
func evaluateBoolean(ctx context.Context, op meshbool.OperationKind, a, b *Body) (booleanEvaluation, error) {
	return evaluateBooleanMeshes(ctx, op, a, b, pairMeshes{}, 1)
}

// pairMeshes meshes each operand at the pair's own chord tolerance, raised to
// a restating operand's held floor: the public booleans' rule
// (agent-docs/evaluator-design.md §9, tessellateBooleanOperand).
//
// A pair with a revolve-meshed operand (booloperand.CoarsensOperand) that ran
// into a work ceiling is requested coarser on a later rung
// (booleanBodyWith): rung r doubles both operands'
// requests r times, so neither is far finer than its partner, and ceiling,
// when set, records that one such refusal happened outside a trial (booloperand.WithMeshTrial).
type pairMeshes struct {
	rung    int
	ceiling *bool
}

func (p pairMeshes) TessellateOperand(ctx context.Context, b *topo.Body, pairTol float64) (*topo.Mesh, bool, error) {
	if want, ok := ctx.Value(operandChordKey{}).(float64); ok {
		pairTol = min(pairTol, max(want, pairTol/booloperand.MaxChordRefinement))
	}
	pairTol *= float64(int(1) << p.rung)
	m, restating, err := tessellateBooleanOperand(ctx, shapeHandle(b), pairTol)
	if err != nil {
		if p.ceiling != nil && booloperand.MeshTrialOf(ctx) == nil && booloperand.CoarsensOperand(b, err) {
			*p.ceiling = true
		}
		return nil, false, err
	}
	return &m.n, restating, nil
}

type operandChordKey struct{}

// withThreadCut asks the Booleans under ctx, which cut the groove body, to mesh their operands at chord millimetres where
// the pair would mesh them coarser, and to charge a corner of the rim for sliding along it (agent-docs/thread-design.md
// §1.1, T9). An operand that restates a held mesh keeps that mesh.
func withThreadCut(ctx context.Context, chord float64, groove *Body) (context.Context, error) {
	budget := proofbound.NewStrictReplayBudget()
	walls, err := coilshell.WallsByRole(bodyNode(groove), func(n int) error { return budget.SpendWork(ctx, uint64(n)) })
	if err != nil {
		return nil, err
	}
	return meshbool.WithThreadWalls(context.WithValue(ctx, operandChordKey{}, chord), walls), nil
}

// evaluateBooleanMeshes runs the mesh-boolean pipeline
// (internal/booleaneval, agent-docs/evaluator-design.md §9) over a and b, with the
// operand meshes drawn from meshes, and states its occupied volume as a public
// measurement. Verify passes its per-call cache (verifyMeshCache,
// internal/verifyrun/pairs.go), which meshes each body once at one chord for every pair it
// takes part in (agent-docs/interference-design.md §5.3); chordScale lets one
// source-certified modify route ask for finer operand chords, and a
// power-of-two scale preserves the pair tolerance's represented value exactly.
func evaluateBooleanMeshes(ctx context.Context, op meshbool.OperationKind, a, b *Body,
	meshes booleaneval.OperandMesher, chordScale float64) (booleanEvaluation, error) {
	ev, err := booleaneval.Evaluate(ctx, op, bodyNode(a), bodyNode(b), meshes, chordScale, nil, nil)
	if err != nil {
		return booleanEvaluation{}, err
	}
	return booleanEvaluation{payload: ev.Payload, volume: measurement.CubicMillimeters(ev.Volume, ev.VolumeBound),
		volumeRat: ev.VolumeRat, audit: ev.Audit}, nil
}

// rimEdges is the closed circles among edges.
func rimEdges(edges []*Edge) ([]*topo.Edge, bool) {
	var rim []*topo.Edge
	for _, e := range edgeNodes(edges) {
		if _, circle := e.Curve.(surfacegeom.Circle3); circle && e.Start == e.End {
			rim = append(rim, e)
		}
	}
	return rim, len(rim) != 0
}
