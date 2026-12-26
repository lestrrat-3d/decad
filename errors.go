package decad

import (
	"fmt"

	"github.com/lestrrat-3d/decad/internal/meshbool"

	"github.com/lestrrat-3d/decad/internal/decaderr"
)

// The sentinel errors of the public API (agent-docs/api-design.md §12): the cases an
// agent must branch on. Every fallible operation returns (T, error) — never a
// bool, a -1 sentinel, or a deferred health state — and wraps one of these
// where the failure is one a caller decides on, so errors.Is is the branch.

// ErrNoMatch is returned when a selector that asserts no cardinality at all
// resolves to zero entities. A selector that DOES carry a cardinality
// assertion — Exactly(n) / AtLeast(n), or the implicit exactly-one of a
// ToFace, ToFaceAngular or EdgeAxis — reports [ErrCardinality] instead, even
// at zero matches.
var ErrNoMatch = decaderr.ErrNoMatch

// ErrCardinality is returned when a cardinality assertion fails: an explicit
// Exactly(n) / AtLeast(n) on a query, or the implicit exactly-one of a ToFace,
// ToFaceAngular or EdgeAxis. It takes precedence at zero matches — a failed
// assertion is ErrCardinality even when the selector matched nothing.
var ErrCardinality = decaderr.ErrCardinality

// ErrBodyReportNotFound is returned by [Report.ForBody] when the report
// contains no entry for the requested body — including a body foreign to
// the document the report was taken from. [ErrNoMatch] keeps its
// selector-only meaning; ForBody never returns it.
var ErrBodyReportNotFound = decaderr.ErrBodyReportNotFound

// ErrForeignBody is returned when an operation is handed bodies owned by
// different documents, or when an extent or axis names a body owned by a
// document other than the one the feature is called on. Bodies from different
// documents cannot be combined: the result would have no owner, and a face in
// another document's coordinates would stop a sweep somewhere the caller
// never named.
var ErrForeignBody = decaderr.ErrForeignBody

// ErrForeignProfile is returned when a feature is handed a profile built from
// a different sketch than the one given, or when the profile's mutable boundary
// contains an entity the source sketch does not own. A foreign profile or
// boundary is expressed in another sketch's plane-local coordinates, so
// lifting it through the given sketch's frame would silently misplace it.
var ErrForeignProfile = decaderr.ErrForeignProfile

// ErrStaleProfile is returned when a feature is handed a profile built before
// the sketch's current state — Profile.IsStale(), sketch's own staleness
// answer. A stale profile's boundary is the old geometry; sweeping it would
// silently build the wrong part. The caller rebuilds with s.Profiles() and
// passes a current one.
var ErrStaleProfile = decaderr.ErrStaleProfile

// ErrRetiredBody is returned when an operation, or an extent or axis, is
// handed a body its document has retired. A retired body remains readable,
// but it is no longer part of the model: no operation takes one.
var ErrRetiredBody = decaderr.ErrRetiredBody

// ErrNegativeMagnitude is returned when a magnitude is given as a negative
// value. Magnitudes — extent distances and angles, fillet and chamfer sizes,
// shell thicknesses, predicate lengths, tolerances and tool sizes — are
// non-negative; sense is carried by an enumerated Direction, never by a sign.
// The two signed displacements, ToFace.Offset and the extrude taper, are
// outside it: neither carries a Direction to reverse, so a negative value
// there is a legal intent.
var ErrNegativeMagnitude = decaderr.ErrNegativeMagnitude

// ErrUnrecordableProfile is returned when a feature is handed a valid profile
// whose boundary decad cannot record exactly: a Partial fragment sketch could
// not certify (BoundaryEdge.TExact == false), one whose
// certified range the seam's one-sided falsifier disproves, or a loop whose
// source-aware junction check finds a contradiction. A structural record that
// held a loop its own segments do not bound, the whole curve where the
// caller drew a piece of it, or an
// uncertified range as an exact trim, would misstate the input geometry, so
// decad rejects — it never repairs, projects, fits or solves for a point.
// Full semantics in agent-docs/sketch-seam-design.md.
var ErrUnrecordableProfile = decaderr.ErrUnrecordableProfile

// ErrNotSolid is returned by a region quantity of a body that is not a valid
// solid — a volume or centroid of a body with no enclosed region. It is never
// a zero value: a zero volume and "not a solid" are different answers.
var ErrNotSolid = decaderr.ErrNotSolid

// ErrDegenerate is returned for an input with no usable geometry: a zero or
// invalid transform, a zero pull direction, a zero wall-thickness tool, a
// draft allowance at or past 90°, or a non-linear edge named as a revolve
// axis. A boolean returns it only for a genuinely malformed operand (a nil,
// self, or extent-less body) and for the retryable coarse-chording
// tessellation refusal — a valid operand whose boolean output cannot be
// chorded finely enough (a finer tolerance may clear it). A valid but
// unclassifiable contact or analytic prism-arrangement refusal is
// [BooleanUnsupportedContact], never ErrDegenerate (agent-docs/api-design.md §8 / H2).
var ErrDegenerate = decaderr.ErrDegenerate

// ErrBooleanFailed is returned when a boolean operation cannot produce a
// result body. A public Union, Cut or Intersect reports it wrapped in a
// [BooleanError]: an empty result carries [BooleanEmpty], an internal
// invariant break [BooleanEvaluatorFailure]. errors.Is(err, ErrBooleanFailed)
// still branches on it; errors.As(err, &be) then be.Code is the fine branch.
var ErrBooleanFailed = decaderr.ErrBooleanFailed

// ErrInvalidProfile is returned when a feature is handed a profile whose Valid
// is false, whose boundary contains a nil entity, or whose exported snapshot
// fields no longer exactly match one current result from Sketch.Profiles. A
// self-intersecting, degenerate, or caller-altered region is never silently
// swept.
var ErrInvalidProfile = decaderr.ErrInvalidProfile

// ErrUnitKind is returned for a units.Value whose Kind is not the one the
// parameter takes: an angle where a length is wanted, or a tolerance that is
// not Dimensionless. It is never a coercion — units are never silently
// relabelled.
var ErrUnitKind = decaderr.ErrUnitKind

// ErrNotFinite is returned for a non-finite units.Value magnitude or r3.Vec
// component handed as a parameter, when Revolve axis validation derives a
// non-finite value from otherwise finite input, or when an analytic evaluator
// derives a non-finite measurement or bound. units construction admits a
// non-finite value and only its operations reject one, so the call must: an
// infinite tolerance would turn the verification gate off, and a NaN would
// turn it inside out.
var ErrNotFinite = decaderr.ErrNotFinite

// ErrUnsupported is returned when the current evaluator does not build the
// requested intent. Evaluator staging is explicit and rejected at the call —
// never silently approximated or narrowed — and a rejected operation leaves
// the document untouched. See
// agent-docs/evaluator-design.md §2. A public Union, Cut or Intersect wraps a valid
// but unclassifiable contact or analytic prism-arrangement refusal in a
// [BooleanError] carrying [BooleanUnsupportedContact], but an operand no
// boolean may consume (a cap-loop chamfer body whose band has a mitered
// circular wall or a reflex corner, or a tapered extrude with an inexact G1
// join, so its mesh carries no proof of the volume
// it and the body it stands for differ by, or a held-mesh operand whose
// facets where the pair meets are coarser than the pair tolerance) is a
// capability limit of that operand, refused before any facet is cut — it
// passes through as a plain ErrUnsupported, not a [BooleanError].
// errors.Is(err, ErrUnsupported) branches on both.
var ErrUnsupported = decaderr.ErrUnsupported

// ErrConsumed is returned by an operation command's Do when that command has
// already run once. Do consumes its command on every outcome — success,
// refusal and cancellation alike — so a retry builds a new command
// (agent-docs/command-api-design.md §3). The error carries the command's own
// OperationKind at stage OperationStageInput.
var ErrConsumed = decaderr.ErrConsumed

// ErrStepScope is returned when a document is running build steps ([RunSteps]) and a call breaks the step rules:
// an operation on the document made without its step's context, a step using a body another step built, a step
// consuming a body that was live before the steps began, a call that cannot name its step (a Container mutation,
// Param, Expr or ParamInt) while steps run, a step context used after its step finished, or RunSteps on a
// document already running steps. A refused call leaves the document unchanged.
var ErrStepScope = decaderr.ErrStepScope

// ErrStepIdentities is returned when a step used up its identity block ([WithStepIdentities]). The operation
// that ran out leaves the document unchanged.
var ErrStepIdentities = decaderr.ErrStepIdentities

// BooleanErrorCode is the branchable fine reason a public boolean operation
// failed, read from a [BooleanError] with errors.As. It draws the line the
// wrapped sentinel is too coarse to draw: the three codes separate a caller's
// three moves (agent-docs/api-design.md §8 / H2).
type BooleanErrorCode int

const (
	// BooleanEmpty is a NORMAL geometric outcome: the operation encloses no
	// volume — a disjoint Intersect, an all-removing Cut. The model is sound and
	// the operation asked for nothing; change the geometry or drop the call. The
	// [BooleanError] wraps [ErrBooleanFailed].
	BooleanEmpty BooleanErrorCode = iota
	// BooleanUnsupportedContact is a VALID model whose boolean geometry reaches a
	// limit: a tessellated curved-surface tangency or near-contact, a coplanar
	// face-on-face overlap, a grazing edge, an isolated-point pinch, or an
	// analytic prism-arrangement refusal wrapping [ErrUnsupported]. An Intersect
	// or a Cut whose facets leave nothing is one too, unless the bodies are proven
	// to leave nothing: they may overlap, or a skin may remain, by less than the
	// facets show, and the message states the most volume that can be. The input
	// names a real solid and the refusal is the evaluator's reach, so the
	// [BooleanError] wraps [ErrUnsupported], never [ErrDegenerate]. Choose a
	// construction that does not lean on that limit, or wait for a later evaluator.
	//
	// A co-directional, coplanar pair of analytic straight prisms takes Union's
	// analytic reduction and can build. The mesh-path construction this most
	// often costs applies to every other operation and to Union pairs outside
	// that admitted class: two bodies extruded from ONE sketch plane to one end
	// plane whose footprints OVERLAP. Their caps are coplanar by construction and
	// share positive area, which the refusal reads. Coplanar caps on their own
	// are not a contact — two such bodies standing apart in the plane share no cap
	// area, and every boolean over them runs. What replaces the tangent contact is
	// an INTERIOR overlap: no face pair coplanar, and each operand reaching into
	// the other's interior, so every contact is a transversal crossing this
	// evaluator does classify. Both operands span the same interval here, so a
	// LATERAL displacement never reaches that state — moving one body sideways
	// leaves its caps in the two planes the other's caps lie in, and the overlap
	// stands wherever the footprints still meet. The displacement has to run
	// ALONG the sweep, and the caller owns what it costs: it changes the enclosed
	// solid, with an effect that depends on the operation and geometry. That
	// displacement is necessary but insufficient when the profiles retain
	// coplanar lateral faces: identical footprints still share lateral face area
	// after their caps separate and return BooleanUnsupportedContact. The caller
	// has to change the profile or otherwise prove that no face pair is coplanar.
	// A displacement leaves a union's enclosed solid unchanged only when the
	// moved operand is wholly inside the other body both before and after the
	// displacement. Moving an operand into containment removes any former
	// protruding volume.
	BooleanUnsupportedContact
	// BooleanEvaluatorFailure is an internal invariant break: the stitched
	// boundary did not close, a split line was not found, a chain dangled. It is a
	// bug to file. The [BooleanError] wraps [ErrBooleanFailed].
	BooleanEvaluatorFailure
)

// BooleanError is the typed failure of [Union], [Cut] or [Intersect]
// (agent-docs/api-design.md §8 / H2). It names the operation, the operands as the
// operation and a branchable Code. It wraps the §12 sentinel errors.Is already branches on, so
// compatibility holds: errors.Is(err, [ErrBooleanFailed]) holds for
// [BooleanEmpty] and [BooleanEvaluatorFailure], and errors.Is(err,
// [ErrUnsupported]) for [BooleanUnsupportedContact]. errors.As(err, &be) then
// be.Code is the fine branch.
//
// A valid but unclassifiable coplanar / tangent / grazing / isolated-point
// contact, and an analytic prism-arrangement refusal wrapping
// [ErrUnsupported], are [BooleanUnsupportedContact]. [ErrDegenerate] stays
// reserved for a genuinely malformed operand and for the retryable coarse-chording
// tessellation refusal; a whole-operand tessellation-staging [ErrUnsupported]
// (a cap-loop chamfer operand whose mesh carries no occupied-volume proof, or a
// held-mesh operand whose facets where the pair meets are coarser than the
// pair tolerance) passes through plain — none of these three is a
// BooleanError.
type BooleanError struct {
	op    meshbool.OperationKind
	Code  BooleanErrorCode
	msg   string
	err   error
	shift *OperationChange
	// most is set where the facets of the operands left nothing and no proof says that the bodies do: the true result
	// holds at most this many cubic millimetres.
	most *float64
}

// Error reports the operation and the underlying human-readable reason.
func (e *BooleanError) Error() string {
	return fmt.Sprintf("decad: %s boolean: %s", e.op, e.msg)
}

// Unwrap returns the wrapped §12 sentinel so errors.Is keeps branching on it.
func (e *BooleanError) Unwrap() error { return e.err }

// MeshBoundError is Tessellate's refusal of a chord tolerance finer than the
// minimum mesh bound a faceted body holds. Every tolerance at or above Floor
// restates the same held facets, so a caller may retry at exactly Floor.
// errors.As(err, &target) with target a *MeshBoundError reads it, and
// errors.Is(err, [ErrUnsupported]) keeps holding.
type MeshBoundError = decaderr.MeshBoundError
