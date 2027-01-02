# Verification Design

How `Document.Verify` judges what decad measures: the report it returns (§1),
the caller's tolerance and the relative gate (§2), the reference every bounded
result is judged against (§3), the noise floor that keeps the gate meaningful
at zero (§4), the three rules that fall out (§5), and the statuses the verdicts
aggregate into (§6). Companion to `agent-docs/api-design.md` — the core design, which
owns `Verify`'s place in the API, the three bounded result shapes
(`Measurement`, `VecMeasurement`, `Box`), and the error vocabulary. References
of the form "core §N" are to that document.
`agent-docs/payload-verification-design.md` owns the exact cup adapter and the design of the certificate-backed
faceted algorithms that would meet this document's proof standard; its §1 "Implementation status" lists which
parts ship. For a faceted body, the shipped survey is ray sampling (`agent-docs/mesh-wall-survey-design.md`), which
proves a body too thin or undercut and never proves the absence. A faceted axis-square solid is read exactly
(`agent-docs/orthogonal-design.md`).
`agent-docs/interference-design.md` owns the non-mutating proof behind an
`Interference` row and its bounded overlap volume;
`agent-docs/clearance-design.md` owns analytic disjointness, contact, and minimum-gap
proofs. This document owns how both results affect the report.

## 1. The report

`Verify` is one non-mutating call returning a rich report — the 3D counterpart
of `sketch.Verify`, deliberately mirroring `sketch.VerificationReport` /
`WorldVerificationReport` (core §10):

```go
func (d *Document) Verify(ctx context.Context, opts ...VerifyOption) (*Report, error)

type Report struct {
    Request       VerifyRequest  // the validated effective settings this call used, including defaults
    Bodies        []*BodyReport
    Interferences []Interference // proven pairwise overlap, with the overlap VOLUME; always computed
    Clearances    []Clearance    // WithClearances(): minimum gap between disjoint pairs
    Diagnostics   []Diagnostic   // the flattened, canonical inventory: body diagnostics in body order,
                                 // then pair diagnostics in pair order, each finding once (§1.1, §6)
    SkippedPairs  []DiagnosticPair // WithSkippedPair(): the pairs left out of pair work, in pair order (§1.3)
    Touches       []Touch        // pairs proven to touch within a width, not to share no material (§1.1)
    Status        Status         // Unverified on a zero value; Verify always returns a decided status
}

func (r *Report) OnlyTouches() bool                         // every pair finding is a listed touch
func (r *Report) Passed() bool                              // Sound for the effective request; not survey coverage
func (r *Report) ForBody(body *Body) (*BodyReport, error)   // exact-identity lookup (§1.1)

type BodyReport struct {
    Body     *Body
    Status   Status         // Verify sets Sound / Suspect / Violating / Unsound — this body only

    // Validity — the held boundary's audit verdict, decided against its own
    // proven bound (§6). ValidityValid entails watertightness, manifoldness
    // and no self-intersection FOR THAT PROOF; the other outcomes establish
    // no independent per-property verdict.
    Validity ValidityResult // { Outcome ValidityOutcome; Diagnostics []Diagnostic }
    Topology HeldTopology   // { Lumps int; Voids int } — descriptive counts of the held topology

    // Boundary quantities — properties of the boundary the evaluator holds,
    // which every body has; always present:
    Area   ScalarReading // embeds Measurement, plus its own ToleranceResult
    Bounds BoundsReading // embeds Box, plus its own ToleranceResult

    // Region — the enclosed region's quantities, non-nil EXACTLY when
    // Validity.Outcome is ValidityValid AND Body.Kind() is BodySolid (§6, §9).
    // A sheet body encloses no region, so a SOUND sheet carries no Region
    // either (agent-docs/surface-design.md §9.1):
    Region *RegionReadings // { Volume ScalarReading; Centroid VectorReading }

    // The three opt-in surveys. Every successful Verify fills Wall.Outcome,
    // Undercut.Coverage and ConcaveRadius.Outcome nonzero — NotRequested for
    // an omitted survey — though this guarantee does not reach the
    // Assessment or Tolerance fields inside them (§6, §7).
    Wall          WallResult
    Undercut      UndercutResult
    ConcaveRadius ConcaveRadiusResult

    // Diagnostics is the deterministic flattening of Validity's, the core
    // readings', Wall's, Undercut's, and ConcaveRadius's own local
    // diagnostics, in that order, each finding present exactly once (§1.1).
    Diagnostics []Diagnostic
}
```

`Report`, `BodyReport` and the rows they hold are `report.ReportOf`,
`report.BodyReportOf` and their siblings instantiated with the root handles;
the type names, enums and constants here are aliases of those definitions.
`Verify` gates the options, hands the live bodies' topology nodes to
`internal/verifyrun`, which audits, surveys and proves pairs over nodes, and
lifts the node report to the handles with `report.LiftVerifyReport`.

`Status` reserves its zero value as `Unverified`. A zero `Report` or
`BodyReport` therefore carries no verification verdict, and
`(&Report{}).Passed()` is false. `Verify` explicitly initializes the
document report and every body report to `Sound` before applying worse
outcomes; a successful `Verify` never returns `Unverified`.

### 1.0 The result vocabulary

Every opt-in survey answers with the same shape: an explicit primary outcome,
naming whether the question was asked and, if so, what the evidence proved,
plus a typed reading and (where the survey states a requirement) an
`Assessment` against it.

```go
type ScalarOutcome int // Wall.Outcome, ConcaveRadius.Outcome
// NotEvaluated | NotRequested | Unavailable | Undecided | Absent | Measured

type Coverage int // Undercut.Coverage
// NotEvaluated | NotRequested | Unavailable | Undecided | Partial | Complete

type Assessment int // Wall.Assessment, Undercut.Assessment
// NotEvaluated | Met | Violated | Undecided

type ValidityOutcome int // Validity.Outcome
// NotEvaluated | Valid | Invalid | Undecided

type ToleranceState int // every reading's own Tolerance.State
// NotEvaluated | Satisfied | Exceeded | Undecided

type WallRequest struct {
    Minimum        units.Value // canonicalized to millimetres
    DraftAllowance units.Value // canonicalized to radians
}

type UndercutRequest struct {
    PullDirection r3.Vec // the exact accepted vector, unnormalized
}

type VerifyRequest struct {
    RelativeTolerance units.Value      // always present; default units.Scalar(1e-3)
    Wall              *WallRequest     // non-nil exactly when WithMinWallThickness was requested
    Undercut          *UndercutRequest // non-nil exactly when WithPullDirection was requested
    ConcaveRadius     bool
    Clearances        bool
}

type ToleranceResult struct {
    State ToleranceState
    Limit *units.Value // nil for the zero-bound short circuit and for Undecided; else rel*ref
}

type ScalarReading struct {
    Measurement            // .Value, .Exactness, .Bound read directly
    Tolerance ToleranceResult
}

type VectorReading struct {
    VecMeasurement
    Tolerance ToleranceResult
}

type BoundsReading struct {
    Box
    Tolerance ToleranceResult
}

type WallResult struct {
    Request     *WallRequest // shares the pointer VerifyRequest.Wall carries
    Outcome     ScalarOutcome
    Minimum     *ScalarReading
    Assessment  Assessment
    Diagnostics []Diagnostic // this result's own local findings
}

type UndercutResult struct {
    Request     *UndercutRequest
    Coverage    Coverage
    Faces       []*Face // every entry CONFIRMED to oppose the pull, in Faces() order; no uncertain face appears
    Assessment  Assessment
    Diagnostics []Diagnostic
}

type ConcaveRadiusResult struct {
    Outcome     ScalarOutcome // no Assessment field: Verify accepts no radius requirement
    Minimum     *ScalarReading
    Diagnostics []Diagnostic
}

type ValidityResult struct {
    Outcome     ValidityOutcome
    Diagnostics []Diagnostic // at most one: the body's single underlying validity finding
}

type HeldTopology struct {
    Lumps int
    Voids int
}

type RegionReadings struct {
    Volume   ScalarReading
    Centroid VectorReading
}
```

`Report.Request` records the validated settings a call actually used,
including defaults, even for an empty document. `WallResult.Request` and
`UndercutResult.Request` reference the SAME per-call record `Report.Request`
carries, and are nil exactly for an unrequested survey. Duplicate options
keep the current last-occurrence-wins behavior; validation still applies as
options are processed.

§6 and §7 below give each survey's outcome table in full. In outline: `Wall`
and `ConcaveRadius` share `ScalarOutcome` because both answer a whole-body
minimum over a defined feature class — `Unavailable` when the solid
prerequisite or payload blocks the survey, `Undecided` when the survey could
not certify the whole minimum or its absence, `Absent` when no feature in the
class exists, `Measured` when a certified interval encloses the actual
minimum. `Undercut` answers with `Coverage` instead, because a nonempty
`Faces` list is meaningful on its own even when coverage is only `Partial`:
every listed face is a proven opposing face regardless of whether every other
face was decided.

`Region` groups the two region quantities because they share one prerequisite:
it is non-nil exactly when `Validity.Outcome == ValidityValid` **and**
`Body.Kind() == BodySolid`. The kind conjunct is what keeps a sound sheet from
claiming a region it does not have: a sheet's boundary can be proven manifold,
oriented and free of self-intersection — which is the whole of what
`ValidityValid` asserts for it — while the body still encloses nothing
(`agent-docs/surface-design.md` §9.1). `Area` and `Bounds` are unconditional — every
returned body carries them, proven or not.

### 1.1 Diagnostics — the structured reason a report is not `Sound`

`Status` and `Passed()` say a report cannot be trusted; `Report.Diagnostics`
says **why**, in a form an agent branches on to choose its next edit. The gate is
a gate, but the north-star user (core §1) is a program that must revise a
program: a bare `Suspect` cannot tell it whether to loosen `WithTolerance`,
change geometry, avoid a staged pair, or report an evaluator limit. `Diagnostics`
is the itemized answer, alongside the survey outcomes §1.0 already carries;
the slice is **additive detail**, never a second verdict.

```go
// Diagnostic is one structured, branchable reason a body or a pair is not
// Sound. It never decides the verdict — Status is still §6's worst-wins
// aggregate — it explains it.
type Diagnostic struct {
    Code        DiagnosticCode  // the stable branch key
    Status      Status          // the rung this reason contributes: Suspect / Violating / Interfering / Unsound
    Body        *Body           // the body it concerns; nil for a pair diagnostic
    Pair        *DiagnosticPair // the pair it concerns; nil for a body diagnostic
    Survey      SurveyKind      // which optional body survey this concerns; SurveyNone for a core or pair reason
    Reading     ReadingKind     // which quantity the Observed* form carries; ReadingNone when the reason
                                // names no bounded reading. It keys which of the three Observed* fields is set.
    Observed    *Measurement    // a SCALAR reading — Area, Volume, the wall or concave-radius reading, a
                                // pair's overlap volume or gap — its own Bound and Exactness riding with
                                // it. nil unless Reading names a scalar quantity.
    ObservedVec *VecMeasurement // a VECTOR reading — a Centroid (core §5.3). nil unless Reading == ReadingCentroid.
    ObservedBox *Box            // a BOX reading — a Bounds box (§1). nil unless Reading == ReadingBounds.
    Required    *units.Value    // the threshold the reading was judged against, same Kind as the reading's own
                                // Bound or the spec's own Kind; nil when the reason states none
    At          *units.Value    // the motion parameter a VerifyMotion finding concerns (agent-docs/linkage-check-design.md Part M
                                // §4.1); nil on every diagnostic Verify emits
    Cell        *JointCell      // the joint cell a VerifyJointBox finding concerns (agent-docs/linkage-check-design.md
                                // §14.2); nil on every diagnostic Verify, VerifyMotion and VerifyLinkage emit
    Message     string          // human-readable; NEVER the branch key
}

// DiagnosticPair names the two bodies of a pair diagnostic, in the report's
// own stable pair order (interference design §2).
type DiagnosticPair struct{ A, B *Body }

// SurveyKind identifies which optional body survey a Diagnostic concerns. Its
// zero value SurveyNone means no optional body survey applies — every core
// reading and every pair diagnostic carries it — and is NOT an unevaluated
// marker: it is the permanent, correct value for those reasons. Set even when
// Reading is ReadingNone, so an unsupported wall, undercut, or concave-radius
// refusal is distinguished without inspecting Message text.
type SurveyKind int

const (
    // SurveyNone — no optional body survey applies.
    SurveyNone SurveyKind = iota
    // SurveyWall — the wall-thickness survey (WithMinWallThickness).
    SurveyWall
    // SurveyUndercut — the pull-direction survey (WithPullDirection).
    SurveyUndercut
    // SurveyConcaveRadius — the concave-radius survey (WithConcaveRadius).
    SurveyConcaveRadius
)

// ReadingKind names which measured quantity a diagnostic's Observed* form
// carries — a named-text enum with a stable String(), like every other closed
// set decad owns. It keeps the invariant #2 shapes distinct without a bare
// float: EXACTLY ONE of Diagnostic.Observed / ObservedVec / ObservedBox is
// non-nil, and this says which. A Centroid is a VecMeasurement and a Bounds a
// Box, so neither fits a *Measurement; each rides its own typed field, keyed
// here. ReadingNone means the reason names no bounded reading and all three are
// nil.
type ReadingKind int

const (
    // ReadingNone — the reason names no bounded reading; every Observed* is nil.
    ReadingNone ReadingKind = iota
    // ReadingArea — a body's Area (Observed).
    ReadingArea
    // ReadingBounds — a body's Bounds box (ObservedBox).
    ReadingBounds
    // ReadingVolume — a body's Volume (Observed).
    ReadingVolume
    // ReadingCentroid — a body's Centroid (ObservedVec).
    ReadingCentroid
    // ReadingWall — a body's Wall.Minimum (Observed).
    ReadingWall
    // ReadingMinRadius — a body's ConcaveRadius.Minimum (Observed).
    ReadingMinRadius
    // ReadingOverlapVolume — a pair's proven overlap volume (Observed).
    ReadingOverlapVolume
    // ReadingGap — a pair's proven clearance gap (Observed).
    ReadingGap
)

// DiagnosticCode is the stable, branchable reason code — a named-text enum in
// the style of decad's other closed sets: a stable String(), never the iota
// value, is the identity a caller and a log share.
type DiagnosticCode int

const (
    // DiagMeasurementBeyondTolerance — a bounded reading's Bound exceeds
    // rel*Ref (§2). Reading names the quantity and its matching Observed* form
    // carries it — Area / Volume / the wall or concave-radius reading on a
    // body ride Observed, a Centroid rides ObservedVec, a Bounds box rides
    // ObservedBox, and on a pair the overlap volume or the gap rides
    // Observed. Required is rel*Ref, the largest Bound that would have
    // passed. On a body Body is set; on a pair Pair is. Contributes Suspect.
    // A known reference that rejects the bound is this code; a nonzero bound
    // with no usable reference is DiagToleranceReferenceUnavailable instead.
    DiagMeasurementBeyondTolerance DiagnosticCode = iota
    // DiagUndecidedValidity — the held boundary is not decisive beyond its own
    // proven bound (§6): a sub-bound gap, pinch, graze, or an undecided count.
    // Reading ReadingNone. Contributes Suspect.
    DiagUndecidedValidity
    // DiagInvalidBody — the held boundary is proven not a valid solid (§6).
    // Reading ReadingNone. Contributes Unsound.
    DiagInvalidBody
    // DiagWallTooThin — the wall reading's proven interval is below the tool
    // (§6). Reading ReadingWall, Observed the wall reading; Required the tool.
    // Violating.
    DiagWallTooThin
    // DiagUndercut — a face is a proven undercut against the pull (§6).
    // Reading ReadingNone, every Observed* and Required nil: an undercut is a
    // predicate, not a scalar. Contributes Violating.
    DiagUndercut
    // DiagUndecidedWall — the wall survey is undecided: the payload's survey
    // could neither answer nor prove the wall absent, OR its proven interval
    // STRADDLES the tool (§6). In the straddle case Reading is ReadingWall with
    // Observed the wall reading and Required the tool; when the survey could not
    // answer at all Reading is ReadingNone and both are nil. Contributes Suspect.
    // A faceted body's wall survey (agent-docs/mesh-wall-survey-design.md)
    // publishes the interval from zero to an upper bound of the thinnest wall,
    // so it ends in DiagWallTooThin or in this straddle and never in a Sound
    // wall. Its pull survey likewise ends in DiagUndercut or in
    // DiagUndecidedUndercut and never in an all-clear.
    DiagUndecidedWall
    // DiagUndecidedUndercut — the pull survey could neither prove nor exclude an
    // undercut (§6). Reading ReadingNone, Observed* and Required nil. Suspect.
    DiagUndecidedUndercut
    // DiagUndecidedMinRadius — the concave-radius survey could neither measure
    // nor exclude a concave feature (§6). Reading ReadingNone, Observed* and
    // Required nil. Contributes Suspect.
    DiagUndecidedMinRadius
    // DiagInterference — a pair proven to overlap (§1). Reading
    // ReadingOverlapVolume, Observed the overlap volume; Required nil.
    // Contributes Interfering.
    DiagInterference
    // DiagUndecidedPair — a pair the disjoint/overlap PARTITION proof resolved
    // neither way (§1). Reading ReadingNone, Observed* and Required nil.
    // Contributes Suspect.
    DiagUndecidedPair
    // DiagUndecidedClearance — a pair whose partition IS proven disjoint (by box
    // or by the kernel) but whose REQUESTED WithClearances gap the kernel could
    // not prove: no Clearance row is emitted for it, and the report reads
    // Suspect. It is emitted only when WithClearances was asked, and it is
    // distinct from DiagUndecidedPair (the partition itself unresolved) and
    // the cause-specific unsupported-pair codes — here the pair is decidedly
    // apart and only the gap is unmeasured. Reading ReadingNone,
    // Observed* and Required nil. Contributes Suspect.
    DiagUndecidedClearance
    // DiagUndecidedInterference — a pair PROVEN to overlap whose overlap VOLUME
    // the evaluator cannot bound (§1): the overlap-side mirror of
    // DiagUndecidedClearance. No Interference row is emitted for it, and the
    // report reads Suspect. It is distinct from DiagUndecidedPair (the
    // disjoint/overlap partition itself unresolved) and the cause-specific
    // unsupported-pair codes — here the pair is decidedly overlapping and only
    // the overlap volume is unmeasured. Reading ReadingNone (no bounded
    // value to name, so — like DiagUndecidedClearance — it names no reading);
    // Observed and Required nil. Pair set. Contributes Suspect.
    DiagUndecidedInterference
    // DiagUnsupportedPairPayload — one named operand could not enter the
    // read-only intersection: either its mesh carries no occupied-volume
    // proof, or at the chord tolerance the check derives from the pair its
    // own tessellation refused or its held facets where the pair meets are
    // coarser than that tolerance. The message names which. Reading
    // ReadingNone. Suspect.
    DiagUnsupportedPairPayload
    // DiagUnsupportedPairContact — the pair reaches a contact or near-contact
    // the exact boolean policy cannot classify. Reading ReadingNone. Suspect.
    // Message names a shared face plane between the operands when they have
    // one, since deepening the overlap cannot resolve that cause. A document
    // with a gap tolerance retries the pair's boolean with one operand moved by
    // up to it (agent-docs/gap-tolerance-design.md §5.2), so the code is left for
    // an ExactOnly document, a contact the retry does not cover, and a shared
    // plane no shift opens.
    DiagUnsupportedPairContact
    // DiagUnsupportedPairPipeline — both operands tessellate, but later
    // boolean geometry exceeds the pipeline's reach. Reading ReadingNone.
    // Suspect.
    DiagUnsupportedPairPipeline
    // DiagUnsupportedPairSheet — a pair holding a sheet operand that the sheet
    // decision procedure could not settle (agent-docs/surface-design.md §9.3): a
    // sheet-sheet pair, since neither operand offers a closed boundary to
    // cast the other against, or a sheet-against-solid pair whose body model
    // is missing, whose candidate enumeration could not decide the boundary
    // distance, or whose witness cast failed. It fires only when the pair's
    // bounds-inflated boxes MEET: a sheet parked away from every solid is
    // decidedly apart and emits nothing, so a model that merely holds a sheet
    // still reads Sound. Reading ReadingNone, Observed* and Required nil,
    // Pair set. Suspect.
    DiagUnsupportedPairSheet
    // DiagSheetSolidCrossing — a sheet operand proven to cross a solid
    // operand's boundary, by an admitted transversal crossing between a
    // sheet face and a solid face (agent-docs/surface-design.md §9.3). A sheet
    // encloses no region, so no Interference row is emitted for it — that
    // absence is NOT a proven non-overlap here, only the fact that a sheet
    // has no overlap volume to report. Reading ReadingNone, every Observed*,
    // Required and Body nil, Pair set. Interfering.
    DiagSheetSolidCrossing
    // DiagUnsupportedSurveyPayload — an asked body survey cannot run because
    // its payload class is staged. Survey names the blocked question. Reading
    // ReadingNone, Observed* and Required nil. Body set. Contributes Suspect.
    DiagUnsupportedSurveyPayload
    // DiagSurveyPrerequisite — a requested survey needs a proven solid, and
    // this body does not supply one: its validity is invalid or undecided, OR
    // it is a sheet body asking a wall or concave-radius question, neither of
    // which has any material on a sheet to be about (agent-docs/surface-design.md
    // §9.1). An undercut question is not blocked this way on a proven-valid
    // surface-extruded prism sheet, which answers it over the sheet's own
    // positive side; every other sheet family reads DiagUnsupportedSurveyPayload
    // for it instead. Survey names the blocked question. Reading ReadingNone.
    // Contributes Suspect.
    DiagSurveyPrerequisite
    // DiagToleranceReferenceUnavailable — a nonzero-bound reading has no
    // usable tolerance reference, so the gate could not judge it. Reading
    // names the quantity; Required nil. Contributes Suspect.
    DiagToleranceReferenceUnavailable
    // DiagMotion* and DiagJointBoxBudgetExhausted follow (agent-docs/linkage-check-design.md).
    // DiagUnprovenConnection — a faceted solid meets itself along an edge or at
    // a point once vertices closer than their position bounds are read as one,
    // or a turned solid meets itself at a point of its axis.
    // Reading ReadingNone. Contributes Suspect.
    DiagUnprovenConnection
    // DiagSharpInnerCorner — the body is a shell with a sharp inner corner where
    // the true wall is rounded, or was built from one
    // (agent-docs/orthogonal-design.md O14). Reading ReadingNone. Contributes Suspect.
    DiagSharpInnerCorner
    // DiagTouchWithinWidth — the pair touches within the width of its Touches
    // row. Reading ReadingNone. Contributes Suspect.
    DiagTouchWithinWidth
    // DiagSharpOuterCorner — the body is an outward or centered shell with a
    // sharp outer corner where the true wall is rounded, or was built from one
    // (agent-docs/modify-design.md §8). Reading ReadingNone. Contributes Suspect.
    DiagSharpOuterCorner
)
```

**All three enums pin their stable `String()` tokens**, in the lower-snake style of
the query predicates: the token,
never the iota value, is the identity a caller branches on and a log prints.

`SurveyKind.String()`:

- `SurveyNone` → `"none"`
- `SurveyWall` → `"wall"`
- `SurveyUndercut` → `"undercut"`
- `SurveyConcaveRadius` → `"concave_radius"`

The zero value is `SurveyNone`, so it renders `"none"`; an out-of-range value
renders `"survey_kind(<n>)"` with `<n>` the integer, never a panic.

`ReadingKind.String()`:

- `ReadingNone` → `"none"`
- `ReadingArea` → `"area"`
- `ReadingBounds` → `"bounds"`
- `ReadingVolume` → `"volume"`
- `ReadingCentroid` → `"centroid"`
- `ReadingWall` → `"wall"`
- `ReadingMinRadius` → `"min_radius"`
- `ReadingOverlapVolume` → `"overlap_volume"`
- `ReadingGap` → `"gap"`

The zero value is `ReadingNone`, so it renders `"none"`; an out-of-range value
renders `"reading(<n>)"` with `<n>` the integer, never a panic.

`DiagnosticCode.String()`:

- `DiagMeasurementBeyondTolerance` → `"measurement_beyond_tolerance"`
- `DiagUndecidedValidity` → `"undecided_validity"`
- `DiagInvalidBody` → `"invalid_body"`
- `DiagWallTooThin` → `"wall_too_thin"`
- `DiagUndercut` → `"undercut"`
- `DiagUndecidedWall` → `"undecided_wall"`
- `DiagUndecidedUndercut` → `"undecided_undercut"`
- `DiagUndecidedMinRadius` → `"undecided_min_radius"`
- `DiagInterference` → `"interference"`
- `DiagUndecidedPair` → `"undecided_pair"`
- `DiagUnsupportedPairPayload` → `"unsupported_pair_payload"`
- `DiagUnsupportedPairContact` → `"unsupported_pair_contact"`
- `DiagUnsupportedPairPipeline` → `"unsupported_pair_pipeline"`
- `DiagUnsupportedPairSheet` → `"unsupported_pair_sheet"`
- `DiagSheetSolidCrossing` → `"sheet_solid_crossing"`
- `DiagUndecidedClearance` → `"undecided_clearance"`
- `DiagUndecidedInterference` → `"undecided_interference"`
- `DiagUnsupportedSurveyPayload` → `"unsupported_survey_payload"`
- `DiagSurveyPrerequisite` → `"survey_prerequisite"`
- `DiagToleranceReferenceUnavailable` → `"tolerance_reference_unavailable"`
- `DiagUnprovenConnection` → `"unproven_connection"`
- `DiagTouchWithinWidth` → `"touch_within_width"`

The zero value is `DiagMeasurementBeyondTolerance`, so it renders
`"measurement_beyond_tolerance"`; an out-of-range value renders
`"diagnostic(<n>)"` with `<n>` the integer, never a panic.

**The slice is complete, and completeness is the contract.**
For every report returned by `Verify`, `Report.Diagnostics` is empty
**exactly** when `Report.Status == Sound`, and `Report.Status` is the worst
`Diagnostic.Status` in the slice (`Sound` when it is empty). The reserved
zero-value `Unverified` report is not a verification result. Every rung the
aggregate reaches has at least one diagnostic that reached it — the slice is
§6's aggregate, itemized and proven, never a summary that can drift from it.
Aggregation itself is unchanged: worst wins, over the bodies and the pairs,
exactly as §6 states it. A body beyond tolerance on two readings emits two
`DiagMeasurementBeyondTolerance`, one per reading, each with its own `Reading`
and the matching `Observed*` form; a proven-invalid body emits one
`DiagInvalidBody` and no region-quantity diagnostics, because §1 gives it no
region quantity to gate.

**Each body's own contribution to the slice is itself ordered and complete.**
Within `Report.Diagnostics`, one body's reasons stay together and appear in a
fixed order: its validity finding first, then its `DiagUnprovenConnection`, then its boundary/region reading
findings (`Area`, `Bounds`, `Volume`, `Centroid`), then its wall findings,
then its undercut findings, then its concave-radius findings — each finding
appearing exactly once even though a survey's own violation and its
incomplete-survey finding can both be present. That per-body segment is empty
**exactly** when the body's own `Status == Sound`, the same completeness
`Report.Diagnostics` holds as a whole. Bodies appear in `Document.Bodies()`
order, and the pair diagnostics that follow every body's segment keep their
own stable pair order (§1, interference design §2).

For a staged pair cause, the slice carries only the cause-specific entry.

**A join no wider than the vertex bounds is not proven.** The gap-tolerance
shift (`agent-docs/gap-tolerance-design.md` §5.2) joins two bodies that touch
along an edge or at a corner into one closed mesh whose join is thinner than its
own vertex bounds. For a proven-valid faceted solid, `Verify` reads every two
vertices no farther apart than the sum of their bounds as one point
(`boundaryaudit.MeshPinched`). An edge then held by more than two facets, or a
point whose facets form more than one fan, is `DiagUnprovenConnection`. The body
reads `Suspect`, and the diagnostic leaves its validity as it is. A body whose
validity is undecided for an unproven corner
(`agent-docs/faceted-vertex-bounds-design.md` §3.2.1), as such a thin join's
usually is, gets the same reading. The reading only withholds `Sound`: it
never proves a body invalid or a join sound, and no operation runs it.
A turned solid pinched at a point of its axis
(`revolveplan.Payload.PinchedOnAxis`, `agent-docs/evaluator-design.md` §6), such
as a round bar less a ball that touches its end face, gets the same diagnostic
from its record.

Every shipped payload class forms its tolerance reference, so `Suspect` from
`DiagToleranceReferenceUnavailable` — a reading with no usable reference,
distinct from `DiagMeasurementBeyondTolerance`'s known reference rejecting the
bound — never fires on a shipped path today: an analytic reading carries a
zero `Bound` and short-circuits the gate before
any reference is consulted (`internal/verifyrun/tolerance.go`'s `scalarToleranceRef` and
`boundedToleranceRef`), and a faceted body
always forms a usable reference — its `payload.Diameter` is guaranteed at build
(`internal/facetedrecord/assemble.go`'s `AssembleBody`) and an edge length is
a finite chord sum (`internal/facetedtopology/build.go`'s chain walk). For the other shipped payloads `pairkernel.BodyGateDiameter`
(`internal/clearance/pairkernel/gate.go`, using `internal/gatediameter/`) forms a body diameter too. A `revolvePayload`, or an
analytic-walled `prismPayload` with no section displacement, is a payload the
clearance kernel's exact carrier model covers
(`newBodyGeomBudget`/`internal/clearance/pairkernel/geom.go`), and reads its diameter from
stations on its walls. A free-form wall gives `diameter.SectionStations` the two ends and the exact parameter middle
of every converted Bézier span, so a `revolvePayload` with a spline in its meridian forms a reference as well. A free-form-walled `prismPayload` has no arm there at
all, whatever its axial displacements — a `NURBSSurface` side face is not a
boundary the clearance kernel's exact carrier model can build a certificate
over — and reads its diameter through the arm below when that arm can publish
one, holding no reference at all when it withholds.

**Every point a reading takes carries a proven gap from a point of the
body, and the reading is shrunk by the widest one.** The witnesses the
clearance model places on its carriers (`CFace.Wit`) are float samples with
no stated gap: a 3×7×5 box turned and placed about 10⁶ mm from the origin
reads about 5·10⁻¹¹ mm above its own diameter over them, because every lift
rounds at that magnitude. No gate reading reads them. Each
point the readings below take is a point the record denotes, held within a
gap a proof states: the frame and placement rounding of its lift, its
recorded coordinate's own bound, and the payload's section and level
displacements. Two points each within `g` of body points are at most `2g`
farther apart than those body points, so subtracting `2g` from the held
maximum, rounded toward zero (`diameter.LowerForDisplacement`), leaves a
certified LOWER bound on the denoted body's diameter.

**A `prismPayload` reads station witnesses along its walls.** The carrier
model gives a circular wall only two witnesses, the mid-angle point at
mid-height and `th0` at `z0`; with the arc's end vertex that is three
angles. An arc closed by its chord is worst at a 240° sweep, where those
three angles sit `2R·sin(120°)` apart against the wall's own diameter `2R`,
a factor of `2/√3`. `diameter.PrismStationWitnesses` (`internal/diameter/prism.go`) places points
on every wall of the outer loop at both `z0` and `z1`: each line wall's two walk ends, and on
each circular wall the points at evenly spaced fractions of its recorded
parameter range, at most 15° apart, plus the points opposite its start and
its end when it sweeps past 180°. Each station is a point the record denotes,
held within the gap `boundarywalk.CircularPointBound` proves (or a line end's
own walk-end bound), and `prismrecord.Payload.PointBound` carries that gap through the frame
and placement and adds the lift's own rounding. `diameter.PrismGateDiameter` reads
the stations alone and shrinks their maximum by the widest such gap plus
`AxialDelta`, since each held level sits within `AxialDelta` of the level it
denotes. The stations never join `CFace.Wit`, which the clearance search
reads. A wall that sweeps past 180° reads its own diameter up to rounding and
that allowance, and every point of a wall of radius `R` lies within
`2R·sin(3.75°)` of a station, so a farthest pair between two walls is missed
by at most that much at each end. A hole lies inside the outer loop, so its
walls hold no end of a farthest pair and are not read. A solid brep skips a
circular wall with its material outside the circle for the same reason
(`gatediameter.concaveWall`).

**Every `revolvePayload` reads its meridian stations swept to two or three
angles**, solid or sheet, with or without a section displacement. Two points on circles of radii `r1` and `r2` about the axis, `dz`
apart along it, sit `√(dz² + r1² + r2² − 2·r1·r2·cos Δφ)` apart, which grows
with the angle `Δφ` between them up to half a turn. The farthest pair
therefore sits at the widest angle apart the sweep allows, up to half a turn.
`revolveGateDiameter` sweeps every meridian station (the same stations a
prism section takes) to both sweep ends and, where it is proven inside the
denoted sweep, to the angle half a turn past the start. That angle denotes a
whole number of quarter turns exactly when the start does, and otherwise its
own held angle. `revolvemesh.RevolveLift.SweptPointGap` compares each held
point exactly against the point it denotes: the recorded station, widened by
its own gap and `sectionDelta`, rotated about the recorded axis to the
denoted angle and lifted through the frame and placement. The maximum is
shrunk by the widest gap. A sheet's stations lie on its walls, and a line
wall's two ends are the only stations it gives, so a meridian line on the
axis adds only its ends. An end that states no angle (a `ToFaceAngular`
stop) withholds the diameter.

**A draft body reads both caps' stations.** `draftGateDiameter` reads the
stations on the near section at the near level and on the payload's own
recorded far section at the far level; both are the boundaries of the body's
caps. A far station also carries `farDelta`, the far contour's displacement
from the one the sweep and taper denote. A 3° taper on a disc of radius 5
swept 8 mm reads its antipodal rims, where its vertices alone read the seam.

**A chain `Extrude` sheet and a `brepPayload` read wall stations too.** A
chain sheet's vertices sit only at its segments' ends, so an open 240° arc
would read its chord, `√3·R`, against its own diameter `2R`.
`chainGatePoints` adds the stations along the chains at both levels, read
off the payload's prism view; a chain the stations cannot read (a free-form
segment) keeps its vertices alone. `brepGatePoints` reads every vertex with
its published bound and the stations on every face's prism view: a swept
face is its wall over the whole of its two levels, its side splits adding
vertices and removing nothing, and a planar face's view holds its region at
its one level. A face whose stations cannot be read adds none.

**The pair's `D` reads both bodies' points together.** `pairkernel.PairGateDiameter`
(`internal/clearance/pairkernel/gate.go`) joins the point sets each body proves lie on it
(`bodyGatePoints` there and `internal/gatediameter/body_gate_points.go`:
the points its own gate arm reads, or its vertices with
their published bounds; a coil reads every held station vertex, each within
its station rounding of a point of its true helix edge) and reads the largest distance among them, pairs
across the two bodies included, shrunk by twice the larger gap. The
clearance kernel's pair reading (`pairKernel.pairDiameter`), `Verify`'s
interference row (`internal/verifyrun/pairs.go`), the motion run's collision gate
(`motionRun.collisionBeyond`) and the exact planar arm (`planarPairVerdict`)
all read it. The reading itself never reads the carriers' witnesses
(`CFace.Wit`). Two unit cylinders 1 mm tall, their axes 10 mm apart along
`(0.6, 0.8)`, are `√145` across between wall points no carrier witness
samples; the stations reach within 7.5° of each.

Within one `Verify`, `VerifyMotion`, `VerifyLinkage` or `VerifyJointBox` call, a
body's points are read once. The clearance kernel reads them through the call's
`pairkernel.Cache` (`Cache.gatePoints`), which keeps the reading in the
body's own cache entry, so the reading is dropped with the entry. The cache
also owns a `diameter.StationMemo`, which keeps a prism's section stations by
the float bits of its line, circle and arc loops, so the placed copies of one
profile share them. Both live for one call. Each checks the call's context
(`budget.Err()`) at two points: before it returns a stored reading, and after
it takes its lock, before it stores a new reading or returns the reading a
concurrent call stored first. The budget polls the context only every 256
steps, so a short reading can finish under a cancelled context; these checks
make a cancelled call neither store nor return a reading. A cancel that
arrives after the last check can still race with the call, as it can for any
reading. Every reading returned equals a fresh one bit for bit.

**Every arm publishes through one witness-maximum reader, and that reader
rounds toward zero.** `diameter.PointsWithBudget`
(`internal/diameter/points.go`) is the single
site each arm below — the exact carrier model, the `loftPayload` arm, the
free-form arm, `fallbackGateDiameter`, and the cached `payload.Diameter` a
faceted build stores — hands its witness set to, and what it publishes is the
winning pair's distance computed over exact rationals and rounded toward zero,
never the float scan's own norm. The scan selects the pair; it does not state
the value. That split is what makes "certified LOWER bound" true of the number
a caller sees rather than only of the witness set behind it: a float
`Sub`/`Len` rounds outward as easily as inward — a 6×6×7 box's corner pair
reads `11.000000000000002` against an exact `√121 = 11` — and a reading one ulp
ABOVE the body's own diameter loosens the gate in exactly the direction §3
forbids. The charge cannot be carried as an outward allowance either, because
this reading is one number and not an interval, so it lands inside the value.
Whichever pair the scan picks, the published number is a real pair distance
rounded down and so is at or below the exact maximum; a near-tie the float
rounding mis-orders costs tightness, never soundness.

**A `prismPayload` whose own `sectionDelta` is nonzero**
(`agent-docs/prism-boolean-design.md` §7's re-expressed or cut section, e.g. the
analytic `Union` of a placed prism pair, or of any pair whose merge cut a wall)
reaches neither model: the clearance kernel's carrier model refuses it
(`internal/clearance/pairkernel/geom.go`), because a certificate has to be an
exact statement about a boundary and that payload holds its own only within
`sectionDelta`. A diameter is not a certificate, so `gatewitness.Prism`
(`internal/gatewitness/prism.go`) gives it the third arm of
`fallbackGateDiameter`: the body's OWN recorded
section, read through the same station witnesses every other prism is read
through. §7 proves each recorded boundary point sits within `sectionDelta` of
the section the payload denotes, and each recorded level within `AxialDelta` of
the level it denotes; the two are perpendicular — one moves a coordinate IN the
plane, the other moves a level ALONG the normal — so their sum, plus a
station's own gap, bounds how far a held station sits from the body point
below it, and the station maximum minus twice that sum is again a certified
LOWER bound. This arm is not a containing
shape and does not need to be: the recorded section may sit either side of the
denoted one, and only the subtraction decides the direction the reference errs
in. `verify_diagnostics_test.go` pins the recovered reference against the
fixture's own true diameter.

**A free-form-walled `prismPayload`, reachable through `Extrude` since
`agent-docs/spline-design.md` §10 P4b, misses the exact carrier model for the same
structural reason, and gets an arm of its own to try rather than an automatic
reference-less `Suspect`.** That model has no arm for a `NURBSSurface`
side face any more than it has one for the `sectionDelta` case, and
`gatewitness.Prism`'s own displaced-section arm answers only for a section a
displacement separates from its denotation, not for a wall shape the reader
cannot sample. What this arm reports is a certified LOWER bound on the body's own diameter: the maximum
distance over a finite set of points KNOWN TO LIE ON the body — every
analytic section vertex at both cap heights, and every free-form span's own
two endpoints at both cap heights. A Bézier interpolates its ends exactly, so
each span endpoint is a point of the recorded curve itself
(`agent-docs/spline-design.md` §6.2), and every point in the set is a real point of
the body's own boundary. Each held witness sits within its own proven gap of
that point: its recorded coordinate's or conversion's bound, carried through
the frame and placement by `prismrecord.Payload.PointBound` together with the lift's own
rounding. The maximum is shrunk by twice the widest gap, and the shared
reader publishes it rounded toward zero, so the reading can only UNDERSTATE
the body's true diameter and never overstate it — the same construction
`pairkernel.BodyGateDiameter` already runs over a `loftPayload`'s own held vertex set
(`internal/gatediameter/body_gate.go`), differing only in what the published displacement values earn
(loft §12). A `LineSeg`-only loft whose published `delta == 0` has a
polyhedral boundary, so its vertex maximum IS the true diameter. A chorded
loft whose published `sectionDelta > 0` and `stationRound == 0` earns only a
lower bound: its witnesses lie on the recorded boundary, but a curved wall's
farthest pair can sit between sampled points. Wherever the published
`delta > 0`, the loft arm first shrinks the reading by `2*delta`, because
either witness can sit outward of the body by `delta`. These conditions read
the published values, never whether placement occurred.

**Publishing is conditional, and withholding is the only alternative.** This
arm yields a diameter only when its own witness conversion and the shared
reader both succeed. On any other path it withholds one outright — it never
substitutes a weaker reference, and it never rounds a partial witness set into
an answer. A withheld diameter is not rescued below either: `gatewitness.Prism`
has no arm for a `prismPayload` whose own `sectionDelta` is zero, so the body
ends with no tolerance reference at all and its bounded readings read
`Suspect`. That is the sound direction to fail in — an absent reference
tightens nothing and admits nothing — but it is a real outcome, not one this
arm's existence rules out. `diameter.PrismFreeformSection`'s own doc comment
(`internal/diameter/prism.go`) owns the complete list of the paths it withholds on; it is
deliberately not restated here.

Those span endpoints are read off `agent-docs/spline-design.md` §5.1's own
exact-rational Bézier conversion, for every Tier A kind alike. A
`FitSplineSeg` is why that has to be said: it records no control points at
all — only the points sketch's interpolant passes through — its converted
chain's own ends are not always the raw recorded `Fit` points (§5.1.2's dedup
keeps `Points`, and a chain that misses its record's natural end is
`ErrDegenerate`, R17), and the curve does not stay inside the recorded fit
points' hull in any case (`agent-docs/spline-design.md` §6.5).

Understating is the one direction this arm is free to err in, and it is the
direction §4's own floor already errs in — a floor too low can only demand
more of an answer, never admit one — and the one the circular-wall witness
reading below errs in too: an understated `D` tightens `Ref` and can turn a
passing reading into a false `Suspect`, never a false `Sound`. Overstating is
the direction that costs correctness, which is why this arm reads points ON
the body rather than the diameter of some shape built to CONTAIN it. `D`
feeds `δ = ε × D` (§4) and every `Ref` built on it, so an overstated `D`
loosens the gate, and a reading whose `Bound` the body's own diameter would
have read `Suspect` reads `Sound` instead. That the `Bound` is proven
independently of `D` does not rescue it: proving the error is at most `Bound`
says nothing about whether that error meets `rel ×` the body's OWN diameter,
which is the whole content of the gate. A convex hull of a section's control
points is exactly the shape to avoid here: it contains the curve, so it
bounds `D` from ABOVE, and §3 fixes `D` as that body's OWN diameter — the
distance between its two farthest points — so reading a containing shape's
diameter instead does not widen a bound, it rewrites the public tolerance
semantics §3 and §5 state.

A `cupPayload` or `capBlendPayload` reduces to a modify op applied to a
straight-prism receiver section, which the kernel's exact model does not
cover, so `fallbackGateDiameter` reads stations off witness prisms built from
the receiver's section. The two payloads read different geometry. The
receiver's own section is its own denotation, because every modify op refuses
a receiver carrying a section displacement (`fillet.go`'s
`prismrecord.Payload.RequireExactSection`), so a cap blend's and an inward cup's witnesses carry
only an axial displacement. An outward cup's outer region is the offset one,
recorded within the cup's offset displacement of the region it denotes
(`agent-docs/modify-design.md` §9), so its witnesses carry that displacement beside
the axial one.

`cupPayload` reads `pl.Outer`, the cup's own outer region — the receiver's
unmodified section for an INWARD shell, but the wider OFFSET (expanded) region
for an OUTWARD one, since an outward shell adds material and `cupwall.ViewFor`
(`internal/cupwall/payload.go`) always assigns the wider of the two profiles to `Outer`
regardless of sense. Its outer walls run the cup's full height, so every
station on them is a point of the body.

`capBlendPayload` reads one witness prism per loop of the receiver's section
(`capblend.WitnessPrisms`), over the interval that loop's wall runs on the
body. A chamfer band cuts its loop's wall back from the cap level to the side
level, the cap level moved `ds` into the material, so the receiver's walls at
a chamfered cap level are not points of the body: a 10 mm cube chamfered 2 mm
around its end cap is `√264` across, while the receiver's corners at the cap
read `√300`. A loop chamfered on a cap is read from that cap's side level, the
float sum the build places the band's side level at, and an unchamfered loop
over the whole interval. `capBlendPayload.AxialDelta` bounds how far each of
those levels sits from the one it denotes. `capBlendGatePoints` joins those
stations with the stations on every whole cap circle (the cap contour a
cornerless closed circle offsets into, held at its centre and offset radius
within the band's contour displacement) and with the body's vertices, which
hold every cap contour corner. A disc of radius 5 extruded 20 mm and
chamfered 2 mm around both caps is `√436` across, between its two cap
circles. A cap contour arc a corner trims carries stations too
(`capArcRim`): they lie on the arc the cap face records, from one held cap
vertex to the other about the wall's centre, and each is charged its gap
from that arc, the recorded radius's distance from every radius the band
denotes, and `(π/2)·δ/r` times the radius for the window ends, where `δ` is
the contour displacement each held vertex sits within of its corner foot and
`r` the least radius either sits at. The same circle cut by the chord
`x = 4` and chamfered the same way is `√436` across between its two trimmed
cap arcs, which its corners alone read as `√420`. A reflex corner's
connector arc is read at its ends alone.

A round hole adds neither its wall nor its mouths where the outer loop is unchamfered and the hole's widest circle
lies inside the convex hull of the outer loop's stations by a margin (`gatediameter.capOutline`), which grows with the
body's distance from the origin. Each point of the hole then lies inside the convex hull of points that are read, and
no such point is an end of the farthest pair. The greatest held distance stays the same, and the published value can
only grow, by a smaller allowance. A hole that meets the outline is part of the outer loop, and one that reaches past
a chord between two stations is read as before.

What `gatediameter.FallbackGateDiameter` (`internal/gatediameter/body_gate.go`)
reports is `diameter.PrismGateDiameter`'s reading over
those witness prisms. A station is a point of the body only when the witness
prism's walls run the full height between its two levels on the body, which
holds for every witness prism above, a stacked prism's outer runs, a
displaced section and a sweep's witness prism (the straight prism itself, or
the start section at one level). The maximum is shrunk by twice the witness
prisms' displacement plus the widest station gap. The reading can still
understate the true diameter where a farthest pair falls between stations,
which stays inside the one direction this gate is free to err in (§3's own
rule: an understated `D` tightens `Ref` and can turn a passing reading into a
false `Suspect`; an overstated one only loosens the gate) — never a false
`Sound`.

Every tolerance-gate `Suspect` is therefore a genuine `bound > rel*Ref`,
already carried by `DiagMeasurementBeyondTolerance`, so the "empty
**exactly** when `Sound`" completeness holds.

**The undecided pair is now RECORDED.** Where §6 folds a pair the evaluator
could not decide into the report's `Suspect` rung, a `DiagUndecidedPair` or
one of `DiagUnsupportedPairPayload`, `DiagUnsupportedPairSheet`,
`DiagUnsupportedPairContact`, or
`DiagUnsupportedPairPipeline` naming the exact staged cause is emitted — that
one cause-specific entry alone —
a pair proven apart whose asked gap the kernel could not measure emits a
`DiagUndecidedClearance` instead, and a pair proven to overlap whose overlap
volume the evaluator could not bound emits a `DiagUndecidedInterference` —
`Reading` `ReadingNone`,
`Observed` and `Required` nil, `Pair` set, status `Suspect` (§1). The pair
that a local boolean once collapsed and dropped —
undecided, so no `Interference` and no `Clearance` row — now names itself, so an
agent sees which two bodies it could not separate rather than only that some pair
failed. Core §4
rejects `volume == 0` meaning both "empty" and "not a solid", and core §6 makes
`Body.Volume()` `(Measurement, error)` for exactly that reason; a struct field
has no error to return, so the report says it with presence, in the shape the
opt-in fields already use. A zero `Measurement` could not say it: its
`Exactness` is `Exact` and its `Bound` zero, so it reads as an exactly-zero
volume — the sentinel core §4 rejects, reintroduced one level up. The line
between the two groups is what a quantity is a property of. `Area` and `Bounds`
are properties of the body's **boundary** — the faces and points the evaluator
holds — and every body in the document has one, broken skin or not, so both are
unconditional. `Volume` and `Centroid` are properties of the **enclosed
region**, and a body that is not a valid solid encloses none: there is no
honest `Measurement` to put there. Both are therefore non-nil exactly when the
body is a **proven** solid — validity proven the §6 way, on the held boundary
beyond its own proven bound. A body proven invalid is `Unsound`; one whose
validity is undecided is `Suspect`; and neither carries a region quantity,
because neither has a region the report can vouch for. The opt-in quantities
are region quantities too — a wall, an undercut and an endmill's reach are
features of a solid — so each is computed only when its option asks for it
**and** the body is a proven solid, and is nil otherwise.

Two legs — the option asked, the body a proven solid — are the whole rule
exactly when the quantity's existence is already the precondition's: a
boundary always has an area and a box, and a region always has a volume and a
centroid. The three opt-in surveys carry a further question — how completely
was it answered, and what did it find? — as an explicit outcome rather than
folding it into presence or absence of a value (§6, §7). `Undercut.Coverage`
states how completely face membership against the pull was decided:
`CoverageComplete` when every face was decided, `CoveragePartial` when some
confirmed opposing faces exist alongside undecided membership elsewhere, and
`CoverageUndecided` when the producer confirms neither a complete list nor any
opposing face. `Undercut.Faces` lists every face the producer has **proven**
to oppose the pull, in `Faces()` order; a face never appears there on
suspicion, so a nonempty `Faces` is trustworthy even under `CoveragePartial`.
Only `CoverageComplete` with an empty `Faces` proves the pull clears every
face; `CoverageUndecided`'s empty `Faces` proves nothing.

`Wall` and `ConcaveRadius` each measure a feature a valid solid may simply not
have, and share `ScalarOutcome` (§6) for the same reason `Undercut` needs its
own `Coverage`: presence and completeness are different questions. A wall is
material between **opposing skins** — two boundary patches facing each other
across it, within the draft allowance (§6), read by the ball that spans them,
skin to skin — and a body that is all edge — a tetrahedron, whose skins
everywhere meet at the body's own 70.5° dihedral, past any allowance short of
it (§6), and nowhere oppose — has no wall at all, not a thick one. A concave
radius is a feature an all-convex body — a plain block — does not have.
`ScalarAbsent` is that proven absence; `ScalarMeasured` is a certified
interval enclosing the actual whole-body minimum, and it carries the interval
even at a genuine `Exact` zero — a knife edge or cusp pinches a real wall to
zero while the body stays a proven solid (§6 decides it thin against any real
tool), so zero is a value `ScalarMeasured` itself reaches, never the trigger
for `ScalarAbsent`. `ScalarUnavailable` marks a solid prerequisite failure or
an unimplemented survey on this payload; `ScalarUndecided` marks an attempted
but inconclusive proof. **A sheet body is a solid prerequisite failure by
category**, so every requested survey on one reads `ScalarUnavailable`, or
`CoverageUnavailable` for the undercut, with `DiagSurveyPrerequisite`: each
of the three asks about material and a sheet has none
(`agent-docs/surface-design.md` §9.1). `ScalarNotRequested` is the outcome an omitted option
leaves behind — every successful `Verify` call fills `Wall.Outcome` and
`ConcaveRadius.Outcome` with one of these five nonzero values, never the
reserved zero `ScalarNotEvaluated` (§4). Which options were passed is the
caller's own knowledge, `Validity` carries the body's own proof — proven,
refuted or undecided (§6) — and `Status` carries the survey outcome §6 lets no
evaluator silently fail, as `Suspect`; inside a `Sound` report what remains is
the determination, and a report that is not `Sound` is not one to read answers
out of (§6).

`Interference` and `Clearance` are the pairwise result types of core §6.2: each
names its two bodies and carries its quantity as a `Measurement`, so each
reports its own exactness like everything else. Their preconditions are carried
the same way a body's are — in **existence**, never in a fabricated value: an
`Interference` exists only for a pair **proven** to overlap, a `Clearance`
only for a pair proven disjoint, so `Interference.Volume` is always a real
overlap's volume and `Clearance.Gap` always a real gap. A touching pair's zero `Gap` is a
**measured** zero, not the sentinel core §4 rejects: the sentinel is a zero
standing in for *there is no such quantity*, and a `Clearance`'s existence has
already said there is one — two disjoint interiors have a minimum distance,
and for a touching pair it is genuinely zero, gated at the noise floor like
every near-zero answer (§5): an `Approximate` zero must earn trust with a
vanishingly tight bound, an `Exact` zero passes on its own terms. Pairs are
drawn from the document's **proven solids** only, so a pair holding a sheet
body sits outside the partition altogether; silence there would read as safety,
so such a pair is reported rather than skipped — where the two
bounds-inflated boxes MEET it emits `DiagUnsupportedPairSheet` and no row, and
where they are apart it emits nothing (`agent-docs/surface-design.md` §9.3). The partition is a statement
about interiors — a pair either shares volume or has a gap between disjoint
interiors — and it is answered to proof like everything else: a pair the
evaluator can prove neither way joins neither list and makes the report
`Suspect` (§6). A body that is not a proven solid has no interior the report
can vouch for; it joins no pair, and nothing is lost by that: proven invalid,
it has already made the report `Unsound`, which outranks anything a pair could
add, and undecided, it has already made the report `Suspect` — so its missing
pairs are never a silence a `Sound` report rests on (§6). Of the two lists,
`Interferences` is always computed — the `Interfering` rung of §6 reads it, so
the report could not aggregate honestly without it — and `Clearances` is
computed when `WithClearances()` (§2) asks for it.

How that partition is proved is specified once in
`agent-docs/interference-design.md`: pairs have four internal outcomes — disjoint,
touching, overlapping, undecided — and `Verify` may settle one through any proof
path that document specifies: the analytic clearance kernel, its exact planar
arm for a mitred sweep or a faceted result, a strict full-containment or
analytic equality certificate, the read-only analytic intersection dispatch,
or the read-only mesh intersection.
`Verify` NEVER calls the consuming public `Intersect`; report construction does
not advance provenance, retire an operand, or register a transient body.

**A touch within a width.** A pair that every route leaves open can still be bounded: every point inside both
bodies is within `w` of each body's boundary, and the two boundaries come within `w` of each other. Where `w` is
proven and is at most `1e-9` of the pair diameter, `Verify` lists the pair in `Report.Touches` and gives it
`DiagTouchWithinWidth` in place of its unsupported or undecided diagnostic. The report stays `Suspect`, because
the pair is not proven to share no material; `Report.OnlyTouches` tells a caller whether such touches are all that
is open between bodies. With clearances the pair also gets a `Clearances` row of gap 0 with bound `w`. A pair that
another route decides is untouched.

With `dA` and `dB` the two bodies' whole displacements and `k` a bound on both depths of the held overlap that the
held boundaries also come within, `w = max(2dA, 2dB, k + dA + dB)`, rounded up. Each body must satisfy, with its own
`d`: a point in exactly one of the held and the true body is within `d` of the held boundary, and each held boundary
point has a true boundary point within `d`. Exact shapes under a proven displacement do; a mesh bound does not.

**Turned pairs** (`internal/turnedtouch`). One body is a full solid of revolution with straight meridian edges,
whose cut by a tool near the axis is filled back; the other is one round wire revolved about the same line through
any angle. Both have one placement. In the meridian half-plane, let `c` and `r` be the wire's disc and `a` the
distance from `c` to an edge's line. `c` is outside the solid, and each edge within `r` of `c` holds the foot of `c`
and keeps both ends at least `r` from it. The part of the disc on `c`'s side of all those lines is convex and meets
no boundary, so every shared point lies past one of them, within `r - a <= (r^2 - a^2)/r` of both boundaries. The
largest such figure is `k`. All of it is exact. The point where the boundaries meet must lie farther from the axis
than the cut tool reaches.

The solid may also be such a Revolve after a chain of Cuts, each the producer that history records for the next body,
with no warning that moves geometry. The true body is then a subset of the true Revolve, so the depth bound holds for
it, and no mesh of it is read. Each tool is a prism with straight edges; its corners, with their stated bounds, bound
how far from the axis it reaches. The meeting point must lie beyond that. Any other step, a move among them, declines.

**Prism caps** (`internal/pointquery.PrismCapTouchWidth`). Two undisplaced circular-profile prism records with
parallel cap planes can touch across independent placements. The exact prism maps give the projection intervals
of both entire solids along the common cap normal. The normal displacement between the facing caps bounds the
depth of any overlap, since either solid can be left by crossing its facing support plane. The exact inverse maps
must also place a pair of points separated by that displacement inside both finite cap profiles, outside every
hole. The same displacement then bounds the gap between the boundaries. The common diameter limit still applies.

**Coaxial bores** (`internal/pointquery.CoaxialTouchWidth`). A shaft posed by a rounded angle shares a bore's axis
only within rounding, so no exact separator applies. The bore is an undisplaced prism with a circular hole of radius
`r`, read between its levels in its own exact lift. The other body is read through its placements, Unions and Cuts
(a Cut through its target) down to undisplaced prisms of straight pieces and circle arcs, all carried exactly into
the bore's coordinates. Each prism that reaches strictly between the bore's levels stays within `r + e` of the axis.
One point of the shaft between those levels, outside every cut tool's levels or section box, lies `g` from the radius
`r`: a rational point of a whole circle, or an end of a straight piece. A point inside both bodies then lies between
`r` and `r + e`, so it is within `e` of the hole and of a point outside the shaft, and the witness is within `e + g`
of a point outside the shaft and `g` of the hole's wall. `w` is `e + 2g` times the most the bore's lift stretches a
length, rounded up. The common diameter limit still applies. A CutExtrude or CutRevolve history step, an Intersect
and any other record decline.

### 1.2 Cost and caller deadlines

`internal/verifyrun.bodyCheckWorkers` selects the bounded body-check pool for
wall-survey requests. It admits documents of at least two solid prisms whose
undisplaced sections contain only lines and circular arcs or circles. Other
documents keep serial body checks. Each job owns its survey budget; results
and errors are consumed in document order after every worker joins. The pool
shares `orderedwork`'s worker reservations and finishes before pair work starts.
This gate avoids scheduling overhead on default checks and unavailable surveys.

`internal/verifyrun.answerHeldChecks` runs the bodies' unrun held checks before
the body checks, on a bounded pool sized like the pair pool. One job runs one
body's checks in their own order, and a body whose checks all belong to earlier
jobs gets no job. Only the answers are kept: the body checks still read them,
and judge each refusal, in document order. The worker count never changes a
report. Each job's contact batches use that job's worker alone. Fewer than two
jobs, or one worker, leave the checks to the body checks.

**Give large-model verification a caller-owned deadline.** `Verify` computes
interference even when no options are passed because the `Interfering` status
depends on it. After body checks, it considers every unordered pair of proven
solids. Box separation, the analytic pair kernel, containment, equality, or the
read-only analytic `OpIntersect` dispatch over an admitted coplanar prism pair
can settle a pair cheaply. A pair none of them settles reaches the read-only
mesh intersection.

For that mesh fallback, facet boxes prune exact intersection predicates, but
the evaluator still checks the box of every facet in one operand against the
box of every facet in the other. One unresolved pair can therefore require the
number of facets in A multiplied by the number in B in pair-box checks. Total
work also grows with the number of unresolved body pairs, before any opt-in
survey or clearance work is counted. Interference design §7.2 owns the
algorithm and its cancellation checks. A solid of two or more closed shells
is meshed once more, at `VerifyNone`, during its body check, for §6's per-shell winding
reading: coarsely, and at its single-body chord only when the coarse look is not clear.

There is no useful universal timeout: bodies differ in facet count, pair-box
overlap, and the proof path they reach. Choose a service or request budget from
representative models, pass a fresh deadline to each call, and tune that budget
from observed production inputs:

```go
ctx, cancel := context.WithTimeout(parent, verificationBudget)
defer cancel()

report, err := doc.Verify(ctx)
if err != nil {
    // errors.Is(err, context.DeadlineExceeded) and
    // errors.Is(err, context.Canceled) identify caller cancellation.
    return err
}
```

After the document and options have been validated, when the context expires,
`Verify` returns `ctx.Err()` unchanged and a nil report for a document with live
bodies. An empty document retains its `Sound` result even when the context is
already canceled. A document or option validation error takes precedence even
when the context is already canceled. The document remains unchanged, and the
caller must not treat an interrupted call as a verification result. The context
is the public work control; verification adds no separate work-limit or
progress API.

### 1.3 Pairs the caller proves elsewhere

`WithSkippedPair(a, b *Body)` leaves one unordered body pair out of the
pairwise partition. It serves a caller that proves the pair by other means,
for example `ContactPair` on a bolt seated in its pocket, or whose two bodies
share space by design, for example a meshing gear pair or a bolt threaded
through its nut. Without it such a caller pays for a proof whose result it
discards, and on a large assembly that proof can dominate the call.

- **Input.** `a` and `b` are distinct, non-nil, live bodies of the verified
  document. Any other pair is refused during option validation, before any
  work and before the context is consulted: `ErrDegenerate` for a nil body
  or one body named twice, `ErrForeignBody` and `ErrRetiredBody` as
  `Document.requireLive` reports them. The option may repeat. A pair named
  more than once, in either order, is skipped once.
- **Behavior.** A skipped pair gets no pair job (interference §2), so no box
  test, analytic or planar relation, history proof, mesh or clearance
  measurement runs for it, and no mesh is prepared for it. It emits no
  `Interference` or `Clearance` row and no pair `Diagnostic`, including
  `DiagUndecidedClearance` under `WithClearances()`, and adds nothing to
  `Status`. Each body's own checks run unchanged.
- **Report.** `Report.SkippedPairs` names every skipped pair once, in the
  `i < j` pair order of the live bodies, with `A` the earlier body. It is nil
  when the call skipped no pair, so a report that skips nothing is unchanged.
  A `Sound` report with skipped pairs proves nothing about those pairs; a
  caller that gates on `Passed()` owns their proof.

The skip is not a waiver of a finding: it names pairs before any proof runs,
and it does not depend on what the proof would have found. A caller that
wants a pair's overlap reported but tolerated keeps the pair and reads its
row.

## 2. Tolerance — what "beyond the caller's tolerance" means

`Suspect` — and through it `Passed()` — turns on an approximation being
*coarser than the caller will accept*, so the caller must be able to say what
they accept:

```go
func WithTolerance(rel units.Value) VerifyOption // Dimensionless; default units.Scalar(1e-3)
func WithMinWallThickness(minimum units.Value, opts ...WallOption) VerifyOption
func WithDraftAllowance(a units.Value) WallOption // Angle; default units.Degrees(15)
func WithPullDirection(v r3.Vec) VerifyOption
func WithConcaveRadius() VerifyOption
func WithClearances() VerifyOption
```

`WithTolerance` sets the gate this section defines; each of the other four
`VerifyOption`s switches on one quantity, and each lands in a named place in
the report: `WithMinWallThickness` fills `BodyReport.Wall`,
`WithPullDirection` fills `BodyReport.Undercut`, `WithConcaveRadius` fills
`BodyReport.ConcaveRadius`, and `WithClearances` fills `Report.Clearances`.
`WithDraftAllowance` is no fifth
switch: it is the wall question's second parameter (below), it travels inside
`WithMinWallThickness` — a `WallOption`, the nesting core §8.1's
functional-options house style gives an option's own parameters — and it
cannot be stated without the question it parameterizes, so no allowance ever
dangles with no wall question to mean anything by. The correspondence is
total in both directions —
every option feeds the report, and everything in the report is producible:
`Bodies`, `Interferences` and `Status` unconditionally, the rest each by its
option. What is opt-in is what is expensive and **required by no rung the caller is
owed unasked**: interference must always run — the `Interfering` rung of §6 is
unanswerable without it, and overlap is a failure whether or not anyone asked —
while no rung needs a gap the caller never asked for, and a caller who did not
ask is never gated on the trustworthiness of answers they do not want. The
`Violating` rung (§6) reads only opt-in answers and stays answerable for the
same reason it exists: it enforces specs, an option is where a spec is stated,
and an option left off states none. An option takes a parameter exactly when
the question the caller poses states one. Undercuts are relative to a pull
direction, so `WithPullDirection` takes it — a zero direction poses no
direction at all, and is `ErrDegenerate` (core §12). The wall question states
two, because it is one spec in two parts: *no wall thinner than the tool that
has to cut it* — core §1's own words — *a wall being skins that oppose within
the draft allowance*. `WithMinWallThickness` takes the minimum, describing the
comparison without assuming a tool type, and it is the **spec, never the
probe**: the reading needs no probe, because a wall carries its own — a wall
is material between opposing skins, read by the ball that spans it, skin to
skin (§6) — so the wall reading is a fact of the
body alone, and the minimum enters only where §6 decides the reading against it:
a wall proven thinner makes its body `Violating`. `WithDraftAllowance` takes
the allowance, and the allowance is spec for the reason §6 works through: no
line intrinsic to the geometry separates a drafted wall from a shallow
wedge — the caller's **process** draws it, drafting the walls it molds and
chamfering the edges it breaks — so where the wall ends and the edge begins
is the caller's to state, exactly as the tool is. Unlike the tool it carries
a **convention default**, `units.Degrees(15)`: no convention can guess a
tool size, but draft practice is narrow — single-digit degrees at its
heaviest — and deliberate wedges start far above it, so one generous line
covers real processes (§6 works both brackets), and a caller whose process
leans harder moves it. A zero tool states the one spec no wall can violate —
no thickness is thinner than zero — a comparison with a single outcome, no
question at all, and is `ErrDegenerate` too (core §12). A **zero allowance**
is legal, and is the strictest reading — exact opposition and its tangency
limits only, every tapered skin deliberate — but the range is capped where
opposition itself gives out: at 90° or beyond, skins meeting at a square
corner would count as facing each other and every block's every edge would
read as a zero-thickness wall (§6) — a question no longer about walls, and
`ErrDegenerate` on the zero tool's own grounds. The legal range is
`[0°, 90°)`. A minimum radius and a
minimum gap are well-posed bare, so `WithConcaveRadius` and `WithClearances`
take nothing — and the wall *reading* is well-posed with no tool at all, so the
tool is not what makes it posable; the reading's own parameter is the
allowance, defaulted above, and the tool is the spec core §1's question
states — only a stated spec earns a verdict (below).

**A parameter is a spec, and only a spec earns a verdict.** The line between an
option the report answers and an option the report merely fills runs exactly
where the parameters are, and it is drawn once, here. `WithTolerance` states
how many figures the caller will accept, and the `Suspect` rung enforces it;
`WithMinWallThickness` states the minimum no wall may be thinner than — the
allowance inside it stating what counts as a wall at all —
`WithPullDirection` the direction the part must pull along, and the `Violating`
rung of §6 enforces both. `WithConcaveRadius` and `WithClearances` take
nothing, so they state nothing, and `ConcaveRadius.Minimum` and
`Clearance.Gap` are **measurements, not verdicts**: the tightest concave
radius and the smallest gap, gated for trustworthiness like every bounded
result but compared against no threshold, because the endmill and the
clearance spec live with the caller, who was never asked to name them. A
`ConcaveRadius.Outcome` of `ScalarAbsent` on a proven solid is the
comparison's best case, not a missing answer: §6 makes it the determination
that no concave feature exists — no radius for any endmill to be too large
for. The report never invents a spec the caller did not state, and never
withholds a verdict on one they did.

**The tolerance is relative, and it is one number for every kind.** `rel` is the
largest error the caller will accept **as a fraction of the quantity being
measured**:

> A bounded result is **within tolerance** when `Bound <= rel × Ref`, where `Ref` is
> the result's **reference magnitude**.

The comparison is **inclusive**: a bound exactly on the gate passes. Both sides
are compared as base-unit magnitudes (`units.Value.Base()`) after the option and
measurement kinds have been validated; `Mag()` or a display-unit magnitude MUST
NOT enter the gate. `Exactness` is metadata, not a second gate: `Exact` requires a
zero `Bound` and therefore passes, while an `Approximate` result passes whenever
its proven `Bound` satisfies this same comparison. `Approximate` alone MUST NOT
make a body or report `Suspect`, and a body's own readings may therefore remain
`Approximate` while `BodyReport.Status` and `Report.Status` are `Sound`.

One comparison, one number, no exponentiation. It is scale-invariant — a 1mm part
and a 1m part are judged on the same footing — which mirrors how `sketch` makes its
conditioning gate scale-invariant. `rel` is `Dimensionless` (`units.Scalar`); any
other `Kind` is `ErrUnitKind` (core §12), never a coercion; a negative `rel` is
`ErrNegativeMagnitude`; and a non-finite `rel` is `ErrNotFinite` — the name is
`units`' own, and the check is `Verify`'s to make, because `units.Value`
**construction** checks nothing: `units.Scalar(math.Inf(1))` is a representable
value, and only `units` *operations* refuse a non-finite result. Unrejected, an
infinite `rel` turns the gate off — `Bound <= (+Inf) × Ref` holds for every
bound, so the ±62% off-cut of §5 would read within tolerance — and a `NaN`
turns it inside out: every comparison against a `NaN` is false, so every
answer reads `Suspect`, the `Exact` answers §6 promises can never trip the
gate included. Neither is a tolerance, so neither is allowed to act as one.
The same rule closes the class for every parameter the options above take: a
non-finite `WithMinWallThickness` tool, a non-finite draft allowance, or a
`WithPullDirection` vector with a non-finite component, is `ErrNotFinite` on
the same terms — a negative tool or a negative allowance is
`ErrNegativeMagnitude`, an allowance whose `Kind` is not an angle is
`ErrUnitKind` (core §12), and the zero tool, the zero direction and the
90°-or-beyond allowance are `ErrDegenerate`, above. All are returned from
`Verify` — never deferred into
the report — which is why it returns an `error` (core §10).

**The default is `units.Scalar(1e-3)` — three significant figures — and it is set
by what a tessellation-backed evaluator can actually prove.** A v1 boolean bounds a
volume by roughly `surface area × chord error`: a Ø20×10mm cylinder tessellated to a
1e-3 mm chord has an area of 1257 mm², so a bound of order 1.3 mm³ against a volume
of 3142 mm³ — a relative error of 4e-4. A default of `1e-6` would put every such
body — every *correct* such body — in `Suspect`, and a gate no honest evaluator can
pass has no content. `1e-3` passes it with room to spare, and is still an order of
magnitude tighter than the ±1% Fusion ships by default (core §1) — and unlike
Fusion's figure it is a **proven bound**, not a nominal one. A caller who wants six
figures asks for them, and gets the honest `Suspect` an approximate evaluator owes
them.

An **absolute** threshold cannot do this job. A `Bound` carries the `Kind` of the
quantity it bounds (core §5.3), so an absolute length `t` has nothing to say about a
volume bound: raising it — `t²` for an area, `t³` for a volume — makes the gate
meaningless, because a linear error `t` propagates to a volume error of order
`area × t`, not `t³`. A Ø20×10mm cylinder tessellated to a 1mm chord carries a
volume bound of order 10³ mm³ while `t³` would admit 1 mm³, so *every* body touched
by a boolean would read `Suspect` at *every* tolerance, and the gate would have no
content at all. The ratio has content: it is exactly "how many significant figures
of this answer are real".

## 3. The reference

`Ref` is fixed per shape, and the report carries bounded results in exactly three
shapes (core §5.3) — a `Measurement`, a `VecMeasurement`, a `Box` — so the table is
total:

| Bounded result | `Ref` |
|---|---|
| `Measurement` — a volume, an area, a length, a gap | `max(abs(Value), Quantum)` |
| `VecMeasurement`, a **direction** (`Bound` is `Dimensionless`, core §5.3) | `1` — the magnitude of a unit vector |
| `VecMeasurement`, a **position**, and `Box` (`Bound` is a Length) | `D` |

For the report fields, the generic table expands to this normative, total
table. Every scalar in the table is its non-negative base-unit magnitude:

| Report result | Owner | `Ref` |
|---|---|---|
| `BodyReport.Area` | body | `max(abs(Area.Value.Base()), δ × L)` |
| `BodyReport.Bounds` | body | `D` |
| `BodyReport.Region.Volume`, when `Region` non-nil | body | `max(abs(Volume.Value.Base()), δ × A)` |
| `BodyReport.Region.Centroid`, when `Region` non-nil | body | `D` |
| `BodyReport.Wall.Minimum`, when non-nil | body | `max(abs(Value.Base()), δ)` |
| `BodyReport.ConcaveRadius.Minimum`, when non-nil | body | `max(abs(Value.Base()), δ)` |
| `Interference.Volume` | pair | `max(abs(Volume.Value.Base()), δ × (A_A + A_B))` |
| `Clearance.Gap` | pair | `max(abs(Gap.Value.Base()), δ)` |

Here `A` is the owning body's held surface-area reading,
`abs(BodyReport.Area.Value.Base())`; `A_A` and `A_B` are the corresponding
readings for the pair operands. `L` is the sum of the held geometric lengths of
the body's **unique topological edges**: traverse `Body.Edges()` once and count
each returned edge once. MUST NOT sum face loops or coedges, which would count
each manifold edge twice; MUST NOT use only one face's loops. On a faceted body,
use the length of the held chord chain even when `Edge.Length()` cannot bound the
unknown true curved rim: `L` describes the held surface whose area noise floor is
being formed, not a public measurement of the true rim. `Undercut.Faces` and
`Validity` are proven predicates/counts, not bounded numeric results, so
they have no tolerance reference; their proof rules remain §6's.

`D` is a **diameter**: the greatest distance between two points of the geometry
the result belongs to. **Every reference is anchored to the thing the result
belongs to**, and ownership, not convenience, decides whose geometry that is:

- a result on a `BodyReport` — `Region.Volume`, `Area`, `Region.Centroid`,
  `Bounds`, `Wall.Minimum`, `ConcaveRadius.Minimum`, and every vertex position
  and face normal of that body — belongs to **one body**: `D` is **that
  body's own** diameter — the
  distance between its two farthest points — and the boundary measures below are
  that body's own surface and edges. A body's answers are judged against the
  body they are answers about;
- an `Interference.Volume` and a `Clearance.Gap` belong to a **pair**, so no single
  body's size is theirs to be judged against — but the pair's own is. For those,
  and only those, `D` is the **pair's**: the diameter of the union of the two
  operand bodies' points — the greatest distance between two points drawn from
  either body — the one reference both members share and the only geometry the
  result is about. The boundary measure of an interference is the pair's own as
  well: the operands' summed surface areas. A body that is not an operand has no
  say in a pair's verdict, however large it is or wherever it sits.

A diameter is a distance between two points of the geometry, and a surface area
or an edge length is intrinsic to the bodies measured, so every reference is
invariant under rigid motion — and translation invariance is exactly what a
position's reference must have.

## 4. The noise floor

`Quantum` is the quantity's **noise floor** — the magnitude below which a value
of that `Kind` is not distinguishable from zero by any evaluator. Vertex
positions are the primitive everything else is computed from, and they are
trusted to an absolute noise of `δ = ε × D` — `D` decided by the ownership rule
above: a body's own for a body's results, the pair's for a pair's — with
`ε = 1e-9` fixed. What that noise does to a quantity is set by the **boundary
the quantity depends on**: displace every boundary point by `δ` and a volume
moves by at most `δ ×` the area of the surface enclosing it, an area by at most
`δ ×` the length of the edges bounding it, a length by `δ` itself. `Quantum` is
that product:

| Quantity | `Quantum` |
|---|---|
| a body's volume | `δ ×` that body's own surface area (`topo.Body.Area`) |
| an `Interference.Volume` | `δ × (AreaA + AreaB)` — the overlap's boundary lies on the operands' skins: `∂(A∩B) ⊆ ∂A ∪ ∂B` |
| an area | `δ ×` the total length of the edges bounding the measured surface — the body's edges for `BodyReport.Area`, the face's own loops for a face |
| a length, a gap | `δ` |
| a dimensionless quantity | `ε` |

This is the same shape as the bound a v1 boolean actually proves — `surface
area × chord error` (§2) — evaluated at the noise displacement instead of
the chord error: the floor is where that bound would land if the evaluator were
perfect to the last bit of its own coordinates.

Every input to the gate is **intrinsic** — a property of the owning geometry's
own point set, a body's or a pair's, never of its pose — and that is the
rule's half of making a verdict a property of the **part, not the pose**.
Surface area and edge length do not move under a rigid motion, and neither
does `D`: a diameter is
realised by two points of the geometry, and a rigid motion preserves their
distance. So every `δ`, every `Quantum` and every `Ref` is the same real
number in every pose — the **rule** reads nothing pose-dependent, and so
introduces no pose dependence of its own. The floating-point **evaluator**
owns the other half — what its arithmetic returns for those same inputs
after the coordinates move — and that half is a statement about coordinate
**magnitude**: applying a rigid `r3.Transform` rounds every coordinate, and
the rounding is an absolute noise of order
`ulp(|coordinate|) ≈ |coordinate| × 2⁻⁵²` — relative to the coordinate, not
to the feature computed from it — so a feature of size `L` built from
coordinates of magnitude `R` re-measures with a relative wobble of order
`(R / L) × 2⁻⁵²`. For a model whose coordinates are of the order of the
geometry they describe — parts kept near the origin at their own scale —
the two magnitudes coincide and the wobble is ulps: a 10 mm segment
re-measured after a rotation by π/7 reads `10.000000000000002`, a relative
error of order 1e-16, thirteen decades below what the default `rel = 1e-3`
resolves — a fact about the evaluator's arithmetic, not about the gate's
geometry, and one that can move a verdict only when a `Bound` already sits
within a few ulps of its gate, the unavoidable property of any threshold
computed in floating point. A body parked far from the origin is a different
matter, and it fails upstream of the gate: it has spent its mantissa on its
own position. At `1e17 mm` the ulp is `16 mm`, so every coordinate of a
10 mm body parked there quantizes to a multiple of 16 mm and the segment
re-measures as `0` or `16 mm` — value, `Bound`, `D`, area, every gate input
computed from those coordinates is gone together, and no rule reading them
can defend numbers that no longer carry the geometry. What the gate does own
is that the loss must be **visible**. A `Bound` is a *proven* bound (core
§5.3), so an honest evaluator folds the coordinate rounding it was handed into
the `Bound` it reports, and the escalation is a ladder the reader can check:
past `R / D ≈ ε × 2⁵² ≈ 4.5e6` — a 10 mm part beyond about 45 km — the
rounding exceeds the `δ = ε × D` the noise model trusts a vertex to; past
`R / L ≈ rel × 2⁵² ≈ 4.5e12` at the default, the honest `Bound` exceeds
`rel × Ref` and the body reads `Suspect`; by `R / L ≈ 2⁵² ≈ 4.5e15` the ulp
reaches the feature itself and nothing measured survives, as at `1e17 mm`
above. The gate cannot restore figures the coordinates no longer hold; what
it guarantees is that an honestly bounded loss reads `Suspect`, never a
confidently wrong `Sound`. No axis-aligned box measure appears anywhere in the
gate, because a box's pose dependence is **geometric**, not arithmetic. The
box's bulk is off by decades: the box volume of a slender body posed diagonally
is of the order of the cube of its length — eleven decades over the same body
laid on axis, for a metre-long micron wire. And even the box's *diagonal*
breathes with pose — it lies between `D` and `√3 × D` depending on
orientation — and a factor that moves geometrically moves verdicts: any `Bound`
that lands inside the band reads differently in two poses of the same part. A
bounded geometric error is not intrinsicness, so the gate admits no box
measure, bounded or not. The one axis-aligned box in the report is the
`Bounds` **result**, and pose-dependence is that quantity's nature — it
answers where the body sits in these axes — but the gate judging its `Bound`
reads `D`, not the box.

The floor is honest at every aspect ratio, and the condition is sharp:
`Quantum` reaches a body's real volume only when `Volume / Area` — the body's
mean thickness — is itself under `δ`, i.e. only when the body is thinner than
the coordinate noise. The same holds one dimension down: an area's floor
reaches the area only when `Area / edge length` — the face's mean width — is
under `δ`. A body an evaluator can resolve at all sits decades above its floor.
The floor's ingredients — `D`, an area, an edge length — are the evaluator's
own readings and may themselves be approximate. For a v1 faceted body, `D` is
the greatest vertex-to-vertex distance over **all vertices in the held faceted
payload**, including interior tessellation vertices that do not become B-rep
`Vertex` objects. Using only `Body.Vertices()` is forbidden: those are
topological boundary-loop vertices and can omit the pair that realizes the held
mesh's diameter. Compute the max pair directly or through an exact convex-hull
reduction, cache it with the immutable faceted payload, and recompute it from the
transformed payload vertices when a placement rebuilds the body, polling the
placement context through the scan. This is the held polyhedron's own diameter,
published rounded toward zero by §3's shared reader, and it may understate a
curved body's true diameter by the chord error on top of that step. A
floor is a magnitude, not an answer, and a per-mille
error in it moves no verdict. A
surface with no edges at all — a sphere — gives its area a `Quantum` of zero,
and that errs in the only safe direction: a floor too low can only demand more
of an answer, never admit one. `ε` is a constant of the gate, not the caller's
knob: it is **not** `rel`, and `rel` never multiplies a `Quantum`.

## 5. The three rules

Three things follow, and all three are rules:

- **The gate is genuinely relative.** For any quantity above its noise floor — every
  volume, area, length and gap a real model measures — `Ref` **is** `abs(Value)`, and
  the test is exactly `Bound <= rel × abs(Value)`: how many significant figures of
  this answer are real. `Quantum` is a floor, not a scale factor, and it never
  loosens the test for a quantity that has a magnitude of its own — at **any**
  aspect ratio, because the floor engages only under the body's own skin. A
  100×100×0.001mm sliver measures 10 mm³ against a `Quantum` of
  `δ × 20000 mm² ≈ 2.8e-3 mm³` — three and a half decades under it — so `Ref`
  is the volume itself, and a ±5 mm³ bound — a 50% error — is `Suspect` at the
  default, and it must be, and it is. Nor may `Ref` ever be a yardstick of the
  body rather than of the value: a body need not fill its box — a thin shell,
  an L-bracket — and judging a volume against the box's bulk, or against any
  measure the value need not reach, would loosen its gate by every unfilled
  decade. That would be an absolute threshold wearing a ratio's clothes,
  judging a volume against the body rather than against the volume itself.
- **At and below the noise floor the gate becomes absolute.** A zero clearance, a
  knife-edge zero wall, or the volume of a body thinner than the coordinate noise
  (the flat limit below), has `|Value|` at or under `Quantum`, and a ratio
  to it is undefined or explosive. `Ref` collapses to `Quantum` there — and that is
  the whole of the near-zero rule, because it is the same formula: `Bound <= rel ×
  Ref` reads `Bound <= rel × Quantum` — an **absolute** threshold, a thousandth
  of the noise floor at the default `rel`. It is a real number and the reader
  can check it: a knife-edge zero wall thickness on a proven solid whose `D`
  is 1 mm has `Quantum = δ = 1e-9 mm`, so the gate is `1e-12 mm`; a zero
  clearance between two bodies whose union spans 100 mm has `Quantum = 1e-7 mm`
  and a gate of `1e-10 mm`. So a near-zero answer passes only with a bound
  that is, in practice, vanishingly tight. A tessellation does not produce one — an
  `Approximate` near-zero answer will
  essentially always read `Suspect` — while an `Exact` answer has a zero `Bound` and
  passes at the floor as it does everywhere else. That is the intent: a zero
  clearance reported as `0 ± 5mm` is untrustworthy and must be `Suspect`; a zero
  clearance known to `1e-12 mm` is not. The flat limit keeps a real floor. A
  genuinely flat body — a 100×100 mm slab of zero thickness, built as a SOLID —
  never brings a
  volume to this gate: it encloses no region, and an evaluator proves as much —
  a skin whose two faces coincide is decisively no solid's — so §1 carries the
  answer in presence: `Unsound`, `Volume` nil, the boundary quantities only,
  its `2×10⁴ mm²` of area gated relatively as everywhere. **That `Unsound`
  belongs to the degenerate SOLID, and reaches no sheet body.** A
  `BodySheet` is flat by category rather than by defect: it carries no
  `Volume` because §1's `Region` conjunct excludes it, its own validity
  question is the sheet one, and a sound sheet reads `Sound` with its area
  gated exactly as this slab's is (`agent-docs/surface-design.md` §9.1). The floor's work at
  that limit is done just above it, on the thinnest body that is still a body.
  A 100×100 mm plate `1e-7 mm` thick is a real solid, and it is thinner than
  the coordinate noise — §4's sharp condition, the only place the floor
  reaches a real volume: its `D` is 141.4 mm, so `δ ≈ 1.4e-7 mm`, its skin
  carries `2×10⁴ mm²`, and `Quantum ≈ 2.8e-3 mm³` — the volume a `δ`-thick
  skin over the plate would hold, the finest anything reading coordinates at
  `δ` can tell from zero — while the plate's whole volume is `1e-3 mm³`,
  under its own floor. `Ref` collapses to `Quantum` and the default gate is
  `2.8e-6 mm³`. The plate carries a `Volume` on §1's terms — an `Exact`
  evaluator's bound is zero, any positive thickness clears it, and it proves
  the plate solid outright (§6) — and that `Exact` volume passes with its
  zero `Bound`. An `Approximate` answer passes only with a bound under
  `2.8e-6 mm³`, a thousandth of the skin — and only from an evaluator sharp
  enough to have proven the plate solid at all: one whose proven bound cannot
  resolve the plate's `1e-7 mm` of self-clearance carries no `Volume` here to
  gate, only an undecided validity and a `Suspect` body (§1, §6). A
  point-like body is the full limit in every direction at once: proven no
  solid, so no region quantities at all (§1), and `D`, surface area and edge
  length all zero, so every `Quantum` its boundary quantities keep is zero,
  and only an `Exact` answer passes — a point has nothing to be approximately
  right about.
- **A coordinate is judged against `D` alone**, never against its own magnitude:
  the magnitude of a position is origin-dependent, and translating the model must
  never change the verdict. Because that `D` is the **owning body's**, the verdict
  is also scale-free: a centroid is judged against the size of the body whose centroid
  it is, so a 100mm bracket sharing a document with a 1.5m enclosure is judged against
  its own hundred-odd millimetres, and does not inherit a slack tolerance from the
  biggest thing in the document. Pair results keep the same discipline through
  the pair's own `D`: a 1 µm gap bounded to ±5e-4 mm between two bodies spanning
  100 mm together sits decades above the `1e-7 mm` floor that pair `D` sets, so
  its gate is `rel ×` its own `1e-3 mm` magnitude — `1e-6 mm` at the default —
  and it reads `Suspect` whether those two bodies share the document with
  nothing or with a building. No result, a body's or a pair's, is ever judged
  against geometry it is not about.

Worked, at the default `rel = 1e-3`, on four bodies — the last two are the same
wire, posed twice:

| Body | Box | `D` | `Quantum` | `Volume` | `Bound` | `Ref` | `rel × Ref` | Verdict |
|---|---|---|---|---|---|---|---|---|
| a small boolean off-cut | 2×2×2 mm | 3.46 mm | 8.3e-8 mm³ | 8 mm³ | 5 mm³ (±62%) | 8 mm³ | 8e-3 mm³ | **`Suspect`** — 5 ≫ 8e-3 |
| a Ø20×10mm cylinder, 1e-3 mm chord | 20×20×10 mm | 22.4 mm | 2.8e-5 mm³ | 3142 mm³ | 1.3 mm³ (±0.04%) | 3142 mm³ | 3.14 mm³ | `Sound` — 1.3 ≤ 3.14 |
| a 1m wire, 1µm square section, on axis | 1000×0.001×0.001 mm | 1000 mm | 4e-6 mm³ | 1e-3 mm³ | 5e-4 mm³ (±50%) | 1e-3 mm³ | 1e-6 mm³ | **`Suspect`** — 5e-4 ≫ 1e-6 |
| the same wire, along a cube diagonal | 577×577×577 mm | 1000 mm | 4e-6 mm³ | 1e-3 mm³ | 5e-4 mm³ (±50%) | 1e-3 mm³ | 1e-6 mm³ | **`Suspect`** — the same row |

`Quantum` is decades under the value in every row, so `Ref` is the volume itself
in all four. The off-cut and the cylinder are separated by three orders of
magnitude in *relative* error, which is the only thing that distinguishes them,
and it is exactly what the gate reads. The cylinder's `D` is `√(20² + 10²) ≈
22.4 mm` — rim to opposite rim — not its box's 30 mm diagonal: the body does
not reach its box's corners, so the box overstates it, and the gate never asks
the box. The wire is the stress case in both directions at once. Aspect ratio:
a real, nondegenerate solid whose volume is a trillionth of `D³` gets its floor
from its own 4 mm² of skin — `Quantum = δ × Area = 4e-6 mm³`, two and a half
decades under the volume it measures — so a ±50% volume error reads `Suspect`
on a wire exactly as it does on a cube. Orientation: posing the same wire along
a diagonal balloons its box's bulk from 1e-3 mm³ to nearly 2e8 mm³, while
volume, area and `D` are the wire's own in either pose — its `D` the same
1000 mm between the same two end points. The two wire rows list the rule's
quantities, and those are the same real numbers column for column; an evaluator
re-measuring them after the move reproduces them to ulps (§4 — the wire's
coordinates stay at its own 1000 mm scale in either pose), decades inside
every margin in the row. The floor tracks the body's skin and its own
two farthest points, never its box, so neither aspect ratio nor orientation can
touch it: the verdict is the part's, in every pose whose coordinates still
carry the part (§4).

## 6. Status and aggregation

The gate has nothing to miss, because **every one of the three shapes carries a
`Bound`** (core §5.3):

- a `Measurement`, a `VecMeasurement` or a `Box` on a `BodyReport` that is beyond
  tolerance — `Region.Volume`, `Area`, `Region.Centroid`, `Bounds`,
  `Wall.Minimum`, `ConcaveRadius.Minimum`, each when the report carries it (§1) —
  gives that reading's own `Tolerance.State` a value other than `ToleranceSatisfied`
  and makes that `BodyReport` `Suspect` (unless a worse status already wins);
- an `Interference.Volume` or a `Clearance.Gap` beyond tolerance makes the `Report`
  `Suspect` directly — those two are properties of a *pair*, so there is no
  `BodyReport` for them to travel through, and a gap known to only one significant
  figure is not an answer the caller said they would accept.

Either path makes `Passed()` false. `Exact` answers have a zero `Bound` and
can never trip it, at any tolerance. An `Approximate` answer is not a failure: it
passes when its proven bound is within the inclusive gate of §2. **Nothing in the
report is exempt**, and the `VecMeasurement` of core §5.3 is what makes that
true: a centroid or a vertex position carries a bound like everything else, so a
boolean that puts the centroid off by more than `rel` of the body's own size
cannot hide inside a `Sound` body — while a boolean whose bound proves the figures
the caller asked for can be `Sound` without pretending to be `Exact`.

The body flow is normative:

1. Decide validity and populate unconditional boundary readings; populate region
   readings only for a proven solid (§1). A solid the structural audit passes
   whose lumps hold two or more closed shells is also meshed at `VerifyNone`,
   first coarsely and, unless that look is clear, at its own single-body chord,
   and a shell wound against its kind in the second mesh
   (`agent-docs/tessellation-design.md` §4's per-shell reading) proves the
   lump reading wrong: the body is invalid, with one `DiagInvalidBody` naming
   that shell. The reading only falsifies; any other mesh outcome leaves the
   structural verdict standing.
2. Run every requested optional survey and populate its outcome, reading and
   assessment before the numeric gate. Decide each stated spec from its
   proven interval or coverage proof (§6, §7).
3. Apply §3's table to every present bounded result, recording each reading's
   own `ToleranceResult`. One failed comparison makes the body `Suspect` unless
   a worse proven status wins.
4. Combine validity, spec, undecided-answer and gate outcomes using the severity
   order below, and flatten every local diagnostic into `BodyReport.Diagnostics`
   in §1.1's fixed order.

Exactness is never a summary field on `BodyReport`: each present reading
carries its own `Exactness`, read directly off its embedded bounded value,
and no step above may assign `Suspect` from an exactness comparison.

The order keeps the wall rule independent from the trust gate. A wall interval
proven below the minimum is `Violating` (`AssessmentViolated`) even when its
bound is coarse; a wall proven to meet the minimum but measured beyond
tolerance is `Suspect`; an interval that straddles the minimum is `Suspect`
(`AssessmentUndecided`) even when its bound passes the gate. `Undercut`
remains a predicate result: a confirmed opposing face is `Violating`
(`AssessmentViolated`), an unproven all-clear is `Suspect`
(`AssessmentUndecided`), and no scalar gate is invented for `Faces`.

Every nonzero-bound body result needs a usable finite, non-negative body diameter
to construct its reference. If the evaluator cannot obtain one, the body is
`Suspect`; MUST NOT substitute a box diagonal, document scale or zero. A
zero-bound result passes without needing `D`, because `0 <= rel × Ref` cannot
fail for any legal reference. The same rule applies to a pair result whose pair
reference cannot be formed.

Absence is not an exemption, emptiness is not, and a predicate is not, because
one standard governs the whole report, stated once:

> **An absence is an answer, an empty list is an answer, a predicate is an
> answer, and an answer must be proven. An answer the evaluator cannot prove
> never reads as a pass: the asked question is undecided, and undecided reads
> `Suspect`.**

The standard draws its line by what a claim is **about**, never by the claim's
shape: a claim about the data the evaluator holds is exact — a `Faceted` face
is exactly the polygon it is (core §6.1) — and a claim about the **part** that
data stands for is proven or `Suspect`, quantities, absences and predicates
alike. There is no exempt class. How that decides validity itself is the rule
of the `BodyReport.Status` bullet below.

A quantity the report does not carry is absent only where §1 permits it: a
region quantity of a body that is not a proven solid, an opt-in quantity that
was not requested (`ScalarNotRequested` / `CoverageNotRequested`), or an
absence the standard itself governs. The first exists only on a body whose
validity has already spoken in `Status` — proven invalid, `Unsound`, the worst
verdict in the precedence below; undecided, `Suspect` under this same
standard — so the absence never outruns the verdict that explains it. The
second is a quantity the evaluator never computed, so there is no answer,
trustworthy or otherwise, for the report to be silent about — and no verdict
owed either: an option is where a spec is stated (§2), so an option left off
poses no question for the report to fail. Everything else the report answers
by an explicit outcome rather than a raw absence, and the report gives four
answers this way:

- **`Wall.Outcome == ScalarAbsent` on a proven solid** is the determination *no
  wall exists* — nowhere do two of the body's skins oppose within the allowance
  (the wall rule below), so nothing exists for the given minimum to be thinner
  than. On analytic faces the proof exists: which face pairs oppose within the
  allowance across material, and whether any meeting inside it pinches a wall
  to zero, are closed-form facts of the surfaces, and the spanning survey over
  them (below) is that proof. A faceted wall survey is ray sampling
  (`internal/verifyrun/faceted_wall.go`): it bounds the thinnest wall from
  above and never proves the absence, so it publishes `ScalarMeasured`, `ScalarUndecided` or, when no ray hits,
  `ScalarUnavailable`, and an undecided one leaves the body `Suspect`. Only an
  axis-square solid (`agent-docs/orthogonal-design.md`) reads exactly. The
  certified medial survey that could prove the absence on other faceted bodies is
  design only (payload verification §10). Modify reach DX9
  makes the same deliberate result for exact `capBlendPayload` and
  `stackedPrismPayload`: their solids are exact, but the shipped
  constant-section spanning proof does not cover them, so the outcome is
  `ScalarUnavailable`, an explicit unsupported-payload dispatch rather than a
  generic undecided result. Exact geometry does not turn an incomplete survey
  into a decided absence.
- **`ConcaveRadius.Outcome == ScalarAbsent` on a proven solid** is the
  determination *no concave feature exists*. On analytic faces the proof
  exists: convexity and curvature are exact facts there, and a survey over
  them is that proof. A faceted body proves it only if it is an axis-square solid
  (`agent-docs/orthogonal-design.md` Wall survey §4); any other faceted body is
  `ScalarUnavailable` with `DiagUnsupportedSurveyPayload`. The certified
  curvature patches that could prove it for other faceted bodies are design only
  (payload verification §9).
- **`Undercut.Coverage == CoverageComplete` with an empty `Faces`** is the
  claim *no face is an undercut* — the same rule for the same reason, because
  the claim quantifies over the part, not over the survey. On an analytic face
  whose geometry is its tag, every point's normal is an exact fact with a
  closed-form range over the face, and the survey of those ranges (the
  membership rule below) is the proof that no region of any face opposes the
  pull. The range a survey READS is that fact only to within the bound of
  whatever computed it: a range read through `Face.NormalAt` carries that
  evaluation's own proven bound (§2), so a pull the reading cannot separate
  from a face's own tangent leaves the outcome `CoverageUndecided` even where
  the geometry is its tag. A straight wall's normal is read from the exact
  difference of its walk's two endpoints, each widened by its own end bound,
  never from the walk's held tangent, which rounds that difference. A circular
  wall's normal sweeps the window from the recorded centre to its walk's two
  ends, each end widened by its own end bound, never the held angles `Th0`
  and `Th1`, which are a float multiple of 2π or a `math.Atan2`. An end whose
  widened direction straddles a sign change of the component leaves the wall
  undecided. A window whose end box holds the centre, or whose two ends' angle
  enclosures overlap across a half turn or more, is read at the ends whose
  directions it encloses only: a pull with no component in the section plane
  is clear, and ends that read a component strictly inside (−1, 0), or one on
  each side of zero, prove the wall opposes. Anything else leaves that wall
  undecided, and every other wall keeps its own verdict. A tagged analytic
  variant that is a bounded
  stand-in carries its own normal departure (`agent-docs/modify-design.md` Part R
  §8.3) on top of that. A faceted pull survey is ray sampling
  (`internal/verifyrun/faceted_pull.go`): it proves a blocked face an undercut
  and never proves the all-clear, except for an axis-square solid pulled along
  a world axis (`agent-docs/orthogonal-design.md` Wall survey §3). Otherwise
  `Coverage` is `CoverageUndecided` (or `CoveragePartial` when some other face
  is confirmed) and the body `Suspect`. The certified normal patches that could
  prove the all-clear are design only (payload verification §8).
- **A pair with no `Interference` row** is the answer *these two bodies do not
  overlap* only inside a `Sound` report. The proof may be bounds separation,
  analytic boundary clearance plus nesting exclusion, or a certified touching
  contact. A strict full-containment certificate or transversal intersection
  proves the opposite relation, but the report still needs a bounded overlap
  volume before it may emit the row. A read-only intersection normally proves
  that volume only when `Volume.Value - Volume.Bound > 0`; strict full
  containment or certified analytic equality may instead reuse an operand's
  volume because the set identity proves overlap independently. Any pair whose
  partition or complete overlap volume
  remains undecided emits no fabricated row and makes the `Report` `Suspect`
  directly. Full proof order, expected refusal handling, and stable pair order
  are `agent-docs/interference-design.md`. This bullet's whole reading is scoped to
  a pair of proven solids: a sheet operand proven to cross a solid's boundary
  (`DiagSheetSolidCrossing`, agent-docs/surface-design.md §9.3) also emits no
  `Interference` row — a sheet encloses no region, so there is no overlap
  volume to report — but the pair still reads `Interfering`, never `Sound`,
  because the diagnostic itself carries that status. The absence of a row is
  a proven non-overlap only where no diagnostic contradicts it.

What the standard buys is the only reading that matters: inside a
`Passed()` report, `Wall.Outcome == ScalarAbsent` is a **proven** *no wall*,
`ConcaveRadius.Outcome == ScalarAbsent` a **proven** absence,
`Undercut.Coverage == CoverageComplete` with empty `Faces` a **proven**
all-clear, a pair with no `Interference` row a **proven** disjointness — and
every body a **proven** solid (the validity rule below) — each as good as any
`Exact` answer, because an unprovable answer never reaches the caller inside a
`Sound` report. (On a `Suspect` report an outcome other than the proven
positive answer names exactly which survey could not decide, so nothing turns
on inspecting a raw absence: `Suspect` already says this report is not one to
gate on.) **Which one it is, `Diagnostics` (§1.1) says outright**, alongside
the outcome itself. `Wall.Outcome == ScalarAbsent`,
`ConcaveRadius.Outcome == ScalarAbsent`, `Undercut.Coverage == CoverageComplete`
with empty `Faces`, or a pair with no `Interference` row is a
**proven** absence exactly when no diagnostic names it — the per-survey
`DiagUndecidedWall` / `DiagUndecidedUndercut` / `DiagUndecidedMinRadius` for that
body-and-survey, `DiagUnsupportedSurveyPayload` — with `Survey` naming which
question — when the requested survey's payload implementation is staged, and
`DiagUndecidedPair`, its cause-specific unsupported-pair code, or
`DiagUndecidedInterference` for that
pair (a `DiagUndecidedClearance` proves the
pair disjoint, so it leaves the missing `Interference` row a proven non-overlap
and marks only a requested `Clearance` row undecided) — and the survey the
evaluator could not decide is exactly the one that emitted such a diagnostic; the per-survey codes
say WHICH survey it was, not merely that one was undecided. So the `Code` decides what the nil alone cannot:
the ambiguity the standard leaves inside a `Suspect` report — proven absence, or
undecided survey — is a decidable fact of the slice, not a thing an agent must
guess. Inside a `Sound` report the slice is empty and every absence is proven,
as it always was. The gate covers every
bounded result the report carries, and what the report does not carry is
outranked, never asked, or proven.

**That guarantee is relative, and it is stated relatively because that is what is
true.** The gate on a centroid is `Bound <= rel × D` with `D` the owning
body's diameter, so at the default `rel = 1e-3` a centroid bound passes only
when it is under one part in a thousand of that body's own size — for these
box-shaped bodies, `D` is the distance between opposite corners:

| Body | `D` | `rel × D` | a 1 mm centroid `Bound` reads |
|---|---|---|---|
| 100×100×100mm block | 173.2 mm | 0.173 mm | **`Suspect`** |
| 1200×800×600mm enclosure | 1562 mm | 1.562 mm | `Sound` |
| 1m cube | 1732 mm | 1.732 mm | `Sound` |

A millimetre is a coarse answer on a 100mm block and the gate says so. On a body a
metre across it is under one part in a thousand — three significant figures, which is
what the default tolerance *means* and what the caller asked for. A caller who needs
an absolute millimetre on a metre-scale body buys it with figures: `rel = 5e-4` puts
the 1m cube's gate at 0.87mm and the enclosure's at 0.78mm. What is ruled out
absolutely — at every tolerance, on every body — is the failure core §1 names: an
error that is large *relative to the part it is an error about* sitting inside a
`Sound` report. Judging the centroid against the owning body rather than the
document is what makes that reading hold at any scale.

`Status` is one type used at two levels:

```go
type Status int

const (
    Unverified  Status = iota // zero value; no Verify verdict exists
    Sound                     // every body a proven solid; every stated spec met; every asked absence proven; nothing approximate beyond tolerance
    Suspect                   // an answer is Approximate beyond the caller's tolerance, straddles a stated spec, or is undecided — a validity the boundary's bound cannot settle, an unproven absence, a pair in neither list
    Violating                 // a stated spec is proven to fail: a wall thinner than the tool, an undercut against the pull
    Interfering               // bodies overlap
    Unsound                   // some body is proven not a valid solid
)
```

`Unverified` is reserved for the zero value and is not a severity rung.
`Verify` initializes every `Report` and `BodyReport` to `Sound`, then replaces
that status only with a worse verified outcome. This makes a zero or partially
decoded report fail closed without changing the worst-wins order of real
verification results.

- **`BodyReport.Status`** is per-body: `Sound` (a proven solid; every stated
  spec met; nothing approximate beyond tolerance; every asked absence proven),
  `Suspect` (nothing proven wrong and something not proven right: an answer
  `Approximate` with a `Bound` beyond the tolerance of §2, a stated spec
  straddled — the interval rule below — an asked absence left unproven, the
  standard above: `WithMinWallThickness` asked and the evaluator could
  neither decide the wall against the minimum nor prove the body has no wall
  (`Wall.Outcome == ScalarUndecided`, or `ScalarUnavailable` when the payload
  never implemented the survey), `WithConcaveRadius` asked and the evaluator
  could neither measure a concave radius nor prove the body has none
  (`ConcaveRadius.Outcome` likewise `ScalarUndecided` / `ScalarUnavailable`),
  or `WithPullDirection` asked and the evaluator could neither prove an
  undercut nor prove there is none (`Undercut.Coverage == CoverageUndecided`,
  or `CoveragePartial` when some other face is confirmed) — or the body's own
  validity left undecided, the rule just below), `Violating` (a proven solid,
  but a spec a §2 option stated is proven to fail: `Wall.Assessment ==
  AssessmentViolated`, or `Undercut.Assessment == AssessmentViolated`), or
  `Unsound` (**proven** not a valid solid). Validity is decided first,
  before any quantity is read, which is what lets §1 key a region quantity's
  presence on it with no circularity: only a proven solid's quantities exist
  to decide `Sound` against `Violating` and `Suspect`. A body is never
  `Interfering` — interference is a property of a *pair*, not of a body.

  **Validity is a claim about the part, so it is held to the standard like
  every other answer: proven, or `Suspect`.** The predicate fields report the
  boundary the evaluator holds, and about *that* they are exact — a `Faceted`
  face is exactly the polygon it is; what it approximates is which surface it
  stands for (core §6.1), never what it is — so whether the held skin closes,
  pinches or crosses itself is a fact of data the evaluator possesses in
  full, a decided answer (core §6). But *this body is a valid solid*
  quantifies over the part that boundary stands for, exactly as
  `ConcaveRadius`'s `ScalarAbsent` quantifies over the part and not the
  survey: a sub-bound pinhole, pinch or graze is absent from the held boundary
  precisely the way a sub-chord dimple is absent from the concave-radius
  survey. The instrument that decides
  it is one the report already owns — the proof the undecided pair above
  reads, turned inward. The held boundary approximates the true one within a
  **proven** bound (the bound every vertex and facet reports, core §5.3: a
  `Faceted` evaluator's chord error, an `Exact` evaluator's zero), and a
  validity claim is proven exactly when the held geometry is **decisive
  beyond that bound** — when no true boundary the bound admits could flip
  the answer. Decisive against — a defect wider than the bound — is proven
  invalid, `Unsound`. Decisive for — the held skin clean, and its
  **self-clearance** — the nearest its skin comes to itself across space
  rather than along it — beyond the bound, leaving a sub-bound defect no
  room to hide — is proven valid. In between — a defect, gap or graze inside
  the bound — the question is undecided, and the body reads `Suspect`: not
  `Sound`, and not `Unsound` either, because nothing is proven wrong.
  The rule below is the design; for a faceted body the shipped decision is the held-mesh audit named at the end
  of this item. Predicate by predicate:

  - **watertight** — a hole in the held skin wider than the bound is a proven
    hole: no true skin the bound admits closes it. A held skin that closes,
    with self-clearance beyond the bound, is proven watertight: none the
    bound admits opens it. A sub-bound gap — or a seam sealed at a sub-bound
    near-tangency, where the true surfaces may part exactly where the facets
    met — is undecided.
  - **manifold** — sheets crossing at a shared edge by more than the bound
    are a proven non-manifold junction; a clean held skin with self-clearance
    beyond the bound is proven pinch-free; a junction or pinch inside the
    bound is undecided.
  - **self-intersection** — the held skin through itself deeper than the
    bound is proven self-intersection; self-clearance beyond the bound proves
    there is none; a graze inside the bound is undecided.
  - **`Lumps` and `Voids`** — a count is proven when every gap that separates
    and every neck or wall that joins clears the bound: pieces further apart
    than the bound cannot be one piece, a throat thicker than the bound
    cannot be a split, a cavity walled off by more than the bound cannot
    open to the outside. A sub-bound gap, neck or wall leaves the count
    undecided, and an undecided count is `Suspect` like any undecided
    answer: the reported `int` is the held boundary's, and the part's is
    the claim.

  **Unrun held checks.** An operation leaves each audit of its held mesh unrun
  (`agent-docs/command-api-design.md` §3.1). `topo.HeldCheck` holds one audit
  and keeps its first answer. A payload supplies its own through
  `topo.HeldChecker`, and `topo.Body.HeldChecks` lists the ones the body
  inherited. `runCommand` builds under `topo.WithAssumedChecks`, so meshing a
  body there records its checks instead of running them
  (`topo.SettleHeldChecks`). Each commit then gives the result those checks and
  the ones every consumed input carries, whatever its role, and every input
  it reads geometry from. A guide such as a mirror plane passes nothing on. A payload rebuilt
  from its record keeps its source's checks beside its own, because its own
  check reads other triangles.
  `verifyrun.BodyValidityEvidence` runs them. A refusal leaves validity
  undecided, because the check judged a held mesh. A contact that the body's
  own check proves of its own faces (`ErrDegenerate`) is proven invalid; an
  inherited one is not, because a later operation may have cut the fault away.
  A payload with an exact record can make its mesh for the first reader that
  asks (`agent-docs/sweep-design.md` §18.3). Its check is a `topo.NewMeshCheck`:
  the body does not rest on it, so `Verify` judges the body without it and
  postpones it, and a body rebuilt from the record does not inherit it. After
  `Verify`, the first reader that rests on the mesh runs the check
  and returns its refusal; `Tessellate` at `VerifyNone` states the mesh without
  proofs. A Boolean that took the mesh inherits the check, and
  `Verify` runs it for that result. Before `Verify` it counts as unrun.
  A retained edge blend holds one contact scan of its finished mesh: the facets
  it made and their neighbours against the whole mesh, and every facet it
  rebuilt against any separate part within the bounds
  (`agent-docs/modify-design.md` Part M §5.6).
  A proven contact of the body's own faces supplies the verdict and its message
  ahead of an inherited refusal.
  A chain of Booleans carries one check per step, each as costly as the step.
  `topo.InheritHeldChecks` therefore records, on each check an operation makes,
  the checks its result inherited. A body an operation builds from that result
  inherits those too, ahead of the new check. Once one of them refuses, the new
  check is moot for a body that holds both (`topo.HeldCheck.Moot`), and
  verification leaves it unrun. A body that holds a check without the refusal
  still has it run, whichever body `Verify` reads first: a retired operand keeps
  its own answer, and so does a transient placement, which carries only its
  payload's checks.
  `Verify`, `VerifyMotion`, `VerifyLinkage` and `VerifyJointBox` read under
  `topo.WithVerifying`, where `topo.SettleHeldChecks` runs the checks of a
  transient placed body too. Any other reader runs none. It returns a refusal
  already found, and otherwise answers for the body as built. The mesh proof
  readings claim passed checks, so root `readerMesh` withholds them until the
  checks have run. `Body.Tessellate`, `SectionOutline` and the point queries
  read through it. The last two need the proofs, so they refuse or stay
  undecided until then. `MassProperties` certifies occupied volume, so its
  mesh arms refuse until every check has passed (`massdispatch.provenMesh`).
  Its analytic arms read the record, not the mesh, and do not wait.
  `ContactPair`, `SweepPair`, `SweptBox` and the arms of `Body.Section` that
  cut the held mesh state a proof and have no undecided form for this, so they
  refuse the same way. All of them ask `topo.RequireHeldChecksPassed`: it
  returns `ErrUnsupported` while a check is unrun and the check's own error
  once `Verify` has found it failing. `SweptBox` waits because a bound may
  assume that an unrun check passes. A section read from a record or from a
  Boolean's operands does not wait. `dynamics` asks through these calls, and
  once more at its entry points: `World.Step` for every body of the world
  before it reads one, and `NewWorld` for each body it weighs, whose mass may
  come from a record.
  `parts` asks once per body, where it reads the body's faces or volume, through
  `internal/heldproof`, which reads `topo.HeldChecksPassed` as that gate does.
  A refusal already found is the error of `Check`, `Explode`, `Infer`, `Views`,
  `BOM` and `Summary.WriteMarkdown`. While a check is unrun, `Check` leaves
  every joint it judges undecided and states no measurement, gap or witness. One such body anywhere
  in the layout makes `Explode` withhold every path, blocker and distance
  (`agent-docs/parts-design.md` S10). `BOM` leaves the row's volume and mass
  nil and names the part, and `Infer` gives its measurement an infinite bound.
  `Views` describes the body as built. Calls whose result has no place for the
  state ask `topo.RequireHeldChecksPassed` and refuse: `Exploded.Hidden` for every
  body of the layout, `Set.Linkage` for the two bodies of a joint whose axis or
  slot direction it takes from the faces, and `Timeline.Sample` for every body of
  a world no step has advanced.
  `ProvePairSeparated` returns false while either body has an unrun check of
  any kind, and reads each check's answer and refusal together
  (`topo.HeldChecksPassed`).
  A mesh that a query itself builds at its caller's tolerance is no body's, so
  no later `Verify` could check it. `topo.SettleMeshChecks` runs its checks when
  the caller asked for the proof, and records them inside an operation. A body
  keeps the last such mesh with its checks (`topo.WithMeshChecks`,
  `topo.TessEntry.Checks`), and every cache hit settles them again.

  The chamfer and fillet cutter routes leave four kinds of check unrun: each
  cutter's crossing audit, the clearance of a partial, chain or saddle cutter
  from the rest of the body, that the Cut removed material, and the crossing
  audit of a blend built directly as a mesh (oblique boss fillet, cross-bore
  mouth chamfer, exterior collar fillet, native rim chamfer). A route with
  cutters puts their checks on its result's `HeldChecks`.

  Lofts and twisted sweeps leave their audits unrun too. `loftrecord.Payload`,
  `loftrecord.ChainPayload`, `twistsweep.Payload` and
  `twistsweep.CompositePayload` each supply their own check. A smooth,
  point-fed or face-fed loft and a shelled twisted sweep are faceted bodies,
  which have no check of their own: the builder puts it in
  `topo.Body.HeldChecks`, so a crossing reads undecided, not invalid.

  In the design, every predicate and both counts read the same instrument — the held
  boundary's own feature scale against its own proven bound — so one survey
  decides them together, and `Solid` is decided as their conjunction. An
  `Exact` evaluator's bound is zero and its boundary is the truth: it proves
  validity outright, every time. The design lets a `Faceted` evaluator prove it
  whenever the geometry is decisive, and on real parts that is the ordinary case,
  not the exception: §2's Ø20×10mm cylinder at a 1e-3 mm chord has a self-clearance
  of its own 10 mm height — four decades beyond the bound its facets carry —
  and is proven valid outright. What a faceted evaluator cannot do is what
  it never honestly could: read `Sound` over a seam its chord cannot resolve.
  The sub-bound pinhole, pinch or neck of a near-tangent boolean is an asked
  question it cannot answer, and it reads `Suspect` — nothing proven wrong,
  nothing proven right, which is exactly the rung's meaning.
  Payload verification §5/§6 defines the required local correspondence, the
  remote-feature set and the `2*delta` guard. Those are design only. The shipped
  faceted validity is the exact held-mesh audit, `verifyrun.BodyValidityEvidence`
  running `boundaryaudit.AuditSolidBoundary`, and it reads no feature scale
  against the bound.
- **`Report.Status`** is the document-level aggregate — over the bodies *and* over
  the pairwise results, which belong to no body. `Interfering` normally
  follows from a non-empty `Interferences` slice, and the two agree only
  because every interfering diagnostic today ships beside a row. A sheet
  proven to cross a solid's boundary breaks that coincidence: it is
  `Interfering` with `Interferences` left empty, since a sheet has no overlap
  volume for a row to carry. `aggregateStatus` scans `Report.Diagnostics` for
  any diagnostic whose own `Status` is `Interfering`, immediately after the
  `Interferences`-slice check, so worst-wins order is unchanged and the
  invariant that `Report.Status` is the worst `Diagnostic.Status` in the
  slice stays true even for this volume-less case.

**A wall is material between opposing skins, the allowance says how much
draft opposition tolerates, and the reading needs no probe.**
`Wall.Minimum` reads the body's maximal inscribed balls — every
ball that fits the material and can grow no further — and fit alone is not a
wall: no ball of positive radius fits a sharp convex edge, so a bare infimum
over fits reads zero on any body with one, and §6 would faithfully find a
plain 100 mm cube `Violating` against a 1 mm tool — a verdict about every
part's edges and about no part's walls. What discriminates is what a ball
touches. A ball **spans a wall** when two of its boundary contacts are
within the draft allowance α of diametrally opposite — `WithDraftAllowance`,
default 15° (§2), *within* inclusive as within tolerance is (§2): its
diameter then runs skin to skin — squarely at exact opposition, across the
lean when the contacts sit inside the allowance — and the material it fills
is a slab between two boundary patches that face each other. The
mid-plane ball of a 10×10×0.5 mm plate touches the two 10×10 skins at
opposite poles — it spans, and its 0.5 mm diameter is the plate's wall —
while a ball wedged near a cube's edge touches the two faces at points 90°
apart: those skins meet, they do not oppose, nothing lies *between* them, and
the ball spans nothing however small the edge starves it. In general the two
contacts of a ball inscribed in a dihedral of angle δ sit π − δ apart, so
the allowance is a line through the dihedrals: **a wedge of dihedral within
the allowance is a wall, beyond it an edge** — δ ≤ α spans, δ > α never
does, at every size the edge starves a ball to.

The allowance is the caller's spec (§2) because no line intrinsic to the
geometry separates a drafted wall from a shallow wedge — the **process**
draws it, and two cases bracket where it can sit. A 100 mm long,
20 mm tall wall, 1.0 mm thick at its base and drafted 1° — 1.35 mm at the
top, as every molded wall is drafted — is a wall by any process's lights,
and a 1.5 mm tool spec must find it thin: its skins' contacts sit 179°
apart, and a reading that demanded exact opposition would read the part
`Sound` against the tool that cannot cut it — the exact failure the
question exists to catch. A 60° chamfer is an edge
by the same lights, and the same tool must find nothing there: its
contacts sit 120° apart, and the balls its edge starves say how sharp the
edge is, not how thin any wall is. Between those brackets the geometry
offers no line, so the default is a convention the caller owns, with its
grounds stated (§2): 15° clears the heaviest real draft — single-digit
degrees, 0.5–3° as a rule, 5–7° on heavily textured mold faces — by a
factor of two, and sits a factor of four under the 60° chamfer. A process
whose deliberate wedges run finer — a knife ground to a 12° bevel — is
exactly a caller with a line of their own to state, and moving the line
moves only where wall ends and edge begins, never the reading's law. The
range cap is where opposition itself gives out: two
skins face each other only while their contacts sit past a right angle
apart, so α is legal on `[0°, 90°)` (§2) — and it is the cap, not the
default, that a square edge can never cross. A cube's edges are excluded
at every legal allowance; its only spanning ball is its center's, touching
two opposite faces 50 mm out each way: its reading is its own 100 mm slab,
and a 1 mm tool finds nothing to violate.

`Wall.Minimum` is the infimum of the diameter over spanning balls,
closed under limits: a family of balls whose contacts approach within-α
opposition contributes the diameter it converges to. On the drafted wall
the infimum is the base-tangent spanning ball, pinned by the two skins and
the base at once — diameter 1.009 mm, the base thickness read across the
1° lean — and against the 1.5 mm tool the interval rule below decides it
`Violating`. The closure is the knife edge's zero (§1): where two skins
meet at **tangency** — a wall ground out to nothing, a face running out
tangent onto another — the balls between the skins thin to nothing with
their contacts inside every allowance, zero included, and the infimum is a
genuine 0 on a body that is still a proven solid, decided thin against any
real tool by the interval rule below. A taper within the allowance pinches
the same way — a drafted wall run out to a sharp edge is a wall ground to
nothing, and reads 0 — while an edge of dihedral beyond α contributes
nothing however acute: its contacts hold π − δ apart at every size, short
of the allowance, so a 20° chamfer and a cube's edge are the same answer
at the default — *an edge, not a wall*. A caller whose spec is about the
edges themselves — a minimum edge angle, say — is stating a spec
`WithMinWallThickness` does not pose, and no option states, so no verdict
enforces it (§2): the allowance says where walls end, and demands nothing
of the edges beyond. And a body may have no wall at all: a regular
tetrahedron's inscribed ball touches its four faces pairwise
arccos(−1/3) ≈ 109.5° apart — the body's own 70.5° dihedral, read in
contacts — so nothing spans at the default, or at any allowance short of
that dihedral, and no family closes a limit: every skin meets its
neighbours and opposes none. The infimum is over nothing, and §1 carries
that answer as an explicit outcome: `Wall.Outcome == ScalarAbsent`, the
determination *no wall exists*, held to proof by the absence standard above. Bulk changes
nothing: an equilateral wedge prism 30 mm on a side and 80 mm long has its
side pairs at 60°, its caps at 90° to them, and its two parallel caps
beyond any inscribed ball's reach — no ball exceeds the cross-section's
8.66 mm inradius, so none touches caps 80 mm apart — no spanning ball
anywhere, nil, and no tool spec it can violate.

Worked, at the default α = 15° — spanning is contacts within 15° of
opposite, a dihedral of 15° or less:

| Body | nearest skins | contacts | reading | against the tool |
|---|---|---|---|---|
| 10×10×0.5 mm plate | the 10×10 skins, parallel | 180° | 0.5 mm | **`Violating`** vs 1 mm |
| 100 mm cube | opposite faces — its edges sit at 90°, past every legal α | 180° | 100 mm | `Sound` vs 1 mm |
| 100×20 mm wall, 1.0 mm base, 1° draft | its two skins | 179° | 1.009 mm | **`Violating`** vs 1.5 mm |
| 60° wedge prism, 30 mm side, 80 mm long | side pairs 120°; caps opposite but beyond any ball | — | nil — no wall | nothing to violate |
| regular tetrahedron | face pairs | 109.5° | nil — no wall | nothing to violate |
| knife edge | skins at tangency | → 180° | `Exact` 0 | **`Violating`** vs any tool |
| 100×100×0.001 mm sliver | the 100×100 skins, parallel | 180° | 0.001 mm | **`Violating`** vs any real tool |

The reading quantifies over inscribed balls, but everything it reads is the
boundary the evaluator holds, as with the undercut survey below. On analytic
faces the spanning survey is closed form: whether two of core §6.1's
variants oppose within the allowance across material, the ball between
them, and the meeting inside the allowance
that pinches a wall to zero are exact facts of the surfaces, so an analytic
evaluator decides the reading — and the absence — outright, the boundary
case included: a wall drafted at exactly α spans — within is inclusive,
above — and an exact evaluator reads its thinnest spanning ball like any
other wall's.

A ball of a radius up to 4·10⁻⁹ of the section's size cannot be told from
rounding, so the section survey (`internal/survey2d`) never measures one. It
answers `ScalarUndecided` where such a wall may exist (`wall_tiny.go`):
where an edge's end comes within 16·10⁻⁹ of the size of an edge that does not
end there, where the caps of a partial turn come that close at the section's
lowest point, and where a computed ball that small lies away from every corner.
A ball computed from three straight edges or corners counts only if all three
can touch it: any two of them lie at most its diameter apart, and they are not
two edges in different directions with their common corner.

A full turn's section is the meridian united with its mirror across the axis.
An arc whose recorded centre lies exactly on the axis (radial coordinate zero
with a zero bound) lies on one circle with its mirror, with the material on one
side, so no disk lies between the two and the survey generates no candidate for
that pair. A hollow sphere reads its shell thickness, a ball its diameter, a
hemisphere its angle-limit ball, and a ball cut flat at both poles the
separation of its flats. A centre the axis frame cannot prove on the axis, such
as one on a tilted axis or snapped onto it, keeps the pair, whose zero-width
candidate leaves the survey undecided (`Suspect`). For an undisplaced meridian
and exact cardinal axis, whole source arcs with the same exact centre and
squared radius share a carrier. Their original spans
and material sides remain in the survey. Unsupported arcs and uncertain axes
keep the per-walk carrier path.

The prism/revolve analytic survey streams each closed-form
candidate into validation instead of retaining the full cubic candidate set.
Its generation, validation, containment, and boundary scans share `Verify`'s
work counter, which checks cancellation at least every 256 candidate
operations; cancellation returns the context error from `Verify`, not a
`Suspect` report. The faceted wall survey is ray sampling and builds no
maximal-ball contact families; the certified family enclosure that would widen
held diameters by a boundary-displacement certificate is design only (payload
verification §10).
A family whose normal bounds admit both sides of the allowance it can neither
count as a wall nor dismiss — the at-allowance wall is that pair every
time, as the exactly-vertical wall is the undercut survey's undecided face
(below). The evaluator widens the reading's interval until it admits both
answers, and the interval rule below
does the rest — an interval that straddles the tool reads `Suspect`, the
honest verdict on a tessellated feather — or a wall drafted at the
allowance itself — whose facets really could lean
either way. And where dismissing the undecidable pair would leave no wall
at all, the two answers are a reading and an absence, no interval spans
them, and the absence standard above already holds: *no wall* is a claim
the survey cannot prove, and the body reads `Suspect` with
`Wall.Outcome == ScalarUndecided`.

**A spec is decided on the proven interval, never on the bare `Value`.** A
`Measurement` proves its truth lies in `[Value − Bound, Value + Bound]` (core
§5.3), and the comparison reads that interval, so it is total in three cases:

- **`Value + Bound < tool` decides thin.** Every thickness the interval admits
  is thinner than the tool, so the body is `Violating` — whatever the gate
  would say about the bound's size, because the `Bound` is a *proven* bound and
  a proven interval below the tool is a proven violation at any coarseness.
- **`Value − Bound >= tool` decides the spec met.** No admissible thickness is
  thinner than the tool — exactly tool-thick is not thinner — and the trust
  gate then judges the bound on its own terms, as it judges every bounded
  result: a wall proven thick by a coarse measurement is still a coarse
  measurement.
- **An interval that straddles the tool decides nothing**, and an undecided
  stated question is exactly what `Suspect` means: the measurement cannot
  answer the question the caller posed. It reads `Suspect` even when the bound
  passes the gate — the gate demands figures of the answer, the spec demands
  resolution at its own threshold, and near the threshold the second is the
  stronger demand.

Worked, at the default `rel = 1e-3`, against a 1 mm tool, on a body whose
every other answer is sound and in tolerance:

| `Wall.Minimum` | interval | the spec | the gate | body reads |
|---|---|---|---|---|
| 0.5 mm, `Exact` | [0.5, 0.5] | decided thin | passes — `Exact` | **`Violating`** |
| 0.2 ± 0.3 mm | [−0.1, 0.5] | decided thin | fails — 0.3 ≫ 2e-4 | **`Violating`** — a ±150% bound, and still a proven violation |
| 1.2 ± 1e-4 mm | [1.1999, 1.2001] | met | passes — 1e-4 ≤ 1.2e-3 | `Sound` |
| 1.2 ± 0.05 mm | [1.15, 1.25] | met | fails — 0.05 > 1.2e-3 | **`Suspect`** — thick, but not to the figures asked |
| 1.0005 ± 0.001 mm | [0.9995, 1.0015] | straddles | passes — 1e-3 ≤ 1.0005e-3 | **`Suspect`** — the straddle, not the gate |

The last two rows are the trust-versus-spec distinction the ladder keeps: an
untrustworthy measurement of a thick wall and a trustworthy measurement that
cannot resolve the threshold both read `Suspect`, while a proven-thin wall —
however coarsely proven — reads `Violating`, one rung worse.

The comparison and the gate read the same interval and cannot contradict each
other: neither reads the other's output, and both feed the same worst-wins
precedence below. The `Exact` zero-thickness wall — a knife edge on a body
that is still a proven solid, the only body that carries the reading (§1) —
is the sharp case: its zero `Bound` passes the gate at the noise floor as an
`Exact` answer passes everywhere (§5), and it is `Violating` — [0, 0] sits
below any real tool — so the gate's pass certifies the *measurement*, never
the part. An `Approximate`
zero at the floor lands the same way through §5's other arm: on a body whose
`D` is 1 mm the floor gate is `1e-12 mm` (§5), so a bound tight enough to pass
it puts the whole interval decades under any tool a caller would name —
decided thin, `Violating`. And a zero reported as `0 ± 5 mm` decides nothing
and fails the gate too: `Suspect` on both counts, because it is proven neither
thin nor thick. A trust-pass never implies a spec-pass, a spec-pass never
implies a trust-pass, and the rungs compose by precedence alone.

The other spec of §2 reads the same kind of interval, one dimension over —
and quantified over the face, because a face does not have *a* normal. What
core §6.1 defines is the normal **at a point**: `Face.NormalAt(p)`, a
`VecMeasurement` whose proven bound on an analytic face combines what that
face's closed form earns — zero where the evaluation lands on the exact unit
normal and the rounding it committed where it does not — with any proven
departure of the published tag from the surface it represents
(`agent-docs/modify-design.md` Part R §8.3). A `Faceted` face carries the facet's
honest tilt error, because a facet's normal is exact *for the facet* and
approximate *for the part the facet stands for*. A curved face sweeps a
**range** of normals — a single cylindrical, spherical or toroidal face
carries normals both with and against any pull — so membership is decided
pointwise first. The pointwise comparison reads the point's proven interval
exactly as the wall's does, and is total the same three ways: a point whose
whole interval **opposes** the pull — every direction the bound admits has a
component against it, short of exact antiparallelism — provenly opposes; a
point whose whole interval does not oppose provenly clears — exactly
perpendicular is not opposed, as exactly tool-thick is not thinner, and a
face exactly antiparallel everywhere (a flat base square against the pull)
SEPARATES under it rather than hooking it, the same strictness posture at
the interval's other end. Without that end carved out, every closed solid
would carry a support face reading as an undercut and the proven empty
all-clear this section promises would be unattainable on any solid. A point
whose interval straddles decides nothing. The face's membership quantifies those points — existentially for
the violation, universally for the all-clear, the proof always on the claim:

- **a face with a provenly opposing point is a proven undercut.** One point
  is enough, and by the surface's continuity it never comes alone: around it
  lies a region facing against the pull, material the pull cannot clear. The
  face is listed in `Undercut.Faces`, and a nonempty listing sets
  `Undercut.Assessment` to `AssessmentViolated`, making its body `Violating`
  exactly as a non-empty `Interferences` makes the report `Interfering` — at
  any coarseness, for the same reason a proven-thin wall does, because a
  proven interval on the wrong side of a spec is a proven violation. Listing
  is the honest unit: a spherical face that reaches past its equator against
  the pull provenly opposes there and is listed for that region — the claim
  is *this face has a proven undercut*, never *all of this face opposes*;
- **a face whose every point provenly clears is settled** — proven no
  undercut;
- **a face in between** — no point provenly opposes, some point straddles —
  **is undecided**: it is **not** listed (every listed face is a proven
  membership) and its body reads `Suspect`, an asked spec with a face the
  evaluator could not decide.

These outcomes compose per face. An undecided face does not remove another
face's proven listing, so a body with both is `Violating` by the report's
status precedence.

The quantifier costs nothing core does not expose: `Face.Surface()` (core
§6.1) is the surface the face publishes. On an analytic variant — a plane, cylinder,
cone, sphere or torus — whose geometry is its tag, the normal over the face's
bounded region is closed-form, so the survey of its range is exact and the
three-way answer is decided outright. A tagged analytic variant that is a
bounded stand-in widens that range by its proven departure and can leave the
three-way answer undecided (`agent-docs/modify-design.md` Part R §8.3). A `Faceted`
face is its held facets. The certified design reads, for each facet, the whole
range of normals of the true patch it represents instead of the held plane
normal, but that is design only (payload verification §8); the shipped faceted
pull survey is ray sampling (above).
The rule is the claim, not the algorithm — but everything it quantifies over
is a reading the evaluator holds. The boundary case is the vertical wall — a
face everywhere exactly perpendicular to the pull, draft angle zero. It
provenly clears: the pull slides along it, not into it, and the strictness
sits on the same side as the wall rule's — exactly perpendicular is not
opposed, exactly tool-thick is not thinner. An analytic vertical wall is
settled by the exact survey. A faceted vertical wall is settled only for an axis-square solid pulled
along a world axis; on other faceted bodies the ray sampling does not decide it
and the body is `Suspect`. A caller whose spec is a
positive minimum draft — not mere clearance — is stating a spec
`WithPullDirection` does not pose, and no option states, so no verdict
enforces it (§2): the draft *allowance* is no such spec — it says which
skins the wall reading counts as opposing (above), and demands nothing of
the pull. And `Undercut.Coverage == CoverageComplete` with an **empty**
`Faces` claims more than every held face settled — it is the absence answer
of the standard above, quantifying over the part and not the survey. Exact
analytic ranges prove it directly, and so does an axis-square faceted solid pulled
along a world axis. A missing or undecided range leaves `Coverage` at
`CoverageUndecided` (or `CoveragePartial` when some other face is confirmed)
and the body `Suspect`.

**On a proven-valid surface-extruded prism sheet, the membership rule above
reads the face's positive side (`agent-docs/surface-design.md` §2.3) in place of
outward-from-material, and nothing else about it changes.** A surface
result's positive side is the same vector a solid's outward normal would
have been, produced by the same code, so the pointwise opposes/clears/
undecided test, the exactly-perpendicular carve-out and the
exactly-antiparallel carve-out all transfer unmodified. `Coverage`
quantifies over the sheet's own published faces, which are its walls — a
surface result publishes no cap face at all, so there is no face missing
from that quantification for the sheet to be silently short on. A face's
proven opposing point still makes the body `Violating`: §6's `Violating`
rung is "a stated spec is proven to fail," and the spec `WithPullDirection`
states is about the geometric predicate — a face's positive side facing
against the pull — never about the presence of material behind it, so a
sheet's proven listing contributes exactly the rung a solid's does, through
the same `DiagUndercut`.

Aggregation is by **severity precedence — worst wins**:

**`Unsound` > `Interfering` > `Violating` > `Suspect` > `Sound`**

Read down, each rung concedes the one above: `Unsound` — some body is proven
not even a solid, and nothing about its region is measurable; `Interfering` —
no body is proven invalid, but the document claims the same space twice;
`Violating` — the document is coherent, but a spec the caller stated is proven
to fail; `Suspect` — nothing is proven wrong, and something is not proven
right; `Sound` — everything asked is answered, met, and trusted.

Concretely, `Report.Status` is:

| Condition | `Report.Status` |
|---|---|
| any `BodyReport.Status == Unsound` | `Unsound` |
| else, `len(Interferences) > 0` | `Interfering` |
| else, any `BodyReport.Status == Violating` | `Violating` |
| else, any `BodyReport.Status == Suspect` | `Suspect` |
| else, any `Interference.Volume` or `Clearance.Gap` beyond tolerance (§2), or any pair left undecided (the absence standard above) | `Suspect` |
| else | `Sound` |

The last rung is what keeps the tolerance gate **total**: a bounded result that
hangs off the `Report` rather than off a `BodyReport` is gated exactly as every
other is, so a `Clearance.Gap` measured far coarser than the caller's tolerance can
never sit inside a `Sound` report. (Interference is caught by the rung above it as
well, and `Interfering` is the worse verdict; the rule is stated over both so that
nothing in the report is exempt.) The same rung carries the undecided pair, and
that keeps the pair partition total: a proven overlap with bounded volume is
`Interfering`, a proven disjointness is the one silence a `Sound` report may
rest on, and a pair proven neither way is `Suspect`. A pair whose shared
interior is proven but whose complete overlap volume is not yet bounded is
unresolved interference: no row
is fabricated, and it is `Suspect` until interference §6's quantity proof
lands. Together with the `Suspect` rung above it, the
gate covers **every `Measurement`, every `VecMeasurement` and every `Box` the report
carries** — and per core §5.3 those are all of them.

`Report.Passed()` is true **only** at `Report.Status == Sound`;
`Unverified` is false. A body
proven invalid, a validity left undecided, an unresolved interference, a
stated spec proven to fail or left undecided, an asked absence left unproven,
an undecided pair, or an approximation coarser than the caller's tolerance —
on a body or on a pair — each make it false, even when the geometry "looks"
fine.
