# Loft Design

`Loft` builds a solid between two recorded planar profiles on distinct geometric planes,
ruled between corresponding boundary points, with no guide rail and no centerline. Companion to `agent-docs/api-design.md` (public surface,
"core §N"), `agent-docs/sketch-seam-design.md` (the recording IR both profiles are
authenticated into, "seam §N"), `agent-docs/evaluator-design.md` ("evaluator §N"),
`agent-docs/modify-design.md` (the receiver/refusal/result/downstream table
discipline and the build-time simplicity-audit pattern this document reuses,
"modify §N"), `agent-docs/spline-design.md` (the exactness-tier reasoning this
document's Table S row S3 follows, "spline §N"), `agent-docs/tessellation-design.md`
("tessellation §N"), `agent-docs/verification-design.md` ("verification §N"),
and `agent-docs/interference-design.md`
/ `agent-docs/clearance-design.md` (the staged-consumer precedent Table D follows).

`agent-docs/api-design.md` §8 includes Loft in the feature vocabulary and points here
for its scope. §15 records the companion contracts that keep the tree
consistent.

Five tables are normative, in the discipline `agent-docs/modify-design.md`
established:

| Table | States | Section |
|---|---|---|
| **P** | how the two profiles are paired into one correspondence | §3 |
| **S** | every refusal, once, with the existence test that picks its sentinel | §4 |
| **B** | the result: topology, faces, roles | §7 |
| **D** | one row per downstream consumer, and what it can prove today | §9 |
| **PC** | how two open chains are paired, and what has no counterpart | §16.1 |

## 1. Scope — the increment-1 case, deferred reach, and permanent exclusions

The target case, stated by the consuming project
(`fusion360-gear-generator`'s 3D proof stage): two profiles, each already
closed and valid per `sketch`, recorded on distinct geometric planes, with the
same topology (same loop count, same segment count per loop), no guide rail,
no centerline, ruled between corresponding points. A helical gear tooth is one
such loft (bottom tooth loop to a twisted top loop); a bevel gear is two;
herringbone and spiral bevel compose those. That consumer records a tooth
flank as a Tier A free-form curve (`agent-docs/spline-design.md` Table F), so
straight and circular rules alone do not cover the target case.

**Increment 1 admits exactly this shape, narrowed once more: every
corresponding segment pair MUST be same-kind — both `LineSeg`, both `ArcSeg`,
both `CircleSeg`, or both the SAME Tier A free-form kind
(`agent-docs/spline-design.md` Table F).** Any other pairing, including a
mixed-kind pairing or a same-kind pairing this evaluator has no construction
for, is `ErrUnsupported` at the call — Table S row S3. §3.2 admits, past this
increment, a line against a free-form segment and any two of a line, an arc and
a piece of a circle. A `LineSeg` pair walls
with an exact `Plane` (§5); a same-kind circular pair walls with flat
triangles over a chord chain built between the two recorded curves (§5.1) —
the held proof body is the resulting triangle mesh, and the
departure of that chord chain from the recorded arc or circle it approximates
publishes as a section displacement (§5.2), the same discipline
`agent-docs/prism-boolean-design.md` §7 and its Implementation notes already state
for a prism's re-expressed section. A same-kind Tier A
free-form pair walls the identical way, over a chord chain built between
stations placed at shared dyadic fractions of the span-index coordinate the
two curves' own Bézier span decompositions define, rather than a circular
walk (§5.1's free-form arm), and its departure from the two recorded curves
publishes as the same section displacement (§5.2). Same-kind is necessary
rather than sufficient for a circular pair: Table P row P5 also requires
two `CircleSeg`s to agree in walk sense. A certified whole-circle hole pair
may publish analytic rims and one curved hole wall under §18. Its held
triangle mesh and bounded mass proof remain the Loft representation.
A full-circle loop's
correspondence has exactly one segment (`record.go`), so its alignment offset
is confined to `[0, 1)` and forced to `0` (§3 S4): a rotated correspondence
between two full-circle loops is not reachable by this construction.

**Deferred reach, for reasons stated once:**

- **N-section lofts and guide-rail / centerline lofts.** Without a guide
  rail, ruling more than two sections needs an interpolation scheme this
  design has no closed-form, non-fitting answer for. The consumer does not
  need it either: a bevel gear is two 2-section lofts, not one 3-section
  loft. §12 defers this reach to PR 5; this design does not reserve a shape
  for it.
  `LoftSections` separately admits the exact positive homothetic
  three-section line class and an exactly identical curved-section class in
  `agent-docs/loft-sections-design.md`; the general case remains deferred here.
**Permanently out of scope, for reasons stated once:**

- **Other mixed-kind correspondence.** Past §3.2's pairs, two sides of different recorded kinds, such as an arc
  against a spline or two free-form kinds, have no parameter the record states that joins one to the other.
- **Reversed correspondence** (pairing segment `j` of one loop against
  segment `n-1-j` of the other). §3's alignment offset is a rotation only.
  Reversal changes which vertices are material-adjacent, which needs its own
  audit story; it is not needed for a twisted (rotated) top loop, which is
  what the target case is.

**`Loft` takes two closed profiles and always will. The OPEN sketch
chain uses `LoftChain`, a separate entry point, and §16 owns it** — how
Table P reads over two open walks, the one row that has no counterpart there,
the gate that replaces it, the refusals, and the staging. Everything §3
through §15 states about correspondence, construction, the crossing audit and
the published terms is what that section consumes; what it replaces is the
closed section alone.

`LoftFromPoint` is a separate solid operation over one exact apex and
one authenticated profile. §20 owns its fan topology and proof; it does not change this
section-pair correspondence.

## 2. Public signature and methods

```go
func Loft(d *Document, s0 *sketch.Sketch, p0 *sketch.Profile,
    s1 *sketch.Sketch, p1 *sketch.Profile) *LoftCommand
func (c *LoftCommand) Do(ctx context.Context) (*Body, error)

// Alignment records, per loop, which recorded segment index of the
// SECOND profile pairs with segment index 0 of the FIRST profile's
// corresponding loop. offsets[0] is the outer loop; offsets[1+h] is
// p1.Holes[h]. Omitting `Alignment` means every offset is 0 — the natural
// case where both profiles were authored with matching segment order (the
// gear generator's top loop is the bottom loop's own points, rotated).
func (c *LoftCommand) Alignment(offsets ...int) *LoftCommand

// Splits cuts recorded segments of either section (§3.1).
func (c *LoftCommand) Splits(first, second []LoftSplit) *LoftCommand

// SurfaceResult builds the wall set as a sheet.
func (c *LoftCommand) SurfaceResult() *LoftCommand
```

**A method is a method of `LoftCommand`, so no option value exists to be nil or foreign.** Table S row S11 is
retired.

**A second `Alignment` call replaces the first** (command-api-design M2): no call means every offset is 0, and
the last call supplies the whole per-loop payload.

**`Loft` also accepts `SurfaceResult`
(`agent-docs/surface-design.md` §3-§4).** It builds the wall triangles alone and
omits both section caps, publishing `Kind() == BodySheet` in place of a solid
loft, exactly as it does for `Extrude` and `Revolve` (`agent-docs/surface-design.md` Table W). Unlike
`Alignment`, a repeated `SurfaceResult` is the same as one call: an alignment
payload names one correspondence and a second call replaces it, while a
surface result is a single yes/no flag with nothing to replace
(command-api-design M2).

`s0`/`p0` is the **from** section (`capStart`); `s1`/`p1` is the **to**
section (`capEnd`) — the same naming Extrude already uses for its two caps.
Two sketches are required, never one, because `sketch.Sketch` has one plane
(core §7): an admitted loft between two non-coplanar sections needs two.

**Both profiles pass through the unmodified seam gates of core §7 / seam
design, independently, in argument order.** `p0` MUST be a current,
unaltered, valid profile of `s0`; `p1` of `s1`. A foreign boundary entity,
a stale snapshot, a non-matching snapshot, or an unrecordable `Partial`
fragment on **either** profile is the seam's own sentinel
(`ErrForeignProfile` / `ErrStaleProfile` / `ErrInvalidProfile` /
`ErrUnrecordableProfile`) — this document adds no new gate here, and states
it once rather than doubling seam design's text (Table S row S9).

No `Extent`, no `AngularExtent`, no `Axis` — `OpLoft` is neither linear nor
angular in the §8.1 sense, and core §6.2's "every other Op leaves both nil"
already covers it without amendment. `Step.Inputs` is empty: increment 1
introduces no body-relative stop, so a loft consumes and depends on no body.

## 3. Table P — pairing and correspondence

**The correspondence is fixed entirely from recorded structural data — never
by sampling a curve, fitting a transform, or a nearest-point search between
the two boundaries.** `agent-docs/api-design.md`'s hard rule against re-deriving a
2D answer, and the sibling rule that a decad-side check may only falsify an
upstream claim, both forbid inferring a correspondence sketch never stated:
decad reads the two `ProfileRecord`s' own segment order, and nothing else.

| P | Rule |
|---|---|
| **P1** | `p0.Outer` pairs with `p1.Outer`; `p0.Holes[h]` pairs with `p1.Holes[h]`, by **position** in the `Holes` slice — never by area, by nesting radius, or by any other geometric proximity |
| **P2** | `len(p0.Holes)` MUST equal `len(p1.Holes)`. A mismatch has no positional pairing (Table S, S1) |
| **P3** | For each paired loop, `len(loop0.Segments)` MUST equal `len(loop1.Segments)` — call it `n`. A mismatch has no one-to-one pairing unless the caller cuts segments to match (§3.1, Table S, S2) |
| **P4** | Within a paired loop, segment `j` of `loop0` (for `j` in `[0, n)`) pairs with segment `(j + offset) mod n` of `loop1`, where `offset` is that loop's entry in `Alignment`'s `offsets` (default 0) |
| **P5** | A paired segment's two sides are same-kind, both `LineSeg`, both `ArcSeg`, both `CircleSeg`, both the same Tier A free-form kind, or one of §3.2's pairs of different kinds (`agent-docs/spline-design.md` Table F). Any other pairing — another mixed kind, or same-kind at a kind this evaluator has no construction for — is `ErrUnsupported` (§1, Table S row S3). A same-kind `CircleSeg` pair MUST also agree in WALK SENSE: the two sides' recorded `CCW` flags MUST be equal, and a pair whose flags disagree is `ErrDegenerate` (Table S row S7's structural arm). A same-kind Tier A free-form pair uses the least common multiple of its two Bézier span counts as its shared station slot count (§5.1). §4's gate-order paragraph owns where each of these gates sits and what its phase can already have read |
| **P6** | Every loop's own walk direction is intrinsic to its own plane (outer CCW, holes CW, seam §2) and is never reinterpreted for the pairing: P4's ordinal rule pairs walk-position `j` to walk-position `j`, in each loop's own sense, regardless of how the two profiles' planes are posed relative to each other |

**A wrong alignment choice is not a silent wrong body.** If the caller's
`offset` (or a caller's two sketches drawn without a shared segment-order
convention) produces a twisted, self-crossing correspondence, §6's audit
proves the resulting walls cross and refuses with `ErrDegenerate` — the
audit is the safety net a fitting-based correspondence would not have needed,
and would not have had.

**Vertex pairing follows from segment pairing.** Since `loop0` and `loop1`
are each closed loops of `n` segments, segment `j`'s start vertex is shared
with segment `j-1`'s end vertex; pairing every segment pairs every vertex:
vertex `k` of `loop0` (the start of its segment `k`) pairs with vertex
`(k + offset) mod n` of `loop1`.

### 3.1 Splits: pairing sections of different segment counts

`Splits(first, second []LoftSplit)` cuts recorded segments of either section before Table P reads them, so
two loops that hold different numbers of segments can pair one to one. A `LoftSplit` names a loop (0 is the outer
loop, 1+h is `Holes[h]`), a recorded segment index in that loop, and strictly increasing fractions in (0, 1).

A piece is the same recorded curve over a sub-range of the segment's own `[TStart, TEnd]`, which is how a trimmed
fragment is already recorded, so a split changes no curve of any kind. A fraction `f` resolves to the parameter
`TStart + f·(TEnd − TStart)`, a float; the point the pieces share is the point the record denotes at that float
parameter. On a line the parameter is proportional to length; on any other kind it is a parameter of the curve. The
pieces follow each other in the loop's walk order, whichever way the range runs, and a closed kind keeps its winding.
`internal/loftsplit` owns the cut, and `loftrecord.FromProfiles` applies it to each recorded profile before the area
falsifier, the pairing gates and the build, so every later step reads ordinary records and no proof is written twice.
The split records are the payload's records, so placement and re-evaluation replay them with no option to carry.

- `Alignment` rotates the second section's split loop.
- A wall's `side(loop, cell, half)` role names the SPLIT segment index.
- A second `Splits` call replaces the first. An index outside its loop, fractions outside (0, 1) or not increasing,
  an empty fraction list, a segment split twice, and a fraction that rounds onto a neighbouring parameter are
  `ErrDegenerate`: they name no single intent.
- After the splits P3 and P5 apply unchanged. Loops still holding different segment counts are S2 and a pair still of
  different kinds is S3, both `ErrUnsupported`. A correspondence that twists is the crossing audit's S7, `ErrDegenerate`,
  exactly as for a wrong alignment, so a wrong split is never a silent wrong body.

Tests: `loftsplit` unit tests (sub-ranges of the same curve, reversed range, closed winding, no shared slices, each
gate) and `apitest/loft_splits_test.go`: a square to an octagon, a triangle to a hexagon, a rectangle to an L-shaped
section and cuts on the second section, each against the exact prismatoid volume; a half disc whose arc is one arc to a
half disc whose arc is two, against the frustum volume; fit-spline sections with a verified held mesh; each refusal.

Splits pair different counts. Which kinds may then meet is P5's (§3.2); an arc against a spline stays refused.

### 3.2 Pairs of different kinds

**A line, an open arc and a piece of a circle pair with one another.** A piece of a circle is a `CircleSeg` recorded
over less than a full turn, as `Splits` cuts one; a whole circle pairs with a whole circle alone. The two sides are
joined at equal shares of their parameters, which on a line and on an arc is the share of the length, so both
parameters come from the record. An arc against a piece of a circle runs the circular arm (§5.1); the two walk the
same way or the pair is S7. A line against either takes the curved side's station count `m` and is divided into `m`
equal parts. Station `k` of the line denotes the line at the exact parameter `TStart + (k/m)(TEnd − TStart)`, holds the
floats nearest it and charges their distance to `stationRound`. The line's sagitta and tangent energy are zero, and its
arc-length claim is the larger of the cell's length and the held chord's (`LoopPair.LineV`, `LineW`). Every such cell
is chorded: at equal parameters a point of the ruled surface `(1−r)·L(s) + r·C(s)` lies within the station
displacement plus the curved side's sagitta of the bilinear patch, which lies within `|T|/4` of the two triangles, so
§5.2's terms apply unchanged. A square lofts to a circle with one side of the square cut at its middle and the circle
at 1/8, 3/8, 5/8 and 7/8.

Tests: `apitest.TestRe8cf9eff9491be1c`, `TestRddc523c368f55551`,
`TestR55ed63b26de60514` and `TestR4d66b972f3f4272e`.

**A line against a free-form segment.**

A `LineSeg` pairs with one open free-form segment (`SplineSeg`, `NURBSSeg` with equal weights, or `FitSplineSeg`) in either
order. The line is lifted, for the pairing only, to the cubic Bézier span whose four control points are the exact rational
points the record denotes at the parameters `TStart`, `TStart + (TEnd − TStart)/3`, `TStart + 2(TEnd − TStart)/3` and
`TEnd`. That span is the line itself, at a parameter proportional to length, so the lift changes no curve and carries no
departure. The pair then runs the free-form arm of §5.1 unchanged: both sides are divided into the least common
multiple of their span counts by exact subdivision, and every cell is measured and bisected on both sides together. The
correspondence is by span index and parameter within a span, as for any free-form pair, never by arc length. The recorded
segments, the segment walks and every other reading (junctions, areas, roles) keep the `LineSeg`; only the station
generator reads the lifted walk (`boundarywalk.LiftedLineWalk`).

A line against a whole circle or a closed spline stays P5's refusal. The pair still spends the shared station cap (S15), so
two strongly curved pairs in one small loop can exhaust it; a line side adds no chord cells of its own, since it follows
the curved side's cells.

Tests: `apitest.TestR9e56b759467f0123` (a fit-spline arch against a straight chord, in both orders, with a verified
mesh).

## 4. Table S — refusals

The sentinel follows modify §1's existence test: **a body that does not
exist, at that correspondence, under any evaluator → `ErrDegenerate`; a body
that exists and this evaluator cannot build → `ErrUnsupported`.**

| S | The call asked for | Does that body exist? | Sentinel | Permanent from decad's side |
|---|---|---|---|---|
| **S1** | a hole-loop count mismatch (P2) | this evaluator has no positional pairing for it, though a smarter kernel could still loft a differing hole count by point-degenerate construction | `ErrUnsupported` | no — reach no increment in §12 claims |
| **S2** | a paired loop's segment-count mismatch (P3) | same — a smarter kernel could subdivide to match; this evaluator's ordinal correspondence cannot, and cuts only the caller names (§3.1) | `ErrUnsupported` | no — reach no increment in §12 claims |
| **S3** | a paired segment whose two sides P5 does not admit, or a same-kind pair whose kind this evaluator has no construction for — after this document, a free-form kind that does not reduce to Tier A (`agent-docs/spline-design.md` Table F). A same-kind `CircleSeg` pair whose two recorded `CCW` flags disagree (P5) is NOT this row's refusal: it is S7's `ErrDegenerate` under that row's STRUCTURAL arm, never its audit arm. §4's gate-order paragraph owns where both sit | yes for a mixed-kind pairing — the ruled surface exists; this evaluator has no exact construction for it. A same-kind non-Tier-A free-form pairing never independently reaches this test: every build reads its section's moments (`agent-docs/spline-design.md` Table C), so a Tier B or Tier C section refuses at spline design's own R10 and an `EllipticalArcSeg` section refuses at R2 before this gate has anything of its own left to decide | `ErrUnsupported`, this document's own sentinel for a mixed-kind pairing; `agent-docs/spline-design.md`'s own R10 or R2 sentinel for a same-kind non-Tier-A pairing, never a fresh sentinel of this document's own | yes for mixed-kind, §1 — the correspondence's own two kinds forbid it structurally. For a same-kind non-Tier-A pairing this document makes no permanence claim of its own, since the refusal is `agent-docs/spline-design.md`'s: permanent for an `EllipticalArcSeg` pairing (R2, §2.2), not permanent for a Tier B or Tier C pairing (R10, §8 — no longer standing once §10 P9 supplies that tier's moments) |
| **S4** | a `Alignment` payload of the wrong length, an offset outside `[0, n)` for its loop | no single intent | `ErrDegenerate` | yes, §2 |
| **S5** | `p0` and `p1` represent the same geometric plane, regardless of which in-plane origin or right-handed `U`/`V` basis each `PlaneRecord` uses | no — every wall vertex then lies in one plane, so the solid is provably flat: the tetrahedron-sum volume (§8) is a structural zero, not a computed one | `ErrDegenerate` | yes, §4 |
| **S6** | a wall or cap triangle that collapses (coincident vertices, zero area) — every collapse S16's one-sided chord cell does not already claim, in either of two arms: the RECORDED arm, where EVERY vertex the collapse consumes is a station §5.2 PINS (an untrimmed `LineSeg` pair's own endpoints; the two pinned ends of an `ArcSeg` pair recorded at ZERO RADIUS on BOTH sides), or the COMPUTED arm, which takes every other collapse — one over GENERATED station vertices alone (§5.1's Table C) rounding to the same float64, one whose two stations DIFFER in provenance, and a cap triangle collapsing over either | the RECORDED arm: no — the modification consumed the region, the same existence answer modify §5 test 1 gives an inside-out loop. The COMPUTED arm: this evaluator cannot tell, and the row therefore never claims non-existence, since the record states no coordinate for a COMPUTED vertex to be decided from | `ErrDegenerate` (RECORDED arm) / `ErrUnsupported` (COMPUTED arm) | yes, §4, for the RECORDED arm; no for the COMPUTED arm — a precision ceiling on this evaluator's float64 vertex table, the same reading S13 gives |
| **S7** | either of two arms: the STRUCTURAL arm — a same-kind `CircleSeg` pair whose two recorded `CCW` flags disagree (P5), decided from the two records alone (§4's gate-order paragraph places both arms) — or the AUDIT arm, where the crossing audit (§6) finds contact other than the pair's own expected contact, whatever §5.1's Table C gives it | no — a self-intersecting or self-touching shell bounds no solid, and an opposite-sense circular correspondence walls each side against the other's reversed walk, which is that same crossing | `ErrDegenerate` | yes, §6 |
| **S8** | the crossing audit's work passes a fixed ceiling (§6, §10): more triangles than its triangle ceiling, more enumeration work (the smallest of the sweep, grid and tree counts) than its pair ceiling, or more candidates — the box-overlapping pairs it will test pairwise, after the cap proofs — than that pair ceiling; each grows with the assembled triangle count `F` (§7), which a chorded pair grows past `2n` | this evaluator cannot tell | `ErrUnsupported` | no, §6 — a resource ceiling, not a shape rule |
| **S9** | either profile fails a seam gate (§2): foreign, stale, invalid, or an unrecordable `Partial` fragment | seam design's own answer, per profile | `ErrForeignProfile` / `ErrStaleProfile` / `ErrInvalidProfile` / `ErrUnrecordableProfile` | seam design's own answer, per gate; this document adds no permanence of its own (§2) |
| **S10** | a nil `*sketch.Sketch` or `*sketch.Profile` argument | no call at all | `ErrDegenerate` | yes, §2 |
| **S11** | retired: the option tier no longer exists | none | none | none, §2 |
| **S12** | ANY build — placed (`Transform`/`Copy`, §12 PR 2a), chorded (§5.1), or both — whose COMBINED proven volume allowance (§8) is not smaller than the held volume | yes — the body itself is sound; only its centroid's shift `epsV · R_c / clearance` (§8) has no positive `clearance` left to divide by | `ErrUnsupported` | no — a precision ceiling on this evaluator's centroid bound, not a shape rule |
| **S13** | a build whose lifted-and-placed coordinate, whose computed station coordinate (§5.1), or whose orientation anchor (§5), runs past the representable float64 range | yes — every input is finite (both records' coordinates, the plane origins, and a transform `r3` itself validated), and only decad's own float evaluation of the lift or the station computation overflows; a placed body is the rigid image of one this evaluator already built | `ErrUnsupported` | no — a range ceiling on this evaluator's float64 vertex table, not a shape rule |
| **S14** | ANY build for which a displacement term §5.2's table lists answers `+Inf`, decided in whichever of the two arms the gate-order paragraph below assigns that term | yes — the body exists; this evaluator cannot publish a finite certified enclosure for that term on this build | `ErrUnsupported` | no — an enclosure or numeric-range ceiling, not a shape rule |
| **S15** | the paired segments' actual chord cells exceed the shared station cap `stationCap(P) = min(max(512, 64·P), 8192)` while meeting the chord target (§5.1) | yes — the ruled surface exists; this evaluator cannot chord it inside its ceiling | `ErrUnsupported` (`freeform.ErrTooManyChords`, spline R8) | no — a resource ceiling, not a shape rule |
| **S16** | a chord cell (§5.1) whose two stations coincide on exactly ONE of the two sections. A cell collapsing on BOTH sections, and a collapsed cap triangle, are S6's two arms rather than this row, so every collapse is covered exactly once | yes — a collapsed piece is a recordable curve piece whatever the provenance of the two stations that produced it, and a point-degenerate correspondence is a body a smarter kernel could still loft; only the uniform two-faces-per-cell topology (§5) has no case for it | `ErrUnsupported` | no — an evaluator topology limit |

There is no S17: a Tier A free-form pair with unequal Bézier span counts is subdivided exactly (§5.1).

**S13 is `ErrUnsupported`, never `ErrNotFinite`.** Core §12 scopes
`ErrNotFinite` to a non-finite PARAMETER or a derived non-finite MEASUREMENT
or BOUND. A vertex coordinate is neither: every input reaching the lift is
finite and the derived measurement case is already the finiteness gate §8's
publication runs. The refusal states that this evaluator cannot hold the
body's vertex table in float64, the same reading spline design's R15 and R16
give a finite input whose derived magnitude runs off float64. **It is decided
before the first exact-rational lift.** §5's whole-shell orientation sum and
§8's accumulator both take every coordinate exactly, and the package's one
float-to-rational lift is defined only on a finite float, so a coordinate that
overflows must be refused while it is still a float.

**S6 is also reachable from a same-kind circular pair, and how many sides a
ZERO-RADIUS arc consumes decides which row answers.** A recorded `ArcSeg`
whose `Center`, `Start` and `End` are one point walks at radius zero, so
every station on that side lands on the centre. **A zero SWEEP is not the
trigger and cannot be one:** `internal/boundarywalk/walk.go` folds an arc's `math.Mod` sweep
into `(0, 2π]` by adding `2π` to a non-positive result, so coincident
recorded endpoints walk a FULL turn rather than none, and `record.go`
refuses `TStart == TEnd` outright. A zero-radius arc on exactly ONE side
collapses that side's stations alone, which is S16's one-sided chord cell and
`ErrUnsupported` — the correspondence denotes a point-to-arc fan, a body a
smarter kernel could still loft, and the gate order below reaches S16 first.
A pair zero-radius on BOTH sides collapses each of its cells on both
sections, and that is this row.

**Which arm a collapse takes is decided by §5.1's Table C, which states each
station vertex's provenance, and a cell whose two stations DIFFER in
provenance takes the COMPUTED arm.** The RECORDED arm needs EVERY vertex the
collapse consumes to be a coordinate the record states, so it is reached only
where every one of them is PINNED (§5.2's two kinds) — a zero-radius pair's
cell over two pinned ends, or a cap triangle over pinned stations alone.
ONE computed station is enough to leave that arm, because `ErrDegenerate`
claims no body exists under ANY evaluator and nothing here proves that of a
computed station: the record states no coordinate for it, its enclosure may
be read only as an enclosure, and the collapse would otherwise be read off
the held float64s — the same zero §5.2 refuses to grant from the shape of an
enclosure.

**A degenerate `LineSeg` pair and a zero-radius `ArcSeg` are both recordable
inputs, so the RECORDED arm covers live cases rather than hypothetical
ones.** `internal/sectionrecord`'s `ValidateSegment` checks a segment's points
for finiteness alone and `validateSegmentRange` refuses only an empty or
out-of-range span, so a `LineSeg` whose `Start` equals its `End` over
`[0, 1]`, and an arc whose three points coincide, each clear structural record
validation; on the recording path `seam.go`'s `segmentOf` copies
the endpoints verbatim, adding no length check of its own.

**A same-kind Tier A free-form pair reaches S6 too, through the computed
stations §5.1's free-form arm generates.** The rule (S6) is unchanged and the
arm that answers is the one the provenance paragraph above assigns; a chorded
pair only widens the set of recorded shapes that can reach it.

**S5 compares geometric planes, not `PlaneRecord` fields.** Its normal is
`U × V`; it refuses when the two normals are parallel and the displacement
between their origins lies in that plane. It returns `ErrDegenerate` before
construction for every coplanar section pair, even when their authenticated
records use distinct origins or bases.

**Gate order**, the same "ask what could be asked" discipline modify §4
states. **This paragraph is the single owner of where every gate sits
relative to construction and of what each gate's phase can already have
evaluated.** A site naming a gate's phase cites this paragraph and states no
phase of its own.

Pre-gates first (S10 nil check, S9 seam authentication of
both profiles — nothing downstream is safe to read before this), then the
shape gates that need only the two authenticated records (S1 hole count, S2
segment count, S4's PAYLOAD-SHAPE half — a wrong-length alignment or an offset
outside `[0, n)` for its loop — S3 segment kind,
S7's STRUCTURAL arm immediately beside them (a same-kind `CircleSeg` pair
whose two recorded `CCW` flags disagree, P5: one flag comparison over the
same two records S3 already reads), S5 geometric-plane coincidence, and, for
a chorded pair — circular or same-kind Tier A free-form — S15's station-cap
decision beside S14's DERIVATION arm below (§5.1) — all decidable without
building a single triangle), then construction (§5), whose
own first act is S13's coordinate-range gate on the anchor, on every computed station,
and on every placed vertex as it is emitted, then S16's
one-sided-collapsed-cell gate as stations are paired into chord cells, then
S14's CONSTRUCTION arm below, then the per-triangle existence gate S6 in
whichever arm the collapsed vertices' own provenance assigns it, then
S7's AUDIT arm with S8 beside it (§6) — the most expensive step, over
triangles already proven individually non-degenerate — and last of all S12,
which reads the COMBINED volume allowance §8 composes over that audited
triangle set and so cannot be asked before those measurements exist.

**S14 splits into two arms, the way S7 already does, because §5.2's table
lists terms of two kinds and no single phase can evaluate both.** A term is
judged in the phase that EVALUATES it — the earliest phase in which every
input its own arithmetic reads already exists — and the two arms together
cover every term that table lists, a term DERIVED from other rows included:

- the **DERIVATION arm** — record-only, decided beside S15 among the shape
  gates above. It asks whether the two authenticated records state every
  certified enclosure §5.2's table derives from them: the per-cell sagitta
  the walk-up compares against the chord target (§5.1), the per-cell
  `arcLenUpper_k` length/speed enclosure, the per-cell parameter-matched
  departure, the `circularEndpointInterval` enclosure a circular
  station's `stationRound` is measured against, and the exact `dyLerp` a
  trimmed `LineSeg` station's own `stationRound` is measured against. A
  candidate count whose certified sagitta has no derivation refuses here
  rather than walking on, and refuses before a single station is built. It
  also owns the DERIVED terms composed from those record-only rows alone —
  `sectionDelta`, the MAXIMUM of the per-cell sagittae, and
  `seamPerimeterUpper`, the SUM of the per-cell `arcLenUpper_k` over every
  cell of both cap loops. Beyond those, this arm decides DERIVABILITY and never a term's
  value; §5.2's table owns what each term's value is and what it is derived
  from;
- the **CONSTRUCTION arm** — decided after cells exist, since its terms read
  held coordinates rather than the record. It covers `maxTwistOffsetUpper`,
  the exact twist volume and first-moment corrections, the unsigned twist
  measure retained for tessellation's occupied-volume proof, the bilinear
  wall-area enclosure at each chorded cell's four held corners. These cannot
  be asked in the record-only phase at all: a cell's twist vector is a
  function of the vertex table, which does not yet exist there. It owns every remaining DERIVED term for the same
  reason, since each one's composition reads a held coordinate:
  `stationRound`, `liftAllow` and `placeAllow`, the `delta` over them, every kind's
  composed `matchedDelta`,
  `wallAreaUpper`, `wallLeg`, `skirtLeg`, `capAreaAllow`, the facet
  departure, and `Bounds.Bound`.

**A DERIVED term answers `+Inf` on its OWN saturation as well as by
inheriting one, and S14 reaches it either way.** `absSumUpper` accumulates
through `upRound` (`internal/proofbound/bounds.go`) and that file's product helpers round
outward at every step, so a composition of finite rows can itself run past
`float64`. S14's condition reads the term's PUBLISHED value and never its
inputs', so such a term refuses in whichever arm above evaluates it rather
than falling to neither.

**S14's scope is read off §5.2's table**, whose Refusal column names this row
on every term it reaches; the two arms above partition that column
completely, leaving no such term without a phase.

**A same-kind Tier A free-form pair reaches S14 only when one of its actual
certified terms answers `+Inf`.** `SpanSpeedUpper` supplies each free-form
cell's length/speed upper bound, and `SpanMatchedDeltaUpper` supplies its
native-parameter matched departure (§5.2). A finite pair therefore passes
S14 on those terms.

**A placement (`Transform`/`Copy`, §12 PR 2a) re-runs every
gate decided from the records rather than from the call — S1, S2, S3, S4's
payload-shape half, S5, S6, S7, S8, S12, S13, S14, S15, S16 — never a
reduced set of them.** The evaluator re-lifts both records under the
composed motion and rebuilds from scratch
(§7), so S6/S7/S8 are reachable from a placement too: the crossing audit
re-runs on the rounded vertex set every re-evaluation produces, and a
placement whose rounding closes a gap during this build is refused exactly as
a first build with the same geometry would be. S13 is judged on every build,
placement or first, since it reads the coordinate the lift emits rather than
the motion that produced it. S14, S15 and S16 are likewise decided fresh
on every build: the station generator (§5.1) reruns from the two records on
every re-evaluation, so a placement judges the identical station-derivation,
station-cap, and collapsed-cell questions a first build does.
**S12 is judged on every build, because its condition is on
the COMBINED proven volume allowance §8 composes and not on how the build was
reached** — so a chorded build reaches it under `r3.Identity()` too. §5.2's
table owns which terms that combination carries and when each is positive.

**S9 and S10 belong to the original call alone.** Each
judges an argument the caller passed to `Loft` — the two live
`*sketch.Profile`s and their sketches (S9), a nil argument (S10) — and a
placement receives none of them: the payload carries two already-recorded
`ProfileRecord`s and one normalized alignment slice, with no `*sketch.Sketch`
and no `*sketch.Profile` left to authenticate. So a profile that goes stale
after the loft is built refuses a FRESH `Loft` on that profile while
`Transform`/`Copy` of the already-built body still succeed,
which is the evaluate-from-the-record rule every other feature's placement
follows (`agent-docs/evaluator-design.md` §1).

## 5. Construction — held triangular walls and certified circular topology

**Every wall cell holds two flat triangles, split along the same fixed diagonal
`tessellate.go` already uses for a prism's lateral quad.** Ordinary Loft
publishes those triangles as its topology. Section §18 replaces the topology
of a certified whole-circle hole with one analytic wall and two circular rims;
its held triangles continue to carry the mass and tessellation proofs. The
local order below fixes the diagonal and roles. The cap seed plus whole-shell
rule that follows fixes outward winding.

For cell `j` of a loop — `V_j -> V_{j+1}` on `p0`, `W_j -> W_{j+1}` on `p1`,
at the index §7's grammar gives that cell, over stations already rotated by
§3's alignment — the quad `V_j, V_{j+1}, W_{j+1}, W_j` splits into:

| Triangle | Vertices | Contains | Role |
|---|---|---|---|
| lower | `V_j, V_{j+1}, W_{j+1}` | that cell's own `p0`-side cap-boundary entity (§5.1's Table C) | `side(i,j,0)` |
| upper | `V_j, W_{j+1}, W_j` | that cell's own `p1`-side cap-boundary entity (§5.1's Table C), reversed | `side(i,j,1)` |

**Seed cap winding from shared-edge adjacency before orienting the complete
shell.** Retain each `capEnd` triangle from `p1`'s triangulation. Reverse each
`capStart` triangle from `p0`'s triangulation by swapping its second and third
vertices. Every cap-boundary edge then opposes its incident wall edge.

**Orient the already coherent complete shell once after constructing every
wall and both caps.** Compute §8's signed tetrahedron sum from the complete
triangle set, using `p0`'s `PlaneRecord.Origin` as its fixed anchor. Its sign
is nonzero after cap seeding and S5–S7. Retain every triangle when the sum is
positive. When it is negative, reverse every triangle's winding, including
both caps, by swapping its second and third vertices. Never orient an
individual wall or cap after cap seeding. This deterministic whole-shell step
makes Table B, mass properties, and `Tessellate` receive one positively
oriented material boundary.

**§7's Table B owns a loft's `side(i,j,k)` grammar**, and evaluator §3 owns
the provenance-role mechanism that grammar instantiates.

**Every ordinary Loft wall triangle is exempt from evaluator §3's
adjacent-coplanar-side-face canonicalization**, and evaluator §3 owns that
rule. No wall triangle merges with its mate or with a triangle in another
cell. A wall quad is generally non-planar — `V_j`, `V_{j+1}`, `W_{j+1}`,
`W_j` lie in one plane only where the two recorded segments happen to be
parallel and equally posed — while a split collinear side can make triangles
from neighboring cells coplanar. The uniform two-face-per-cell topology keeps
Table B's roles and counts identical for every correspondence, so §5's
manifold argument and §6's adjacency checks read from recorded pairing alone
rather than from an accident of the caller's two sections.

**Every vertex position is `V = Plane.Origin + p.U * Plane.U + p.V *
Plane.V`, the identical single float64 evaluation Extrude already performs
for a cap vertex.** Topology §3 grants a zero bound to a vertex whose
plane-local coordinates come from the RECORD rather than to every vertex a
feature builds, and `p` here is the recorded section's own point, so a loft
vertex carries the same standing a cap vertex does. A station the walk
COMPUTES takes no such grant — a same-kind circular pair's and a same-kind
Tier A free-form pair's alike (§5.1), and a `LineSeg` end at a trimmed
parameter too; §5.1's Table C states each
station's provenance and §5.2's table states its displacement from the point
the record denotes.

**A placement is only one of three ways `delta` stops being zero** (§5.2's `delta` row owns its
composition and its zero condition). **Every consumer conditions on `delta > 0`, never on the body having been
placed**: a vertex position, an edge length, a face area, and each of the four body measurements carry `delta`
whenever it is positive, whatever made it so — an unplaced chorded body included (§8).

**Edges need no role mechanism of their own.** Selector.go's existing rule covers loft: "`CreatedBy` matches an
edge through its adjacent faces' `Origins()` — an edge carries no roles of its own." A loft's three edge
families — the cap-boundary entity on each side, the rung, and the diagonal — use it. §5.1's Table C states each
family's count, its provenance, and which faces share it.

Every edge of the result bounds exactly two faces — §5.1's Table C states
which two for each family — so the payload is manifold and watertight **by
construction**, the same structural claim modify §2 makes for a rewritten
prism section —
**once §6's audit has proven no two non-adjacent faces cross.**

**`Edge.IsConvex` keeps the walked-boundary meaning core §6.1 and evaluator
§3 already define; this document narrows nothing and amends nothing.** The
two edge families a loft introduces are both JUNCTION edges, and evaluator
§3's junction rule already equates a junction's walk turn with its material
angle, so the two readings agree there and a loft states only how the turn is
computed:

- a **rung** edge and a **diagonal** edge are decided by
  `orient3d(A, B, C, D)` on the edge's two incident triangles — `A, B` the
  shared edge, `C` and `D` the two apex vertices, `(A, B, C)` the first
  triangle's own outward-wound vertex order — the edge convex exactly when
  the sign is negative, putting `D` on the MATERIAL side of `ABC`'s plane
  (`OrientSign`'s own convention, `internal/proof/orientation.go`, is positive on the
  outward-normal side, so the material side is negative). This is the
  identical adaptive exact-orientation predicate
  `internal/proof/orientation.go` already implements for the mesh boolean's contact
  classification — reused here, not reinvented, because both faces are
  already exact `Plane`s, so the sign is always decidable without a
  tolerance. A prism reads its junction turn off the single recorded 2D
  section it sweeps rigidly (evaluator §3); a loft has two sections whose own
  corner turns can disagree at the same paired vertex, which is why it needs
  the predicate. A zero result retains a flat rung or diagonal as a decided
  non-convex edge: `IsConvex()` is false, `Convex()` does not select it, and
  `Concave()` does;
- a **cap-boundary** edge is a RIM edge, and takes evaluator §3's existing
  rim rule unchanged: a straight wall has no turn, so the edge takes the role
  of its loop — outer convex, hole concave. A loft therefore answers
  `Convex()` / `Concave()` on its rims exactly as a prism does, and `Concave`
  keeps picking a hole's rims (core §9).

**Every wall face is a `Plane`** (its `Frame` computed from its own three held
vertices — exact where the payload's own `delta` is zero, and within `delta`
wherever it is positive, whatever mechanism made it so (§5.2)), Exact by construction per core §6.1's surface-parameter
carve-out — the identical standing Extrude's `LineSeg` side walls already
have. That carve-out is what the vertices' own standing does not reach: the
SURFACE parameters are the exact answer for the vertices handed to them, while
the face's `Area()` and every vertex `Position()` on it carry `delta` (§8).
Cap faces (`capStart`, `capEnd`) are `Plane`s over a polygon-with-holes
region, exactly as an Extrude cap is. Each cap's tag is a plane through three held corners, and its `NormalRecord` states how
far that plane's normal is from the normal of the section's frame under the placement (`topobuild.PlacedFlatEnd`).

### 5.1 Chord chain for a same-kind circular or Tier A free-form pair

**A same-kind `ArcSeg` or `CircleSeg` pair walls with a chain of chord
cells, never with the single quad §5's table shows for a `LineSeg` pair.**
Each side of the pair is sampled into `m` chord cells; the chain's
consecutive stations pair into cells exactly the way two recorded endpoints
pair into §5's quad, and each cell still splits into the same lower/upper
triangle pair Table B (§7) already defines — the topology above is
unchanged, only the number of cells a paired segment contributes grows from
one to `m`. **A chord cell is its own Table B cell, so `side(i,j,k)`'s
grammar needs no chorded exception** — §7 owns that grammar, and this
section changes nothing there.

**Table C — what one cell contributes, and which entities the record
states.** Every cell of a loop contributes exactly the entities below,
whether it is a `LineSeg` pair's single cell or one link of a chord chain.
Each entity is RECORDED — the record itself states its coordinates — or
GENERATED — this build computed them. **This table is the single owner of a
cell's own entity inventory and provenance marks.** A site naming one of
these entities cites this table and states no per-cell count and no
provenance mark of its own. Every count over a whole LOOP or a whole BUILD —
`stations_i`, Table B's face counts, and `F` — is §7's, and this table states
none of them.

| Entity | Per cell | Provenance |
|---|---|---|
| lower triangle, role `side(i,j,0)` | 1 — `V_j, V_{j+1}, W_{j+1}` | GENERATED — the triangle is this build's own facet |
| upper triangle, role `side(i,j,1)` | 1 — `V_j, W_{j+1}, W_j` | GENERATED — same |
| `p0`-side cap-boundary entity | 1, held by the lower triangle and shared with `capStart`'s boundary | RECORDED for a `LineSeg` pair — the recorded `LineSeg` itself, no new edge at all. GENERATED for a chord cell — a chord joining that cell's two `p0` stations, which the record does not state |
| `p1`-side cap-boundary entity | 1, held by the upper triangle reversed and shared with `capEnd`'s boundary | same rule, on the `p1` side |
| rung edge `V -> W` | 2 — one at each of the cell's two station pairs, each shared with the neighbouring cell | GENERATED — no record states an edge between the two sections, whatever the provenance of its two endpoints |
| diagonal edge `V_j -> W_{j+1}` | 1, shared by this cell's own lower and upper triangle | GENERATED — same |
| station vertex, per side | 2 per side, each shared with the neighbouring cell | RECORDED for a PINNED station (§5.2's pinned list). GENERATED for every other station, a TRIMMED `LineSeg` end included. RECORDED is not by itself a zero `stationRound`: only the GUARANTEED-zero list (§5.2) is, and an untrimmed `ArcSeg`'s `t == 1` end is RECORDED yet displaced from the point the record DENOTES |

A cell's expected contact with another cell — what §6's audit admits and
refuses against — is the entity this table gives it, never a provenance mark
the audit decides for itself.

**`m` counts CHORD CELLS, and an OPEN side's station points are one more.**
`m` is `chordCount`'s own CHORD count, so a pair chorded at `m` contributes
exactly `m` chord cells to its loop. An OPEN side — an `ArcSeg`, or a
`CircleSeg` recorded over less than a full turn — holds `m + 1` station
POINTS: that side's own two END stations plus `m - 1` interior stations.
A pair at `m = 1` therefore has no interior station at all and walls with a
single cell, which is the case §8 and §12 both single out. **An end station
is not automatically a recorded coordinate**: a `CircleSeg` records no endpoint coordinate at all, and §5.2's
pinned list states which ends are read verbatim off the record. Wherever this document calls `m` a station count it names that
same chord-cell count, never the count of station points.

**A CLOSED side holds `m` CYCLIC station points, not `m + 1`, and its final
cell pairs the last station back to the first.** A `CircleSeg` recorded over
a full turn walks closed (`internal/boundarywalk/segment_walk.go`), and the station loop appends exactly
one point per chord cell and never the terminal one (`tessellate.go`),
because that point IS the walk's own first station. So a full-circle side has
ONE station where an open side has two ends, and `m` stations carry `m`
cells: cell `j` pairs station `j` to station `j + 1` for `j` in `[0, m-1)`,
and the last cell pairs station `m - 1` to station `0`. Every set derived
from a closed side's stations takes that CLOSED count; reading the open rule
there would count the walk's single start station twice and add a closing
cell between a station and itself. `chordCount` forces `n >= 3` on a closed
walk, so a full-circle pair's smallest chorded body is three cells over three
stations a side, and `m = 1` is reachable only on an open one. Table B's
`stations_i` (§7) counts CELLS, so it reads the same for either kind.

**Station generation reuses the existing circular-walk primitives, never new
trigonometry, and the value it walks up against is the CERTIFIED one.** The
loft runs `chordCount`'s own walk-up SHAPE, the identical closed-form
recompute-and-increment `Extrude`'s circular side walls already
use — evaluate the per-cell sagitta at a candidate station count, increment
until the value is at or below the target, so the depth is measured at every
step rather than sized from a rate. What it evaluates at each candidate is
§5.2's certified per-cell sagitta `s_k` over the record's own radius and
sweep enclosures, never the held float `chordCount` itself returns, which
§5.2's rounding rule states can decide a COUNT and nothing else. A candidate
count whose certified sagitta has no derivation refuses at Table S row S14,
in the arm and at the phase §4's gate-order paragraph assigns it.

**Shared station count, one target.** For a paired segment, each side's own
minimum station count (`m0`, `m1`) is walked up independently at the shared
target below, and `max(m0, m1)` SEEDS a joint walk-up: at each candidate
count from there, both sides' certified per-cell sagittae are recomputed and
the count increments until BOTH are at or below the target. The pair's `m`
is the count that joint walk-up settles on, and both sides are chorded at
it, so each side's own published sagitta at `m` is at or below the target it
is judged against — established by recomputing at the shared count, never
inferred from how either side's own minimum compared. This is what keeps the
two sides' station counts identical without loosening either side's own
bound, and it needs no monotonicity claim about the certified sagitta as the
count grows.

**The chord target and its constant.**

```text
chordTarget = ChordFraction * min(|area(p0)| / perimeterUpper(p0), |area(p1)| / perimeterUpper(p1))
ChordFraction = 2.5e-4
```

`agent-docs/loft-gear-bounds-design.md` §5 owns this rule and its derivation.
`area(p)` is the record's own region integral, the value
`momentinput.Profile.FalsifyLoftRecordedArea` already computes in `Loft`; the payload
carries the two integrals (`loftPayload.RecordArea`), so no evaluation
integrates a record a second time and a placement re-reads the same two
values. `perimeterUpper(p)` sums `PerCellArcUpper(seg, walk, 1)` over every
segment of every loop: the exact `circularLengthInterval` bracket for a
circular segment and the walk's own `lengthUpper` otherwise.
`StationCapGate` computes the target once per evaluation from those
values and the walks `ValidateLoftRecords` resolved, decides S15 against
it, and returns it to the station generators, so every pair is chorded at the
target S15 was decided against. A build with no chorded pair (`C = 0`) never
reads it. A target that is not a positive finite number — a perimeter bound
that overflowed — refuses `ErrUnsupported` at S14's derivation arm.

The target is a fraction of the section's own feature size `A / P`, so it
does not grow with the section's distance from the sketch origin or with
the radius of a gear one tooth belongs to, and a Tier-A free-form pair that
has no radius shares the identical rule (§12 reach). **The target is not a
caller option.** The export writer's chord tolerance is a tessellation render
knob; a loft's chording is TOPOLOGY — it decides the vertex set the payload
holds — so a caller-supplied tolerance would change body identity and demand
a wire field. The constant stays in source, and `LoftOpts` has no field for it (§10).

**The station cap and the ceiling it answers to.** A build's total station
count is capped by a function of its paired-segment count `P`,
`agent-docs/loft-gear-bounds-design.md` §7's

```text
stationCap(P) = min(max(512, 64·P), 8192)
```

(`loftmesh.StationCap`). The hard ceiling keeps the chord chain from being
what carries §6's audit past its triangle ceiling: §7's `F` is at most
`8·Σstations − 8`, and at `Σstations = 8192` that is the `8·8192 − 8`
triangles S8 refuses past before the audit lifts one. A build chorded too
finely therefore refuses as S15, carrying the chord-count message, rather
than as S8 carrying the audit-budget one: **the cap is the soft limit and S8
the hard one, and the two are never merged.** A record whose own
paired-segment count already reaches the cap is past chording altogether —
its `Σstations` is that segment count (§7) — and S8 is what refuses it,
exactly as for an all-`LineSeg` build.

**Allocating the cap.** `stationCap(P)` bounds `Σstations`, the total over
every loop (§7). Reserve one station for each of the `P` paired segments.
Each chorded pair then consumes its *actual* extra cells from the same
remainder, in record order:

```text
remaining = max(0, stationCap(P) - P)
allowance(pair) = 1 + remaining
remaining -= settledCells(pair) - 1
```

The settled count must not exceed its allowance. S15 names the pair that
exhausted the remainder and carries `ErrTooManyChords` (spline R8). Line
pairs consume only their reserved cell. A build with no chorded pair
(`C = 0`) never consults the cap: its `Σstations = P` is the record's own
count, and S8 is its only resource refusal. The allocation admits uneven
curves whenever their total fits; a bore circle need not fit the same share
as each shorter gear flank.

**The shared remainder cannot exceed the cap.** Each accepted chorded pair
consumes only its settled `m - 1` extra cells, so when `P < stationCap(P)`,
`Σstations = P + Σ(m - 1) ≤ stationCap(P)`. The arithmetic uses checked
paired-segment counts and a remainder bounded by 8192. When `P` already
reaches the cap, the remainder is zero and a chorded pair may settle at
`m = 1`, and S8 refuses the base count as for an all-line build.

**Deciding S15.** `StationCapGate` settles circular counts from the two
records before building stations and charges each against the shared
remainder. A same-kind Tier A free-form pair settles its count during its
dyadic station walk, so `PairRecords` charges all pairs in record order and
passes the current allowance into that walk. Running a second walk only to
learn its count would charge the records' free-form work counters twice.
`PairRecords` walks these pairs in batches on several goroutines
(`aheadWalks`), an identical pair once for both records, on copies of the
counters and under the allowance left when the batch starts. A walk that
succeeds gives the same stations and the same charges under any allowance it
fits. The record-order loop takes such a walk only when its stations and
charges fit what is left, and otherwise walks the pair itself, so every refusal
and every counter is the record-order one. A batch holds at most one pair per
worker and starts only when the loop reaches its first pair, so a refusal
wastes at most that one batch. No batch starts once the build is cancelled.
`ValidateRecordWalks` computes the free-form segments' arc-length brackets the
same way before it walks them in record order (`aheadLengths`): those walks
run on copies of the counters and only fill `freeform`'s bracket cache. Neither
step starts a goroutine under two workers, and neither starts a batch once the
build is cancelled.
The generator refuses S15 when its proven lower bound on cells exceeds its
allowance; a circular pair refuses when its settled count does. S14 still
refuses a non-finite sagitta, speed or matched-departure bound, and S16 waits
until every loop's stations exist. The 8,192 hard ceiling above applies to every accepted chorded build.

**A same-kind Tier A free-form pair walls the identical chord-chain
topology above, over its own station rule.** Every construction fact stated
so far in this section — the diagonal split (§5), Table B's cell shape (§7),
the chord target, and the station cap — is unchanged for a free-form pair;
only the RULE that places its stations differs from the circular walk-up.

- **The station coordinate is the normalized concatenation of the two
  chains' span-LOCAL parameters, read from the record alone.** Each side of
  a same-kind Tier A free-form pair reduces to its own chain of
  `bezierSpan`s (`agent-docs/spline-design.md` §5.1). Their counts may differ;
  exact de Casteljau subdivision refines each original span into equal
  local-parameter parts until both chains have `spanCount = lcm(n0, n1)`
  slots, distinct from this section's chord-cell count `m` above. Slot `q`
  of `spanCount` (`q` in `[0, spanCount)`, a letter chosen to collide with
  none of §7's `side(i,j,k)` indices) takes one span by INDEX: that span's
  own local parameter `[0, 1]` — the parameter its de Casteljau bisection
  below already walks — is laid onto the shared coordinate's slot
  `[q/spanCount, (q+1)/spanCount]`, so every slot boundary is a coordinate
  value `q/spanCount` and coincides with a cell boundary by definition.
  **Which span slot `q` takes is decided in the side's RECORDED WALK ORDER,
  and the bullet below owns that mapping.** **This coordinate is NOT the
  recorded parameter domain, and
  nothing here maps through one.** The Bézier conversion
  (`agent-docs/spline-design.md` §5.1) promises one Bézier per nonempty knot span
  and returns a `[]bezierSpan` of control points with the recorded knots
  DISCARDED (`internal/splinebezier/bezier.go`'s `FreeformBezierSpans`), so the converted
  chain carries no knot values at all: the coordinate is defined by span
  INDEX and the recorded knot spacing never enters it. Unequal recorded
  intervals are therefore admissible and stay so under this rule —
  `internal/sectionrecord/validate.go`'s `validateNURBSSegmentContent` tests a recorded knot vector
  for finiteness, monotonicity, clamping, a nonempty knot domain and
  `agent-docs/spline-design.md` Table R's R12 continuity rule and for nothing
  else, never for equal spacing, and a `FitSplineSeg`'s `Params` are
  cumulative chord length, unequal by construction.

- **Slot `q` takes natural span `q` on a FORWARD side and natural span
  `spanCount-1-q` at local parameter `1-u` on a REVERSED one.** A recorded
  free-form range states its side's walk sense in the ORDER of its two ends:
  `RecordProfile` swaps `TStart` and `TEnd` whenever `sketch`'s walk runs
  against the entity (`internal/sketchrecord/record.go`), so `TStart > TEnd` says this side is
  walked against its curve's natural sense. `agent-docs/spline-design.md` §2 states
  a recorded free-form range is always `[0, 1]` or `[1, 0]`, so those two
  orders are the whole space this rule maps over, and `record.go`'s
  `validateSegmentRange` admits both — it refuses a non-finite end, an end
  outside `[0, 1]` and an empty range, and tests the two ends' ORDER for
  nothing. The conversion does NOT apply that order:
  `internal/splinebezier/bezier.go`'s `FreeformBezierSpans` returns its spans in
  NATURAL order together with a `reversed` flag, because
  `clampedBezierSpans` slices control points in ascending index order
  whatever the recorded range says, and every consumer applies the flag
  itself — `freeformEndControls` and `freeformEndTangents` each do. So does
  this rule: on a FORWARD side (`TStart < TEnd`) slot `q` takes natural span
  `q` at local parameter `u`, and on a REVERSED side (`TStart > TEnd`) slot
  `q` takes natural span `spanCount-1-q` at local parameter `1-u`. **The
  shared coordinate above, each cell's two endpoints, and every station
  point below are defined AFTER that transformation, over the walk-ordered
  chain and never over the natural one.** The per-cell sagitta (below) is
  unaffected by it — reversing a span's control-point order leaves the
  control-point SET, the chord segment `P_0 P_p` joining its two ends, and
  every distance between them identical — so the transformation changes the
  ORDER stations are visited in and nothing else.

- **Both sides' slot 0 lands at the same end of the pair, so the free-form
  arm needs no walk-sense gate of its own.** Under the mapping above a
  side's coordinate `0` IS that side's recorded walk START — natural span
  `0` at `u = 0` forward, natural span `spanCount-1` at `u = 1` reversed,
  which is the very control point `freeformEndControls` reports as that
  segment's start — and its coordinate `1` is that side's recorded walk END.
  §3's vertex pairing already pairs segment `j`'s walk-start vertex on `p0`
  with its paired segment's walk-start vertex on `p1` (P4, P6), so the two
  sides' slot 0 ARE that pair's own two paired endpoints, whichever side the
  record reversed, and the far end of slot `spanCount - 1` is that pair's
  other paired endpoint on each side.
  This is why P5 carries a walk-sense requirement on a same-kind `CircleSeg`
  pair and none on a same-kind Tier A free-form pair: a `CircleSeg` records
  no endpoint at all and states its sense only in a `CCW` flag, which is
  what S7's structural arm exists to reconcile, while a free-form side
  states its sense in the ORDER of its own recorded range and this rule
  reads that order directly.

- **Unequal span counts use a common subdivision.** For original counts
  `n0` and `n1`, choose `spanCount = lcm(n0, n1)`. Divide every original
  span on side `k` into `spanCount/nk` equal pieces by exact rational de
  Casteljau splitting. The original span-index coordinate stays the
  correspondence rule: subdivision changes only its representation, not
  either curve or its parameter mapping. Both refined chains then have the
  same slot boundaries. Before subdivision, reject a common count above
  its current station allowance as S15, with checked arithmetic. The record's
  free-form work counter charges each split before it runs (spline R7).

- **The shared station set is chorded at shared dyadic fractions of that
  coordinate, one cell per slot to start.** Seed one chord cell per slot —
  `spanCount` cells over the `spanCount` shared slots, each holding each
  side's own walk-ordered span (above) — and read that seed's own station
  points off the open/closed accounting stated
  above for the circular arm, which governs a free-form side unchanged and
  is restated nowhere here. Measure that cell's own sagitta (below) and its
  parameter-matched departure (`SpanMatchedDeltaUpper`, §5.2's `matchedDelta`
  row) on BOTH sides; bisect any CELL whose measured sagitta or matched
  departure on either side exceeds the chord target (below), replacing it
  with its two dyadic children; repeat, measuring the new cells, under the
  station cap (below). The accepted cell's matched departure is the value
  §5.2's row records for it, so every free-form cell's matched departure is
  at or below the target. A sagitta under the target bounds the matched
  departure by no fixed factor — a span whose control points all lie on its
  chord has sagitta 0 and a matched departure as large as the chord allows —
  so bisecting on the sagitta alone would leave that departure unbounded
  (`agent-docs/loft-gear-bounds-design.md` §5). **Because the
  bisection is dyadic and is applied to the CELL rather than to one side,
  the two sides carry an identical station set by construction** — a
  bisected cell replaces ONE cell on BOTH sides at once, at the identical
  dyadic fraction of the shared coordinate, so no cell can be split on one
  side and left whole on the other. This is the reason the two sides'
  station counts agree at every step, not an assumption checked after the
  fact.

  **Measure-then-bisect is required here, not merely chosen.**
  `agent-docs/spline-design.md` §6.1 states the rule this construction inherits:
  "NEVER size a depth from a rate." A station generator that estimated the
  sagitta at one bisection depth and multiplied by a fixed per-level factor
  would publish a width the enclosure was never measured to reach — the same
  failure §6.1 forbids for an arc-length bracket. So every candidate cell's
  sagitta (below) is RECOMPUTED at its own dyadic depth before the loop
  decides whether to bisect it again, and the reported `s_k` (§5.2) is that
  measured post-subdivision enclosure, never an assumed rate.

- **Which sagitta.** The per-cell sagitta is `agent-docs/spline-design.md`
  §6.2.1's control-point-to-chord-SEGMENT distance, measured over that
  cell's own dyadic sub-span's control points and outward-rounded
  (`RatSqrtUp`, the same helper the circular arm's arc-versus-chord bound
  rounds through). §6.2.1 states — and this construction relies on it rather
  than restating it — that distance to the chord's carrier LINE is a
  different, smaller quantity that does not bound the sagitta, and that the
  parametric deviation `|C(t) − L(t)|` is a different, LARGER quantity the
  control points do not bound on a rational span; neither stands in for the
  chord-SEGMENT distance this row publishes.

**Every station is an exact rational point ON the curve, never a solve, a
fit, or a search.** A dyadic sub-span's endpoint is produced by exact
midpoint de Casteljau bisection over the sub-span's own control points
(`agent-docs/spline-design.md` §5.1), which interpolates the curve exactly at that
parameter — the same exactness the sub-span's own endpoints already carry as
Bézier control points. That exact rational endpoint is rounded ONCE into the
plane-local `Point2` the station holds, and lifted ONCE through the plane's
frame into world space (§5's single-lift rule) — never a second float
evaluation of the same curve, and never re-derived from a fit or a numerical
root.

**The chord target is the same one the circular arm already uses.** §5.1's
chord target above reads the two sections' areas and perimeter bounds, and a
free-form segment contributes to both like any other segment: its exact area
integral and its walk's `lengthUpper`. That is what lets a free-form pair,
which has no radius at all, share the identical rule and the identical
`ChordFraction` constant: the target is a property of the two SECTIONS,
not of either curve's own parameterisation.

**The station cap applies unchanged to free-form pairs.** Their dyadic walks
consume actual settled cells from the same remainder as circular pairs.
A free-form pair that cannot meet the chord target inside its current
allowance refuses S15 with `ErrTooManyChords`.

**The work budget charges both records' existing free-form work counters,
and mints no fresh one.** The station generator's exact-rational de
Casteljau bisections and sagitta measurements are charged against
`agent-docs/spline-design.md` §5.2's `freeformWork` counter on each side's own
record — the same counter `freeformBezierSpans` and the record's other
free-form passes already spend, never a counter of the station generator's
own. Public `Loft` raises each counter before its first area integral to
`loftmesh.StationWorkLimit(spent, P)` = `max(FreeformWorkLimit, spent + 8192·stationCap(P))`,
with `P` read from the authenticated first record's segment counts and `spent`
the counter's total at the raise. `ValidateLoftRecords` raises fresh counters on
re-evaluation before resolving walks. The ceiling is at most `2^20 + 2^26`
(`agent-docs/loft-gear-bounds-design.md` §7) and covers area integration, walk
length brackets and station work. An exhausted counter refuses
`ErrUnsupported` at spline design's own R7, decided the moment the charge
would exceed that ceiling, never a silent fallback to an uncharged pass.
Charging the two records' own
counters, rather than minting new ones for the station generator, is what
keeps a build's total free-form work bounded across every segment a loft
converts — the same discipline `agent-docs/spline-design.md` §5.2's own "the
exact-rational counter is the RECORD's, not each segment's" rule already
states for every other free-form pass over that record.

### 5.2 The published displacement terms and their provenance

**Every displacement term this document publishes is listed once, in the
table below, with the quantity it bounds, the certified enclosure it is
derived from, the site that PROVES it dominates that quantity, the direction
it rounds, and what it does when that enclosure is underivable.** A site
naming one of these terms cites this table and states no condition of its
own.

| Term | The quantity it bounds | Certified source | Derivation | Rounding direction | Refusal |
|---|---|---|---|---|---|
| **`placeAllow`** | a LENGTH: the world-space displacement of one held vertex from the point the composed rigid motion denotes for it | `internal/proofbound/bounds.go`'s `RigidRoundAllow`, read at the pre-transform lifted point's own magnitude and the composed translation's magnitude — never at the result's, since that is where a general rigid motion's rounding is actually committed | `RigidRoundAllow`'s own doc comment (`internal/proofbound/bounds.go`), which derives a rigid motion's committed rounding at those pre-transform magnitudes; this document proves nothing of its own here | outward, inside `RigidRoundAllow`'s own rounding | exactly zero when the accumulated motion is `r3.Identity()`, decided by exact struct comparison and never by a tolerance. **That test is what UNPLACED means** wherever this document or a companion says it of a loft: a build is unplaced exactly when its accumulated motion is `r3.Identity()` — an identity `Copy(body).Do(ctx)`, which runs `copyBody` and so `copyUnder(ctx, r3.Identity())` (`document.go`), included — and never by whether a placement call was made. This row owns that definition, and every site conditioning on an unplaced loft points here. A lifted or placed coordinate past the float64 range is Table S row **S13**, not a published bound |
| **`liftAllow`** | a LENGTH: the world-space rounding one held vertex commits as its plane-local station lifts through its own section's frame, `origin + u·U + v·V`, before any placement | `internal/loftmesh/assemble.go`'s `FrameLiftRoundAllow`, read per section at the largest plane-local station coordinate and at the frame origin's own magnitude; the build-wide value is the larger of the two sections' | `internal/proofbound/bounds.go`'s `RigidRoundAllow`, whose doc comment owns the plane-frame-lift reading: every intermediate of `Frame.ToWorldUV` stays under the origin's magnitude plus twice the station's, and its two products and two sums per coordinate round there. The point a station denotes is that same sum over exact rationals, so the held lift sits at most this far from it | outward, inside `RigidRoundAllow`'s own rounding | exactly zero only where the frame has `U = (1,0,0)`, `V = (0,1,0)` and an origin whose X and Y are both zero, decided by exact comparison: every lifted coordinate is then the station's own coordinate or the origin's Z verbatim. An axis-aligned frame whose origin sits off the Z axis is charged, since `origin.X + u` rounds. The analytic builders charge the same lift per vertex with `proofbound.ExactFrameLiftRound` (evaluator §5); a loft charges it as this one envelope, and the placement apart as `placeAllow`. A loft on any other plane publishes a positive `delta` even unplaced |
| **`stationRound`** | a LENGTH: the world-space displacement of one held station from the point the record denotes for it, over EVERY station the record does not itself state at that parameter — a circular-walk station; a same-kind Tier A free-form pair's own dyadic station (§5.1's free-form arm); a `LineSeg` end at a TRIMMED parameter, which `momentregion.Lerp2` evaluates in float instead of reading a recorded `Point2`; and an untrimmed `ArcSeg`'s `t == 1` end, whose coordinate the record states verbatim while DENOTING a different point there | `extrude.go`'s `circularWalkEndBound` over `internal/momentregion`'s `circularEndpointInterval` — a `CircleSeg`'s exact rational turn through `quarterTurnSinCos` / `turnSinCosInterval`, an `ArcSeg`'s `RatSqrtDown` / `RatSqrtUp` radius and `Atan2Interval` swept angle — carried into world space by `internal/proofbound/bounds.go`'s `WalkEndBoundAllow`. For a trimmed `LineSeg` end, `extrude.go`'s `lineWalkEndBound` over `internal/proof/dyadic.go`'s `DyLerp` — the exact dyadic lerp of the two recorded endpoints at the recorded parameter, which is the denoted point itself rather than an enclosure of it — carried into world space by that same `WalkEndBoundAllow`. For an untrimmed `ArcSeg`'s `t == 1` end, the ARC-END RADIAL RESIDUAL `abs(abs(End − Center) − abs(Start − Center))` over `internal/freeform/spline_length.go`'s `RatSqrtDown` of the two exact squared distances `exactCoordinateDelta` states from the record, read in the section plane, where the pin already puts the held station on the recorded coordinate and no frame step can grow it. For a same-kind Tier A free-form station (§5.1's free-form arm), the exact rational dyadic sub-span endpoint the station generator's own de Casteljau bisection produces, rounded once into the plane-local `Point2`, whose lift is the `liftAllow` row's — no certified interval at all, since the station IS the exact point the curve denotes rather than an enclosure around it | this section's computed-station paragraph: ONLY the point the record denotes lies in that enclosure. The held station is an independent `math.Sincos` evaluation (`circularWalk`) and can sit OUTSIDE it, so the enclosure's own width bounds nothing here. `IntervalFloatError` measures the OUTWARD GAP from the held station to the enclosure — `max(\|held − lo\|, \|held − hi\|)`, which dominates the held station's distance from EVERY point of that interval and so from the denoted point wherever in it that point lies — and `WalkEndBoundAllow` carries that gap through the payload's ORTHONORMAL frame without growing it. The trimmed-`LineSeg` arm needs no enclosure step: `lineWalkEndBound`'s own doc comment states the denoted point exactly as `dyLerp`, and `DyRoundedFloatError` reports the held `momentregion.Lerp2` float's own per-component gap from it. The arc-end radial arm needs none either, and its own proof is `loftmesh.ArcNaturalEndRadialUpper`: `circularEndpointInterval` (`internal/momentregion`) takes the denoted curve's radius from `Start` ALONE, so the point the record denotes at `t == 1` sits at `Start`'s radius and `End`'s own angle, exactly the radial residual away from the recorded `End` the pin holds — and nothing certifies that residual zero, since `sectionrecord.ValidateSegment`'s `ArcSeg` arm (`internal/sectionrecord/validate.go`) tests finiteness and the range alone and `sketch`'s own arc-radius constraint holds to solver tolerance (`agent-docs/sketch-seam-design.md`). The free-form arm needs no enclosure step either: exact midpoint de Casteljau bisection interpolates the curve exactly at the sub-span's own endpoint, so the only displacement this row charges is the single rounding of that exact rational into `Point2` | outward at every step: `IntervalFloatError` takes the FARTHER of the held station's two gaps from the enclosure's ends, `WalkEndBoundAllow` widens the wider plane-local component through `radius3D`, and `DyRoundedFloatError` rounds the trimmed-line arm's gap out the same way. The arc-end radial arm divides the EXACT squared-radius difference by a rounded-DOWN sum of the two radii and rounds the quotient out through `RatFloatUp`, so every step of it errs upward. The free-form arm rounds outward at its one rounding, `Point2`'s, with no interval to widen. The build-wide value is the MAXIMUM over stations and never a sum, for the reason this section's `delta` paragraph gives | `+Inf` wherever the record cannot state the enclosure, cannot state a trimmed `LineSeg` end's own lerp as a rational, or — for a COMPLETED free-form station — its displacement enclosure is underivable or non-finite, refused `ErrUnsupported` at Table S row **S14**. Free-form station generation that exhausts its exact-rational work budget before producing a station refuses earlier at spline design's own R7 and never reaches S14. Exactly zero at the GUARANTEED-zero stations (the guaranteed-zero list below), and only there is zero guaranteed by kind. A computed station whose own arithmetic happens to be exact — a trimmed `LineSeg` end whose `momentregion.Lerp2` reproduces `dyLerp` bit for bit — reports zero too, a tighter bound this term is free to publish and never a zero the kind proves. Every site reads a build's `stationRound` at the published value and takes only the GUARANTEE from the kind. A same-kind Tier A free-form station is outside the guaranteed-zero kinds and reports zero exactly when this term's own published value is zero, decided by exact equality between the rounded coordinate and the exact rational it was rounded from, never by a tolerance |
| **`delta`** | a LENGTH: the world-space displacement of one held vertex from the point the record and the motion together denote for it | `AbsSumUpper(stationRound, AbsSumUpper(liftAllow, placeAllow))` — the three rows above and no fourth mechanism. A zero `liftAllow` is left out of the chain rather than summed in, so a lift-exact build reads `AbsSumUpper(stationRound, placeAllow)` | the triangle inequality over the three rows above: the three displacements are committed at independent stages — the station is computed, lifted through its frame, then the motion is applied — so the vertex's total departure is at most their sum | outward, in `AbsSumUpper` | inherits the three rows'. Zero exactly when all three terms are zero, which an unplaced pairing on two lift-exact frames (the `liftAllow` row) whose every station is one of the GUARANTEED-zero kinds below is what GUARANTEES. An untrimmed `ArcSeg`'s `t == 1` end is PINNED and is NOT one of them: such a pairing publishes a zero `delta` only where its own arc-end radial residual is itself zero, read at the value the row above publishes |
| **per-cell sagitta `s_k`** | a LENGTH: the in-section-plane distance from one chord to the recorded curve piece it chords, on side `k` of one chord cell | circular: `2·r·sin²(Δθ/4m)` evaluated over side `k`'s own enclosures — the RADIUS enclosure (`RatSqrtDown` / `RatSqrtUp` of the exact squared `Start`-to-`Center` distance for an `ArcSeg`; the recorded `Radius` converted to millimetres, exactly rational, for a `CircleSeg`) and the SWEEP enclosure (`Atan2Interval`'s difference under the same `+2π` branch correction `circularLengthInterval` applies for an `ArcSeg`; the exact rational turn `2π·(TEnd − TStart)` for a `CircleSeg`), with `RadSinCosSpan` supplying the sine of the enclosed angle. Free-form (§5.1's free-form arm): `agent-docs/spline-design.md` §6.2.1's control-point-to-chord-SEGMENT distance, the maximum, over that cell's own dyadic sub-span's control points taken as exact rationals, of each control point's distance to the segment `P_0 P_p` | circular: elementary and stated here — a circular arc's distance from its own chord is `r·(1 − cos(half the cell's sweep))`, taken at the cell's midpoint where the two are farthest apart, and `1 − cos x = 2·sin²(x/2)` turns that into the form the row publishes. Free-form: §6.2.1's convexity argument, cited rather than restated here — distance to a convex set is a convex function, so its maximum over the control hull is attained at a control point, and every curve point is a convex combination of the same control points; the argument reads no parameterisation and holds unchanged on the sub-span dyadic bisection produces | circular: interval arithmetic to the last step, then ONE outward rounding of the interval's upper end into the published float. Free-form: each control point's squared distance to the chord segment is an exact rational, and the maximum over the sub-span's control points is outward-rounded ONCE through `RatSqrtUp`, the identical exact-rational square-root helper the circular arm's radius and sweep enclosures round through | `+Inf` wherever an enclosure has no derivation — for the circular arm, the `In(units.Millimeter)` conversion, `floatRat`, `RatSqrtUp` or `RadSinCosSpan` answering no; for the free-form arm, the squared distance's own `RatSqrtUp` enclosure running past `MaxFloat64` — either refused `ErrUnsupported` at Table S row **S14** |
| **`sectionDelta`** | a LENGTH: the largest single `s_k` over every chord cell and both sides of the whole build, a MAXIMUM and never a sum | the row above | this section's maximum-not-a-sum paragraph: a boundary point lies in exactly one cell, so no point is displaced by two cells' sagittae | none of its own — a maximum of values already rounded outward is already an over-statement | inherits the row above's `+Inf` and its **S14**. Exactly zero when every published `s_k` is zero. A `LineSeg`-only pairing guarantees that case; an exact degree-1 Tier A `NURBSSeg` can publish zero too |
| **`matchedDelta`** | a LENGTH: how far one point of a HELD chord sits from the point the recorded curve denotes at the SAME value of that arm's shared parameter — the PARAMETER-MATCHED departure every chorded leg charges, and a strictly stronger claim than the SET distance a sagitta states | `LineSeg` and circular: `AbsSumUpper(sectionDelta, delta)` under the shared linear or uniform-angle parameter. Free-form: for each shared dyadic cell, `ChordCellDeltaUpper(max(SpanMatchedDeltaUpper(side0), SpanMatchedDeltaUpper(side1)), delta)` under that cell's shared span-native parameter; the build-wide value is the maximum over cells | this section's two-step derivation paragraph below, which covers every arm; the free-form ideal-chord step is `internal/freeform/spline_sagitta.go`'s `SpanMatchedDeltaUpper` doc comment, under §5.1's shared cell parameter | outward in `AbsSumUpper` / `ChordCellDeltaUpper`; `SpanMatchedDeltaUpper` roots its exact rational quarter-square outward once | inherits a source row's `+Inf` or its own saturated composition and reaches **S14** there. Exactly zero only where both the arm's ideal-chord departure and `delta` are zero; an unplaced `LineSeg`-only pairing on two lift-exact frames whose every station is PINNED guarantees that case |
| **per-cell `arcLenUpper_k`** | a LENGTH: an upper bound on side `k`'s recorded curve-piece length and on its tangent speed under that cell's shared parameter in `[0,1]`, never below that side's chord length | circular: `internal/momentregion`'s `circularLengthInterval` over the same radius and sweep enclosures the sagitta row names. Free-form: `internal/freeform/spline_sagitta.go`'s `SpanSpeedUpper` on side `k`'s own accepted dyadic sub-span | circular: the shared uniform-angle parameter has constant speed equal to the cell's arc length. Free-form: `SpanSpeedUpper` proves `\|C'(t)\| ≤ \|Δ\| + d`; integrating that speed over `[0,1]` also bounds the cell's arc length, and the helper proves the result is at least the chord length | circular: the interval's upper end, rounded outward once. Free-form: `SpanSpeedUpper` outward-rounds the chord and hodograph-gap roots, then composes them through `AbsSumUpper` | `+Inf` wherever the selected enclosure is underivable or non-finite, refused `ErrUnsupported` at Table S row **S14** |
| **per-cell `tangentEnergy_k`** | a squared LENGTH: the integral over `s` in `[0,1]` of `\|curve'(s) − chord\|²` on side `k` of one chord cell — the ENERGY of that side's tangent deviation from its own cell chord, under the SHARED parametrization the row above fixes. It is the one input that makes the wall's ruled area leg SECOND order in the cell's own sweep rather than first, since that deviation has MEAN ZERO in `s` | circular: `internal/proofbound/bounds.go`'s `UniformSpeedTangentEnergyUpper(arcLenUpper, chordLower)`, read at the per-cell `arcLenUpper_k` row above and at `loftmesh.LoftCertifiedChordLower` — `2·r·sin(Δθ/2m)` over the SAME radius and sweep enclosures the sagitta row names, never the walk's own held `math.Hypot` radius or `math.Atan2` angles, which carry no enclosure. Free-form (§5.1's free-form arm): `internal/freeform/spline_derivative_bounds.go`'s `SpanTangentEnergyUpper` over side `k`'s own accepted dyadic sub-span, its control points taken as exact rationals | circular and `LineSeg`: `UniformSpeedTangentEnergyUpper`'s own doc comment: under a CONSTANT-SPEED parametrization the integral is EXACTLY `L² − c²`, so a proven `arcLenUpper ≥ L` and a proven `chordLower ≤ c` give `J ≤ (arcLenUpper − c)·(arcLenUpper + c)`, the published factored form. The constant-speed premise is the caller's and that helper cannot check it: `loftmesh.PerCellTangentEnergy` discharges it PER WALK KIND — a `LineSeg` walk's chord IS its curve, so its energy is exactly zero, and the circular arm's uniform-ANGLE stations (§5.1) are constant speed on a circle. Free-form: the span-native parameter is not constant speed, so this arm computes `J` itself rather than bounding it. On a polynomial Bézier span of degree `p` with chord `Δ = P_p − P_0`, the deviation `e(t) = C'(t) − Δ` is a polynomial of degree `q = p − 1` whose Bernstein coefficients are the hodograph's, `p·(P_{i+1} − P_i)`, minus `Δ`, because the Bernstein basis sums to 1. With `g_i` those coefficients times `C(q,i)`, `\|e\|² = Σ_k c_k·t^k·(1−t)^(2q−k)` for `c_k = Σ_{i+j=k} g_i·g_j`, and the Beta integral `∫ t^k·(1−t)^(2q−k) dt = 1/((2q+1)·C(2q,k))` gives `J = Σ_k c_k / ((2q+1)·C(2q,k))`, an exact rational equal to the integral. The parameter is the cell's own sub-span parameter, the shared one `SpanSpeedUpper` and `SpanMatchedDeltaUpper` are stated under (§5.1). The ruled leg's mean-zero step needs only `∫e dt = C(1) − C(0) − Δ = 0`, which holds under any parameter. Every Tier A kind reaches this arm as a polynomial span: `SplineSeg`, `ClosedSplineSeg` and an equal-weight `NURBSSeg` through `freeformBezierSpans`'s knot insertion, whose equal weights cancel in the homogeneous quotient (`agent-docs/spline-design.md` Table F), and a `FitSplineSeg` through its natural-cubic reduction (`agent-docs/spline-design.md` §5.1.2). De Casteljau bisection keeps a polynomial span polynomial. An unequal-weight `NURBSSeg` is Tier C and refuses at R10 before any station exists, so no rational span reaches this arm | circular: the two factors through `UpRound` and their product through `ProductUpper`. The chord operand is rounded DOWN (`RatFloatDown`), the only direction that cannot overstate it, since the published energy DECREASES in that operand. Free-form: exact rational arithmetic to the last step, then ONE outward rounding of `J` (`ChargedRatFloatUp`) | none of its own, and no **S14**: `+Inf` wherever the record states no enclosure, wherever a walk kind cannot discharge the constant-speed premise, or wherever a free-form `J` rounds past `MaxFloat64`, and the ruled-leg row below falls back to its own premise-free arm rather than refusing. The free-form arm's exact arithmetic is charged to each side's record counter (§5.1's work-budget paragraph), so an exhausted counter refuses at spline design's own R7, as every other free-form pass does |
| **`maxTwistOffsetUpper`** | a LENGTH: how far one point of a CHORDED wall cell's bilinear ruled patch sits from the built triangle pair at the matching parameter, over the WHOLE build — a MAXIMUM over the build's CHORDED wall cells and never a sum, and exactly zero on a build that holds none (a `LineSeg`-only pairing, whose walls this term never reads) | `internal/proofbound/bounds.go`'s `CellTwistOffsetUpper`, read at each CHORDED cell's own twist vector `T = vLo − vHi − wLo + wHi` as `\|T\|/4`, or `CellOffsetUpper` where that proves less (the fourth corner's height over the plane of the other three, as a distance between the two surfaces; zero on a flat cell whose parallel sides differ in length), and over no other cell | `CellTwistOffsetUpper`'s own derivation solves that deviation exactly as `r·(s−1)·T` and `s·(r−1)·T` and maximises it at `\|T\|/4`; its doc comment also owns the maximum-not-a-sum rule, since the term bounds how far a SINGLE point sits from its nearest held vertex rather than an accumulation over cells. **This row owns what a CHORDED cell is: every wall cell a circular or same-kind Tier A free-form pair places, whatever its own chord departure.** Only a `LineSeg` pair's cell is FACETED. **The chorded scoping is proven rather than a convenience**: §5 builds a `LineSeg` pair's wall AS the held triangle pair, and that pair IS the boundary the body has there — §5's polyhedron rule and §8's `Volume`-`Exact` rule both read it as the true solid — so no ruled patch stands between such a facet and the surface it stands for, and a `LineSeg` cell charges nothing here however its four corners twist. A CHORDED cell is the only cell whose facet stands for a piece of a solid the record denotes and the build does not hold, and its bilinear ruled patch is the intermediate surface §8.1's twist leg starts from. **A zero chord departure does not make a cell faceted**: a degree-1 `NURBSSeg` pair is straight on both sides, so its `matchedDelta` half and its sagitta are both zero, yet the free-form arm still denotes the ruled patch through its four corners, and a twisted pair of straight sides does not lie flat in its triangle pair. The cell is charged here and in §8.1's twist correction like any other chorded cell. The exemption names the one arm proven faceted, so an arm added later is charged by default, and a cell with a positive departure is charged whatever its arm | outward, in `UpRound` | `+Inf` on a non-finite CHORDED-cell corner, refused **S14** — the chorded cells that row reaches; a build with no chorded cell publishes the exact zero above and reaches no refusal here |
| **cap `capAreaAllow`** | an AREA: how far one cap's ASSEMBLED chord polygon region differs in area from the region its recorded boundary denotes | the per-cell tube over that cap's charged cells (`agent-docs/loft-gear-bounds-design.md` §4): `Σ_k ProductUpper(2·cellMatched_k, arcLenUpper_k) + π⁺·cellMatched_k²`, `cellMatched_k` the `matchedDelta` row read at cell `k` and `arcLenUpper_k` that cell's side on this cap | `sectionDisplacementArea`'s own doc comment, read per chord: the two regions' symmetric difference lies inside the union of each chord's `cellMatched_k`-neighbourhood, a rectangle of that half-width along the chord plus two half-disks. A faceted cell's chord IS its curve and contributes nothing. The held polygon's own vertices are displaced as well as chorded, which is why the neighbourhood is the matched term and not the sagitta | outward, in `ProductUpper` and `AbsSumUpper` | inherits the `matchedDelta` and `arcLenUpper_k` rows' `+Inf` and their **S14** |
| **`seamPerimeterUpper`** | a LENGTH: the total length of BOTH cap loops' seams, over every wall cell | the SUM over both loops of EVERY wall cell, charged or not, of the larger of that side's own `arcLenUpper_k` and its held chord's exact length (`CellSpanUpper`) | `agent-docs/loft-gear-bounds-design.md` §2: the skirt runs along the whole moving seam, whose speed is a convex combination of the held chord's and the true curve's | outward, in `AbsSumUpper` | inherits the `arcLenUpper_k` row's |
| **`wallAreaUpper`** | an AREA: the area of EVERY surface the wall's chord-to-curve homotopy visits, summed over wall cells — an ABSOLUTE bound, never a held facet area plus an excess | `internal/proofbound/bounds.go`'s `CellChordCurveAreaUpper(vLo, vHi, wLo, wHi, arcLenUpperA, arcLenUpperB, matchedDelta)` per wall cell | that helper's own doc comment, whose `eA·eB` product bounds the homotopy's own area at every time; the same comment gives the counterexample an excess reading misses — a cell can hold almost no triangle area while its own ruled patch carries substantial area | outward: every factor through `AbsSumUpper` / `ProductUpper` | inherits the `arcLenUpper_k` and `matchedDelta` rows' `+Inf` and their **S14** |
| **`wallLeg`** | a VOLUME: the measure the CHARGED cells sweep as each moves from the bilinear patch through its held corners to the true wall | `Σ_charged cells ProductUpper(cellMatched_k, cellChordCurveAreaUpper_k)`, `cellMatched_k` the `matchedDelta` row read at cell `k` | `agent-docs/loft-gear-bounds-design.md` §2, step 2: the area formula over the cell's homotopy, speed at most `cellMatched_k`, area at most `cellChordCurveAreaUpper_k` at every time | outward, in `ProductUpper` / `AbsSumUpper` | inherits the `matchedDelta` and `wallAreaUpper` rows' |
| **`skirtLeg`** | a VOLUME: the measure the strip between the held seam and its projection onto the cap plane sweeps | `ProductUpper(ProductUpper(matchedDelta, delta), seamPerimeterUpper)`, exactly zero at `delta == 0` | `agent-docs/loft-gear-bounds-design.md` §2, step 2: the strip's width is at most `delta`, its length at most `seamPerimeterUpper`, and every point of it moves at most `matchedDelta` | outward, in `ProductUpper` | inherits the `matchedDelta`, `delta` and `seamPerimeterUpper` rows' |
| **`twistVolumeCorrection` / `twistMomentCorrection` / `twistVolumeUpper`** | signed VOLUME and first-moment corrections from the HELD triangle pair to the BILINEAR ruled patch, plus the unsigned swept measure retained for tessellation's occupied-volume proof | `internal/proofbound/bounds.go`'s exact `CellTwistVolume` and `CellTwistMoment`, plus `CellTwistVolumeAllow`, per wall cell | with side vectors `a`, `b` and twist `T`, the signed volume correction is `det(a,T,b)/12`. For each coordinate relative to the mass anchor, `CellTwistMoment` integrates the divergence-theorem polynomial `q_i² n_i/2` exactly over the bilinear square and held triangles. The unsigned `\|det(a,T,b)\|/12` cannot cancel because tessellation uses it to bound occupied symmetric difference. Exact signed sums let `Volume.Value` and `Centroid.Value` use the ruled wall directly without weakening that separate proof | every product, integration coefficient, division and sum is exact rational arithmetic; the signed readings round only after complete composition and the unsigned measure rounds outward | a non-finite corner is refused by **S13** before the exact lift |
| **chorded `wallValue` / `wallBound`** | an AREA reading for each CHORDED wall cell's BILINEAR ruled patch through its four held corners | `internal/proofbound/bounds.go`'s `CellBilinearArea` over a fixed dyadic partition of `N(s,r)=N0+sA+rB` | on each parameter square, Jensen gives `\|N(center)\|` as a lower bound on average `\|N\|`; convexity gives the average of the four corner norms as an upper bound. The published midpoint and radius enclose the patch area directly, so `Area.Value` need not publish the held triangle pair and then charge their real twist mismatch as bound | vector arithmetic and summation are exact rational; `RatSqrtDown`/`RatSqrtUp` bracket each norm and the final midpoint/radius round once | `+Inf` on a non-finite chorded-cell corner. A saturated bound publishes `+Inf`, as §8 requires |
| **`areaExcess` ruled leg** | an AREA: how far one CHORDED wall cell's own BILINEAR chord patch sits in AREA from the ruled patch through the SAME four held corners — the patch ruled between the two curves those corners pin, never the one between the two recorded curves as the record places them — summed over chorded wall cells | `internal/proofbound/bounds.go`'s `CellChordCurveAreaAllow(vLo, vHi, wLo, wHi, arcLenUpper_A, arcLenUpper_B, matchedDelta, tangentEnergy_A, tangentEnergy_B)` per chorded wall cell — the per-cell `arcLenUpper_k` row, the `matchedDelta` row read at THIS cell (`loftmesh.ChordCellDeltaUpper`), and the two `tangentEnergy_k` rows above | that helper's own doc comment, which publishes the MINIMUM of two independently proven arms: a PREMISE-FREE arm that bounds the integrated normal difference from the tangent bound alone, and a SHARP arm that keeps the norm-convexity cancellation the first throws away — a LINEAR term over the mean-zero deviation, every piece of which carries a factor of the cell's own twist `T`, plus a QUADRATIC term over the two energies, both divided by `CellChordPatchNormalLower`'s PROVEN positive lower bound on the cell's own area element. Where that four-corner reduction proves nothing it answers 0, the sharp arm is dropped, and the premise-free arm stands alone | outward at every step, in `AbsSumUpper` / `ProductUpper` / `DivUpper`, over corner differences, cross products and norms formed EXACTLY in the same rational kernel the row above names. The area-element lower bound is rounded DOWN (`RatFloatDown`), the only direction that cannot inflate the quotient it divides | `+Inf` on a BROKEN caller claim — a non-finite or negative operand, a negative energy, or an arc-length claim below the chord it subtends. Its inputs carry the refusals: the `arcLenUpper_k` and `matchedDelta` rows' `+Inf` is **S14**, raised before any measurement runs, while a `+Inf` `tangentEnergy_k` costs only the sharp arm. A `+Inf` published here reaches `Area`'s `Bound` unrefused, the twist row's own rule |
| **`areaExcess` station-shift leg** | an AREA: how far the ruled patch through one CHORDED wall cell's four HELD corners sits in AREA from the ruled patch through the four STATIONS those corners denote — the step the twist and ruled legs both stop short of, since each pins its patches at the corners it is handed — summed over chorded wall cells | `internal/proofbound/bounds.go`'s `CellStationShiftAreaAllow(vLo, vHi, wLo, wHi, arcLenUpper_A, arcLenUpper_B, matchedDelta, delta)` per chorded wall cell — the per-cell `arcLenUpper_k` row, the `matchedDelta` row read at THIS cell (`loftmesh.ChordCellDeltaUpper`), and the `delta` row above | that helper's own doc comment: the difference between the two patches is BILINEAR in the cell's own parameters with the four corner displacements as its values, so each partial is at most `2·delta`, and the `\|e x v\| + \|u x f\| + \|e x f\|` expansion `PerturbedTriangleAreaAllow` states for ONE TRIANGLE, taken one dimension up over the two patches, sizes the step at `2·delta·(∬\|X_r\| + ∬\|X_s\|) + 4·delta²`. The `s` integral is the two sides' own arc-length bounds averaged, and the `r` integral is the SAME `eB` convexity rung the ruled leg forms, widened by `2·matchedDelta` because the denoted rung joins two CURVE points rather than two chord ends. A triangle's own allowance bounds a DIFFERENT quantity of the same shape and order and is never spent for this step | outward at every step, in `AbsSumUpper` / `ProductUpper` / `DivUpper`, over the same EXACTLY formed corner differences and norms the two rows above read | `+Inf` on a BROKEN caller claim — a non-finite corner, or a non-finite or negative operand. Its inputs carry the refusals, the ruled leg's own rule. It is exactly 0 where `delta` is 0, the build that holds the stations it denotes |
| **facet departure** | a LENGTH: how far one point of a HELD facet sits from the true boundary surface that facet stands for | `AbsSumUpper(matchedDelta, maxTwistOffsetUpper)` — the two rows above, and no third mechanism | the triangle inequality over two independent departures: `matchedDelta` bounds the held chord's departure from the recorded curve at the SAME parameter, including the held vertices' `delta`, and `maxTwistOffsetUpper` bounds the held flat triangle pair's departure from the bilinear ruled patch through that chorded cell's corners. A set-distance `sectionDelta` cannot replace the parameter-matched term: it may be zero while a free-form curve point and the held chord point at the same parameter differ. On a `LineSeg`-only build `maxTwistOffsetUpper` is zero and `matchedDelta` reduces to `delta`, so an unplaced pairing whose stations are all PINNED publishes zero; another kind receives the same zero-bound standing whenever the two published values are zero. Every per-facet consumer reads this term (§9 D1, D2) and no consumer substitutes `sectionDelta` for `matchedDelta` | outward, in `AbsSumUpper` | inherits both rows' |
| **`Bounds.Bound`** | a LENGTH: the radius by which the axis-aligned box the payload holds may fall short of the box the true recorded boundary occupies | `AbsSumUpper(delta, sectionDelta)` — the two published terms above, summed | §8's `Bounds` paragraph: the recorded boundary can exceed the held box both by a held vertex's own displacement and by the recorded curve's bulge outside the station polygon, and the two act on the same face of the box, so the shortfall is at most their sum. **This reading keeps `sectionDelta` where facet departure needs `matchedDelta`**, because an axis-aligned box asks only for SET containment: every curve point lies near some held chord point, with no same-parameter obligation. The held triangle pair and the bilinear ruled patch both lie in the convex hull of a cell's own four held corners, so a cell's twist moves no face of the box and `maxTwistOffsetUpper` has no term here | outward, in `AbsSumUpper` | inherits both rows'. `Bounds` is `Exact` only where that sum is exactly zero (§8) |

The wall terms above compare matched parameters rather than only one set's
nearest point in the other. Each source curve point and held chord point at
the same parameter have the stated `matchedDelta` gap. Each source bilinear
wall point and held triangle-pair point at the same cell parameters have
the stated twist gap. Their sum therefore bounds both source-to-held and
held-to-source wall displacement. It does not transfer an interior or cap
point to a wall facet.

At a segment junction, the next segment supplies the held station. The two
incident records can denote different endpoint positions even when that station
is pinned to the next segment. `PairRecords` bounds the held station against
both denoted endpoints with `JunctionStartBound` and takes the maximum into
`stationRound`. This gap enters `delta` once. A pinned endpoint guarantees zero
only when both incident records denote that same point.

For a certified fitted-spline root fillet (§17), `loftrecord.Build` also adds
`constructionDelta` to the pairing's `stationRound` before forming `delta`.
This term bounds the entire held rewritten curve against its exact tangent
fillet, not just a station. The base table above describes an unmodified
loft; all consumers of the filleted payload read the widened `delta`.

**`matchedDelta` is the PARAMETER-MATCHED displacement the chorded allowance
requires.** `CellChordCurveAreaUpper`'s displacement argument bounds `|curve(s) −
chord(s)|` at the SAME `s`: the `LineSeg` arm's linear parameter, the
circular arm's uniform-angle parameter, or the free-form arm's
§5.1 shared span-native dyadic parameter. This is strictly stronger
than the SET distance a sagitta states. **A caller that cannot PROVE
the matched bound must pass `+Inf`, and the sagitta may never stand in for
it** — that helper's own rule, and `CLAUDE.md`'s reject-only discipline at
this seam.

**The row's derivation runs in two steps for every admitted kind.** Call a
cell's IDEAL chord the one joining the two points the record and the motion
together denote for its two stations. First, that chord's matched departure
is at most `sectionDelta` for a `LineSeg` or circular side. A `LineSeg`
side's chord IS its curve, and a circular arc's uniform-angle matched
departure equals its sagitta. For a free-form cell,
`SpanMatchedDeltaUpper` proves `|C(t) − (P_0 + t·Δ)| ≤ d/2` at the SAME native
`t` (the hodograph-gap proof in its own doc comment), and §5.1 makes that `t` the
cell's shared parameter;
the two sides' maximum supplies the cell's shared bound. Second, the chord
the build HOLDS joins two held stations, each within `delta` of the point the
record and the motion denote for it. Their displacement at parameter `s` is
the convex combination of the endpoint displacements, so its magnitude is
at most `delta`. The triangle inequality gives
`AbsSumUpper(sectionDelta, delta)` in the line and circular arms, and
`ChordCellDeltaUpper(parameterMatched, delta)` in the free-form arm.
**Reading `matchedDelta` as the sagitta or the parameter-matched term alone
leaves one of the two mechanisms uncharged.**

`TestR6e679d918fed1fbe` pins why a free-form
sagitta cannot replace `SpanMatchedDeltaUpper`; it does not create a missing
derivation because that helper supplies the stronger bound directly.

**Four rules govern every row, and they are stated here once.**

- **A term names the quantity it bounds, and never stands in for a quantity
  of another dimension.** A length excess is not an area (§8's `Area` term),
  and a boundary displacement is not a point motion (`sectionDelta` and
  `delta` below).
- **Every row cites a DERIVATION a reader can check, and a term whose
  derivation is not written is not a proven bound.** The `Certified source`
  and `Rounding direction` columns state where a term's inputs come from and
  which way they are rounded; neither states WHY the published value
  dominates the quantity the row names, so a term of the wrong functional
  form satisfies both while bounding nothing. The `Derivation` column names
  the site that proves the domination, and a term with no such site is not
  published at all: it answers `+Inf` and the build refuses at Table S row
  **S14**. Extending this table means writing the new row's derivation, never
  only its source.
- **Every term is evaluated over the certified source its row names and
  rounded OUTWARD**, so what it publishes over-states the true displacement
  in the direction its consumer needs. No term is read off a held float the
  record's own enclosure did not produce — in particular the achieved
  sagitta `internal/tessellation`'s `ChordCount` returns is `ChordSagitta`'s proven
  bound (`agent-docs/tessellation-design.md` §3) over a held `math.Hypot` radius
  and a held `math.Atan2` sweep, with no enclosure of either behind it.
  Rounding that bound outward over-states the sagitta of those two held
  floats and no quantity the record states, so it decides a station COUNT
  (§5.1) and is never the sagitta this table publishes.
- **An enclosure the record cannot state answers `+Inf`, and the build
  REFUSES** — `ErrUnsupported`, Table S row S14 — never a finite substitute
  and never a published zero. This is `CLAUDE.md`'s reject-only rule at this
  document's own seam: a residual measured against a recorded curve can
  falsify a claim but never admit one, so no term here is admitted by
  measuring the geometry it was handed.

**Two station kinds are PINNED: their generators hold the recorded coordinate
verbatim at a NATURAL BOUND, `t == 0` or `t == 1`. This list is what PINNED
names wherever this document or a companion says it of a station.** A pin is
position provenance, not a guarantee that the recorded coordinate equals the
point the record denotes at that parameter; the guaranteed-zero list below
owns that separate claim.

- an **untrimmed `ArcSeg` end**: `internal/boundarywalk/segment_walk.go`'s `arcWalkEnd` PINS the held
  pair to the recorded `Start` / `End` verbatim at `t == 0` and `t == 1`
  ALONE, so that station IS a recorded coordinate;
- an **untrimmed `LineSeg` end**: `momentregion.Lerp2` and `DyLerp`
  (`internal/proof/dyadic.go`) each special-case those same two parameters to
  the recorded `Point2` verbatim,
  so the held pair and the point the record denotes are one coordinate and
  `lineWalkEndBound` answers zero, which is what that function's own doc
  comment states. The pin lives in those two lerps: `lineWalkEndBound`
  carries no natural-bound test of its own and stamps whatever gap its two
  `DyRoundedFloatError` calls measure.

**TWO station kinds GUARANTEE a zero `stationRound`, and they are the pinned
kinds above MINUS an untrimmed `ArcSeg`'s `t == 1` end.** They are an
untrimmed `LineSeg` end — where the pin and the denoted point are the same
`dyLerp` coordinate, so the two agree at both bounds — and an untrimmed
`ArcSeg`'s `t == 0` end, where the denoted curve's own radius is
`|Start − Center|` and its own start angle is `Start`'s, so the point the
record denotes there IS `Start`.

**An untrimmed `ArcSeg`'s `t == 1` end is PINNED and carries a `stationRound`
of its own, the ARC-END RADIAL RESIDUAL the table above names.** A recorded
`ArcSeg` states three points, and the curve it denotes takes its radius from
`Start` alone: `circularEndpointInterval` and `circularWalkEnclosures`
(`internal/circularbounds/curve_intervals.go`) both read `|Start − Center|`, so the denoted point at
`t == 1` sits at THAT radius and `End`'s angle, which is `End` itself only
when `|End − Center| == |Start − Center|` — the reading
`agent-docs/sketch-seam-design.md` states outright. Nothing in this evaluator
certifies that equality. `sectionrecord.ValidateSegment`'s `ArcSeg` arm
(`internal/sectionrecord/validate.go`) tests point finiteness and the
parameter range, `internal/sketchrecord/record.go` records `geom.Arc`'s three points verbatim, and
`sketch`'s own arc-radius constraint is solved to solver tolerance rather than proven. So the term is CHARGED,
never assumed away, and it is charged at `t == 1` ALONE: at `t == 0` the
residual is zero by the definition of the denoted radius, and reporting a
generator's enclosure WIDTH there would publish a positive displacement for
a station that has none. A record whose two radii DIFFER is not refused
here — that would refuse ordinary solver output, whose radii agree only to
tolerance — it is measured, which is `CLAUDE.md`'s reject-only rule read
correctly: this term never admits a record, it only bounds one.

**A station whose generator COMPUTES its coordinates is never granted a zero
by the shape of the record's own enclosure.** `circularEndpointInterval`
encloses the point the record denotes, and at a whole quarter turn
(`quarterTurnSinCos`, `4t` an integer) that enclosure is a POINT interval —
but `circularWalk` still reaches the held pair through its own
`math.Sincos`, and `walkOf` stamps `circularWalkEndBound` over the result
without pinning it. What that bound reports is the held station's own gap
from the enclosure, which a point interval leaves free to be positive; a
zero there is read off the value `circularWalkEndBound` publishes and is
never proven from the kind. The `stationRound` row above owns that value,
and every site reads it as published.

**Every station outside the two GUARANTEED-zero kinds above carries whatever
its own bound proves for it, the two ends of a chord chain included.** A
`CircleSeg` records no endpoint coordinate at all — `walkOf` stamps
`circularWalkEndBound` on both of its ends unconditionally, quarter turns
among them — and a TRIMMED `ArcSeg` end takes the same computed bound an
interior station does. **A `LineSeg` pair is not exempt**: a
TRIMMED `LineSeg` end is computed too — `walkOf` fills the walk's own end
from `momentregion.Lerp2` at the recorded parameter, §5's pairing reads that
end as the station, and `lineWalkEndBound` stamps whatever gap its own
`DyRoundedFloatError` calls measure there, a bound no kind proves zero.
These records are caller-reachable:
`internal/sketchrecord/record.go`'s `RecordEdge` records a certified `Partial` line, circle or
arc fragment over a non-natural range, and no Table S row excludes one. The `delta` row owns the zero-`delta`
condition built on these lists. An untrimmed `LineSeg` pair is the one pairing that clears its station half on kind
alone. An untrimmed `ArcSeg` pair chorded at `m = 1` does not, because its two `t == 1` ends carry the arc-end
radial residual, which the record can prove zero but the kind cannot. Every other pair carries whatever its own
bounds prove, a proven zero included, and every site reads that published value rather than the kind.

**A same-kind Tier A free-form pair's own station is outside this list.** The
`stationRound` row above owns the condition under which one carries a zero,
and this list claims nothing about it.

**`sectionDelta` and `delta` bound different objects, and neither ever
stands in for the other.** `delta` bounds the displacement of a HELD VERTEX
from the point the record denotes for it; `sectionDelta` bounds the
displacement of a BUILT CHORD, in the section plane, from the recorded curve
it approximates — a boundary-surface quantity, not a point motion. Unlike
`delta`, `sectionDelta` composes from the recorded curves alone and carries
no placement term at all. A reading that both terms displace sums the two
into ITS OWN bound; the two source terms are never added into one another or
substituted for each other anywhere upstream of that composition.

**`sectionDelta` is a maximum rather than a sum because a boundary point
lies in exactly one cell** — the identical reasoning
`agent-docs/prism-boolean-design.md` §7 and its Implementation notes already state
for `prismPayload.SectionDelta`, which this
field mirrors by name and by contract.

**`stationRound` and `liftAllow` are each a MAXIMUM over stations rather than a sum.** The walk
that produces a circular station evaluates `math.Sincos` on a computed angle, so neither
the trig nor its argument is a quantity the walk can enclose while
holding floats alone; the enclosure comes from the recorded curve instead,
as the `stationRound` row states. Each term bounds ONE held
vertex's own displacement, whatever generator produced that vertex (a free-form station included), and every
consumer spends it as a PER-VERTEX
bound — `PerturbedTriangleAreaAllow` over a facet's three corners,
`CellStationShiftAreaAllow` over a wall cell's four corners,
`sweptVolumeAllow` over a held mesh whose every vertex moves by it, §12's
diameter shrink over the two witnesses — so the widest station's own
allowance already covers every vertex, while an accumulation over stations
would scale it with the station count and bound no quantity this document
reads. The `stationRound` row owns the free-form station's mechanism.

**Section curves.** A wall of a loft built from recorded lines and arcs, with parallel section planes and no placement, names
the curve its true patch meets each section plane in: the recorded segment (`loftrecord.stateWallRims`). A curve is stated
only where the wall's held corners in that plane lie on it within the build's vertex bound. Two bodies whose walls meet a
shared plane in one curve then join there with no corner between them
(`agent-docs/faceted-vertex-bounds-design.md` §3.2.1, "Along").

## 6. The build-time simplicity / crossing audit

**A ruled wall can cross another wall the two 2D profiles alone would never
reveal** — extreme twist between the two sections is exactly the shape the
target case (a helical tooth) invites. The operation does not run this audit:
`Loft` and `LoftChain` record it on the payload (`topo.HeldCheck`), and
`Document.Verify`, a mesh at `VerifyBoundary` or above, and a contact or mass
query run it (`agent-docs/verification-design.md`, "Unrun held checks"). The
bounds of §8 assume it passes. Where this document says the audit refuses a
loft, or that S7's audit arm or S8 stops a build, those callers get the refusal
and the build succeeds.

The audit decides every pair among the assembled triangle set — the wall
triangles §5.1's Table C gives every cell of every loop, plus the two
triangulated caps (`internal/triangulation/triangulate.go`'s ear-clipping triangulation of
each polygon-with-holes cap). That set's size is §7's `F`. Which pairs are
tested one by one, and which are decided a cap at a time, is the enumeration
paragraph and the cap-proof paragraph below.

**The audit decides CONTACT, never PROVENANCE.** Table C states each cell's
expected contact entity and whether the record or this build produced it;
the audit asks only whether a pair's actual contact IS that entity. So an
admission rule below never says "recorded" — the expected entity is
whatever Table C gives the pair, generated chords and station vertices
included. A shared entity does not prove it is the pair's only contact.
**Adjacency states the expected contact; every pair is classified against
that expectation:**

- **A pair sharing an EDGE is admitted only when the edge-adjacency check
  reports that pair's own expected common edge as its whole shared segment.**
  This applies to a rung, a diagonal, a cap-boundary entity, and an internal
  edge of one cap's own triangulation. The matching segment proves the
  triangle interiors are disjoint; a point, an extra segment, a 2-D region,
  or a crossing refuses.
- **A pair sharing exactly one VERTEX and no edge is admitted only when its
  sole contact is that pair's own expected shared vertex.** A point
  elsewhere, a shared segment, a 2-D region, or a transversal crossing
  refuses. Vertex-sharing pairs need this check because they can cross away
  from that vertex.

The vertex rule is what every consecutive wall pair needs: the lower
triangles of consecutive cells `j` and `j+1` share only the rung's `V` at
the station between them, and their upper triangles share only that rung's
`W`, so each pair must pass the expected-vertex check.
`EarClip` produces an interior-disjoint conforming
triangulation of one planar region, so two triangles of the SAME cap meet
only in shared edges and shared vertices — each must produce the expected
classification above. Every cap triangle's contact with every wall triangle
and every triangle of the opposite cap is decided too, by the cap proof below
or pairwise when that proof fails.

The pair function reads each triangle's corners and exact signs from the audit
table, so the table owns the corner order: `AuditLoftPairData` refuses a pair
whose caller corner list differs from the table's, corner for corner, with
`ErrLoftAuditOrder`, before any certificate or classification runs.

Every pair is tested with `internal/meshbool/triangle_contact.go`'s `TriTriClassify` and the adaptive
orientation predicates in `internal/proof/orientation.go` — the
same exact machinery the mesh boolean uses to decide whether two
triangles are disjoint, share a point, share a segment, or overlap in a 2-D
region. Two flat triangles need no bracket, no interval subdivision, and no
certified polynomial isolation the way two curved bilinear patches would: the
predicate is exact and total.

**`TriTriClassify` is the boolean classifier.** It reports
`ContactRegion` for every coplanar positive-area intersection and every
positive-length coplanar shared boundary. The audit adds
`TriTriCoplanarSharedEdge` for an edge-adjacent pair when that classifier
reports `contactRegion`. The helper receives both exact triangles and the
pair's own expected common edge (Table C). It projects them exactly onto
their common plane and accepts only when that edge's endpoints are an edge of
both triangles and the two opposite vertices lie strictly on opposite sides
of its supporting line. Those conditions prove that the closed-triangle
intersection is exactly that segment. Every other result refuses under S7.
The pair classifier reads the helper's two side signs from the audit table
(`coplanarSharedEdge`). Each table normal is the exact cross product of its
triangle's corners in table order. The first apex's side is therefore the
edge's cyclic order in triangle `i`. The second is the edge's cyclic order in
triangle `j` times the sign of the two normals' dot product. A zero normal, a
missing field or a weight that is not positive takes the helper itself.
The helper is audit-only and MUST NOT change `TriTriClassify` or
mesh-boolean contact classification.

- **empty** (disjoint) → admitted only for a pair Table C gives no shared
  edge or vertex;
- **exactly the pair's own expected common-edge segment** → admitted only for
  the pair Table C gives that edge;
- **a point contact at the pair's own expected shared vertex** → admitted
  only for that vertex-sharing pair;
- **every other classification** — a missing expected contact, a point or
  segment elsewhere, a shared area, or a genuine transversal crossing →
  proven self-contact or self-intersection, `ErrDegenerate` (S7);
- exhausting the fixed work budget before every pair is decided →
  `ErrUnsupported` (S8), never a guess.

**A pair PROVEN apart reaches the empty verdict early, through a reject-only
broad-phase.** For a pair Table C gives no shared edge and no shared vertex —
the one case whose admitted verdict IS "no contact at all" — two float-only
tiers run ahead of the exact predicate, cheapest first: the two triangles' own
bounding boxes, then a plane-separation test over the same float corners the
exact predicate reads first. Either tier succeeding proves the two closed
triangles share no point, which is the verdict the exact classification would
reach for that pair, so the broad-phase changes only how SOON a pair's verdict
is reached, never which verdict it is. Neither tier ever answers "touching": a
pair neither decides falls through to the full exact classification, and a
pair sharing an edge or a vertex is REQUIRED to touch there, so no tier is
consulted for it. What the broad-phase prunes is the exact work per PAIR; the
enumeration below prunes which pairs reach it at all.

The plane-separation tier signs each corner with the guarded float
orientation filter, then the float expansion, then the exact plane numerator,
and every step returns the corner's exact sign or declines. When the exact
lifts are the float vertices' own values, a corner's sign against a plane
depends on that plane and the corner's vertex alone. Each concurrent pair
worker therefore keeps one sign per vertex, tagged with the plane that signed
it. A vertex shared by several partners of one row is signed against that
row's plane once (`loftPlaneSignMemo`).

**A pair whose EXPECTED contact is already proven reaches its verdict early,
through an accept-only certificate.** The broad-phase above is the reject side
of the same idea and only ever fires for a pair Table C gives no shared entity;
a certificate is the accept side and only ever fires for a pair Table C DOES
give one. A certificate admits under the identical rule this section already
states — the pair's whole intersection IS that expected entity — so it changes
only how SOON that admission is reached, never which pairs are admitted. Four
certificates are stated, each proven from signs that are exact: exact rational
arithmetic, or a float filter whose error bound proves the sign. No sign comes
from a tolerance:

- **The noncoplanar shared edge.** For a pair Table C gives a common edge, one
  exact sign proving the two triangles' planes DISTINCT is enough (decided by the guarded float orientation filter when
  it is certain, by exact arithmetic otherwise): both planes
  contain that edge's supporting line, so distinct planes meet in exactly that
  line, and a closed nondegenerate triangle meets the line supporting one of
  its own edges in exactly that edge. The intersection is therefore the
  expected edge. A ZERO sign proves nothing and takes no shortcut — the
  coplanar case keeps going to `TriTriCoplanarSharedEdge`, which is what still
  refuses two coplanar triangles overlapping in area on one side of their
  shared edge.
- **The isolated shared vertex.** For a pair Table C gives a common vertex and
  no edge, it is enough that the OTHER triangle's two remaining vertices carry
  the same strict exact sign against this triangle's plane: every point of that
  triangle is then a convex combination whose signed distance vanishes only at
  the shared vertex, so it meets the plane there alone, and the pair's whole
  intersection is that vertex. Either triangle may play either role. A ZERO
  sign, or two differing signs, proves nothing and takes no shortcut — that
  pair still goes to the exact classification, which is what refuses a
  vertex-sharing pair that crosses away from its vertex.
- **The coplanar isolated shared vertex.** For a pair with one common vertex
  whose other two vertices lie exactly in the first triangle's plane, an edge
  line through that vertex may strictly separate the first triangle's other
  corner from BOTH remaining corners of the second triangle. Convexity then
  confines their intersection to the common vertex. A corner ON the tested
  line or on the wrong side proves nothing and leaves the pair to the exact
  classification. The audit projects both triangles onto the same coordinate
  pair: coplanarity makes their nonzero normals proportional, so `projAxes`
  drops the same dominant axis for both and the projection is invertible on
  their plane. `meshbool.Cross2xSign` uses the cached projected points, with an exact
  rational fallback when its float filter cannot prove a sign.
- **A separating plane through the shared vertex.** For a pair with one common
  vertex, any plane through that vertex with the other triangle's two remaining
  corners strictly on one side and this triangle's two remaining corners
  strictly on the other confines the intersection to the vertex, by the same
  convexity argument. The audit builds the plane through the vertex and two
  float points chosen from the corners' directions; only the four strict signs,
  each certified by the guarded float orientation filter, prove anything. An
  undecided or zero sign leaves the pair to the exact classification.

The noncoplanar certificates read signs the audit computes anyway. The
coplanar certificate tests at most two lines before falling through. The
separating-plane certificate costs four float orientation tests. The
certificates can be disabled together, so the audit keeps an independent reference path — no broad-phase
and no certificate, every pair through the exact classification — for the
required tests to compare every verdict against.

**Enumeration is sweep-and-prune over the triangles' boxes.** Sort the
triangle indices by their box's lower bound on the axis of largest total
extent (ties by index), sweep, and emit every pair whose boxes overlap on all
three axes. Boxes are closed: two boxes that touch on a face, an edge or a
corner overlap, since `meshbool.BoxesOverlap` compares with `<=`, so a pair touching
only on a box boundary is still a candidate. A pair of disjoint boxes shares
no point and no vertex index, and the reference path admits it, so the
candidate set contains every pair the audit could refuse and every pair Table
C expects to touch. Candidate verdicts are applied in lexicographic
`(i, j)` order, the all-pairs order, so the first refused pair is the one
the reference path reports. Large candidate lists may be classified
concurrently; the audit replays their verdicts and work counts in that
order. Both sweep passes are float comparisons only, and the order is
deterministic.

**Each cap is decided by one proof, over exact signs alone.** Let `C` be one
cap's triangles, `L` its polygon loops as vertex-index cycles, `O` the other
cap's loop vertices and the vertices of any interior section rings the caller
names, `Π` the exact plane of `C`'s first triangle and `n` its exact normal.
The cap's pairs — with the walls, among its own triangles, and with the other
cap — are decided when all of these hold:

- **(s)** the index structure is the one assembly builds: every loop of `L`
  has at least three vertices, no index repeats across `L` and `O`, no vertex
  of `C` is in `O` and no vertex of the other cap is in `L`, every wall
  triangle has a vertex in `O` and its others in `L`, those `L` vertices are
  one vertex or one loop edge, and every loop edge is an edge of some wall
  triangle;
- **(a)** every vertex of `L`, and every vertex of every triangle of `C`, has
  exact sign 0 against `Π`;
- **(b)** every vertex of `O`, and every vertex of every triangle of the other
  cap, has a nonzero sign against `Π`, all the same;
- **(c)** every triangle of `C` has `n · ((B − A) × (C − A)) > 0`;
- **(d)** the directed-edge multiset of `C` nets to exactly the edges of `L`,
  each loop traversed in one consistent direction, every other edge netting
  to zero;
- **(e)** in the projection `projAxes(n)`, exactly one loop's oriented signed
  area (its exact shoelace sign times its (d) direction) has the triangles'
  orientation sign and every other loop's has the opposite sign.

The wall-wall pairs are always tested pairwise, and the proof rests on them:
every loop edge is a wall edge by (s), so a passing wall-wall audit proves
the loops of `L` simple and pairwise disjoint. Then (c)+(d) make `Σ_T 1_T`
the winding number of the oriented boundary almost everywhere, (e) makes that
winding number 0 or 1, so the triangles of `C` are interior-disjoint and cover
the polygon exactly; netting on vertex INDICES also leaves an unmatched edge
wherever a vertex sits inside another triangle's edge. A wall triangle meets
`Π` in exactly its `L` vertices — (b) puts its `O` vertices strictly on one
side — which (s) makes one polygon vertex or one polygon edge, so its contact
with each cap triangle is exactly what their shared indices expect, and two
triangles of `C` meet exactly in their shared edge or vertex. (b) also puts
the other cap strictly off `Π`, so the two caps are disjoint. An apex fan has
no second cap: its apex is `O`, and the argument is unchanged.
`internal/loftmesh/loft_cap_proof.go`'s `CapFamilyProof` carries the proof in
full.

A failed condition admits nothing: every pair with a triangle in that cap goes
to the pairwise test with the wall-wall candidates. Because the proof relies
on the wall-wall audit, a failing wall-wall pair sends the audit back over the
decided pairs that precede it in lexicographic order before it refuses, so
the refused pair stays the reference path's. A loft calls the structured
entry, which runs the sweep and the cap proofs. A point loft's apex fan, both
slabs of a point-plane split and a face-fed loft call the caps entry: it
reorders the caller's triangles as walls, first cap, second cap, runs the
structured audit when a cap is exactly planar and the mesh has at most
1,000,000 triangle pairs (the most the generic audit takes without streaming
its rows, so its row preflight and every S8 ceiling are out of reach), and
runs the generic audit instead, or after any refusal on the same budget.
Without cancellation its verdict and refusal text equal a direct generic
call's; under cancellation the result may be the cancellation error in place
of a geometric refusal, and the audit never accepts a mesh the generic audit
refuses. The
generic entry — the mitred sweep, `Stitch`, `LoftChain` and the mesh
mass-properties reading — runs the sweep and tests every candidate pairwise. The zero shortcut set still tests
every pair of every triangle through the exact classification, and every
shortcut's verdict is tested against it.

**S8 bounds the triangles, the enumeration's work and the candidates.**
Before S6 lifts a single triangle, the audit refuses a set of more than
`MaxLoftAuditTriangles = 8·8192 − 8` triangles — the most a loft assembles at
`agent-docs/loft-gear-bounds-design.md` §7's hard station ceiling — since the exact
lifts it holds grow with `F` and no pair count bounds them: far-apart
triangles give no candidates at all. The pair ceiling reuses tessellation
design §3's own `MaxFacetPairTestsPerCall = 8_000_000`, since the predicate
under test is the one tessellation's boolean pre-pass runs.

For a separately bounded constructed mesh, `LoftCrossingAuditBounded` accepts
the construction's explicit triangle and scan ceilings. It uses the same
candidate enumeration and exact contact verdicts; only the resource refusal
changes. The construction owns its size formula and any input-specific gates.

A first pass counts the candidates the pairwise pass will test — the wall-wall
pairs whose boxes overlap, plus those of any cap whose proof failed — with no
pair-sized allocation. Three enumerations report exactly those pairs, each once, and
`newPairScan` (`internal/loftmesh/loft_audit_grid.go`) counts their work
before the candidate pass and keeps the smallest, the sweep on a tie:

- the sweep sorts the boxes along the axis of largest extent and compares
  every pair that overlaps on that axis; a shape whose boxes all overlap
  there (a tall tube, a coil of many turns) compares nearly every pair;
- the grid sizes a uniform grid — each axis's cell the median of up to 1,024
  evenly spaced box extents when that exceeds the span over `F`, else the span
  over `⌈∛F⌉` — and
  records every box once per (x, y) column of the cells its extent meets,
  with its z cell range; it compares every pair of boxes sharing a cell,
  once per shared cell, and reports an overlapping pair only from the cell
  holding the maximum of its two lower corners, a point of both boxes; its
  work is the (box, cell) incidences plus those comparisons, and it is built
  only when its incidences fit under the ceiling and under the current
  smallest count, and its count stops, and the grid is dropped, once its work
  reaches the current smallest count;
- the balanced box tree splits member indices into disjoint halves until
  each leaf holds at most eight. Each node's box is the coordinatewise
  min/max of all descendant triangle boxes. A pair of disjoint node boxes
  contains no contacting triangle pair; a pair of overlapping leaves tests
  their triangle boxes, including boundary contact. A self-node visits its
  left-left, left-right and right-right descendants, and a distinct node
  pair splits one node, so every box-overlapping triangle pair is reported
  exactly once. Its counted work is the node-pair visits plus leaf-pair
  comparisons; the count stops at the current ceiling or smaller scan count.

When all three spatial scans exceed the work ceiling, try a balanced box tree
that splits members in their original order and holds at most two members per
leaf. A mesh producer can list neighboring facets together, as a sweep does
within each station band. Smaller leaves reduce comparisons between their
individual boxes when the leaf boxes overlap. If input order does not fit, try
the same leaf size with the usual spatial splits. Both trees use the same
enclosing boxes and overlap predicates and enumerate the same candidate pairs.
Use the first alternative whose counted work fits the same ceiling. If neither
fits, keep the original refusal.

That pass steps the budget once per unit of the chosen enumeration's work and
refuses under S8 the moment the count passes the ceiling; the count is at
least the candidate count, which is refused against the same ceiling. The
work before an S8 refusal is therefore `O(F log² F + ceiling)`.

For at most 1,000,000 candidates, the second pass builds the list and sorts
each triangle's partners. A larger unstructured audit first checks a second
box tree, one triangle row at a time, against the same work ceiling and every
per-row candidate count. It then repeats that tree query and classifies
complete rows in batches of at most 1,000,000 pairs, except that one row may
hold up to `F-1` pairs. The tree skips a node when its box is disjoint or its
largest triangle index is no greater than the current row index. Each row
sorts its partners, so both paths replay verdicts in lexicographic order and
stop at the same first failing pair. The batch path does not allocate storage
for the complete candidate list or its complete verdict list. Both row scans
step the shared budget for each node visit and leaf comparison; the classifier
steps it once per replayed pair. If the row query exceeds the ceiling after
the selected S8 scan passes, the audit returns S8's resource refusal before
any pair classification.
A patch that fails the projected-patch proof only on orientation gets one
second proof on a reduced patch (`provenProjectedPatch`): the patch without its
inverted triangles, those whose projected sign is not the strict majority sign,
and without every triangle sharing a vertex with one of them. It is tried only
for 1 to 32 inverted triangles. The straight-bevel cone caps need it: each has a
few inverted slivers at the heel root seam. The audit stays exact because the
proof's theorem holds for any triangle set. The reduced patch is the family, so
only pairs inside it are omitted. Every dropped triangle belongs to no family
and is audited against every other triangle, the reduced patch's own included.
The ring and the cap on inverted triangles choose which patches prove, never
soundness. The retry changes no audit verdict except a work-ceiling refusal,
which can now appear or disappear: proven patches can switch the audit from the
cheapest flat scan to the grouped tree scan, which may cost more scan units. In
one measured case the scan units rose from 5,448 to 7,519, so a ceiling of 6,000
made the old audit pass and the new one refuse. With a single patch and a
ceiling of 1,000 the old audit refused and the new one passed. In the sector
join (`internal/revolveshell/sector_join_build.go`) a ceiling refusal makes the
build retry with a coarser cap, so a flip would change the mesh. Sector-join
patches are disjoint, and in both gallery tests scan units only fell (189M to
129M, and 100M to 69M). A patch that fails again, or fails for another reason,
stays whole in the audit as before.
When projected-patch proofs omit within-patch pairs, the row query uses one
tree per proof family and skips only the row's own proven family. It still
counts each visited node and compared box under the same ceiling, then sorts
and classifies the remaining pairs in the same row batches.
The projected-patch producer opts into this row route when a complete
candidate list would be too large. Other projected-patch audits keep the
complete-list route after S8: their row queries can exceed the ceiling even
when the grouped tree's single counting pass fits it.

### Families of one heading

`LoftCrossingAuditByFamilies` is the audit of the mesh mass reading. It groups
triangles that share an edge and whose float normals have the same largest axis
and sign, and offers each group as a projected patch over the other two axes,
with `ManyLoops` set: a face with holes and a strip around a cylinder have more
than one boundary loop. Every other condition of the projected-patch proof
stands, and no two edges of any loops may meet. For projected sign σ, the
family covers a point σ times the winding number of the boundary around it.
The loops meet none of each other, so the winding of the other loops is one
value along a loop. It must be 0 beside a loop whose area sign is σ and σ
beside a loop of the other sign; then every point is covered at most once.
The grouping only proposes. Any error from the audit with families, a contact or
a work limit, runs `LoftCrossingAudit` and returns its result, so the families
never add a refusal or change one's error. They can remove one: a proven family
takes its pairs out of the count, so a mesh that passes the plain audit's pair
ceiling can pass this audit and reach the mass integration.

### Exact tables in row batches

Prepare exact tables only after row preflight succeeds. With no projected
patch proofs, and both broad-phase and contact certificates enabled on
float-lifted input, preflight also runs
`loft_audit_projection.go`'s certified float proofs. Prepare a facet's exact
data when any candidate pair remains undecided. Always prepare z-flat facets
to retain `loft_audit_fan.go`'s exact fan tables. Rational-source audits and
disabled shortcut sets retain complete exact preparation. Projected-patch
audits retain their existing preparation path, since their patch proofs
already remove within-patch pairs.

The projection proofs lift a separating line in a coordinate projection to a
3D separating plane. They prove disjointness, the expected common edge, or the
expected common vertex; an uncertain or zero orientation takes no shortcut.
The helper's comments own each convexity proof and its strict-side conditions.
These are exact triangle-contact predicates over decad's own held geometry;
they reuse the mesh kernel's guarded orientation rather than constructing a
separate sketch scene for each pair.

Each prepared facet keeps exact vertices, its normal and plane, and one exact
projection for each vertex and used axis. Pair classification derives float,
exact and projected corners from immutable shared tables. Selection requires
an ordinary box tree covering every triangle: preflight proves every
box-overlapping pair involving an unselected facet, and disjoint boxes prove
every omitted pair apart. Thus an unselected facet carries a completed proof
of its expected contact with every other facet. Read that cached verdict from
the shared indices without repeating the float checks. This uses completed
pair proofs, never adjacency alone. Filtered or partial row sets cannot create
this cache. The constructor in `loft_audit_selection.go` owns the proof and
the table owns copies of the indexed geometry it certifies.

Proof workers start after row workers join and the caller replays the chunk's
original budget steps. They read immutable geometry and set only per-facet
atomic uncertainty flags. The caller materializes the selection mask after
all workers join. Retain only bounded rows and per-facet flags, never a
complete candidate or verdict list. S8 ceilings, S7 pair charging and
lexicographic refusal order remain the row audit's.

An ordinary streamed audit can retain a prefix of complete rows from the
same immutable box tree and S8 offsets. The per-audit store fits at most
16 MiB of partner IDs and work counts. After full preflight succeeds, the
stream charges the saved work at the original row boundary and uses the
saved sorted partners. Grouped trees, replay budgets and rows outside the
prefix use the existing row query. Serial tree walks batch charges up to
the next budget poll, pair observation or row limit.

`Loft` threads a shared `WorkBudget` (`internal/proofbound/budget.go`) through the audit,
polling at `WorkPollInterval` exactly as `Fillet` / `Chamfer`
/ `Shell` already do (modify §5). Cancellation returns `ctx.Err()`
before commit; the document stays unchanged.

**This audit is unchanged in kind for a chorded pair.** It decides every
pair among the assembled triangle set exactly as stated above; only the
triangle count grows with the station chain (§5.1, §7). §5.1's station cap
keeps `F*(F-1)/2`, and so the candidate count, under the ceiling above, and
§5.1 owns how the soft cap and this hard ceiling relate.

## 7. Table B — the result

| Face | Count | Surface | Roles |
|---|---|---|---|
| `capStart` | 1 | `Plane`, over `p0`'s region | `capStart` |
| `capEnd` | 1 | `Plane`, over `p1`'s region | `capEnd` |
| lower wall triangle | `stations_i` per loop `i` | `Plane` | `side(i,j,0)` |
| upper wall triangle | `stations_i` per loop `i` | `Plane` | `side(i,j,1)` |

`stations_i` is loop `i`'s own chord-cell count — the sum, over that loop's
paired segments, of each pair's own station count `m` (§5.1). `n_i` (the
loop's segment count) is `stations_i`'s special case: `m = 1` for a
`LineSeg` pair, so a loop with no curved pair has `stations_i = n_i` exactly.

**This section is the single owner of every count over a whole LOOP and over
a whole BUILD**, and §5.1's Table C states none of them. Over one loop, each
entity that table gives a cell also totals `stations_i` — the station-vertex
row per side, and the rung-edge row one per station pair — because a loop's
cells form a closed cycle and each cell shares a rung and a station vertex
with each neighbour. The two wall-triangle rows of Table B above are that
same count.

**The assembled triangle count is `F = 2·Σstations + cap triangles`** — the
`2·Σstations` wall triangles above, plus the two caps' own
polygon-with-holes triangulations (§6). **This section is the single owner of
`F`.** A site naming `F` cites this section and states no count of its own.

**This section is the single owner of a loft's `side(i,j,k)` grammar.** `i`
is the loop index — `0` for `Outer`, `1+h` for `Holes[h]`, matching Table
P's own indexing. `j` indexes that loop's flattened CHORD-CELL sequence
(§5.1) — one entry per `LineSeg` pair, `m` entries per curved pair — and
never one entry per recorded segment. `k` is `0` for a cell's lower triangle
and `1` for its upper. A site naming this grammar cites this section and
states no index meaning of its own.

**Lump count is always 1.** The two caps and `2*sum(stations_i)` wall
triangles form one connected, manifold, watertight shell once §6's audit has
passed — no shape in the admitted correspondence
produces a second lump, unlike a modify op's holed both-caps shell (modify
Table B, row B4).

**`Body.Origin()`** is the loft step, role `"body"`, the same uniform rule
every other feature follows (modify §11).

**Placement.** It needs no geometry-specific payload
case: every loft surface is a `Plane`, and evaluator §8 already states "every
v1 surface variant maps to itself under an isometry (plane→plane, …)." A
placed, duplicated, or placed-copied loft body re-evaluates from the same two
recorded profiles: it re-lifts every vertex from the record and applies the
composed motion ONCE — never moving an already-built mesh incrementally, so
`delta` does not accumulate across repeated placements — reproducing the same
roles (modify §11's "roles derive from the record and the deterministic walk
order") and the same pairing, and re-running the Table S gates §4's placement
paragraph names and §6's crossing audit on the rounded vertex set. §5's
whole-shell orientation step re-decides the sign from the placed triangle
set on its own, so a mirror
flips `reversed` and needs no separate winding-flip case — unlike
`facetedPayload.Placed`'s `IsReflection()` handling, which moves a held mesh
rather than re-lifting one.

**A filleted free-form loft keeps its station pairing for its placements** (`placementPairing`,
`internal/loftrecord/pairing_reuse.go`). A placement still runs record validation and S5 on its own planes,
and everything after the pairing. It takes a copy of the held pairing only where both profile records, the
alignment and `RecordArea` are identical to the ones the pairing was made from, and where what making it
charged each work counter fits what that counter has left. Otherwise it pairs in full, so a work-limit
refusal is the unkept build's. A loft whose pairs are all lines and arcs keeps nothing. A loft with an
identical free-form pair keeps nothing either, because `PairRecords`' charges for such a pair depend on the
counters' earlier spending. The kept pairing is never written after it
is made and lives as long as the body. `Body.Digest` leaves it out.

## 8. Mass properties — derived, not asserted

Write `T` for the assembled triangle set §7 counts as `F` — that section's
wall triangles plus the two caps' own triangulations — each triangle
`(A, B, C)` outward-oriented by §5's cap seeding and complete-shell rule
(material on the left, the same walk-order convention every payload already
uses).

**The held volume is a signed sum of tetrahedron volumes from a fixed anchor** —
the standard divergence-theorem reduction for a closed triangulated
boundary, valid for any non-self-intersecting polyhedron regardless of
convexity or hole count, which §6's audit is what makes admissible to use
at all:

```text
Volume = (1/6) * sum_{(A,B,C) in T} (A - anchor) . ((B - anchor) x (C - anchor))
```

**Centroid** is the matching closed form (the standard polyhedron centroid:
a weighted sum of each tetrahedron's own centroid by its signed volume,
divided by the total). Both are **polynomial in the vertex coordinates —
no square root anywhere** — so both reduce to `internal/momentregion`'s existing
discipline: every vertex coordinate is a float, taken exactly as a
`math/big.Rat` (the same "take the floats exactly" rule `internal/polynomial/rat_poly.go`
and `spline_bezier.go` already follow), accumulated into the rational volume
and three rational centroid coordinates (anchored at `p0`'s own
`PlaneRecord.Origin`, mirroring `internal/momentregion`'s own
anchor-then-publish-once discipline, `agent-docs/contained-cut-moments-design.md`'s "Common anchor"). At publication, the volume rounds
once and each centroid coordinate rounds once — the identical `State.AddExact` /
`momentline.TranslateExactMoments` / `State.PublishExact` shape `internal/momentregion` already
implements for a 2D region's exact rational accumulator, extended here to a
3D triangulated boundary rather than invented as new machinery.

**Each cap's own contribution is the exact rational shoelace area of the cap
polygon this construction actually ASSEMBLED (§5), never `internal/momentregion`'s
region integral read directly off the record.** **This paragraph is the
single owner of what a cap's assembled polygon IS**, over the per-cell
cap-boundary entity §5.1's Table C states. A site naming that polygon cites
this paragraph and states no definition of its own. For a
`LineSeg`-only loop whose every station is PINNED (§5.2) the assembled cap
polygon is the region boundary itself, so the shoelace rational equals
`internal/momentregion`'s own region rational there. A TRIMMED `LineSeg` station is a
computed point rather than a recorded one (§5.2), so that equality is not
stated for it: the assembled polygon sits within `delta` of the region the
record denotes. For a CHORDED pair — circular or same-kind Tier A free-form
alike — the assembled cap polygon is
instead the chord chain §5.1 built, whose vertices are the same held float64
stations the triangulation holds, taken exactly as `math/big.Rat`. Reading the
cap term from the built polygon is what keeps a same-kind circular pair's
`Volume`/`Centroid`
exact-rational — `addCircular` (`internal/momentregion`) calls
`dropExact()` unconditionally, so an arc-bearing record's own region integral
never is — and it leaves the caps and the chord-chain wall triangles
integrating over the SAME assembled boundary, with no region-versus-chord
mismatch at the cap seam.

**A same-kind Tier A free-form pair takes that same assembled polygon, for a
DIFFERENT reason.** `addFreeform` (`internal/momentregion`, `agent-docs/spline-design.md`
§5) does NOT drop exactness the way `addCircular` does — it adds each
converted Bézier span's own exact rational Green's-theorem integral into
the SAME region accumulator, so a free-form-only `ProfileRecord`'s own
region integral IS an exact rational. That rational is exact for the
RECORDED curve, though, not for the chord chain §5.1's free-form arm
actually builds: the two are different boundaries wherever a cell's
measured sagitta is positive, so reading the record's own rational as the
cap term would leave the cap integrating a boundary the walls do not
chord — the identical region-versus-chord mismatch the circular case
avoids, reached here even though the record's own integral is exact rather
than absent.

For a chorded wall, `Volume.Value` adds the exact rational
`twistVolumeCorrection` (§5.2) to that held sum before publication. The
correction moves the nominal value from the held triangle pair to its bilinear
ruled patch, on every CHORDED cell §5.2's `maxTwistOffsetUpper` row names —
a degree-1 free-form cell whose chord departure is zero included, since its
twisted straight sides still denote the ruled patch rather than the triangle
pair. `Centroid` applies the matching exact volume and first-moment
corrections. The remaining chord-to-curve, cap and seam differences stay in
their bounds.

**`Volume` is `Exact` exactly when its published rational is representable in
the `units.Value` magnitude it carries, AND the payload's displacement
`delta` is zero, AND its chorded residual `wallLeg + skirtLeg` (§5.2, §8.1) is
zero — never unconditionally.** That single-rounding ceiling is spline design
§3's Tier A rule, and a loft's volume earns it for the same reason a Tier A
free-form region's area does: the integral is exactly rational, and only its
final publication rounds. A body whose `delta` is positive — placed, chorded past §5.2's guaranteed-zero stations, lifted through a frame
whose lift rounds (§5.2's `liftAllow` row), or any combination — composes
`internal/proofbound/bounds.go`'s `SweptVolumeAllow(delta, areaUpper)` on top of
that single rounding, `areaUpper` the exact `PerturbedAreaUpper` over every held
triangle, so `delta` alone is enough to make the reading `Approximate` however
exactly any placement's own rotation or reflection is representable. That term
is REQUIRED whenever `delta > 0`, chorded or not: it is the only charge for
projecting the held caps onto their exact planes and for the faceted cells'
own motion (§8.1). A CHORDED body — circular or same-kind Tier A free-form —
additionally composes the per-cell `wallLeg` and the `skirtLeg` (§5.2). The
exact twist correction is already in the value, so no twist leg is charged
here. The residual is a twin over the chord-to-curve homotopy rather than the
placement's rigid one, and **never a `SweptVolumeAllow`-shaped
`(sectionDelta, areaUpper)` pair**, which charges a build-wide sagitta in place
of each cell's matched departure. §8.1 states which mechanism each leg answers
for. So a positive `sectionDelta` OR a positive `matchedDelta` is enough to make
the reading `Approximate` even where `delta == 0`. The latter is the free-form
zero-sagitta case the base text called out; the former includes the `m = 1`
pair whose two end stations both publish a zero `stationRound` (§5.2, §12).

**A same-kind Tier A free-form pair composes the same allowance from its own
shared parameter.** Each cell reads `SpanSpeedUpper` for its per-side
length/speed bound and `SpanMatchedDeltaUpper` plus `delta` for its held
chord departure (§5.2). Table S row S14 applies only if one of those actual
terms is underivable, non-finite, or saturates during composition.

**`Centroid` publishes three exact rational coordinates as a
`VecMeasurement`, not a `units.Value`.** Round each coordinate once into the
returned `r3.Vec`. Its `Bound` is the length radius enclosing all three
coordinate-rounding errors, and it is `Exact` only when every coordinate has
zero rounding error and the payload's displacement `delta`, `sectionDelta`
and `matchedDelta` are all zero. This is the existing `internal/momentregion` centroid
publication pattern, extended from the plane-local two-coordinate result to
this 3D triangulated boundary.

**A placed or chorded body widens that radius by one shift of the held
centroid, `epsV · R_c / clearance`** (`agent-docs/loft-gear-bounds-design.md` §3
owns the derivation). The value has already taken the exact bilinear-patch
volume and first-moment corrections. `epsV` bounds the MEASURE of the region
where the true solid and that corrected body differ: the vertex sweep
`SweptVolumeAllow(delta, areaUpper)` beside the chord-to-curve homotopy's
per-cell `wallLeg` and its `skirtLeg`. The cap and seam volume legs are signed
identities rather than swept material and do not enter it. `R_c` bounds how
far any point of that region lies from the PUBLISHED centroid: the farthest
held vertex from it, plus its rounding, plus `max(matchedDelta, delta)`. It
is the body's own size, never its distance from the mass anchor.
`clearance` is the exact rational corrected volume minus `Volume`'s own
allowance, rounded down once — a proven lower bound on the true volume. A
build whose `Volume` allowance is not smaller than the held volume leaves no
positive clearance, and the centroid is unstateable — refused
`ErrUnsupported` (Table S, S12) rather than published with a bound nobody
could use.

**`Area` is never Exact.** A triangle's own area is `(1/2) * |(B-A) x
(C-A)|` — a square root of a rational, generically irrational — so a wall
triangle's area contribution carries a proven outward bound derived at that
triangle's OWN scale: `(B-A) x (C-A)` is taken over exact rationals (the same
"take the floats exactly" lift the volume sum already uses), its squared norm
is therefore an exact rational, and `internal/proofbound/rational.go`'s outward-rounded
`RatSqrtDown` / `RatSqrtUp` bracket that rational's square root. The published
bound sums those per-triangle enclosure widths beside the summation loop's own
slop (`internal/proofbound/bounds.go`'s `SumSlop`). **Both of those two terms are upper bounds
nudged outward once per triangle, so each can SATURATE at `+Inf` on a wall set
whose areas approach `float64`'s own ceiling — while the plain sum they speak
for stays finite by rounding whole triangles away. A saturated term states no
scale, so the published bound is `+Inf`, never the zero `SumSlop` reports for a
non-finite `absSum`**: the enclosure widths are exactly zero whenever every
triangle's own area is representable, so the two together would otherwise leave
a saturated sum claiming `Exact` over mass it has already swallowed, with a true
error that here runs past `MaxFloat64`. The bound is derived at each
triangle's OWN scale rather than off the held total because a float cross
product's forward error scales with its products rather than with its result,
so on a thin triangle it exceeds any total-scaled bound by roughly one over
the triangle's aspect ratio — and Table B's diagonal split makes thin walls
the ordinary case for a short loft over long recorded `LineSeg`s.
Spline design §3 states the identical asymmetry for arc length. A loft's
`Area` is the two caps' own exact rational SHOELACE area over the polygon
this construction assembled (above), contributing no rounding bound of its
own (the section map's charge below is a separate term), plus one mixed wall
reading. A `LineSeg` cell contributes its held triangles'
proven-bound sum. A chorded cell contributes `CellBilinearArea`'s midpoint and
bound for its bilinear ruled patch (§5.2). The total is
`Approximate` with a proven bound whenever at least one wall triangle has
nonzero area, which the admitted correspondence always gives.

A body whose `delta` is positive (§5.2) adds one further term to that total:
the per-triangle area allowance `internal/proofbound/bounds.go`'s `PerturbedTriangleAreaAllow`
states, summed over every wall AND cap triangle. The caps need it as much as
the walls do — a cap's contribution is the assembled chord polygon's exact
rational area (above), and the built cap triangles are within `delta` of the
points that polygon's own vertices denote.

**Each cap also takes its section map's charge.** The shoelace area is a
plane-local reading. The cap the record denotes is that polygon's image under
`B·[U V]`, the section frame's held `U` and `V` and the placement's held basis
read as exact rationals (`massmoment.PlaneMap`). r3 keeps that map orthonormal
only to rounding, and a placement composed through `r3.Transform.Then` drifts
further with every composition, so the image's area is the plane-local area
times a factor within the map's orthonormality defect `e` of 1
(`agent-docs/evaluator-design.md` §5.1). `loftrecord.chargeCapMaps` widens each
cap face's bound by `e·(|A| + bound)` (`massmoment.MapCharge.AreaOf`), each cap
under its own section's frame, before any reading composes that bound. The
body's `Area` takes the larger of the two caps' `e` over its whole total, which
covers both cap terms since every face area is nonnegative. The wall triangles
read their areas from the placed vertices, whose departure from the denoted
corners `delta` already bounds, so they take no map charge. A map whose
columns are exactly orthonormal, such as world-XY frames under the identity or
an exact quarter turn, reads `e = 0` and leaves every bound bit for bit.

A CHORDED body's `Area` reaches for TWO further terms, and §5.2's table owns
both.

- **The cap term.** A cap's held reading is the assembled chord
  polygon's shoelace area, and the region that cap's recorded boundary
  denotes differs from it by at most `capAreaAllow` — the per-cell tube over
  that cap's charged cells (§5.2). The two caps' `capAreaAllow`s enter `Area`'s bound
  directly, with no plane-offset division of any kind: a cap's area gap is an
  area gap whether or not its own plane passes through the anchor. Each cap
  face's own `Area` takes its own `capAreaAllow` the same way, times `1 + e` of
  that cap's section map. A cap takes none where every pairing of its loops is
  line to line; a straight side paired with a curved one takes the pairing's
  term at its own length, which covers that cap and is loose. A hole whose area
  is read from its recorded circle takes none either. With this term a cap's
  bound can stop being finite, and `Unstitch` and `Stitch` then refuse the
  derived body; a finite bound can lie beyond a `Verify` tolerance. A chorded
  side's wall faces and rims stay the straight pieces the build made: their
  `Face.Area` and `Edge.Length` carry no curve term.
- **The wall term is the SUM of two independent residual legs beside the
  chorded wall reading's own bound.** `CellBilinearArea` publishes the
  bilinear patch directly, so no held-to-bilinear twist allowance remains.
  The RULED leg `cellChordCurveAreaAllow` owns `|bilinear − true|` and the
  STATION-SHIFT leg `CellStationShiftAreaAllow` owns the step from held
  corners to the stations they denote. Each is a row of §5.2's table with its
  own derivation, rounding direction and refusal. A triangle's own
  `PerturbedTriangleAreaAllow` is NOT that leg:
  it bounds a triangle's area step, an expression of the same shape and order
  over a different quantity, and which of the two is larger is a fact about
  the cell rather than an identity.
  `CellChordCurveAreaUpper` is NONE of the three — that helper bounds the true
  surface's own area from ABOVE (§5.2), which is what the volume leg's flux
  identity needs and is not a bound on a DIFFERENCE of areas — and
  `CellTwistVolumeAllow` bounds a volume rather than an area. Substituting
  either would publish a number that bounds a different quantity than the one
  the reading states.

**A chorded body's `Area` is published at build, like every other
measurement.** A `Body` caches `Volume` / `Centroid` / `Area` / `Bounds` with no
staging error path, so a chorded `Area`'s VALUE is the mixed wall reading above plus the two
caps' own exact rational area, and its BOUND composes the wall reading and cap
terms this section already derives with the wall's own two residual legs and the
two caps' `capAreaAllow`s. Both excesses are charged wherever §5.2's
`sectionDelta` or its `matchedDelta` is positive, never on a segment kind, so
a `LineSeg`-only build is untouched —
its walls chord nothing, both terms are exactly zero, and its `Area` is the
held triangle sum this section already derives. The wall's station-shift leg carries
the payload's own `delta` as a factor, so it too is exactly zero on that same
unplaced `LineSeg`-only build.

**A same-kind Tier A free-form pair uses the existing wall-area helpers
without a new `Area` derivation.** Its `SpanSpeedUpper` and
`SpanMatchedDeltaUpper` inputs satisfy the same per-cell helper contracts
under §5.1's shared native parameter; `delta` adds the held-station
displacement.

**`Bounds` is Exact only when BOTH the payload's displacement `delta` and its
section displacement `sectionDelta` (§5.2) are zero.** Every vertex is
already treated as exact where `delta` is zero (§5, §5.2); the axis-aligned box is
the componentwise min/max over that vertex set, the same componentwise-extreme
reasoning Extrude's `Bounds` applies to its own candidate set — no new
rounding is introduced by comparing exact numbers, and what is shared is that
min/max step, never a claim about the other feature's own inputs.
**`Bounds.Bound` is `AbsSumUpper(delta, sectionDelta)`, the
SUM of the two terms, never `delta` alone.** A chorded curve bulges OUTSIDE
the station polygon that holds its vertices, so a box that carried only
`delta` would understate the box the true recorded curve actually occupies —
the one direction that is unsound, since `Verify`'s box-disjointness proof
(Table D row D3) reads `Bounds` to certify two bodies apart, and a box too
small for its own body can certify a pair apart that is not. Composing both
terms is what keeps that certificate sound for a chorded body exactly as it
already is for a `LineSeg`-only one, where `sectionDelta` is zero and the sum
reduces to `delta` unchanged. **A chorded body's `Bounds` takes its exactness
from the two published term values, never from the segment kind.** A curved
`m = 1` pair whose two end stations are both pinned (§5.2) can publish
`delta == 0` and still widen the box through a positive `sectionDelta`,
because the box is about the TRUE recorded curve between those stations and
not about the vertices alone. An exact degree-1 Tier A `NURBSSeg` can publish
`sectionDelta == 0`; where its `delta` is also zero, `Bounds` is `Exact`
under the rule above.

**Vertex position, edge length, and face area follow the standing rules
already governing every other analytic payload, each composed with the
payload's own displacement `delta`.** Where `delta` is exactly zero a
position is Exact by construction (§5), while a straight edge's length and a
triangle's own `Area()` need a square root and are `Approximate` with a
proven bound, Exact only when that particular evaluation happens to be
exactly representable — the same standard Extrude's own `LineSeg` walls and
edges already carry. Where `delta` is positive, all three readings carry it:
a vertex position publishes `delta` itself as its bound, and an edge length
and a face area each add a strictly positive `delta` term to the bound they
would otherwise publish, so none of the three is Exact however exactly its
own evaluation happens to come out.

### 8.1 The twist correction and the residual volume legs

**`Volume.Value` applies the exact signed twist correction, and its bound
composes the vertex sweep, the per-cell wall leg and the skirt by
`AbsSumUpper`.** `agent-docs/loft-gear-bounds-design.md` §2 owns the derivation; each
leg's helper lives in `internal/proofbound/bounds.go`. The correction moves the
nominal boundary from held triangles to bilinear ruled patches; the legs bound
the gap from that ruled body to the true solid.

| Leg | The mechanism it answers for | Where its derivation lives |
|---|---|---|
| **twist correction** | `twistVolumeCorrection` and `twistMomentCorrection`. The ruled patch is not the surface the held tetrahedron sum integrates | `CellTwistVolume` gives the exact signed volume identity `det(a,T,b)/12`. `CellTwistMoment` integrates `q_i² n_i/2` exactly for the bilinear patch and held facets, producing all three corrected first moments. Exact rational summation preserves signs and cross-cell cancellation |
| **vertex sweep** | `SweptVolumeAllow(delta, PerturbedAreaUpper)`. With `delta > 0` the held caps leave their exact planes and every faceted cell sits up to `delta` from the corners it denotes; projecting the caps onto their planes and moving those cells to their corners each move held triangles at speed at most `delta` | `agent-docs/loft-gear-bounds-design.md` §2, steps 1 and 2; `PerturbedAreaUpper` reads every triangle's area and edge lengths in exact dyadic arithmetic |
| **wall** | `wallLeg`. Every point of a CHARGED cell's bilinear ruled patch moves along the straight path to the curve point AT ITS OWN PARAMETER, a motion of at most that cell's `cellMatched_k` | `CellChordCurveAreaUpper`'s own doc comment, whose `eA·eB` product bounds the area of every surface the homotopy visits, ABSOLUTELY — never a held facet area plus an excess |
| **skirt** | `skirtLeg`. The strip between the held seam and its projection onto the cap plane is at most `delta` wide and moves at most `matchedDelta` | `agent-docs/loft-gear-bounds-design.md` §2, step 2, over `seamPerimeterUpper` summed over every seam cell |

**The legs are sound because the chain moves a CLOSED surface at every step.**
The winding number about a point changes only when the moving surface passes
through it, so the volume change is at most the measure each step sweeps. The
cap's in-plane change is the filling's rank-two map, which sweeps nothing, and
the seam's departure from the cap plane is the skirt. No cap or seam residue
of an open-patch by-parts split remains, and none is charged.

**No leg may be dropped for another's incidental slack.** Omitting the twist
correction understates a twisted pairing's true gap; omitting the vertex sweep
understates a placed loft; omitting the wall leg understates a chorded wall
(`TestRea1f939e92deb549`).

**`Centroid` reads no residual leg as a moment.** It applies the exact twist
correction, then spends the measure legs alone in its shift form; §8's
`Centroid` paragraph states the composition.


## 9. Table D — downstream

| D | Consumer | Reads | Increment-1 status |
|---|---|---|---|
| **D1** | `Tessellate` / `STL` / `OBJ` | the payload | A solid restates the complete held triangle set; a surface-result sheet restates `tris[:walls]` and omits both recorded cap ranges. Both copy held vertices and wall winding without chording or motion. The returned `Bound` is the payload's facet departure `AbsSumUpper(matchedDelta, maxTwistOffsetUpper)` (§5.2); `Bounds.Bound` remains the distinct set-containment reading `AbsSumUpper(delta, sectionDelta)`. The sheet runs `agent-docs/tessellation-design.md` §1.2's audits and publishes no occupied-volume proof |
| **D2** | the mesh boolean (`Union`/`Cut`/`Intersect`, evaluator §9) | the tessellation | a first-class operand, with no new boolean code — a solid loft is another all-planar operand. A solid loft whose facet departure is exactly zero is admitted through the existing all-planar zero-bound path (`agent-docs/evaluator-design.md` §2 — "the VOLUME of an all-planar pair whose contact points round exactly"); one whose facet departure is positive hands the boolean that same term as the operand displacement every other nonzero-bound operand already carries (`internal/meshbool`'s `RimBound`), so the result's volume is `Approximate` like any other. It is D1's own two-term reading and never a subset of it, since what a boolean intersects is the FACET. **Exactness follows the published values, not whether the loft is chorded**: an exact degree-1 Tier A `NURBSSeg` can take the zero-bound path where both terms are zero, while a curved `m = 1` pair with pinned end stations still carries its positive `matchedDelta` even at `delta == 0` |
| **D3** | Interference (`agent-docs/interference-design.md`) | box separation (D6-style) reads `Bounds` directly; the read-only mesh-boolean path reads D2's tessellation | box-disjoint pairs prove only their disjoint-interior interference relation (`Bounds` carries the payload's own two-term `AbsSumUpper(delta, sectionDelta)`, §5.2, §8). `Verify` is `Sound` only when every other required or requested body and pair check is decided and trusted; a pair needing the mesh boolean works, through D2; a pair needing the analytic containment/pair kernel stays `Suspect` until a loft case is added to `internal/clearance/pairkernel/geom.go`'s payload switch — identical staging to the cup's own D6 row in `agent-docs/modify-design.md` |
| **D4** | Clearance (`WithClearances`, `agent-docs/clearance-design.md`) | the analytic pair kernel's payload switch | `WithClearances` stays `Suspect`, even for a box-disjoint pair: box separation proves disjoint interiors but does not measure the gap. No loft case exists in the kernel yet. |
| **D5** | `Wall` / `Undercut` / `ConcaveRadius` (verification §6, `internal/survey2d/wall_kernel.go`) | one constant 2D cross-section (a prism's section, a revolve's meridian) | The corresponding requested survey reports the staged refusal (`DiagUnsupportedSurveyPayload`, its matching `Survey`, `Suspect`) — a loft is a payload class `runSurveys`' three type switches do not name, so it falls to their `default` arm rather than a numerically undecided result. A loft's cross-section varies continuously between the two profiles, so the existing spanning-disk / meridian-walk reduction does not reach it; `agent-docs/modify-design.md` Part R DX9 states the identical cap-blend reason: "not one constant section at one height… the existing 2D spanning-disk proof does not decide them" |
| **D6** | `Verify` — structural audit + tolerance gate | topology + measurements | valid by construction once §6's audit has passed (modify §1's standard; §4's gate-order paragraph owns where that audit sits); the tolerance gate judges `Volume`/`Area`/`Centroid`/`Bounds` on the terms §8 derives, and wherever the payload's `delta` is positive all four carry it. A **surface-result** sheet takes `agent-docs/surface-design.md` §9.1's own validity audit instead: it reads `ValidityValid` whenever `sectionDelta` is exactly zero and the build holds no CHORDED cell, since §6's crossing audit already ran over the complete held triangle set — walls and both omitted caps together — before the body could be returned at all, and non-self-intersection of the walls alone follows from that. A positive `sectionDelta` leaves `ValidityUndecided`: the held chords are only within that displacement of the curved surface the body denotes, so the audit's proof does not transfer. A CHORDED build (§5.2's `maxTwistOffsetUpper` row) at zero `sectionDelta` — a degree-1 free-form pair — leaves it undecided too: each wall cell denotes a bilinear ruled patch, and the audit cleared the triangle pair instead |
| **D7** | `Transform` / `Copy` | the payload | `Transform` retires the input; `Copy` leaves it live. No geometry-specific payload case is needed (§7) — every reading composes the payload's own proven displacement `delta` (§5, §8). |
| **D8** | `Fillet` | matching axial solid loft sections | §17 rewrites selected analytic corners on both records, re-audits the section and rebuilds through `loftrecord.Build`. The result carries the same loft measurements and tessellation proofs as D1/D6. |

## 10. Provenance and deterministic evaluation

A loft call converts both live profiles and planes to structural records before
pairing. The evaluator reads only those records and the copied alignment
options, never either live sketch. Pairing (Table P), construction (§5), and
audit (§6) are deterministic functions of those values.

The result receives a fresh private producer identity. Its roles index the
result payload's loops, segments, and wall cells, so `FaceCreatedBy` remains
stable without exposing or persisting the producer number.

## 11. Cancellation and work budget

Covered in full by §6, which owns the audit's budget, its ceiling and its
cancellation. §13's fixture wall-clock budget paragraph owns the build cost
model.

## 12. Increments

The PR labels below are count-free and consume no global evaluator increment. Every row except PR 5 has landed.

| PR | Lands | Still refused after it |
|---|---|---|
| 1 | `Loft`, structural profile conversion and the `Alignment` method, Table P pairing + Table S gates S1–S5/S9–S11, the flat-triangle wall construction (§5), the crossing audit (§6, Table S S6's RECORDED arm, S7's audit arm, S8), `Volume` / `Centroid` (§8's rational accumulator) / `Area` / `Bounds`, `Verify` (D6: the structural audit and the tolerance gate over all four). **This row is landed.** | same-kind `CircleSeg`/`ArcSeg` correspondence; N-section/guide-rail/centerline loft; `Transform`/`Copy`; reversed correspondence; surveys, clearance, interference beyond box-disjoint |
| 2a | `Transform` / `Copy` (D7): the payload's own proven displacement term `delta` (§5), composed into every vertex, edge length, face area, and all four body measurements; Table S gains S12 and S13. **This row is landed.** | D1/D2 (`Tessellate`/`STL`/`OBJ`, mesh-boolean admission); D3/D4's analytic-kernel case; D5 |
| 2b | `Tessellate` / `STL` / `OBJ` (D1), mesh-boolean admission (D2). **This row is landed.** | D3/D4's analytic-kernel case, D5 |
| 3 | same-kind `CircleSeg`/`ArcSeg` correspondence (§1): the chord-chain construction and its shared station generator (§5.1), every term §5.2's table lists that a chorded build reaches — the certified per-cell sagitta and the `sectionDelta` it publishes, the `stationRound` term `delta` gains, the `matchedDelta` those two compose, the exact bilinear-patch volume and first-moment corrections with three residual volume terms (§8.1), and the wall's certified bilinear-area reading with two residual area legs beside the two caps' `capAreaAllow` (§8) — composed into `Volume`/`Centroid`/`Area`/`Bounds`, Table S gates S14–S16, S6's COMPUTED arm, and S7's structural walk-sense arm (P5). **This row is landed.** | mixed-kind correspondence, permanently (§1); N-section and guide-rail/centerline lofts; a loft case in `internal/clearance/pairkernel/geom.go`; a non-constant-cross-section wall survey kernel |
| 4 | same-kind Tier A free-form correspondence (§1): integrate the shared station generator (§5.1), the existing free-form `stationRound`, sagitta, `SpanSpeedUpper` length/speed bound, and `SpanMatchedDeltaUpper` native-parameter bound plus `delta`, and the exact per-cell `SpanTangentEnergyUpper` energy (§5.2) into `Volume`/`Centroid`/`Area`/`Bounds`, and land Table S row S17. **This row is landed.** | mixed-kind correspondence, permanently (§1); a same-kind Tier A free-form pair whose two curves reduce to different Bézier span counts (S17); N-section and guide-rail/centerline lofts; a loft case in `internal/clearance/pairkernel/geom.go`; a non-constant-cross-section wall survey kernel |
| 4b | `agent-docs/loft-gear-bounds-design.md`'s five increments: the per-cell volume residual with its skirt leg and the per-cell cap tube (§8, §8.1), the centroid shift form (§8), the chord target read from the section's feature size with bisection on the matched departure (§5.1), the sweep-enumerated crossing audit with one proof per cap (§6), and the scaled ceilings — `stationCap(P)` (§5.1), the raised free-form work ceiling (§5.1) and the `1 << 28` reconstruction ceiling — under which full helical gear outlines up to 69 teeth build and verify `Sound`. **This row is landed.** | a detached record past 11585 reconstruction chords (the same gear at 70 teeth), and an authenticated `Loft` past the 46340-chord cap of its `1 << 32` limit (below); every item PR 4's row still lists |
| 4c | Exact common subdivision admits different Bézier span counts for a same-kind Tier A free-form pair (§5.1) and retires S17. **This row is landed.** | N-section and guide-rail/centerline lofts; a loft case in `internal/clearance/pairkernel/geom.go`; a non-constant-cross-section wall survey kernel |
| 5 (reach, not committed by this document) | N-section and guide-rail/centerline lofts beyond the classes `LoftSections` admits (`agent-docs/loft-sections-design.md`), a loft case in `internal/clearance/pairkernel/geom.go`, a non-constant-cross-section wall survey kernel | — |

The PR 4b row records its original resource gate. An authenticated public Loft
now uses a private `1 << 32` reconstruction cap for each profile, while
detached records retain `1 << 28` (`agent-docs/loft-gear-bounds-design.md` §7).

**The four measurements ship with the operation.** A `Body` caches `Volume` / `Centroid` / `Area` / `Bounds` at
build, its accessors return that cache with no staging error path, and `Exact` is `Exactness`'s zero value. A
`Loft` published without §8's derivations would answer `Volume()` with a proven-exact zero and `Verify` would call
it `Sound`, a confidently wrong number, which is the outcome core §1 exists to prevent. §8 derives all four in
closed form from the triangle set the construction already builds. The tolerance gate needs one piece of
per-payload wiring beside them: `pairkernel.BodyGateDiameter` (verification §3) reads a `loftPayload`'s reference
off its own held vertex set, because `Area` is always `Approximate` (§8) and a body with no reference diameter can
never clear the gate's relative tolerance.

On an uncurved payload whose `delta` is zero — every paired segment a
`LineSeg` whose two stations §5.2 PINS, under `r3.Identity()` — every vertex
is exact (§5), so the vertex set's own maximum IS the body's true diameter
and the arm reports the shared reader's answer unchanged, with no subtraction
and no rounding of its own. That answer is the largest `float64` at or below
the true diameter, since the reader publishes every witness maximum rounded
toward zero (verification §3).

**For a same-kind circular pair whose every station publishes a zero
`stationRound` (§5.2) the vertex set's own maximum is at or below the body's
true diameter, never necessarily equal to it**: a station at a zero
`stationRound` lies ON the recorded curve rather than at an extreme of it, and
the true boundary can bulge past the station polygon (§5.2). The standing is
earned from that PUBLISHED zero and never from the station's kind: an
untrimmed `ArcSeg`'s `t == 1` end is PINNED yet sits its own arc-end radial
residual OFF the denoted curve, outward as easily as inward, so a pin alone
would grant a lower bound the geometry does not support. The arm's reasoning
holds there unchanged, because it only ever needs the held reading to be a
sound LOWER bound: every witness is a real point of the true boundary, so no
true pairwise distance it could be missing exceeds the diameter it would have
measured directly.

**A COMPUTED station's KIND earns it no such standing, and wherever its own
`stationRound` is positive the unshrunk reading is not a lower bound over
one**: the circular walk reaches it through `math.Sincos` and §5.1's
free-form arm through its own dyadic bisection, and either way it sits only
within that bound of the point the record denotes (§5.2), so it can sit OUTWARD of the
true boundary and the raw station-set maximum can EXCEED the true diameter —
the unsound direction, since an overstated reference loosens the relative
tolerance gate toward a false `Sound`. **A payload whose `delta` is positive
holds every vertex only within `delta` of its true position, so each of the
two farthest points can move by `delta` and the reported reference is the
held diameter minus `2*delta`, rounded down**: an understated reference can
only tighten the gate into a false `Suspect`. The arm applies that
subtraction on the value `delta` takes, never on the station's kind and never
on the body having been placed. A shrink that collapses to zero or below
reports no diameter at all, the same answer any other unusable magnitude
gets — a defensive branch rather than a reachable reference-less `Suspect`,
since the divergence theorem bounds a closed boundary's own volume by `d*A/3`
for `d` the vertex-set diameter and `A` the held surface area, so a `delta`
at or above `d/2` makes `sweptVolumeAllow`'s `delta*A` at least `3/2` of the
held volume and S12 refuses that build before any gate reads it.

**A curved pair chorded at `m = 1` (§5.1) has no interior station, and no
curved pair is GUARANTEED a zero `stationRound` by its kind at all** — §5.2's
guaranteed-zero list holds no circular entry, since an untrimmed `ArcSeg`'s
`t == 1` end carries the arc-end radial residual and every other circular end
is computed. An untrimmed `ArcSeg` pair at `m = 1` publishes a zero
`stationRound` exactly where that residual is zero on both of its sides,
which the RECORD can prove and the kind cannot; on such a pair `delta` is
zero, so the arm reports the unshrunk reading exactly as in the uncurved
case, and the zero-`stationRound` argument above covers it without needing
`sectionDelta`, which bounds how far the BUILT WALL departs from the curve
between those two exact stations — a question the diameter-witness argument
never asks. **Every other `m = 1` pair — an untrimmed `ArcSeg` end whose
radial residual is positive, every `CircleSeg` end, quarter turns included,
and a trimmed `ArcSeg` end — carries whatever `stationRound` §5.2 proves for
it, and the arm shrinks by `2*delta` at that proven value.** Where such a
station's own `circularWalkEndBound` proves that bound zero, the arm reads the
resulting zero `delta` BY VALUE and reports the unshrunk reading, exactly as
it does for any other `delta`.

## 13. Required tests

Every test asserts on computed geometry — coordinates, volumes, residuals —
never merely that a call ran (project rule).

**Every fixture below is an UNPLACED body unless its own bullet says
otherwise** — its accumulated motion is `r3.Identity()`, the test §5.2's
`placeAllow` row owns. Unplaced is not the same as zero-`delta`, and a zero
`delta` is only one input to an exactness or zero-bound assertion: every such
assertion reads all terms its published rule names. An unplaced chorded
fixture is granted a zero `delta` only where every one of its stations is
proven by §5.2's table to publish a zero `stationRound`, so each such assertion
below names the published values that make it exact or approximate.

**The fixture wall-clock budget.** Every fixture in this section builds its
loft in 2 seconds or less, and at most three of them chord a curve at the
calibrated `loftmesh.ChordFraction` (§14) rather than at a coarse or explicitly
forced station count; a fixture whose build needs longer runs behind
`testing.Short()` rather than shipping in the default `go test ./...` run.
**This paragraph is the single owner of the build cost model.** §6's audit
is the phase this budget governs: it tests every pair among the assembled
triangle set, so its cost grows with the square of `F` (§7), while pairing
and construction are linear in `Σstations`, which chording puts above `Σn_i`
(§5.1). A site naming the build cost model cites this paragraph and states
no cost of its own. The budget bounds which fixtures ship, never what the
evaluator admits: a station count that misses it is a fixture this section
excludes, never a reason to loosen §5.1's chord target or its cap.

- **Pairing**: hole-count mismatch → S1; segment-count mismatch → S2;
  mixed-kind segment pair → S3; a same-kind Tier A free-form pair whose two
  Bézier span counts differ → exact common subdivision (§5.1), with S15
  when its common slot count exceeds the current station allowance; a same-kind Tier A free-form
  pair reaches S14 only when an actual certified term answers `+Inf`, never
  on its kind and never through S3; a same-kind `CircleSeg` pair
  whose two recorded `CCW` flags disagree → S7's `ErrDegenerate` from its
  STRUCTURAL arm, asserted to refuse at the phase §4's gate-order paragraph
  assigns that arm rather than from the AUDIT arm, so the fixture pins the
  gate's position and not only its sentinel; malformed
  `Alignment` (wrong length or out-of-range offset) → S4; geometrically coplanar sections →
  S5, including two
  distinct `PlaneRecord`s with the same plane but rotated `U`/`V` bases; a
  nonzero alignment offset pairs the expected rotated vertex, asserted on the
  built wall's own coordinates. A
  two-hole fixture whose recorded `Holes` order is swapped between the two
  profiles MUST assert the two ordinal pairings by wall coordinates, or S7 for
  the resulting crossed correspondence; a nearest-hole matcher MUST fail it.
- **Construction**: every wall/cap edge bounds exactly two faces; every
  triangle has positive area; each cell contributes exactly the entities
  §5.1's Table C gives it, at that table's own counts; the two caps'
  triangulation matches `triangulate.go`'s existing polygon-with-holes output
  over the cap polygon §8's cap-contribution paragraph says this construction
  ASSEMBLED, whichever of that paragraph's two cases the loop falls in, and
  never over the record's region for a chorded profile; matching
  counter-clockwise square `LineSeg` profiles on
  identity frames at `z=0` and `z=1` first assert that `capStart` reverses `p0`'s
  triangulation while `capEnd` retains `p1`'s, with every cap-boundary edge
  opposite its wall neighbor; that fixture then normalizes all wall and cap
  windings to a positive signed tetrahedron sum before mass properties and
  tessellation read the payload; a junction's `Edge.IsConvex` matches its
  hand-computed walked-boundary turn; an outer rim is convex and a hole rim is
  concave. An
  untwisted congruent parallel loft with one outer side deliberately split
  into two collinear `LineSeg`s retains exactly two `Plane` faces per wall
  cell. At the flat split rung, the preceding cell's lower triangle and the
  next cell's upper triangle remain distinct faces. Every retained flat
  diagonal and that rung report `IsConvex() == false`, are selected by
  `Concave()`, and are not selected by `Convex()`. A collapsed
  (coincident-vertex) segment pair → S6's RECORDED arm, asserted on
  `ErrDegenerate`; a same-kind circular pair recorded at ZERO RADIUS on
  exactly ONE side reaches S16 ahead of that arm and is asserted on
  `ErrUnsupported`, while one at zero radius on BOTH sides whose collapsing
  cell consumes two PINNED stations (§5.2) reaches that same arm and that
  same sentinel; a pair whose collapsing cell holds a COMPUTED station on
  either section — two computed stations rounding to the same float64 (§5.1),
  and a cell whose two stations differ in provenance alike — reaches S6's
  COMPUTED arm instead, asserted on `ErrUnsupported` and not merely on being
  refused.
- **Audit**: a deliberately over-twisted correspondence (e.g. an intentional
  wrong `Alignment` offset on a non-convex profile) proves a
  crossing → S7, asserted against the specific triangle pair the crossing
  predicate found; two matching square `LineSeg` profiles on parallel planes
  pass when their coplanar cap-triangulation pairs and coplanar wall-diagonal
  pairs are admitted through `triTriCoplanarSharedEdge`. The same pairs remain
  `contactRegion` in `triTriClassify`, proving that the adjacency helper does
  not change mesh-boolean contact classification. Consecutive wall pairs
  classify as the expected shared vertex §5.1's Table C gives them, whether
  that station is recorded or generated. A vertex-sharing wall pair that crosses
  away from that vertex → S7. Two valid square `LineSeg` profiles with `p0` frame
  `U=(1,0,0)`, `V=(0,1,0)`, origin `(0,0,0)` and `p1` frame
  `U=(-1,0,0)`, `V=(0,1,0)`, origin `(1,0,1)`, carrying the same local
  square, make cell 0's two triangles share their recorded diagonal but
  overlap in area; the audit rejects them as S7. A synthetic triangle set
  whose candidate count exceeds the fixed pair-test budget → S8, refused
  before any pair test; a many-sided prism whose `F*(F-1)/2` exceeds it builds,
  because S8 counts candidates; a tall open tube, and a many-sided tall loft,
  build through the grid, whose work stays a small multiple of their
  candidates where the sweep would scan nearly every pair; a stack of
  mutually overlapping triangles whose candidates pass the ceiling refuses
  before any pair test; a set past the triangle ceiling refuses before S6.
  The grid reports every box-overlapping pair exactly once on random,
  tube, helical, flat-lattice and repeated boxes. The sweep's candidate list equals the
  box-overlap set on the chorded wedge and the crossing
  fixtures, and the structured audit's verdict, refused pair included, equals
  the zero-shortcut reference's on real lofts and on caps mutated to fail each
  of the cap proof's conditions.
- **Mass properties**: a scaled cube-like loft (two congruent squares,
  parallel planes, no twist) reproduces the closed-form prism volume and all
  three centroid coordinates exactly. The fixture asserts `Volume` is `Exact`
  only when its rational is representable, and `Centroid` is `Exact` only when
  every coordinate is representable. A non-representable volume carries its
  single-rounding bound; a non-representable centroid coordinate makes the
  centroid `Approximate` with a length-radius bound enclosing all three
  coordinate-rounding errors (mirroring spline design Table F's own 293/18 vs
  293/2 worked example). `Area` is `Approximate` whenever any wall triangle
  has nonzero area, and its reported bound ENCLOSES `|held - true|` against a
  high-precision reference, never merely asserted present — over a table of
  slivers of steeply falling aspect ratio and at least one large-coordinate
  case (no loft test builds that table yet), and over a many-triangle wall set so the summation loop is covered
  beside the per-triangle brackets. One fixture, not yet implemented (no test builds it; the derivation stands), drives the summation SCALE to
  `+Inf` while the summed value stays finite and every triangle's own bracket
  has zero width — two congruent rectangles of width 2^-27 and height
  2^27 − 2^-26 on the planes z = 0 and z = 2^996, whose four long wall
  triangles have area exactly `MaxFloat64`/4 and whose four short ones have
  area exactly 2^968 — and asserts the published bound is `+Inf` and the
  reading `Approximate`, never a zero bound over a value that has swallowed
  whole triangles. `Bounds` matches the exact per-vertex componentwise extreme.
- **Same-kind circular pairs (§5.1, §5.2)**: a 90° radius-5 arc paired with
  itself between `z=0` and `z=10` at the calibrated `loftmesh.ChordFraction` (§14)
  builds, and `|Volume.Value - (π·25/4)·10| <= Volume.Bound` against the
  closed-form quarter-wedge volume; `Extrude` on the same untwisted
  congruent section is an independent oracle whose measurement interval
  overlaps this one. A pair with different radii and sweeps on its two sides
  takes the shared `m` the joint walk-up settles on, and each side's
  CERTIFIED sagitta at that shared `m` is at or below its own target, checked
  over `math/big.Rat`. `sectionDelta` on a loop with two curved pairs of different
  curvature equals the LARGER pair's own measured sagitta, never their sum,
  over `big.Rat`. **A THRESHOLD FIXTURE pins that the published sagitta is
  evaluated over the record's own enclosures and never over the walk's held
  floats**: an `ArcSeg` whose `Start`, `End` and `Center` are chosen so the
  exact Start-to-Center distance falls strictly between two consecutive
  float64s, making the held `math.Hypot` radius round BELOW it, and whose
  sweep is chosen so the same happens to the held `math.Atan2` difference.
  Its exact per-cell sagitta, computed over `math/big.Rat` from the recorded
  coordinates, then EXCEEDS `2*heldRadius*sin²(heldSweep/4m)`, the closed-form
  sagitta of those two held floats. The fixture asserts the published
  `sectionDelta` is at or above that exact sagitta and strictly above that
  held-float value: a build that read its sagitta off the held radius and
  sweep publishes a bound smaller than the displacement it claims to bound and
  fails here. A paired `CircleSeg` loop builds a full-circle-to-full-circle
  frustum whose volume encloses the closed-form frustum volume at
  `chordCount`'s closed-walk floor of three CYCLIC stations a side, walled by
  the three cells §5.1's closed rule pairs from them — a fourth station, or a
  closing cell between one station and itself, fails it; its alignment offset
  is forced to `0` (§1), and a nonzero `Alignment` entry for that
  loop is S4. A fixture sized past the station cap → S15 (`freeform.ErrTooManyChords`),
  asserted to fire BEFORE S8 on a construction that would otherwise reach the
  audit ceiling. A synthetic pair whose two sides are forced to different
  station parities at one cell → S16. A recorded pair whose station enclosure
  the record cannot state (`circularWalkEndBound` answering `+Inf`, §5.2) →
  S14, asserted on the sentinel and on the refusal happening instead of a
  published zero bound. Two further underivable terms get their own fixtures
  over the same rule: a pair whose certified per-cell SAGITTA has no
  derivation (its radius or sweep enclosure answering no, §5.2), and a pair
  whose per-cell `arcLenUpper_k` enclosure runs past
  `MaxFloat64` (§5.2), each refuse S14 too, each asserted to refuse rather
  than fall back on a finite estimate, and each asserted to refuse in the S14
  arm §4's gate-order paragraph assigns its term. A DERIVED term that
  saturates on its OWN arithmetic gets a fixture of the same shape: a build
  whose `matchedDelta` composition runs past `float64` while both source rows
  it reads stay finite refuses S14 in the CONSTRUCTION arm, asserted on the
  sentinel and on the arm rather than on the source rows' own finiteness.
  **The exact bilinear corrections and the residual volume terms are fixtured
  in internal tests, named here rather than restated over a built body.**
  `TestR623f12815728038a` checks the area enclosure
  against an independent dense integration of the ruled patch.
  The residual legs are tested over `ComputeLoftChordedAllow` and
  `MassAccumulator` on hand-built wall cells:
  `TestR40ec52e400c7bb2f` pins `Volume`'s composition
  and the per-cell wall leg against the build-wide form;
  `TestR056268fb02d9ef1e` pins the
  cap tube; `TestR0dafea2660e0bce6`,
  `TestR0d35d07ef7269e7e` and `TestRea1f939e92deb549`
  sweep the held-triangle form tessellation spends; and
  `TestR6634c64f05ebbc25` pins that the
  wall measure's radius widens past the held coordinate envelope while the
  twist measure stays inside it (§8).
  **Two counterexample fixtures pin why the wall leg's area obligation is
  ABSOLUTE rather than a held area plus an excess.**
  `TestR07950f5a93829deb` holds a
  cell whose flat-triangle area vanishes while its own ruled patch still
  carries area `1/3`, and
  `TestRda9f4c4e832a4aff` holds a
  crossed quad; a held-area-plus-excess reading encloses neither.
  `TestR676800a156b947bb` and
  `TestRdb057e41e1f7a889` together pin §5.2's parameter-matched
  paragraph: a sagitta is not a matched bound in general, and IS the IDEAL
  chord's matched departure for the circular kinds this design admits. **A
  third fixture pins the step those two do not reach**: on a chorded pair
  whose computed stations carry a positive `stationRound`, the published
  `matchedDelta` is strictly greater than `sectionDelta` and equals
  `absSumUpper(sectionDelta, delta)`,
  and a dense sample of the recorded curve is enclosed at the matching
  parameter by the `matchedDelta`-neighbourhood of the HELD chord while the
  `sectionDelta`-neighbourhood of that same held chord is asserted NOT to be
  the term the legs charge. A build that fed `sectionDelta` to any chorded leg
  fails it.
  `Bounds` widened by its own `Bound`
  (`absSumUpper(delta, sectionDelta)`) CONTAINS a dense sample of both true
  recorded arcs lifted through their planes — a box that did not widen fails
  it. An untrimmed `ArcSeg` pair chorded at exactly `m = 1`, over a record whose
  two arc radii are EXACTLY equal so that its two pinned end stations carry a
  zero arc-end radial residual (§5.2), publishes `delta == 0` and
  `pairkernel.BodyGateDiameter`'s unshrunk reading, with `sectionDelta > 0` (§12); the
  fixture states that equality over exact rationals rather than asserting it
  of a float. **Its DRIFTED twin asserts the opposite and is what proves the
  residual is charged**: the same shape with the arc's recorded `End` moved
  off `Start`'s radius by an exactly-representable amount, whose radial
  residual is proven positive over exact rationals from the record's own
  coordinates — never from a float comparison, which is architecture-dependent
  — publishes a `delta` at or above that proven residual, and therefore takes
  `pairkernel.BodyGateDiameter`'s `2*delta`-shrunk reading rather than the unshrunk one.
  **A PARTIAL CIRCLE is the companion fixture and asserts the opposite**: a
  certified `Partial` `CircleSeg` fragment recorded over a non-natural range
  (`recordEdge`, `seam.go`), paired with itself and chorded at `m = 1`,
  publishes the `stationRound` `circularWalkEndBound` proves for its own two
  ends — strictly positive on that fixture's recorded geometry, a value its
  own walk bound states and no station kind grants — and therefore a strictly
  positive `delta` under `r3.Identity()`, and `pairkernel.BodyGateDiameter` shrinks its
  reading by `2*delta`. **That fixture is
  run at a QUARTER-TURN range as well, and that run asserts the value the
  walk bound proves rather than a sign.** The quarter-turn run is what pins
  §5.2's no-exemption rule from the other side: `circularEndpointInterval`
  answers a POINT interval at each of those two ends, and the held pair is
  `circularWalk`'s own `math.Sincos` result, which can land ON that point — a
  `CircleSeg` of radius 1 about `(4, 4)` recorded over `[0.25, 0.5]` publishes
  `stationRound == 0` at both ends, each held coordinate absorbing its own
  `math.Sincos` residue and equalling the denoted rational bit for bit. What
  the kind never grants is the ZERO, not the reading: the run asserts the
  build takes that value from the walk bound and treats the station as
  GENERATED throughout (§5.1's Table C), and a run that read such a station as
  PINNED would pin the exemption §5.2 refuses to grant. A TRIMMED `ArcSeg`
  pair at `m = 1` asserts its own walk bound the same way. A
  mixed line-to-arc pair, and an arc-to-fit-spline pair, still refuse S3.
  Replay of a recorded circular-pair step reproduces the same station count,
  the same triangle set, and bit-identical measurements.
- **Same-kind Tier A free-form pairs (§5.1, §5.2)**: per-cell tests assert
  that `SpanSpeedUpper` bounds both native-parameter speed and dense-sampled
  arc length, and never falls below the chord. They also assert that
  `SpanMatchedDeltaUpper` encloses the same-native-parameter chord departure,
  while the sagitta-alone counterexample still fails that stronger claim.
  `SpanTangentEnergyUpper` publishes the closed-form `4ε²/3` of a quadratic
  rounded outward once, an exact zero on a degree-1 span, and the value an
  independent float quadrature gives on cubic and quartic spans.
  Composition tests add the cell's station displacement through
  `ChordCellDeltaUpper`; a fixture that omits that displacement fails.
  An exact degree-1 Tier A `NURBSSeg` fixture with unit weights, exactly
  representable stations, and an identity motion publishes `s_k == 0`,
  `sectionDelta == 0`, and `matchedDelta == 0`. With a zero-twist cell it publishes zero facet
  departure and exact `Bounds`; its `Volume` and `Centroid` take their
  exactness only from the remaining published terms and rational-publication
  checks in §8, never from the fact that the pair used the chorded arm.
  Actual non-finite or underivable values still assert S14 and leave the
  document unchanged. The build-and-measure assertions below use §12 PR 4's
  free-form arm (§8.1); the unequal-span fixture lands with PR 4c. The A10b wedge —
  two `LineSeg`s and one 5-point `FitSplineSeg` through a radius-5 quarter
  circle, on `z=0` and `z=10` — BUILDS, and `Verify` at the default tolerance
  returns `Sound` with the achieved margin asserted. Each of its cells
  publishes a tangent energy that agrees with one measured by finite
  differences over dense samples of the record. Its `Area` bound shrinks,
  against the same build with every free-form energy at `+Inf`, by exactly the
  per-cell difference §5.2's ruled-leg row gives for an untwisted cell, and
  the shrunk bound still encloses a dense-sample reference area. `Volume.Bound` ENCLOSES `|held - true|` against a high-precision reference
  for the chorded body, and all four readings are `Approximate` with positive
  bounds. Correspondence is asserted on built wall COORDINATES, never
  counts: a same-span-count fit-spline pair maps each station of one side to
  the other side's station at the SAME shared dyadic fraction (§5.1),
  and a nonzero `Alignment` offset on a loop containing a curved pair
  maps the expected ROTATED station. A pair whose two sides record the SAME
  curve shape under OPPOSITE range orders — one `TStart < TEnd`, the other
  `TStart > TEnd`, each loop walked in its own intrinsic sense — builds the
  identical station coordinates as the all-forward pair, which is what
  proves slot 0 lands at each side's own recorded walk START (§5.1's
  walk-order mapping) rather than at the converted chain's natural start;
  the same fixture is asserted to need no walk-sense refusal, `Verify`
  reading `Sound` rather than S7. A same-shape side with the opposite range
  order carries REVERSED control data — P6 fixes each loop's walk direction
  intrinsically, and `seam.go`'s `recordEdge` bakes the sense into the range
  order alone, never reordering the entity's own fields — so §5.1's natural
  span `spanCount-1-q` at local parameter `1-u` restores the same point per
  slot; a natural-order mapping instead lands slot 0 on that side's far end
  and fails that per-station assertion. `Bounds` widened by its own `Bound`
  (`absSumUpper(delta, sectionDelta)`) CONTAINS a dense sample of both true
  recorded curves lifted through their planes — a box that did not widen
  fails it. Refusals, each asserted on the sentinel AND that the document
  is unchanged: a mixed-kind `LineSeg`/`FitSplineSeg` pair gives
  S3; a same-kind `SplineSeg`/`FitSplineSeg` pair
  (same-family, different kind) gives S3 too; a same-kind pair with
  different span counts builds through the common subdivision (§5.1);
  a `ConicSeg` pair recorded on identical frames gives spline design's own
  R10, never a chorded fallback of any
  kind; a record sized to exhaust `agent-docs/spline-design.md`'s
  `freeform.FreeformWorkLimit` gives R7. The audit proves a crossing (S7) on a
  deliberately over-twisted curved correspondence (e.g. a wrong
  `Alignment` offset on a non-convex free-form profile), asserted
  against the specific triangle pair the crossing predicate found. Replay of
  the recorded step reproduces the same triangle count, the same roles, and
  bit-identical measurements; a `LoftOpts` carrying a curved (free-form)
  record round-trips through a version-2 envelope. The existing
  `LineSeg`-only bit-identical pin still passes unchanged. Every fixture
  above stays inside §13's own fixture wall-clock budget, stated once above
  and unchanged here.
- **Downstream**: D1's `Bound` is the payload's own facet departure
  `absSumUpper(matchedDelta, maxTwistOffsetUpper)` (§5.2), asserted against a
  CHORDED free-form fixture whose parameter-matched departure is load-bearing.
  At the audited shared parameter its true boundary point is exactly
  `(0, 2/5, 2/5)` and its distance from the held facet is exactly `2/5`,
  which is greater than the insufficient `delta + sectionDelta + twist`
  reading `sqrt(2)/4`. A `LineSeg`-only twisted fixture charges no twist term
  (§5.2), so it decides nothing there.
  `Bounds.Bound` on the chorded body is
  asserted to stay the two-term
  `absSumUpper(delta, sectionDelta)` — exactly zero for an admitted unplaced
  `LineSeg`-only loft whose every station §5.2 PINS, positive for a placed
  one, positive for the UNPLACED CURVED CHORDED fixture, and, for an unplaced
  `LineSeg`-only loft holding a TRIMMED `LineSeg` station, equal to that
  station's own `lineWalkEndBound` reading rather than to a positive value
  the kind grants, asserted on a placed fixture, on an unplaced chorded
  fixture, and on a trimmed-`LineSeg` fixture beside the pinned
  `LineSeg`-only one. **That
  pinned `LineSeg`-only fixture is itself TWISTED** — its wall quads' four
  held corners are not parallelograms, so a twist term read over EVERY wall cell would be
  positive there — **and it is asserted to publish a facet departure of
  exactly zero**, which is what pins the chorded scoping §5.2's own row
  states. A D2 boolean between an
  unplaced `LineSeg`-only loft whose every station §5.2 PINS and a prism
  succeeds through the existing all-planar zero-bound path, while one
  between a prism and either a PLACED loft or the unplaced curved chorded
  fixture succeeds with an `Approximate` volume whose
  bound composes that same facet departure; a box-disjoint loft/loft pair
  proves only its disjoint-interior interference relation under D3, and its
  `Verify` report is `Sound` only with no other undecided required or
  requested check; a box-disjoint pair with `WithClearances` reads `Suspect`
  until the analytic kernel adds loft; each requested D5 survey reads
  `Suspect`, never absent or a silently wrong number.
- **Determinism**: a non-zero alignment produces the same triangles, roles,
  and measurements on repeated direct construction; a failed call leaves the
  document unchanged.
- **Placement (§12 PR 2a)**: `r3.Identity().Apply(v)` is bit-identical for a
  subnormal, `1e308` and `1/3`, and moves a `-0.0` coordinate by exactly
  zero while not preserving its sign bit (identity's own zero-cross terms
  sum `-0.0 + 0.0`, which IEEE 754 rounds to `+0.0`) — the identity fast
  path's premise is the zero DISPLACEMENT, not the sign of zero, and both
  halves are pinned. A test that a stale profile refuses a fresh
  `Loft` while `Copy`/`Transform` of the
  already-built body each succeed pins §4's original-call-only S9.
  `Copy` of a fresh loft reproduces bit-identical vertices, Exact
  16000 mm³ volume, Exact centroid, Exact bounds, and an Area measurement whose
  value, bound, and exactness are bit-identical to the source's. It leaves the
  source live and gives the document two bodies. Rotating the 16000 mm³ square-square loft 37
  degrees about X is the regression this PR exists for: assert
  `|Volume.Value - 16000| <= Volume.Bound` (the naive implementation's published
  interval misses the true volume), the centroid against the closed-form
  rotated centroid within its bound, every `Vertex.Position().Bound >= 0`, and
  `Bounds.Exactness == Approximate`. A `Copy` by `(100,0,0)` moves
  `Bounds` and `Centroid` by exactly 100 in x, keeps the volume value,
  publishes a positive bound enclosing 16000, and leaves the source live. A
  reflection (a herringbone mirror) produces positive volume, outward face
  normals (spot-checked against `Face.NormalAt` on one wall), unchanged
  face/edge/vertex counts, and a centroid that mirrors the source's within
  bound. Ten successive `Copy` motions keep the volume bound within a
  small constant factor of one placement's own, proving the re-lift-from-record
  path charges `delta` once rather than accumulating it. The placed body's
  faces carry `side(i,j,k)`/`capStart`/`capEnd` under the new private producer identity;
  `FaceCreatedBy(CapStart(b2))` selects exactly one face; manifoldness and
  per-edge `IsConvex` match the source. The sum of `Face.Area()` equals
  `Body.Area().Value` within the summed bounds, catching a per-face bound that
  forgot the perturbation term. `Transform` retires the input; `Copy`
  does not; a refused placement (an invalid transform, an S12
  fixture, and an S13 fixture whose composed translation carries a far-plane
  section past `MaxFloat64`) leaves the document untouched, and the
  S13 fixture returns `ErrUnsupported` rather than panicking inside the exact
  lift. A canceled
  `Transform` returns `ctx.Err()` with the input live and the document
  unchanged. A placed loft is `Sound` at the default tolerance under `Verify`;
  two lofts placed apart read box-disjoint `Sound`; an internal test asserts
  `pairkernel.BodyGateDiameter` shrinks by `2*delta`, and a second asserts that shrink is
  rounded OUTWARD — `2*delta` is exact (a power-of-two scaling), so the
  difference is the arm's one rounding, and round-to-nearest lands it above the
  exact `d - 2*delta` at some placement translations and below at others, so the
  test judges the reported reference against the exact difference over
  `math/big.Rat` at several translations rather than at one witness.
  `PerturbedTriangleAreaAllow`
  encloses the area change over a brute-force sweep of perturbed vertices at
  `delta`, at aspect ratios 1, 1e-3 and 1e-6. With `delta == 0` every
  published measurement is bit-identical to PR 1's, and so is the gate
  reference: a zero-`delta` loft's `pairkernel.BodyGateDiameter` must equal the shared
  reader's own answer over its vertex set under `==`, since neither the
  subtraction nor the outward rounding above may run on a zero allowance.

## 14. Open questions

**The chord-target constant.** `loftmesh.ChordFraction = 2.5e-4` (§5.1), used as
`chordTarget = loftmesh.ChordFraction * min(|area(p_i)| / perimeterUpper(p_i))`.
`agent-docs/loft-gear-bounds-design.md` §5 owns its derivation and its
calibration. No two-pass
rebuild reads its own published measurement and rebuilds to chase a tighter
margin, since that would make the topology a function of a published float
and a new determinism obligation for replay (§10).

**The reference wedges under that constant.** The arc wedge — a 90° radius-5
quarter-arc lofted between `z=0` and `z=10` — has a feature size of
`(25π/4) / (10 + 5π/2)`, about 1.10 mm, so its target is about 2.75e-4 mm.
The quarter arc cut into `m` equal chords has the exact sagitta `5(1 - cos(π/4m))` mm, which is still over that target
at `m = 74` and first falls under it at `m = 75`. The joint walk-up settles no lower than `m = 75`, because a certified
sagitta is never below the exact one. `Verify` at the default `1e-3` tolerance reads `Sound`, with `Volume` and `Area`
each clearing the tolerance by more than 2x (`TestRa25f3df8c7bbee3e`). The matching fit-spline wedge, chorded by
§5.1's free-form arm with its matched-departure bisection, reads `Sound` with `Volume` binding at about 14.3x
(`TestR0c60f04c4145de12`).

**The station cap's value is resolved.** §5.1 states the rule the cap obeys
and everything an implementation needs to decide S15 from the record — the
shared actual-cell accounting and checked arithmetic — and
`stationCap(P)` itself is `loftmesh.StationCap` in
`internal/loftmesh/record_stations.go`, whose own doc comment carries the
derivation and is its ONE defining site. `agent-docs/loft-gear-bounds-design.md` §7
owns the shape and its measurements. The derivation discharges the two
constraints §5.1 states: a build whose `Σstations` reaches the hard ceiling
assembles at most the triangles S8's ceiling admits (§6), and the floor
leaves room for every fixture §13 requires. The same cap bounds the free-form
station generator; the extension creates no second cap. Nothing else in this
document reads the number: every station count named here, the reference
wedge's, is stated against the chord target above rather than
against the cap.

Every other design variable this document depends on is resolved above, and
§12's PR 5 row is future implementation work rather than an open question of
this design.

## 15. Companion contracts

The following sites point to this design:

- **`agent-docs/api-design.md` §8** lists `Loft` in the feature vocabulary and
  delegates its correspondence and staged reach here.
- **`agent-docs/api-design.md` §13** does not list Loft as a non-goal.
- **`agent-docs/layout/design-docs.md`'s Layout table** lists this document.
- **`agent-docs/surface-design.md` §1.2, §13.5, Table R and Table D** name §16 as
  the owner of `LoftChain`'s pairing rule, and its §15 carries §16.7's test
  rows.
- **§6.2's `Step.Op` comment** lists `Loft` among the ops.
- **§6.2's `Step.Profile` and `Step.Plane` comments** name Loft beside
  Extrude and Revolve, and say the recorded section is the **from** one (§10).
- **§6.2's sealed `StepOpts` block** carries `LoftOpts` — the **to**
  section's `ProfileRecord`, its `PlaneRecord`, and the `Alignment` offsets
  (§10) — beside `ShellOpts`. `StepOpts` is a closed variant set decad owns
  (core §6.2), so a variant this document requires belongs in that block.

**`doc.go`'s support-and-refusal map is a dependent of §12's PR rows.** Its
Loft entries state what this evaluator builds and what it refuses, so the
increment that changes what §12 admits is what changes them; this document
assigns no PR for the edit itself.

§5.1's chord chain can give a loft under an identity motion a positive
boundary displacement (§5.2, §8). Five companion documents state a zero bound
or an exact boundary for a loft, so each is corrected to condition that claim
on the values of the terms its own reading publishes, and to CITE §5.2 for
when those terms are zero rather than spelling out a kind-based test.
Conditioning on `delta` alone, on the body never having been placed, or on a
restatement of §5.2's own zero test is what each edit removes: §5.2's table
owns every such condition, and a companion names the terms and states no
condition of its own.
**Which term each site names depends on what it reads.** A site that reads a
per-FACET departure names the payload's facet departure
`absSumUpper(matchedDelta, maxTwistOffsetUpper)`; a site that reads
the payload's `Bounds` names the two-term
`absSumUpper(delta, sectionDelta)`; and a site that composes a chorded VOLUME
allowance names §8.1's unsigned legs — the vertex sweep, `wallLeg`,
`skirtLeg`, and the twist measure where the site holds uncorrected
triangles — never a `(sectionDelta, areaUpper)` pair. §5.2's own rows give the reason for each:

- **`agent-docs/tessellation-design.md`**: the `loftPayload` row of §2's proof-term
  table and the exact-restatement text under it, §13's T6 row, and §14's
  `loftPayload` test obligation. Its `sourceBound(face)` and `Bound` are the
  facet departure, its `volSymDiff` composes the vertex sweep, `wallLeg`,
  `skirtLeg` and the twist measure,
  and its `areaSlack` is the per-triangle perturbation sum, which for a
  CHORDED body carries the cut-stable full held-to-true wall gap. Unlike the
  body's bilinear-patch `Area.Value`, tessellation restates the held facets and
  therefore keeps all three legs — `cellTwistAreaAllow` (or `CellTwistAreaProjectedAllow` where smaller),
  `cellChordCurveAreaAllow` and `CellStationShiftAreaAllow` — beside the two
  caps' `capAreaAllow` (§5.2's table owns each term and its zero condition).
  A loft is an all-planar zero-bound mesh-boolean operand exactly where its
  published facet departure is zero, whether or not its evaluator arm is
  chorded.
- **`agent-docs/clearance-design.md`**: §2's `loftPayload` sentence, which decides a
  box-disjoint partition on the `Bounds` reading and names the wider facet
  departure for the distance a future adapter would measure against a held
  facet.
- **`agent-docs/payload-verification-design.md`**: §2's `loftPayload` bullet, which
  calls the held boundary exact only where both facet-departure terms are
  zero.
- **`agent-docs/evaluator-design.md`**: §3's per-vertex bound rule, whose loft
  clause gains the computed station's own `stationRound` (§5.2) beside the
  placement term and names §5.2's table as where a loft's terms and their
  conditions live. §3's provenance-role bullet points at §7 for what a loft's
  `i`, `j` and `k` index rather than glossing `j` as a segment index.
- **`agent-docs/verification-design.md`**: §3's `pairkernel.BodyGateDiameter` prose, which
  earns the vertex maximum as the true diameter for a `LineSeg`-only loft at
  `delta` zero, as a lower bound on it where a chorded loft publishes positive
  `sectionDelta` while every station publishes a zero `stationRound`, and as
  the `2*delta`-shrunk reading wherever `delta` is positive — a condition on
  `delta` and never on the body having been placed (§12).

## 16. `LoftChain` — lofting between two open sketch chains

`agent-docs/surface-design.md` §13 owns the open chain itself: what `sketch.Chain`
publishes, what `ChainRecord` records, the gates `RecordChain` runs, and the
four seam sentinels every chain-fed entry point reuses. That document left
exactly one question here (§13.5) — whether Table P states a pairing rule for
two open walks.

**It does, with three rows gone, one narrowed and one gate added.** §16.1 states which of
Table P's six rows survive an open walk and what replaces the one that cannot.
§16.2 states the second thing a closed shell supplies and two open walks do
not — the positive side — and the exact-rational gate that stands in its place.
§16.3 through §16.6 state the entry point, the refusals, the result and the
staging.

### 16.1 Table PC — Table P read over two open walks

| P | What it states for two loops | An open walk |
|---|---|---|
| **P1** | `Outer` pairs with `Outer`, `Holes[h]` with `Holes[h]`, by position | **collapses.** A `ChainRecord` holds one `Segments` list and no `Holes` (`agent-docs/surface-design.md` §13.3), so one walk pairs with one walk and there is no positional rule left to state |
| **P2** | the two hole counts must be equal | **vacuous.** Neither chain has a hole to count |
| **P3** | the two paired walks' segment counts must be equal, call it `n` | **survives verbatim.** A mismatch has no one-to-one pairing and is S2's own `ErrUnsupported` |
| **P4** | segment `j` pairs with segment `(j + offset) mod n` | **loses the wrap.** An open walk has a first and a last segment; a nonzero offset would pair segment `n-1` across a free end and leave both free ends unpaired, which is a shear rather than a rotation. Segment `j` pairs with segment `j`, and `0` is the only admissible offset |
| **P5** | the two sides must be same-kind, and a circular pair must agree in walk sense | **survives verbatim**, both arms. Only the `ArcSeg` arm is reachable: a whole `*Circle`, `*Ellipse` or `*ClosedSpline` edge is a closed run `sketch` publishes as a `Profile` or publishes nowhere, so a `CircleSeg` never reaches a chain at all (`agent-docs/surface-design.md` §13.3) |
| **P6** | every loop's walk direction is intrinsic to its own plane — outer counter-clockwise, holes clockwise | **has no counterpart.** An open walk carries no winding at all: "outer counter-clockwise" names a side it does not have, and `ChainRecord` records none |

**What replaces P6 is `sketch`'s own canonical walk direction, read and never
re-derived.** `Sketch.Chains` publishes each chain walked in a deterministic
direction decided by the walk's coordinates — the walk starts at the
lexicographically smaller of its two free-end points, and nothing about entity
id or authoring order takes part. So "segment `j` of the from-chain" and
"segment `j` of the to-chain" each name one segment, with no choice left to
decad and no correspondence invented. That is the same standing P4 already has
for a loop: the order is the record's, and the pairing is read off it.

**A correspondence whose walls CROSS is refused, and that is the whole of the
safety net.** §6's audit is a pure function of the assembled vertex and
triangle sets — it classifies every pair against the adjacency the triangles
themselves state, reading no cap and no closed shell — so it transfers to an
open ribbon with the cap triangles simply absent, and a proven crossing is
`ErrDegenerate` (S7's audit arm). This is the safety net P4 already relies on
for a wrong alignment offset, on the identical terms.

**An OPPOSED pair is not the same thing, and is not necessarily refused.** Two
chains whose published walks run opposite ways rule each side against the
other's reversed walk, which twists the ribbon; a twisted ribbon crosses itself
only sometimes, and one that does not cross builds. decad guesses no intent
here: the correspondence the two records state is the one it rules, and the
audit refuses a crossing rather than a correspondence the caller did not mean.
The same reading already holds for a loop pair under a wrong `Alignment`
offset, which §3 states as a crossing refusal and not as an intent check.

**`sketch`'s canonical direction is what makes an opposed pair rare.** Two
walks whose free ends hold the SAME plane-local coordinates always publish in
the same direction, whatever order the caller drew them in, because the walk
starts at the lexicographically smaller end either way. An opposed pair needs
two walks whose lexicographic end order disagrees with the geometric
correspondence, which the ordinary case — one section drawn, then drawn again
on the other plane — does not produce.

**`Alignment` therefore carries nothing for a chain pair.** P4's own
row above forces the offset to `0`, so an `Alignment` payload names a
correspondence that does not exist. The refusal is the COMPILER rather than a
sentinel: `Alignment` is a method of `LoftCommand` and `LoftChainCommand` has no method (§16.3), so Table SL carries no row for it, exactly as
Table R carries none for `SurfaceResult` against a chain-fed call
(`agent-docs/surface-design.md` §13.5). The rejected alternative is a chain-only reversal option
pairing segment `j` against segment `n-1-j`: §1 excludes a reversed
correspondence permanently, because reversal changes which vertices are
material-adjacent and needs its own audit story, and an open walk changes
nothing about that argument.

### 16.2 The positive side is the second thing a closed shell supplies

**§5's whole-shell orientation step reads the signed tetrahedron sum over the
CLOSED triangle set — every wall triangle plus both triangulated caps —
anchored at the placed `p0` origin, and flips every triangle's winding when
that sum is negative.** A surface-result loft assembles both caps for exactly
this reason and omits them from the published face set afterwards, which is why
`SurfaceResult` costs the orientation nothing. Two open walks assemble no
cap and no closed set, so that sum is anchor-dependent and states nothing about
the ribbon, and `agent-docs/surface-design.md` §2.3's "the orientation the solid would
have had" names a solid that does not exist for two open walks.

**So a chain loft states its positive side per wall, the way
`agent-docs/surface-design.md` Table G already states one for a chain-fed prism, and
admits only the poses on which that statement holds.** The rule has two halves:

- **The stated side.** Each chord cell's LOWER wall triangle is wound so its
  own normal agrees with `T × N0` — `T` the from-walk's chord direction across
  that cell and `N0` the from-plane's positive normal `U0 × V0`. That is the
  identical vector chain `Extrude`'s wall over the same recorded segment
  publishes (`agent-docs/surface-design.md` Table G), so a chain loft and a chain
  prism over one from-chain publish one side. The UPPER triangle takes the
  sense its shared diagonal gives it under the construction's own coedge
  convention, which is what makes the sheet consistently oriented (§2.3); its
  own normal may tilt off `T × N0`, exactly as a chorded wall's second triangle
  already does on a closed loft.
- **The admission gate.** The two recorded planes MUST be exactly parallel, and
  the to-plane's recorded origin MUST lie strictly on the from-plane's positive
  side. Both are exact rational signs over the two `PlaneRecord`s' own `U`, `V`
  and `Origin` floats — `U0 × V0` crossed with `U1 × V1` exactly zero, and
  `(Origin1 - Origin0) · (U0 × V0)` strictly positive — the same
  take-the-floats-exactly arithmetic `PlanesCoincide` already runs for S5.

**Why the gate is stated on the two PLANES and not on the stations.** Parallel
planes put every point the to-record denotes at one exactly-positive offset
along `N0`, whatever that point's own plane-local coordinates are and whether
the station generator PINNED it or COMPUTED it. A gate reading a held station
coordinate instead would decide admission from a float that sits only within
its own `stationRound` of the point the record denotes, which is an admission
gate resting on a bound — the one shape `CLAUDE.md`'s reject-only rule forbids
outright. The plane pair is a fact the record states; a station's position is a
fact the build computes.

**The gate is reject-only and carries no tolerance.** A non-parallel pair, a
zero sign, or a negative sign refuses (Table SL row SL5). A zero sign is the
coplanar case S5 already refuses; a negative sign names a ribbon this evaluator
has no orientation for, not a ribbon that does not exist, so the sentinel is
`ErrUnsupported`. **The rejected alternative is deriving the side from the
rule vectors' own held floats** — the sign of `(W - V) · N0` at each station —
which decides one build's orientation from rounded coordinates and flips it
silently where a station lands on the wrong side of the from-plane by its own
displacement.

**What the gate costs is the non-parallel pose.** A closed loft admits two
sections on any two distinct planes; a chain loft admits two parallel ones. The
narrowing is what states a positive side with no new proof, and §16.6's reach row
is where a non-parallel chain loft would land once it can state one.

### 16.3 The entry point

```go
func LoftChain(d *Document, s0 *sketch.Sketch, c0 *sketch.Chain,
    s1 *sketch.Sketch, c1 *sketch.Chain) *LoftChainCommand
func (c *LoftChainCommand) Do(ctx context.Context) (*Body, error)
```

`s0`/`c0` is the **from** chain and `s1`/`c1` the **to** chain — the same
argument order `Loft` uses for its two sections, and the order §16.2's
gate reads `N0` from. Two sketches are required for the reason `Loft` requires
them: `sketch.Sketch` has one plane, and two sections on distinct planes need
two.

**`LoftChainCommand` is its own command type rather than `LoftCommand`**, on
`agent-docs/surface-design.md` §13.2's own reasoning: `SurfaceResult` must not
compile against a chain-fed call, since a chain loft is always a sheet and
there is no cap for the method to omit. `Alignment` is not a method
either, for §16.1's reason — the offset is forced to `0`, so the method names
nothing. The command carries no method. The rejected alternative is reusing `LoftCommand`,
which would compile both of those methods against a call that can honour neither.

**A chain-fed result is always a sheet**: `Kind()` is `BodySheet` by
construction, `IsSolid()` is `false`, and `Volume()`/`Centroid()` answer
`ErrNotSolid` by KIND rather than by soundness
(`agent-docs/surface-design.md` §13.2, §8).

### 16.4 Table SL — what refuses a chain loft

Every row lands on `agent-docs/api-design.md` §12's existing vocabulary. Gate order
is §4's, with its seam step reading two chains through `RecordChain`.

| SL | Condition | Sentinel |
|---|---|---|
| **SL1** | a nil document, context, sketch or chain | `ErrDegenerate` |
| **SL2** | either chain fails one of `agent-docs/surface-design.md` §13.3's gates, in argument order | the seam's own: `ErrForeignProfile` / `ErrStaleProfile` / `ErrInvalidProfile` / `ErrUnrecordableProfile` |
| **SL3** | the two walks' segment counts differ (PC's P3 row) | `ErrUnsupported`, S2's own answer |
| **SL4** | a paired segment whose two sides are not same-kind, or a same-kind `ArcSeg` pair whose recorded ranges run opposite ways (PC's P5 row) | `ErrUnsupported` for the kind mismatch, S3; `ErrDegenerate` for the opposing walk sense, S7's structural arm |
| **SL5** | the two recorded planes are not exactly parallel, or the to-plane's origin does not lie strictly on the from-plane's positive side (§16.2) | `ErrUnsupported`; the coplanar case is S5's `ErrDegenerate` and is decided first |
| **SL6** | every condition S6, S7's audit arm, S8, S12 through S16 already state — a collapsed triangle, a proven crossing, an exhausted audit budget, an unbounded or unrepresentable term, an unmet chord target, a one-sided chord cell | those rows' own sentinels, unchanged |
| **SL7** | a curved correspondence, before the increment that states its stations' own side proof (§16.2) | `ErrUnsupported`, `agent-docs/surface-design.md` R36 |

**SL2 is decided before SL3 through SL5**, for the reason
`agent-docs/sweep-design.md` Table SC states: a seam refusal names a repair the caller
makes in the sketch, and a shape refusal reported first would hide it.

### 16.5 What a chain loft publishes

A chain loft is a ribbon: the two walks ruled together, with no cap at either
end and no closing face anywhere.

| Reading | A chain loft |
|---|---|
| `Kind()` | `BodySheet`, always and by construction |
| `IsSolid()` | `false`, always |
| `Volume()`, `Centroid()` | `ErrNotSolid`, by kind |
| faces | two flat triangles per chord cell, `side(0,j,0)` and `side(0,j,1)` — Table B's two wall rows with the loop index always `0`, and neither of its two cap rows. A walk of `n` segments carries `n` cells at one station a segment, so a `LineSeg`-only pair builds `2n` faces |
| `Edges(Free())` | the from-walk's own `n` rim edges, the to-walk's own `n` rim edges, and the two END rungs — the rule at station `0` and the rule at station `n`. Every diagonal and every interior rung bounds two triangles and is not free, so an `n`-segment pair resolves `2n + 2` |
| `Area` | §8's accumulator over the wall triangles alone, with both cap terms absent rather than subtracted: a chain loft never builds a cap to read an area off. `Approximate` by §8's constant rule, whatever its bound reaches |
| `Bounds` | the held vertex set's box, charging the payload's own `delta` exactly as §8's reading already does |
| `Verify`'s validity | `ValidityValid` with no diagnostics where §6's audit closed over the whole assembled triangle set, which is the same construction admission a closed loft earns; a build whose audit was budget-refused never commits, so no other outcome is reachable |

**The station chain carries one extra entry that a loop's does not.** A loop's
chain holds each segment's own stations and never its shared end point, because
the next segment's first station or the loop's own wrap supplies it. An open
walk has no wrap, so its chain carries the last segment's end point explicitly
and the cell walk runs `j` to `j+1` over `n+1` stations rather than cyclically
over `n`. Dropping the wrap is what mints the two end rungs as free edges, and
it is the identical drop chainrecord's `buildSides` already makes for a chain prism's
rim posts (`agent-docs/surface-design.md` §13.4).

**No term in §5.2's table is new and none is removed by kind.** An untrimmed
`LineSeg` pair's stations are PINNED and its `sectionDelta`,
`sectionMatchedDelta` and `stationRound` are exactly zero, so an unplaced chain
loft over such a pair publishes a zero `delta` and an exact `Bounds`; every
other term the table lists is read on the value it publishes, never on the
pairing having been chain-fed. A TRIMMED `LineSeg` station is not pinned — it
lands on `walkOf`'s float `momentregion.Lerp2` endpoint rather than the exact
rational the record denotes — so its own `stationRound` is positive and `delta` with it.

**`Area` stays `Approximate` on every chain loft, as it does on every loft.**
§8 states that exactness as a constant and never derives it from the published
bound: a triangle's own area is a square root of a rational and is generically
irrational, so no arithmetic on the bound makes the reading exactly
representable. A bound that reaches zero says only that the bound arithmetic
ran out of scale to state, which is a fact about the proof term and not about
the value. The terminal station a chain loft carries and the two caps it does
not build change nothing about that.

### 16.6 Increments

| PR | Lands | Still staged |
|---|---|---|
| **L1** (landed) | `LoftChain` over a `LineSeg`-only correspondence: the `LoftChainCommand` type with no methods, Table SL rows SL1 through SL6, §16.2's plane gate, the open-walk cell walk, and the four readings §16.5 states | a curved correspondence (SL7); a non-parallel plane pair; every Table D consumer beyond D6 |
| **L2** (not implemented) | a same-kind `ArcSeg` correspondence, once §5.1's station generator states each COMPUTED station's own side against the from-plane rather than inheriting it from the plane pair | a non-parallel plane pair |
| **L3 (reach, not committed by this document)** | a non-parallel plane pair, which needs a stated positive side that the two planes' own offset no longer supplies | — |

Every Table D consumer reads a chain loft as it reads a surface-result loft,
and each stays on its own terms: the mesh is D1's, and no modify operation has
a receiver row for a chain-fed payload.

### 16.7 Required tests

`agent-docs/surface-design.md` §15 carries the rows themselves, as T190 onward, so
every chain-fed obligation sits in one place. Each asserts on computed
geometry, and each bound assertion is shown to fail before it is trusted.

## 17. Fillet of an axial loft

`Fillet` accepts a solid loft whose two recorded profiles have no holes,
have the same segment count with the same segment kind at every index, use
zero alignment, and occupy planes with the same in-plane axes and an axial
translation. The two records may differ. The second section may be the first
turned about the loft axis, the section pair of a helical gear, or a section of
another size. It accepts selected rung edges at `LineSeg`/`ArcSeg` analytic
corners and at `FitSplineSeg`/`CircleSeg` root corners. A selected cap edge,
a spline station, profiles whose segment kinds differ, and planes with turned
in-plane axes return `ErrUnsupported`. Selection and magnitude gates run
before this route.

The selected rung must join the start of one segment lifted through the first
section's frame and the start of the same segment of the second section lifted
through its frame, and both sections must state a corner of a class below
there. The match uses the same frame lift and placement as
`loftmesh.Assemble`, with no coordinate tolerance. If no corner or more than
one corner matches, the call refuses. `offset2d.Fillet` computes each tangent
connector. A setback that consumes either carrier, in either section, refuses
before a new record is evaluated.

Each section is rewritten on its own by the steps below, with the same
selected corners and radius (`loftrecord.FilletStraight`). Two identical
sections are rewritten once and both profiles receive the same record. Two
different sections must give rewrites with the same segment kinds at every
index and the same connector indices, including any line a fillet removes, or
the call refuses. Each rewritten section passes its own section audit. The
construction displacement charged to every held station is the larger of the
two sections' values, and each segment's arc-length and carrier-length
allowances take the larger of its two values. The result denotes the loft of
the two rewritten records, with §5's wall construction and §8's bounds. Each
connector is the radius-r tangent arc in its own section's plane.

The rewrite inserts each connector after its incoming segment and trims its
two carriers. A fitted-spline root fillet keeps the original fitted control
points and changes only its recorded trim parameter. The numerical blend supplies a candidate;
`internal/loftfillet/root_cert.go` isolates one root of the exact rational
tangent equation and proves its direction, positive speed and nearest-corner
choice. The root brackets the ideal fit foot, connector center and circle
foot. `internal/loftfillet/arc_proof.go` bounds every held connector point
against the ideal radius-r arc. `internal/loftfillet/carrier_proof.go` bounds
the retained fit and circle pieces against their ideal trims and checks the
original circle fragment.
Two cuts on one carrier must have ordered ideal contact intervals. A second
native fillet call on an already certified fitted-spline loft refuses until
the proof maps can be composed across rewrites.

The section audit checks the recorded fit/connector pair with an exact
support-circle polynomial and Sturm root counts. A root outside the certified
short connector sweep cannot cross that arc. It checks the adjacent root
circle and connector with outward circle-intersection boxes. For the ideal
fit/connector pair, `internal/loftfillet/ideal_audit.go` proves one strict
second-derivative sign near the tangent root and excludes every other retained
piece by a strict radial sign or angular separation. Nonadjacent changed pieces
must have exact enclosing boxes separated by more than the section contact
floor plus twice the construction departure. The analytic crossing audit and
rewritten section area gate still run. Unresolved contacts return
`ErrUnsupported`.

The operation uses one work counter per rewritten profile from the audit
through exact area integration and `loftrecord.Build`. Each counter is raised once to
§5.1's `StationWorkLimit` for the new segment count. `loftrecord.Build` adds the
maximum certified whole-curve construction departure to the station pairing
departure before the volume, mesh and box proofs. It raises affected
connector and carrier cell length bounds.

The connector and carrier cells' tangent energy (§5.2) is that of the recorded
curve, and the ideal curve can run on a different parameter. One class of fillet
keeps the recorded energies: the two source sections are identical, so one
rewrite gives both ideal sections, and both frames carry the same `U` and `V`
axes. Each wall is then one section curve `c` swept along the placed offset `d`
between the two origins, and its area is `∫|d × L c'|` for the placed section map
`L`, on any parameter. The integrand is a seminorm of `c'` that is at most
`F·|c'|`, with `F` read from the exact products of `d` and the columns of `L`.
The step from the recorded wall to the ideal one is at most `F` times the summed
path gaps (`internal/loftrecord/swept_gap.go`), also where `L` stretches one
direction more than another:

- A carrier's ideal and recorded trims cut the same curve, so its path gap is the
  length between the trims at both ends, `carrier_proof.go`'s length allowance.
- A connector's path gap is the ideal radius times the angles only one arc
  covers, plus the radius difference times the recorded sweep
  (`internal/loftfillet/arc_proof.go`).

The step joins the wall's area residual, which both `Area`'s bound and the mesh's
area slack read. Every other loft fillet, including one whose two sections were
rewritten separately, charges its affected connector and carrier cells through
the premise-free area branch. The pairing also charges each held station
against both incident denoted endpoints. Connector cells carry
`fillet(loop,segment)` beside
their `side(loop,cell,half)` roles. Placement and duplication re-evaluate
those roles from the stored connector indices. The result is a loft:
its wall faces are bounded planar triangles, and its mass readings keep
§8's loft bounds.

A corner between a line or an arc and a trimmed circle fragment is also an analytic corner. The union of an
axial extrusion with a circular boundary leaves it (`agent-docs/prism-boolean-design.md` Part A), as a line meeting
the fragment of the circle between two other curves. `offset2d.Fillet` blends it over the two circular and straight
walks, the line or arc piece is rewritten from the blend's feet as for any analytic corner, and the circle fragment is
trimmed by its parameter: the angle of the blend's tangent foot about the circle's centre over 2π, taken on the
fragment's own side of its start (`circleFootParameter`). The point the trimmed record denotes at that parameter differs
from the foot by the rounding of the foot's distance from the circle and of the angle; the connector and the fragment
then meet at distinct denoted ends, which the pairing's junction charge already carries into the loft's bounds
(`loftmesh.PairRecords`). A foot outside the fragment's range, or a radius that consumes either carrier, refuses with
`ErrUnsupported`, except for the case below. A whole circle has no corner.

A short line between a circle fragment and a fit spline is the one consumed carrier the fillet continues past. The class
is a selected `LineSeg`/`CircleSeg` corner whose line ends, at its other end V, at a `FitSplineSeg`, and whose
`offset2d.Fillet` setback reaches V (`rolledLines`). The line is then removed from the section, and the region the fillet
fills holds the whole line. The rolling ball rolls along the root circle toward the line and first touches either the fit
spline beyond V or V itself. `loftfillet.VertexBlend` decides which. It builds the circle of the fillet radius that touches
the root circle on the seed ball's side and passes through V, and reads the fit spline's travel tangent at V:

- If the fit spline leaves V into that circle, the ball touches the fit spline. The circle fragment and the fit spline
  become one fit-circle root corner, and the corner takes the fit-circle route above, with its exact root certificate,
  connector and carrier departures and section audits.
- If the fit spline leaves V outside that circle, the ball rests on V. The connector is that circle's short arc from its
  foot on the root circle to V. The circle fragment is trimmed by the foot's parameter (`circleFootParameter`), and the
  fit spline stays whole, so the connector ends exactly at the fit spline's own endpoint. The connector is tangent to the
  root circle but not to the fit spline: the section keeps a convex kink at V.

The kink is the angle between the connector's and the fit spline's travel tangents at V. It is never larger than the
turn the original section makes from the line into the fit spline at V. The ball through V turns off the line toward the
fit spline, and a line just longer than the setback keeps that whole turn at V, with the fillet ending on the line. The
vertex route therefore leaves no corner sharper than one the section already had, and that turn is its limit:
`VertexBlend` refuses with `ErrUnsupported` when the kink is not smaller than the line's own turn at V. The kink is
largest when the line falls just short of the setback, and shrinks as the radius grows. The setback and tangent tests
only choose the route, and the connector is a float proposal. The rewritten section's audits decide admission.
`recordedFitArcSeparation` proves exactly that the connector does not cross the fit spline beyond V, the root-circle audit separates the connector from the root
circle, and the loft pairing charges the junction gaps at the trimmed foot and at V. The tangent test at V is local: the
route does not prove that the fit spline stays outside the whole fillet circle far from V.

The fit-circle route's own limits apply on its branch, and its circle fragment must turn less than half a revolution. On
either branch, a foot outside the circle fragment refuses, including two feet that cross on one fragment. A consumed line
between two circle fragments, and a consumed arc, refuse. A refusal message names the original section corner and segment indices.

A gear outline with involute fit-spline flanks exercises every line/arc root corner in one call. The focused
test (`TestR5f7233168adf4cc5`) checks the selected edges, solid result, connector roles and volume against
an independently drawn tangent-arc gear. A rectangular loft (`TestR3657be64cb7732b3`) checks
the one-corner volume against the circular-sector formula and checks that a
placed copy still has fillet roles.
`apitest.TestR3a32ef2de1bd5ed7` rounds the two corners where a curved-topped blade's straight sides meet a
disc and checks the gain against the analytic corner area `r²(cot(a/2) − (π − a)/2)` per corner;
`TestRea955fcf7c65f129` rounds all 2N corners of N lobes on a disc, then bores and chamfers the result;
`TestR3adbda3b7103e760` rounds all 2N root corners of N lobes whose radial line is shorter than the setback,
with a straight leaning flank, a curved flank and a larger radius. Each case checks the volume gain against the gap
integrated from the flank's own fit interpolant, and checks the verified tessellation.
`TestR08c3f096c91fce9b` rounds the same corners where the flank leaves the line outside the ball:
a radius just past the line, a shorter line with a larger radius, a flank turned far off the line and a curved flank.
Each case checks the volume gain against the gap bounded by the line and by a fillet circle found independently by
bisection, and checks the verified tessellation.
`TestR5f7233168adf4cc5` rounds every root corner of three involute gear outlines lofted to the same outline
turned by −10° to 30°, with and without backlash. `TestR84b22feec3ad3ede` rounds one corner of a
square lofted to a turned square, a smaller square and a turned smaller square. Each case checks the volume against a
loft of the two sections drawn already rounded and checks the verified tessellation; a radius that consumes a side of the
second section alone refuses. `TestR8b20e0b41223a80e` joins a rounded twisted gear half to its mirror
image (`agent-docs/loft-boolean-design.md`, Mirror Boolean) and checks the joined volume against twice the half.
`TestRaccf52f7660b3ed7` covers vertex fillets whose
feet cross on one root fragment and an edge that is not a corner. The `loftfillet` unit test pins the vertex circle,
its foot, the kink, the fit-circle branch for a flank that enters the ball and the kink limit; the
`loftrecord` unit tests pin `circleFootParameter` and the corner class.
An audit fixture moves a fit spline's control hull across a changed line and
checks that the audit refuses the possible contact. The full embedded-flank gear
cases exercise the original trimmed fit flanks, native root
fillets, optional bore and both outer-cap chamfers.

## 18. Coaxial bore and held outer-cap chamfer

`Cut` keeps a solid axial loft as a `loftPayload` when a straight
prism tool cuts one full circular, D-shaped or closed line-and-arc-profile
through-bore. Both recorded sections must
have the same segment kinds in the same order, share their in-plane axes,
have zero alignment, and have no placement. The sections may differ, such as
a gear outline lofted to the same outline turned about its axis: both
receive the same hole, and the circle containment proof below runs on each
section's own outer loop. Identical sections share one proof. The tool must share those axes and span both cap levels. Exact rational lifts of its endpoint levels
must lie on or beyond the exact cap planes. The tool's circle center and the
inserted hole center must have equal exact lifts, including the recovered
axial coordinate. A D-shaped tool consists of one clipped circular arc and
its chord; the chord endpoints define the normalized section loop, and the
supporting circle bounds the complete tool for containment. Its bounded
section displacement is carried into the resulting Loft. A non-D line-and-arc
tool must have whole line and circular-arc segments whose walked endpoints
join exactly. The tool loop maps by exact point lifts, then reverses for the
hole. An outward-rounded circle around line endpoints and arc supporting
circles contains the complete tool; the existing circle containment proof
must place that circle inside the loft boundary. A whole-circle tool with
displaced section or endpoint records uses the general boolean path. Other
profile curves also use the general boolean path.

For a loft with existing holes, a further whole circular tool may cut matching
sections with straight cylindrical through-bores from prior certified cuts.
Every prior hole must have the same clockwise whole circle in both sections.
The new hole must have a certified common axis and bounded cylinder normal,
and must lie strictly outside every prior hole. Compare the exact squared
distances between the recorded centers with the squared sums of the radii.
Every circular tool has zero section displacement and an exact mapped center.
The loft's section displacement bounds the held chords' departure from these
circles. The circles therefore keep their recorded radii in this comparison
at every sweep level. The outer loop passes the same containment
proof as for the first cut. Each surviving hole keeps a cylindrical wall,
its own pair of circular cap rims, and its own source triangle roles.
`internal/loftfillet/circle_hole.go` proves that the circle's
containing square misses every outer carrier enclosure and junction, then uses
exact winding of the carrier chords to prove the circle lies inside the
authenticated outer loop. It inserts the same clockwise `CircleSeg` hole into
both sections and runs the normal loft evaluator. A pair outside these gates
uses the general boolean path; the global sketch reconstruction ceiling is
unchanged.
`apitest.TestRa319722b939ea45f` bores a rounded gear outline lofted to the same outline turned 14.5° and a
square lofted to a smaller square turned −30°. Each result keeps its Cut caps and one `Cylinder` bore wall of the tool's
radius, removes exactly `πr²h` within the two volume bounds, and passes the verified tessellation.
The rewritten payload sets `ThroughBoreCut` whether or not it publishes
analytic bore topology. `Body.Section` reads D-shaped and closed line-and-arc
cuts only for a matching pair of authenticated source profiles at an interior
world-XY plane.

The certified Cut marks the resulting Loft for analytic bore topology only
when exact rational lifts of both section origins and circle centers agree
with one common axis and sweep level. It compares the recorded frames' exact
axis directions as well. Rounded `Frame.ToLocal` and `Frame.ToWorld` readings
cannot establish this proof. Cylindrical topology also requires a finite
bore normal departure below 1 (below). An accepted Cut without these proofs
keeps its tessellated Loft topology.
The evaluator keeps the held polygonal outer walls, assembly, mass and
tessellation proofs. It replaces only the hole-wall triangles with one
cylindrical face and their cap rim chords with one full `Circle3` per cap.
Every former hole-wall `side(i,j,k)` role belongs to that cylinder, so the
unchanged held triangle mesh still resolves its source face at `VerifyAll`.
The cap face area subtracts each bounded whole-circle integral from the held
outer polygon area. Placement and duplication rebuild Cut topology from the
same mark. The rebuild recomputes the bore normal departure under the composed
placement, and a placement whose departure has no bound keeps the faceted
walls.

The shared cylinder builder tags the bore wall as the `Cylinder` about the
held center `pp.Point(u, v, 0)` along the held axis `pp.Dir(0, 0, 1)`. The
record denotes the right circular cylinder of radius `ρ` about the exact lift
of `(u, v)`, carried through the exact affine map `x ↦ L·x + T`, where
`L = B·[U V N]` (`massmoment.PrismRotation`). A rounded center lift, a frame
map that is not exactly orthonormal, or a held axis that rounds across the
exact ruling direction `L·e3` each turn the tag's normal away from the wall's.
`loftrecord.BoreCylinderNormalBound` bounds that turn and the face publishes
it as `NormalBound`, which `NormalAt` composes. Let `s` be the map's
orthonormality defect (`MapCharge.Stretch`), `k = 1 + s`, `σ` the length of
`L·e3` across the unit held axis, `|δ|` the center's exact lift rounding
(`PointRound`) and `h` the axial level. The bound is

    2k·[ s·(1 + k)/(1 − s) + σ·(k/(1 − s) + h/ρ) + |δ|/ρ ].

A wall point with plane offset `q` (`|q| = ρ`, `q ⟂ e3`) at height `z` has
normal `L⁻ᵀq`. The tag's normal there is the direction of
`P(Lq + z·L·e3 − δ)`, with `P` removing the held axis component. With every
eigenvalue of `LᵀL` in `[1 − s, 1 + s]`: `|L⁻ᵀq − Lq| ≤ √(1+s)·s·ρ/(1 − s)`,
`|P·Lq − Lq| ≤ (s + √(1+s)·σ)·ρ/√(1 − s)`, `|P·L·e3| = σ` and
`|P·δ| ≤ |δ|`, for every height `z` from 0 to `h`. Two vectors `a` and `b`
with `|a − b| ≤ ε` have unit directions within `2ε/|b|`, and
`|L⁻ᵀq| ≥ ρ/√(1+s)`. The bound is zero exactly when the center lift, the
map and the axis are exact, which keeps every exact bore's cylinder at
`NormalBound` 0. A bound that is not finite or reaches 1 refuses the
cylinder, and the wall stays faceted.

Every other reader of a `Cylinder` tag charges this bound, never sees a Loft
bore wall, or reads the tag without making a proof claim from it.
`Face.NormalAt` charges it. Mesh Boolean retention (`facetedrecord.SourceTag`)
declines a built face with a nonzero `NormalBound`, so retained-edge blends and
every `facetedrecord` placement and scaling arm never receive the tag. Stitch
refuses such a face in its flux proof and in a placed rebuild, and Unstitch and
patch chains refuse to place one. The contact, revolve sector bore,
loft-cylinder join bore, brep all-edge, cap-blend and patch-chain readers
take only prism, revolve, brep or cap-blend bodies, and clearance builds its
carriers from those payloads, never from face tags. The tangent-chain oracle
reads face normals only beside a continuing open edge, and the bore wall is
bounded only by its two closed rim circles. Hole, Boss and Thread read the tag
only to place a new tool. The edge dihedral (`Edge.planarDihedral`) keeps only
`NormalAt`'s value and drops its bound; `ChamferAngle` and `FilletChord` use
that angle only to size a tool. The selector reads the tag's kind. STEP export
refuses a face with a nonzero `NormalBound` or `AxialDelta` from its analytic
writer (`agent-docs/step-export-design.md`), so a bored loft writes analytic
only when its bore and both caps state no departure.

Each Loft cap states the loft's vertex displacement `delta` as its
`AxialDelta`, except where the build proves the cap lies exactly on its
section plane (`internal/loftrecord/cap_level.go` `CapOnRecord`). The plane is
the cap's `CapRecord`, `{B(O + u*U + v*V) + t}` with every held value of the
section frame and placement read as an exact rational, and its normal is
`m = (B*U) x (B*V)`. The proof holds when all of these are exact rational
equalities: the `Plane` tag's `U` and `V` are orthogonal to `m` and its `N` is
parallel to it; the tag origin and every vertex of every cap loop lie on the
plane; and every `Circle3` or `Arc3` rim has its center on the plane and its
axis parallel to `m`. Any other edge curve refuses. The cap then states
`AxialDelta` `Payload.JoinPlaneGap`, which is 0 for a loft that is no join. A
join loft (`agent-docs/prism-boolean-design.md` Part P) sets `JoinPlaneGap` to how far
its operands' end planes sit from the record's section planes along their
normal, so an admitted cap states that gap, and any other cap states the vertex
displacement plus `JoinPlaneGap`. `stateCapLevels` applies both rules.
The terms folded into `delta` are in-plane: the join's `JoinDelta`, the fillet's
`ConstructionDelta` is a matched displacement inside each section plane, and
the station and section terms are plane-local. The check runs after the bore rewrite above, so it reads the
cap's final rim circles. In-plane station rounding does not displace a cap
along its normal, so a section plane on which every held coordinate along the
normal rounds to the plane itself, such as a world-axis plane under the
identity or an exact translation, gets exact caps even when its circle
stations and frame origin round. Each held vertex keeps its own `delta`
bound, and the payload-wide `AxialDelta()` that a `ThroughAll` stop reads
stays `delta`. `ToFace` reads the cap's own zero against the record's exact
level, which the cap lies on.

A direct Loft also publishes one `Circle3` per cap rim and one curved hole
wall when its authenticated sections have identical outer records, one whole
clockwise circle hole each, zero alignment and an exact common axial frame
displacement. Exact rational lifts of both section origins must agree at one
positive sweep level, and their frame axis directions must agree exactly.
Rounded `ToLocal` and `ToWorld` equality does not prove either gate. A pair
with bit-identical circle records and matching in-plane frame axes uses the
cylindrical builder only when both circle-center lifts agree as exact
rationals and the bore normal departure has a bound below 1. The cylinder
carries that bound, so a rounded held center or a placed frame map that is not
exactly orthonormal still publishes the cylinder. Equal rounded radii without
identical records keep faceted topology. Changing circles with matching axes
require identity placement, exact world-XY section axes and an exactly
representable axial height. A
fixed center with changing radius gives a `Cone` whose lateral area is
enclosed directly by the frustum formula, so the outer loop may be curved.
A moving center gives a rational ruled `NURBSSurface`, including when its
radius also changes. Its lateral area reads directly from the two circle
records, so the outer loop may be curved. Let `dr` be the radius change,
`(dx,dy)` the center shift, and `h` the height. Integrating the linear radius
over the sweep parameter leaves the mean radius times
`∫₀²π sqrt(h²+(dr+dx cosθ+dy sinθ)²) dθ`. The square-root integrand is
`sqrt(dx²+dy²)`-Lipschitz in angle. At 512 equal angular midpoint cells, the
integral differs from the midpoint sum by at most
`sqrt(dx²+dy²)π²/512`; proven sine/cosine intervals and outward square roots
enclose the sum. A moving-center wall is not a right cylinder or cone. The
world-XY gate makes both changing circles' center lifts exact without
requiring those centers to coincide.

A second ruled case admits a cardinal quarter-turn of the upper in-plane
frame around the common world-Z axis. Both circle centers must be the local
origin; their radii may differ. Identity placement, exact world-XY lower
axes and an exactly representable axial height are required. The upper axes
must be `(0,1),(-1,0)` or `(0,-1),(1,0)`. The outer record may be curved:
the hole wall's area comes directly from its exact circle pair. With radii
`r0`, `r1`, height `h` and section parameter `t`, the area is
`2π∫₀¹ sqrt(h²[(1−t)²r0²+t²r1²]+[(1−t)r0²−tr1²]²) dt`. The quantity under
the root is a positive quadratic with its minimum at
`t=r0²/(r0²+r1²)`. On each of 512 equal parameter intervals, the endpoint
maximum and endpoint-or-minimum lower value enclose the integrand. Rational
arithmetic, outward square roots and the bounded `2π` constant enclose the
wall area. Other frame rotations keep faceted topology.

The ruled surface follows directly from the two circle records. One quarter
circle has homogeneous quadratic weights `[1,1,2]` and controls
`[(1,0),(1,1),(0,1)]`. Its normalized coordinates are
`((1-t²)/(1+t²), 2t/(1+t²))`; the identity
`(1-t²)²+(2t)²=(1+t²)²` proves the exact circle. Rotate that quarter four
times, map both sets of weighted controls through their recorded frames, then
interpolate at equal parameters. Zero alignment proves correspondence, so
the degree-(2,1) net describes exactly the line between corresponding circle
points, including an admitted cardinal quarter-turn. The authenticated
records determine this private net; the public
`NURBSSurface` remains an opaque tag.

The direct Loft retains its original held triangles, source roles and mass
proof. Moving-center, coaxial-cone and quarter-turn hole walls use their
direct bounded area formulas. A matching-circle cylinder still isolates its
area from the complete Loft and its other bounded faces. The two cap areas
use their respective whole-circle integrals. An unproved source pair, frame,
placement or wall area keeps the original faceted topology.

`OuterLoopOf(CapStart(body))` and `OuterLoopOf(CapEnd(body))` select only the
held outer cap edges, excluding the circular bore rims. An equal-distance
`Chamfer` of both complete outer loops accepts a matching axial loft with
zero holes or exactly one full circular bore. It requires the held start and end cap
polygons to have the same edge multiset, and refuses a partial loop, a bore
edge, an asymmetric setback, placement, or alignment. A loft with a different section, and a selection of one
complete cap loop alone, take §19's route.
The result is a `capBlendPayload` whose outer section is the loft's certified
held cap polygon. When present, its bore remains the original full circle,
so both bore rims stay sharp. The source record, including each spline flank,
is stored with the result for its displacement proof. The chamfer offsets
the held polygon's edges; it does not denote a smooth-spline offset.

The height and the upper cap's corners are read from the second section's frame in the first one's, which rounds.
Where the loft states no departure, is drawn on the X and Y directions and has both section origins on the Z axis,
the held corners are the recorded ones and only the height can round. There the upper level carries the difference
between the held height and the exact difference of the two origins, rounded up, and the upper cap records the exact
height. An exact height adds nothing. On every other frame the projected upper corners are not proven against the
drawn section.

The cap-band surface and area proofs apply to that polygonal band.
`Volume`, `Area`, `Bounds`, `Centroid`, and tessellation also add the source
loft's certified displacement, area, or occupied-volume allowance as
appropriate. In particular, `source.VolSymDiff` bounds the difference between
the original spline loft and its held polygon globally, including outside the
cap slabs. It is extra allowance: the chamfer result's own denoted geometry
is the held polygon band.

At `VerifyAll`, the cap-band occupied-volume proof pairs every ordinary
straight-wall and, when present, circular-bore station with the existing chord and finite
vertex-motion proof (`agent-docs/tessellation-reach-design.md` §7). The reflex
connector's cap-level apex stations have no finite point pairing. The proof
identifies their exact mesh vertex indices, requires every other motion to be
finite, and charges two entire axial cap slabs instead. Each slab contains
its complete reflex fan and its uncertain cap sliver. A cylinder containing
the body's bounded box and all mesh vertices bounds each slab's cross section;
its radius comes from a world-space sphere, so a rigid placement preserves
the enclosure. Each slab height covers the setback and both inherited axial
and tessellation displacements. The published symmetric-difference bound is
the sum of the ordinary chord term, finite vertex sweep, both cylinder slabs,
and `source.VolSymDiff`. An unenclosable term refuses `VerifyAll` rather than
publishing a volume proof. The Boolean precheck admits this same narrow
payload when its tessellation publishes that proof.

## 19. Held outer-cap chamfer of a loft

An equal-distance `Chamfer` of one complete outer cap loop or both also accepts a solid, unplaced Loft whose two sections
differ, such as a gear outline lofted to the same outline turned about its axis, with or without §17's rounded
corners and with or without §18's through-bore. Both sections must be single outer loops, either hole-free or with
one whole-circle bore whose wall is one face, with zero alignment on frames with the exact XY basis at
ascending levels (`MirrorAxialSource`), so each cap is a horizontal plane at its frame's level and the held mesh
pairs station `i` of the start ring with station `i` of the end ring. Identical sections keep §18's route when both
cap loops are selected. A partial
loop, an inner or side edge, an asymmetric setback, placement, a hole that is not a whole circle and a bore wall split
into several faces are not this route's class. The setback `d`
must move each chamfered float cap level, and the exact levels `z0+d` and `z1−d` must be ordered, a cap left sharp
standing at its own level (`loftcylinder.BindLoftCapSetback`).

`brepmodify.HeldLoftCapChamfer` reads the Loft's verified mesh at `VerifyAll` as a faceted shell: its triangles must be
the payload's held triangles, both cap faces must be whole, and the selection must be exactly one outer cap walk or
both (`loftcylinder.ChamferSelectsCapLoops`). A cap left sharp keeps its triangles, rim and rings, its side strips are
kept up to that level, and it gains only the result's cap role; the steps below apply to each chamfered cap. `loftcylinder.ChamferLoftCaps` then builds one rational polyhedral solid
`C` from that held shell `H`, with the steps of loft-boolean's joined-gear cap chamfer that read only the held shell:

- Every two-triangle side cell is clipped at the exact levels `z0+d` and `z1−d` (`ChamferClipSide`). The clipped
  ring at each level alternates each ruling's crossing with its diagonal's crossing; both are exact rational points
  on the old wall, rounded once into the mesh.
- Each held cap outline is offset inward by `d` (`ChamferInset`) and chorded; the chord samples are `C`'s inset loop.
  A setback whose offset drops a held edge, such as one wider than half a tooth's tip land, refuses.
- A bevel band joins each inset loop to its clipped ring, and the inset loop is triangulated as the new cap, around
  the bore rim when there is one. The bore wall and both rims are kept whole, so the bore stays sharp.

The audits prove that the clipped rings and inset loops are simple, that each inset loop lies inside its held cap
outline and strictly encloses its bore rim, that every band triangle lies at its two
levels and meets the old walls only along its side ring, that the band lies inside `H`, that the shell is outward,
manifold and free of crossings, the bore wall included, and that each new cap tiles its inset loop or the annulus
between it and the bore rim. Every boundary piece of `C` then lies in `H`: the kept walls are pieces of old walls, the
new caps lie inside the old caps, and the band is inside. The complement of `H` is connected, so `C ⊂ H`, and
`C = H∩C`. The side ring need not enclose the inset loop in projection: a twisted wall leans, and at depth `d` its ring
can turn past the inset, as on a gear loft with a short height for its twist.

The result denotes `C`, the held solid cut by the bands, as §18's chamfer denotes its held polygon band. For the true
Loft `S`, `(S∩C) △ C` lies inside `S △ H`, so the occupied-volume bound is the Loft's own plus the rounding of the
clipped stations swept over the result's area. The boundary bound is the Loft's held boundary bound plus the larger of
that rounding and the inset's chord departure from the exact offset. The cap groups keep their planes and gain the
chamfer's `capStart` and `capEnd` roles; each band is a `chamferCap(i,0,0)` face; the clipped wall pieces keep their
Loft roles, including §17's `fillet(loop,segment)` roles, and the bore wall keeps its face and its `Cylinder` tag with
the tag's normal bound. Mass readings come from the faceted result.

`apitest.TestRa73dc0be6c775bd1` chamfers a loft from a square to a smaller square: its planar walls make
each removed region's slice area quadratic in height, so Simpson's rule gives the removed volume exactly, and each
inset cap is a square of side `s−2d`. `TestR9d3015113ff982dc` chamfers a square lofted to the same square
turned 25° and refuses a setback whose bands meet. `TestR6eab59e1bdb23353` chamfers a rounded twisted
gear loft: the removed held volume is `d/2` times the cap area lost within 3%, the rounded roots keep their roles, and a
setback that drops the tooth tips refuses. `TestR05693414f0082153` chamfers the bored rounded gear: the
removed held volume is `d/2` times the cap area lost within 3%, one `Cylinder` of the bore's radius remains, and every
mesh vertex near the axis lies on the bore. Each case checks the verified tessellation, the genus of its shell and the
cap and band levels.

### 19.1 Mirrored Loft join

The same chamfer accepts an unplaced Loft joined to its mirror image across its end section
(`agent-docs/loft-boolean-design.md`, Mirror Boolean), the construction of a herringbone gear, without a hole or with
the one bore the join's through-bore Cut leaves: both complete outer cap
loops of the join, one equal setback (`loftcylinder.MirrorLoftCapChamfer`). The join's held shell has three rings: the
lower Loft's start ring on the bottom cap, the shared middle ring, and the reflected start ring on the top cap. Each
half's two-triangle cells run from its outer ring to the middle ring. `loftcylinder.ChamferMirrorLoftCaps` clips each
half's strip once, at the exact level `d` inside its outer cap, and keeps every piece between that level and the middle
ring, so the middle ring and the walls around it are exact subsets of the old walls. The insets, bands, caps, audits,
denotation and bounds are those above, with `H` the join's held shell and `S` its true union. The rings come from the
lower Loft's layout (`loftcylinder.mirrorJoinRings`): each loop's start stations, then its end stations, outer loop
first, then each loop's reflected start stations in the same order. A bore's loop has the same three rings; its cells
are kept whole, its two rims stay sharp, and each new cap tiles the annulus between its inset loop and its rim.
`apitest.TestR049e9dfe36110a4c` chamfers a rounded twisted gear join of half height 0.5: the removed held
volume is `d/2` times the cap area lost within 3%, every mesh vertex lies on a cap, band or middle level, and the
tessellation is verified. At half height 0.5 the side ring turns past the inset loop in projection.
`TestRb694e8d915126f50` chamfers the bored join of half height 1.5: the same
volume relation holds, every mesh vertex near the axis lies on the bore, and the shell keeps its one hole.

### 19.2 Three homothetic LoftSections

The same chamfer accepts the solid of a three-section `LoftSections` of homothetic whole-line loops
(`agent-docs/loft-sections-design.md`), such as a twice-tapered octagon, for one cap rim or both
(`brepmodify.SectionsCapChamfer`). Its held mesh is a stack of level rings, one corner per profile edge, joined by
two-triangle cells. `loftcylinder.ChamferLoftCaps` takes the inner rings as `ChamferSideSource.Between`. It keeps the
cells between the two band levels, clips a cell a level crosses, and drops the cells beyond it. A band level lying
exactly on a held ring uses that ring's corners as the side ring. The insets, bands, caps, audits, denotation and
bounds are §19's, with `H` the held shell and `S` the quadratic section solid. A loft whose sections are not
homothetic in exact arithmetic has no retained section record and is not in this class.

## 20. Point-section loft

`LoftFromPoint(doc, apex, sketch, profile)` builds the cone over one
authenticated, closed Sketch region. The point is a world coordinate in
millimetres. The region keeps its recorded segment kinds and exact Sketch trim
ranges. The function accepts a single outer loop and refuses holes: coning every
hole loop to the same point would give the apex a non-disk vertex link.

### 20.1 Fan construction and proof

The apex must lie off the profile plane. The evaluator keeps one apex vertex,
one far vertex per certified chord station, one wall triangle per station
interval, and a triangulated far cap. It checks the held triangles for
crossings, then orients the complete shell by its signed volume. Wall faces
carry `side(0,j)` roles for the original segment `j`; the cap carries
`capEnd`. The body records the original profile and plane beside the
held mesh, so placement and later consumers can identify the source curve.
It also retains certified source station bounds, per-cell arc-speed uppers
and parameter-matched departures for a later face-fed loft.
No small profile stands in for the point.

The profile passes the ordinary Sketch seam and area falsifier. The existing
Loft station rules chord each recorded segment against its own certified
bound. A sampled loop whose non-adjacent chord tubes overlap is refused before
construction. The body refuses a cap triangulation or a fan that collapses.

For each wall cell, the source boundary lies within its certified chord
departure of the held far chord. Linear interpolation from the common apex
scales this departure by at most one, so the same bound covers the whole fan.
The cap's region difference is the area between the true section and the
polygon through the held stations: each circular cell adds at most its sagitta
times its arc length, once, and the station rounding adds a tube of that width
around the boundary (`chordRegionArea`). A spline cell adds half its
parameter-matched departure times its arc length: the segment from chord to
curve at the parameter `t` is at most `min(t, 1−t)` times twice the departure
long, and it sweeps the region between them. A section with any other curved
segment, or a cell turning more than half a circle, uses the section
displacement area tube instead. A section that is one whole circle takes the
next multiple of 8 stations, so station proofs repeat between octants.
The cap's cone has at most the distance from the apex to the plane times that
area, divided by three, in occupied-volume difference. A separate swept-mesh
term covers rounding of the held far vertices. The area bound is the sum over
the walls and the cap of how far each true piece's area is from the held one,
with no term for the whole area. For each wall, the held triangle is within a
rounding allowance of the chord triangle `T` over the true ends of its source
piece. The wall over a straight piece is `T`. For an arc or circle piece that
turns by at most half a circle, `coneLift.wallAreaGap` bounds the cone's area
against `T` from the piece's turn, its sagitta and the apex's height over the
section plane. For a spline piece it takes the turn from the piece's
parameter-matched departure, whose double bounds how far the curve's velocity
is from the chord. Any other piece, and a piece the apex is too low over, adds an
upper bound on both its true and held wall areas. Two segments may denote
distinct ends where they meet, so each junction also adds an upper bound on the
cone over the connector between them. The cap adds its region
difference and the rounding of its triangles' corners. These terms compare
whole walls and the whole cap, true against held, so they hold what each face
gains or loses along its border and the payload sets `BordersInSlack`. The body
keeps the terms one by one (`PointGaps`) for the slabs of §20.2 and for a loft
through their caps (`agent-docs/loft-face-sections-design.md` "Cell bounds").
Every mesh facet retains a source face role; `VerifyAll` checks the closed
boundary and publishes the finite occupied-volume allowance.

The result has the ordinary `BodySolid` readings and faceted restatement.
It accepts placement through the faceted payload. A chord tolerance below its
held mesh bound is `ErrUnsupported`; the caller may use a larger tolerance.
`LoftFromPointCommand` has no holes, section alignment or surface result method.

### 20.2 Planar split of a point loft

`Split` admits an unplaced `LoftFromPoint` body and one unplaced,
single-line chain `Extrude` sheet whose source sketch is world XY and whose
straight sweep is along world Z. The line and sweep must span every cut
section, and every source ray must cross the sheet plane strictly between the
apex and the far profile. A split result may be split again by another sheet
in this class. Other point-loft/sheet pairs keep `ErrUnsupported`.

The sheet's stored line endpoints define its exact rational plane. For each
far-section point `p`, the ray from the recorded apex `a` meets that plane
at `a + α(p)(p-a)`, with `α(p) = d/(n·(p-a))`. Here `n` is the exact cross
product of the line direction and world Z, and `d` is the exact plane
offset from the apex. The entry gate uses rational signs and the original
point loft's boundary displacement to prove `0 < α < 1` over its whole
source cap. Consecutive planes are ordered over that same cap before any
piece is built. A sheet missing a ray, crossing an existing cut plane, or
ending inside the section refuses without consuming either operand.

Every result is rebuilt from the original point-loft fan, never from a
previously rounded slab. The evaluator maps each original far-ring station
to its lower and upper plane, adds the corresponding cap triangles, and
keeps the original side face roles beside fresh `capStart` and `capEnd`
roles. A boundary crossing audit must accept each rounded result before
the document commits both pieces. The cap faces report the cutting sheet's
`Plane` surface. Their outward signs come from comparing the actual sheet
face frame with the exact apex-away plane normal, independently of Sketch
line endpoint order. The original far cap keeps its source-plane tag and
takes its outward sign from the exact side of that plane holding the apex.
Their selectors remain planar after subsequent splits.

The source-to-held boundary bound is carried through the rational ray-plane
map using a lower bound on its denominator and an upper bound on its
Lipschitz factor. Exact-rational intersections are rounded once; their
coordinate errors add to that bound. The source point loft's occupied-volume
allowance also bounds each exact clipped piece: intersecting two sets with
the same half-spaces cannot enlarge their symmetric difference. A separate
swept-boundary allowance covers rounding of the clipped held mesh.
Inside a slab that allowance shrinks (`slabGaps`): the source's error lies in
the cone over the far region difference, and the planes keep at most
`α_u³ − α_l³` of that cone, with `α_u` the largest share of the upper plane and
`α_l` the least share of the lower one. The far section counts as the share 1
and the apex as 0.

The area is compared wall cell by wall cell. The true wall over a chord has the
area `½∫(α_u² − α_l²)·|(c − a) × c'| dt`, and the held wall has the same form
over the chord. Over one cell the bracket lies between two numbers `m` and `M`,
read from `α` at the cell's two stations with the cell's departure charged. So
the two areas differ by at most `M` times the whole cell's gap (`PointGaps.Wall`)
plus `(M − m)` times the whole held triangle. A sloped plane has a wide range over
a long straight cell, so the last term is also bounded by `(M − m)` times how far
the two integrands differ (`PointGaps.Lean`) plus the change of the bracket
between a curve point and its chord point. The smaller of the two counts.
A cut cap is the image of the far section, whose region difference grows by at
most `α³·h/h'` for the apex heights `h` and `h'` over the two planes. The
rounding of every facet's corners is added. Walls and caps are compared whole
here too, so the slab sets `BordersInSlack`. Where this sum is not below the sum
of the true and the held area of every patch, the slab takes that sum and leaves
the flag unset. The centroid bound reads the slab's own diameter. `Tessellate(0.1 mm, VerifyAll)` exercises both
the boundary and occupied-volume certificates on the real tooth.

`Face.Centroid` returns a bounded area centroid for each complete far or
split cap. The far cap lifts the authenticated profile centroid through its
recorded plane. A split cap integrates the exact rational image of the
original far station polygon. The validated ray map preserves its simple
boundary, and the mapped source curve lies within the proved displacement
of its chord walk. A tube around that walk bounds the region difference.
If the tube area is Δ, the polygon area has lower bound A, and every point
in the difference lies at most D from the polygon centroid, the centroid
bound is ΔD/(A−Δ) plus coordinate rounding. A nonpositive area floor leaves
the Split valid but makes this query return `ErrUnsupported`. A rigid
`Transform` maps the certified centroid and widens its bound by the
placement's proved stretch and rounding. A source group split into separate
face patches cannot lend its whole-group centroid to either patch.

`Body.ExtremeFacesByCentroid` certifies the least and greatest centroid
projections across **all** faces of a complete point-loft Split slab. Its two
caps have bounded `Face.Centroid` readings. Each side patch is a subset of
the source cone between the lower and upper cap rays. Along one ray, conical
area density is proportional to its ray fraction `t`, so the side patch's
conditional centroid fraction lies between 1/2 and 2/3 of the cap interval.
The selector bounds both cap contour projection ranges from held ring
vertices, then evaluates both fraction endpoints for a forward or reversed
axis. It returns cap faces only when their centroid intervals strictly
separate the complete side interval. Otherwise it returns `ErrUnsupported`.

Rigid placement retains the immutable Split source record and every applied
rigid delta in order for this query and a later face-fed loft.
The cap contour displacement is carried separately from the generic held
mesh bound: each placement charges the exact basis stretch of the previous
source gap plus the new rounding and embedding bound. A separate original
source marker prevents any placed copy, including one moved back to its
original pose, from becoming a structural Split source again.

### 20.3 Anchored uniform scale of a Split slab

`ScaledAt(b, anchor, factor).Do(ctx)` accepts a complete authenticated Split
slab with a finite, positive dimensionless factor. The anchor is a world
point in millimetres. It maps each held vertex by `anchor + factor*(p-anchor)`;
an exact rational image of the stored floats encloses the rounding of that
evaluation. The mesh embedding audit may adjust a rounded vertex within its
float box or refuse the image. Each source vertex bound grows by the factor
plus that vertex's image rounding. The occupied-volume gap grows by the cube
of the factor plus the rounded boundary's swept volume. Area slack grows by
the square of the factor plus the rounded facets' area allowance.
The body centroid's diameter allowance includes the scaled source diameter
and the new held coordinate-box diagonal plus twice its mesh displacement.

The result keeps the original `facetedrecord.PointPlaneSliceRecord`, including the source
Sketch revision, far station order and rational lower/upper ray-plane maps.
A separate record appends the accumulated rigid placement, each positive
scale with its anchor, and later rigid placements in order. Cap origins and
the original cap-role selectors stay on their faces. Scaling the cap-contour
displacement and both cap-centroid bounds lets
`ExtremeFacesByCentroid` reselect the ends after the scale. The result clears
the original-source marker, so `Split` cannot re-enter the structural arm.
Rebuilding a cap `Plane` frame may round its normal again; `NormalAt` reports
the conservative two-unit direction bound used for placed planar tags.

A point loft that is not a Split slab scales as an unmarked faceted solid
(`agent-docs/evaluator-design.md` "Positive uniform scale of a prism, stack,
solid Revolve, or faceted solid"). Its image drops the `PointSection` and
`PointCone` records, so it no longer feeds a cone trim, a `Split` or a
face-fed loft as a point-loft source.

### 20.4 Coaxial finite cone trims

`Cut` and `Intersect` retain the point loft's authenticated fan when the
tool is an unplaced, full Revolve of a triangular straight meridian about an
axis through the world origin. The axis is world X, or an exact vector `A`
that lies in a world coordinate plane and that the tool Revolve records
(`agent-docs/revolve-axis-design.md` §3, §4.3). The tool's apex lies on the
positive side of the origin along the axis, and its finite far cap on the
negative side. Every source fan vertex minus the source mesh bound must lie
strictly ahead of that far cap. A tool outside this class takes the ordinary
mesh Boolean path. A second limit joins a trim only about the axis of the
limit the trim already holds; a toe about X and a heel about Y take the mesh
path.
An untrimmed point-loft target enters this arm only while its source record
survives. Ordinary placement keeps that record only for exactly identity
deltas; an exact rotation copy drops it regardless of angle. Later float
composition to identity cannot restore it, so that pair takes the mesh path.

The cone is recorded as `g(p)=x+k·hypot(y,z)` and `alpha(p)=a/g(p)`,
with exact-rational apex `a` and slope `k` read from the meridian. About a
general axis `x` is the exact `s(p)=p·A`, `hypot(y,z)` is `σ(p)=|p×A|`, and
`a` is the A-scaled apex `c=P·A`, so `alpha` is the same crossing. Orderings,
the far-cap test and the witness widen the mesh bound by `|A|↑`, and the cell
bounds below read millimetre geometry and `a↑ ≥ c/|A|`
(`agent-docs/revolve-axis-design.md` §3.4, §3.5, §5.4). A
`Cut` retains rays after the cone crossing; an `Intersect` retains rays
before it. The outside result requires a far-cap vertex with
`g(p)/a−1` strictly larger than its arithmetic error and the source
mesh displacement. This is the nonempty witness for a thin outside piece
even when its volume interval includes zero. Chained cuts and
intersections rebuild from the same source fan. Two limits of either kind
must be strictly ordered over the whole far cap; a lower Cut limit must
precede an upper Intersect limit. If the reverse proof establishes that the
upper Intersect limit precedes the lower Cut limit over the whole far cap, the
band is empty. Overlapping or uncertain orders take the mesh path.

Each far-cap triangle is subdivided before its cone image is chorded.
Its coordinate box proves `rho>=rhoMin>0` and `g>=gMin>0`; its longest
edge is `h` and its greatest source reach is `R`. On that cell,
`||grad g||<=1+k` and `||H g||<=k/rhoMin`, so
`||H alpha||<=2a(1+k)^2/gMin^3 + ak/(rhoMin·gMin^2)`.
The interpolation allowance for `alpha` is `h²/2` times that bound.
The cone-image allowance adds `R` times the alpha allowance and
`a(1+k)h²/gMin²` for the product `p·alpha`. The largest cell
allowance, exact-to-float crossing errors, the source fan bound, and
subdivision/contact rounding form the published mesh displacement.

The cap-area volume term multiplies interpolation displacement by the
source cap area and the cone image-area factor
`max(1,L²)`, where `L=a/gMin+R·a(1+k)/gMin²` bounds the crossing
map's stretch on each cell. The source fan's occupied-volume allowance
and the final vertex sweep are added. Retained flank patches carry
`NURBSSurface` tags; the cut or intersection boundary carries the
source `Cone` tag, origins, orientation and denoted-normal certificate.
Placement moves the cone tag and denotation, and drops the radial-chain
record.

### 20.5 Finite Revolve and point-Loft booleans

A finite full Revolve section can join one or more authenticated cone-trimmed
point-Loft sectors. Serial and variadic `Union` use the same section-ring and
sector-cap construction. A centered spanning cylinder can `Cut` its completed
caps or one straight band. The source, construction, and proof contracts live
in `agent-docs/revolve-loft-design.md`. Full gear models and their acceptance
tests live in `decad-gallery`.

## 21. Two whole circles on one axis

A `Loft` whose two sections are each one whole circle on a common axis is a
cone frustum, or a cylinder where the radii agree. The public `Loft` builds it
as the full turn of its half section (`internal/loftrecord/turned.go`), so its
measures, mesh, STEP and later operations are those of a `Revolve`.

The ruled solid of §5 and the turned one are the same set of points when both
circles start at the same angle and run the same way. Every condition is
decided on the recorded numbers without rounding:

- Each section is one `CircleSeg` over its full period, without holes, and
  both have the same `CCW`.
- Both planes record the same `U` and `V`, and these and the held plane normal
  are exactly orthonormal. In float64 only planes along the world axes are. On
  a tilted plane a circle reaches along the held `V` and the turn along the
  held normal times `U`, and these differ in the last digits.
- The second centre is the first plus an exactly held height times the normal.
- Both radii are positive and exactly held in millimetres.
- `Splits` and `SurfaceResult` are unset and `Alignment` is absent or zero.

Any other pair, and one whose turned body does not build or has no finite
volume, takes §5's route and gets its answer or refusal.

The wall is one face. It has the role `side(0,0,0)` beside its own `side(0,1)`,
and the caps have `capStart` and `capEnd` beside theirs
(`revolveplan.Payload.SourceSideOrigins`), so a placement keeps the names. The
body carries no loft record. `FromProfilesReusing` never takes this route,
because its caller reads that record.

## 22. A cylinder that fills every hole of a loft

`Union` of a holed Loft and a cylinder that fills its holes is the solid Loft of the two outer loops.
`internal/loftfill` records it that way, in either operand order.

### 22.1 Admission

Every condition is decided on the recorded numbers in rational arithmetic. A pair that fails one takes the ordinary
`Union`.

- The Loft is a solid from `Loft` itself: unplaced, without a blend, bore, join, construction displacement or surface
  result, with the same number of holes in both sections, at least one.
- The tool is an unplaced prism over one whole circle, without displacement, blend or carrier record.
- Both section planes and the tool's frame lie exactly along the coordinate axes, and the two planes record the same
  `U` and `V`.
- The tool's two levels are the two section planes.
- Every loop is made of whole straight segments. Every hole corner of both sections lies strictly inside the circle.
  A hole wall joins corners of the two sections, so it lies in the cylinder too, which is convex.
- Both outer loops are convex, matching edges are parallel and point the same way, and the circle lies strictly inside
  both. Each outer wall is then a plane, and its distance from the axis is linear in the height, so the cylinder lies
  inside the Loft at every height.

### 22.2 What the body is

The record is a Loft payload of the outer loops with `FaceNames`: each wall keeps the Loft's role, and each cap takes
the roles of both operands' caps on its plane, in operand order. Its own crossing check and the operands' checks run
in the `Union`, so a point query needs no `Verify`. A placement does the same.

The ordinary `Union` is the body's second shape (coplanar-contact §29.6), built when an operation first reads it.
Measures, `Verify`, queries, tessellation and export read the record.

### 22.3 Later operations

Every later Boolean, a through-bore among them, reads the second shape, so its bounds and point answers are those of the
ordinary result. A result from the record would triangulate its faces differently: the area and box bounds after a box
Boolean, or the distance bounds near a bore wall, could be wider.

### 22.4 Module boundary

`internal/loftfill` owns the admission, the record and the face names, and imports only geometry records and `topo`.
`boolean.go` keeps what needs root types: it keeps the ordinary `Union` as the body's second shape.
