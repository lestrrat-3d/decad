# Coplanar Contact Design

Exact classification of coplanar facet contacts in the mesh boolean, and exact planar faces in its results: root
cause (§1), required behavior (§2), the classification rule (§3), composition with face bounds and records (§4), the
manifold audit (§5), the proximity gates' obligation (§6), planar face simplification (§7), records of results (§8),
soundness (§9), performance (§10), tests (§11), risks (§12), user decisions (§13), code map (§14), open questions
(§15), seats in an Intersect (§16), placed seats (§17), flush planes that agree only within a bound (§18),
separated cap pairs (§19) and separated caps on mesh Boolean results (§20).

Implements `agent-docs/interference-design.md` §5.2 and §11 row 4. Companion to `agent-docs/evaluator-design.md` §9
(mesh boolean), `agent-docs/gap-tolerance-design.md` §5.2 (shifted retry),
`agent-docs/faceted-vertex-bounds-design.md` §3.4 (weld) and `agent-docs/faceted-source-retention-design.md`
(retained tags). Adds no public API and no option.

## Router

Navigation, not authority.

| Question | Section |
|---|---|
| Why does a flush pair fail without the exact classification? | §1 |
| What must hold? | §2 |
| Which coplanar facet pairs are classified, and how? | §3 |
| What happens to a face with a positive bound? | §4 |
| What stops a non-manifold result, and what does the retry see? | §5 |
| Why do the proximity gates stay sound? | §6 |
| How does a `Cut` or `Union` result get exact planar faces? | §7 |
| Why does a flush `Union` keep its `Plane` faces and history? | §8 |
| Why can a real overlap never read as contact? | §9 |
| What does it cost? | §10 |
| Which tests prove it? | §11 |
| Which code and tests implement each part? | §14 |
| Why can a seat on a bored pocket floor be admitted in an `Intersect`? | §16 |
| How is a placed body's true plane read? | §17 |
| Why do planes that agree only within a bound go to the gap-tolerance retry? | §18 |
| How are two bodies on opposite sides of a shared cap, such as a frustum and a cone on one circle, decided? | §19 |
| Why does the shifted retry never read a separation certificate? | §19.7 |
| How is a mesh `Cut` or `Union` result decided across a shared cap? | §20 |
| When can an exact edge graze be classified without shifting? | §26 |

## Assumptions

- "Exact face" reuses the proximity gate's per-face reading: `topo.Mesh.FaceBound[f]` narrowed by
  `BoolMesh.FaceSurface[f]` (`facesOfMesh`, `internal/meshbool/tangency_gate.go`) is `<= 0`. No new exactness notion.
- Non-coplanar grazes keep their refusals except for the exact contained-wedge case in §26. Isolated point touches
  not produced by an admitted coplanar pair keep their refusals.
- A shifted, grown or fixed-tool attempt (`hasShifts || fixed != nil` in `booleaneval.evaluate`) admits no coplanar
  pair: its `BoolMesh.Exact` stays nil. The retry ladder therefore sees the refusal a coplanar pair gives without §3.
- The bounded replay path classifies coplanar contacts as the live pass does, on the replay meter: it reads exactness
  for its operands, admits the same pairs, inserts the same cuts, keeps or drops covered regions by the same table,
  classifies an unanchored region by exact parity of its probe, and runs the manifold audit. A region it cannot
  classify, and a simplified mesh the live stitch would flip, are declines. §7 runs on the replay stitch as well, so
  live and replay held meshes are equal for every boolean both paths build.
- Planar face simplification (§7) leaves any face region with a hole untouched in this design.
- decad tests use minimal box and prism fixtures and name no consumer model (`agent-docs/testing.md` "Test scope").
  The consumer dovetail check runs outside this repository (§11.4).
- The behavior has no switch: the exact coplanar pass and planar face simplification run on every mesh boolean.

## 1. Problem and root cause

Two solids that meet face to face (zero gap, no interior overlap) must verify as `Sound`, and `Union`, `Intersect`
and `Cut` must build them exactly. An analytic path admits some pairs (prism class A, class B with axis-aligned walls,
history certificates). Every other pair reaches the mesh boolean, where, without §3 and §7, it fails as follows. Steps
1 and 3 still describe the path a pair takes when a face has a positive bound (§4):

1. **Coplanar refusal.** `TriTriClassify` returns `ContactRegion` for any coplanar facet pair sharing positive area or
   a positive-length boundary segment (`CoplanarOverlap`, `internal/meshbool/triangle_contact.go`). `pairCuts` refuses
   the boolean with `TouchContactError{What: TouchCoplanar}` (`internal/meshbool/boolean_pair_cuts.go`).
2. **Coplanar-bounded edges read as grazes.** An in-plane facet edge is a crossing only when its two apexes straddle
   the partner's plane (`EdgeSide`, `internal/meshbool/boolean_mesh.go`). When the adjacent facet lies IN that plane
   (apex sign 0), a two-outcome test calls the edge a graze, although it is the rim of a flush patch.
   `EdgeCoplanarBounded` (§3.3) is the third outcome.
3. **The gap retry replaces the exact answer.** `booleaneval.Evaluate` catches the refusal and runs `retryShifted`
   (`internal/booleaneval/shift.go`). A flush `Union` first shrinks the second operand by `reach/4096` (2.44e-6 mm at
   the 0.01 mm default), then tries translations, then growth. The result:
   - every face of the moved operand reads `Faceted`, because `MovedGroupWithShift` keeps no tag for a piece with
     `Grow != 0` (`internal/boolshift/moved_tag.go`). The bound size is not the reason: a retained `Plane` is admitted
     at any face bound (`facetedrecord.HeldNormalTerm`). The first operand's faces keep their tags;
   - the moved faces carry the move in their vertex and face bounds (`internal/boolshift/shift.go`);
   - `ev.Shift` appends `CodeGapShiftApplied` to `OperationWarnings` (`booleandispatch.meshBody`), so
     `boolchain.Expandable` refuses the body and no history certificate or regroup expands it;
   - rims between a kept `Plane` face and a moved face fall back to `FacetedCurve`.
4. **Mesh results hold rounded artifact vertices.** A mesh `Cut` or `Union` of exact prisms has exact B-rep corners,
   but its held facets also hold vertices where one operand's triangulation diagonal crosses a plane of the other.
   Those exact points are not floats; the weld rounds them and charges about 1e-15 mm
   (`internal/meshbool/mesh_stitch.go`). A face's `FaceBound` is its largest facet bound
   (`internal/facetedrecord/restate.go`), so every face holding such a vertex is inexact.
5. **The proximity gate refuses the next pair.** `RefuseUndecidableProximity` refuses a face pair whose facets come
   within the summed face bounds without a crossing proven deeper than that sum. Step 3's moved faces and step 4's
   rounded faces meet their flush partners inside the bound, so `Verify` reports `DiagUnsupportedPairContact` and
   `Union`/`Intersect` return `BooleanUnsupportedContact`. The refusal is correct for the data held. The fix is to
   classify exact flush contact (§3) and stop producing inexact faces where the true face is exact (§7).

`TestRb3cf6a80d351c626` (R1 to R4, §11.2) pins the made-body pairs that hit steps 4 and 5.

**Out of scope:** curved coplanar or tangent contact; non-coplanar grazes outside §26 and isolated point touches; contact between
faces with a positive bound that are no flush pair (they keep the refusal and retry; flush pairs are
`agent-docs/flush-contact-design.md`); `ErrCrossContainer`; changes to the gap-retry ladder; the analytic (prism,
class B, brep) paths; merging coplanar faces of different operands into one face.

## 2. Correct behavior and success criteria

- **C1.** A pair whose contacts are coplanar patches of exact faces (§3.1), plus the edges and points that bound those
  patches, is classified by exact predicates. When the result is manifold, no `TouchContactError` is raised, so the
  gap retry is never reached.
- **C2.** Opposite-facing coincident patches are boundary-only contact: `Union` drops both copies, `Intersect` drops
  both, `Cut` keeps the target's copy. Same-facing coincident patches keep one copy (operand A's) for `Union` and
  `Intersect`, and none for `Cut` (§3.4).
- **C3.** An unshifted empty `Intersect` proves disjoint interiors, so `Verify` reports no row and, with no other
  finding, `Sound`. `interference-design.md` §6.1's premise P2 and Step 1 state this for admitted pairs.
- **C4.** A flush result keeps every retained `Plane` tag of both operands, carries no `CodeGapShiftApplied` warning,
  and stays `boolchain.Expandable` (§8).
- **C5.** A face of a mesh result whose held facets are coplanar, hole-free, with every vertex claim zero and float
  corners, is held exactly: its stitched vertices carry zero bound and the face's `FaceBound` is 0 (§7).
- **C6.** A pair whose true solids overlap is never reported touching or disjoint (§9).
- **C7.** R1 to R4 (§11.2) and the six consumer dovetail parameter sets read `Sound`, `Intersect` returns
  `BooleanEmpty`, and `Union` volume equals the sum of the halves within its bound (§11.4).
- **C8.** A flush `Union` of exact boxes under the default gap tolerance runs no slower than the retry path, and
  non-coplanar booleans stay within benchmark noise (§10).

## 3. The exact coplanar classification rule

decad computes the 2D answers of this section (clipping, cover tests) and of §7 (re-triangulation) itself instead of
asking `sketch`: they are exact rational predicates over decad's own held facets, run per facet pair on the boolean's
hot path, and a private `sketch` scene per facet pair would cost a scene build per pair for no gain in exactness. The
same reason backs the exact coplanar clip of `agent-docs/multibody-dynamics-design.md` §9.4.

### 3.1 Admission

A facet `t` of a prepared operand is **exact** when both hold:

- `FacetBound[t] == 0`;
- the gate reading of its source face is zero, computed by `meshbool.FaceGateDelta`, the helper `facesOfMesh` uses.

A coplanar facet pair `(i, j)` (all six plane-side signs zero, the `CountZero == 3` branch) is **admitted** when
`pairExact(i, j)` holds: facet `i` of A and facet `j` of B are both exact, or their faces are a flush pair
(`flushPair`, `agent-docs/flush-contact-design.md` §2, §4.5). Otherwise a coplanar pair with `CoplanarOverlap` true is
**refused**: a `coplanarContactOf` contact, `TouchCoplanar`, Slack 0, Decisive when facing opposite. The refused path
leads to the gap-retry ladder. `Exact` and every reader of it alone (`seat.go` wall exactness) are unchanged.

Face-level exactness, not carrier coplanarity, is the admission test because `interference-design.md` §5.2 forbids
settling a coplanar pair on carrier coplanarity alone: a planar face with a chorded rim holds an inscribed outline. A
zero face reading is the tessellation's claim that every held polygon of the face IS the true trimmed patch. It is the
predicate the gate already skips on, which makes §6 hold by construction. A flush pair settles the pair on carrier
coplanarity together with outlines that keep their arrangement under every move their bounds allow (flush-contact
§4.4), which covers the inscribed outline.

### 3.2 Pair pass (`pairCuts`)

A **patch-boundary edge** of a facet `t` is an edge whose twin facet (`TwinFacet`) is not coplanar with `t`. An edge
whose twin is coplanar is internal to the operand's planar patch (a triangulation diagonal) and is never inserted.
Inserting internal edges would give a partner corner inside a facet three incident segments, which `BuildChains`
(`internal/meshbool/boolean_cut.go`) refuses as a branch.

`triTriSpan` asks two float filters before it calls `CoplanarOverlap`, unless its caller switches them off:
`CoplanarFloatSeparated` proves that the triangles are apart, `CoplanarFloatOverlaps` that they share an area. The second
answers only where float signs prove a corner of one strictly inside the other, or an edge of one properly crossing an
edge of the other. Both give what the exact test gives; a pair neither settles goes to it. `CoplanarOverlap` returns one
bit, refuses nothing and asks no context, so skipping it changes no refusal, charge or poll. The bounded replay has its
own exact test (`internal/meshbool/contact_replay_coplanar.go`) and charges for it as before.

For each admitted pair `(i, j)` with `CoplanarOverlap` true:

1. Clip every patch-boundary edge of `tb` to closed `ta`, exactly, in the dominant-axis projection of `na`
   (`ProjAxes`), with `CoplanarClip`. Keep each clipped piece of positive length that does not lie along an
   edge of `ta`. Append it to `cutsA[i]` as `Xseg{ViaParity: true, Partner: tb}`, with `AOnEdge`/`BOnEdge` from the
   clip. Do the same with `ta`'s patch-boundary edges into `cutsB[j]`. `ViaParity` means "never an anchor"
   (`RegionOf`). That is required: a region beside a coplanar segment lies IN the partner's plane, so the
   partner-plane side test reads 0.
2. Record `coplanarA[i] += j` and `coplanarB[j] += i`.
3. Add every clipped endpoint key to the `owned` key set.
4. Append `coplanarContactOf(ma, mb, i, j)` to `legacyCoplanar` (the first `maxTouchContacts`, then one per
   further face pair). The pair pass never
   raises it; §5 may.

An admitted pair whose closed triangles share only a point (`CoplanarTouch`) adds that point to `owned`, appends
`touchOf(ma, i, j)` to `legacyPoints`, and does nothing else. `TriContact` and `TriContactSpan` carry `Coplanar bool`,
set only by the coplanar branch of `triTriSpan`, so the pass tells coplanar points from crossing points.

**Remaining refusals.** A segment set that still branches inside a facet keeps `BuildChains`' refusal, an expected
contact (`ErrUnclassifiableContact`). That needs a crossing chain of the other operand ending on a patch-boundary edge
at a point strictly inside the facet, which happens only where the other operand's surface passes through the plane at
its own patch rim. The one branch `BuildChains` takes is a rim junction (§3.6).

### 3.3 In-plane edges

`EdgeSide` returns one of three outcomes.

| Apex signs `s0`, `s1` | Outcome | Action in `pairCuts` |
|---|---|---|
| `s0·s1 < 0` | `EdgeCrossing` | block the edge, add a `ViaParity` cut to the partner |
| both nonzero, same sign | `EdgeGraze` | collect a `touchGraze` contact and refuse |
| exactly one is 0 | `EdgeCoplanarBounded` | the adjacent facet with sign 0 lies in the partner's plane |
| both 0 | impossible | `ErrBooleanFailed` (the facet itself would be coplanar with the partner) |

`EdgeSide` also returns the index of the adjacent facet that lies in the plane. A coplanar-bounded edge is accepted
when the edge's own facet and the partner facet are both exact, or the in-plane facet and the partner facet lie on a
flush pair (flush-contact §4.6: the edge's own facet is a wall whose rim is an outline edge of the flush face), and the
in-plane facet and the partner facet form an admitted pair recorded by §3.2 step 2. It then adds its two segment
endpoints to `owned`, appends `touchOf(ma, p.I, p.J)` to `legacyGrazes`, and does nothing else: no cut (the segment
runs on the facet's own edge, and the admitted pair already cut the partner), no block (the coplanar facet takes the
cut path, §3.4, so no flood fill crosses the edge). Two other cases:

- The pair is refused (an inexact facet off a flush pair): §3.1's refusal returns before the in-plane loop runs.
- No such pair was recorded: `ErrBooleanFailed`. The two facets share a positive-length segment in one plane, so box
  enumeration visited them.

A contact with both `EdgeA >= 0` and `EdgeB >= 0` applies each edge's own action. The isolated-point rule reads
`rims ∪ owned` instead of `rims`.

### 3.4 Side pass

`keepSideWith(ctx, m, other, cuts, opts keepOptions)` carries the coplanar map, the op and which operand `m`
is. `keepSide` delegates with zero `keepOptions` and keeps its signature and behavior.

Every facet with a non-empty `coplanar[i]` takes the cut path and counts as cut for the uncut-component flood fill, so
no component seed's verdict spreads onto it. With no surviving segment it is one region, the facet itself, with its
centroid as probe, and `CutTriangle` is not called. For each region `R` with probe `p` (strictly inside `R`,
`RegionOf`):

1. Cover set `C = { j in coplanar[i] : p in closed tb }`, by exact 2D orientation in the projection of §3.2. A probe on
   a patch-boundary edge of some `tb` is `ErrBooleanFailed`: those edges were inserted. A probe on an internal edge of
   the partner's patch lies in both facets sharing it, and both are in `C` (both are coplanar partners of `i`).
2. `C` empty: classify by anchor, else by parity ( parity `onBoundary` is the expected contact refusal).
3. `C` non-empty: read the facing `s = sign(na · nb)` over the exact normals for every `j` in `C`. Mixed signs give
   `ErrUnclassifiableContact("mixed coplanar side evidence")`. Otherwise keep or drop by this table, never by parity or
   anchor (`coplanarKeep`):

| Op | same facing: A copy | same facing: B copy | opposite facing: A copy | opposite facing: B copy |
|---|---|---|---|---|
| `Union` | keep | drop | drop | drop |
| `Intersect` | keep | drop | drop | drop |
| `Cut` (A − B) | drop | drop | keep | drop |

The table is read before `Cut` flips B's kept facets. Derivation: at a covered point both boundaries pass, and each
operand's material lies opposite its outward normal. Same facing puts both materials on one side; opposite facing puts
one on each side. A boundary point of the result is one with result material on exactly one side: `A ∨ B` for
`Union`, `A ∧ B` for `Intersect`, `A ∧ ¬B` for `Cut`. Keeping A's copy, never B's, makes the choice independent of
facet order.

The covered part of facet `i` is `∪ (ta ∩ tb)` over `coplanar[i]`, the same point set as the covered parts of those B
facets, so keeping one copy leaves neither a hole nor a duplicate.

Before the exact cover predicate in the ordinary `keepSideWith` pass, a partner may be rejected when the nearest-float
probe lies strictly outside the closed axis-aligned interval of one coordinate of its triangle. Build each interval
from the three exact vertices converted with `Xpt.Vec`, and cache it lazily by partner facet for one `keepSideWith`
call. Round each exact probe with the same conversion. Reject only when the probe and all three converted vertices
are finite, and a coordinate is strictly below the rounded minimum or above the rounded maximum. Otherwise run the
existing exact predicate. Round-to-nearest is monotone, so a point inside or on the exact triangle cannot fall outside
any such rounded interval. Keep partner order, exact boundary checks, and replay work accounting unchanged.

### 3.5 Bounds of new vertices

A clipped endpoint of an exact pair lies on two exact facets. `CutCornerBound` gives a point that is neither a facet
corner nor a rim key the facet's `FacetBound`, which is 0 for an exact facet. No `rims` entry is added for coplanar
points, so `RimBound` and `MaxRim` are unchanged. A clipped endpoint of a flush pair `(ta, tb)` records
`max(FacetBound[ta], FacetBound[tb], Cross)`, the largest over such pairs, and the side pass gives a kept corner that
is not one of its facet's corners at least that record (flush-contact §4.8). An exact pair records nothing.

### 3.6 Rim junctions

A **rim junction** is an interior vertex of a facet's cut with exactly three edges: two `ViaParity` edges of one
coplanar partner (its patch rim turning or passing through the point) and one crossing edge. It arises where the other
operand's surface crosses the plane at its own patch rim, as a cylinder crossing a flush pair's plane along its seam
does (flush-contact §4.11).

`BuildChains` finds the junctions first (`rimJunctions`), walks the chains with the branch refusal skipped there, then
joins (`joinAtJunctions`): the two rim chains become one through chain, and the crossing chain becomes a spur that
ends on it, appended after every other chain in junction order. The rim chain still splits the facet as one curve; the
spur splits the region on its side. Anchors are unchanged: the rim edges stay `ViaParity`, so only the spur's partner
plane anchors a region.

A planar wall's outer rim can turn at the endpoint of an internal triangulation edge. The live and bounded cutters
also join two certified coplanar clips from the same opposing source face there. The ordered partner triangles must
share an oppositely traversed edge at the junction and have the same oriented plane. Clips carry that source-face ID
only when the operands are exact or the ordinary flush proof certifies their carrier planes and stable outline
arrangement. The flush clip's existing endpoint charges still apply. The cutter processes one receiving facet
against one opposing operand.

A spur along an opposing mesh edge may classify by parity. It can join two certified rim spans of one partner
triangle or of two triangles with the shared-edge proof when `EdgeSide` certified the spur as a crossing.
That certification only selects the chain order. The spur still has no plane anchor.

The join refuses, as an unclassifiable contact, a loop through a junction, a chain with both ends at junctions, and a
junction with other than three chain ends or without a spur. Unrelated partner triangles and two crossing edges keep
the branch refusal.

## 4. Composition with face bounds, `Plane` records and the `Faceted` fallback

- **Positive face bound.** A face whose gate reading is positive enters §3 only through a flush pair
  (`agent-docs/flush-contact-design.md`): two planar carrier faces in one exact plane whose outlines keep their
  arrangement. Its other coplanar contacts are refused with `TouchCoplanar` and the gap retry runs as documented. This
  covers curved faces, planar faces whose chorded rims come near the other outline, every shifted or grown attempt
  (Assumptions), and mesh results whose vertices round near the other outline.
- **Surface kind is not read.** Admission reads bounds only. A `Faceted` face with zero bound is admitted. A `Plane`
  face with a positive bound is refused. The retained tag matters for what the result keeps (§8), not for admission.
- **Rounding-only bounds.** §7 removes the bound where it comes only from artifact vertices, so a face whose true face
  is an exact plane with float corners becomes exact and enters §3 in the next boolean.

## 5. Manifold audit

Classifying edge-only and point-only coplanar contacts can produce a `Union` or `Cut` result that meets itself along an
edge or at a vertex. `stitchEdgesPaired` reports such an edge as `ErrBooleanFailed`, an invariant failure, and does not
detect a pinched vertex. Both must be expected contact refusals carrying the contacts of the refused-pair path, so `Verify` reads `Suspect`
instead of returning an error, and the gap retry for such a pair (translation and, for `TouchCoplanar`, growth) runs.

`MeshBooleanStats` returns `Stats.Coplanar *ContactKeys`, non-nil if and only if `owned` is non-empty:

```go
// ContactKeys is what the stitch needs to tell a contact pinch from a broken mesh.
type ContactKeys struct {
	Owned  map[string]struct{} // exact keys of every point §3.2–§3.3 accepted
	Legacy error              // the refusal the pair gives with no exact facet
}
```

`Legacy` is built from the lists of §3.2–§3.3 in this order: `legacyCoplanar` non-empty gives
`ExpectedBoolean(BooleanExpectedContact, &TouchContactError{What: TouchCoplanar, Contacts: legacyCoplanar})`; else
`legacyGrazes` gives `touchGraze`; else `legacyPoints` gives `touchPoint`. These are the contacts the refused-pair path builds, with the same `NormalA`, `Decisive`, `FacetsB` and Slack 0, so the
retry reads an identical error.

`booleaneval` passes `Stats.Coplanar` to `StitchFacetsWith`. After the conforming passes, when it is non-nil:

1. Edge audit: every undirected edge is used by exactly two facets, in opposite directions.
2. Vertex audit: the facets around every vertex form one cycle through shared edges.

A failing edge or vertex whose exact keys are all in `Owned` returns `Legacy`. Any other failure is `ErrBooleanFailed`.

The retry reads the same refusal wherever the exact classification stops. A graze or isolated point found beside a
coplanar pair, and an expected-contact refusal of the side pass for a pair whose points the pass accepted, return the
coplanar refusal or `Legacy` the pair gives without the classification, because the retry ladder starts from it. The
audit reads only stitched vertex keys, so it needs no operand normals and no map back to kept facets.
`StitchFacetsContext(ctx, kept)` delegates to `StitchFacetsWith` with zero options and keeps its behavior.

## 6. Proximity gate obligations

`interference-design.md` §5.2 requires every coplanar deferral of a gate (`gatherNearContacts` returns `deferred` on
the first `ContactRegion`; the caller skips the face pair) to be backed by a refusal. Two gate calls exist.

**The pre-pass** (`booleaneval.evaluate` → `RefuseUndecidableProximity`):

- A face pair with summed reading `<= 0` is skipped before any gather. Both faces are exact, every coplanar
  pair between them is admitted and classified exactly, and nothing a chord could hide exists.
- A face pair with a positive sum has at least one inexact face. Every coplanar facet pair in it holds a facet of that
  face, so §3.1 refuses it with `TouchCoplanar` in the mesh pass, unless the two faces are a flush pair, whose
  admission classifies their contact on held facets that keep the true arrangement (flush-contact §4.7, F5). The
  deferral stays backed either way.

**A separated cap pair** (§19) skips the pre-pass as a whole on its unshifted attempt: its operands meet only over the
caps' common region, which has interior (§19.3).

**The occupancy re-run** (`composeOccupancy`, `internal/booleaneval/eval.go`) runs the gate again over widened face
bounds after the mesh pass. An admitted exact pair can get positive slack there, and no mesh refusal backs that
deferral. `composeOccupancy` returns nil (no occupancy record; the boolean result is unchanged) whenever
`Stats.Coplanar != nil`. This also covers `localDeepTerm`, which reads `Stats.Contacts` and so never sees admitted
coplanar contacts.

The doc comments of `FacesNearMiss`, `GatherNearContacts` and `RefuseUndecidableProximity` state this. Test G1 pins the
pre-pass and G2 the `composeOccupancy` guard (§11.1).

## 7. Planar face simplification

### 7.1 Rule

A mesh boolean result face whose held facets are exactly coplanar, hole-free, carry only zero vertex claims, and whose
B-rep corners are floats is re-triangulated on its corners alone before rounding, so it holds no artifact vertex and
rounds with no charge.

`SimplifyPlanarFaces` (`internal/meshbool/planar_simplify.go`) runs inside `StitchFacetsWith` when
`opts.SimplifyPlanar`, after the conforming passes and before `flipNeedlesHeld`, on the exact stitched mesh:

1. **Candidate faces.** A source id `s` is a candidate when all hold:
   - every facet with `src == s` lies exactly in one plane (exact orientation of every corner against the first
     facet's plane is 0);
   - every vertex of those facets has `xbeta == 0`, so every facet of `s` has `facetBound == 0`;
   - each connected region of those facets has a boundary that is one loop (no hole).
2. **Removable vertices.** A vertex `v` of candidate `s` is removable when either
   - every facet around `v` has `src == s` (face-interior), or
   - the facets around `v` carry exactly two source ids `{s, s'}`, both candidates, `v` has exactly two boundary edges
     of `s` (and so of `s'`), and `v` lies strictly between their other ends, collinear with them (exact). This covers
     two faces on one plane, where the boundary may turn at `v`.
   Every other vertex of `s` is a corner.
3. **Float corners.** `s` stays a candidate only when every corner's exact point is a float (exact `Vec()` round
   trip). Otherwise `s` is dropped, which can turn a removable vertex of a neighbour into a corner. Repeat steps 2–3
   until the candidate set stops shrinking (it only shrinks).
4. **Re-triangulate.** For each region of each surviving candidate, walk its boundary loop over corners only, orient it
   counter-clockwise in the face's dominant-axis projection (`ProjAxes` of the plane normal), and triangulate it with
   `EarClipX`. Each new facet keeps `src = s` and `facetBound = 0`.
5. **Compact.** Drop every removed vertex from `xverts`, `approx` and `xbeta`, and remap `tris`. `roundStitched`
   measures a gap for every entry of `xverts`, so an orphan would keep a positive `Round` and a stray held vertex.
6. **Audit and fall back.** Re-run the closure audit. Keep the unsimplified `xverts`, `approx`, `xbeta`, `tris`,
   `src` and `facetBound` (the flips edit them in place). If the closure audit, `flipNeedlesHeld`, or the rounding
   (`roundStitched` with its fold flips) fails on the simplified mesh with a closure, fold or embedding refusal, run the
   rest of the stitch on the unsimplified arrays. `ctx.Err()` and every other error return as they are. The choice is
   deterministic, so equal inputs give equal held meshes.

Step 2's two-face rule makes removal symmetric: an edge-interior vertex leaves both faces' loops or neither, so the
shared chain keeps the same vertices on both sides and the mesh stays watertight.

### 7.2 Why it is sound

The exact held surface before rounding is unchanged: each region of `s` is the planar polygon bounded by its loop;
face-interior vertices lie inside it and edge-interior vertices lie on straight chains of it; `EarClipX` covers the
same polygon with no new point. The exact volume integral, the symmetric-difference terms and every retained tag are
unchanged. Every vertex of `s` claimed zero before simplification (step 1), so the held polygon already was the true
patch, and dropping vertices drops no claim. Every remaining vertex is a float, so its measured weld gap is 0 and the
face's `FaceBound` is 0. Faces outside the candidate set keep their facets, vertices and bounds.

### 7.3 Effect on the cases

In R3 and R4 (§11.2) the socket's B-rep corners are exact (every vertex bound 0) and its 1.03e-15 bound comes only from
artifact vertices, so every socket face becomes exact. A flush `Union` built by §3 has the same structure, so the tail
half's faces become exact too. The exact planar arm of `Verify` reads the global `MeshBound`
(`internal/planarsnapshot/faceted.go`), which becomes 0, so that arm can decide such pairs directly as well.

## 8. Records of a flush result

With no refusal, `Evaluate` returns the first attempt:

- `ev.Shift` stays nil, so no `CodeGapShiftApplied` warning is appended and `boolchain.Expandable` admits the body.
- No piece is grown, so every source face of both operands keeps its group, retained tag, `CapRecord` and `AxialDelta`
  (`facetedrecord.SourceTag`).
- `RetainedEdgeCurve` publishes `Line3` for every rim between two retained non-parallel planes (E2, E6).
- Two coplanar faces of different operands that share an edge (flush walls of a `Union`) become one face in the
  mesh Boolean result (`agent-docs/union-face-merge-design.md`), so no rim lies between them. A face stays separate
  when neither a facet with zero bound at all three corners nor an exact retained plane tag fixes its plane.
- Vertex bounds are the measured weld gaps: zero for every float vertex, and §7 leaves no artifact vertex on a
  simplified face. A flush pair's clipped points carry §3.5's flush record.

## 9. Soundness

Claim: for every admitted pair the held result equals the exact boolean of the held operands, and the held operands
equal the true ones on every admitted facet, so a true overlap is reported by the same paths as any crossing pair and
is never hidden as contact.

1. **Held equals true on admitted facets.** §3.1 admits facets whose true piece equals the held facet: zero facet
   bound and zero face reading. Every predicate in §3 is an exact sign over those held values. A flush pair's held
   facets keep the true arrangement instead, and its points carry bounds that cover both outlines (flush-contact §7).
2. **Coincident points.** At a point of `ta ∩ tb` in a region's interior both boundaries coincide, and the material
   sides come from the exact outward normals of oriented, audited closed meshes. §3.4's table is the point-set
   definition of each op there. Skipping internal patch edges changes no cover: a region crossing such an edge lies in
   the union of the two partner facets sharing it, both with the same facing.
3. **Every other region.** A region outside every cover has an interior probe on no facet of the other operand:
   coplanar facets are excluded by the cover test; every non-coplanar facet meeting this facet was inserted as a
   crossing cut or is a coplanar-bounded edge on the facet's own boundary. Parity at that probe is exact, and a probe
   on the boundary still refuses.
4. **Overlap is never read as contact.** If the true interiors overlap, either some boundary point of one operand lies
   strictly inside the other, or the operands share an open set bounded by same-facing coincident patches. In the first
   case a region with an interior probe strictly inside the other solid exists and is classified inside, as for any crossing pair. In
   the second case §3.4 keeps one same-facing copy for `Intersect`. Either way `Intersect` is non-empty with positive
   exact volume, and the `V − E > 0` gate (`interference-design.md` §6) decides the row unchanged.
5. **Overlap just beyond zero.** An overlap of depth `d > 0` between exact faces is a non-coplanar crossing with exact
   rims, classified exactly for every `d`. With a positive bound the gate still refuses unless the crossing is proven
   deeper than the summed bound. No pair moves from refused to touching except through §3.1, flush pairs included.
6. **Bounded faces and gates.** §4 and §6 keep every refusal for faces with a positive bound that are no flush pair,
   and the occupancy re-run cannot defer an admitted pair (§6).
7. **Simplification** changes no exact surface and drops no nonzero claim (§7.2), so it cannot turn an overlap into a
   contact or the reverse.

## 10. Performance

- **Non-coplanar pairs.** Added work: one bool test on the coplanar branch, one map lookup per in-plane edge, and §7's
  per-result candidate scan (linear in result facets, one exact plane-side sign per distinct vertex against a normal
  formed once per face). §7's `EarClipX` is
  superlinear in a loop's corner count and runs only on candidate faces; the fallback's second rounding runs only when
  the first fails. `BenchmarkR9a0035783f897a80` (`internal/meshbool/coplanar_bench_test.go`) times two crossing
  boxes through `MeshBooleanStats` and `StitchFacetsWith` with `SimplifyPlanar`.
- **Flush pairs.** Without §3 a flush `Union` under the default reach runs one exact pass, up to 6 shrink steps
  (`shiftSteps`), then up to 4 rounds (`shiftRounds`) of 6 steps × 3 directions of translation, each a full re-mesh and
  boolean. With §3 it runs one pass, plus clipping (up to 6 edge clips per admitted pair), forced `CutTriangle` on
  coplanar facets, and the manifold audit (linear, only when `Stats.Coplanar != nil`).
- **Worst case.** The legacy refusal lists stop at 64 contacts (`maxTouchContacts`) plus one per further face pair, but exact classification visits
  every admitted pair, so two finely triangulated coplanar faces of `n` and `m` facets cost `O(n·m)` clips and one facet
  can collect many segments. `cutBatchSize` bounds live memory. `BenchmarkR4de9de5140c4dd72` times a `Union` of two 64-gon
  prisms stacked cap to cap (§13 D2).
- **Coplanar coverage.** A rounded axis-aligned interval reject in §3.4 can avoid exact `PointOnTri` work when a
  rounded probe lies strictly outside a triangle's rounded vertex range. Bounds come from exact vertices, and every
  nonfinite or inconclusive case reaches the exact predicate. Keep partner order and boundary refusal unchanged.
  Measure the rejected share and net consumer time before retaining the filter.

## 11. Test plan

Every test asserts computed geometry: volumes, face counts, surface kinds, bounds, diagnostics. Fixtures are boxes and
prisms with float coordinates. "Exact" means `Volume.Bound == 0` and `Exactness` exact. A is the 10×10×10 box at the
origin. B fixtures are offset 0.5 mm in x where listed, as `apitest/boolean_gap_tolerance_test.go` does, so the
analytic prism path does not take the pair.

### 11.1 Unit tests (`internal/meshbool`, hand-built `BoolMesh` from box meshes, unless noted)

| ID | Test function | Case | Expectation |
|---|---|---|---|
| U1 | `TestR95d33113a6342523` | inside, crossing, shared edge, shared vertex, disjoint, collinear overlap | exact pieces; pieces along `ta`'s edges dropped |
| U2 | `TestR38923754bf008c3b` | one fixture per outcome | crossing, graze, coplanar-bounded with the in-plane neighbour's index |
| U3 | `TestRe3a2ea6542efe5cc/equal_footprints` | face to face, equal footprints, three ops | kept area and exact volume integral equal hand values |
| U4 | `TestRe3a2ea6542efe5cc/partial` | partial footprint overlap | as U3; no two kept facets with the same key triple |
| U5 | `TestRcb6e5d20cada8c1a` | pocket flush with the top | `Cut` drops both copies; `Union` keeps A's only |
| U6 | `TestR99da817c2a010cb1` | synthetic mixed facing | expected contact refusal |
| U7 | `TestRdd3c01af0a8bfe49` | facet with coplanar partners and no surviving segment | one region, classified by cover |
| U8 | `TestRe3a2ea6542efe5cc/interior_corner` | partner patch corner strictly inside a facet, with a partner diagonal ending there | no branch refusal; kept area equals hand value |
| U9 | `TestRe9975291e56da515`, `TestR85ff293dfea092ac` | inside, edge and vertex probes, strict outside, nonfinite rounded values | only finite strict outside probes reject; all other cases retain exact coverage and errors |
| G1 | `TestR476abb2a43582f83` | coplanar pair where B's face has `FaceBound > 0` and its facet `FacetBound == 0` | `TouchCoplanar`; red leg: admit on `FacetBound` alone |
| G2 | `TestRef6c30f3bf84993f` (`internal/booleaneval`) | tracked `Union` with an admitted pair | no occupancy record; same held result as with tracking off |
| M1 | `TestR7b0656e237f5cc07` | edge-only and vertex-only `Union` | returns `Legacy` (`TouchCoplanar` / `touchPoint`, contacts equal to the refused-pair refusal); red leg: no audit gives `ErrBooleanFailed` or a pinched mesh |
| M2 | `TestR6b244686a902e834` | existing crossing fixture | held mesh identical to `StitchFacetsContext` |
| S1 | `TestR186426fe85bec0bc` | box `Cut` by a 10° trapezoid prism | `StitchedMesh.VertexBound` all 0 on simplified faces, `Round == 0`, exact volume integral unchanged |
| S2 | `TestR3d67048d0bad85e8` | a corner that is not a float | that face and its neighbours' shared chain untouched |
| S3 | `TestR973a585380424eb2` | holed face | untouched |
| S4 | `TestRe6305e1a5bb2cb91` | forced fold on the simplified mesh | result equals the unsimplified stitch |
| S5 | `TestR3872284f0795efac` | face with one interior vertex with `xbeta > 0` | untouched; red leg: a corners-only check simplifies it |

### 11.2 API tests (`apitest/coplanar_contact_api_test.go`)

Each case runs in a default document and in an `ExactOnly` one, and asserts the same outcome in both unless stated.

| ID | Case | `Union` | `Intersect` | `Cut` | `Verify` |
|---|---|---|---|---|---|
| A1 | B = 10×10×10 at (0.5, 0, 10) | 2000 exact, 1 lump, no diagnostic | `BooleanEmpty`, no shift diagnostic | 1000 exact | `Sound` |
| A2 | B = 10×4×10 at (5.5, 0, 10), so B overhangs A | 1400 exact | `BooleanEmpty` | 1000 exact | `Sound` |
| A3 | edge-only: B = 10×10×10 at (10, 0.5, 10) | default: no error, 1 lump, `CodeGapShiftApplied`, volume within bound of 2000; `ExactOnly`: `BooleanUnsupportedContact` | `BooleanEmpty` | 1000 exact | `Sound` |
| A4 | vertex-only: B = 10×10×10 at (10, 10, 10) | as A3 | `BooleanEmpty` | 1000 exact | `Sound` |
| A5 | same-facing: B = 6×6×5 at (2, 2, 5), top flush | 1000 exact | 180 exact | 820, top face holed (an analytic blind pocket, so a rounding bound) | `Interfering`, one row, `Value − Bound > 0` |
| A6 | overlap just beyond zero: B = 10×10×10 at (0.5, 0, 10 − 2^-30) | exact | positive, `Value − Bound > 0` | exact | `Interfering` |
| A7 | gap just beyond zero: B at (0.5, 0, 10 + 2^-30) | 2 lumps | `BooleanEmpty` | 1000 exact | `Sound` |
| R1 | exact tenon in a slot made by two `Cut`s | exact | `BooleanEmpty` | target | `Sound` |
| R2 | exact box under a box made by `Cut`, flush walls | exact | `BooleanEmpty` | target | `Sound` |
| R3 | exact trapezoid prism in a socket made by `Cut` | exact | `BooleanEmpty` | target | `Sound` |
| R4 | trapezoid made by flush `Union` vs socket made by `Cut` | exact | `BooleanEmpty` | target | `Sound` |
| P1 | records of a flush `Union` | every face of both operands `Plane`, no warning, a later `Cut` expands through history (`boolchain.Expandable`) | | | |
| P2 | 200 seeded random box pairs on an integer grid (sizes 1–4, offsets −4–4, plus 0.5 in x for half of them) | by contact class, below | | | |

"Exact" for R1–R4 `Union` means volume equal to the sum of the operands' volumes within the sum of their bounds.

The tests are in `apitest/coplanar_contact_api_test.go`: `TestR92e2b2e829d08a45` (A1, A2, A5, A7),
`TestR8c25da4d2aa5f393` (A6), `TestR0086c3b5afebf780` (A3, A4),
`TestRb3cf6a80d351c626` (R1 to R4), `TestRa93f59c6cdcf15c7` (P1) and
`TestR6ffe99cf8ae95cdd` (P2). A8 (§11.3) is in `apitest/coplanar_contact_test.go`.

P2 classifies each pair by the intersection box's extents `(ex, ey, ez)`: any negative → disjoint; all positive →
overlap; one zero, two positive → face; two zero → edge; three zero → vertex.

| Class | `Union` | `Intersect` | `Cut` | `Verify` |
|---|---|---|---|---|
| disjoint | 2 lumps, exact sum | `BooleanEmpty` | target exact | `Sound` |
| face | 1 lump, exact sum | `BooleanEmpty` | target exact | `Sound` |
| edge, vertex | A3's outcome | `BooleanEmpty` | target exact | `Sound` |
| overlap | exact inclusion–exclusion volume | exact box volume | exact difference | `Interfering` |

### 11.3 Existing tests this change flips

A test that asserts the gap retry (`BooleanUnsupportedContact`, `TouchCoplanar`, a `CodeGapShiftApplied` diagnostic, a
shifted volume bound) or a positive rounding bound needs a fixture whose contact face has a positive bound. A8,
`TestRa296b3779ee2f7a8` (`apitest/coplanar_contact_test.go`), pins that A1's box turned by
`roundTrip` keeps the retry and `CodeGapShiftApplied`. The retry assertions of `apitest.TestRf27e978b6973693b`,
`apitest.TestR807e0a8755e46069`, `apitest.TestRb4cc7f76b1b894e5`,
`apitest.TestR71a87bcf839d1488` and `apitest.TestR147de629757e8a63` use such
fixtures. A boss resting on a plain plate is a separated cap pair (§19) and takes no retry, so the boss tests rest it
on a plate that is a mesh `Union` result, whose payload states no cap side. Rules:

- Build the fixture with `roundTrip`: B turned by an `r3` rotation of 20° about the diagonal axis `(1, 1, 1)`, then by
  −20°, so its float vertices round. A turn about a cardinal axis keeps the corners exact. Before relying on a fixture,
  assert in the test that its contact face reads a positive `FaceBound` in its tessellation; if it reads zero, pick
  another rounding transform. NEVER delete a retry assertion without moving it onto such a fixture.
- A test that asserted a positive rounding bound on a face §7 simplifies asserts the exact value it reads.

### 11.4 End-to-end acceptance (consumer; not committed here)

Run, in `.tmp/repro`,
`go test -run 'TestDovetailPair|TestExp' -v -count=1 .` (its `go.mod` replaces decad with that worktree and the
consumer with `.tmp/gallery-snap`). Required for all six dovetail parameter sets: `Verify` status `Sound` with no
diagnostic; `Intersect` returns `BooleanEmpty`; `Union` succeeds with volume equal to `first + second` within the
reported bound; neither half carries `CodeGapShiftApplied`. Every `TestExp` case reads `Verify` `Sound`. Record wall
time before and after for §10. The consumer's own test that works around the refusal changes in the consumer
repository after a decad release.

## 12. Risks

| Risk | Effect | Mitigation |
|---|---|---|
| Wide test churn: §7 turns many mesh results exact and §3 removes retries | large test diff | rules in §11.3 |
| A cover or flood case touches the other boundary unseen | wrong keep/drop | parity `onBoundary` still refuses; U3–U8, P2 |
| Branching segments at reflex patch rims | expected refusal where exact classification was possible | stated in §3.2; §15 Q3 |
| Non-manifold results at coplanar edges or points | invariant error instead of refusal | §5; M1, A3, A4 |
| Worst-case `O(n·m)` clipping on fine coplanar faces | slower booleans | `BenchmarkR4de9de5140c4dd72`; §13 D2 |
| Replay diverges from live on coplanar pairs | a re-tessellation or certificate declines on a coplanar-built body | `TestR9fb0feec03143748`; a decline is sound |
| Simplified faces change facet counts | tests or tools that count facets | counts are not public contract; tests flipped per §11.3 |
| Two faces on one plane after a flush `Union` | later face selection sees two faces | merged by the union face merge; §8, §15 Q1 |

## 13. Decisions for the user

- **D1. Scope of planar simplification (§7).** Decided: option A, every mesh boolean result. It gains exact faces
  wherever a face's corners are floats, which later booleans and `Verify` need; it costs test churn and a per-result
  candidate scan. Option B, only results of a boolean that admitted a coplanar pair, would give smaller churn, but the
  socket's `Cut` admits no coplanar pair, so C5 and C7 would fail.
- **D2. Clipping cap (§10).** Decided: option A, no cap. Every exact coplanar pair is classified, at `O(n·m)` on fine
  coplanar faces. Option B, refusing with `TouchCoplanar` above a cap of admitted pairs per pass, would bound time but
  send large coplanar faces to the retry. The code has no cap.

## 14. Tasks

Every task below has shipped. Each entry names the code and tests that implement it. The switch that gated the work
(`internal/coplanarcontact`) is removed: §3, §5 and §7 run on every mesh boolean.

### Task 1: Land the design doc

This document and its row in `agent-docs/layout/design-docs.md`.

### Task 2: Switch and exact-facet flags

- `BoolMesh.Exact` and `(*BoolMesh).SetExactFacets(m *topo.Mesh) error` (`internal/meshbool/face_exact.go`) set
  `Exact[t] = FacetBound[t] == 0 && FaceGateDelta(...) <= 0`. A facet whose face states no bound is
  `ErrBooleanFailed`, as in `facesOfMesh`.
- `FaceGateDelta(m *topo.Mesh, surface map[*topo.Face]float64, f *topo.Face) (float64, bool)` is the helper
  `facesOfMesh` calls; `false` means no stated bound.
- `booleaneval.evaluate` calls `SetExactFacets` on both operands, on the live and the replay path, when `!hasShifts`
  and no fixed operand is set. Otherwise `Exact` stays nil, and nil reads as all false.
- Tests: `TestRb4a7b53f5e301fb3` (`internal/meshbool/face_exact_test.go`).

### Task 3: Coplanar flag and exact clip

- `TriContact.Coplanar` and `TriContactSpan.Coplanar` are true only from the coplanar branch of `triTriSpan`
  (`internal/meshbool/triangle_contact.go`).
- `CoplanarClip(edge [2]proof.Xpt, xta [3]proof.Xpt, n proof.Xpt) (ClipPiece, bool, error)` with
  `type ClipPiece struct { P0, P1 proof.Xpt; P0OnA, P1OnA bool }` clips one edge to closed `ta` in exact rationals
  (`internal/meshbool/coplanar_clip.go`). It returns `false` when the piece is empty, a point, or lies along an edge of
  `ta`.
- Tests: U1 and `TestR14d49bfff98b4986` (`coplanar_clip_test.go`).

### Task 4: Pair pass admission

- §3.2 and §3.3 in `internal/meshbool/boolean_pair_cuts.go`. `EdgeSide(m *BoolMesh, f, k int, partner [3]r3.Vec)
  (key [2]int, side EdgeOutcome, inPlane int, err error)` and the constants `EdgeCrossing`, `EdgeGraze`,
  `EdgeCoplanarBounded` are in `internal/meshbool/boolean_mesh.go`.
- `pairCutsResult` carries `CoplanarA`, `CoplanarB map[int][]int`, `Owned map[string]struct{}` and `Legacy error` (§5).
- Tests: U2, `TestR7b1a7ce45583f645`, `TestR9274502e0bab1eb4`
  (`boolean_pair_cuts_coplanar_test.go`).

### Task 5: Side pass cover rule and gate contract

- §3.4 in `internal/meshbool/coplanar_cover.go` and `boolean_mesh.go`: `keepSideWith` and
  `keepOptions{Coplanar map[int][]int; Op OperationKind; Second bool}`; `keepSide` delegates with zero options.
  `meshBooleanStats` fills `Stats.Coplanar` (`ContactKeys`, §5). `coplanarKeep(op OperationKind, second, sameFacing
  bool) bool` and `coverOf(...)` are in `coplanar_cover.go`.
- The three gate doc comments state §6.
- Tests: U3 to U8 (`keep_side_coplanar_test.go`), G1 (`tangency_gate_coplanar_test.go`).

### Task 6: Manifold audit and occupancy guard

- §5 in `internal/meshbool/stitch_manifold.go`: `type StitchOptions struct { Coplanar *ContactKeys; SimplifyPlanar bool }`
  and `StitchFacetsWith(ctx, kept []KeptFacet, opts StitchOptions) (*StitchedMesh, error)`; `StitchFacetsContext`
  delegates with `StitchOptions{}`. `booleaneval` passes `stats.Coplanar` on the live path.
- §6: `composeOccupancy` takes a `coplanar` flag and returns nil when it is set (`internal/booleaneval/eval.go`).
- Tests: M1, M2 (`stitch_manifold_test.go`), G2 (`internal/booleaneval/occupancy_coplanar_test.go`).

### Task 7: Planar face simplification

- §7 in `internal/meshbool/planar_simplify.go`: `SimplifyPlanarFaces(ctx context.Context, in PlanarMesh) (PlanarMesh,
  bool, error)` with `type PlanarMesh struct { Xverts []proof.Xpt; Approx []r3.Vec; Xbeta []float64; Tris [][3]int;
  Src []int; FacetBound []float64 }`. It returns a new compacted mesh and whether it changed anything, and never
  modifies its input.
- `StitchFacetsWith` calls it when `opts.SimplifyPlanar` and applies §7.1 step 6's fallback. `booleaneval` sets
  `SimplifyPlanar: true` on the live path.
- Tests: S1 to S5 (`planar_simplify_test.go`).

### Task 8: Benchmarks

`BenchmarkR4de9de5140c4dd72` and `BenchmarkR9a0035783f897a80` in `internal/meshbool/coplanar_bench_test.go` (§10).

### Task 9: Planar simplification on the replay stitch

`StitchFacetsReplayWithKeys` (`internal/meshbool/brake_stitch_replay.go`) runs `SimplifyPlanarFacesBudget` and the
same fallback, charging the replay budget per facet and vertex visited and per `EarClipX` step. Live and replay give
the same held mesh for every boolean both build. Test: `TestR513f814bc0d91f46`
(`replay_simplify_test.go`).

### Task 10: Turn it on

The switch is removed, so §3, §5 and §7 always run on the live path and §7 on the replay stitch. A8 pins that a rounded
fixture keeps the retry (§11.3). The documents that cited the coplanar refusal (`interference-design.md`,
`evaluator-design.md`, `gap-tolerance-design.md`, `faceted-vertex-bounds-design.md`, `missing-features.md`) state the
current behavior.

### Task 11: API coverage

A1 to A7, R1 to R4, P1 and P2 (§11.2) as the `TestCoplanarContact*` functions in
`apitest/coplanar_contact_api_test.go`.

### Task 12: Bounded replay parity for coplanar contacts

§3 and §5 run in the bounded collector, cutter, conform and stitch with the surrounding replay code's budget charges
(`internal/meshbool/pair_cuts.go`: `boundedPairCuts`, `PairCutsBudget`; `contact_replay_coplanar.go`; the `brake_*`
replay files). A replayed coplanar boolean gives the same held mesh as the live one. Tests in
`internal/meshbool/replay_coplanar_test.go`: `TestR9fb0feec03143748`, `TestR1df61f4232cd744c`,
`TestRf6706b86841d6b15`, `TestRdcf9a7e99a3d6b80`.

## 15. Open questions

- **Q1.** Resolved: the mesh Boolean merges two coplanar faces of different operands into one face
  (`agent-docs/union-face-merge-design.md`).
- **Q2.** Should §7 handle holed faces? Decide between leaving them untouched (current design) and an exact hole bridge
  before `EarClipX`, because a plate with a through hole cut by a mesh boolean stays inexact until then.
- **Q3.** Should the branch refusal of §3.2 ("Remaining refusals") be lifted with a planar-arrangement cutter? Decide
  when P2 or the acceptance run (§11.4) finds a real case that hits it, because the cutter is a separate, larger change
  to `boolean_cut.go`.

## 16. Seats in an Intersect

A bolt head or nut that rests flush on a bored pocket floor meets the floor in a plane, but neither face is exact
(§3.1): the floor's rim round the bore is chorded, and so is the bearing face's rim round its own hole or chamfer.
§3.1 then refuses the pair, and the rim edges that touch the other face's plane reach the held-mesh gates. Hardware
interference checks run `Intersect` on exactly these pairs. This section admits them for `Intersect` only.

Code: `internal/meshbool/seat.go`; callers in `boolean_pair_cuts.go`, `tangency_gate.go` and
`internal/booleaneval/eval.go` (an unshifted `Intersect` with no replay or fixed operand calls `SetSeats`).

### 16.1 Carrier-exact facets and seat pairs

A facet is **carrier-exact** when its true piece lies in the facet's own plane, whatever its outline: its slab bound is
zero (a retained plane whose tag is the facet's plane, `SetChargedSlabBounds`), or its face is an analytic `Plane` of an
unplaced body with no retained tag, no stated departure and zero displacement, whose plane slab (`planeSlab`) at the
facet is zero, or §17 reads the face's exact true plane through its corners. A placed analytic body denotes its record
carried through the placement read as exact rationals, which its float tag only approximates, so the analytic reading
applies to an unplaced body only (§17.2).

A wall's tag may be a rounded plane: a wall drawn at 7 mm on a frame at `x = 0.1` is held at `x = 7.1`, a rounding step
inside its true place. Read as exact, it would make `Intersect` answer `BooleanEmpty` for solids that overlap by that
step. An earlier Boolean keeps the tag, and neither its slab nor its normal bound tells the rounding. So a facet whose
bound is not zero must also lie in a plane the face is proven to have (`onProvenPlane`): the plane `Face.TruePlane`
states exactly, or, where a face states none, the one its level revolve record (§17.1) or its `CapRecord` denotes.

A **seat pair** is two coplanar facets, one of each operand, both carrier-exact and facing opposite ways
(`proof.XdotSign` of their normals is negative). §3's pass admits a seat pair as it admits an exact pair.

**Claim S1.** In an `Intersect`, the cover table's answer for a seat pair is right even though the outlines are chorded.

Both true pieces lie in the common plane `P`, one operand's material on each side near them. Opposite-facing pairs
drop both copies (§3.3's table), and so does every point of either outline's neighbourhood that the pass may misplace
by a chord: near `P` the operands lie on opposite sides, so no point near the outlines is inside both. The `Intersect`
result has no surface there whatever the outlines are. In a `Union` or `Cut` the kept copy's outline is the result's
boundary, so a chorded outline would make the result's face wrong; seats are not read there.

### 16.2 Walls that leave a seat plane

A **wall** `W` is a face beside a carrier-exact face `F` of its own operand, or all the faces of one operand that share
one `Cylinder` or `Cone` tag (the two arcs of a drawn bore). Its **rim** is the set of edges it shares with `F`.
`W` earns a seat on `F`'s plane `P`, and its rim edges are marked, when:

1. every corner of `F` lies in `P` exactly and every facet of `F` is carrier-exact;
2. every facet of `W` has a vertex off the rim, and every such vertex lies strictly on `F`'s material side of `P`
   (`proof.OrientSign` negative);
3. either every facet of `W` is exact (§3.1), or all of the following hold:
   - the rim edges form closed loops;
   - every ruling of `W`'s true surface meets `P` at a sine above `seatSinMin = 10⁻³` (below);
   - every vertex off the rim lies farther from `P` than `W`'s largest facet bound plus 64 ulps of the coordinate scale;
4. or `W` is in a ring of flat held walls (below), whose rims need not close.

**Claim S2.** Then `W`'s true piece lies on `F`'s material side of `P` and meets `P` only along the rim.

- *Exact wall.* `W` is its facets. Each facet is the convex hull of its corners, which lie in `P` (rim) or strictly
  below it, and no facet has all three on the rim, so every point lies below `P` except on rim edges.
- *Held wall.* Let `C` be the curve where `W`'s true surface meets `P`. Every ruling meets `P` transversally, so it
  crosses `P` once, and `C` is one closed curve on a cylinder (or on the cone's nappe). The true rim lies in `P`,
  since it is the boundary `W` shares with `F`, whose true piece lies in `P`. The held rim is closed, so the true rim
  is a closed curve inside `C`, which is all of `C`. `W`'s true interior is connected and misses `C`, which is its
  boundary, so it lies on one side of `P`. A vertex off the rim lies below `P` by more than its facet's bound, so the
  true point near it is below `P` too, and the whole true interior is.

An open rim fails this argument. A side edge where the true face meets another wall may rise above `P` by less than
the facet bound and still round to held vertices below it. Flat walls are read another way.

**Flat held walls** (`flatRing`, `internal/meshbool/seat_flat_wall.go`). Turning a tool about the seat's normal leaves
`P` exact and gives every wall it cuts a bound near `10⁻¹²` mm, on an open rim that ends at two corners. A loft also
holds one flat side as two triangles, and one of them meets `P` at a corner only. The **ring** of such a wall is every
face but `F` that has a corner on `F`, reached from the wall through those corners. Every face of the ring earns the
seat when:

- each face is provably a plane (flush-contact-design.md Assumptions);
- each vertex of the ring is a corner of `F`, so it lies in `P` exactly, or lies on the material side of `P` farther
  than its face's largest facet bound, and no facet has all three vertices on `F`;
- each edge between two faces of the ring that starts at a corner `v` of `F` ends at a vertex `m` off `F`, and for
  every other such edge from a corner `u` of `F` to `m`, `|u − v| > r(v) + r(u)` (`cornerDrops`). Here
  `r(v) = w·(1 + |m − v|/h_m)`, `w` is the larger bound of the edge's two facets and `h_m` is the depth of `m`.

Depths here and in 3 are lower bounds read from the exact normal of the held seat facet (`seatPlane.depthLower`), and
`r` is rounded up. A normal computed in floats can point anywhere for a thin facet, so it proves neither a side, a
distance nor an angle; the angle test in 3 rounds the exact normal instead (`seatPlane.normal`).

**Claim S2 for a ring.** The true piece of every face of the ring lies on `F`'s material side of `P` and meets `P` only
on `F`'s edges and corners.

- *Corners.* A held corner stands for one true corner (End correspondence, flush-contact-design.md §4.2). The true
  corner of a vertex on `F` is on `F`'s true outline, so it lies in `P`.
- *Edges off `F`.* An edge with no end on `F` has both ends deeper than the facet bound, and its true curve lies within
  that bound of it, so the curve is strictly below `P`.
- *Side edges.* Take an edge from `v` on `F` to `m`, between faces `X` and `Y`. If their true planes differ, the true
  edge is one straight segment from the true `v`, in `P`, to the true `m`. The outline of `X` goes on from `m` along
  another edge, on which the true `m` also lies. If that edge has no end on `F`, the true `m` is below `P`. Otherwise it
  comes from another corner `u`. A true `m` not below `P` would lie within `r(v)` of `v` and within `r(u)` of `u`, as in
  the seam radius (flush-contact-design.md §4.3), which the third condition excludes. So the segment is strictly below `P`
  except at its start.
- *Faces.* Join the faces of the ring whose true planes are equal, so that an edge between two of them is inside the
  joined piece and its true position does not matter. No plane is `P`, since each face has a true point below it. Every
  outline edge of a joined piece is a rim edge in `P`, a side edge between two different planes, or an edge off `F`. So
  the outline lies in the closed half-space and meets `P` only on `F`. The piece is flat and not in `P`, so its interior
  is strictly below `P`.

Every face at a rim corner is `F` or in the ring, so the operand lies on `F`'s side there, as S3 needs. ∎

**Transversal rulings.** A face that records the surface its revolve denotes (`topo.Face.Denoted`) is read from that
record (`denotedTransversal`). A revolve cone's tag is a float re-expression with no stated normal bound (its
`NormalBound` is 2, retained-modify-reach §9.5), so the record's rational leaves are its only exact reading. For a
meridian segment from `(z₀, ρ₀)` to `(z₁, ρ₁)` a ruling runs along `d(φ) = Δz·W + Δρ·(cos φ·E₀ + sin φ·E₁)`,
with the axis `W` and basis `E₀`, `E₁` known only inside their intervals. With `N` the exact cross product of the facet's
edges,

    |d·N| ≥ |Δz|·|W·N| − |Δρ|·(|E₀·N| + |E₁·N|),   |d|·|N| ≤ (|Δz|·|W|₁ + |Δρ|·(|E₀|₁ + |E₁|₁))·|N|₁,

each absolute value taken at its least or greatest over the intervals, in exact rationals. The ruling's sine against
`P` is `|d·N| / (|d|·|N|)`; the lower bound over the upper one must exceed `seatSinMin`. A circular meridian (a sphere
or torus) has no rulings and refuses. A face without a record is read from its `Cylinder` or `Cone` tag
(`transversal`), whose unit normal departs from the true one by at most `NormalBound` `d < 2`, an angle of at most
`2·asin(d/2)`; the margin `seatSinMin` dwarfs the float trigonometry's rounding, padded by a relative `10⁻⁹`.

### 16.3 What the seat decides

**Claim S3.** For a carrier-exact face `X` of the other operand lying exactly in `P` and facing opposite `F`, the true
surfaces of `X` and `W` meet only on `W`'s rim, and no point near that contact lies inside both operands.

By S2, `W` lies on `F`'s side of `P` and touches `P` only on its rim; `X` lies in `P` with its operand on the far side.
Near the rim, `W`'s operand lies on `F`'s side (it is bounded there by `F` and `W`) and `X`'s operand on the other.

The pass reads this in three places:

- **Proximity gate.** `RefuseUndecidableProximity` skips the face pair (`seatSkip`): every facet of `X` is
  carrier-exact, lies on the seat plane exactly and faces opposite the seat facet. S3 leaves nothing for a chord to
  hide.
- **Held-mesh gate.** A contact along a marked rim edge, or a single-point contact at a vertex of a marked rim edge
  (`rimPointOnCarrier`), against a carrier-exact facet does not enter the touched lists the chain-depth gate
  (`RefuseCoarseHeldContact`) reads. By S3 the contact lies in `P` and adds no volume. A wall held coarser than the
  pair's chord tolerance then meets the seat without tripping the gate; every other contact of its facets still
  enters the lists.
- **In-plane edges.** An `EdgeCoplanarBounded` rim edge (§3.3) is accepted when the facet across it is admitted as
  coplanar with the facet it lies in: a seat pair. A point contact may be owned by the coplanar pass when both facets
  are exact, or one is carrier-exact and the other carrier-exact or on a marked rim (`seatPoint`).

### 16.4 Rejected variants and tests

`apitest/intersect_seat_test.go` (`TestR1868ab7e8a2d3ce0`) and `internal/meshbool/seat_internal_test.go`
(`TestR106c1e02e63b81cd`):

| Case | Expect | Guards |
|---|---|---|
| a bored block on a bored pocket floor, both orders | `BooleanEmpty` | S1–S3 |
| a bored round nut on the floor, both orders | `BooleanEmpty` | S2 for a held cylinder wall |
| the block sunk 0.05 into the floor | the overlap's volume | seats admit no false empty |
| the block flush with a solid plate's top, same facing | the block less the bore | same-facing pairs are no seat |
| a seated `Union` | `ErrUnsupported` | S1 holds for `Intersect` only; fails red if `SetSeats` runs for every op |
| both bodies turned by 31° | `ErrUnsupported` | planes with a stated departure are not carrier-exact |
| a meridian in the plane, or flatter than `seatSinMin`, or a plane across the axis | refuse | transversality |
| a cover with a post on a plate whose polygonal or lofted hole, or pocket, was turned about the normal (`TestRe6b607a07046dbf3`) | `BooleanEmpty`, `Verify` Sound | S2 for a ring of flat held walls |
| the same cover sunk 10⁻⁶ or 0.05 into the plate | not Sound; the overlap's volume at 0.05 | flat walls admit no false empty |
| a block whose walls break one condition each (`internal/meshbool/seat_flat_wall_internal_test.go`, `TestR3092a72fe42a650c`) | no seat | each condition of the ring |

Kept refusals:

- **Turned or placed planes.** A plane whose tag states a departure, however small (a placed body's planes carry the
  rounding of the moved frame, often 10⁻¹⁵), is not carrier-exact. Its true piece lies only within the departure of
  the held plane, so two such faces may be apart or overlap by that much. Admitting them needs the two true planes
  compared exactly from their records, which this section does not do.
- **Open rims** of held walls outside a ring of flat ones (S2): a curved wall with an open rim, and a flat wall whose ring
  holds a curved face or one that lies in `P`.
- **Shifted operands, replays and fixed operands** read no seats.

## 17. Placed seats

Hardware and parts in an assembly are placed bodies, and a placement rounds their tags: a placed retained plane states
a departure (about 10⁻¹⁵ in the gallery's clamp arm), so §16.1 reads none of its facets as carrier-exact. Yet a turn
about a plane's normal, or any placement whose matrix row along that normal is exact, carries the plane onto its float
image exactly. This section reads a placed face's true plane exactly when the record allows it, and §16 then applies
unchanged.

### 17.1 Faceted records

A faceted payload holds its mesh in its current frame, and its true solid is the earlier one carried through each
placement's delta read as exact rationals (`facetedrecord.Payload.Placed`). Only the float tags survive a placement, so
the claim is recorded when the placement happens.

- **Claim.** `Group.PlacedPlane` (and `topo.Face.PlacedPlane`, copied in `AssembleBody`) names a retained `Plane` tag
  whose point set is exactly the true plane. `placedPlane` sets it when the group's tag before the placement was exact
  (retained, not denoted, no stated departure and zero displacement, or an earlier claim still equal to the tag) and
  `PlaneImageIsTag` proves the moved float tag is, as a point set, the exact image: its normal `U′×V′` is parallel to
  `(B·U)×(B·V)` and its origin lies in the image plane through `B·O + t`, all in exact rationals. The frames may differ;
  only the plane is claimed.
- **Why it holds.** The tag before the placement held the true piece. The true piece after it is that piece's exact
  image, which lies in the exact image plane, and the claim proves that plane equals the moved tag.
- **Voiding.** Every placement that moves the record clears the claim before it proves it again, since a move too
  small to change the tag's floats still moves the true plane. Every other path that moves a tag leaves a claim naming
  the old tag, and a reader (`trueFacePlane`) accepts the claim only while the face's tag equals it. A new record that
  `SourceTag` restates from a face starts without a claim.
- **Denoted revolve planes.** A plane face with a revolve record (`topo.Face.Denoted`) whose meridian segments all run
  at one exact level `z₀` lies in the plane through `O + z₀·W` spanned by `E₀` and `E₁`, all exact point leaves of the
  record (`denotedPlane`). A placement transforms the record exactly (`Revolved.Transformed`), so this holds for a
  placed bolt's bearing face whatever its tag states.

A facet is carrier-exact when its three held corners lie in the face's true plane, decided in exact rationals
(`exactPlane.holds`).

### 17.2 Placed analytic bodies

A body built by an analytic payload denotes its record at the identity placement carried through `Payload.Transform`
read as exact rationals. `placedCarriers` (`internal/booleaneval/placed_seat.go`) rebuilds the record at the identity,
pairs its faces with the placed body's by position (as `placedOperandDepartures` does), reads each paired plane face
whose identity tag states no departure, no displacement and no denoted patch and is proven to be the face's true plane
(`Face.TruePlane`, or `FaceTruePlane` of its record) as an exact plane `P₀`, and maps it exactly: the image passes
through `L·o + t` with normal `cof(L)·n`, the direction of `L⁻ᵀ·n`. The held corners must lie in it exactly. Faceted
payloads use §17.1 instead.

A placed analytic body's float tag is not its true plane. A plate moved by `10⁻³⁰` along its normal keeps every float,
so its held floor and tag are unchanged, but its true floor is `10⁻³⁰` higher: a block resting on the held floor
overlaps it, and reading the tag as exact would make `Intersect` return `BooleanEmpty`. The analytic reading of §16.1
therefore applies to unplaced bodies only, and the moved plate refuses.

### 17.3 Why the hardware-first order passed

Some gallery hardware pairs refuse with the part as the first operand and prove empty with the hardware first. Both
orders refuse on the first attempt. A document's gap tolerance is 0.01 mm unless set otherwise
(`WithGapTolerance`, api-design.md), and the refusal is a touch contact, so `Evaluate` retried with the second operand moved by up to that tolerance
(gap-tolerance-design.md §5.2). `shiftDirections` looks for one direction that opens every contact, read along operand
A's facet normal at each contact. With the hardware first, the contacts carry the bolt's or nut's normals: its bearing
face and chamfer cone all lean the same way along the axis, so moving the part along the axis opens them, and the moved
part proves empty. With the part first, the contacts carry the part's normals, among them the bore wall's radial normals
round its whole rim, which no single translation opens; the retry tries nothing and the refusal stands.

So the hardware-first answers were the gap tolerance's, not an exact proof, and the retry is order-dependent: one
contact reads as openable or not depending on which operand's normal it records. With §17 both orders decide those pairs
on the first attempt. The order dependence of the retry itself is left as it is: it only ever answers within the
document's stated tolerance.

### 17.4 Kept refusals

- **Placements whose image plane holds no float.** A turn whose matrix row along the plane's normal is inexact tilts the
  true plane off every held float. The gallery's adapter and stud pairs share a basis with an off-axis entry of
  `5.55×10⁻¹⁷`, and the raised nut J4 pair a basis vector of length `1 + 2⁻⁵²`. Both operands' true planes may still
  coincide, but no held corner lies in them, so no exact predicate on the held facets decides the contact.

### 17.5 The J2 bolt and swivel

Bolt J2 refuses against the swivel in both orders on the chain-depth gate without the point rule below. The swivel's J2 hole
is cut while the operands are swivel-sized, so its wall is held to about 0.0105 mm, while the bolt and swivel pair's
chord tolerance is 0.0019 mm. The wall earns a seat on the pocket floor (§16.2), but its long facets fan from the rim,
and many touch the bolt's bearing face only at one rim vertex. Those single-point contacts carried no rim edge, so they
entered the touched lists and the gate refused the coarse wall. A point at a rim vertex is a rim contact by S3, so
`rimPointOnCarrier` leaves it out (§16.3), and the pair proves empty in both orders. `TestR528db1b63150f948` covers
the predicate, including a point off the rim, a carrier that is not exact and a segment contact, which it rejects.

### 17.6 Tests

| Test | Case | Expect |
|---|---|---|
| `TestR88b57830f482e68c` | a round nut and the plate, analytic, turned about the bore's axis by 70° and 25°, both orders | `BooleanEmpty` (fails red without `placedCarriers`) |
| `TestR88b57830f482e68c` | the same bodies built on the mesh path (faceted records) | `BooleanEmpty` (fails red without `placedPlane`) |
| `TestR88b57830f482e68c` | the plate moved `10⁻³⁰` along its normal, both orders | `ErrUnsupported` |
| `TestR88b57830f482e68c` | both turned 31° about a horizontal axis | `ErrUnsupported` |
| `TestR5b3329870e07c892` | a post on a wall held at a rounded sum, fresh, moved, cut before, and cut then moved | `ErrUnsupported` where they overlap by the rounding, `BooleanEmpty` where they touch or miss by it (the history certificate) |
| `TestR6a8e59309670a5c8` | a turn about the normal, twice | a claim |
| `TestR6a8e59309670a5c8` | a tilting turn, a sub-resolution move, a stated departure, a stale claim, a displacement, an unretained tag | no claim |
| `TestR73e492d6585ddcc5` | a proved claim, a level revolve record | a plane |
| `TestR73e492d6585ddcc5` | a stale claim, a climbing meridian | none |
| `TestR286939f278e30319` | the cofactor image against three mapped points | exact |

## 18. Flush planes that agree only within a bound

After §17 the gallery's clamp arm still refused some seats with the part first: the adapter nut and the adapter, and the
hardware of the tilted poses (pan, shoulder-max, elbow-min, and the raised nut J4 and knob J4). This section records why
no exact rule admits them, and what decides them instead.

### 18.1 What the true planes are

- **Translation sums.** The adapter nut is placed at the float sum `t = I + 4.7`, which rounds to
  `110.68069729522874`, while the adapter's pocket floor is its local plane `z = 4.7` carried by `I`, the exact sum
  `I + 4.7`. The float sum is `2.66×10⁻¹⁵` above the exact one. Both held faces are exactly at the float value, so the
  held facets coincide; the nut's true bottom is its held one, and the adapter's true floor lies `2.66×10⁻¹⁵` below its
  held floor, into the adapter. The true bodies stand apart by that gap, so the empty answer is true.
- **Tilted poses.** A 40° turn has no exact matrix. Each body's true plane is the exact image of its local plane under
  its own float matrix read as exact rationals, and two bodies whose matrices differ in a last place have true planes
  that cross at an angle near `10⁻¹⁶`. Across a face several millimetres wide they then overlap on one side of the
  crossing line by up to about `10⁻¹⁵` mm: the exact Intersect is a sliver, not empty.

### 18.2 Why a bounded rule is not the route

A rule that admits planes agreeing within a bound `ε` answers "empty" where the true bodies may overlap by `ε`, as the
tilted poses do. That is a tolerance answer, not an exact one, and decad already has one with a stated reach: the gap
tolerance's shifted retry (gap-tolerance-design.md §5.2), 0.01 mm unless set otherwise, whose empty results Verify
reads as shifted (`AppliedShift`). Its hardware-first answers were already empty for every one of these pairs (§17.3);
only its order dependence and one decline kept the part-first order refused. Fixing those costs two small changes and
no new proof, against a new bounded-coplanarity rule that the mesh pass would also have to follow when it cuts facets
that are not exactly coplanar. So the route taken is the retry:

- **Contact direction** (gap-tolerance §5.2 item 8). In an Intersect, a contact between a curved face of the first
  operand and a flat face of the second reads along the flat face's normal. A part's bore wall fanned its normals round
  the rim, and no move opened them all.
- **Swapped retry** (gap-tolerance §5.2 item 9). A second operand whose held mesh folds under any move declines every
  shift. The adapter nut is one: its slivers flip under rounding. An Intersect the retry still refuses is retried with
  the operands swapped, and only an empty result is taken.

The translation-sum case could be proved exactly: a placement could record the true plane's exact offset from the held
one, and §16's seat would admit a pair whose offsets each recede into their own body. It is not built, because the
retry decides the pair and the exact proof would serve only the translation-only placements.

### 18.3 Kept refusal

The J2 bolt and the swivel refuse in both orders when the arm pans. The pan turns the swivel about the vertical axis,
so its pocket floor's true plane holds no float and its bore wall earns no seat (§17.4). The wall's rim contacts then
reach the chain-depth gate, and the wall is held to 0.0105 mm, coarser than the pair's 0.0019 mm chord tolerance. The
gap tolerance's retry cannot help: a move clears a coarse facet only past the facet's own bound, and 0.0105 mm is beyond
the 0.01 mm reach. Holding the swivel's bore finer where it is built would decide it.

### 18.4 Tests

| Test | Case | Expect |
|---|---|---|
| `TestR830eb774b564858e` | a bored block and a round nut on the floor, both turned 31° about a horizontal axis, both orders | `BooleanEmpty` (fails red without §5.2 item 8, and for the block without item 9) |
| `TestR830eb774b564858e` | the turned block sunk 0.05, deeper than the reach, both orders | its overlap's volume |

`TestR1868ab7e8a2d3ce0` and `TestR88b57830f482e68c` run in an `ExactOnly` document, so they keep testing the exact
path alone.

## 19. Separated cap pairs

Two bodies that meet across one planar cap each, such as a lofted frustum and a revolved cone on one circle or a boss
standing on a plate, lie on opposite sides of the caps' plane. Their caps' outlines are chorded, so §3.1 reads the caps
inexact, and flush admission (`agent-docs/flush-contact-design.md` §4.4) refuses them wherever one outline comes within
its reach of the other, as two chordings of one circle do all round it. Without this section the proximity gate then
refuses the walls that leave the rims: a chorded loft wall facet comes within the summed face bounds of the other
body's cap and wall and proves no crossing deeper than that. The shifted retry cannot open those contacts for an
oblique frustum: its wall normals round the rim run from +0.9 to about −0.6 along the axis, so no one translation within
the reach clears them all. This section decides such a pair on the unshifted attempt, with no shift.

Code: `internal/meshbool/separated_caps.go`, `internal/flushface/deep.go`, `internal/booleaneval/cap_sides.go`; the
callers in `internal/booleaneval/eval.go`, `internal/meshbool/flush_faces.go`, `boolean_pair_cuts.go` and
`boolean_mesh.go`.

### 19.1 The rule

Operands A and B form a **separated cap pair** on an exact plane P when all hold:

1. A states a cap side (§19.2) whose face X lies in P, and B one whose face Y lies in P with the opposite outward
   normal. So A lies in one closed half-space of P and meets P only in the closure of X, and B in the other one and Y.
2. Every held corner of X and of Y lies in P exactly, and the first facet of each faces out of its own operand.
3. Every held vertex of A lies in A's closed half-space, no facet of A outside X lies in P, and a facet of A outside X
   that touches P does so at an edge or a vertex of X's facets. The same holds for B and Y.
4. Some point of P lies inside both held faces, farther from each held outline than that face's outline reach (§19.4).

All signs are exact rationals over held floats and recorded leaves. `SeparatedOperands` looks for such a pair among the
two operands' cap sides; `separatedPair` decides one face pair, memoised.

### 19.2 Cap sides

A `meshbool.CapSide` is a payload's claim: its true solid lies in the closed half-space `{x : N·(x − O) ≤ 0}`, the
true face `Face` lies in the plane `N·(x − O) = 0`, and the solid meets that plane only in the closure of `Face`.
`booleaneval.capSides` reads three payloads and the sides a mesh `Union` recorded on its result (§20.1); every other
payload states none.

| Payload | Read when | Why the claim holds |
|---|---|---|
| straight prism (`prismrecord.Payload`) | not a sheet; exactly two `CapRecord` faces whose record planes (`capRecordPlane`) are exact, parallel and distinct (`SlabCapSides`) | the walls run along the frame normal from one cap level to the other |
| plain loft (`loftrecord.Payload`) | not a sheet; no fillet connector, bore, construction or join displacement, or join gap; the same two caps | the walls are ruled between the two sections, and a segment from one of two parallel planes to the other lies between them and meets each only at its end |
| revolve (`revolveplan.Payload`) | not a sheet; no whole-section displacement (`SectionWhole` with a nonzero `SectionDelta`); every face but a partial sweep's end cap records straight meridian segments on one exact axis frame (`RevolveCapSides`) | see below |

A revolve record places meridian point `(z, ρ)` at `O + B₀·ρ·cos φ + B₁·ρ·sin φ + B₂·z`. With `n = B₀ × B₁`,
`n·(x − O − z₀·B₂) = (n·B₂)·(z − z₀)`, so the solid lies between the planes of its lowest and highest meridian levels,
which straight segments reach at their ends. A face C gives a side at level L only when it is the only face whose ends
are all exact points at L, and every other meridian end either is one of C's ends or lies strictly on one side of L;
otherwise the solid meets the plane in a circle beside the cap. Arcs reach their extreme levels between their ends, so
a meridian with an arc gives no side.

A trimmed revolve, such as a coaxial revolve `Union` result, records its cut ends at float parameters and charges each
cut end in its section displacement. `revolveplan.Payload.TrimEndCharge` bounds how far a cut end moves along the axis:
the sum of its two plane-local trim charges, since the axis direction is a unit vector. Every end that is not one of
C's ends is read with its enclosure widened by that charge. C's own ends stay in the plane of L on the true solid,
because C's recorded segment runs along L and a trim moves an end only along its own segment. So the true meridian has
every end on one side of L or on C, and the claim holds for the true solid as for the recorded one. A whole-section
displacement moves every end, including C's, and gives no side.

This reading holds only when cut rounding is the whole displacement. A `Union` that rebuilds an input's certified
partial line from walked endpoints, re-expresses an operand or displaces a crossing charges that movement into the same
`SectionDelta`, and it reaches ends the trim charges leave at zero, C's own among them. The producer therefore sets
`SectionCutsOnly` only when none of those charges is present, and `TrimEndCharge` refuses any other displaced section,
which then gives no side.

A ring about the axis (§29.5) results in a meridian with arcs, so it sets `revolveplan.Payload.ArcCapSides`. A circular
segment then reaches `ρ` of its centre's level plus or minus its radius. Those two levels are read as inexact ends, so
an arc is never a face C, and a face gives a side only where the whole circle stays strictly on one side of it.

#### Supporting prism wall

When proximity classification records a held facet contact, the unshifted Union attempt also pairs a recorded cap
with a supporting planar wall of an undisplaced straight prism. Project the cap's outward plane equation into the
prism's section using the exact recorded affine map.
Reverse the equation for the prism, and require its sweep direction to lie in the plane. The section must have one
outer loop of whole line and circular arc segments. Exactly one line lies on the projected plane. Its two adjoining
lines meet it at identical recorded endpoints and leave toward the interior. Every other line endpoint is strictly
inside, apart from those two shared endpoints. Consecutive lines meet exactly, and each arc's entire circular carrier
lies strictly inside. Any closing chord at an arc junction also lies inside by convexity.

Thus the entire section lies in the closed half-plane and meets its boundary along that single line. Sweeping parallel
to the plane gives a solid in the closed half-space that meets the plane only in the wall built from the line. The
prism's face construction token binds the wall to that line. This supplies the same claim as a cap side. The held-mesh
and deep-overlap checks in §19.1 still apply, including when a cap's outline has holes or crosses the wall outline.

#### Opposed swept walls

After proximity finds held contact, an unshifted Union can read two swept walls on opposite sides of a common
supporting plane when one operand is a straight prism and the other is a straight prism or a complete-cap-loop
chamfer of one. Construct candidate planes
from whole recorded lines and their sweep direction. In each section, check the signs of line endpoints, arc
endpoints and any minimizing circle direction inside the recorded arc span. A circle hole must clear the plane.
Boundary can reach the plane at supporting lines and at endpoints of those lines. The exact recorded sweep leaves
the signed distance to the plane constant. A complete inward chamfer denotes an erosion at every positive setback,
so the chamfer is contained in its original prism and only the remaining straight walls contribute planar area
on its support plane (modify design §8.3). The source wall role names the actual retained wall in that payload.

A body can meet its supporting plane in several separate walls. For a candidate contact, every other wall on that
plane must clear a box enclosing the opposite operand's true and held solids, with a proven face reach. The held
half-space and rim checks read all of the supporting walls. The candidate pair still needs a deep common point,
and the clipping, boundary bounds and manifold audit still apply. A grazing pair with no deep common point or
with another wall within its reach declines this route.

Two coplanar facets that leave a certified separation plane in opposite directions can share only a seam.
The clipping pass admits this zero-area contact and charges the separation reach at its cut endpoints.

### 19.3 What the pair decides

**Claim P1.** Under §19.1 items 1 and 4, the true solids meet exactly in `cl(X) ∩ cl(Y)`, and that region holds a disc
of positive radius.

A lies in its closed half-space and B in the other, whose intersection is P, so `A ∩ B ⊆ (A ∩ P) ∩ (B ∩ P)`, which is
`cl(X) ∩ cl(Y)` by item 1. Neither interior reaches P, so the interiors are disjoint. §19.4 gives the disc.

The pair is read in three places:

- **Proximity gate.** `booleaneval.evaluate` skips `RefuseUndecidableProximity` for the attempt. The gate asks whether
  two true surfaces touch or cross where only the chords could tell. By P1 they never cross and touch over the caps'
  common region, which has interior, so no answer depends on where a chord falls. Item 3 puts the held meshes in the
  same half-spaces, so every held contact lies in P, and the mesh pass classifies it exactly or refuses.
- **Coplanar pass.** `flushPair` answers true for the facets of X and Y, so §3.2 admits their coplanar pairs and §3.4's
  table keeps or drops each region. The table is the point-set definition of each operation for the held operands,
  exact or not; §19.5 charges how far the held result lies from the true one.
- **Occupancy.** The attempt tracks no occupancy record (`composeOccupancy` would re-run the gate it skipped).

### 19.4 Overlap with a margin

`flushface.Deep` accepts a point p of P for face F with reach `D(F)`, the largest outline vertex radius `ρ` of
`agent-docs/flush-contact-design.md` §4.3, when p's squared distance from every held outline edge exceeds `D(F)²` and a
ray from p crosses the outline an odd number of times. Both read the plane that drops the normal's largest axis, which
shortens no distance, in exact rationals; a float distance below the margin rejects first. The candidates are the mean
of each face's outline corners, their midpoint, and up to 64 facet centroids of each face.

**Claim P2.** Such a p lies inside the true face, together with the disc of radius `d − D(F)` about it, `d` its
distance from the held outline.

By the end correspondence of `agent-docs/flush-contact-design.md` §4.2, every held outline vertex lies within its `ρ` of
its true point, and the true outline arc between two such points lies within the larger radius of the chord. Each
chord, its arc and the two short segments to the true points lie in the capsule of radius `D(F)` about the chord, a
convex set, so the held and the true outline are homotopic inside the union of those capsules. p lies outside that
union, so both outlines wind about p the same number of times, and p lies inside the held face.

A tangent contact, two caps that touch at a point or along an edge or overlap by less than their reaches, has no such
point. Such a pair keeps the gate's refusal and the retry, as before this section.

### 19.5 Bounds of the result

Let R be the true `Union`. A held point x of P that a face of the pair keeps lies within `max(D(X), D(Y))` of R's
boundary:

- x in X but not in Y, both true: x is on R's boundary.
- x outside true X: x lies between a held chord of X and its arc, within `D(X)` of the true outline of X, whose points
  are on R's boundary or are limits of points of P that are.
- x inside true Y but outside held Y: likewise within `D(Y)` of the true outline of Y.

So a kept point needs the reach only inside the strip of half-width `max(D(X), D(Y))` about the two held outlines
(`separatedBand`). The pass records each admitted facet's band (`addBand`); the side pass lifts the corners of a kept
piece near the band to `reach = D(X) + D(Y)`, at the corners near it, or at all three when only the piece's interior
comes near (`separatedBand.raise`). The piece's facet bound is its largest corner bound, so every point of it is
charged, while a corner far from both outlines keeps its own bound for the facets that share it. A contact segment
whose ends both lie in P is a touch of the two outlines, not a crossing, so its rim bound is the reach, not the slab
tube `(δA + δB)/sin θ` of `agent-docs/faceted-vertex-bounds-design.md` §3.2, which reads the walls as crossing where
they only meet in P. The slider's frustum and cone junction holds about 0.0059 mm instead of 0.015 to 0.020 mm, below
the next `Union`'s chord tolerance.

### 19.6 Edges and points in the plane

With the pair found, `pairCuts` accepts an edge graze whose two edges lie in P (`separatedEdge`, `acceptSeparated`) and
owns a point contact in P (`separatedPoint`). Every facet off P lies strictly on its own operand's side except its
boundary, so a probe inside it is outside the other operand, and exact parity classifies it without the graze's side
test. The manifold audit (§5) still refuses a result that meets itself along an edge or at a point.

### 19.7 The retry

Cap sides reach only the unshifted live attempt: `AttachCapSides` runs beside `AttachFlushFaces`, which no shifted,
grown, fixed-tool or replayed attempt calls, and `SeparatedOperands` runs only on that attempt. `separatedEdge` and
`separatedPoint` read only the plane that call found. Each claim is about the operands as given.

A moved operand no longer lies in its half-space: a `Union` sinks B into A by up to the reach. The retry's attempts
carry no cap side, so the gate, the coplanar admission, the in-plane rules and the rim bounds run on them exactly as
without this section, and no moved operand is judged by a separation it lost. When the certified attempt succeeds, no
retry runs and the result states `A∘B`, with no `CodeGapShiftApplied`. When it refuses for another reason (§19.8), the
retry runs from that refusal as it did before, under the full gate.

### 19.8 Kept refusals

| Case | Why |
|---|---|
| Caps that touch, or overlap by less than their reaches | no deep point (§19.4) |
| A revolve with an arc, a whole-section displacement or a displacement beyond cut rounding, or a trimmed end within its charge of the cap plane; a filleted, bored or joined loft; a sheet | no cap side (§19.2) |
| A mesh `Boolean` result | no cap side of its own, unless its `Union` carried one (§20.1) or it reads a local side (§20.2) |
| A placed body whose cap plane holds no held corner exactly | §19.1 item 2 |
| A meridian or held wall that touches the plane beside the cap | §19.2, §19.1 item 3 |
| An extruded circle and a revolve of the same radius | near-coincident chords (below) |
| The bounded replay | it attaches no flush faces (flush-contact §2), so it refuses the inexact caps as before |

An extruded circle and a revolve of the same radius chord the circle at the same angles, but their vertices differ by
an ulp. The coplanar pass then leaves slivers narrower than the float grid between each pair of near-coincident chords,
and the stitch's rounding can fold them. The Union succeeds, and `Verify` reports the fold (`HeldFoldError`,
`agent-docs/evaluator-design.md` §9).

### 19.9 Tests

Root tests in `union_shared_cap_test.go`. Each `TestUnionSharedCap*` test that succeeds asserts one lump, no
`CodeGapShiftApplied`, a volume equal to the operands' sum within the three bounds, and a box spanning both operands'.

| Test | Case | Expect |
|---|---|---|
| `TestR96c570a4a487f784` | Ø4 base 1.9 off the axis at 235°, lofted to a 0.9922 circle 1.25 above on the axis; a cone on it | `Union` builds; `Intersect` empty; `Cut` keeps the frustum (red: gate refuses) |
| `TestRe924421eab255deb` | a lofted cylinder of radius 1 and a cone on its cap, `ExactOnly` | `Union` builds (fails red: the gate refuses) |
| `TestR9243f74579e1250e` | a cone whose cap overlaps a frustum's top over a lens, `ExactOnly` | `Union` builds (fails red: the gate refuses) |
| `TestR5648535f2f0f309f` | an extruded boss standing inside a plate's top, default and `ExactOnly` | `Union` builds with no shift (fails red: the retry shifts, `ExactOnly` refuses) |
| `TestR33969712e7cdbcf1` | a cone whose cap touches a frustum's top at one point, `ExactOnly` | `BooleanUnsupportedContact` (passes before; fails red when §19.4 accepts every pair) |
| `TestR17cedd5625b7e6f1` | a cone, and a revolve whose meridian returns to its lowest level at radius 1 | two sides, then only the top side |
| `TestR1cbd4e4bee357a1b` | a coaxial revolve `Union` cut at parameters 1/3 and 1/5 standing on a plate, `ExactOnly`, both operand orders | `Union` builds with no shift (fails red: no cap side, `ExactOnly` refuses) |
| `TestR583496c3e329e383` | a coaxial revolve `Union` that rebuilds a source's certified partial lines, standing on a plate, `ExactOnly` | `TrimEndCharge` refuses and the plate `Union` refuses (fails red: the walk charge goes uncharged and the cap takes a side) |

`internal/meshbool` unit tests `TestR00e3ca86a7dbfa69` and `TestR6306107c8141672c` read
hand-built revolve records: an enclosed vertex 1e-15 to 3e-15 above the bottom cap keeps that side up to its clearance
and loses it under a 2e-15 charge, and a face with an enclosed end is no cap.

## 20. Separated caps on mesh Boolean results

§19 reads cap sides from three analytic payloads only, so a separated pair whose operand is itself a mesh Boolean
result reaches the proximity gate. A slider tongue cut to length by a box (a mesh `Cut` result) and a drive boss lofted
on its end face with a cone on top (a mesh `Union` result) meet that way: the boss's base is the tongue's end region and
their walls continue each other's along the shared rim. The gate refuses the rim contacts, and the shifted retry cannot
open the walls that continue each other. This section gives such operands sides of their own.

Code: `internal/booleaneval/cap_sides.go` (§20.1), `internal/meshbool/local_cap_side.go` (§20.2), `SeparatedOperands`
in `internal/meshbool/separated_caps.go`, `facetedrecord.Payload.CapSides`.

### 20.1 Sides a Union carries

An unshifted live mesh `Union` of A and B with no replay and no fixed operand carries a cap side `s` of A, on plane `P`
with face `X`, to its result when B states a side `t` whose normal is a positive multiple of `s`'s and whose plane lies
strictly inside `s`'s half-space: `N_s·(O_t − O_s) < 0`. The same holds with A and B swapped.

**Claim U.** The true result `R = A ∪ B` lies in `s`'s closed half-space and meets `P` only in the closure of `X`'s
true patch, which is `R`'s face there.

B lies in `t`'s half-space, which lies in the open half-space of `s`, so B misses `P`, and `R ∩ P = A ∩ P = cl(X)`.
Every point of `X` lies outside B, so `X` stays on `R`'s boundary.

The result records the side against `X`'s source group (`facetedrecord.CapSideRecord`), bound to its held mesh with an
`occupancy.Binding` (`CapSideRecords`). Scaling clears it, and every other rewrite but the two below allocates new held
arrays, so a copied record is never read. `booleaneval.capSides` reads a record only when every facet of the group
lies in one face of the result, which becomes the side's face; a later Boolean carries it again.

**A Cut keeps a target side its tool passes through.** An unshifted live mesh `Cut` `A − B` with no replay and no fixed
operand carries a global side `s` of A, on plane `P` with face `X`, when the result still holds `X`'s group and B is a
through tool of `X`:

- B is a straight prism with no section displacement or blend rounding;
- B's sweep and both cap normals are exactly parallel to `s`'s normal, with one cap strictly on each side of `P`;
- the box of B's held vertices, widened to hold its true solid, lies strictly inside `X`, deeper than `X`'s outline
  reach, read in projection (`meshbool.ToolWithinFace`, §19.4 Claim P2);
- the result's face borders a face of B, the outline the tool left. A face the `Cut` did not change shows no
  footprint of the tool, so it carries nothing.

The record claims no `KeptOutline`, since the outline is new. The read follows a finished `Cut`, so it runs under its
own step cap, and running out carries no side.

**Claim T.** `R = A − B` lies in A, so R lies in `s`'s closed half-space, and `R ∩ P ⊆ A ∩ P = cl(X)`. Near `P`, B is
its section `S` swept along the normal, and `S` lies strictly inside `X`. A point of `P` inside `S` has a neighbourhood
in B, so the regularized R misses it. Every other point of `cl(X)` is a limit of points of `X` outside `S`. So
`R ∩ P = cl(X ∖ S)`, the closure of R's face in `P`.

Any other `Cut` drops the side: a tool that ends in the plane, is tilted to it or reaches `X`'s outline can leave R
touching `P` along a line away from that face, within the held rounding.

**A placement moves a side.** A float placement `x ↦ Bx + t` of a faceted body, read as exact numbers, maps each global
side `(O, N)` to `(BO + t, sign(det B)·cof(B)·N)`. The map is affine and invertible, so it takes the closed half-space
to that half-space and the face to the moved face. It carries `KeptOutline`: each vertex keeps standing for the image of
its true point, within a bound no smaller. An exact rotation copy, a bounded replay, a scale, a placement whose mesh
is rebuilt, and every local side (§20.2), whose regions are boxes of the unplaced operands, drop the record. The pair
is still read by §19.1: a turn that rounds a held corner of the face off the moved plane declines it (item 2).

**Kept outline.** A faceted face's outline corners read with the weak radius of `agent-docs/flush-contact-design.md`
§4.3, `√3·(w₁ + w₂)/sin φ`. A lofted cap's outline borders one ruled wall facet per chord, and consecutive chords meet
at nearly straight angles, so that reading gives the boss's base above 1.6 mm, which the band of §19.5 then charges to
every kept piece near the outlines. A record sets `KeptOutline` when the result group holds exactly the operand face's
facets, compared by their exact corners, every corner's bound in the result is no smaller than in the operand, and the
operand read its outline with radius `β` (an analytic payload, or a face that already kept its outline). Each outline
vertex then stands for the same true point within its own bound, as it did in the operand, so `readOutline` gives it
`ρ = β`. The boss's base then reads 0.0056 mm.

### 20.2 Local sides

A mesh `Cut` result states no side, and the tongue need not lie below its end plane everywhere: the end cutter leaves
the tongue's root rounds standing past it, far from the boss. When no pair of payload sides is separated,
`SeparatedOperands` pairs each payload side `t` of one operand B with a **local side** of the other operand A: plane
`P` of `t`, outward normal `−N_t`, and region `K`, the box of B's held vertices widened by the largest bound any face of
B states, padded by a relative `10⁻⁹` and 64 ulps of the coordinate scale. B's true solid lies inside its boundary's
box, so it lies in `K`.

A face `X` of A is the side's face when its held corners lie in `P`, its first facet faces `−N_t`, every facet is
carrier-exact (§16.1) and `X`'s true piece is proven to lie in its held plane (`inTruePlane`, flush-contact §4.12), or
§20.4 admits it.
The side holds when every other face F of A whose held facets come within F's bound of `K` (its gate bound or largest facet bound, padded by a relative `10⁻⁹`) passes one of:

- **Clear below.** Every held vertex of F lies inside the half-space farther from `P` than that bound, exactly. F's true
  patch, within the bound of its facets, lies in the open half-space.
- **Leaving wall.** F carries a retained `Plane` or `Cylinder` tag with no `TagDeparture`, denoted patch,
  `AxialDelta`, `ExtentDelta`, view charge or flat patch, so its true patch lies on the tag
  (`agent-docs/faceted-source-retention-design.md` Claim R). The tag crosses `P`: a cylinder's axis is not parallel to
  `P`, a plane is not parallel to it. Every held vertex lies in the closed half-space, and every edge of F is shared
  with `X`, with a face that is clear below, or with another such tag along a seam. A seam needs a direction `d` with
  `d·N_t ≠ 0` along which both tags are invariant: two planes' crossing direction, a cylinder's axis held by the plane,
  or the axis of two parallel cylinders that are not one surface. One end vertex of the seam lies on `X`'s loops and the
  other end, or both, lies below `P` farther than its vertex bound.

**Claim L.** Then A's true solid has no point inside `K` strictly beyond `P`.

- A leaving wall's true seam is a connected piece of the two tags' intersection (faceted-source-retention Claim E),
  which is a union of lines along `d`, so the seam is the segment between its true end vertices. One lies in `P` (on
  `X`'s boundary) or below it, the other below it, so the seam lies in the closed half-space. Edges shared with `X` lie
  in `P`, and edges shared with a face clear below lie in the open half-space.
- F's true patch is a compact piece of its tag whose boundary lies in the closed half-space. The tag's part strictly
  beyond `P` is connected and unbounded, since every ruling crosses `P`. F meets that part in a set that is closed in it,
  and open in it because no boundary point of F lies there, so F misses it.
- Every true face of A that reaches `K` is `X`, clear below or a leaving wall, so A's true boundary misses the open
  convex set of points of `K` beyond `P`. The point just beyond `X` above §19.4's deep point lies outside A, since `X`
  faces out of A there, so the whole set lies outside A.

So `A ∩ B` lies in `P`, and `A ∩ P ∩ K` lies in `cl(X)`: a point of A in `P` inside `K` lies on A's boundary, the
walls meet `P` only along their edges with `X` (an interior point of a crossing tag would have neighbours beyond `P`),
and the other faces miss `P`. Claim P1 of §19.3 then holds for the pair, and §19.3–§19.6 apply unchanged. The held checks
of §19.1 item 3 read only the facets whose boxes meet `K` (`CapSide.Region`): a facet outside `K` meets no facet of B.

A local side joins A's sides only when the pair it forms is separated; `SeparatedOperands` then clears the separated
verdicts read before it joined.

### 20.3 Kept refusals

| Case | Why |
|---|---|
| A face of A near `K` that crosses `P`, such as a post standing beside the boss | the held check of §19.1 item 3, and no claim of §20.2 |
| A curved wall near `K` other than a retained cylinder, a wall whose tag departs or carries a charge, or a cylinder whose axis lies along `P` | no leaving wall |
| Two operands that both state only local sides | §20.2 needs one payload side for `K` |
| A carried side of a shifted, replayed or fixed-tool `Union` or `Cut` | §20.1 reads the unshifted live attempt only |
| A moved body whose turn takes a held corner of the side's face off the moved plane | §19.1 item 2 |
| A tangent or shallow cap overlap | no deep point (§19.4) |

A local side reads A's own outline with §4.3's corner radius of `agent-docs/flush-contact-design.md`. Without its
seam radius the cut prism's top reads its tangent corners at about 0.07 mm, which the band charges to every kept piece
near the outlines; with it, `TestR37272f94e3571e08`'s result holds a 0.011 mm boundary bound.

### 20.4 A cap sunk in a rounded wall

A wall drawn at `0.1 + 7` is held at the rounded sum, and its true plane `P'` lies a rounding step past the held plane
`P`. A cap drawn at the rounded sum lies on `P` exactly, so the true solids overlap by that step. The wall face `X` fails
§20.2's `inTruePlane`. For a `Union`, `sunkFace` admits it as the side's face all the same when each of these holds:

- `X`'s corners are carriers, and it states its exact plane `P'` (`topo.DrawnPlane`,
  `agent-docs/faceted-source-retention-design.md` §3.7). `P'` is parallel to `P` and lies strictly past it, inside B's
  half-space, by at most `ε`, a float rounded up.
- Every facet of `X` states a bound of at least `ε`, so the result's wall covers `P'`.
- B is a straight prism (`Face.PrismConstruction`) with the cap `Y` on `P`, and its other cap lies strictly past `P'`: every
  held corner of that cap by more than the cap's bound (`farCapBelow`). A prism that ends between `P` and `P'` lies wholly
  inside A, so `B'` is empty, while the held Union would keep the prism's other cap at a bound that does not cover it.
- No other face of A comes near `Y`: each facet's box keeps clear of the box of `Y`'s held facets by more than both bounds
  and `4ε`.

**Claim S.** Then A holds every point of B between `P` and `P'`. Such a point lies in `Y`'s true outline moved along the
prism by at most `ε`, so within the cleared distance of the box of `Y`. There A's true boundary is `X`'s alone, which lies
in `P'` and faces B. §19.4's deep point puts `X` under `Y`, so A fills that box on its own side of `P'`.

So `A ∪ B = A ∪ B'`, where `B'` is B cut off at `P'`, and `A` and `B'` lie on opposite sides of `P'` and share the deep
point's disc. §19.3–§19.6 apply to `A` and `B'`. The held meshes place the shared plane at `P`, so both faces' reaches grow
by `ε` (`CapSide.Sunk`), and §19.4 and §19.5 read the grown ones. A pair with no sunk side keeps its own reaches, unrounded.

Four cases stay undecided: a cap that reaches past `X`, two faces that overlap in part, a prism that ends between the two
planes, and `P'` short of `P`, which is a true gap. An `Intersect` never reads the rule, since the sliver is its whole result.

### 20.5 Tests

`TestR75a9dff70e8908bd` in `apitest/rounded_wall_seat_test.go` covers §20.4. `union_faceted_cap_test.go`:

| Test | Case | Expect |
|---|---|---|
| `TestR37272f94e3571e08` | a hull prism cut back to its top plane by a box, and a boss lofted from that hull; both orders, default and `ExactOnly` | `Union` builds with no shift, boundary bound under 0.03 mm (fails red: the gate refuses; about 0.08 mm without the seam radius) |
| `TestR2255bb529f1de4db` | the cut prism with a post standing through the cap plane outside `K` | `Union` builds, two lumps, boundary bound under 0.03 mm (fails red: the gate refuses) |
| `TestR5a1c523d879dc8b4` | the post inside `K`, clear of the boss | `BooleanUnsupportedContact` |
| `TestRd18c1e7babc49fcc` | a cylinder boss whose floor touches the cut prism's top at one point | `BooleanUnsupportedContact` (fails red when §19.4 accepts every pair) |
| `TestRe1683abc3f733aa8` | an analytic hull prism and the boss with a cone on top | `Union` builds, boundary bound under 0.03 mm (fails red: the gate refuses; about 3 mm without `KeptOutline`) |
| `TestR1cb4a97da5f5aae6` | the cut prism and the boss with a cone on top | `Union` builds, boundary bound under 0.03 mm (fails red: the gate refuses) |

`internal/meshbool/local_cap_side_internal_test.go` covers the seam directions and the tags `exactRuledTag` refuses;
`internal/facetedrecord/cap_side_record_test.go` covers the binding; `TestR0cac97af61156063` covers the seam radius and
its fallback to §4.3's corner radius.

## 21. Exact loft segment containment

`loftrecord.DirectSectionLineWithinEdge` compares a specified whole straight segment of an authenticated, unchanged direct
loft section with a retained straight Boolean edge whose endpoints have zero bound. It lifts the recorded section
endpoints through their frame in exact rational arithmetic. Both lifted points must lie on the finite target edge.
The direct-section seal must match the loft body and its source producer. Non-finite, degenerate, partial, displaced,
or unauthenticated inputs are refused.

This answers only segment containment. The caller must establish that the edge belongs to its target, bind each mesh
contact to the source edges, and prove the surrounding contact arrangement before admitting any Boolean. No Boolean
route is changed by this comparison.

`loftrecord.DirectSectionLineContainsPoints` checks two distinct held points against the named authenticated whole
section line using exact rational collinearity and interval comparisons. It identifies no mesh edge and does not
classify contact; its caller must bind both points to the original loft facets separately.

`loftrecord.DirectSectionLineSupportsBoundary` checks an authenticated section's entire line-and-arc boundary
against a named whole line. Every other line must stay on one side and meet it only at the named line's endpoints.
Every arc's full circle must stay on that side, with any tangent point pinned to a named endpoint, and its two pins
must have exactly the same radius. Exact rational determinants and squared distances decide the comparisons. This
proves a boundary support line only; a consumer must separately establish the filled-region and face relationships.

`loftrecord.DirectCellSourceSegment` reads a private copy of the original loft builder's outer-loop cell-to-segment
map. The builder binds it to the original body and its authenticated direct sections after assembling the loft. The
map holds at most 8192 cells, and every entry names an existing first-section segment. A copied or changed body,
changed section, unsealed map, or out-of-range cell is refused. Mutating the payload's public station map cannot
change the private copy. A caller must separately prove that a mesh wall facet is the named original body cell;
this lookup alone does not classify contact.

The original builder also seals its two cap face identities and ordered wall face identities, after checking the
assembly's outer-loop cell and side indices. `DirectWallFaceSourceSegment` requires the named original face, cell,
and triangle side to match that seal before reading the cell's source segment. `DirectCapFaceMatches` identifies
the original cap by pointer. Both checks refuse rewritten or unsealed bodies. They identify source faces only; a
consumer must still bind a mesh facet to one and prove the contact before changing a Boolean.

The face seal also copies each wall triangle's three held coordinates after checking them against the face's loop.
`DirectWallFacetSourceSegment` requires the verified mesh's source face and ordered triangle coordinates, and the
prepared triangle's coordinates, to match that original wall. This binds that held facet to the authenticated cell;
it does not prove the facet's contact with another operand or admit a Boolean.

The seal also copies the original ordered cap triangles from the authenticated builder. `DirectCapFacetMatches`
requires the verified mesh's cap face, original facet index and ordered coordinates, and the prepared coordinates
to match that record. The two cap ranges each hold no more triangles than the bounded outer-loop cell count. This
identifies a held cap facet; it does not establish its contact or prove that the facet's plane is the true cap plane.

`meshbool.RetainedEdgeAtMeshEdge` reads a verified operand mesh and its prepared copy. It finds the two source faces
beside a mesh edge and requires them to share exactly one retained `Line3` with zero-bound endpoints. Exact rational
collinearity and interval tests must place both mesh-edge vertices on that finite topological edge. The mesh and its
prepared copy must agree on the two facets and their edge vertices. The result identifies a true edge containing the
held segment; it does not establish any contact with the other operand or permit a Boolean by itself.

`booleaneval.directLoftSharedEdge` combines those checks for a target mesh edge and a loft wall edge. It also requires
the wall edge's twin to be an authenticated original start-cap facet, verifies that the prepared wall and cap match
their source facets, and checks that the two held edge intervals overlap by a positive length. The common target edge
alone is insufficient: two disjoint held segments can lie on it. This comparison proves only the shared source-edge
relationship. It does not prove the adjacent face arrangement or admit a Boolean by itself.

`booleaneval.directLoftTargetFaceMeetsCapAtEdge` adds an exact target-face check: the verified target mesh must give
the face zero source-bound, and every prepared facet of that face must still match the source mesh. Exact plane tests
require all its vertices to lie on one side of the loft's original first-section plane; every vertex on the plane must
lie on the shared retained edge. Every triangle is convex, so the exact face meets that plane only on the edge. The
function does not establish the loft cap's filled region or admit a Boolean by itself.

`booleaneval.directLoftCapEdgeSupport` additionally requires the held wall edge to equal the entire source segment.
It checks every original start-cap facet, including its source and its unshifted prepared coordinates. The cap's held
vertices must lie in the source plane and on one side of the line, and vertices on the line must lie in the segment.
The authenticated source boundary also meets the support line only on that segment. A bounded filled profile with a
boundary wholly on one side cannot enter the open opposite half-plane: a path from an interior point there to infinity
would cross the boundary in that open half-plane. Its points on the support line are therefore boundary points, and
they lie on the named segment. The held cap's triangles give the same conclusion by convexity. The true and held
target faces meet the cap's plane only on the retained edge, which contains the entire source segment. Both cap rims
contain the segment. Hence the exact target face and the loft cap meet along exactly that segment in both the true and
held models. This face-pair statement does not classify the neighboring wall faces or make a Boolean result manifold.

For an unshifted ordinary `Cut`, `directLoftCapContactEvidence` searches for that certificate when the proximity gate
would otherwise refuse a face pair. A shared strict work and byte budget bounds the search. A successful certificate
defers this one pair to the mesh classifier; all other pairs retain the original gate. Replay, moved operands, fixed
tools and the cone-trim route do not use it. The mesh classifier still refuses an unsupported edge graze.

## 22. Shared straight edges of a direct loft

For an unshifted ordinary cut, a shared-edge classifier may use an authenticated direct loft's start-cap edge only
when it proves the two held edge intervals lie on the same retained target edge and overlap. The target's two
incident facets must match their source mesh, and each must lie in a proven exact source plane. The original cap and
its source boundary must have the one-sided support established in §21.

The incident loft wall must be a line-to-line cell's original first triangle. Its three held vertices must equal,
in exact lifted source coordinates, the first section line's two endpoints and the paired second section line's
end. Both source lines must be whole and their recorded following segments must start at their respective endpoints.
The builder's cell and face seals bind that triangle to its source cell. These conditions prove that the true and
held wall triangle coincide; a bound on distance to a plane alone does not prove its angle at the shared edge.

The mesh classifier reads both triangles beside each shared edge and refuses a flat, tangent, or near-tangent wedge.
It classifies the strict local half-planes using exact arithmetic. The Boolean refuses a local result with any number
of kept facets other than zero or two. Every other contact retains the existing checks. This route does not admit a
shifted operand, an unmatched source triangle, a curved cell, or a result with an unproved local arrangement.

## 23. Matching loft and prism sections

An original direct loft and an original prism have the same end and start section only when their source seals still
match their bodies, both use the identity placement, the prism starts at zero with zero axial displacement, and its
frame equals the loft's second-section frame. Both profiles must have one outer loop, no holes, and identical ordered
whole line or circular-arc records. The prism must extend in the positive section-normal direction. Compare records
exactly under a bounded work budget; a mismatch, stale source, or unsupported segment refuses the proof.

This proves only that the two recorded section boundaries and filled profiles coincide. It does not identify a face
of a later cut, align held meshes, or admit their contact. A consumer must prove those relationships separately.

When both loft frames have identical U and V axes and their origin difference is an exactly positive multiple of
their exact cross product, the loft lies between its two section planes. The prism's held extrusion direction must
also have a strictly positive exact dot product with that cross product. The prism then extends from the second plane
in the positive normal direction. Their true interiors are therefore separated by that plane. Exact dyadic cross and dot
products decide this restricted arrangement; a zero, reversed, or nonparallel separation refuses the proof.

## 24. A joined tool's unchanged loft start

An unshifted Union of the separated loft and prism in §23 equals their set union. The prism is separated from the
loft's first section by the positive distance between the two section planes. In a neighborhood of the loft's first
section, the Union therefore equals the loft, including its incident walls and occupied side.

To use §21–22 at that section, authenticate the joined body's public Union history and both original source bodies.
Bind the joined operand and the original loft to their verified, unshifted prepared meshes. Match a joined facet to
an original facet only when their three ordered coordinates agree exactly and the original facet passes the §21
source seal. Match an edge only when both of its joined incident facets match the original facets on the same edge;
their edge endpoints and twin relationship must agree. A cap-face proximity proof may name a joined face only when
every one of its prepared facets matches an original start-cap facet. A shared-edge proof additionally uses the
original loft's §22 source certificate and the joined mesh's own wedge and manifold checks.

These checks certify only the unchanged first section and its local incident faces. They do not certify arbitrary
joined-tool facets or apply to shifted, copied, stale, or unauthenticated inputs. All other pairs retain their
original refusal, and a bounded search that cannot establish a unique correspondence declines the route.

## 25. Continue an exact loft cut

When an unshifted Cut produced `T minus L`, and the next Cut's tool `P` satisfies §23 with `L`, the regularized set
identity `(T minus L) minus P = T minus (L union P)` permits a private two-step evaluation. Authenticate the prior
Cut and both inputs through the document's sealed operation history. Run `L union P`, then cut `T` by that result,
passing the §24 source proof to the second step. Neither private step may move geometry; a refusal, movement warning,
unproved source, or failed result audit declines this route and preserves the original operation's outcome.

Try this route when the ordinary Cut refuses or its accepted result moved an operand. Successful ordinary unshifted
Cuts do not change. Keep both private operations out of public history, reserve their producer identities, and
publish only the requested Cut. At commit, recheck the authenticated prior Cut and the two live public inputs while
holding the document's mutation lock. A stale snapshot declines the commit rather than publishing a result based on
different history. Replay and matching-face Cuts keep their existing routes.

## 26. Exact contained-wedge edge grazes

The live and bounded mesh Union and Intersect classify an edge graze without moving either operand when both facets at the
edge and the opposing facet are exact, the contact segment does not lie along an edge of the opposing facet, and
two exact orientation tests prove the first operand's local material wedge is convex and lies strictly on the
opposing facet's material side. The opposing facet is oriented outward. The test reads the first facet's apex
against the opposing plane and the second apex against the first facet's plane; both signs must be negative.
`EdgeSide` has already proved both apexes are strictly on the same side of the opposing plane.

Near the interior of the contact segment, the first operand's boundary lies inside the second operand and the
opposing facet lies outside the first operand. The contact does not change either facet's side classification and
needs no cut or flood-fill barrier. Other contact segments and point contacts keep their existing classification,
and the stitched boundary must still pass the ordinary closure and embedding audits. The same rule applies with
the operands exchanged. A Cut retains the refusal: a contained tool touching the target along the edge can leave a
cavity whose boundary touches the outer shell, which is not a manifold result. Every other graze retains its refusal
and the existing gap retry.

The exact operands carry their existing vertex and volume bounds through the Boolean. No shift is charged, and
rounding at other intersections keeps its ordinary bound. The bounded pass charges both orientation predicates
to its replay budget; the live pass does not count them.

## 27. Same-facing prism caps across a circular rim

An unshifted mesh Intersect can retry at a finer chord after a positive-area
coplanar refusal when the flush check found an exact shared carrier plane
and both operands are straight prisms.
The admission reads a coordinate-plane circular or concentric annular prism
cap and a rectangular swept wall of the other prism. The plane must be exactly
shared, both faces must face the same way, and each prism must meet the
plane only at its supported face. The swept-wall proof reads whole source
lines and arcs. A circular arc that can touch the support line at its
minimum must reach that minimum only at a shared endpoint of the wall.

The coplanar pair must have positive-area overlap with a margin. The
native disk or annulus and the rectangular wall supply the true outlines.
The held circular loops must be convex and lie between inner and outer
disks about each recorded circle. For each straight wall edge, test its
ends and the closest point to the circle's center against the two disks,
including the edge's endpoint displacement. Convexity gives the crossing
count. Sign brackets bind each held and true crossing and charge their
separation at the coplanar cut vertices. Nested circles have disjoint
radial bands. An uncertain sign, tangency or unsupported outline leaves
the existing refusal in force.

The ordinary proximity gate still checks all other face pairs. The finer
attempt must use the new proof and pass the ordinary classification,
stitching, bounds and manifold audits before replacing the first refusal.
The first attempt introduces no new geometric work for a pair with no
coplanar overlap.

## 28. Plane support across joined bodies

A certified circular-cap Intersect retains its same-facing supporting plane
on the surviving coplanar face. The intersection is inside both solids.
It meets the plane only in the intersection of their two supported patches.
Bind the certificate to the surviving source group and the held mesh.
The circle-crossing brackets and the mesh pass's clip bounds continue to
bound the outline vertices.

For an unshifted separated Union, a source side also remains valid in any
region that clears the other operand's true and held bounds. Carry that
exclusion with the retained source side and require the next operand's
bounds to clear it. Enclose the true and held inputs in axial and diagonal
slabs, with the bound rounded outward in each direction. When a source
face splits or merges, retain the source-group binding for every surviving
piece and require other pieces to clear the new contact.

Keep global sides on the early separation path. Read local certificates
only after the proximity pass records held facet contact in its memo.
Retry the separation decision with those sides and keep the original
proximity result unless separation succeeds.
A local certificate owns its outline header and leaves global records compact.
The original bounded outline can witness a local side when its directed
held edges in the contact region match the retained outline's edges
exactly. Charge the local strip near those edges. The deep-point test
reads both outlines and checks that the point is inside the held face.
Existing separation checks still authenticate the face, its peers and
the held half-spaces. Displaced and
unproven faces continue through the ordinary gate. Read a new swept-wall
partner only after held contact calls for the proof.

A local side read from the faces near the other operand (§20.2) can separate a Union before the proximity pass. It
charges the weakest corner of the whole held face, wherever that corner lies, and it leaves the result no side to carry.
So `separatedUnmoved` then tries the retained sides too. They decide the pair when their reach is no larger, and the
result carries them on. Otherwise the local side keeps the pair. The read runs only for a pair already separated that
way, so a Union with no such contact reads no local certificate. A row of teeth that rest one after another on one
joined ring stays within the ring's bound plus one tooth's (`TestR8f1196cde0a50ac3`).

## 29. A Revolve seated in a coaxial prism

A full Revolve often stands in a straight prism that shares its axis: a shaft collar sunk into a plate or flange,
with the plate's cap level at a vertex of the Revolve's meridian. The Revolve's part on the prism side of that level
lies inside the prism, so the Union of the two is the Union of the prism and the Revolve clipped at the level. The
clipped Revolve meets the prism only in the cap plane, which is the separated cap pair of §19.
`internal/revolveseat` proves the containment and builds the clipped record.

### 29.1 Input class

The host is a full solid Revolve with no hole, blend or draft roles. Its axis must be exact: no axis bound, snap
allowance or radial admission charge, and a unit plane-local axis direction, so that the axis coordinate and the
distance from the axis read the meridian plane without scaling. Its section displacement must be zero or cut rounding
alone (§19.2, `revolveplan.Payload.SectionCutsOnly`). The prism is a straight solid prism with exact levels, no section
displacement, no hole and no blend, under the Revolve's placement. Its normal must be the Revolve axis and its section
origin must lie on the axis: `revolvebore.MapAxial` re-expresses its section into the Revolve's axial frame exactly
and refuses any other placement. Its section may hold whole lines, whole arcs and a whole circle.

### 29.2 The clip

The meridian's segments on the axis form one cyclic run whose two outer ends are exact natural ends; its inner
junctions may be cut. For a prism cap level L, the far side is the side away from the prism. The run must start on one
side of L and end on the other, and the rest of the loop must cross L exactly once, at the foot: a natural end shared
exactly by the last segment on one side and the first segment on the other, off the axis.

- The near chain, from the axis to the foot on the prism side, must be whole lines within the prism's span, touching
  L only at the foot. Whole lines are not displaced by cut rounding, and the region they bound with the axis lies in
  the cylinder of the band radius: the largest distance from the axis among their ends.
- The far chain is kept verbatim. Every far point other than the foot lies strictly beyond L. A cut end must clear L
  by more than `TrimEndCharge`, and a whole arc's carrier circle must clear L entirely.

The clipped meridian is the far chain, one whole axis segment from the run's far end to the axis point at L, and one
whole cap segment from that point to the foot. The axis point must be an exact float. The clipped record keeps the
host's section displacement and its cut-rounding attestation, which still hold: the kept segments are unchanged, and
the two new segments are whole with exact ends. Its axis side is resolved again, and each kept segment carries the
host face origins of its source segment in `SourceSideOrigins`.

### 29.3 Containment

The band disk is contained in the prism section when no section wall comes within the band radius of the axis and
the axis is inside the section. Both tests read the section exactly.

- A line clears the disk when its exact distance from the origin exceeds the radius. An arc or circle is read over
  its whole carrier circle between the squared radii of its two ends, so a recorded end off the circle by rounding is
  covered; the circle clears the disk when the origin is farther from it than the radius on either side.
- The axis is inside when the loop's winding number about it is not zero. The chords of the lines and arcs, with a
  chord over a junction whose two recorded ends differ, form a closed polygon, whose winding number is the signed count
  of its crossings of one ray from the axis. A counter-clockwise arc that keeps the origin between itself and its
  chord adds a full turn. Every sign is exact, and a chord through the axis decides nothing.
  A single whole circle compares the squared distance of its centre with its squared radius.

When a wall comes within rounding of the band circle, as a fillet tangent to a collar does, the route gives up
`overhangULPs` units in the last place of the band radius and proves the smaller disk instead. The removed part then
lies inside the prism except for that distance, and `Seat.Overhang` reports it for the result's bounds. Any other
failure refuses, and the caller keeps its own path.

A wall that comes within the band radius must also face away from the axis there: for the loop's winding, a line
must turn about the axis the same way, a convex arc's centre must lie inside the smaller circle, and a concave arc
must have |c|² − R² above band² with R its larger end radius. Then a prism boundary point inside the band circle
reaches the circle, and the true Union's boundary, by an outward ray of at most the overhang through the prism's
outside. A wall facing the axis, such as a notch tip inside the band circle, would leave such a point far from the
true boundary, so the seat declines it.

An overhang also comes with two charges. The removed part outside the prism lies within the near chain's depth below
the level and between the band radius and the band radius less the overhang, so `Seat.VolumeCharge` is that shell's
volume over the depth, 2π·band·overhang·depth. `Seat.AreaCharge` bounds the boundary it changes: the clipped cap's annulus beyond the
smaller radius, each near segment's surface there, read as a band-radius cylinder over its L1 length, plus each prism wall that meets
the band circle, read whole over the depth. Every charge is rounded up from exact rationals, with π and each square root rounded up.

### 29.4 Union routing

The mesh Union in `internal/booleandispatch` (`seat_union.go`) tries the seat in both operand orders before it
evaluates. A seat swaps the Revolve for its clipped record, built anew with the host's face origins, and the ordinary
mesh Union runs on the prism and that record. The prism's cap and the clip's cap are then a separated cap pair
(§19), so no gap-shift retry is needed. A seat with an overhang widens the result: every vertex bound and the
diameter take the overhang, and the mesh bound is read again from the vertex bounds. The volume bound and the
symmetric difference take `Seat.VolumeCharge`, and the area slack takes `Seat.AreaCharge`. The result drops its
exact volume, its source-plane bounds, its similarity claim and its cap sides, and skips the floor support, oblique
boss and prism-fillet records, since each was proved for the clipped operands only.

Beside a prism wall the removed part passes, the true boundary follows the Revolve and not the plane of the wall. `Seat.Past` lists
those segments of the prism's loop: the lines that come strictly inside the band circle, decided exactly, and each arc that does not clear it.
A prism whose normal runs against the axis is read with its loop walked backwards, so `revolvebore.AxialPrism.SourceSegment` gives each
segment the number it has in the prism's own record, which is the number its wall is named by.
A line that only touches the circle has nothing of the Revolve beyond it. The Union marks the planar groups of the listed walls
as having no proven plane (`topo.NoTruePlane`, faceted-source-retention §3.7). When a wall is listed, it marks the cap that closes the clip too, since outside
that wall the Revolve's own side stands in its place. The mark is set before the face merge, so a face merged from a marked group is
marked. The other planar faces keep their planes: the removed part's own flat end lies beyond a wall in its own plane.

No seat leaves the operands and the Union's path
unchanged, refusals included.

### 29.5 A prism read as a Revolve

An Intersect or a Cut of a full Revolve with a prism along its axis is often a turned body too: a ball cut off by the
top of a plate, a ball with a bar through its centre. `revolveseat.Section` reads the prism as a stand-in Revolve and
hands the pair to the common-axis reduction (`revolveplan.ReduceCommonAxis`, `agent-docs/prism-boolean-design.md`), which
combines the two meridians in a private `sketch` scene and cuts an arc where the level crosses it. The input class is
§29.1's, except that the prism's section origin may lie off the axis. The section stays in its own coordinates and is read
about the axis point in exact fractions (`revolvebore.SpanOf`), so a corner's distance from the axis need not be a float. The
caps' coordinates along the axis must be floats.

The stand-in is the Revolve, about the host's axis, of the rectangle between the prism's two cap levels out to a
radius `ϱ`. Its cap segments carry the prism's cap faces as their sources.

- **A circle about the axis.** A section that is one whole circle centred on the axis is that Revolve with `ϱ` its
  radius, in every operation, and the stand-in's outer wall carries the prism's wall.
- **Any other section** stands in an Intersect, and in a Cut that takes the prism from the Revolve. The Revolve's part
  between the two levels must lie inside the section: the circle of radius `band` about the axis lies inside every wall
  with no overhang (§29.3), for `band` no less than the distance from the axis of any meridian point between the levels.
  A line with two exact ends at different levels counts by its part between the two cap levels. Another line counts with
  both its ends and a cut end's charge. A whole arc counts by its carrier circle: its centre's
  distance plus the half chord of that circle at the level nearest the centre, rounded up. `ϱ` is twice `band`. Between
  the levels the prism and the stand-in both hold all of the Revolve's part, and outside them neither holds anything, so
  the operation gives the same solid with either. A result edge whose source is the stand-in's outer wall is a miss.
  The section may have holes here. Each hole must lie outside the band circle: every wall of it clears the circle and
  its loop does not wind about the axis. Such a hole takes nothing the Revolve holds between the levels.

#### A ring about the axis

A section bounded by one circle centred on the axis, with one circular hole centred there too, is in a `Union` the
Revolve of the rectangle between the two cap levels and the two radii. The bore wall carries the prism's hole wall.
`revolveplan.ReduceRing` combines the two meridians as above. Its result then cuts an arc where a line of the outer
wall crosses it, and the reduction would record that point at a float parameter with a cut charge.
`prismcells.ExactLineCircleLoop` restates the loop as whole lines and arcs at exact points, so no charge is left. It
proves each line-and-circle point itself, because `sketch.CertifyLineCircleJunction` answers no for a crossing on one of
the circle's axis directions, which is where a ring's wall cuts a torus section centred on it. It admits a point only
where exact arithmetic puts the walked vertex on both carriers, the other crossing is farther than the weld reach, and
every other entity is clear of the point. The route answers only where the whole record is exact: a sweep denoting exactly one turn (a sweep only snapped to a turn is short of one, and the stand-in would cut the prism short too), no
section displacement, a cardinal frame and axis, and an axis stated with no rounding. Those are what the point queries,
`Section` and the mass reading need of a revolve record. Any other pair is a miss.
A point the meridian leaves open, as one on an arc's chord is, goes to the operands through the operation history
(`agent-docs/point-containment-design.md` §8).

A restated pair of two Revolves (`revolveseat.TurnedPair`) takes `ReduceRing` too, for a ball inside another off its
centre: its meridian is one whole arc and a cut piece of the outer ball's axis line, and the arc's two ends state the
points that line piece runs between. A whole arc stays as it is, and a line meets it at the end it states.

**A query takes the routes of its operation.** `IntersectionVolume` builds under transient ids, where no build may be
put off, yet it stands for an `Intersect` that may put one off. It takes the routes that need that
(`defersBoolean`), so the two answer alike.

**A ball about another line.** The Revolve of a half disc about its own diameter is a ball, and the same solid about
any line through its centre. Where the prism's normal is not the Revolve's axis, `ballAlong` restates such a Revolve
about the line through its centre along that normal. The meridian is one whole arc whose centre and two ends lie on
the axis, the ends equally far from the centre, closed along the axis. The Revolve's own plane must have exactly unit, exactly
square axes and an exactly unit axis direction in them, since a plane that is orthonormal to rounding alone sweeps a
body whose radius differs across the axis. The record keeps its meridian and axis in plane
coordinates and takes a new plane through the centre, whose origin and axes must be exact floats, so each face keeps its
source. The old plane is first turned by quarter turns until the arc starts from its centre along the first axis, so that
the side of the axis the half disc was drawn on changes nothing.

**Two Revolves about one line.** The common-axis reduction reads both meridians in one plane, about one recorded axis.
`TurnedPair` brings any other pair there whose two axes are exactly one line of space: sketches whose origins lie apart
along the axis, two planes through it, an axis with another start or the opposite direction, a part moved into place. It
restates one meridian in the other's plane and placement, each point keeping its place along the line and its distance
from it. Axes that point opposite ways give a mirror image in the plane, so that loop is walked backwards to keep its
winding, and segment `i` stands for the source's segment `n-1-i`. The restated record takes over the other's whole turn.
Both planes and both placements must have exactly unit, exactly square axes, both axis directions must be exactly unit, and
every restated point must be exact floats; where one meridian rounds, the other is tried. A record reads an arc's radius
from its start, so a loop is walked backwards only where both ends of each arc are exactly equally far from its centre.
A result whose meridian carries a rounding keeps it as `SectionDelta`, as a result of two records drawn in one frame
does. `ScaledAt` takes such a record through its mesh, which charges the displacement. A restated pair whose meridian
rounds also keeps the recipe of the ordinary result (`Body.spare`), and a command the record refuses runs on that, as at a
scale factor whose chord is finer than the displacement. That recipe's build takes no such record.

**A result in several pieces.** Where the common-axis reduction of two records drawn in one frame, or restated by
`TurnedPair`, keeps cells in two or more groups that share no edge, `revolveplan.ReducePieces` states one record for
each group. Each builds as a Revolve, and `apartrecord.UnionAll` joins them into one body where their boxes prove every
two apart. Like every record of solids that are apart, it keeps the ordinary result as its second shape, which the
operations that read no such record take. That second shape's build takes none of these records. A pair this does not
prove apart, such as a ring inside a ring about one stretch of the axis, is left to the mesh, and so is one whose piece
has no exact record or no build.

**A ball and another Revolve.** A cone, a turned cylinder or any other full Revolve whose axis passes exactly through
the centre of a ball shares that axis with it. `BallPair` restates the ball's meridian in the other Revolve's plane and
about its axis, each point keeping its signed distances from the centre along and across the axis, and both records go
to the common-axis reduction in every operation. Where the two meridians lie on opposite sides of their axes the
ball's is turned by half a turn about the centre. The ball takes over the other record's whole turn, whose
start and direction change nothing about the solid. Both planes must have exactly unit, exactly square axes, and the
centre and every restated point must be exact floats.

A miss leaves the pair to the routes that follow, refusals included. Planes in several directions give a body that is
not turned, and stay there.

### 29.6 A prism with turned holes and bosses

A countersunk hole in a plate is a turned solid taken out of a straight prism. `revolveinset.Payload` records such a body
exactly: the prism's own record, a list of turned holes, each opening one flat face, two opposite ones or none, and a list of
turned bosses, each standing out of one (`revolveseat.Part`). The faces are the prism's caps, or flat side walls ("Parts in a
side wall" below). `Cut`, `Hole`, `CutExtrude`, `CutRevolve` and `Union` build it. §29.7 has
the record for a bent bar.

A spherical part with zero section displacement and a single equatorial opening in a prism's end cap or side wall
reverses its copied boundary walks before sewing. The prism walks those faces with material on the left, while the
turned part walks with material on the right. After sewing, the planar hole runs against the outer loop and its
shared edge runs in opposite directions on the plane and sphere. The start cap already uses the turned part's convention.

**Admission of a hole** (`Inset.AddVoid`). The tool is a full Revolve along the prism's sweep, under §29.1's exactness.

- `Section` (§29.5) reads the tool's part between the caps by its second arm, so the circle of radius `band` about the
  axis lies strictly inside the section and clear of its holes. A round prism about the same axis takes §29.5's first
  arm and is a turned body itself.
- The part's meridian has one flat segment in each cap it opens (`openings`). A disc runs from the axis to a positive
  radius. The meridian then keeps to the axis in one run, which ends at an opening. A ring runs between two positive radii,
  proven unequal, as a torus cut by the cap's plane does. The meridian then stays off the axis and opens no second cap,
  because a plate with a ring through both caps falls apart.
- Where the tool's flat end lies in a cap and a hole of the plate is already there, the cut leaves two pieces on that
  line, the tool's own outside the hole and the cap's inside it. `joinFlats` writes them as one segment, from the two
  recorded outer points, so the opening is one.
- A torus's circle whose parameter starts within the part would leave two walls there. Its record is then restated on plane
  axes turned by whole quarter turns (`quarterTurned`), which moves that start out of the part. The turn only swaps numbers
  and changes signs, so it is exact. Where no quarter point is clear of the part, both walls stay.
- Every other point has a positive radius and lies strictly between the caps, a cut end by more than its charge. The line
  that leaves an opening's rim therefore leaves the cap at a proven slope.
- The circle of an arc misses each cap's level, or crosses it, by a proven distance. The part lies between the caps, and a
  circle that crosses a level lies on both sides of it there. So the arc meets a cap in its ends alone. Only an end shared
  with an opening may be cut. This admits a half ball, or a ball whose centre lies near the cap. A circle that touches a
  cap's level is refused.
- A part that opens no cap is a cavity (`enclosed`), such as a ball in a plate. Every end of its meridian is a natural one
  strictly between the caps, each arc's carrier circle misses both caps, and its loop is one run on the axis and one run
  off it, which meets the axis at its two ends alone.
- Two holes are apart: the squared distance of their centres is larger than the squared sum of their radii `band`. All
  terms are exact. The centre is the axis in the prism's own section coordinates, a fraction that need not be a float
  (`revolvebore.SpanOf`).

**A cap at a rounded height** (`sectioned.capCharge`). A cap's level along the tool's axis is an exact fraction, but the
part's record needs a float. A tool drawn at height 0.1 meets the top of a plate 20 thick at 19.9, which is no float. The part
is then cut at the nearest float, and every condition above is proven there. The tool itself is exact, so only the ends on
that cap lie beside their true places. No corner of the whole meridian, no circle's highest or lowest point and no circle's
parameter start may lie from the rounded level to the true one, both included. Each segment then crosses all of these levels
or none of them, and segments of one loop meet at corners alone. So the cuts at both levels take the same segments in the same
order, and each opening stays a disc or a ring. Along its segment an end moves by at most `h·(1 + s)`, where `h` is the
distance of the two levels and `s` the segment's steepest slope `|dr/dz|` between them. A line has one slope. A circle of radius `R` has at
most `d/√(R² − d²)`, with `d` the larger distance of the two levels from its centre. The part's record takes the largest such move, added to its
cut rounding, as its `SectionDelta` and sets `SectionWhole`: each segment pairs with the true one of its kind, and no end or
centre lies farther from the true one. The part's measurements, its rim's radius and place, and the opened cap's area, which the part's
own disc gives, all take that bound. `reach` reads the tool over both levels, so the circle `band` holds the true part too. A
tool that ends at the rounded level is refused, because the true cap may lie on either side of its end. `Section` (§29.5) and
§29.8 refuse a rounded level, since their results have no place for the charge.

**A second tool on a hole's axis** (`Inset.JoinVoid`). A tool that `AddVoid` refuses may touch a hole whose axis is exactly its own: a
ball under a drilled hole, a wider mouth. `P − V − T = P − (V ∪ T)`, so the hole's whole tool and the new one are joined by the
exact routes for two Revolves (`revolveplan.PrepareCommonAxis`, `TurnedPair`, `BallPair`). The joined tool goes through `AddVoid`
against the prism and all other parts, and its hole takes the old one's place. `Part.Tool` holds the names of the tool's
faces by segment for this. Two tools that do not touch have no joined record, and the pair is a miss.

A straight round hole of the prism's section takes such a tool too (`Inset.JoinHole`): a drilled hole that gets a wider mouth. The
hole leaves the section and becomes the full Revolve of a rectangle about the tool's axis, which ends beyond both caps. Its wall
keeps both lists of the hole's names, and the section's later holes move up by one place.

**A straight round tool beside a turned part.** Where `cutStraight` refuses a straight cylinder, because it ends in the prism or
meets a turned part, `revolveseat.TurnedCylinder` writes it as the full Revolve of a rectangle, with its faces' names. That tool
then takes the routes above. `TurnedPair` and `BallPair` read the plane's whole origin (§29.9), both floats of each coordinate, so
two axes that differ in the second float alone are two lines.

A joined tool whose outline is cut where the two tools cross, such as a ball wider than the drill, is refused by `Section`, which
reads whole segments only.

**Admission of a boss** (`Inset.AddBoss`). The same reading serves the tool's part outside the slab, which `Section` gives as
the Revolve less the prism. `P ∪ T = P ∪ (T − slab)`, because the first condition above holds the rest of the tool inside
the prism. The part opens one cap, and every other point lies strictly beyond that cap. The circle that counts for a boss is
that of its whole tool. It lies strictly inside the section, clear of the section's holes and of every hole's and boss's
circle. A hole that joins the record later is held clear of the bosses by its own whole tool.
On a prism carrying turned parts, `Union` sends a straight circular boss through the same gate.
`revolveseat.TurnedCylinder` supplies its rectangular meridian and the source names of its caps and wall.

Each hole's part is then disjoint from the others and from the prism's walls. The boundary is the prism's walls, each cap
less its discs, and the holes' other faces seen from outside. It is one shell: a hole meets the outside in its discs, and
the material around it hangs together, since each axis run is one piece and a ring's groove has the plate below it. A boss
meets the prism in its disc or ring alone. A ring leaves a disc of the cap inside it, which is a face of its own with the
cap's names. A boss meets the cap in concave edges.
A cavity's faces are a void shell of their own, after the outer one, so a mesh lists the closed holes last. Volume and first moments are the prism's less the
holes' and with the bosses', with every bound added. All parts are taken in one step, because a centroid states one bound for its three
coordinates together and a step per hole would add that sum to each of them again. The body has the prism's diameter, because the farthest points of a prism lie on the
outline of its section and no hole reaches that. With a boss that diameter is a lower bound.

**A turned host** (`revolveseat.OnRing`, `Inset.Host`). The body may be a full Revolve instead of a prism, such as a flange
with a hub. Its parts then stand on its flat ring faces, about axes parallel to its own; it takes none in a side wall.

- The host is a full Revolve under §29.1's exactness, whose meridian has whole lines and arcs only. An arc counts by its
  whole circle. Its basis is exact, and its three directions are exactly of unit length and square to one another. The
  ring's caps are then the host's flat faces, and its radii are true distances. A host drawn in a plane turned by an angle
  whose sine is rounded takes the ordinary Boolean; one moved after it is made does not.
- The tool's distance from the host's axis picks a ring of the host. Every meridian segment lies nearer to the axis than that
  distance, lies farther from it, or is flat and passes it. Exactly two pass it. The ring runs from the farthest of the first
  kind to the nearest of the second, and no farther than the two flat segments do.
- Between those two circles the meridian consists of the two flat segments. In the whole column over the ring the host is
  therefore the straight prism between them. That prism is the record's `Prism`, and every test above reads it.
- The host may have material above or below its flat faces outside the column. So each part's circle is that of its whole
  tool, for a hole as for a boss, and lies strictly inside the ring.

A later part must fit in the ring of the first one. The body has the host's faces, names, volume, mesh and point location in the
prism's place, and the host's diameter. A flat face with a hub above it can still be proved whole, because "Everything else"
below asks for one side of the cap per facet and not for all facets together. A facet that passes the cap's height, as
those of a bore through the hub do, leaves the cap in the check of single pairs. A straight cut after a turned hole takes the ordinary Boolean.

**Parts in a side wall** (`Inset.hosts`, `Inset.sidePart`). A tool square to a flat side wall of the prism `P` is read in a
box `K` of its own, the part's `Host`. `K` is an exact prism whose sweep is the tool's axis, so every admission above runs on `K`
unchanged. It is enough to prove that `K` lies in `P` and holds all that the tool `T` and `P` share: then `P ∩ T = K ∩ T`,
`P − T = P − (K ∩ T)`, `T − P = T − K`, and `P ∪ T = P ∪ (T − K)`.

- The axis must run along the section's `U` or `V`, by the exact reading of §29.1. `K` has `P`'s origin and `P`'s axes in
  another order, and `Payload.ExactBoxInFrame` proves that its six planes are written there without rounding.
- Its two ends along the axis are levels of straight walls of `P` that the axis crosses square, inside the tool's extent. With
  one such wall the other end lies past the tool, on either side of the wall. With two, both ends are walls. More are refused.
- Across the axis `K` is as wide as the tool between the two ends (`meridian.reach`), and a share of `2^-30` wider. Along the
  sweep it lies strictly between `P`'s caps.
- `footprint.covers` proves the rest in the section, in exact numbers. No segment of the outline or of a hole touches the
  closed rectangle of `K`, except the one straight wall at each open end, which runs past the rectangle on both sides. One disc inside
  the rectangle lies in the section, so all of `K` lies in `P`. Beyond each open end the rectangle of the whole tool, as wide
  as the tool is anywhere, touches no segment either. It lies outside `P` next to that wall, so `P` has no point there. An arc
  counts by the box round it and a slanted line by the side its rectangle's corners lie on, so a near miss can be refused.
- The part's discs then lie in those walls. `Covers` names them, and the walls' names go to the flat ends of an Intersect or of
  a Cut of the prism from the Revolve (`Across`), which give a Revolve of their own.
- A straight wall that is recorded in two pieces is one face with two names. A second part in another piece of it is refused
  (`Payload.Bodies`), since a face is opened once, for all parts that name it.

Two parts are apart where the boxes of their whole tools are apart along one of the frame's axes. Two parts along the same
axis are apart too where their circles are, as above. The prism's farthest points stay on it, because `K` holds no corner.

**A tool that leans** (`Inset.leaningPart`). A turn of 30 degrees, or a whole number of quarter turns about a slanted axis,
has a sine and a cosine that no float holds. The tool's axis is then the prism's to rounding only, and its map stretches by
about `1e-16`. No exact Revolve in the prism's axes is that tool. Its part is proven on the nearest one that is, with room for
the distance between the two (`Inset.near`).

- `L` is the exact map from the tool's axis coordinates (`W`, `E0`, `E1` under its placement) into the prism's, in fractions.
  The near Revolve `T'` has the same meridian and turns about the prism's axis `n` nearest to `L`'s `W`. With `G = LᵀL`, `L`
  lies within `|G − I|` of a turn, so `d = 2|G − I| + |W − n|` bounds how far `L` lies from a turn about `n`. `d` above
  `1e-12` is a miss.
- `T'` turns about the point of floats nearest to the tool's own anchor. `R` is the farthest that the meridian reaches from the
  anchor, over the whole tool. Then `e = d·R + |anchor − anchor'|` bounds the distance of every point of the tool from its
  image in `T'`. A full turn of `T'` maps to itself, so the angle about the axis does not matter.
- `part` and `sidePart` read `T'` with the room `e`. `reach`, `whole`, the box and the radius of the part grow by `e`, over an
  axial span that is longer by `e` at both ends. No corner, turning point or parameter start of the meridian lies within `e` of
  a cap's level, and the bands of the two caps do not meet. So a tool that only touches a face within `e` is a miss, and the
  mesh path decides.
- The part keeps the tool's own plane and placement (`Turned`, `Tool`, `Leans`). The solid is the true one, and only its cut
  ends are charged. Seen from the tool, a cap's level is another one at each angle, within `e`. An end moves by at most
  `h·(1 + s)`, with `h` and `s` read over the band that is wider by `e`. With `d·(1 + s) < 1/2` each cap crosses the segment
  once at every angle. The charge is three times that move, which also holds the length of a rim that is no true circle and
  the area inside it. Each opening must be wider than twice the charge.
- A full turn puts a part's centroid on its axis. A cap that leans moves it sideways by at most `2π·M/V`, where `M` is the
  section's charge for the second radial moment and `V` the least volume in the tool's coordinates. `Payload.Bodies` adds this to
  the centroid's bound (`sideways`). The body's inertia comes from its mesh.
- A ball is tried about each axis of its own plane. A ring is also tried with its circle's parameter start moved by a quarter,
  because that start can lie on the cap.
- Where the tool's plane can be written exactly under the prism's placement (`revolveplan.Payload.Under`), its rounded axes are
  floats there, and the part has the prism's placement. A move then changes one placement for both, and `L` with all that
  is proven from it stays as it is. A part that keeps a placement of its own would move by a product that rounds.
  `Payload.Placed` refuses such a move, and the body keeps its second shape alone.

A ball turned about a slanted axis by another angle has no axis near the prism's and stays on the mesh path.

**A later straight cut** (`Payload.cutStraight`). `(P − T) − K = (P − K) − T`, so the exact section cut of §3 of
`agent-docs/prism-boolean-design.md` answers for the prism alone. Its result must keep the prism's frame, placement and
levels, and hold each hole's and boss's circle strictly inside again, so no straight tool passes through a boss. For a part in a
side wall `footprint.covers` runs again on the new section, and a side boss's whole tool must clear the straight tool's box.
It must also leave every segment of both sections whole (`Payload.renamed`): a face takes its names from the wall of the prism
or the tool whose segment it is. A new line may also be a piece of one such line, as where a notch splits an edge of the
outline: both its ends lie on that line by exact arithmetic. The prism's segments are asked first, and the tool's only for a
segment on no wall of the prism. The prism has material on one side of its wall alone, so what stays on that wall is the
wall, even where the tool's edge lies along it too. A line on two segments of the operand that answers, and any other new
segment, is no record.

**A later fillet or chamfer** (`blendTurned`, `Payload.Blended`). Upright edges of the prism are blended on the prism alone,
by the exact corner rewrite of `agent-docs/modify-design.md` §5. `(P − T)` blended is `(P blended) − T` where the blend
keeps clear of each hole and boss, and `Inset.On` proves that: the new section must again hold each one's circle strictly
inside. The edges are matched between the two bodies by their place. A wall that is cut back keeps its names. A blend's face is
named by the place of its edge in the selection, `fillet(i)` or `chamfer(i)`, as on a mesh. A selection with any other
edge, a blend that reaches a hole and one that the prism refuses take the ordinary route.

**A countersink's rim** (`blendTurnedRim`, `Payload.RimBlended`). The circle in which a turned hole opens a flat face is
blended in the hole's meridian: the corner where the disc meets the wall is rewritten on the material's side, so the
loop gains a chord or an arc and the hole takes more. Both walls must be whole lines and the blend must end inside the
hole's wall (a wall that is an arc has its own rule below). `Inset.AddVoid` then admits the new tool, so a blend that reaches the face's outline, another hole or a
corner blend is no record. A blend's feet and connector are floats, so the rewrite proves how far they lie from the
exact blend with the prism blend's own rounding proof (`brepmodify.LineCornerCharge`), and the part keeps that as its
meridian's section displacement, as a rounded cap's part does (`Inset.AddChargedVoid`), which clears the outline again
by the charged reach. No bound is no record. The whole tool,
which the exact point reader reads (`agent-docs/point-containment-design.md` §10), holds the same rounded feet. It carries
the charge as `BlendDelta` and lists in `BlendHeld` the walls that the rewrite leaves on their exact lines, so a point
within the charge of another wall of the tool is left to the mesh. A rounded
rim's arc is tangent to the flat face: it ends exactly over its centre, at the distance of the radius its start denotes
(`mseg.touchesAtEnd`). The blend's face is `fillet(i)` or
`chamfer(i)`, and it takes an equal setback or radius whose conversion to millimetres is exact. Upright edges of the
same selection are blended first, as two calls do. Other straight edges of the same selection are blended after the
rims, on the mesh of that record (`blendRimThenMesh`).

**A ball pocket's rim** (`rimRewriteArc`). The wall here is an arc about a point of the axis, from the axis to the rim,
as the pocket a ball cuts in the top of a box has. The supported meridian is the disc, that arc and one axis line, with the
axis exactly along the section's `V` and the disc beginning at the rim. The corner is where the disc's line meets the arc's
circle. Its height across the axis is a square root, so `SqrtFixed` bounds it, the rim is the nearest float, and that bound
enters the corner charge with the blend's feet (`brepmodify.CornerCharge`). The loop that gains the chord or arc states the
wall from the arc's own end on the axis, which gives the radius exactly, and the axis line whole. The tool is then built
exact and the error of the cut's own trim joins the charge, because the routes for a common axis take an exact meridian.

The mirrored order, as a pocket in the bottom face has, is no record: its blend arc would state its radius from the rounded
end on the wall, so the flat face could not be proven tangent to it. A dome, and an arc-walled rim selected together with
edges that the record does not take, are no record either. Each keeps the mesh blend.

**Interior rim.** The same operation may blend the full circle shared by two adjacent whole straight walls
of a turned void. The corner is proven from both wall roles and the shared edge in the meridian's own body.
Reverse the two walls to read the convex material corner. The blend is inside the triangle between the
corner and the two feet, and both feet must stop strictly inside their walls by the rounding charge.
The triangle widened by that charge must clear the axis, the opening levels and the other meridian segments.
`LineCornerCharge` and `AddChargedVoid` then cover the rounded connector and its swept reach exactly as for
a blend at the opening. A selection that would edit either of the junction's walls twice takes the ordinary
route, since the first rounded foot cannot serve as an exact carrier for the second edit. The two walls
keep their origins, and the connector becomes the new blend face.

**Two shapes.** The body keeps the ordinary Boolean result as its second shape (`agent-docs/thread-surface-design.md` §2),
built when an operation first reads it. A record with a blended rim takes its own mesh, face for face, as that shape
(`keepOwnMesh`), since no Boolean states the blend. A ball pocket's record takes the same blend on the original body's
mesh as that shape instead (`preferMeshBlend`), and its own mesh only where that blend is refused, so later operations
read what they would read without the record. `LocatePoint` reads that shape for a point the record leaves open, also
where the record cannot mesh the ball at the tolerance asked for. The first call that reads a mesh pays its build. `Cut`, `Union`, `Hole` and the profile cuts first try the record itself
(`extendRecord`), so a row of holes never builds that shape. The record keeps the body of each hole and boss, which the next
operation copies, so it builds its own part alone. A placement builds them all anew. `Fillet` and `Chamfer` try the record
too (`blendTurned`). Every other operation reads the second shape and does what it does without the record. A build under
private identities takes no record.

**Section.** `Body.Section` answers from the operation's two operands, as for a mesh Boolean result
(`agent-docs/section-design.md`): `boolchain.RecordedOperands` accepts the record. Only a plate cut once by `Cut` or joined
once by `Union` has them.
It returns `ErrUnsupported` for a plate made with `Hole`, `CutExtrude` or `CutRevolve`, which record no such operands, and
for one cut twice, because the record itself is no operand class there. The ordinary Boolean result refuses both too.

**Mesh** (`revolveboretess.Inset`). The prism's mesh without the opened caps, each hole's mesh turned over and without its
discs, each boss's mesh without its disc, and each opened cap triangulated again between the outline, the straight holes and
the discs' rims. A ring's inner rim bounds a sheet of its own. A rim's corners
are the hole mesh's own. The loops of a cap must clear one another by the bounds of their meshes, and the finished mesh
passes the full contact audit. An opened side wall is triangulated in the same way. Its facets stay in the check of single
pairs, and since a corner of the prism may lie on a cap and on opened walls, the moves of its projections onto them add up.

**Caps proved whole** (`revolveboretess.capClear`). The contact audit of a bored or inset mesh first tries to prove each
cap as one piece. A proved cap's facets leave the check of single pairs, and the other pairs stay in it. The proof holds
for every place of the corners within the mesh's displacement `δ`, as the pair check does. It reads heights over a plane
close to the cap and distances with one coordinate dropped, and uses four figures, each rounded to the safe side:

- `width`, at most the least altitude of the cap's facets, the opening of two successive rim chords, and the distance of
  two rim chords that share no corner (`tessellation.SectionSpacing`). It must exceed `16δ`; the proof then uses
  `width − 4δ`.
- `reach`, at least the longest side of a cap facet, and `wave`, at least any cap corner's height, both widened for `δ`.
- `rise = 4·wave·reach / width²`.

The facets must turn one way, every corner must lie on a rim, and exactly one rim may run forward.

- *The cap alone.* `width` keeps each facet's turn and each rim simple and clear of the others for every place within `δ`.
  The facets cover a point as often as the rims wind about it: at most once for the one forward rim and never more for the
  others. So they do not overlap seen from above, and the cap is the graph of a height over its outline.
- *Its slope.* Two simplices of the cap without a common corner are at least `width` apart: the segment from a corner to an
  edge leaves the corner's facets through an opposite side, or leaves the cap and meets another rim chord. A facet's slope
  is at most `2·wave/width`, and the angle between two sides at a corner has a sine of at least `width/reach`. So the
  heights of two points of the cap differ by at most `rise` times their distance.
- *Everything else.* Each facet off the cap must have its other corners on one side of it, below or above, by more than
  `wave`. A facet that starts on the rim, at a corner or along a chord, must fall or rise by more than `rise` times its run.
  It is then on that side of the cap wherever both exist, so it meets the cap only in the shared corner or chord.

Where one of these is not shown, the cap stays in the pair check, which alone refuses a mesh.

**Parts checked once** (`revolveboretess.unchecked`). Where a part's cap corners move onto the shared plane, the part's own
closed mesh is checked for its displacement and that move together, first by one point that sees every facet from inside
(`revolvemesh.RevolveFacetAudit.SurroundsPoint`) and else in pairs. A turned part of an inset that stays in place has the
proof of its own mesh, for its own displacement. The check of the finished mesh then leaves out a facet of either kind of
part if the part's displacement is at least the finished mesh's `δ` and the facet's box is more than `2δ` away from the box
of every unproved facet of the other parts and the caps. Such a facet meets no other part, and its own part has been
checked. Only a facet near the common box of the other facets near its part is read against them one by one. That reading
has a limit for each mesh (`maxFacetBoxTests`). Past it one box stands for all facets of a part, and a part in place stays
in the check.

**Work** (`revolveboretess.auditFacets`). Where the pairs ask for more work than one check may do, the facets are cut into two
halves across their longest axis, each checked by itself, three times at most. The halves overlap by more than `2δ`, so every
pair that could meet is in one of them (`halves`).

`VerifyNone` skips that audit and keeps the check of the facets' areas.

### 29.7 Prisms with a joined bent bar

`pipejoin.Payload` records a composite sweep of one full circle and one or two straight prisms. Each end of the sweep, or one
of them, stands on a cap of a prism or in the prism. The record holds all parts' own records, and all have the same
placement. `Union` builds it from a bar and a prism in either operand order, and adds the second prism to it (`extendRecord`).

**Admission** (`pipejoin.Join`).

- A foot is the first or last run of the path. The exact relative map (`prismplacement.ComposeExact`) restates its circle
  and levels in the prism's frame. Its disc must lie strictly inside the section and clear of its holes
  (`revolveseat.HoldsDisc`). The run leaves the prism through one cap, and its free end lies on that cap, inside the prism
  or on the other cap.
- The record holds the run from the cap on. What it drops lies in the prism, since the disc lies in the section and the
  levels between the two caps. The held run is square on the cap, so it meets the prism in that disc alone. The cap's level
  in the run's own frame must be a float. Where it needs rounding there is no record.
- Every other run, and the other prism, is strictly apart from the prism along one of the prism's three axes, both extents
  taken with their bounds.
- Two feet on one cap have disjoint discs.

**Names.** A bar that ends on the prism's other cap has its end disc in that cap. The cap then has the names of both faces.
The ordinary Boolean drops the bar's name there where rounding leaves the bar's end just inside the cap. Its cap still goes
with this one: `cutshape.Pair` matches the faces left over by a name that they share, one for one.

**A bore along the bar** (`pipejoin.Bore`). `Cut` of a second such sweep from the bar, with or without prisms, is one more part
of the record.

- The runs between the two end runs hold the same frame, axis, angles and levels in both sweeps. The end runs lie on one
  line by the exact relative map, and the bore's circle lies strictly inside the bar's. The bore then lies strictly inside
  the bar, and in a prism inside the disc that the bar covers.
- Each end of the bore lies on or beyond the outermost face there: the prism's other cap, or the bar's own end. The record
  holds the bore up to that face, which it opens in one disc.
- What sticks out of that face is strictly apart from every other run and prism, along one of its own three axes.

The bore's walls have the bore's names and the opened faces keep theirs. Volume and first moments are those of the joined
parts less the held bore's. A bore along another path, one that is not round, one that ends inside, a second one and a prism
joined after it take the ordinary route. A record for a prism that joins after the bore is a possible later step.

The bar's own build proves its runs clear of each other. The two parts therefore share the feet's discs and nothing else.
Volume and first moments add up. The area is that of the faces left when each disc is taken out of both the cap and the bar.
The prisms and the bar's straight runs are parts of the body, so their stations bound its diameter from below.

**Several bars on one prism** (`Payload.More`, `Payload.standBar`). A record of one prism without a bore takes further bars,
in either operand order.

- Each bar stands on that prism by the same admission as the first one.
- Every run of the new bar is strictly apart from every run of each bar held before, along one of the prism's three axes,
  both extents taken with their bounds. Only the held runs count: what a foot drops lies in the prism. Runs that are apart
  but not along such an axis take the route they took before.
- The feet on one cap are then apart, and the cap opens once for all of them.

Volume, first moments and areas add up as for one bar. Such a record takes no bore and no second prism.
A `Union` of three or more bodies in one call joins them two at a time, and its steps keep this record alone
(`Document.stagesPipe`). The second shape of such a step is built under private identities once the call has ended
(`topo.WithRecipeIDs`), or inside the call where a later step reads it.

The record's mesh has a finest chord, past which the audits of a bend refuse it. A reader at a finer chord reads the second
shape instead (`Body.pipesMesh`), whose refusal states the floor it may retry at. `SectionOutline` slices that shape, because
its slab bounds are of its facets. A contact or a sweep reads it too where `HeldChord` is zero or too fine for the record
(`chordNode`), and a contact point names the body's own faces (`ownPipeFaces`). `Verify` finds no check to run on
the record, so such a reader first runs those of the second shape (`Body.pipesOrdinary`), and keeps the record's own answer
or refusal where one of them fails.

A tube, a foot on a side wall, a stacked plate, a third prism, or a foot that hangs over an edge or covers part of a hole has
no such record and takes the route it took before.

**The shell from below** (`pipejoin.Line`). An inward `Shell` that removes one face of the record builds a lined record
(`Payload.Wall` is the thickness `t`) where the record has one prism and one or more bars, each with one end on the prism's
end cap and the other one free, no bore, and the removed face is the prism's start cap. It reads the body's own record, ahead of the second shape below.

- The thickness converts without a bound, and each bar's radius less `t` is positive and exact as a float.
- Each free end's run is straight and longer than `t`, and its level moved in by `t` is a float.
- The prism's share is the shell of the prism with a round post of the bar's radius and height `2t` on each foot
  (`stackedshell.Bosses`), so every condition of that shell holds: a rectangular outline, the posts clear of each other and
  inside the outline inset by `t`, round through holes clear of them.

The cavity is every point at least `t` inside the solid's kept faces. Inside the bar that is the sweep of the circle of
radius `r − t` along the bar's own path, ending `t` short of the free end. At the foot the reentrant circle of radius `r`
on the cap gives the quarter torus of radius `t` that the post's shell builds. A point of the bar is `r − ρ` from the
bar's side, where `ρ` is its distance from the path, at a bend as on a straight run, so the two meet on the circle of
radius `r − t` in the cap's plane for every first run, however short. The post's faces give way to the bar's wall and,
inside it, to the turned wall of the cavity's run. Volume and first moments are the post's shell less the post and its
cavity, plus the bar less the cavity's run.

The mesh sews the prism's share and each bar's two runs at the two circles of its foot. All three take the greatest count of
chords that any has on a circle there. The prism's share has one chord tolerance for all feet, so it takes the finest that a
foot asks for, and the runs of the other feet follow its count. Each run's corners move onto the host's, a rounding apart. The mass readings read the mesh.

**Later operations.** The body keeps the ordinary Boolean result as its second shape, as in §29.6, and every later operation
reads that one. `LocatePoint` reads the two operands through `boolchain.RecordedOperands`, and the mesh where they leave the
point open. `Body.Section` reads them too and
answers where the plane misses the bar or cuts its straight runs square (`agent-docs/section-design.md`).

**Mesh** (`revolveboretess.Join`). The parts' meshes are sewn as in §29.6, with the bar's triangles left as they are
and the bore's turned over. A chord that is long beside the wall would run the bore's facets into the bar's, so the mesh takes
at most half the wall (`Payload.Chord`), and shorter chords while two loops of a cap are not proven apart (`refineChord`). Both
meet the tolerance asked for. No reader falls back on the ordinary Boolean, whose checks `Verify` does not run.

**Mass** (`Payload.MassRecord`). The moments of the bar's runs and the prisms add up and those of the held bore's runs are
taken off, as volume and first moments are. The mass needs no mesh, so it does not wait for `Verify`.

A cap the bar stands on is never proved whole, since the bar rises above it. Its facets stay in the check of single pairs.

### 29.8 A turned part with straight holes

A ball intersected with a plate that has a hole through both flat ends of the result is a turned part less a straight prism.
`revolveinset.Bored` records it exactly: the turned part, the whole Revolve it was cut from, the plate without its holes and
one prism (a post) per hole. `Intersect` builds it. With `P₀` the plate without its holes `Hᵢ`, `(P₀ − ∪Hᵢ) ∩ T = (P₀ ∩ T) − ∪Hᵢ`.

**Admission** (`revolveseat.CommonBored`). All comparisons are exact.

- `Section` (§29.5) reads `P₀ ∩ T`. Its meridian keeps to the axis in lines, has one flat segment from the axis in each cap,
  and lines and arcs elsewhere.
- `inner` is the least distance from the axis over the ends of the flat segments and of the other lines, less the charge of a
  cut end. An arc counts by the lines beside it: its ends are equally far from its centre and its circle reaches across the
  axis, so its distance from the axis is least at an end. The part holds every point nearer than `inner` between the caps.
- Each hole of the plate is wholly outside the radius `band` of §29.5, and leaves nothing behind, or wholly inside `inner`
  (`within`). At least one is inside. Holes of one section are apart from each other already.

Each post then runs from flat end to flat end and meets no other wall. The body, its measurements, its second shape, its section
and its mesh follow §29.6 with the turned part in the prism's place and the posts in the turned holes' place
(`openCaps` and `sew` in `revolveinset`, `sew` in `revolveboretess`). The body has the turned part's diameter, because no hole
reaches the wall. A point is located by the whole Revolve, the plate without its holes and the complement of each post.

A hole that touches or crosses the wall between the flat ends, a part that ends in a point or a step, and a later straight cut
of the record take the ordinary Boolean.

### 29.9 A Revolve placed differently

The routes of §29.5, §29.6 and §29.8 read both operands in one placement. Where a Revolve and the other operand, which is
no Revolve, have different placements and every exact route has missed, `movedRevolveRoutes` writes the Revolve under the
other's placement (`revolveseat.OnePlacement`) and runs these routes again. Where that is not exact and the other operand is
an exact prism, the prism is written under the Revolve's placement instead. Its held normal must then stay in place too. `extendRecord` does the same for an operand that
already is a record of §29.6. No condition of a route changes.

Only the Revolve's plane is restated (`prismplacement.Restated`). The meridian, the axis and the turn keep their plane
coordinates, so no point of the meridian is computed. The new plane is solved in exact fractions against the other
placement. Its two axes must be floats, which `r3.NewFrame` must keep. Its origin is held as two floats per coordinate:
`Payload.Frame` holds the nearest one and `Payload.OriginRest` what it leaves. The plane's true origin is their exact sum. A swept point also uses the direction
square to the plane, `U × V`. Both placements are orthonormal to rounding only, so equal meridians do not prove equal
sweeps. The lifted exact product must therefore equal the old one up to sign. The sign does not matter, because a full
turn takes in the same points either way round. So a mirrored Revolve is taken too.

So a tool drawn at 25 and moved by 0.1 or 1/3 is taken, although the sum is no float. An origin that two floats do not hold
is refused, and so is a turn whose sine and cosine are rounded. Such a pair still has §29.6's "A tool that leans", and the mesh
path otherwise. A
prism's record has one float per coordinate, so a prism whose new origin needs two is refused too.

**A moved cylinder** (`cylinderBeside`). A cylinder drawn at 25 and moved by 0.1 is an extruded circle whose centre is no
float, so no prism in the plate's coordinates holds it. Where neither operand is a Revolve and every exact route has missed,
a straight cylinder is written as the full Revolve of a rectangle: its two levels along the sweep, its radius along the
section's `U`. The plane starts at the circle's centre, whose exact place is held as two floats per coordinate, and
`Restated` then takes it to the other placement. The exact product of the sweep direction and `U` must be the section's `V` up
to sign, so the turn runs through the same circle. The node has no faces. `SourceSideOrigins` names the cylinder's wall and
caps by segment, and the result's faces carry these names. A centre that floats hold is left to the prism routes and to the
mesh. A cylinder that `Restated` cannot take keeps its own placement and goes to "A tool that leans". The same reading serves a circle drawn beside the origin of its sketch plane, where nothing was moved.

`OriginRest` is zero in every record but `revolveseat.Part`'s `Turned` and `Tool`. Its readers follow one rule: a reader
takes both numbers or refuses the record.

| Reader | What it does with `OriginRest` |
|---|---|
| `RevolveLift.Basis` and `Point` | keep the floats that the frame alone gives |
| `RevolveLift`'s exact readings, `IdealBasis`, `MeridianGap` and the wall normals | take the true origin, so the bounds of corners, rims, normals, the mesh and `Bounds` cover it |
| `revolvemass.Centroid` | adds it to the exact rounding of the anchor and to the size of the origin |
| `revolvebore.SpanOf` | solves the axis's place in the section from the true anchor; the directions stay exact |
| `pointquery`'s reading of a Revolve | takes the exact sum |
| `ballAlong` | carries it to the ball's new plane |
| `Section` (§29.5), §29.8, common-axis Booleans, `MapAxial`, `SameSet`, `CylinderSteps`, `TurnedCells`, the closed ring and the section clip | refuse it, or compare it |

The restated operand is a node with the Revolve's own faces and names and no document handle. It serves these routes and
the attribution of the result's faces, and it is not kept.

### 29.10 A box face square to the axis of a partial Revolve

Half of a swept bend taken by a half-space box is the same bend with half its section. `revolveseat.AxialClip` builds a
`Cut` of a box from a partial Revolve, and their `Intersect` in either order, as that Revolve with its meridian clipped. A
`Sweep` along one open arc counts by the Revolve it records.

- The Revolve is under §29.1's exactness with no section displacement, turns less than a full turn, and its meridian is
  whole lines off the axis or on it.
- The tool is an exact straight prism under the Revolve's placement whose section is a rectangle. The Revolve's axis
  basis is exact, and it and the prism's three axes are coordinate axes, so the box is read in exact numbers along the
  axis, along the direction the sweep starts from and across both.
- Across the axis the box holds everything the Revolve sweeps. A span of angles within a quarter turn of zero is
  bounded on the near side of the axis, and one that starts or ends at an angle stated as exactly zero and turns at most
  a half turn (3 radians for an end read from points) stays on one side of it, so a box face there may lie flush with the cap. Any other direction counts with the
  meridian's full reach from the axis. A box that stops short is a miss.
- Exactly one of the box's two ends along the axis lies strictly within the meridian's levels, and the other reaches the
  meridian's end or passes it. That end is the level.
- The clip is the common-axis reduction of the meridian and a rectangle from the level outward, swept as the Revolve is
  (`revolveplan.ClipSameSweep`). `sketch` arranges the two meridians, and the result keeps the Revolve's end angles. The
  face at the level takes the names of the box's face there, which is a side wall of the prism. A box whose cap is at the
  level is a miss.

The result's two caps keep the names of the Revolve's caps at the same end angles; a meridian that touches the axis
after the clip is a miss. A Sweep run against its Revolve's angle names its caps the other way round, and the names
follow the cap, not the angle.

Readings of the result are no looser than those of the mesh Boolean it replaces:

- A point distance is read off the record (`pointquery`): in the point's own half plane where that lies within the turn,
  and otherwise against the nearer end section. A point the record leaves open is read off the mesh.
- Every mesh of the result, for a reading, an export or a check, chords it at most at the chord that Boolean asks of
  the Revolve (`booleaneval.OperandChordOf`, kept in `revolveplan.Payload.MeshChord`), whatever coarser tolerance is
  asked (`revolvetess.TessellateRevolve`). A clip of a clipped result
  keeps the finer of the two chords.

The body keeps the ordinary Boolean result as its second shape, as in §29.6.

### 29.11 A round post on a bored Revolve

Input class (`revolvebore.PrepareBoss`): a `Union`, in either order, of the result of an axial prism bore through a
linear Revolve (`revolvebore.Payload` without a post) and a solid round prism that

- stands parallel to the axis, with its section and levels exact in the axial frame,
- lies strictly inside the meridian's smallest radius,
- keeps clear of the bore's outline (`prismcells.CircleClear`) and shares no interior with it
  (`prismcells.SectionsApart`), and
- starts within the Revolve's length and ends past exactly one of its flat ends.

The part of the post within the Revolve's length lies in the solid, so the result is the bored Revolve with a hole in
that end's face, the post's wall past it and the post's far cap. Every face is analytic and volume, area, centroid,
box and inertia are read from the records. `internal/revolveboretess` meshes the post's part as a third source and
sews its foot's rim into the end's cap. The post's far cap keeps the name it had on the post: the map into the axial
frame says whether it turned the post over (`Boss.Reversed`).

**Kept mesh Boolean.** The result sets `hooks.Partial` and `hooks.FinerMesh`, so the mesh Boolean of the pair is built
on its first read. Where the post's cap is flush with the other end, that Boolean answers with a shifted result, and
`keepMesh` keeps it all the same (`standsForShift`): its bounds and warnings state the shift. Later Booleans,
`ScaledAt` and `MoveFace` read it, and `Verify` reads from it each survey that the record does not run. The record's
meshes are asked at no coarser chord than that Boolean's operand (`MeshChord`), so a distance reading is no looser.
The same chord lets `Verify` skip the kept result for an overlap that the record has already proven: that result
cannot narrow the overlap's volume, so the pair is read once.

A post across the bore, past the smallest radius or past both ends, a section that is no whole circle, and a second
post keep the mesh Boolean.

### 29.12 Tests

| Test | Fixture | Asserts |
|---|---|---|
| `TestR07d56953a3a9af41` | a collared shaft seated in a centred and a lopsided plate | level 0.5, no overhang, whole axis and cap segments, every point on the kept side |
| `TestR845e8763cbd9d0b2` | the mirrored shaft hanging below a plate | level 0 and the part below kept |
| `TestRc4a5424353835397` | a plate edge on the collar circle | overhang of four units in the last place of the band radius, and its volume and area charges |
| `TestRcfafba8c297d8747` | a thin notch whose tip lies inside the collar circle by two units in the last place | no seat |
| `TestR3bcd8bf83ab616e7` | collar past the plate edge or below it, plate clear of the shaft, level crossing a wall, section origin off the axis, plate across the axis | no seat |
| `TestRef29b4c587c03084` | the collared shaft seated in a lug flange whose hub arcs lie on the collar circle, in both operand orders | the flange and the part above in volume, within a bound under 0.01 mm³, with no diagnostics |
| `TestRdf7513cfdf3191b6` | the collar starting at the plate floor, a plate edge one unit in the last place inside the collar | no floor support or cap sides on the result, and the volume within its bound |
| `TestR15ff4d6d955c11e9` | the same plate, its edge one unit in the last place inside the collar or touching it, in both operand orders, with the plate's normal along the axis and against it | the passed wall has no proven plane on the result and after a further Cut; every other plate face, and the touched wall, keeps its own |
| `TestRb15d209e138ab0dc` | the same Union, its shaft cut off and one half cut away, with both normals and in both operand orders | `ShellClosed` refuses while the passed wall is left, and answers when the cut has taken it away |
| `TestR32051ce87d39eabe` | a ball of radius 15 centred 8 above a plate's top, whose sides touch the ball above that level; Intersect in both orders and the ball less the plate | two faces, the cap's volume `πh²(3R − h)/3` or the rest of the ball within a bound under 1e-6 mm³, a mesh at 0.01 mm, `Verify` Sound |
| `TestRd954e220c66f8ff6` | a ball revolved about Z less a bar of radius 5 along X through its centre | two faces, the volume `4π/3·(R² − r²)^(3/2)` within a bound under 1e-6 mm³, a mesh at 0.01 mm, `Verify` Sound |
| `TestR2375163c461fd21e` | a unit ball revolved in a plane along (1, 1, 0), whose stored axis is unit to rounding only, less a bar along X through its centre | the ball is not restated: the volume bound stays above 1e-6 mm³ and holds the true volume |
| `TestR377c163088786586` | a ball revolved about Z and a cone along X whose point is the ball's centre; Intersect in both orders and the ball less the cone | the spherical sector `2π/3·R³·(1 − cos 45°)`, or the ball less it, within a bound under 1e-6 mm³, and `Verify` Sound |
| `TestR960f556dfb57d7ff` | the same plate with four through holes clear of the ball, and with one of them under it | with the holes clear, one of them square, two faces, the cap's volume within a bound under 1e-6 mm³ and `Verify` Sound; with a hole under the ball, a volume below the cap's by more than 20 mm³; with a square hole around the ball's part in the plate, an error and no body |
| `TestRb67f5d43d0c36edb` | balls, rings, cones and rods turned by 11 to 200 degrees about their own axis or from one face of a box to another, cut or joined | faces, volume, area and centroid of the same body from a tool that never turned, each bound under 1e-9; two points located, a watertight mesh at 0.1 mm, `Verify` Sound |
| `TestRd152b620164a67fa` | six cones on a circle, each turned 60 degrees further, and the plate at 40 random places | the volume within a bound under 1e-9 mm³, and under 1e-7 mm³ after each move, with 12 faces |
| `TestRb8d634af14de8b26` | a plate and a cone that came to one slanted place by two ways, and one more move | the exact record first, and the right volume within its bound after the move |
| `TestR4e9370fc2cf365b3` | a cone that leans by 2e-13 in a plate | the true cut at 32 angles, in fractions, lies within the charge of the record's cut end |
| `TestRdbe2b618001d1956` | a plate with eight countersunk and four plain holes, made with `Hole` on the face facing up, and with its plane drawn upside down | one flat face up, a cone and a cylinder for each countersink, the volume within a bound under 1e-6 mm³, the centroid's bound under 1e-10 mm, a mesh at 0.1 mm and `Verify` Sound without building the second shape |
| `TestRfd65fb319af9fab4` | one cone through both faces of a plate | seven faces, the volume within a bound under 1e-6 mm³, a section between the faces, a mesh at 0.1 mm and `Verify` Sound |
| `TestR45bc4e6efec5d24f` | a handle above and below a plate, a handle on a plate with 49 holes, a bar with one free end | the closed volume and area within bounds under 1e-6, the face count, `Verify` Sound, and a fillet afterwards |
| `TestR4890ec7a044c51fa` | a box drawn upright and lying down; a ball, a half ball, a cone, a cylinder, a stepped tool and a ring through each of its six faces, cut and joined | the faces by kind, the closed volume within a bound under 1e-6 mm³, each box face under its own name in its own plane with the area the tool leaves, and `Verify` Sound |
| `TestRcd9a2c27e99b75db` | `Verify` and a turn of a plate with a handle | the ordinary Boolean stays unbuilt, and has the same faces when built |
| `TestR06b5b188f8412748` | a bar sunk into the plate, also to a level that rounds, a tube, and bars through the plate, over its edge and on a hole | a record for the first alone, and the volume within its bound for all |
| `TestR3c05c65bfb800597` | a flange at each end of a bar with one and with nine bends, flush with it or around an end inside, then a bore along the bar, also without flanges and with walls of 0.5 and 0.1 mm | the closed volume and area within bounds under 1e-6 before and after the bore, the names of the outer caps, the mass, its centre and the inertia of a tube with two rings before `Verify`, a mesh at 0.5 mm, and `Verify` Sound |
| `TestR3b213d44b8685f1a` | bores along another bend, as wide as the bar, ending inside, and with a loose end that runs into the bar | a record for the bore along the bar alone |
| `TestR0fb8b24838d73d91` | two flanges joined in both operand orders, and a bore through all | no step builds an earlier one's Boolean, and the faces of both shapes pair |
| `TestR0c2c9e327b3d51e5` | queries, `Verify` and a further hole on a countersunk plate | the ordinary Boolean stays unbuilt until an operation needs it |
| `TestRfae3b43acea523c1` | a fillet, a chamfer, a chamfer of two distances and a further hole on a countersunk plate, beside the ordinary shapes | the closed volume within a bound under 1e-6 mm³ after each step, the same faces and names, `Verify` Sound with the second shape unbuilt |
| `TestR17ebb869870e069d` | a rounded upright edge of a cube with a ball, a half ball or a ring on its top, cut and joined | the closed volume within a bound under 1e-6 mm³, `Verify` Sound and the ordinary Boolean of both steps unbuilt |
| `TestR082659e6082db540` | a plate with four rounded corners, countersunk afterwards | the closed volume within a bound under 1e-6 mm³, and the same faces as the ordinary shape |
| `TestRb4d5f885c897e991` | the rim of a countersunk hole, alone, with the upright edges and after or before them, at two sizes | the closed volume within a bound under 1e-6 mm³, one more face and `Verify` Sound |
| `TestR6d820ac1bc77a274` | the rim and the whole top outline in one call | the volume and faces of the two calls |
| `TestRf869c45bca8683e2` | a setback past the plate's edge or the wall's end | `ErrUnsupported` |
| `TestR73d88c26fb1269d9` | a bevel that meets a countersink's circle | no record |
| `TestR22b4c1ef24616b2a` | a flange with a hub: eight countersunk holes, a blind hole from below and a pin joined on, then turned | the closed volume within a bound under 1e-6 mm³ after each step, the kinds of all faces, ten points and `Verify` Sound |
| `TestR2cf22baa694532fd` | tools that touch the hub's foot or the rim, and one clear of the hub in the flange that cuts into it above | no exact record, and a stated bound that holds the true volume |
| `TestR1901bbf1d4d6c484` | two holes in a flange and one from below in its hub, beside documents that allow no record, and tools that cross a wall | the record with the ordinary Boolean's faces and names, which stays unbuilt, or no record |
| `TestRfed702d400ae488b` | discs inside a section, over its edge and over one of its holes | only the disc strictly inside is held |
| `TestR42b2d8004deb02c4` | two countersinks whose circles touch or overlap, one that touches the plate's edge, one over a straight hole | the ordinary Boolean's body, its volume within its bound |
| `TestR4a81632f89f94fd2` | meridians with one and two openings, and with a second axis run, an arc over a cap, a ring, a flat step in a cap or a cut end within its charge | the openings found, or none |
| `TestRf419daea97ea793e` | a cone that runs on past a cap | the radius at the cap when both ends are exact, and the far end's with its charge when one is cut |
| `TestRcd04cb0b7c83fc70` | a mapped four-sided prism, its normal along the axis and against it, its section turned by quarters | each mapped segment is the image of the source segment it names |
| `TestRcea4ac8e0984788e` | lines, centred and offset arcs, reversed arcs, circles | exact clearance at and inside the radius; which carriers come strictly inside; winding inside and outside; walls facing out or in |
| `TestR20c501c578d59087` | a ball and a plate with one hole, two holes and one clear of the ball, and ends of two sizes; both orders and a moved result | two flat faces, one sphere and a cylinder per hole inside, the volume within a bound under 1e-6 mm³, points in and on a hole, a mesh and `Verify` Sound |
| `TestR828eac78200afb9d` | a ball and a cone cut from and joined to a box, a half ball, a torus and a stepped part, each moved by a step of whole millimetres or mirrored | the faces, the volume and its bound of the same part drawn in place, points in and out, a mesh and `Verify` Sound |
| `TestRa6216453dafdeded` | two moved cones cut one after the other from one plate | two cone faces and the volume within a bound under 1e-6 mm³ |
| `TestR845f138410f801bc` | a cone cut from and a ball joined to a plate at 25, 25.1 and 33.3, drawn there and drawn at the origin and moved, a countersunk `Hole` there, and a plate moved by 0.1 | the faces, the volume within a bound under 1e-6 mm³ and `Verify` Sound |
| `TestRba1baf230a99d568` | plates about an axis at (16, 16): at 4, at 0.1, with their normal against the axis, and at height 0.1 | the axis in the section and the caps as exact fractions, and `Rounded` where a cap has no float |
| `TestRa72d12ecb22c523d` | a cone and a stepped tool cut from a plate and a cone joined to it, their planes at the heights 0.1, −0.3 and 1/3 | the faces, the volume within a bound under 1e-6 mm³, a mesh, `Verify` Sound, and the same after a second hole |
| `TestRa9ae57cb14be11c5` | a cone and a ball drawn at 25 and moved by 0.1 and 1/3, aside and in height, cut from a plate, and the ball joined to it | the faces, the volume within a bound under 1e-6 mm³, a located point, a mesh and `Verify` Sound |
| `TestRcb53ceefd224722d` | a cylinder moved by 0.1 or 1/3, or drawn 0.1 beside its plane's origin: a hole, a pocket and a boss, then a second hole and a chamfer | the faces, the tool's names on the wall, the floor and the top, the volume within a bound under 1e-6 mm³, a located point, a mesh and `Verify` Sound |
| `TestR873b51778978fe4f` | a stepped tool drawn at (25, 25) and moved by 0.1 and 1/3, and the drilled plate moved on by 1024 | each corner lies within its own bound of the true place, taken in fractions |
| `TestR24a4e800d95228c1` | a cone that widens by 100 mm per millimetre, drawn at 0.1 and cut by the plate's top | the rim's corner lies within its bound of the true radius, taken in fractions |
| `TestRd7690b733053ec23` | a tool drawn at 0.1 that ends at the float beside the plate's top | no turned hole |
| `TestR71248b72424b9216` | a plane under steps, mirrors, a shared rounded turn, steps that round and a relative map that stretches the normal | the exact lift of the plane, or a refusal |
| `TestR8f8a45debb5e08f9` | a hole that touches the rims of the flat ends from inside, and one that crosses them | not the record: a refusal or a mesh whose stated bound holds the true volume |
| `TestR3d1f6b0a94c25e71` | a square-bored frustum and a post past its top, mid-height to its top, past its bottom and on its top | the exact volume and box, nine faces, `Verify` Sound, the wall survey read from the kept result, a move and a scale |
| `TestRa8c4e1d93b60f275` | the joined post, then a second post | the volume within its bound |
| `TestR7f93a2c60d1e85b4` | posts past the smallest radius, across the bore and past both ends | the mesh Boolean's bounded volume |
| `TestRc60a9e4f1b72d538` | the bored frustum alone | exact volume and `Verify` Sound |
| `TestR5a0e7c31d9b24f68` | a post given upright and turned over, then the joined body turned over | the post's surviving cap keeps its source name and the buried cap's name selects nothing |
| `TestR2b7e40d9c1a85f63` | a proven overlap with a wide bound, on a record that states surveys and on another | the second shape is built only for the other |

### 29.12 A bore off the axis through two flat faces

Input class (`revolvebore.PrepareThrough`): a `Cut` of a solid partial Revolve whose meridian holds an arc or circle, or
of a Sweep along one arc (`sweeprecord.ArcReduction`), by one solid round prism that no other route builds (`booleandispatch.BodyScaled` tries `throughBore` last before the
mesh Boolean, so no result with an exact record of another class moves here), where

- the Revolve has an exact axis, no section displacement and no blend, and its meridian may have holes,
- the prism runs along the axis or against it and stands under the Revolve's own placement,
- the outer loop has exactly two lines square to the axis that span the bore's whole range of distances from the axis,
  and every other segment of the meridian, holes included, lies wholly nearer the axis or farther from it than that,
- the turn holds the bore strictly between its two end planes,
- the clearance proved below is at least an eighth of the bore's radius, and
- neither operand has been moved by `Transform`, `Copy` or a mirror (the kept mesh of a moved pair does not copy);
- the prism runs past both of the two flat faces (a flush end keeps the mesh Boolean).

The distances are compared as exact squares and the end planes through certified sines and cosines. An arc or circle of
the meridian is read over its whole carrier circle. `throughFlats` also proves a clearance, the record's `Margin`. The
2D question here is a disk against the meridian's segments in the axis frame, which decad answers from the record: no
`sketch` region has to be built.

The result is the Revolve with a hole in each of the two faces and one cylinder wall between them, on the record of
§29.7's bore (`revolvebore.Payload`) with `Candidate.Through` set. Volume, area, centroid and inertia are read from the
two records. `internal/revolveboretess` sews the wall's two rims into the faces and refuses a mesh whose allowances reach
`Margin`. A mesh is asked at the caller's chord and, where that build fails for any reason, at up to four halvings of
it. A build refused at a facet ceiling at its own counts ends the halvings, because a finer chord takes no fewer facets.
Past them the first error stands, typed as a clearance refusal, which the kept mesh answers. A full turn keeps the mesh
Boolean.

**Kept mesh Boolean.** The result sets `hooks.Partial` alone, so the kept result is the one the mesh Boolean would have given.
Later operations that refuse the record read the mesh Boolean of the pair, built on their first read, and `Verify` reads from it each survey that the record
leaves open. A bore that fails any condition above keeps the mesh Boolean.

| Test | Fixture | Asserts |
|---|---|---|
| `TestR5e1b7c04a9d2f836` | a bored rectangular quarter bend with a bore parallel to its axis | exact volume, area and centroid, eight faces, meshes at 0.1 and 0.01 mm, two points located, an analytic STEP file, a turn, `Verify` Sound |
| `TestR9a3c6f28d1b40e75` | the same Cut, `Verify` with a pull direction | the undercut survey read from the kept result |
| `TestR7b0e5d93a2c4f168` | a bore into the tube's hole or close to a wall, a blind one, one across an end face and a full turn | the mesh Boolean's bounded volume |
| `TestR6c2f9a81d4e07b35` | bores closer to a wall than the chord, in the swept bend and a full-turn washer | a closed mesh within 0.5, 0.25, 0.1 and 0.05 mm |
| `TestR3a9d5c17e2b84f60` | a bore mid-turn, one drawn against the axis and one near the inner wall, at chords of 10, 1 and 0.5 mm | a closed mesh within the chord |
| `TestR8d41f6a2c95b0e73` | a bore flush with both flat faces, and a bend moved a long way before its cut | the mesh Boolean's bounded volume; the body and its copy mesh |

### 29.13 A box and a ball centred on its edge or corner

`internal/boxball` keeps an exact record for four Booleans of an unmoved axis box and an unmoved full ball revolved
about the origin. Every box bound and ball extreme must be a float.

| Boolean | Admitted input | Faces |
|---|---|---|
| `Union`, either order | centre on a box edge or corner, the ball strictly inside every other face | six trimmed box faces and the part of the sphere outside the box |
| `Cut(box, ball)` | as above | the same six box faces and the part of the sphere inside the box, turned inwards |
| `Intersect`, either order | as above | a half disc on each of two faces, or a quarter disc on each of three, and the part of the sphere inside the box |
| `Cut(ball, box)` | centre on a box corner, the box reaching strictly past the radius along all three axes | the sphere less one octant and three quarter discs |

Volume, area, centroid and bounds are closed forms: the ball inside the box is a quarter or an eighth of it, and its
first moment about the centre along each cut axis is `πr⁴/8` or `πr⁴/16`.

The body keeps the ordinary Boolean as its second shape, as in §29.6. The record itself answers the measures, its
mesh and export, and point location. The last three Booleans also give every other reader the second shape, because
mass, contact, point distance, gaps and section outlines read the record's own mesh with wider bounds, or not at all:

- A `Verify` reports from the record, and those readers answer after it. Where the box and ball is the only live
  body, `Verify` does not build the second shape: the first reader that needs it builds it and runs its checks then,
  also on a copy. A canceled or failed `Verify` changes nothing. A check that refuses there refuses that reader, and the report already given stands, because it came
  from the exact record.
- Where there is another live body, or the second shape is already built, `Verify` builds it and settles its checks.
- `Cut(ball, box)` pairs on the second shape where another body's box meets the ball's box, because a pair read on
  its record is many times slower. `Cut(box, ball)` and `Intersect` always pair on the second shape, because the
  record's mesh states an overlap with a wider bound. The readings of the body itself still come from the record.
- Point location is exact for `Cut(ball, box)` from its record's signs, and for `Cut(box, ball)` and `Intersect`
  from their operands.
- The wall and undercut surveys do not read the record, so they come from the second shape.

The join is not among those three: its other readers take the record or the operands.

### 29.14 Half a torus by a box

A half-space cut through a torus' axis leaves the torus turned a half turn. `revolveseat.AxialHalf` builds that record
for a `Cut` of a box from a full ring torus, so its readings and checks are the Revolve's own.

- The target is a full Revolve under §29.1's exactness with no section displacement, and its meridian is one whole
  circle clear of the axis. A Sweep, an earlier result on a torus and any other meridian are a miss.
- The tool is §29.10's box. It holds the whole torus along the axis, and across the axis it takes everything on one side
  of a coordinate plane through the axis, with one face exactly on that plane. A box that stops short on any side, or a
  face that stands off the plane, is a miss.
- The result is the Revolve from a quarter turn to the next half turn on the side the box leaves. The angles are stated
  in turns, so they carry no rounding of π. Both caps take the names of the box's face on the plane, and the torus face
  keeps its own.
- `Split` by a plane builds its pieces through the mesh route.

**Kept mesh Boolean and mesh chord.** The result sets `hooks.Partial`, so later operations read the mesh Boolean of the
pair, built on its first read. The record's own meshes are asked at no coarser chord than the one that Boolean meshes the
torus at: the pair's operand chord, doubled as the Boolean's own ladder doubles it until the whole torus stays within the
facet ceiling (`revolvetess.FitChord`). A torus that no rung fits is a miss.

**Readings the record leaves open.** A point on the surface is located from the Cut's operands
(`boolchain.RecordedOperands` reads the record's `HalfCut` mark), as is a section on a plane that the Revolve's section
does not take, and both also after a rigid motion or a mirror.

| Test | Fixture | Asserts |
|---|---|---|
| `TestR5b1e0c7a9d2f4e31` | boxes taking each side of a torus, by a wall or a cap on the plane | half the volume, area and centroid on exact readings, two circle edges, a mesh no looser than 0.002978 mm, `Verify` Sound |
| `TestR8c3d61f0b74a2e95` | a box off the plane or short along or across the axis | the mesh Boolean's bounded volume |
| `TestR2e94af5c10d8b763` | the half torus, copied, moved and then cut | points on its surface, the section on the plane through the axis, the later Cut's volume |

### 29.15 A blind pocket over a coaxial hole

Input class (`revolvebore.PreparePocket`): a `Cut` of a solid full Revolve by a solid straight-sided prism, tried last
before the mesh Boolean (`booleandispatch.BodyScaled`), where

- the Revolve has an exact axis, no section displacement and a meridian of one loop; a junction blend and its rounding
  (`BlendDelta`) are admitted,
- neither operand has been moved, and the prism runs along the axis or against it,
- the prism's section is one loop of whole lines, and the axis stands strictly on the same side of every edge line, so
  every point nearer the axis than the nearest edge line lies inside the section,
- the prism's two levels and the axis' place in its section are floats,
- one line of the meridian runs along the axis at a positive radius less than the distance to the nearest edge line.
  The prism's end, the floor, lies strictly inside that line's span, and the prism's other end lies at or past the
  line's end, the mouth,
- one line square to the axis stands at the mouth and runs from that radius to a radius greater than every corner's
  distance, and
- every other segment lies wholly below the floor, or wholly farther from the axis than every corner. An arc or circle
  is read over its whole carrier circle.

The comparisons are exact: squares of rationals for distances and radii, and floats as rationals for levels. Then a
point between the floor and the mouth, within the section and outside the hole, is in the body: a ray from it along the
axis toward the mouth meets the boundary at the end face alone. A point of the hole there is empty. So the `Cut` removes
the section less the hole's disk, from floor to mouth, and nothing else. decad answers these distance questions from the
record: no `sketch` region has to be built.

The record is `revolvebore.Payload` with `Candidate.Pocket` set, and `Candidate.Tool` the prism from the floor to the
mouth. The result is the Revolve with the hole's wall cut back to the floor, one wall per section edge, a floor face with
the hole in it, and the section as a hole of the end face. Volume, centroid and inertia are the Revolve's less the
prism's plus the round prism that the hole had emptied. The area is the faces' sum. A moved vertex charges the exact
distance between the float it holds and the exact point. A fillet's two rims state the turn of their arc, as the mesh
Boolean reads them; the Revolve's junction turn there is rounding alone.

`revolveboretess.AssemblePocket` moves the hole's rim in the Revolve's mesh down to the floor, adds the prism's walls
turned inward and triangulates the end and the floor. The result's region is the first mesh less the second, so both
volume proofs hold for it together.

**Kept mesh Boolean.** The result sets `hooks.Partial`, so the kept result is the one the mesh Boolean gives. A later
Boolean reads it (`askMeshes`), because the record's own mesh proves a wider volume through a second operation. A
`Verify` in which another body's box meets the part's box reads it too, because a pair read on the record's faces is many
times slower than on the cut, and so do the wall, undercut and concave-radius surveys. A moved or copied body keeps the
exact record. A later Boolean, chamfer or fillet builds the mesh Boolean itself, on its first read, so that step is
slower than where the `Cut` had built it; the build and the step together are faster.

**Selections and blends.** A selector on the record resolves on the kept mesh Boolean and returns the edges or faces of
the record that stand for what it picks there, so a query that names a faceted rim's end or kind keeps its answer. It
reads the record's own topology where the mesh gives no answer. The first selection builds the mesh Boolean. A chamfer
or fillet is taken on the mesh first, and where both refuse, the mesh Boolean's refusal is reported: it names what each
selected edge's class lacks.

| Test | Fixture | Asserts |
|---|---|---|
| `TestRef0fb0f6c02a872f` | a square pocket in a stud with a drill-point hole, drawn on the floor or the end face, off the axis, past the end and flush with it | exact volume, area and centroid, ten faces, a point located before `Verify`, meshes at 0.1 and 0.01 mm, a turned copy, `Verify` Sound |
| `TestR2ed91290ecaced4a` | a hexagonal socket in a bolt with a filleted underhead, then a ring around it | one cone face, concave fillet rims, the volume, the reason a refused chamfer and fillet give, and `Verify` Sound with the ring |
| `TestR9d6ea6b6d4d22106` | tools narrower than the hole, across its wall, past the outer wall and ending inside | the true volume within its bound |
| `TestRe40c81e07165598d` | a cross hole cut after the pocket | the volume the hole removes without the pocket, `Verify` Sound |

### 29.16 A turned part cut from a blended disc or washer

Input class (`revolveseat.ChamferedCut`): a `Cut` of a disc or washer with blended rims by a full solid Revolve on its
axis, tried after every other route (`booleandispatch.chamferedCut`), where

- the blank is one of two records of a round prism, with or without one bore on the same centre:
  - a plain cap-loop chamfer of an exact prism (no draft, fillet, loft source, rounding, inset cavity or inherited face
    names), with any of its rims chamfered;
  - a BRep record whose rims route L filleted, or filleted and chamfered (`modify-design.md` Part L): two flat faces, the
    whole circular walls and one band for each blended rim, with no stack, shell, pocket or bevel record, no motion or
    displacement anywhere, and every cap radius and wall level exactly what its bands state,
- its plane's axes are signed coordinate axes, and its levels carry no displacement,
- both setbacks of a blended rim are stated exactly, the cap faces keep some width, and every point of the meridian below
  is a float: each rim radius (wall radius moved by the cap setback), each level where a wall starts (cap level moved by
  the side setback), each fillet's centre and the prism's centre,
- the Revolve is full, with an exact axis and no section displacement, and its axis is the prism's line of space, on any
  plane and with any placement `TurnedPair` (§29.5) admits.

Such a blank is a Revolve. Its meridian is the bore wall or the axis run, the two caps, a line for each chamfer, a
quarter arc for each fillet and the outer wall, in a plane through the axis, and each segment carries the face origins of
the face it sweeps (`SourceSideOrigins`). decad states the meridian from the record, and the common-axis reduction
(§29.5) subtracts the tool's meridian from it in a private `sketch` scene. The result is an ordinary Revolve record, whose
faces keep the operands' origins beside the `Cut`'s own `side(0,i)` roles. A pair whose result has a section displacement,
a radius shift, no volume or several pieces takes the mesh path. A tool that crosses a fillet's arc gives such a
displacement, because the crossing point is rounded.

**Kept mesh Boolean.** The result sets `hooks.Partial`, so an operation that refuses the record runs on the mesh
Boolean's result, which is built only then. `FinerMesh` is not set: a later mesh Boolean tessellates the record at its
own chord.

**Selections.** The record calls a tangent edge neither convex nor concave, while the facets of a mesh Boolean turn one
way or the other across it. A query picks what it picks on the kept mesh Boolean (`booleandispatch.Hooks.Selects`), and
its first use builds that Boolean:

- every query, for a blank with a bore or with fillet bands (`SelectAll`);
- only an edge query that names `Convex` or `Concave`, for a chamfered disc with no bore (`SelectBends`), whose other
  queries read the record.

The picked edges are the record's. Each edge of the mesh Boolean maps to its proven mate, or, where a pair has none, to
the one circle of the record that both its ends lie on (`cutshape.PocketEdges`). Where an edge maps to neither, or the
mesh Boolean matches nothing, the query reads the record. Later results and copies carry the same rule.

| Test | Fixture | Asserts |
|---|---|---|
| `TestR89949aad2870f82c` | a countersunk tool through a disc with chamfered rims | exact volume and area, face names, mesh bounds, a placement, a later Cut |
| `TestR7d41c0a95e2b8f13` | tools through a chamfered washer, a filleted disc, a filleted washer and a disc with one fillet and one chamfer | exact volume and area, face names, mesh bounds, a later Cut |
| `TestR2f9a6b14c7d05e38` | selections on a filleted disc, and on a chamfered disc with a rounded groove, their copies and a second Cut | the edges each convexity and circle query picks |

**Meshes.** The record is meshed at the chord each reader asks, where the mesh Boolean's result holds one fixed mesh. A
reading states a bound within its request. At a request coarser than that fixed mesh, the record's mesh is coarser too.

### 29.17 A bore from a flat floor, out to the rim

`Cut` takes this class where every fact below holds exactly, except the two named roundings.

- The target is a full turn of a meridian of lines about an exact axis, with no holes in the section and no blend. Its
  axis run joins two flat segments: the floor, of radius `R`, and the far end, of a larger radius. The floor is a whole
  line. Every other point of the meridian lies farther than `R` plus the section's own displacement from the axis,
  except the floor's corner, and the wall that leaves that corner runs outward and away from the far end.
- The tool is a straight prism of one arc and its chord, about the same axis and with no charge of its own. It runs
  past the floor and past the far end.
- The arc lies on the floor's rim: `|rho - R| <= 2^-40 R`. A sketch solver leaves the two radii a rounding apart, so
  the gap is not required to be zero; it is charged as the bore's section displacement.
- The floor's and the far end's levels, read in the tool's frame, may round; the rounding is the bore's level charge.

So the result is the target less the part of the tool between the floor and the far end (`Bore`). Its faces are the
target's, with the floor cut down to the ledge beyond the chord, and the bore's two walls. The floor's rim circle
becomes the bore's floor arc and the rest of the circle. The target's faces keep their names. Volume, area and
centroid are the target's less the bore's (`revolvebore.Combine`).

**A tool past the rim.** The arc's radius is rounded, so it may exceed the floor's by a last bit, and the tool then
also shaves a strip off the flare: that reach wide, and as tall as the flare takes to move that far out, which is at
most the reach times the flare's height over the least distance of the meridian's other points past the floor's radius.
The class admits a strip no taller than the rim gap's limit, `2^-40` of the floor's radius, nor than the bore. The
record keeps its size (`Floored.Shave`) and charges it: the areas of the flare, the ledge and the bore's walls, their
centroids, the bore's edges and vertices, and the bore's section displacement. A shallower flare keeps the mesh Boolean.

**Why a new record.** `revolvebore` reads a bore strictly inside a floor's rim (§29.15) and a meridian that is
monotone. Here the arc lies on the rim and the meridian flares below the floor, so neither reads it.

**Mesh.** The record meshes nothing of its own. `Tessellate` and every reader of a mesh take the mesh of the mesh
Boolean of §29.6, which the record keeps as its second shape, with each facet on the record's face that has the same
names. A bound and an accepted tolerance are that mesh's. `Cut` admits the pair only where no two faces of the
operands share their names. Where the mesh Boolean is refused, as for a chord that leaves almost none of the floor
under the tool, the record still answers and its mesh is refused.

**Kept mesh Boolean.** A later operation reads it as it would without this record, and so does a `Verify` that asks
for a wall, pull or radius survey or for clearances: no reader of those takes the record, and reading it first would
double the work. A plain `Verify`, point location and mass properties read the record. It reads the record alone, so a
point or face query that needs a proven mesh runs the mesh Boolean's own checks when it meshes it. A point the record
leaves open is read from the recorded operands.

**Points.** The record reads the target less the tool as given. The target's meridian may carry a section displacement
from an earlier cut, and may hold fragments of lines. Its reader (`point-containment-design.md` §10.1) reads each
fragment exactly at its recorded parameters and decides only a point farther than twice the displacement from every
piece off the axis. An edge no longer than the displacement is too short to measure, so its start stands for it.

**Binary body.** `bodywire.Write` writes this record's facets at once, as for a body that holds facets: its STEP form
is faceted, and building the ordinary STEP file first would build the facets twice.

### 29.18 A coaxial bore whose tool runs past both ends

Input class (`revolvebore.PrepareOverrun`): a `Cut` of the axial bore class whose tool ends are flush
(`revolvebore.Prepare`: a full Revolve with a straight-sided meridian and a sloped wall, and a prism of lines, arcs or
circles strictly inside the meridian's smallest radius, along the axis or against it), except that the tool runs strictly
past both of the meridian's flat ends. A tool with an end on or short of one is not of this class: the mesh Boolean of a
pair with one flush end moves a face, so it cannot be kept beside the record.
Neither operand has been moved, and the levels of the tool cut off at the ends are floats. It is tried last before the
mesh Boolean (`booleandispatch.BodyScaled`).

The meridian lies between its two ends, so no point of the Revolve lies past them, and `A − T` equals `A − (T ∩ slab)`
for the slab between the ends. The record is that of the flush tool. Both tool records of the `Candidate` are cut off at
the ends: the result's walls are read from one, and a placed copy maps the other again.

**Kept mesh Boolean.** The result sets `hooks.Partial` and keeps the recipe of the mesh Boolean of the pair, built on its
first read. Measurements and mass integrate the record. Every later Boolean reads that mesh (`readBored`), as do copies,
scaled images, patterns and blends, so each answers as on the mesh Boolean's result. A selector resolves on the mesh as
§29.15's does, and `Section` reads the `Cut`'s operation history through it. A record that does not build is a miss,
which leaves the pair to the mesh path.

**A relief on the same axis** (`revolvebore.ReadsRecord`) is the one Boolean that reads the record: a `Cut` of a full
Revolve tool in the frame and about the axis of the bored Revolve, neither moved. It spares the bore's mesh. The record
holds `MeshChord` at two fifths of the finer chord the mesh Boolean of the pair asks, so this `Cut` states bounds no wider
than on that mesh. A tool off the axis would read a wider centroid bound from the record, so it reads the mesh. Where
the `Cut` of the record refuses, or its result states a refusal, it reads the mesh.

| Test | Fixture | Asserts |
|---|---|---|
| `TestRfebe7b8c87181f6e` | a D bore past both ends of a chamfered collar, along the axis and against it, and tools with an end flush or short | the flush record's volume, area and faces, the mesh's selections and section, and the mesh path for the rest |
| `TestR8723d5ca7d32dec5` | that collar, then a relief on its axis and a tool off it | the relief's volume within its narrow bound and `Verify` Sound; the off-axis `Cut` states the bounds of the mesh |
