# Clearance Design

How the evaluator proves the pair partition beyond box separation, and how it
measures `Clearance.Gap`: the two claims a row asserts (§1), why boundaries
carry the whole problem and what they alone cannot decide (§2), the candidate
enumeration that makes a minimum provable (§3), the face-pair distance table
over the shipped surface set (§4), the interval machinery — witnesses,
conservative lower bounds, certified brackets, refinement (§5), touching
pairs (§6), how the results feed the report (§7), and the increment plan (§8).
Companion to `agent-docs/verification-design.md`, which owns what a `Clearance` IS
and how its `Gap` is judged (references "verification §N"), and
`agent-docs/evaluator-design.md`, which owns the evaluator's staging and the shipped
box-disjointness proofs ("evaluator §N") — this is the increment-3 design its
§11 row 3 names. `agent-docs/payload-verification-design.md` owns the `cupPayload`
and `facetedPayload` boundary adapters, `loftPayload` construction and
box-disjoint staging, and the proof-bound expansion around this analytic
kernel.
`agent-docs/interference-design.md` owns how a proven overlap is turned into a
non-mutating, bounded `Interference` row. Nothing here changes those
contracts.

The kernel is `internal/clearance/pairkernel/`: `Pair` for a solid pair,
`SheetSolid` for a sheet against a solid, `AxisBoxes` for two unplaced
axis-aligned box prisms, and the carrier `Cache` that one `Verify`,
`VerifyMotion` or linkage run keeps across its pairs. A `Verify` without
clearances keeps finished carrier models only (`NewModelCache`): a hit polls
the context and counts work steps as the model's build did. A model stays with
its body (`topo.Body.ExactFaces`), and so do the points a prism's or a
revolve's size is read from (`topo.Body.SizePoints`): the body step, each pair
and each later call share one build. A kept answer takes the steps of its build
(`proofbound.KeptRead`), and a refusal is not kept. The kernel reads the
bodies' topology nodes (`internal/topo`), never the root handles. It sits in
its own package because the cell packages it drives (`facepair`,
`curvecells`, `tier`) import `internal/clearance` themselves.

## 1. The proof obligation

A `Clearance` row asserts two claims, and the kernel must prove both
(verification §1): **the pair's interiors are disjoint**, and **`Gap` is the
minimum distance between them** — the true minimum over everything the two
bodies are, never the smallest distance a search happened to visit. A search
that samples proves an upper bound; only an enumeration that provably covers
every place the minimum can live (§3), with a lower bound that provably holds
everywhere it does not look (§5), proves a minimum.

**The answer is an interval, and exactness is the interval's, not the winning
candidate's.** Every candidate distance the kernel computes is carried as a
proven interval `[lo, hi]` — for a closed-form candidate, its exact value
enclosed by outward rounding, degenerate (`[v, v]`) only where a float holds
that value; a certified bracket otherwise (§4/§5). The gap over a candidate
set is the minimum of intervals: `Gap ∈ [min lo_i, min hi_i]`. The ideal
midpoint is `(lo + hi)/2` and the ideal half-width is `(hi − lo)/2`. The row
reports the computed midpoint and an outward bound covering the ideal
half-width, midpoint rounding, and bound accumulation rounding. Halving is
exact when its result is representable; the charged arithmetic also covers
subnormal underflow. `Exact` requires a point interval and a zero charged
bound — which requires not just a closed-form winner but every
bracketed rival proven to sit at or above it (`lo_j ≥` the winner's value). A
rival whose bracket straddles the winner keeps the answer honest-`Approximate`
at the bracket's width, never blessed by the winner's pedigree.

**A touching pair's answer is `Exact` zero or no answer at all.** Verification
§1 makes a touching pair's zero `Gap` a measured zero, and verification §5's
near-zero rule reads it: at the noise floor `Ref` collapses to `Quantum`, an
`Exact` zero passes on its own terms, and an `Approximate` zero must earn
trust with a vanishingly tight bound. The analytic kernel honors that shape by
construction: a contact it can certify is a closed-form fact and reports
`Exact` zero (§6); a contact it cannot certify yields no row and the pair
reads `Suspect` — a failed classification is never laundered into an
`Approximate` zero that would then fail the floor anyway.

And the standing rule of verification §1/§6, restated once because every
section below leans on it: **no fabricated rows**. An unproven PARTITION —
a pair decided neither overlapping nor disjoint — joins neither list and
makes the report `Suspect` unasked; an unproven GAP does so only when
`WithClearances()` asked for it, since no rung needs a gap the caller never
requested (§7). The shipped `verify.go` semantics this kernel extends,
never relaxes.

## 2. Boundaries carry the problem — and boundary clearance alone does not decide it

For a rectangular tube with an inset witness, add the lifted maximum
corner error to the carrier displacement. The errors interpolate along
each straight rim and through the constant-height wall. The held cavity
therefore stays within this distance of the true cavity in both directions.
Rebuild these models on replay-cache reads so both cancellation checks
and both atomic work charges run in order. Exact planar snapshots, set
equality and Boolean history separation decline the same witness because
their held loops cannot prove the cavity position. A held crossing with
a sheet or another solid stays undecided. The wall can move across the
other face even when their intersection line is long.

**Face-to-face suffices for the distance.** The closest points of two solids
with disjoint interiors lie on their boundaries: an interior point sits at the
center of an open ball of its own material, and moving within that ball toward
the other body shortens the distance, so no interior point can realize a
positive minimum. Hence `d(A, B) = d(∂A, ∂B)`, faces cover boundaries, and the
gap is the minimum over face pairs — which is what makes a face-pair table
(§4) the whole kernel.

**Boundary clearance alone proves the wrong thing.** `d(∂A, ∂B) = g > 0` says
the skins never meet; it does not say the interiors are disjoint — one solid
nested wholly inside the other has exactly the same signature. Disjointness is
`g > 0` **and nesting excluded**. Because the boundaries provenly do not meet,
each connected shell of one body lies wholly inside or wholly outside the
other, so one exact membership test per shell decides it: a witness point on
the shell (every shipped face can produce one — a vertex, a seam point, or
for the loop-less closed faces a point off stored data: a sphere's center
plus its radius along a fixed unit direction, a torus's center plus
`Major + Minor` along a fixed direction perpendicular to its axis), cast
along a ray, crossings counted against every face of the other body, trim
membership included — closed-form for plane, sphere, cylinder and cone
crossings, while a torus crossing is a quartic and takes the same certified
Sturm isolation discipline as the P4/P8 table cells: a root count is a proof
only when the isolation certifies it. A cast is
admissible only when every crossing is certified transversal and interior to
its face; a cast that grazes an edge, a vertex or a tangency retries the next
direction on a fixed ladder — deterministic, never random, so a replay
resolves identically (evaluator §8). A witness strictly inside is proven
nesting (`boundaryaudit.PairOverlapping`), never the same state as a failed
cast; all witnesses mutually outside, with `g > 0`, is the disjointness proof. Preserve
inside / outside / undecided for the shipped single-lump analytic payloads, per
shell. `agent-docs/interference-design.md` §4 owns which combination of these
per-shell classifications certifies strict full containment; a single shell's
reading never settles it. Multi-lump faceted bodies bypass this analytic model
and use read-only intersection.

**Payload adapters preserve this obligation.** A cup expands to its exact outer
skin, reversed cavity skin, kept cap, pocket floor, and rim bands, so the same
analytic tiers and exact nesting casts apply. A faceted payload expands every
held triangle to a trimmed plane and carries one body-level displacement
`delta`; after held candidate aggregation the true distance interval is widened
once by the two payload deltas. A nonzero widened interval that reaches zero is
undecided unless a separate exact contact certificate settles it. A
`loftPayload` has no analytic adapter: its own `Bounds`, inflated by the
two-term `absSumUpper(delta, sectionDelta)` those boxes carry (loft §5.2 owns
when that sum is zero), may decide a box-disjoint partition. A distance
measured against a held FACET carries the payload's wider facet departure
`absSumUpper(matchedDelta, maxTwistOffsetUpper)` instead (loft §5.2);
a requested `WithClearances` gap remains `Suspect`, since no analytic adapter
reads that term.
Payload verification §3/§7 owns the cup/faceted
adapters and their tests; §13/§14.1 own the loft staging and tests.
The faceted adapter is not a carrier model
in this kernel at all: a faceted Boolean result, and a mitred sweep and a coil with it,
is partitioned by the exact planar arm of `agent-docs/interference-design.md`
§3.2 (`internal/verifyrun/clearance.go`), which runs after this kernel leaves such a
pair undecided and applies the same once-widened true interval.

A surface-result prism's model holds its walls alone, since a cap face is
geometry the body does not have (`agent-docs/surface-design.md` §4.1), while a
surface-result revolve is refused a model outright rather than the closed one
its own builder would otherwise hand back.

**A revolve's carriers are measured against the record they were
re-expressed from** (`clearance.RevolveCarrierResult`'s `AxisGap`,
`internal/clearance/revolve_axis_gap.go`).
`revolveclearance.BuildRevolveClearanceCarriers` builds every carrier from the
walk's float axis coordinates (z, ρ): a float
re-expression of the recorded plane-local point that rounds, snaps an
endpoint within the contact tolerance onto the axis, and reads an arc whose
centre is that close to the axis as a sphere centred on it. Each carrier is
compared with `revolvemesh.RevolveLift.MeridianGap`, which rebuilds the
recorded meridian about the axis anchor and direction widened by their own
proven bounds, sweeps and lifts it over rational intervals with the frame and
placement as exact leaves, and bounds the carrier's distance from it at every
sweep angle at once. A straight wall is compared at its two ends, and at
every recorded junction a coalesced wall dropped, each at the carrier point
its own float axis coordinate names (`clearance.RevolveWall`'s `Joints`):
carrier and record are both affine between consecutive samples, so the worst
sample bounds every point between. A cone is compared as its carrier stands,
at its float apex, its two axial window ends and the exact slope of the
walk's own float differences, and at that apex where the wall reaches the
axis: the apex is rebuilt at the axial coordinate's own scale, so for an
axis anchored far along itself it rounds by far more than any world
coordinate of the part. A circular wall is compared over its whole circle, rotated back by
the exact cosine and sine of the held angle the walk subtracted, plus the
radius times the exact angle by which the carrier's rounded meridian window
misses the recorded arc's ends; a whole circle pairs at any phase and takes
an exactly unit axis direction as its own rotation. A partial sweep's caps are
compared through their region elements in the same form. The revolve carrier
builder adds the largest of these to both `bodyGeom.delta` and its carrier part, and
adds nothing when it is zero, which it is for an integer profile about a
coordinate axis. The junction vertices and the `Circle3`/`Arc3` edges the
kernel reads through `clearance.NewCEdge` are built from the same walk values, so they
share this displacement and add only the float evaluation of their own
centre (`agent-docs/evaluator-design.md` §6). A cone carrier holds the slope the
comparison reads (`clearance.CFace`'s `Rise` and `Run`), never a half angle:
the cone cells take the half angle's sine, cosine and tangent, and a point's
distance from the generating ray and its slant along it, off that slope
(`CFace.ConeDist` for the published distance, §5; `CFace.ConeMeridian` for
the branch and the foot), so the cone they read is the cone compared. One
rounding sits outside the comparison. A cap's in-plane direction is rounded
from the held angle's cosine and sine: across the cap it tilts the plane by
about 1e-16 radians, which the cells' charge for a plane normal off the
coordinate axes covers (§5's `clearance.DirCharge`), and along the cap it
moves only the trim, which changes a distance to second order. In fixtures
2²⁰ from their axis the truth sits at most a quarter of the published bound
from the row's value. The cap's corners, where that
rounding moves a point to first order, are vertices, and their own bounds
widen the row (§5).

**A coalesced wall stands for exactly collinear segments only.** The walk
decomposition every consumer shares merges two straight walks only where
their chords are parallel over the rationals, they meet at one point, and
no junction bound reaches off that line (`internal/boundarywalk`). The merged
wall is then the record itself, for a prism's carriers as for its topology,
surveys and tessellation, and a near-collinear kink keeps its own two walls
and its vertex.

**A stitched solid's model (`newBodyGeomBudget`'s stitch arm,
`internal/clearance/pairkernel/geom.go`) is one
exact planar carrier per live face, read straight off the body's own rebuilt
topology** — the plane frame from the face's own `Plane` tag (negated when the
face is reversed), the trim region from each loop's own coedge start
vertices, and the interior witnesses from the payload's own recorded triangle
centroids for that face (`agent-docs/surface-design.md` §6.4's `Tris`/`TriFaces`),
filtered by the region's own `classify` call as a reject-only confirmation.
It is admitted whenever the recorded triangle set exists (an all-planar body,
open or closed); a placement's own widened vertex bound (`internal/stitchrecord/build.go`'s
`RigidRoundAllow`) or a certificate weld's own nonzero class bound does not
refuse it. Instead, `newBodyGeomBudget` charges the body's own largest
proven vertex bound into `bodyGeom.delta` (`stitchbounds.MaxBound` over
`stitchtess.VertexBounds`). The prism and revolve carrier builders likewise charge their
own frame/placement rounding, axial or angular displacement, per-face tilt
and, for a revolve, the carriers' axis gap into that per-body displacement.
`pairkernel.Pair` widens the proven interval by it once candidate aggregation
completes (§5). A placed or
certificate-welded stitched solid therefore reads a real, bounded `Clearance`
row instead of leaving the pair undecided.

**A prism with a section displacement has a model only from its carrier record** (`BuildPrismBodyCarriers`,
`internal/clearance/body_carriers.go`): its body holds a valid record (prism-boolean Part K §3), whose Lemma H bounds how
far every point of the denoted section lies from the recorded one. The model charges the section displacement, times the
lift's stretch, as one more term of the per-body displacement. Where every segment entry is zero, as after a cut across a
hole, any section displacement qualifies. Where a wall itself moved, as after a fillet, the displacement must be at most
1e-9 mm, and a crossing of such a model claims no overlap: the pair is left to the mesh reading, because a near-tangent
crossing can be shallower than the displacement. Every other displaced section leaves the pair undecided.

**A prism with turned holes and bosses has a model** (`BuildInsetClearanceCarriers`, `internal/revolveclearance/inset.go`):
the prism's faces, each part's faces without the discs that lie on the caps, and each disc as a hole of its cap. A hole's
flat faces are turned over, since its material lies on their other side. A boss also brings its points that no edge carries, such as a cone's apex. A hole's tool has such points in
the opening, so none of them is read.

The model takes a body with no turned host, whose parts are full turns about an axis along the sweep, placed as the prism
is, and whose holes and bosses open caps with round discs. A part cut off by a cap is a displaced section, which has a
model where its carrier record says that each wall lies on its true carrier; the model charges the section displacement.
Where a hole's section is displaced, a crossing claims no overlap and the pair is left to the mesh reading. Every other
such body keeps the mesh reading. Its diameter for a tolerance reference is read as for a body with no model
(verification §3).

**An exclusion that reads a trim halves the curve, not only its box.** A line edge that meets a cylinder's carrier, and a
circle where a plane crosses a cylinder, prove no contact when every piece either passes the carrier by or lies outside a
trim by twice its half length (`curvecells.lineMissesTrim`, `clearance.circleMissesTrims`). A curve that runs along a
trim's edge would halve without end, so one proof reads at most `clearance.TrimPieces` pieces and then stays unmade. The
readings are floats, so neither proof starts unless their rounding over the carriers' origins, anchors, radii and
trim sizes is at most a quarter of the tolerance (`clearance.TrimReadable`).

**A stacked prism's model (`addStacked`, `internal/clearance/pairkernel/geom.go`) is its record read face by face**: one
carrier for each side wall of each wall column, for each cap and for each exposed part of an interface. A cup is such a
record and takes the same model, and so does a stack that encloses a cavity, whose walls face the cavity. The faces come
from `breprecord.OfBuiltStacked`, and the displacement is the BRep arm's: lift rounding, level displacement and tilt. A
prism group, a displaced section and a loop that the face view restates have no model. A cup's `OffsetDelta` bounds how
far each recorded point lies from the true boundary, and says nothing about how far each true point lies from the record,
so a cup with one has no model either. The tolerance gate reads the size of these bodies from their prisms, with or
without a model.

**A solid sweep's model (`addSweep`, `internal/clearance/pairkernel/sweep_geom.go`) joins its runs' models**: the walls of
each run, from the prism or the revolve builder, and the discs of its open ends. The two discs at a joint lie inside the
sweep and are left out. `sweeprecord.Payload.Joints` bounds how far a section point on one run's disc lies from the same
point on the other's: each run carries the section to its disc by an affine map, so the length of the difference is
largest at a corner of the section's box. The displacement is the largest of the runs' own plus the largest joint gap,
because the boundary between two rims lies within the gap of both. A path that is tangent only to rounding adds its
distance (`agent-docs/sweep-design.md` §3.6), and a crossing of its faces is no overlap by itself: the pair goes to the
mesh reading, whose bounds hold that distance. The discs are inside because the build proves that
the runs share the section and lie on opposite sides of its plane (`agent-docs/sweep-design.md` §7). No face covers the
strip between two rims, and a ray through it can miss both walls far from the joint. The inside test therefore refuses
every ray that is not proven clear of the strips (`clearance.Seam`), and answers nothing if no direction is. A run that a
coaxial cut rebuilt, and a run without a model of its own, leave the sweep without one.

**A sheet-against-solid pair (`pairkernel.SheetSolid`) reuses this
carrier model and §3's candidate enumeration unchanged, over the sheet's own
walls-alone or refused-outright model above.** One check does NOT apply: the
§6 coplanar contact certificate is never run for this pair shape. That
certificate proves each body's material lies wholly on its own side of a
shared plane, which is a claim about material a sheet does not have, so it
could never fire honestly here — it is skipped outright rather than run for
an answer it cannot give. `agent-docs/surface-design.md` §9.3 owns the full
procedure and report vocabulary this pair shape reaches.

## 3. The candidate enumeration

The distance over a compact face pair attains its minimum at some `(p, q)`,
and first-order conditions constrain each side independently: `p` interior to
the face → the segment `pq` runs along the surface normal at `p`; `p` interior
to an edge → `pq ⊥` the edge tangent; `p` at a vertex → no condition. Three
cases a side, six unordered tiers, and the enumeration is **complete** — every
local minimum, the global one included, is a candidate in exactly one tier:

| tier | stationarity | solved as |
|---|---|---|
| face interior × face interior | `pq` along both normals | surface-pair critical (§4) |
| face interior × edge interior | normal one side, `⊥` tangent the other | surface–curve critical (§4) |
| edge interior × edge interior | `⊥` both tangents | curve–curve critical (§4) |
| face interior × vertex | foot of the point on the surface | point–surface, closed form for all five surfaces |
| edge interior × vertex | foot of the point on the curve | point–curve, closed form for all three curves |
| vertex × vertex | — | a distance |

The enumeration walks its cells in a fixed order, so a replay prunes (§5)
the same cells: the vertex × vertex distances first, then each vertex against the
other body's faces and edges, then every face × face, face × edge and
edge × edge cell, sorted ascending by the distance between the two features'
boxes, ties kept in that kind order.

Tier enumeration uses one shared work counter for cancellation. Every outer
face, edge and vertex cell steps it, and so does queueing each face/edge cell
for the sort; a vertex tier continues that same counter
through each inner face and edge. Planar vertex admission also steps it for
every boundary-distance element, retry direction and winding element. The
counter polls the context at least once per 256 combined operations and at the
phase boundary.

The vertex tiers quantify over the face's STATIONARY POINTS, not only the
topology's vertices: a cone's apex is a surface singular point — the normal
is undefined there, so no interior first-order condition holds and a minimum
can sit exactly on the tip — and a full-revolution cone carries NO axis
vertex in the shipped topology (`Body.Vertices()` returns edge endpoints
only, and `Face.NormalAt` rejects the apex). The kernel therefore
synthesizes a vertex-like candidate at every trimmed cone face's apex, read
off the stored surface data, and runs it through the two vertex tiers like
any topological vertex. A face with no edges at all — a full sphere, a STANDARD full
torus (`Minor < Major`) — contributes no curve tier and, being smooth
everywhere, no synthesized point either. A spindle-branch torus patch
(`Minor ≥ Major`, §4's `BB` downgrade) can reach the axis, where — as at a
cone apex — the surface is singular with no normal and no latitude edge:
its axis-collapse points are synthesized as vertex-like candidates the same
way, and the `BB` meridian-domain search includes its domain endpoints, so
a closest point there is never missed.

A sphere is smooth at its poles. A revolved face that goes all the way round its axis therefore has no edge where its
meridian ends on the axis, and that end trims nothing: a point at the pole is admitted like any other point of the face
(`AngWindow.pastPoles`). Under a partial turn the pole is a corner of the face, and the meridian's end stays an edge.

**Admission is exact, and doubt only ever costs figures.** A tier's candidates
are computed on the unbounded carriers, and each is admitted only when both
feet lie within their faces' trims. Trim membership on the shipped faces is
closed form: an angular interval × a meridian/axial range on the revolution
faces, loop containment with exact line/arc crossing counts on the planar
ones. A candidate whose foot leaves the trims is discarded — its minimum then
lives on the face's boundary, and a lower tier holds it. That discard is the
projection rule: two parallel planar skins facing each other contribute their
face-interior plateau only where the trims overlap in projection; offset
laterally until the projections clear, the plateau is discarded and the
minimum falls to the edge and vertex tiers (the worked cubes of §7). A
**bracketed** candidate whose foot straddles a trim edge within its bracket is
kept for the lower bound and never counted toward exactness — admission doubt
may widen the interval, never unsound it.

**`pairkernel.SheetSolid` runs this enumeration unchanged over a sheet operand's
faces against a solid's.** A trim-admitted transversal crossing between a
sheet face and a solid face proves the sheet crosses the solid's boundary —
the same `sink.overlap` this enumeration already sets — and every other
outcome (an unsure candidate, an unresolved upper bound, a lower bound at or
below tolerance) leaves the pair undecided exactly as it does for a
solid-solid pair. What changes is what happens next: a proven POSITIVE lower
bound is settled by ONE deterministic witness cast — a sheet vertex, cast
through `clearance.PointInBody` (§2's three-outcome cast) — rather than
the two-directional nesting relation §2 runs for a solid pair. §2 states why
one witness suffices: the sheet's boundary misses the solid's boundary
entirely once the distance is proven positive, and a one-shell sheet has no
void shells of its own for the outer body's boundary to be cut apart by, so
the reverse direction has nothing to prove. `pairkernel.SheetSolid` also runs — this
same enumeration, still minus the coplanar certificate — when the boxes are
already proven SEPARATED but `WithClearances` asked for the gap, exactly as
`pairkernel.Pair` runs its own enumeration in that case (§1); there the witness
cast is skipped outright, box separation having already excluded both
crossing and containment, the same shortcut `nestingExcluded` gives a
box-proven solid pair. `agent-docs/surface-design.md` §9.3 owns the full procedure.

## 4. The face-pair table

One reduction shrinks the table before it is written: **three of the five
surfaces are constant offsets of a spine** — a sphere is a point ⊕ its
radius, a cylinder is a line ⊕ its radius, a torus is its spine circle ⊕ its
minor radius — and the surface distance follows from the spine distance `d`
in three branches, because an offset surface has an inside as well as an
outside:

- **exterior** — `d > r₁ + r₂` STRICTLY, with `d` the MINIMUM spine
  distance: the gap is `d − r₁ − r₂`, the two skins facing each other
  across free space. Equality is a tangency at distance zero, and a zero
  row exists only through a §6 contact certificate — an equality here
  routes to §6, and an offset tangency outside §6's certified list stays
  `Suspect`;
- **nested** — one carrier provably inside the other. Containment is a claim
  about the WHOLE inner spine, so this branch reads `d_sup`, the supremum of
  inner-spine-to-outer-spine distance, never the minimum: nested holds when
  `d_sup + r_in < r_out` STRICTLY, and the gap is `r_out − d_sup − r_in`,
  read across the annular space; equality is an internal tangency and
  routes to §6 on the same terms as the exterior branch. `d_sup` is certified per
  spine pair: an inner POINT spine (a sphere
  inside anything) has `d_sup = d` trivially — the supremum over one point
  is that point's distance; concentric spheres, parallel cylinder axes and
  coaxial torus spines have constant spine distance, so `d_sup = d` there
  too; any other nested configuration — a non-coaxial circle spine inside
  another curved carrier — has no constant supremum, and the pair routes to
  the `BB` path or stays undecided rather than borrowing this branch. In
  the certified cases the branch is closed form:
  two coaxial cylinders of radii 10 and 5 have `d = 0` and a genuine 5 mm
  gap, the peg-in-hole clearance a subtraction-only rule would misread as
  "carriers meet". A minimum-distance test could NOT carry this branch: two
  perpendicular crossing cylinder axes with radii 10 and 5 also have
  `d = 0`, and their surfaces intersect — that pair has `d_sup = ∞` along
  the unbounded spines, fails the containment test, and falls through;
- **otherwise** the carriers intersect, touch, or admit no containment
  proof: no positive gap exists through this reduction, and the pair falls
  to the boundary tiers, the `BB` path, or §6.

The branch test reads exact spine geometry, so which branch holds is itself
a decided answer. The feet map along the joining segment — outward on the
exterior branch, inward across the annulus on the nested branch — spine foot
to surface foot, and admission (§3) reads the mapped feet. A plane is its
own problem, and the spine-offset reduction does not apply to a cone at all —
a cone's surface is not at constant distance from its axis, so it has no
spine to offset from — which is what makes the cone cells the genuinely
iterative ones.

The face-interior table over the shipped surface set (`CF` = closed form;
`P4`/`P8` = a certified bracket on the stationarity polynomial — degree 4 for
line–circle, degree 8 for circle–circle, through the offset reduction; `BB` =
branch-and-bound, §5):

| | `Plane` | `Cylinder` | `Cone` | `Sphere` | `Torus` |
|---|---|---|---|---|---|
| `Plane` | CF | CF | CF | CF | CF |
| `Cylinder` | | CF | BB | CF | P4 |
| `Cone` | | | BB | CF | BB |
| `Sphere` | | | | CF | CF |
| `Torus` | | | | | P8 |

The table is triangular because distance is symmetric — pairs are unordered,
enumerated `i < j` exactly as the shipped partition loop already does. Row by
row: the plane row is elementary — parallel plane/plane and axis-parallel
plane/cylinder carry a constant plateau, a plane/cone plateau exists exactly
when the plane parallels a ruling (`|n·axis| = sin α`, the plateau at the
apex's own plane distance), plane/sphere is the center's plane distance minus
the radius, plane/torus the spine circle's plane distance (a closed-form
amplitude extreme) minus the minor; a carrier the plane crosses has no
positive plateau — and where the crossing itself is admitted by BOTH trims
it is an interior zero-distance contact, routed to the contact/overlap
handling of §6/§7, never quietly to the boundary tiers (which would read a
positive clearance off the edges while the faces cross); only a crossing
the trims exclude leaves the face minimum to the boundary tiers. The sphere
column is the point column ⊕: point/line, point/plane, point/circle and the
meridian point/cone are all closed form. Cylinder/cylinder reads the three
offset branches of the reduction above — exterior `d − r₁ − r₂` off the
axes' common perpendicular (closed form for parallel and skew axes alike),
nested `r_out − d_sup − r_in` for parallel axes with the containment proof,
and the fall-through otherwise. The two torus polynomial cells are the spine problems:
cylinder/torus is line/circle, whose stationarity is a degree-4 polynomial;
torus/torus is circle/circle, degree 8. **A certified bracket is a proof, not
a hope**: the polynomial's coefficients are the evaluator's own floats, taken
exactly, and Sturm counts over `math/big.Rat` on those exact values isolate
every real root to an interval that cannot lie — the same adaptive-exactness
discipline as the boolean's sign tests (evaluator §9).

The curve tiers, same legend (`Arc3` shares `Circle3`'s carrier and differs
only in trim):

| pair | solved as |
|---|---|
| `Line3` × `Line3` | CF |
| `Line3` × `Circle3` | CF for a line parallel to the axis, and for a segment in a plane parallel to the circle's (below); P4 otherwise |
| `Circle3` × `Circle3` | CF for complete, principal-axis, exterior-separated circles; P8 otherwise |
| `Line3` × `Plane` / `Cylinder` / `Sphere` | CF |
| `Line3` × `Torus` | P4 — line × spine, ⊕ |
| `Line3` × `Cone` | BB, 1-variable |
| `Circle3` × `Plane` / `Sphere` | CF |
| `Circle3` × `Cylinder` | P4 — circle × axis, ⊕ |
| `Circle3` × `Torus` | P8 — circle × spine, ⊕ |
| `Circle3` × `Cone` | BB, 1-variable |
| a vertex × any surface or curve | CF |

**A segment in a plane parallel to the circle's.** With `h` the height between the planes and `δ` the in-plane distance
from the centre to the line, the squared distance at azimuth `θ` is `h² + (δ + R·cos(θ − φ))²`, so the critical azimuths
are `φ`, `φ + π` and, where the line crosses the circle, the two crossing ones. The closed form reports the first two,
each with half-width `slack`. A crossing azimuth's foot lies at in-plane distance `R` from the centre, so the closed
form applies only where the whole segment stays farther than `tol + 1000·slack + EnvelopeCharge` from that radius,
outside it or inside it. The held frame must be exactly orthonormal and `B − A` exactly in its plane. Every other
segment takes P4.

An edge or a vertex that touches the spine of a cylinder, sphere or torus has no
direction that places its feet. On a cylinder every foot shares the spine
foot's axial station, so a station outside the face's window leaves none.
Elsewhere each foot is at least the radius less the spine distance away, and
the cell reports that lower bound alone.

For two complete circle edges with axes exactly along world Z, centers that
differ along only world X or Y, and a projected center distance strictly greater
than the sum of their radii, the two facing radial points attain the edge-pair
minimum. The evaluator compares the center separation and radii as exact
rationals, then brackets `√((distance − radius₁ − radius₂)² + axial²)` by
directed square-root rounding. This interval, rather than rounded coordinates
of the facing points, certifies the candidate. Partial arcs, uncertain
separation, non-principal axes and near-contact gaps use the P8 cell. The
ordinary candidate admission and held-boundary widening still apply.

**Every `BB` cell reduces to a one- or two-variable azimuth search whose
pointwise evaluation is itself a `CF` or `P4`/`P8` cell.** A cone is its
ruling family: cone × cylinder is a one-variable search over the cone's
azimuth with a closed-form line × cylinder at each point; cone × torus the
same with a `P4` per ruling; cone × cone a two-variable search over both
azimuths with closed-form line × line pointwise. So `BB` never iterates on
raw surface points — it subdivides a compact angular domain whose pointwise
answers are proven, which is what makes its bounds provable (§5).

Two upgrades and one downgrade close the table:

- **Coaxial pairs are closed form regardless of the table.** Two surfaces of
  revolution about the same axis reduce to the 2D meridian problem — the
  distance between their generating segments and arcs in the shared `(z, ρ)`
  half-plane, closed form pairwise — but ONLY where the two faces' angular
  trims overlap: the meridian problem quantifies over full revolutions, and
  two partial faces with identical generators but disjoint sweep intervals
  have a positive real gap the meridian reading would wrongly report as
  zero. The face-interior candidate is admitted when the sweep intervals
  overlap with positive interior measure (a decided closed-form test);
  endpoint-only touching is an angular-BOUNDARY configuration — §6 leaves
  edge and vertex contact undecided, and blessing it here would mint an
  `Exact` zero row §6 forbids — so it, like disjoint intervals, discards
  the candidate and the minimum falls to the angular boundary edges and
  vertices, exactly as a trim-departed foot does in §3. This upgrades every `BB` cell for the
  layout revolved bodies most often produce.
- **Co-directional prisms reduce to 2D.** Two prisms with parallel sweep
  directions have `Gap = hypot(dz, d₂)` where `dz` is the sweep-interval
  separation (zero when the intervals overlap) and `d₂` the 2D distance
  between the profile REGIONS — a CLEARANCE result only while at least one
  of the two is positive. `dz = 0` AND `d₂ = 0` together decide nothing by
  themselves — the double zero splits on WHY each is zero. `dz = 0` from
  endpoint-only sweep contact (the intervals touch, with no positive-length
  overlap) is cap-on-cap CONTACT whatever the profiles do in projection —
  the coplanar plane-pair certificate of §6 owns it, never §7. With
  positive-length sweep overlap, the split reads `d₂`: positive-area
  interior overlap or containment of the 2D regions means the solids share
  volume, the §7 proven-overlap path; boundary-only 2D contact (two extrudes
  sharing a side face) leaves the interiors disjoint and routes to the §6
  contact classification, whose certificates alone may bless the touching
  zero; and a `d₂` the 2D tests cannot classify is undecided — `Suspect` —
  never an `Exact` zero `Clearance` row minted from the shortcut itself. That is an operational two-step: `d₂` is the
  minimum over boundary pairs (line/arc pairwise, closed form) UNLESS the
  regions overlap or one contains the other — decided by an exact 2D
  point-in-region test on any boundary point of each — in which case `d₂` is
  zero. Boundary distance alone would overstate the gap for a profile nested
  inside another with no boundary crossing. Two extrudes off one sketch
  plane land here.
- **A torus face with `Minor ≥ Major` leaves the polynomial path.** The
  spine-offset foot map is faithful only while every surface point's nearest
  spine point is unique — a `Minor ≥ Major` (spindle-branch) tube wraps the
  axis and breaks that uniqueness, and the shipped topology can carry such a
  trimmed patch (an arc whose radius exceeds its center's axis distance,
  swept above the axis). Those faces take the `BB` path (the torus as its
  meridian-circle family) — a wider bound, never a wrong `Exact`.

**A trimmed spine inside a carrier: the windowed nested cell.** The nested
branch above reads `d_sup` off exact spine geometry, so it needs an oracle
answer — exactly parallel axes, an exactly coaxial pair — and a pair whose
axes are exactly parallel but whose anchors sit an ulp apart falls into the
oracle's undecided band: `RingFamily` cannot say the ring's value is attained
all the way round, `SpineSup` cannot bound an infinite line, and the pair
reads undecided. That is the shape every placed pin takes. A pin on one
moving link and the bore on another are coaxial in the ideal poses, and
their float poses — computed through different sequences of rounded
operations, the parent's pose and the child's `Then`-composed pose — put the
two carriers' anchors one to ten ulps apart at most parameters
(`agent-docs/linkage-check-design.md` §11 scene 8). The windowed cell
(`windowedNested`, `internal/clearance/facepair`) bounds the pair from the
trimmed inner face alone and asks the oracle nothing:

- **The reading.** For two offset faces `f` (inner, radius `r_f`) and `g`
  (outer, radius `r_g`) whose spines are points or lines — a sphere or a
  cylinder in a sphere or a cylinder — `d_sup` is the greatest distance
  from `f`'s spine WINDOW to `g`'s spine: `f`'s centre for a sphere; for a
  cylinder the larger of its two axial-window endpoints' distances to `g`'s
  spine, since point-to-point and point-to-line distances are convex along
  a segment and their maximum over it sits at an end. The distances are
  floats, and `d_sup` carries one charge on top:
  `proofbound.AnalyticRoundBound` of an envelope summing both anchors'
  largest coordinates, the window's reach and both radii. Each distance and
  each witness below takes fewer than `128` additions, multiplications,
  divisions and correctly rounded square roots at that magnitude, so the
  charge, about `2e-12` on a `50` mm part, covers their rounding. A circle
  spine has no endpoint maximum of this kind and never takes the cell.
- **The certificate.** When `r_g > r_f + d_sup + tol` STRICTLY, every point
  of `f`'s trimmed face lies strictly inside `g`'s carrier, so the two faces
  do not meet, and every point pair is at least `r_g − r_f − d_sup` apart.
  The argument: a point `p` of `f`'s face is `a + r_f·u` for a window point
  `a` of its spine and a unit `u`, so `dist(p, spine_g) ≤ dist(a, spine_g)
  + r_f ≤ d_sup + r_f < r_g`; a point `q` of `g`'s carrier has
  `dist(q, spine_g) = r_g`; distance to a point or a line is 1-Lipschitz, so
  `|p − q| ≥ r_g − dist(p, spine_g) ≥ r_g − r_f − d_sup`, both
  subtractions rounded toward zero. The cell
  contributes that value as a lower bound for the whole face pair and, since
  `f`'s face cannot reach `g`'s, excludes a crossing of the two faces exactly
  as the oracle-certified nested branch does.
- **The witnesses.** An upper bound needs an admitted point pair (§5). At
  each of `f`'s window endpoints, read `2·tol` inside the window so the trim
  admits them at the kernel's own margin, and its midpoint — at `f`'s
  centre for a sphere — and at each azimuth of `RingAngles` — the uniform
  set plus both trims' window ends and midpoints, in `g`'s axis frame for a
  cylinder `g` and `f`'s for a sphere `g`, the azimuth's direction taken off
  `f`'s axis for a cylinder `f` and joined by `±` the axis for a sphere
  `f` — the cell takes `p` on `f`'s carrier, the foot `c` of `p` on `g`'s
  spine, and `q = c + r_g·(p − c)/|p − c|` on `g`'s carrier,
  well-conditioned since `|p − c| ≥ r_f − d_sup > 0`. The nearest pair both
  trims admit contributes `[r_g − r_f − d_sup, |p − q|]`, its upper end
  carrying the same charge, never `Exact`. A sample proves a witness
  present, never absent: a pair with no admitted witness keeps its lower
  bound and reads undecided for want of an upper bound.
- **Where it runs.** Cylinder × cylinder, sphere × cylinder and sphere ×
  sphere, in both orders (`f` the smaller radius), in exactly the two places
  the offset reduction otherwise gives up: a coincident-spine critical
  (`d ≤ tol`) whose `RingFamily` is not proven — undecided, or disproven
  while the feet still meet, as two cylinder axes crossing at a tilt do —
  and a line pair the parallel oracle cannot decide (`LineLineCrits`
  answers `ok` false). It never replaces a decided answer: an exactly
  coaxial pair still reads the ring family's `Exact` value, and a provenly
  offset pair still reads the exact offset combinations. Where the line pair
  would otherwise take the coarse enclosure, the cell tightens it rather
  than replacing it: the pair contributes one interval, the larger of the
  two lower bounds and the smaller of the two upper ones. A pin standing
  axially clear of its bore's trim admits no witness, and the faces' box
  distance proves more than `r_g − r_f − d_sup` does.
- **The edge tier's twin.** The same rounding error leaves a circular edge
  about the pin's axis — the bore's rims against the pin's wall, the pin's
  rims against the bore's — in the curve tier's undecided band, where
  `Circle3` × `Cylinder` and `Circle3` × `Sphere` otherwise take the coarse
  enclosure and its zero lower bound (`windowedCircleFE`,
  `internal/clearance/curvecells`). Every point of a circle of radius `ρ` about centre
  `c` with unit axis `n` is `c + ρ·u` for a unit `u ⊥ n`, so its distance to
  a point spine `s` lies within `δ = dist(s, axis of the circle)` of the
  constant `√(ρ² + h²)`, `h` the axial offset of `s`'s foot from `c`, and
  its distance to a line spine of direction `a` lies in
  `[ρ·cos α − δ, ρ + δ]`, `δ = dist(c, line)` and `sin α ≤ |n × a|`. A band
  that clears the face's radius by more than `tol` puts the whole edge
  strictly outside or inside the carrier: the two never meet, and every point
  pair is at least the band's distance from the radius apart. Both band ends
  carry the charge above, and the nearest admitted pair of an edge point at
  each of `16` uniform azimuths and the edge's own window and its radial
  image on the carrier is the upper bound. It runs where the curve tier
  gives up for want of an oracle answer — a point spine the oracle cannot
  place on the circle's axis, a line spine it cannot prove parallel, or one
  exactly parallel whose offset it cannot decide. It tightens the coarse
  enclosure there exactly as the face cell does, one interval of the larger
  lower and the smaller upper bound, and a band that does not clear leaves
  the coarse enclosure as it stands.
- **What it costs and what it reads.** Two point-to-line distances and at
  most `3 × 22` witness pairs, all closed form. A pin of radius `r` in a bore of radius `R`, a rounding error off
  concentric, reads `Gap ∈ [R − r − d_sup, R − r + d_sup]` before the body
  deltas and `η` widen it, with `d_sup` of order `1e-12` once charged,
  against deltas of the same order: the row the exact ring family would have
  read, `Approximate` at a bound of about `1e-11`. A pin tilted by `α` in a
  bore, its window reaching `h` from the tilt's pivot, reads a lower bound
  `R − r − h·sin α` up to `r·(1/cos α − 1)` below the true minimum, second
  order in `α`.
- **What still refuses.** Equal radii — a pin that fills its bore — read
  `r_g − r_f − d_sup ≤ tol` and stay undecided, since the contact is one §6
  does not certify. A jammed pin, `r_f > r_g`, reaches the cell only with
  the roles swapped, where the two cylinder faces are a proven `r_f − r_g`
  apart, and its overlap is proven by the crossing cells — the bore body's
  caps cross the pin's wall inside their trims — which `sink.Overlap` reads
  ahead of any interval. A face with a nonzero `sectionDelta` has no model
  at all (§2).
- **The other band readings.** Two circular edges, a plane crossed by a
  tilted cylinder, a circular edge over a tilted plane and the flat features
  of placed bodies reach the same undecided band.
  `agent-docs/clearance-band-design.md` owns their readings, under this
  cell's rules.

### 4.1 Features tilted by rounding alone

A placement rounds every coordinate, so two parallel faces or edges of turned bodies are left tilted by less than the
oracle can tell from parallel, and no row above answers them. `pairkernel.PairBeside` reads such a pair again, proving
in exact numbers on the held features that they lie beside each other (`internal/clearance/plane_side.go`):

- two plane faces or a plane face and a straight edge: where one lies strictly on one side of the other's plane, farther
  than the tolerance, the two do not meet and their minimum is on a boundary, which lower tiers hold. A plane trim
  uses its containing square's outward-rounded scale and exact affine support against the other plane. A segment
  reads both endpoint heights;
- two straight edges: where their common perpendicular falls off a segment the end tiers hold the minimum, and where it
  falls on both the lines' exact distance is the pair's interval.

The bound is widened by both bodies' deltas, which hold the placements' rounding. Verify reads it only for a requested
gap that every other route left open or wider than the tolerance, so a route that states an exact bound keeps it. A pair
within the tolerance stays undecided.

---

## 5. Intervals: witnesses, conservative bounds, refinement

- **An upper bound is any admitted witness.** Evaluate any on-face point pair
  — subdomain centers, mapped feet — and `d(p, q) ≥ Gap` holds by definition.
  A witness must be admitted (on the trimmed face, not just the carrier) or
  it bounds nothing.
- **A float witness carries its own proven gap.** A face's witnesses
  (`CFace.Wit`) and an edge's are float samples: `math.Sincos` values lifted
  through the payload's frame and placement. A lift whose terms cancel
  rounds at the scale of its terms, not of the point it returns: a cone
  revolved about an axis anchored at `u = −2²⁰` reads its witness's axial
  coordinate at `2²⁰`, so the witness lands about `1e-10` off a wall near the
  origin. The coarse enclosure therefore never reads a witness alone
  (`clearance.Witness`, `internal/clearance/witness.go`). Each one carries
  the exact distance from it to its carrier, read by the same enclosure the
  vertex cells read for that kind and charged `DirCharge` alike: `Height`
  for a plane, `SpineDist` less the radius for a cylinder, sphere or torus,
  `ConeDist` for a cone, `PointLineDist` for a segment's midpoint and
  `PointCircleDist` for a circle's points. A segment's two ends are the
  segment's own ends and carry nothing. The distance holds only when the
  witness's carrier foot is admitted by the trim at the kernel's own margin
  `tol`, as every cell's upper bound is: the foot is then a point of the
  trimmed face. A witness on its trim's boundary — a cylinder's corner
  sample, an arc's start — has its foot classified ambiguous and is never
  read.
- **A lower bound must under-estimate, never over.** Each parameter subdomain
  gets a conservative enclosure from the payload's own extreme machinery (the
  directional extremes and angular-sweep extremes the prism and revolve
  bounds already compute), and enclosure distance ≤ true distance. The safe
  failure is a loose bound — it costs refinement, never soundness — the same
  one-sided discipline as verification §4's noise floor, which may sit too
  low but never too high.
- **A closed-form reading encloses its exact value.** Every closed-form
  cell reads its distance off the carriers' floats as a proven interval
  (`clearance.Dist`, `internal/clearance/cell_dist.go`). Sums, differences
  and products are exact dyadic arithmetic, and each square root or
  quotient is rounded outward by an exact comparison of its square. The
  readings are:
  - a vertex pair, `|a − b|`;
  - a point over a plane, `(p − o)·n/|n|`;
  - a point or a line against a line, the cross-product forms;
  - a point against a circle, `√(z² + (ρ ∓ r)²)` over the enclosure of `ρ`;
  - a circle's height amplitude above a plane, `r·|n × axis|/(|n|·|axis|)`;
  - a cone's meridian distance, `|ρ·Run − z·Rise|/√(Rise² + Run²)` over the
    enclosures of `ρ` and `z`;
  - an offset face's radius, added or subtracted with outward rounding.

  No reading takes a cosine, a sine or `math.Hypot`: a float critical
  azimuth only places the foot that admission reads. The interval is a
  single point only where a float holds the exact value, so such a row
  stays `Exact`: two integer corners `13` apart, or a box face at `fl(0.3)`
  from a rod of radius `fl(0.1)`. An irrational distance reads
  `Approximate` at about an ulp: `√3` between integer corners, or
  `3.5·√2 − 3` from a box edge to a rod. So does `1 − fl(0.3) − fl(0.6)`
  between rods on axes `1` apart, which no float holds.

  A reading through a direction other than a signed coordinate axis (a
  slanted wall's normal, a tilted axis) is exact only over that float
  direction. The direction itself sits a few roundings off the direction it
  was built from. Such a reading is widened by `AnalyticRoundBound` over an
  envelope of every point and radius it reads (`clearance.DirCharge`): the
  tilt times any lever arm inside that envelope is far smaller. A box edge
  `√2` from a slanted prism wall reads a bound of about `5e-13`. The coarse
  enclosure charges the same envelope bound against its box distance, which
  it reads in float through the feature boxes and the carriers' float
  directions. Its upper end reads the closest witness pair's distance as a
  proven enclosure (`PointPointDist`) and adds both witnesses' own gaps
  (above).
- **A feature box holds its feature exactly as the cells read it.** Every
  face and edge box (`internal/clearance/face_box.go`) is computed over exact
  rationals from the carrier's own floats and rounded outward, but for that
  narrowed torus. A circle of
  radius `r` about `c` with axis `a` of any length spans
  `r·√((a_j² + a_k²)/|a|²)` along `e_i`, rounded up (`CircleBox`); a cylinder
  or cone face is the hull of its two rims at its own axial window, centred
  at `anchor + a·z/|a|²` (`AxisCircleBox`); a sphere is its centre `± R`; a
  torus is its spine circle's box grown by the minor radius, and a torus
  swept over part of a turn is narrowed to the box of 33 points on that part,
  grown by the sagitta between them and by their rounding (`arcBox`); a planar
  face holds every exact corner `o + u·x + v·y` and every arc's image, of
  half-width `Rr·√(u_i² + v_i²)` (`CapBox`). A float reading of those sums
  misses: `1 − a_z²` rounds to zero for an axis tilted less than about `1e-8`
  rad off `z`, which loses `r·sin(tilt)` of the circle's extent, and a lift
  whose terms cancel rounds at the scale of its terms. A spindle torus turned
  `1e-8` rad, whose spine circle of radius `3` then rises `3e-8` above its
  float box, read a coarse lower end that far above the gap.
  The P4/P8 brackets already carry the kernel's slack in their half-width.
- **Pruning reads the bounds it just proved.** Body boxes prune first (the
  shipped `measurement.BoxesDisjoint` machinery), then cells. The enumeration (§3) keeps
  `H`, the least `hi` among the contributions so far, and skips a vertex ×
  face, vertex × edge, face × face, face × edge or edge × edge cell when
  `b − m > H` STRICTLY. Here `b` is the distance between the two features'
  boxes, and `m` is the kernel's slack, `1e-9 ×` the pair's coordinate
  scale. The vertex × vertex distances are never skipped. The argument:
  - every point of the two features lies inside its box (above), and the
    float box distance rounds by a few ulps, which `m` covers many times
    over (the same boxes, at the same margin, already exclude crossings in
    §4), so every point pair of the cell lies at least `b − m` apart;
  - every contribution's `hi` is an admitted witness (above), so
    `H ≥ Gap`;
  - so a skipped cell's features lie more than `H ≥ Gap` apart. The point
    pair that attains `Gap` lies in a feature pair whose `b − m` is at most
    `Gap ≤ H`, and that cell is never skipped. By §3's completeness its
    candidate still reaches the sink, so `lo ≤ Gap` still holds, and every
    `hi` still bounds `Gap` from above;
  - a crossing needs two features at distance zero, whose boxes lie within
    `m` of each other, so no cell that could set `overlap` is ever skipped.

  A cell at exactly `b − m = H` runs: equality never prunes.

  Because every face/edge cell nearer than a given one runs before it, the
  face/edge walk skips exactly the cells with `b − m` above the final least
  `hi`. A vertex cell is skipped against the `H` in hand when it runs.

  The queue sorts only the face/edge cells that the `H` in hand when it is
  built keeps (`queueFeatureCells`, `internal/clearance/feature_queue.go`).
  `H` only falls, so a cell already past it is skipped wherever the walk
  meets it. Subtracting `m` is monotone, so such a cell's `b` exceeds every
  kept finite cell's, and the kept cells are the head of the full order. The
  cells past `H` follow in any order, since the walk only steps the work
  counter for them, and the cells at `b = +∞`, which never prune, go last in
  queue order. The walk is the one a full stable sort gives.

  A line × circle cell in general position prunes a second time before its
  bracket search, on a closer bound than the boxes' (`segmentCircleLower`,
  `internal/clearance/curvecells/cells.go`): the segment's height over the
  circle's plane and its distance from the rim within it, less
  `EnvelopeCharge` and less how far the held reference axes take the arc off
  the circle. A segment over the inside of an arc lies as close to the
  arc's box as their planes, however far it runs from the rim. The cell's
  candidates are distances between the segment and the circle, so the argument
  above holds for them.

  A vertex × face, vertex × edge or line × line cell reads its exact
  distance only after the trim keeps both feet. The sink drops a candidate
  whose foot the trim rejects without reading its distance (§3), so the
  skipped reading changes no contribution.

  Pruning never changes the least upper bound, the `overlap` finding or the
  pair diameter. Three outputs can change, each only toward a tighter or
  more decided answer:
  - a skipped cell no longer adds a lower bound below `H` through a loose
    bracket, so the row's `lo` can rise and its `Bound` shrink;
  - for the same reason, a closed-form winner whose only rival below it
    was a skipped cell reads `Exact` where the full walk would read
    `Approximate`. The skipped rival is proven above the winner;
  - a skipped cell no longer sets `unsure` (an uncertified bracket, a
    degeneracy the oracle cannot decide, an arithmetic-range refusal) for
    features proven farther apart than the minimum. A pair the full walk
    would leave undecided then goes on to the widening and the nesting cast
    like any other, and can read decided, with the report's rows, status
    and diagnostics following.
- **The narrower proven range stands.** Where a requested gap of a disjoint pair misses the caller's gate and one body
  is a cup, a stack or a sweep (`pairkernel.OfSeveralRecords`), `Verify` also reads the pair by the exact planar
  relation (`agent-docs/interference-design.md` §3.2), which measures the held meshes. Both ranges hold the true gap,
  and the one with the smaller bound is reported (`verifyrun.narrowerGap`). A gap within the gate is never read twice.
- **Refinement stops at the caller's own gate.** Subdivision runs until
  `(hi − lo)/2 ≤ rel × max(lo, δ)` — the verification §2/§5 test evaluated
  conservatively from below — because figures past the gate change no
  verdict. A fixed, deterministic subdivision order and depth budget bound
  the work (`ctx` checked per pair, as the shipped loop does); on exhaustion
  the honest wide interval stands — a row exists only if `lo > 0`, and the
  gate reads a wide `Bound` `Suspect`. Never a tightened number, never a
  silent pass.
- **Held bounds subtract before anything is proven.** A body whose held
  boundary carries a nonzero proven bound — a feature-built body placed, swept off a
  non-axis-aligned sketch plane, drawn on a plane whose origin the carrier
  lift adds to inexactly, or stitched from a bounded topology
  (`bodyGeom.delta`, §2) — clears only what exceeds the summed bounds
  (evaluator §10): the pair's proven `lo` is the held-boundary `lo` minus
  both bodies' bounds, and the row's `Bound` folds them in. The point term
  of `bodyGeom.delta` is the largest rounding any carrier anchor's own lift
  through the payload's frame and placement committed, measured exactly per
  point (`clearance.CFace.LiftRound`), so an unplaced, axis-aligned,
  feature-built body whose lifts are exact for its own coordinates (an
  integer origin and integer coordinates, for one) keeps `bodyGeom.delta` at
  exactly zero, and the subtraction is exact nothing for it. A revolve adds
  its carriers' axis gap (§2), which is zero for an integer profile about a
  coordinate axis and covers the axis re-expression, an axis snap and the
  axis's own error everywhere else. Witness points
  are float samples the kernel never reads as recorded boundary points, so
  their lift charges nothing here; the coarse enclosure charges each its own
  gap from its carrier instead (above).
- **A vertex widens the row by its own bound.** The kernel reads every
  topology vertex as a candidate, and each is lifted through its own float
  construction: a partial revolve's cap corner through the held cosine and
  sine of its end angle, times a radius that can be the whole distance to a
  far axis. Its proven bound (`Vertex.Position`) can therefore exceed every
  carrier term. `pairkernel.DeltaWiden` widens by `bodyGeom.widenDelta`, the
  larger of `delta` and the body's largest vertex bound, which is `delta`
  itself wherever no vertex bound exceeds it. The §6 certificates read
  carriers alone and keep reading `delta`.

## 6. Touching pairs

At a touching pair `lo` can never rise above zero, so the positive-gap proof
cannot run; the contact itself must carry the disjointness proof. **A pair is
proven touching when every zero-distance contact is a certified tangential
contact whose outward material normals strictly oppose, and the boundaries
provenly do not cross anywhere else.** Opposing outward normals — the face's
`reversed` folded in, so a hole wall's outward normal is its surface normal
negated — put the two materials on opposite sides of the shared tangent
plane, which clears the interiors locally at the contact; no crossing
elsewhere, plus the §2 witnesses outside, closes it globally. Aligned normals
at a contact are the opposite verdict: the materials sit on the same side —
a body pressed into material, or touching a wall from inside it — and the
pair is proven not disjoint (§7).

The certified contact types, each a closed-form fact of the shipped surfaces:
coplanar `Plane` × `Plane` with opposing normals and trims that overlap — the
stop-built extrude case, a body extruded to a stop on another body sharing
that plane cap against cap; `Sphere` × `Plane` at the foot point; `Sphere` ×
`Sphere` on the center line; `Plane` × `Cylinder` and `Plane` × `Cone` along
the tangent ruling; parallel external `Cylinder` × `Cylinder` along the
common ruling. Each certifies its whole contact set in closed form — a
point, a ruling segment, or for the coplanar cap-on-cap case a 2D REGION,
the positive-area overlap of the two trims — so the opposition test
quantifies over all of it, not over samples. The plane pair certifies only
when the trim overlap has positive area; trims meeting along an edge or at
a vertex alone are the undecided case below. Anything else at distance
zero — a curved-on-curved osculation, a contact through an edge or a
vertex, a contact set the kernel cannot describe in closed form — is
undecided: no row, `Suspect` (verification §6). The blessed answer is `Gap` `Exact` zero, and it passes
the near-zero gate on its own terms (§1).

Every one of these certificates is an EXACT material-side claim about where
the two boundaries lie, so it runs only when BOTH bodies' `bodyGeom.delta`
(§2) are exactly zero, or for a ruling certificate their carrier part
(below). A body whose carriers are displaced — placed, swept off a
non-axis-aligned sketch plane, lifted inexactly through its plane's origin,
or stitched from a bounded topology — cannot honestly certify that its carrier plane IS the boundary it
would be certifying against, and a displaced certificate has nothing to widen:
the blessed answer here is an `Exact` zero, and there is no such thing as an
approximate one (§1). Such a pair therefore reads undecided — `Suspect`, no
row — rather than a zero the widening cannot stand behind. This is a
refusal, not a narrower answer.

The kernel certifies the coplanar plane pair and the two ruling families
today; the sphere and cone contacts stay undecided. A ruling certificate
proves a separating plane whose exact unit normal is a signed coordinate
axis, the only exactly unit direction with dyadic components. Both bodies'
complete extents along it (`payloadExtent`) must lie on their own sides. For
`Plane` × `Cylinder`, the axis is exactly parallel to the plane at exactly
the radius on the plane's outward side, and the whole tangent ruling lies
inside the plane trim. For `Cylinder` × `Cylinder`, the axes are exactly
parallel, their offset is exactly the radius sum along the normal, and the
two axial windows overlap with positive length. Each tangent azimuth must lie
inside its cylinder's angular trim with margin, so a ruling on a trim edge
stays undecided. The kernel keeps the two faces, the separating plane and the
exact ruling ends for the contact manifold
(`agent-docs/multibody-dynamics-design.md` Part G §4.5). A ruling certificate reads only
carriers and exact payload extents, so its gate is each body's carrier
displacement rather than the whole `bodyGeom.delta`: a full revolve's
end-angle displacement places only seams and witnesses on its complete
surface of revolution and moves no carrier, so it does not refuse the
certificate. Every other displacement term still does.

A cylinder or sphere radius that carries a bound (`CFace.RadiusBound`, §6.1) moves that carrier along its own radius.
The kernel adds the largest such bound of each body to the displacement it widens a gap by, so no gap beside a rounded
arc reads narrower than the record allows. The coplanar plane certificate reads no radius and does not change.

### 6.1 A gap of zero from one shared point

Where another proof has already found a pair's interiors apart (box separation, §2 of the interference design, a
proven-empty Cut or intersection) and no route measured the asked gap, the two bodies are zero apart exactly when
they share one point. This rule does not call the pair touching in the §6 sense and gives no contact set, so it
needs no opposed normals and no separating plane. `internal/clearance/contactpoint` proves such a point between two
carrier faces: two exactly coplanar plane trims with positive-area overlap; a plane along a cylinder's axis at
exactly its radius, or at exactly the radius from a complete sphere's center; two complete spheres, or two cylinders
on parallel axes, whose circles touch exactly or are one circle. `pairkernel.SharedPoint` also takes a point of a
turned solid that its record states exactly (an end of a whole meridian line on the axis, `contactround.AxisPoints`)
on a plane face.

Every surface equation is read in exact numbers, and no point is accepted because it is close. A point of a plane
trim or of an angular window counts only when it is inside by more than the kernel's margin. A prism cylinder's axial
window is the rounded difference of its two levels, so a point counts only inside it by more than the same margin, and
two coaxial cylinders need an overlap longer than it; ends that only meet prove nothing. A cylinder or sphere whose
radius carries a bound (`CFace.RadiusBound`: a rounded arc radius, or a placement that is not an exact isometry,
`proofbound.PlacementDefect`) is refused. Faces are read from a body only where `bodyGeom.carrierDelta` is zero and no wall is moved. A body whose record is one complete ball is
read from the record (`contactround.SphereAtPose`), so the rounding of its revolve carrier does not apply to it. A
pair with no proven point keeps `DiagUndecidedClearance`.

## 7. Feeding the report

**The kernel serves two callers, and only one of them is opt-in.** The
partition is always owed: verification §1 computes `Interferences`
unconditionally and holds the pair partition to proof, and verification §6's
absence standard makes a pair-in-neither-list a claim a `Sound` report must
have proven — so the disjointness proof (`lo > 0` + nesting excluded, or a
§6 contact) runs for every undecided pair whether or not anyone asked. The
measurement is opt-in: `WithClearances()` — which takes nothing, because
`Gap` is a measurement and not a verdict (verification §2) — additionally
refines each proven-disjoint pair's interval to the §5 gate target and emits
the row. The split is exactly verification §2's line: the partition is a rung
the caller is owed unasked; no rung needs a gap the caller never asked for.

- **Rows exist only for proven-disjoint pairs** (verification §1). A
  box-proven pair (shipped, evaluator §10) is already partition-decided, but
  its row still needs the kernel: box separation proves disjointness, not the
  gap — the box distance is a lower bound, not a minimum.
- **Interference PR 1 makes overlap and uncertainty distinct.** `lo` that
  cannot clear zero with no certified contact, a budget-exhausted refinement
  whose `lo ≤ 0`, and an
  uncertified cast are `boundaryaudit.PairUndecided`. An admitted boundary crossing, an
  aligned-normal contact whose material sides prove shared interior, or a
  nesting witness is `boundaryaudit.PairOverlapping`. Neither emits a `Clearance` row. The
  overlap relation proceeds to the containment-volume or read-only intersection
  path of `agent-docs/interference-design.md`; if neither bounds the complete overlap
  volume, the pair makes the report `Suspect` without losing the relation the
  analytic kernel already proved.
- **`WithClearances` asked with no pairs answers the empty list** — non-nil,
  the shipped `[]Clearance{}` — a document of zero or one proven solid has no
  pairs, and the empty list is that answer in the shape verification §1 gives
  every pair result: an answer, never an absence.
- **The gate reads pair geometry.** A `Gap` is a `Measurement` of Kind
  Length: `Ref = max(|Value|, Quantum)` with `Quantum = δ = ε × D`, `D` the
  **pair's** diameter exactly as verification §3 defines it — the greatest
  distance between two points drawn from either body. The evaluator READS
  that `D` from points each body proves lie on it, each charged its own
  proven gap (`pairkernel.PairGateDiameter`, verification §3), and the reading may
  understate the true diameter; verification §4 already
  admits exactly this for its own body-diameter reading, which understates a
  curved body by the chord error and by its own rounding step, because a
  floor's ingredients are magnitudes, not
  answers, and understating `D` lowers the floor — the only safe direction:
  it can demand more of an answer, never admit one. The definition is the
  parent's, untouched; only the reading is the evaluator's. A `Gap` beyond
  tolerance makes the report `Suspect` directly (verification §6, the last
  rung).

Worked, at the default `rel = 1e-3`:

| pair | closest features | kernel path | `Gap` | pair `D` | reads |
|---|---|---|---|---|---|
| 10 mm cube at origin; 10 mm cube at x∈[13,23], y∈[12,22] | two parallel vertical edges | box gap | √13 ≈ 3.606 mm, `Approximate` | ≈33.4 mm lower bound | passes |
| the same cubes stacked 2 mm apart via placement | facing caps, trims overlap in projection | face × face plateau CF | 2 mm, `Approximate` | 26.2 mm | passes |
| a stop-built stack sharing its cap plane | coplanar caps, opposing normals | §6 contact | 0 mm, `Exact` | — | passes on its own terms (verification §5) |
| two tori, parallel axes 30 mm apart, major 10, minor 2 | tube to tube | circle × circle P8, ⊕ | 6 mm ± 5e-10, `Approximate` | ≈54 mm | passes — 5e-10 ≤ 6e-3 |
| a cone face near a torus, budget out at `lo` = 0.5 mm | — | BB, coarse | 0.8 ± 0.3 mm | 40 mm | row stands, **`Suspect`** — 0.3 ≫ 8e-4 |

The last row is the honest coarse answer: the partition is decided — disjoint,
proven — and the measurement is not to the figures asked, so the row exists
and the gate says so.

The box-gap path applies only to unplaced rectangular prisms with axis-aligned
frames and exact bounds. It computes the distance from the six box planes
with bounded arithmetic. An irrational distance such as √13 carries a
rounding bound; contact and near-contact use the general kernel.

## 8. Increments

PR-level staging inside evaluator increment 3, each staged answer reading per
evaluator §11's rule — a question the evaluator cannot answer is accepted and
reads `Suspect`, never an error, never a silent pass:

| PR | lands | still `Suspect` after it |
|---|---|---|
| 1 | the tier enumeration + exact admission, every CF cell, the P4/P8 certified brackets, the nesting exclusion, coplanar `Plane` × `Plane` contact, report wiring — rows, the empty list, the `Gap` gate, pair `D` | cone-involved pairs near contact (coarse enclosure interval only: proven disjoint with a wide honest row when even the coarse `lo` clears zero, undecided when it does not); every non-coplanar contact type |
| 2 | the `BB` refiner (the 1- and 2-variable azimuth searches; the `Minor ≥ Major` torus downgrade path), the coaxial and co-directional 2D reductions | non-coplanar contacts |
| 3 | the remaining §6 certified contact types | osculating and edge/vertex contacts (§9) |
| 4 | the windowed nested cell (§4): a sphere or cylinder face whose spine window lies strictly inside a sphere or cylinder carrier, read without an oracle answer, and its edge-tier twin for a circular edge about the same axis. Tests: `TestRcf47dfcaaa9f8970` (two cylinder faces, anchors `1e-14` apart, `Gap` within `2·tol` of `0.5`, with a ball in a bore, a pin in a ball, a ball in a ball and a pin tilted `1e-12` rad in both orders, red when the cell is deleted: undecided; a pin that fills its bore stays undecided, red when a lower bound at or below `tol` is admitted); `TestR49e4db397242bdfe` (a pin of radius `5` and half-height `5` turned `1e-6` rad about `X` through its centre in a bore of radius `5.5`, `Gap` within `1e-7` of `0.5 − 5e-6` and the lower bound at or below the true minimum, red when `d_sup` reads the window's midpoint instead of its ends); `TestR9c984b6ded2842f4` (a bore's rim outside a pin, a pin's rim inside a bore, a bore's rim around a ball and a tilted pin inside a rim, each `1e-14` off, `Gap` within `2·tol` of `0.5`, red when the twin is deleted: the coarse zero); `TestR48677a750a853444` and `TestR45ad0df001e29de1` (a rim of radius `30` axially clear of a pin and a short pin axially clear of a bore, each lower bound at least the boxes' `12` with a finite upper bound, red when the windowed bound replaces the coarse enclosure); `agent-docs/linkage-check-design.md` §11's scene 8 | a pin that fills its bore; a circle spine in the undecided band |
| 5 | the pin-in-bore band readings of `agent-docs/clearance-band-design.md` §4: the circle pair band, the crossing annulus and the rim height band | that document's §5 and §6 |
| 6 (planned) | the flat-feature readings of `agent-docs/clearance-band-design.md` §5 | that document's §6 less the near-parallel plane faces |

A faceted Boolean result, a mitred sweep and a coil reach no
carrier model here either: `agent-docs/interference-design.md` §3.2's exact planar
arm partitions such a pair after this kernel leaves it undecided, carrying the
held displacement into the published interval rather than discarding it. A
`loftPayload` has no analytic adapter in these stages. A requested
`WithClearances` gap involving it remains `Suspect` until that adapter lands.
The staged test MUST prove a bounds-disjoint loft pair has no `Clearance` row
and reports `Suspect` before the adapter lands.

Modify reach DX6 specifies boundary readers for `capBlendPayload` and
`stackedPrismPayload` without a weaker clearance proof. A reader emits
only exposed analytic faces and omits cancelled slab interfaces. Any new face
cell this kernel cannot certify follows §7's existing undecided result.

The `stackedPrismPayload` reader is §2's stacked model. The cap-loop
chamfer's DX6 cell is staged: this kernel builds no boundary model for a `capBlendPayload`, so boxes may still
prove a pair disjoint on their own, and every other requested pair involving one
returns `Suspect` until trimmed patch faces have a certified kernel reader.
Admitting a trimmed patch face without a proof of its
trim would yield a false disjointness certificate, which is worse than an
undecided pair — `Verify` would report a clearance the geometry does not have.

An all-planar `stitchPayload` (agent-docs/surface-design.md §6.4) with a recorded
triangle set has §2's carrier model, `clearance.BuildStitchBodyCarriers`, whatever its vertex
bounds: a bounded body charges its largest vertex bound into `bodyGeom.delta`
(§2). Its mesh publishes a zero occupied-volume proof only when the body is
CLOSED, every vertex carries a proven bound of exactly zero
(`stitchbounds.ZeroBound`), and its lumps are proven separate
(`agent-docs/tessellation-design.md` §2's `stitchPayload` row). Such a body passes
`booloperand.RequireVolumeProof` (`internal/booloperand/volume_proof.go`), so a
pair the kernel proves `boundaryaudit.PairOverlapping` for it reaches a real
`Interference` row through the ordinary mesh boolean. A placed stitched solid,
or one closed by the CURVE weld certificate at a nonzero class bound, publishes
no occupied-volume proof: its clearance reads through the bounded carrier
model, and an overlapping pair stays `Suspect` (`DiagUnsupportedPairPayload`,
the volume-proof message) rather than a falsely decided interference.

## 9. Open questions

- **Contact breadth.** Osculation (equal-curvature touching), vertex and edge
  point contacts, and contact sets with mixed tangential/transversal pieces
  are all undecided by §6's set. Which of them real models produce often
  enough to certify?
- **A clearance witness.** Should `Clearance` also name the closest point
  pair (two `VecMeasurement`s)? The core §5.3 shapes allow it; verification
  §1 does not currently carry it.
- **A refinement budget knob.** The depth budget is fixed and deterministic;
  is a `VerifyOption` for it a spec the caller should be able to state?
