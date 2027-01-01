# Revolve and Loft contact design

One part per Revolve/Loft contact topic. Each part keeps its own decision IDs and `§` numbers; cite a `§` number as "Part name §N".

## Contact graph

This private graph names source events shared by a finite Revolve boundary and
an authenticated, cone-trimmed `LoftFaces` body. The producer is the current
`certifyRevolveLoftFacesSource` certificate and its complete face-pair census.
The graph does not establish a closed joined boundary or admit `Union`.

### Source ownership

The graph has one entry for every ordered pair of live Revolve and trimmed
`LoftFaces` faces. It also has one entry for every source cell in the census
manifest, including strict-side cells on pair misses and vertical cells with
no retained wall. A retained cell belongs to exactly one pair. Its identity
includes the live face, `FeatureRef`, source segment and span, LoftFaces band,
and exact source and band-time intervals. Miss cells own no seam station ID.

An occupied heel-cap arc has one pair entry and two distinct endpoints. Each
endpoint must have the unique source-side cell proved by the heel-arc
side-tie check against the graph's own census. A whole radial Sketch arc contact has one
complete station run. All cap endpoints and stations receive IDs from one
counter, so unrelated event kinds cannot share an ID. No ID is inferred from
nearby held coordinates.

### Held anchors and freshness

The checked open-patch constructor uses the live graph, selects one whole-arc
run by exact source interval and live face, and checks each station of the
run, in order, against the actual seam index in both open patches. It checks
the shared held point, each side's vertex bound and that the run's station IDs
are distinct. The patches carry no IDs; the run keeps them.

The cap-ring blank-shell constructor selects a graph run and its occupied cap
arcs. After building, it binds every station ID to the actual shell seam index
and compares that point with both checked open patches. Each cap endpoint ID
must name exactly one ring vertex and retain its unique tied side-cell ID.
The ring's held point and blank-side bound are checked. Duplicate or missing
shell, patch, ring, or side-cell anchors refuse.

The multi-run blank-shell consumer inserts every graph whole-arc run and every
occupied cap arc into one closed Revolve shell. Each cut must lie strictly
inside its authenticated meridian section. Cuts on one section are sorted by
their exact meridian fractions; equal fractions refuse. One angular grid is
shared by every ring. Stations from different runs may use the same exact ray
and still name different held vertices on their own rings. Two stations from
one run or a cap endpoint and a station on one ray refuse. Every station and
cap source box must stay in strict angular order beside its neighboring rays.

The constructor binds every station ID to its shell vertex and both checked
open-patch vertices, and binds each cap endpoint ID to its ring vertex and
live side cell. Each shell triangle records its Revolve section, adjacent
ring band, angular ray interval and triangle half. The shell repeats the
orientation, crossing, Euler, positive-volume and face-bound audits. These
records do not classify a triangle as retained or removed.

### Vertical source contact on the blank shell

The vertical-trace consumer builds the live graph and all-run shell. It
selects one constant-X source cell by its graph ID and finds the cap arc with
that cell's section and blank face. The graph's two endpoint-cell IDs choose
the path ends. Exact mapped source endpoints link every retained piece on
that planar side; a missing piece, extra component, changed root bracket, or
duplicate owner refuses.

The supported path uses exact mapped two-control lines and live Sketch arcs
whose positive similarity maps their center to the Revolve axis. Every line
and arc has a strict angular derivative in the positive radial half-plane.
Lines adjacent to an arc must leave its circle radially; nonadjacent lines
must have disjoint exact control hulls. Each piece lies inside the cap circle
except at its graph-owned root bracket. Other curve and path classes refuse.

The consumer finds each piece's crossing with every shell ray. A ray may meet
different path pieces more than once, including a cap endpoint and the inner
arc. Exact source parameters bound line crossings; centered-arc radius and
ray direction bound arc crossings. Each adjacent pair of held path vertices
must fit one ray wedge. The line segment's endpoint boxes and the arc chord's
angle bound charge source-to-held displacement; a bound at or above 0.1 mm
refuses.

Every affected planar fan wedge is split by its ordered radial contacts and
source edges. Exact edge-crossing checks and ear clipping triangulate each
bounded region. Each emitted triangle records one original section, ring
band, and ray wedge. The rebuilt shell repeats orientation, Euler, exact
facet-crossing, positive-volume and face-bound audits. The trace does not
classify retained LoftFaces faces or produce a joined Union boundary.

A stored graph is checked against the live graph before later use. The
comparison includes every pair verdict, cell owner and exact interval,
complete station run, and occupied cap arc. A changed source station, face,
reference, interval, root, or event ID refuses. Graph records
and the open patches remain construction pieces; the retained LoftFaces faces,
joined shell, boundary displacement, and occupied-volume proofs are separate.

A top-level consumer (the all-run shell, the cap-ring shell, the vertical
trace and the clear-patch context) opens one call scope. Inside it, the source
certificate and contact graph of a body pair are built from the live bodies the
first time a check needs them, and every later check in the same call reuses
them. A census is derived once per source certificate in the call. Nothing
inside a call edits the bodies, so a rebuild inside the call would produce the
same records. Separate top-level calls never share a scope, so a body changed
between calls is certified again and a changed record refuses.

### Clear blank-shell triangles

A clear-patch consumer constructs the graph and all-run shell from the current
Revolve and trimmed `LoftFaces` producers, then tessellates the actual trimmed
tool at `VerifyAll` with the caller's chord tolerance. A candidate triangle
must retain its source section, face origins, ring band, angular interval,
held vertices and sufficient face bound. The tool mesh must publish an embedded
boundary and an occupied-volume proof. A missing or changed producer,
provenance record, bound or proof leaves the candidate unclassified.
The source certificate records the trimmed body's faceted proof data by value.
The consumer compares its `VerifyAll` mesh with a fresh payload restatement,
then copies the audited shell and mesh into its private classification context.
Candidate distance and point queries read only those copies. Before each
single-triangle classification, the consumer compares the complete proof data
of both copies with sealed values and rechecks the source records and live tool
payload. A changed body or context cannot borrow an earlier proof.

For every tool facet, exact triangle-distance predicates must prove a gap
strictly greater than the sum of the shell's complete face bound and the
tool's mesh bound. A candidate beside a contact run or trim-cap arc generally
cannot pass this test and stays unclassified. The exact interior centroid is
rounded with its displacement charged against the gap. A verified point query
must classify that point as inside or outside the trimmed tool. The gap then
keeps the tool boundary away from every point of the connected shell triangle,
so that one point's occupancy labels the whole triangle. An undecided or
boundary point query leaves it unclassified. These labels do not select a
retained mask, build the LoftFaces side, close a joined shell or admit `Union`.

## Sector Boolean

### Source admission

The first public `Union` route accepts a finite, unplaced, full Revolve of one
closed Sketch section and one point-Loft sector after authenticated toe Cut
and heel Intersect. The Revolve's axis is world X, or any axis through the
world origin that lies in a world coordinate plane; every step reads that
axis as `agent-docs/revolve-axis-design.md` states. This document states the
construction in its world X form, which that document generalizes. The section consists of whole straight edges.
Exactly forward-collinear edges become one geometric span; every such span
keeps the complete set of recorded source roles and its retained face. The
section has one axial span. A candidate root span must have a finite positive
conical surface, and its recorded meridian is compared with that surface over
the source fan's complete axial reach. No fixed number of geometric spans
enters this source certificate.

The point-Loft source must still be the current Sketch profile, revision,
frame and ordered entity list recorded by Loft. Sketch alone certifies two
exact crossings against the reported cone. The first admitted class has two
connector-line crossings next to one strictly inside root arc. The second
has two fitted-spline crossings with strict source-side transitions and a
strict local coordinate derivative. All other whole entities need strict
Sketch side certificates with margins above the source-fan displacement and
finite-meridian allowance. A whole arc takes its side from Sketch's general
arc proof, which covers any counter-clockwise arc shorter than a half turn at
any position, such as a tooth's concave fillet arcs between its flanks and its
run-out lines. decad reads the certificate's side and margin and never
re-proves them. A missing, stale, approximate or ambiguous answer refuses the
route. A curve whose margin is not above the allowance takes the charged side
question below. A Partial edge is admitted only on the fitted route and only
when Sketch reports its bounds exact (`TExact`). Two kinds qualify. A fitted
spline fragment must record exactly the span Sketch reports, in the edge's walk
direction, and its cone crossing must lie strictly inside that span. A circle
fragment, the root of a tooth whose involute base circle lies inside the root
circle, has no Sketch side certificate, so decad proves its side itself: an
exact rational interval box around the reported parameter range, widened by a
fixed relative slack and one ulp, with the sign of the cone residual over the
box and a margin above the same displacement allowance. The fragment may span
less than a quarter turn. It serves as the inside segment. Any other Partial
edge refuses the route.

Sketch's margin is a lower bound that stops at the first enclosure with a
sign, so it can lie far below a curve's clearance. When no operand pair passes
on margins alone, the route asks again with the charged side question
(`revolveproof.CertifyRevolveChargedBoundary`). For each whole curve whose
margin does not exceed the allowance `c`, decad asks Sketch for the curve's side
against a cone that already holds the allowance. That cone has the root cone's
apex and axis and the slope `s'`, wider for an outside curve and narrower for an
inside one, with `|s'² − s²|·h² ≥ c·|A|²`. `h` is the smallest `(p−O)·A` of the
source fan's profile vertices less `|A|` times the fan's mesh bound. The two
forms differ by `(s'² − s²)·((p−O)·A)²`, so a strict side of the second cone
puts the first form above the allowance over the whole curve. decad checks the
inequality on `s'` in exact rationals, and Sketch alone decides the side.

A certificate that needed this question is marked `ChargedSide`. For a marked
certificate an `ErrUnsupported` from the sector route, from a later serial
`Union` with its join, or from the coaxial cylinder `Cut` of its join is a
decline: the next route takes the operands. The pair fold of a many-body
`Union` runs without the question (`revolveshell.WithoutChargedSides`), so a
set the sector route declines is folded as pairs of mesh Booleans.

A join under a marked certificate retains its sources' surfaces as that mesh
Boolean does (`retainSourceTags`). Each Revolve face group takes the fields
`facetedrecord.SourceTag` reads from its face, and each sector cap cone is
marked `Retained`. The Revolve is unplaced, so its tags state no departure. The
coaxial cylinder `Cut` of such a join retains the tool's side the same way
(`sectorBoreWall`). An untouched face or circular rim therefore reads to a later
`Fillet`, `Chamfer` or stop as it reads on the pairwise join. Each of these groups
is also `Structural`, so a face the retained reading declines, such as a tip cone
that reaches its apex, keeps its surface and its normal. A join under an unmarked
certificate keeps structural tags.

The ring of a marked join has a station at the Revolve's own seam, the angle zero
of its `AngleBasis` (`SectorSeamAnchor`), and each ring numbers its vertices from
it. A closed edge starts at its lowest vertex, so every closed rim that no
sector touches starts at the exact point it starts at on the Revolve, and
`EndpointAt` with that point selects it. The bore ring of the join's coaxial `Cut`
starts at the same station. A ring of an unmarked join numbers its vertices from station zero, whether or not it
holds the angle zero. The regular stations are spaced from the seam. When a
sector's root covers the seam, the source cap gets a root station at the seam's
angle in the source's own frame, and that sector's placed station is read as the
angle zero; its distance from the ring vertex is part of the measured snap. A
sector that ends within `1e-9` rad of the seam is `ErrUnsupported`, so the next
route takes the operands.

The certificate retains ordered section spans, both axis endpoints through
the axial span, root face and cone, Sketch crossing/side answers, source
revision, sector endpoints, pre-refinement exposed loop, and crossing bound.
The exterior path chooses the unique pair of source fan cells that contain
the two contacts. The fitted route uses Sketch's parameter brackets, local
coordinate derivative and recorded Loft stations. Both routes charge the
crossing enclosure separately from the source fan displacement.
The loop keeps source group and root-contact labels on each edge. The joined
body retains the original sources and published boundary, occupied-volume
and area allowances. Placement clears
the direct join certificate and records an authenticated rigid copy of the
original trimmed source.

### Sector construction

The builder meshes every recorded meridian span at one shared angular plan.
It omits a root-face interval only where a certified sector cap replaces that
interval. Its rings follow section order, so a shoulder or split cap adds a
ring without changing any positional profile role. The source cap is
triangulated and refined before placement by each authenticated axis
rotation.

Every root station of the cap lies on the root cone's own trace in the
source plane before the triangulation, and no refinement splits a root edge: the
midpoint of a root chord lies off the trace, and a cell built on it would cross
the ring. The builder halves each root interval once per cap subdivision, so the
ring is as fine as the cap. `triangulation.SwapEdges` then replaces interior
edges whose opposite angles add up to more than a half turn, because the cone map
bends a cell thinner than its curve into a fold.

The original unplaced source controls each cone map; placement is
applied once after that map. The placed caps share the exact ring vertex IDs
at every root station.

A copied sector's axis-X placement has zero translation and no reflection.
Its X/YZ cross terms are exactly zero, its YZ block has the proper rotation
relations, and its held X basis length differs from one by at most one float
step. `MapChargeOf` charges that axial basis defect in source and cap placement
bounds. The builder also checks each placed cap's measured snap to the shared
root ring. A larger axial defect or a tilted axis refuses this route. About a
general axis, `massmoment.AxisRotation` admits the copy and charges its drift
(`agent-docs/revolve-axis-design.md` §4.5, §5.5).

Repeated sectors whose complete trimmed source solids are separate by one
certified projection for every pair each get their own cap. Other sets go
through "Crossing sectors" below. The builder first checks expanded
world-coordinate ranges. When those ranges overlap, it chooses a YZ direction
from the held box centers and projects every held source vertex with exact
rational arithmetic. Each projection range expands by the source spatial
bound and authenticated placement charge. A direction whose enlarged ranges
overlap leaves the pair unproved; choosing the direction alone proves nothing.
A seam is selected from the
unused angular complement. Each pair of root intervals must remain separate
after source mesh, crossing, and placement bounds are converted to an angular
allowance at the finite root radius. The seam uses held root intervals and
those pairwise margins; it is not a separate Sketch side certificate. All
admitted sectors use one ring mesh.
Serial and variadic `Union` use the same constructor; serial joins retain the
original Revolve, source certificate, placed sources, and dynamic ring IDs.

The volume bound compares the true solid B ∪ T with the held one P ∪ L. B is the
Revolve, T the sectors cut by the root cone, P the polygonal hub and L the held
sectors. The mesh is the boundary of P and L with their shared root faces cancelled:
both use the ring's vertices there, and a root face between two stations is plane.

- At one axial position, span i of the meridian bounds a disk Dᵢ of B and an
  inscribed polygon Pᵢ of P. A point is in B when it lies in an odd number of the
  disks, and in P when it lies in an odd number of the polygons. So B and P agree
  outside the wedges Dᵢ \ Pᵢ. P can leave B: a groove's inner chords add material.
- Let K be the uncut sectors and K' the held ones, so T = K \ D and L = K' \ Pᵣ,
  where D and Pᵣ are the disk and the polygon of the root span. Outside the wedges D
  and Pᵣ agree, so T and L differ there only where K and K' differ outside D. The
  source meshes' volume bounds and the cap errors hold that part.
- About +X the wedges of one span hold at most the sum of r²t³/12 over the angle
  steps t, run along the axis, with r² averaged along the frustum. The bound adds all
  spans, so it holds every wedge, those at the roots included.
- About a general axis no certified scale carries that volume to the denoted map, so
  the ring's chord error is swept over the full area.
- Vertex rounding, the crossing nodes and the gap between the tool's cone and the
  root cone are swept over the full area.

The area bound is the sum of the full upper areas.

#### Crossing sectors

Every member is a loft from the same point over an outline in the same plane, cut
by the same cones. The union of two members is therefore that loft over the union
of their outlines. `sectorGroups` (`internal/revolveshell/sector_group.go`) uses this
only when the source plane's two directions are exactly square to the axis.

`facetproof.CrossOutlines` compares each pair of held outlines outside the hub. Each
outline carries an ordered bound: a continuous map takes the held path onto the true
one from end to end and moves no point by more than the bound.

- No held point of one within both bounds of the other: the true outlines are
  separate, and both sectors stay alone.
- One held crossing: all held points within both bounds of the other outline lie
  within R of it. Each true crossing then lies in the disk of radius R plus both
  bounds. The rim parts that the four outline ends can touch must be disjoint and
  alternate between the outlines. Each true outline then joins its two parts inside
  the disk, so the outlines change sides there, once or several times.
- Anything else is declined: a touch at a station, a second crossing, points that
  stay close further than 0.1 mm from the crossing, or a disk that meets the hub or
  a third sector. A closed ring of crossing sectors is declined as well.

A run of crossing sectors is built as one sector. Its cap boundary follows each
outline up to the crossing and then the next one, in the first member's frame. Each
member keeps its own wall faces; the run has one upper and one lower cone face.
The boundary bound adds twice the disk's radius times the cone maps' stretch. The
volume bound adds the disk's radius times the two crossing chords times the
outline's largest distance from the origin.

A set that is not separate as whole solids gets a finer ring and one cap
subdivision less, so its volume bound stays near 0.1 % of the volume and the contact
audit stays within its work limit.

Each construction must pass connected orientation, a boundary bound within the join's ceiling (0.1 mm unless
`Refine` set a smaller one, `agent-docs/body-refine-design.md` §4), finite area and occupied
volume bounds, and a measured-volume increase over the original Revolve.
The vertex-link audit and the exact triangle contact audit are not construction
gates. The builder records them on the body unrun, `Document.Verify` runs them
(`agent-docs/verification-design.md`, "Unrun held checks"), and a contact leaves
validity undecided.
For each cap whose held triangles form a single graph over the plane normal
to the Revolve axis, the audit may omit pairs within that cap. It proves
strict and consistent projected triangle orientation, opposite use of each
internal edge, one directed boundary loop, and a simple exact projected
boundary. These facts make the oriented triangle chain cover its boundary
region once, so distinct triangle interiors cannot meet. Failed cap proofs
leave every pair in the exact audit. Separate cap families and all cap-wall
and wall-wall pairs always remain in the audit. A family-aware box tree
counts its node visits and leaf comparisons under the existing per-call
scan ceiling before allocating candidate pairs. Large candidate sets use
bounded row batches and compact exact-coordinate tables. Small candidate
sets retain a bounded list. Both paths keep indices over the full mesh.
The collapse check and projected-cap proof inspect every triangle first;
structured Loft audits continue to prepare their complete exact tables.
The audit triangle allowance follows the section-ring and cap cell counts,
with a 1.2-million-triangle memory ceiling. The builder counts the first cap split's cells before it
builds the cap (`pointcone.SectorCapSize`) and starts from a coarser split when they pass that ceiling. The crossing scan allowance is
the smaller of all triangle pairs and 25 million scans per admitted sector.
If the cone cap interpolation term exceeds the remaining boundary
budget (the ceiling less the other terms), the builder splits only cap cells above that term's target. Shared
edges split together. When a root edge is longer than half the other sides of such a cell, the
builder halves every root interval again and triangulates the cap anew, at most four times. It
recomputes the cone cap and full boundary bounds after refinement. Each
construction attempt permits at most three additional cap passes within the
same mesh ceiling; a cap that still exceeds the budget refuses the join.
`Refine` of a join that still carries its record rebuilds it from the record's
certificate and sources under a smaller ceiling, and the record retains that
ceiling for a later serial `Union`. Every other build uses the 0.1 mm ceiling.
A cap station of the tool's upper cone whose Q falls short of 1 by more than the
sample's error is refused, because the cone cap would then reach the far source
plane. When the Boolean that recorded the cone was called with
`MatchingFaces`, a shortfall of at most `pointcone.MatchingFaceSlack` (64 binary64 steps at 1) is taken as the
intended match instead: the station takes the far point, charged for its
distance from the smooth cone point like a station inside the error band. A
larger shortfall refuses. The refusal names the shortfall, and when it is within
that slack it says to call `MatchingFaces` on the Cut or Intersect command that made
the cone cut. Every sector carries the same cap, so the joined mesh grows with the sector
count. With fewer than four sources, the first attempt subdivides each cap four
times; with four or more sources, it subdivides each cap twice. When the
mesh would pass the triangle ceiling, the builder
retries with one fewer subdivision, down to none, without using up an attempt, and cap refinement adds cells back only
where the bound needs them. The sector count has no fixed limit of its own.
The builder makes at most eight construction attempts. Before the next one, a cap
bound refusal lowers the cone cap limit, a placed cap whose root contact misses the ring stations by more than the
seam allowance quarters the angular sag allowance, and an occupied-volume
refusal scales that allowance by a factor from 0.1 to 0.5 set by its measured
margin (`max(0.1, min(0.5, 0.5·gain/bound))`, `internal/revolveshell/sector_join_build.go`). No
cap/root contact starts another attempt. Refusal leaves all operands live. The
source class requires an unplaced, full Revolve about an axis that
`agent-docs/revolve-axis-design.md` §3 admits. Transformed Revolves and
other axes use the ordinary Boolean route or refuse.

### Coaxial cylinder Cut

`Cut` accepts a full centered cylinder spanning both axial ends of a joined
Revolve/point-Loft sector body. This section states the route for a
certificate about world X from a Revolve that passes the frame predicate.
A certificate from the general record branch reads the same route about its
own axis (`agent-docs/revolve-axis-design.md` §9).
It reads the same authenticated section,
ordered ring IDs, source groups, and published boundary, occupied-volume and
area bounds as `Union`. The two spans adjacent to the section's sole axial
span must be planar radial caps. Their ring IDs identify one complete axis
fan per angular station. The cylinder side keeps its source face and origins.
The result clears the join record because a second structural rewrite has no
unmodified source mesh to authenticate.

When the bore radius is strictly inside both cap outer radii, `Cut` removes
both complete axis fans. It inserts two annuli and one cylindrical wall at
the joined ring's angular stations. Every other meridian span and every
untouched triangle must clear the cylinder by the joined and new bore bounds.
The cap census removes one old triangle per cap and station, then adds six;
the net count increases by four per station.

When the bore radius lies strictly between the low cap outer radius and its
adjacent straight band's outer radius, `Cut` solves that band's one crossing
with exact rational source coordinates. It removes both cap fans and exactly
two band triangles per station. It inserts the clipped band, the high annulus
and the cylindrical wall. Every other section span and untouched triangle
must clear the bore. This census increases the triangle count by two per
station. Equality at either band radius refuses the route.

The retained Union station gaps are rechecked with rational intervals. The
circular bore ring bounds its own trigonometric rounding and chord sag at
those stations. Existing bore callers keep their 0.025 radian station limit (`circularbounds.BoreRing`);
this route supplies the certified joined ring's largest step and requires a
0.1 mm result boundary bound. The rewrite limits stations to 4,608, audited
triangles to 1,321,696 and audit scans to 400 million. It checks connected
orientation before building a result, and records the vertex-link and contact audits unrun.
The station limit is `revolvemesh.SectorBoreMaxStations` (4,608). Chord sag grows with the square of the angular step,
so a fitted-route join that starts at a quarter of the plain sag halves the step and doubles the stations.
`TestRba8b9165096b5d16` accepts rings of 2,304 and 2,368 stations and refuses one past the cap.
The result audit proposes each copied face group and each half-annulus as a
projected YZ patch. It proves each patch from the result triangles; failed
proposals retain every pair. Only pairs inside a proven patch leave the exact
contact audit. Cross-patch, patch-to-wall and all unproved pairs remain in it.
The grouped box tree counts its work under the same 400-million ceiling.
Above one million candidates, its row queries are separately preflighted
under that ceiling and classified in bounded batches without a complete pair
list. The result does not reuse the earlier Union's contact verdict.
The occupied-volume allowance adds the cylinder's radial shell to the
joined allowance. A clipped band also adds its side shell and crossing slab.
The area allowance includes the held areas and new wall. Failed checks leave
the target and tool bodies live.

The real neutral acceptance model uses a tapered Revolve hub whose outer cap
has two exactly collinear source edges. A separate Sketch makes a radial lug,
point-Loft makes its solid fan, and two real conical tools trim its toe and
heel. Public `Union` passes `Tessellate(0.1 mm, VerifyAll)` for both straight
connector and fitted flank sources. The mesh has Euler characteristic two,
both verification flags are true, and the joined computed-volume lower bound
exceeds the hub's computed-volume upper bound. Its joined faces retain both
split-cap source roles and an analytic root cone.

### Coaxial trim Cut

`Cut` also accepts a Revolve about the join's axis whose bounding box lies wholly past every recorded sector along
that axis, on either side. The certificate is about world X. The tool is unplaced and its axis direction is world +X.
A true sector lies within its source's mesh bound of the held vertices, and a turn about X moves no point along X, so
the tool meets no sector. Then `Cut(Union(B, T…), C) = Union(Cut(B, C), T…)`, and the route builds the right side:

- the exact common-axis route cuts the recorded Revolve by the tool into one section with no rounding;
- Sketch certifies the recorded sector against that section, under the same boundary proof as the join took, and
  exactly one conical face must pass;
- the section-ring builder rebuilds the join from the recorded sources under the join's ceiling.

A face of the cut Revolve takes the roles of the operand faces it lies in, which are the names the mesh `Cut` gives
it. A role of the recorded Revolve's own is replaced by the names the join gives that face, so a further trim keeps
them. The result is a join with its own record, so `Refine`, a later sector `Union` and the cylinder `Cut` read it.
A join that is placed or modified, a tool that reaches a sector along the axis, and any step that does not pass keep
the ordinary Boolean (`internal/revolveshell/sector_trim_cut.go`).

### Public routing

Public serial and variadic `Union` use the same certified section-ring and
sector-cap builder. The root routes collect the placed copies;
`internal/revolveshell` certifies the sources (the recorded Revolve section,
its conical roots and the trimmed sector), traces the exterior loop, builds,
refines and audits the joined body, and attaches its join record. Public `Cut` uses the
joined section record for a centered, spanning cylinder; the Boolean dispatch
hands both operand nodes to `internal/revolveshell`, which admits the cylinder
and builds the annular or straight-band result. The legacy six-line join and
bore constructors are absent. A section with unsupported source geometry or an
unproved contact refuses. Full gear acceptance tests run in `decad-gallery`;
Decad tests use small Revolve and point-Loft producers.

## Operand coarsening

A boolean with a revolve-meshed operand whose mesh at the pair tolerance exceeds a work ceiling requests both
operands coarser, up to eight times the pair tolerance. A revolve-meshed operand is a revolve, or a sweep whose mesh
holds a revolve mesh: a one-span arc sweep, or a composite sweep with an arc span. `agent-docs/tessellation-design.md` §3 owns the ceilings;
this document owns the retry.

### 1. Problem

A boolean chords every operand at the pair tolerance, `meshbool.ChordFactor` (2e-5) times the pair diameter
(`internal/meshbool/chord.go`). A revolve mesh is one meridian chording times one global angular count, so a long
arc of a thick tube asks for more facets than `maxFacetsPerMesh` (65 536, `internal/revolveproof/budget.go`) allows, or more
facet-contact work than `proofbound.MaxFacetPairTestsPerCall` (8 000 000) allows. Facets scale as 1/tolerance.

A torus of major radius 4 and minor radius 1, unioned with a radius-1 stem ending on its tube centreline, at the
pair tolerance exceeds those ceilings at sweeps of 60°, 180° and 300°. `TestR91079246061b5b5e`
(`apitest/revolve_operand_coarsening_test.go`) runs each: the union succeeds through the retry of §2, matches the
grid-integrated volume, and reads a volume bound below 2% of the volume.

A sweep's arc span meshes through the same revolve tessellator, so it meets the same ceilings. A U sweep (line, half
turn, line) of a non-round section, cut by a full-turn groove round one leg, misses the exact groove route
(`agent-docs/sweep-design.md` §19) and meshes the whole sweep at the pair tolerance. The half turn's mesh then passes
the facet-pair audit ceiling, though the tool never reaches it. `TestRffe99f5a1bec040c`
(`apitest/sweep_operand_coarsening_test.go`) runs a flat-chord section and a section with a flat between tangent
bevels: each cut succeeds through the retry of §2 and matches the analytic volume within the reported bound.

### 2. The retry

`booleanBodyWith` runs the pair at the pair tolerance first. When a revolve-meshed operand's mesh is refused with a
work-limit error (`proofbound.WorkLimitError`: the facet ceiling, the facet-pair audit ceiling, or a composite sweep's own facet or
profile station ceiling, `compositemesh.MaxFacets`),
`booloperand.CoarsensOperand` says so and the pair is retried on rungs 1, 2 and 3. Rung `r` requests BOTH operands
at `2^r` times their pair request, so neither is far finer than its partner. The first rung that answers wins.
When no rung answers, the call reports the refusal the pair tolerance hit.

- The request is at most eight times the pair tolerance. `booloperand.MaxOperandCoarsenings` (3) is a constant;
  no caller sets it.
- Only a boolean's own operand request coarsens. `Body.Tessellate` never does, and `agent-docs/tessellation-design.md`
  §3's "refinement may never coarsen" is unchanged for it.
- A held operand (`booloperand.HeldFloor`) keeps its floor: its request is `max(request, floor)` on every rung.
- Each mesh publishes the chording it actually took, so its face bounds, the rim bound, the hidden-tangency slack,
  the result's vertex bounds and `Mesh.Bound()` all read that figure. The result of a retried pair reports bounds
  up to eight times the pair tolerance on its walls. No path other than this retry does.
- A rung after the first may fail for a reason other than a ceiling (an undecided contact, a float fold). The
  retry continues to the next rung regardless. A pair-tolerance failure that was not a ceiling is returned at
  once and never retried.
- A facet-pair audit that exceeds its work ceiling inside one revolve tessellation is final for that request: a
  finer angular count only adds facets, so `tessellateRevolve` returns the audit's own refusal rather than
  refining and charging every attempt's mesh to the cumulative facet ceiling.
- No ceiling or budget changes.

### 3. Measured

The same torus-plus-stem pair succeeds at 60°, 180° and 300° with the retry. Each union volume matches the arc
volume plus the stem volume outside the arc, the latter by midpoint integration, within the reported bound.

### 4. Why not a finer mesh near the contact

Refining the mesh only near the contact (non-uniform angular stations, a per-interval area and volume proof) is not
implemented. A revolve mesh publishes no per-vertex bound, so a face's published bound is its
coarsest chording, and a finer patch tightens no bound any proof reads. The retry changes none of the revolve proofs.

### 5. Test obligations

- The 60°, 180° and 300° torus-plus-stem unions succeed, and each volume matches the analytic value within the
  reported bound and stays under two percent of the volume.
- Each case is shown to fail first: remove the retry and all three refuse.
- A composite U sweep with a non-round section (a flat chord, and a flat with tangent bevels), cut by a full-turn
  groove round one leg, succeeds through the retry. Its volume matches the analytic value within the reported bound.
  Each case is shown to fail first: with the retry limited to revolve operands, both refuse at the half turn's span.
- No test pins a `Bound` literal; bounds differ between amd64 and arm64.
