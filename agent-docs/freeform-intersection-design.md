# Free-form intersection design

Status: Phase A proposal for independent review. All increments below require approval.

This design proposes a compact boundary for selected Booleans and blends that
produce a space curve. It keeps the operation's exact denotation, proves the
topology of the result, and bounds the displacement of any spline representation.
[`spline-design.md`](spline-design.md) owns splines derived from Sketch records.
[`faceted-source-retention-design.md`](faceted-source-retention-design.md) owns
analytic tags on results that hold facets.

| Question | Section |
|---|---|
| Where does the current result first hold facets? | §1.1 |
| How is the first exact intersection and fit proved? | §3 |
| How do compact files keep topology and carry the allowance? | §4 |
| What needs approval, and what still refuses? | §5 |
| What is the landing order? | §6 |

## 1. Problem and scope

The general Boolean in [`evaluator-design.md`](evaluator-design.md) §9 builds
with exact predicates over operand meshes. It retains the cut triangles,
source groups and displacement certificates in `facetedrecord.Payload`.
Analytic dispatch runs first for the classes in
[`prism-boolean-design.md`](prism-boolean-design.md). A mesh result can report
`Plane`, `Cylinder`, `Sphere`, `Cone` or `Torus` on every face and still hold
facets. A retained tag names the source carrier. It grants neither the trim
curve, nor exact incidence of the held edge's vertices with that carrier.
`internal/facetedrecord/edge_curve*.go` recovers lines and selected conics from
certified parents. A sphere and a noncoaxial cylinder can produce a
`FacetedCurve` between two retained analytic faces.

[`api-design.md`](api-design.md) §2.1 explains the design choice. A small fit
residual cannot decide the number of components, where a trim ends, or which
side is material. A mesh Boolean gives exact sidedness and connectivity over
the values it holds and accounts for the displacement to the denoted operands.
`internal/proof` lifts finite coordinates to dyadic or rational values and
implements enclosures and exact predicates. `internal/proofbound` composes
geometric allowances outward. [`faceted-vertex-bounds-design.md`](faceted-vertex-bounds-design.md)
assigns the crossing and chording charges where each facet uses them. Any
compact replacement needs a topology proof and a boundary certificate with
the same meaning.

- `Extrude` and `Revolve` accept Tier A Sketch splines, including fit splines
  and equal-weight NURBS. `internal/splinebezier` and `internal/freeform` work
  over exact rational spans. The `NURBSSurface` and `NURBSCurve` markers carry
  no generic net or trim reader. The section-moment gate refuses unequal weights.
- `Loft` pairs spans and proves station bounds. General free-form lofts hold
  facets over a bounded ruled wall. Certain direct circle-hole lofts and smooth
  `LoftSections` walls carry a NURBS marker. See `loft-design.md` and
  `loft-sections-design.md`.
- `Coil` records screw motion and a bounded chorded shell in `internal/coilshell`.
  Its helix has a recorded formula and a bounded length. Helix edges hold
  `FacetedCurve`. `Thread` cuts a Coil from a rod or bore and inherits the
  mesh Boolean's bounds.
- `Sweep` records straight and circular transport and supports bounded mitred
  and twisted routes. Straight sweeps can use spline prism geometry. Circular
  sweeps measure admitted free-form section walks. The twisted routes hold
  bounded facets. See `sweep-design.md`.
- `GyroidLattice` and the other lattice builders sample an implicit field.
  `SubDMesh` subdivides a cage. Both paths return `MeshBody`.
- Retained `Fillet` and `Chamfer` keep analytic tags where proved and charge
  generated facets locally. See `modify-design.md` Part E and
  `exact-chamfer-design.md`. `internal/spherepipe` and `internal/saddlecanal`
  evaluate particular rolling-ball geometries that could provide future charts.

### 1.1 Measured baseline

Decad `88869eb554bc` and Decad Gallery `63769a5c8ac4`, with public modeling calls,
`VerifyBoundary`, and `export.STEP` at 0.05 mm. The face columns count in-memory
surface variants. Retained analytic carriers can state a departure and can
have polygonal trims. All three exports used the faceted writer.

| Case | Held facets | STEP bytes | Result faces | `FacetedCurve` edges |
|---|---:|---:|---|---:|
| Sphere-cut cylinder | 4,026 | 3,356,534 | 1 plane, 1 cylinder, 1 sphere. Two tags state a departure. | 1 |
| Gallery M2 hex nut | 6,352 | 5,168,582 | 8 planes, 1 cylinder, 2 cones. Three tags state a departure. | 14 |
| Gallery cubepuzzle edge with J2 and pockets | 70,426 | 62,057,132 | 52 planes, 39 cylinders, 7 spheres, 2 cones, 2 tori, 20 `Faceted`. Sixty-six tags state a departure. | 134 |

- The 2 mm radius, 8 mm high cylinder meets a 3 mm radius sphere centered
  at `(0.75, 0, 8)` mm. `Cut` holds facets for the first time.
- The nut's lower chamfer uses a revolved cone in a mesh `Cut`. The upper
  chamfer repeats it. The nut has a plain bore.
- The cube arm's box–sphere `Intersect` reports a departed sphere. The
  block–arm `Union` carries faceted faces on the main chain, before either
  shell cut. J2 adds two torus tags and the pocket cuts add facet groups.

The sphere-cut cylinder read through `bodywire.ReadSTEP` with three faces and
two edges. The nut and cube edge reproducibly stopped at the receiving
triangulator's `degenerate polygon` error, at STEP faces `#8209` and `#100859`.
These readings measure current interchange and do not identify the cause of
the receiver error. The smaller cylinder is the first implementation class.
It exercises curved trim and two incident faces without requiring thread or
fillet reconstruction. The other cases require further admitted classes.

## 2. Held geometry and proof contract

Keep the exact geometry denoted by the operands and operation as the source of
truth. Store an immutable spline record and a certificate against that truth.
Use the existing rational Bézier machinery where it applies. A general record
holds these fields through its owning payload.

- The carrier stores the analytic source or tensor-product rational B-spline.
  A spline records degrees, knot values and multiplicities, finite controls,
  and strictly positive rational weights. Validate counts, domain, continuity
  and weights before conversion. Initially accept clamped spans and explicit seams.
- A trim stores a shared oriented 3D edge and its trace in each incident
  face's parameter chart (a p-curve). Record the active interval, outer and
  inner loops in walk order, and chart transitions. Seam sides use the same
  edge. Each incident trace shares its parameter and endpoint identities.
- The certificate stores the exact source identities and ordered chart or
  interval cells. It proves root existence, uniqueness and coverage, branch
  adjacency, orientation, and separation from every excluded boundary.
- Store two-sided, parameter-matched displacement in millimetres per edge
  span and trimmed face cell. Keep endpoint positions, derivative or normal
  enclosures, and volume and area allowances as distinct claims. Preserve the
  certifier's source records for tighter proofs.

All equivalent incident edge evaluations denote the same held curve and the
same exact edge. A positive distance allowance to truth cannot authorize welding
two different held curves or two unrelated true vertices. Each mesh producer
samples the shared edge once, with one vertex at each seam. Audit orientation,
loop simplicity, edge incidence, shell closure and embedding before publishing
the body. Audit the rendered or exported surface incidence against its own
geometry as well. An exact analytic carrier may appear with a bounded trim.
Its exactness applies to the carrier, and all patch readings account for the
trim's displacement. A fitted face has a bounded reading even when its stored
net is an exact rational object.

Use the deterministic order of operand faces, carrier charts, span intervals
and coedge walks. Canonicalize parameter directions and seam anchors by the
producer's source chart. Charge interval cells, degree, coefficient bit sizes,
net sizes and output triangles on a shared meter before each expansion.
Check cancellation during conversion, certification and mesh emission. Keep
all trials private until the operation commits. Transform, copy and replay
either carry and revalidate the certificates with their own existing map
charges or refuse the new payload path. `Refine` requires a producer that can
reprove the fit. Digests use the canonical record rather than cached mesh order.

## 3. First operation — a spherical cut at the end of a cylinder

### 3.1 Exact input class and topology

Use an authenticated straight, circular, finite cylinder and a complete
sphere with exact parameters in a common cylinder frame. Start with exact
axis frames and representable translations. Extend placement only through the
existing exact transform and denotation contracts. Let the cylinder disk
have radius `r`, its axial interval `[z0,z1]`, and the sphere center be
`(cx,cy,cz)` with radius `R`. Write `d = hypot(cx,cy)` and use exact comparisons
or enclosures to prove `0 < d`, `z0 < cz-R` and
`(r+d)² + (z1-cz)² < R²`. The last inequality puts the *entire* upper disk
strictly inside the sphere and implies the radical below is positive across
the disk. Use a chart in which this is the upper cut. A symmetric lower end
can be expressed by an authenticated axis reversal.

The residual solid over every `(x,y)` in the closed disk is precisely the
interval `[z0,f(x,y)]`, where

```text
g(x,y) = R² - (x-cx)² - (y-cy)²
f(x,y) = cz - sqrt(g(x,y))
```

Both sphere roots exist on every vertical line through the disk. The two cap
tests put `f` strictly between `z0` and `z1` and the upper root strictly above
`z1`. Off the circle there is one boundary point of the new sphere patch at
every XY coordinate. Its boundary is the unique lower intersection on the
cylinder, with no missing branch or self-intersection. The bottom disk, side
strip and spherical graph bound one solid. The opposite edge orientations
follow from this graph, with the sphere cut face facing into the removed
region. Keep the provenance of the bottom plane and the cylinder wall and
attribute the new cap and rim to their generating sphere and cylinder as
appropriate. A stopped exact route takes precedence when it already solves
the input. Equality or an unresolved sign at any admission check declines
this route.

### 3.2 Fit the graph and derive the displacement

Prove a closed interval `[gmin,gmax]` containing the range of `g` on the disk,
with `gmin>0`. Construct a deterministic rational polynomial candidate `q(g)`
for the square root. One candidate source is the truncated binomial series
around a rational upper scale, with coefficients quantized before checking.
Choose the smallest candidate in a fixed degree schedule that passes the
budget and certificate. Use Bernstein coefficients on the full interval or
its ordered subdivisions to prove `q>0` and `|q²-g|≤E`. Then

```text
|q(g)-sqrt(g)| <= E / lower(q + sqrt(gmin)) = epsilon
```

Round the upper result outward. Also prove the held graph
`fhat(x,y) = cz-q(g(x,y))` stays strictly between the caps. Use a straight
rational parameter on each quarter circle (`cos=(1-t²)/(1+t²)`,
`sin=2t/(1+t²)`, `0≤t≤1`, with exact quarter rotations) to restrict `fhat` to
the cylinder wall. Express those four restricted graphs as rational B-spline
spans. Keep their shared graph formula and intervals for replay. The fit
therefore produces one compact edge with four charts, and controlled seam
vertices when a format needs four topological edges. The two incident faces
can refer to the same rim with opposite coedges by construction. Keep the
corner control endpoint shared between adjacent spans and prove that the
parameter maps agree at each chart transition.

On the disk the true and fitted graphs match at the same `(x,y)` and differ
vertically by at most `epsilon`. The side walls correspond by the same
azimuth and the same fractional height measured from `z0`. The bottom is
fixed. This gives a continuous invertible correspondence of the shells and
solids. It proves both directions of the displacement claim as well as the
component and sign counts. Keep a sharper edge bound when its interval allows
one. `internal/facetedrecord` vertex allowances do not transfer to a new fit.
In the edge-only increment they stay with the held mesh, and the separate
edge certificate stays with the spline. In a compact payload the geometric
displacement belongs to the spline and trim cells. A mesh charges that
displacement plus curve/surface chording and final coordinate rounding to the
triangles that use the cells. Do not turn curved cells into a proof based on
their corner bounds alone.

The volume symmetric difference between the graph solids follows from
integrating vertical intervals and is at most `πr²·epsilon`, rounded upward.
Add an independently proved chording contribution before giving a mesh to
`booloperand`. Certify area and normals from derivative enclosures (`q'`
against `1/(2sqrt(g))`) and chart Jacobians. The scalar residual bound alone
cannot bound either. Compute volume and centroid from bounded integration of
the denoted solid or their certified mesh allowances. Publish `Approximate`
and typed nonzero bounds where the arithmetic or the fit incurs a charge.
The public cap carrier is `Sphere` in this class. Its bounded graph stands
for the trimmed region in the held and interchange geometry.
Leave `Face.NormalAt` for a spline and surveys without a complete candidate
proof at their current refusal or `Suspect` behavior.

### 3.3 Generalizations

For other analytic pairs, first prove a finite chart cover in which the
intersection is a unique root in each cross-section. Use interval root
inclusion with a nonsingular Jacobian bound, certified exclusion on the rest
of the domain, and exact branch and trim adjacency across cell boundaries.
Continue a branch only where the two cell proofs identify the same root.
Require a common parameter correspondence and a world-space two-sided bound
on the full fitted span. Samples may choose trial polynomials and falsify
implementation claims. They cannot certify branch existence or coverage.

Sphere–plane and coaxial circle cases with proved conic rims keep their exact
route. A cone–plane trim can be an exact conic. The nut also needs the
intersections with the finite hex flats, exact source cone recovery from its
revolved meridian, and closure at corners and existing planar rims. A round
cone tag reconstructed from a float half-angle does not establish those
claims. The cube edge needs complete local arrangements across several
successive Boolean cuts and blend junctions. A J1 or J2 implementation must
certify its underlying canal, its end collars and its occupied-side geometry
before encoding spline patches. A fillet surface fit needs chart regularity,
endpoint and intended tangency proofs and whole-patch separation checks,
including contact with non-neighboring faces. Thread and helix support also
needs a proof across turns, leads and runouts. Stage those as independent
classes, with their actual producer and receiver integration checks.

## 4. Tessellation, STEP and body wire

### 4.1 Mesh and downstream readers

`tessdispatch` reads the compact payload through an internal adapter. Budget
the requested chord after charging the applicable held displacement and mesh
rounding. Use ordered subdivision over the shared rim for both incident faces.
Certify matched interior triangle cells against the analytic chart or spline
net and its trim. Requests at or below a nonzero floor can succeed only if
the producer reproves a sufficiently tighter approximation. An unresolved
mesh, an uncertified hole or exhausted allocation budget returns the existing
tessellation sentinel for that failure. `VerifyBoundary` must establish a
closed embedded mesh with source faces. `VerifyAll` additionally charges
surface area and occupied-volume proof. A later `Cut`, `Union` or `Intersect`
may use the certified refined mesh through the general mesh path once its
required occupied-volume certificate exists. A compact result by itself
grants no analytic admission to another route.

The viewer consumes `bodywire.ReadSTEP` or `bodywire.Read` and tessellates at
its own chord. Preserve stable source face and edge identities and generate
draw triangles in the receiver. A compact file reduces transfer and parse
cost. Triangle count, viewer memory and the existing receiver ceilings remain
separate acceptance readings. Gallery, viewer and converter changes are
outside this design.

### 4.2 STEP

Extend the existing topology writer in `export` and the plain-data receiver
in `internal/stepbrep`. Keep analytic carriers where the file can share
their trims exactly. Use `B_SPLINE_CURVE_WITH_KNOTS` and
`B_SPLINE_SURFACE_WITH_KNOTS` for polynomial splines. Use their respective
`RATIONAL_B_SPLINE_CURVE` and `RATIONAL_B_SPLINE_SURFACE` complex components
for nonconstant weights. Write one shared `EDGE_CURVE` per serialized edge
with deterministic `ORIENTED_EDGE` uses and ordered face bounds. Use
`SURFACE_CURVE` with an associated `PCURVE` per incident chart when the trim
needs p-curves. `step.Entity.Components` and `stepread.Entity.Parts` already
represent complex entities. See the
[ISO 10303-42 geometry schema](https://www.steptools.com/stds/smrl/data/resource_docs/geometric_and_topological_representation/sys/4_schema.htm).

For §3, a fitted spherical graph and exact rational quarter-cylinder charts
can share the rim. STEP's elementary cylinder chart uses an angle, while the
rim certificate uses a rational circle parameter. A quarter-cylinder spline
chart uses the same parameter as the shared rim. Use one exact shared control
boundary in the emitted nets where possible. A Cartesian spline graph trimmed
by the rational circle is an alternative only if its face composition and
the 3D edge agree over every span after serialization. If that composition
does not survive decimal emission, test shared boundary rows on a partition
of the disk into a central diamond and four regular wedge patches. Each wedge
interpolates from a straight side of the diamond to its quarter of the circle.
The chart must prove a Jacobian sign throughout and exact incidence at both
its radial sides and its central patch. A radial chart collapsed to the
center would need an additional singularity rule and stays outside this slice.
At this checkpoint, build the real producer's bytes and run them through the real STEP reader
before adding a second shape or widening dispatch. The initial implementation
must demonstrate at least one compact body at 0.05 mm end to end.

The file's decimal tokens define its geometry. Certify the emitted tokens'
control values, endpoints and incidence, with exact rational comparisons or
an exact shared boundary row. Charge their displacement against the body in
the outward bound. Separate float conversion from the parsed-decimal proof.
`step.Real` writes shortest decimal floats. Different computations of a
shared point or curve can round into different STEP geometry. If the writer
cannot prove common incidence on actual bytes within the available encodings,
decline the compact path. Do not replace the proof with a gap-weld or with a
positive file uncertainty field. An encoder dependency change, if required,
is a separate prerequisite. Bare STEP denotes the decoded spline shape and
does not authenticate its relation to another body. Any use of a STEP global
uncertainty applies to exchange interpretation and does not certify Decad's
fit, closure, or source provenance.

The receiver validates degrees, monotone knots, multiplicities, positive
weights, continuous domains, parameter and vertex incidence, UV charts,
loop winds and shell orientation before allocating samples. Parse exact
decimal spline controls and units for the proof rather than treating their
binary approximation as the recorded value. Validate and charge total control
count, rational bit sizes, reference depth and sample count before expansion.
Its first supported trim class must follow the same restrictions as the first
writer. Well-formed outside cases return `ErrUnsupported`. Malformed spline
records return `ErrMalformedMesh`. Size-limit failures return `ErrMeshTooLarge`.
The existing writer may fall back on an unsupported class. A regression that
emits malformed geometry fails the round-trip tests. Later support for other
trim shapes needs new coverage and separation rules, even for a surface type
the parser already recognizes.

### 4.3 DCS

`DCS1` carries analytic STEP without a source displacement claim. `DCS2` holds
faceted STEP with a sender's boundary bound. `DCS3` is the legacy sheet record
and `DCS4` carries sheet facets and groups. Keep reading them under their own
contracts. A bounded compact product cannot go in `DCS1` without losing the
source allowance, or in `DCS2` without changing its held-facet semantics.

Propose a new reader-first frame version (`DCS5` if free when implemented).
Use the existing length-delimited gzip framing, size limits, and a finite
positive source boundary allowance in the header. Carry the compact STEP
and verify it by running the real `bodywire` receiver, including tessellation,
before writing the frame. `SourceBoundaryBound` reports that sender allowance.
The receiver certifies tessellation relative to the file's held shape and
retains the sender's displacement as a claim. Subtract the sender allowance
when deciding available chord against source. Requests below the floor refuse.
Older readers reject the new magic, so provide an explicit compatibility mode
or keep emitting the old format until reader support rolls out. Version and
default writer changes require public contract approval. `bodywire.Read` and
`decad.ReadSTEP` continue to return read-only geometry or a mesh as documented.

## 5. Public contract and refusals

The bounded design is feasible within Decad's proof model. The first graph
class supplies a constructive, exact topology proof. It requires changing
documented reach and result types before the compact payload ships.
[`api-design.md`](api-design.md) §2.1 documents the tessellated fallback and
§6.1 attaches exact construction to analytic geometry variants.
[`spline-design.md`](spline-design.md) §7 reserves the existing NURBS markers
for exact source-derived geometry.

- Approve opaque `BoundedSplineCurve` and, with the first surface-fit producer,
  `BoundedSplineSurface` and its appended `SurfaceKind`. Each exposes a certified
  length bound as `units.Value`. Analytic faces report their actual carriers.
  Amend the core API and spline design, `docs/api.md`, `docs/data-structures.md`
  and affected doc comments. Callers switching on sealed types already need a default.
- Approve STEP publishing for the certified class and a DCS frame that preserves
  the sender's displacement. Amend STEP export, format I/O and body-wire owners.
  Approve a default sender change after reader rollout and compatibility checks.

Recommend the bounded variants. This gives callers a compact, auditable
result and preserves the meaning of the exact variants. The additional
variants and wire version require documented caller and receiver updates.
Keeping existing variants and default export behavior permits an internal
certificate and a feasibility prototype while leaving callers and old
receivers on the existing result. The owner can approve that narrower scope.

| Condition | Disposition |
|---|---|
| Tangent, coincident or singular carriers, unresolved branches or endpoints, unsupported placement | Decline the class and use existing dispatch. Near tangency needs a proved margin. |
| Unsupported Sketch fragment or displaced analytic tag without an authenticated exact carrier | Use the existing seam or route refusal. Preserve `BoundaryEdge.TExact` and reject-only residual checks. |
| Fit, serialization or mesh consumes its budget or cannot meet its tolerance | Decline the trial with the existing unsupported or bound outcome. A successful fallback must earn its own proof within the existing operation budget. |
| Invalid incidence, sign, or grouping in a supposedly proved producer result | Return an invariant failure. Preserve the operands and give bounded diagnostics. |
| Unspecified surface from a closed curve, generic fillet, arbitrary trim/stitch, fitted input modeler or NURBS `NormalAt` | Keep the existing documented refusal or undecided result until a producer proves the applicable contract. |
| Context error or invalid public input | Propagate the existing error through the normal entry point. |

## 6. Increments and acceptance

The estimates are implementation work before review and CI. Each row is
conditional on the previous row's real integration outcome. Keep each PR
slice independently reviewed. Scope each fixture by the admitted geometric
class and the smallest inputs that reach it. Gallery measurements are
acceptance evidence outside the regression suites.

### F1. Prove one exact root graph and edge fit (1–2 working days)

Add the chart and certificate in an internal geometry package. The focused
integration test runs `Cut` and checks the proof against its authenticated
operand records and result incidence. Assert the same root for both faces,
bound coverage, exact seam pairing and refusals on independent frames and
radius/offset combinations. Keep the certificate private until F2 uses it.

### F2. Hold and tessellate the graph solid (3–5 working days)

With approval, add the compact payload, `BoundedSplineCurve`, dispatch, history
and mesh readers. Run `Tessellate`, `Verify`, mass readings and a later mesh
Boolean on the actual `Cut` output. Assert material side, closed shared
topology, bounded length and volume, and independent derivative bounds.

### F3a. Prove compact STEP codec feasibility (2–4 working days)

Read the narrow graph and trim class. Run the pinned STEP codec and real
receiver on actual producer bytes. Exercise polynomial and complex rational
cases and exact decimal boundary composition. Stop before adding writer
dispatch if the encoder or receiver prerequisite fails.

### F3b. Publish compact STEP for `Cut` (2–4 working days)

Wire the actual body to `export.STEP` and `STEPItems`. At 0.05 mm, the sphere
case must export fewer bytes than its faceted baseline. The entity count must
follow the control nets and edges. Compare the read shape and coedge identities
at two chords. Assert deterministic bytes with fixed headers, correct
orientation, and the existing forced-faceted behavior.

### F4. Publish a bounded DCS frame (2–3 working days)

Land the receiver before the writer. Round-trip `bodywire.Write` to `Read`
and `TessellateTopology`. Measure compressed bytes, triangles and allocation.
Test a request below the sender floor, old frames, malformed or oversized
data, cancellation and reader-first compatibility.

### F5. Extend to other producers (size per class)

Qualify cone trims and more analytic pair charts before free-form fillets.
Add `BoundedSplineSurface` with its first surface-fit producer. Run the real
M2 nut and J2 or J1 consumers after covering their complete chains. Size each
class after its first round trip. Prove screw trim and runout in a thread slice.

### Regression and review gates

Keep private regression fixtures in `decad-test`. Test mathematics through
exact identities, independently derived brackets and mutation tests that
remove root coverage, fit residual, orientation, shared incidence, chording
charge and allocation guards individually. Each mutation must produce the
intended red result. Dense samples may falsify a bound. Check determinate
sphere poses, tangent and near-tangent cases, coaxial routing, displaced tags,
malformed weights/knots/indices, missing second use and rounding at a seam.
Report bounded diagnostics and exercise their failure path on small fixtures.

Measure new race costs individually before shard placement. Keep existing CI
limits including the 240 s shard gate. The repo's test manifests and private
pin follow [`testing.md`](testing.md). Pair Decad and `decad-test` PRs and
merge tests first after independent review and green checks. Merge the main
branch and renew the private pin if another slice changes the shared manifests
or pin, following the repository's merge workflow.

[`module-boundary.md`](module-boundary.md) gates each slice. The class is
defined by the inequalities in §3.1 and demonstrated on independent poses.
Place numeric, trim and certificate code in `internal/`. Root adapters may
open the private topology node for the existing dispatch, read-only export
and provenance, and then pass plain data. No new modules or upstream Sketch
decisions are needed for §3.1. Record root adapter responsibilities, mutation
evidence and the first real producer/consumer result in each implementation
PR.
