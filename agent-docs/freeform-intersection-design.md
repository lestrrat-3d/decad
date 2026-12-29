# Free-form intersection design

Status: Approved design, revision 4. The owner approved the first bounded
curve and compact STEP contract. Each implementation task follows its
coordinator release.

This design proposes a compact boundary for selected Booleans and blends that
produce a space curve. It keeps the operation's exact denotation, proves the
topology of the result, and bounds the displacement of any spline representation.
[`spline-design.md`](spline-design.md) owns splines derived from Sketch records.
[`faceted-source-retention-design.md`](faceted-source-retention-design.md) owns
analytic tags on results that hold facets.

| Question | Section |
|---|---|
| Where does the current result first hold facets? | §1.1 |
| What fixes the existing reader refusal? | §1.2, Task 0 |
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

Out of scope: arbitrary spline modeling, Sketch admission changes, gallery
and viewer changes, converter changes, and CI or receiver budget increases.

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
The smaller cylinder is the first implementation class.
It exercises curved trim and two incident faces without requiring thread or
fillet reconstruction. The other cases require further admitted classes.

### 1.2 Faceted STEP reader follow-up

The first refused face in each gallery file is a three-edge planar triangle.
Its serialized vertex coordinates have strictly positive signed orientation
against the serialized surface axis in exact rational arithmetic. The reader
projects absolute coordinates and evaluates a float64 shoelace sum. For both
faces the products cancel to zero. Translating to the first vertex before
projection gives a positive float64 area on both probes. The exact scalar
triple products are approximately `1.49e-28` for the nut and `6.79e-17` for
the cube edge, in square millimetres with the serialized direction.
The sign also remains positive in exact arithmetic over the reader's
decoded binary vertex coordinates.

Track the reader repair separately as one small Decad slice (estimate 1–2
working days before review and CI). For a planar face with one three-point
sampled loop, decide orientation from the decoded vertices and plane
normal with a certified 3D sign, then use those three vertices directly.
Read the loop flags, orient the triangle by the face normal under STEP
import I5, and use the existing weld and triangle limit. Keep malformed
and truly collinear triangles refused. Use a small real STEP
producer regression that loses its projected area after translation and a
zero-area companion case. Run the complete nut and cube exports through the
receiver to find later failures before claiming a round trip. If the remedy
also needs to cover general polygons or a different reader stage, size that
work after reproducing it. This repair restores readability where area
cancellation is the obstruction. It does not reduce file size or grant a
compact route.

The Task 0 candidate reads both measured files. The cube edge returns a
closed, outward mesh of 70,426 triangles. The nut decodes all 6,352 triangles
and reports six misoriented edges through `stepbrep.Read`, three through the
labelled topology path. Nut faces `#40437` and `#53487` are near-coincident
slivers with edge differences of order `1e-28` mm. Their loop order disagrees
with the plane axis, and I5 requires the reader to orient by that axis.
The core-half export still refuses face `#162791`. Two vertices differ by
about `3.9e-28` mm along that face's axis, so its projected area is exactly
zero. Task 0 repairs area cancellation on valid triangles. Task 0c owns
the source coincidence defect in the writer.

## 2. Held geometry and proof contract

Keep the exact geometry denoted by the operands and operation as the source of
truth. Store an immutable spline record and a certificate against that truth.
Reuse polynomial Bernstein and exact rational arithmetic. The existing
`internal/splinebezier` Sketch lift refuses unequal weights, and the free-form
walk readers operate on its polynomial spans. Task 2 adds separate positive-
weight homogeneous span evaluation, derivatives and chording. Task 3 extends
these proofs to tensor-product patches. This leaves the
existing Sketch admission and moment gates in place. A general record holds
these fields through its owning payload.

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

Use an authenticated whole straight circular cylinder and a complete
sphere with exact parameters in a common cylinder frame. The internal
producer admits exact cardinal cylinder frames and exactly representable
chart origins. Transfer of a rounded mesh to world coordinates also
requires every mapped vertex to be exactly representable. Let the cylinder disk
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
with `gmin>0`. Use `gmax = R²` and a certified upper enclosure for `d` to
derive `gmin`. The first implementation obtains `Bfacet` by running the
existing certified faceted route and reading its held `MeshBound`. Admit a
fit with `epsilon <= min(0.0001 mm, Bfacet/4)`. The second term leaves room
for serialization and chording. A zero comparison bound, failed faceted
witness, or exhausted fit meter leaves the existing dispatch result.

At degrees 4, 8 and 12, interpolate sqrt on Chebyshev–Lobatto nodes over
the interval. Fix their normalized parameters as dyadics rounded to a
`2^-20` grid in a checked-in table. Use certified root brackets to choose
the nearest `2^-40` mm sample, with ties toward the even grid index.
Interpolation uses exact rational coefficients and reads the same endpoint
sample on any neighboring interval. Approve the first candidate whose
Bernstein enclosures prove `q>0` and `|q²-g|≤E` over the full interval. Then

```text
|q(g)-sqrt(g)| <= E / lower(q + sqrt(gmin)) = epsilon
```

Round the upper result outward, using a downward bound for `sqrt(gmin)`.
Prove `fhat(x,y) = cz-q(g(x,y))` stays strictly between the caps. On each
quarter rim use `cos=(1-t²)/(1+t²)` and `sin=2t/(1+t²)` on `0≤t≤1`, with
exact quarter rotations. The disk height induces four public rim edges in
the cylinder's canonical cardinal order. The cap and wall use each edge in
opposite directions, and adjacent edges share one seam vertex. Keep span
intervals and chart maps for replay.

### 3.3 Cap and wall charts and degree cap

Use four polar cap patches `P(t,rho)=(rho·x(t),rho·y(t),fhat(rho·x(t),rho·y(t)))`
on `0≤t,rho≤1`, one per rim quarter. With `D=1+t²` and the quarter-circle
numerators `X=Dx(t)` and `Y=Dy(t)`, the radical numerator on the chart is

```text
D g = D·(R²-cx²-cy²-r² rho²) + 2 rho·(cx X + cy Y)
```

Since `x(t)²+y(t)²=r²`, `D g` is bidegree `(2,2)`. Substituting it into
degree-`n` `q` gives a rational cap patch of bidegree `(2n,2n)` over
`D^n`. The three noncollapsed boundaries are the outer rim at `rho=1`
and the two radial seams at `t=0,1`. The `rho=0` row collapses to one pole
vertex at `(0,0,fhat(0,0))`. The native cap stays one `Sphere` face. Its
four charts partition the disk and their interior seams are not body edges.

Use the ruled wall chart
`W(t,h)=(x(t),y(t),z0+h·(fhat(x(t),y(t))-z0))` with `0≤h≤1`. Its bidegree
is `(2n,1)` over the same denominator. The bottom is a plane bounded by
the four lower rows of these charts when represented in compact STEP.

Cap compact STEP degree at 25 in every curve and surface parameter. The
height fit uses `n≤12` because the degree formulas double `n`. Fit the full
`g` interval as one band. A degree-12 or work-meter miss uses the existing
faceted result. Tessellation still subdivides each certified patch when it
needs a finer chord. Fitting separate bands would introduce algebraic trim
intersections and is outside the first class.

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
Compute every native face's area before committing the compact result.
Use `πr²` for the planar disk, and integrate the exact graph's area density
over the disk via the polar quarters. In those charts the disk Jacobian
contributes the factor `2 rho r² / (1+t²)`, and the height graph contributes
`sqrt(1+fx²+fy²)`, with `fx=(x-cx)/sqrt(g)` and `fy=(y-cy)/sqrt(g)`.
The wall integrates `2r·(f(x(t),y(t))-z0)/(1+t²)` on each quarter.
Enclose the densities outward on each cell and multiply by cell area.
Allocate one third of the comparison mesh's positive absolute area
allowance to the error radius of each of the three face readings. Refine
in chart order and populate `Area`, `AreaBound` and exactness on each
native `topo.Face`. A missing positive allowance or exhausted meter uses
the existing faceted result. `Face.Area` reads the precomputed records.
Surveys without complete proofs keep their refusal or `Suspect` behavior.

The binomial scratch probe read two real `Cut` inputs, checked the shared
rim and proved its four homogeneous pieces meet exactly. Its baseline
needed degree 48 at 0.001 mm, outside the STEP cap. A separate Chebyshev
interpolation probe certified `0.000050475 mm` at graph degree 12 on the
baseline interval `[23/16,9]`. The selected fit has surface and curve
degrees 24 on that case. The Chebyshev scratch reading proves the scalar
fit only. The full homogeneous incidence, decoder and exchange checks are
implementation acceptance requirements.

### 3.4 Generalizations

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

The internal producer budgets the requested chord after charging the fit
displacement and mesh rounding. It certifies matched triangle cells against
the fitted charts, then checks that the mesh is closed and outward. Successful
meshes carry surface-area and occupied-volume allowances. Requests at or below
a nonzero fit floor require a tighter approximation. An unresolved mesh or
exhausted work or triangle allowance refuses the native request.

For the four polar cap and wall charts, verify the homogeneous control
identities for radial affine projection, radial constant weights and the
collapsed pole. Match the cap's paired radial seams and each wall's upper
row by one positive weight scale per shared row. Each wall is affine in
its axial parameter and has the rim projection at both ends. Prove all
cap height controls are strictly above the shared bottom plane.

About the projected pole, write the rim position as `A/W`. The angular
sign is the sign of `det(A,A')` because the positive denominator contributes
`W²` and the derivative of the weight cancels. Require positive Bernstein
coefficients of that determinant and all rim controls inside the convex cone
of their two end rays. Four incident, positively ordered end-ray pairs each
advance less than a half turn. Their total angular advance is one turn.
This proves a single cap graph over the radial disk and strictly positive
wall height. The cap's planar projection establishes the chart orientation
through the pole.

Given a dyadic grid, the cap and wall share the angular levels and reuse
rim indices. All cap radial seams share a radial level. All wall vertical
seams share a height level. After exact checks, enclose each homogeneous
net outward in binary intervals, retaining the reduced radial degrees of
its projected coordinates and weights. Subdivide those intervals, prove
that each cell's elevated denominator has positive lower bounds and
enclose its numerator residual from the bilinear map of the rounded
corners. Add the quarter of the mixed corner difference that bounds the
bilinear map's displacement to the two affine triangles. Sum the component
squares outward and round the square root upward. Each matching parameter
maps onto the chart and onto the mesh cell, giving both displacement bounds.

Check the rounded outer polygon's angular order and the cap triangles'
projected positive areas exactly. The cap's simple projected boundary has
winding number one. Positive projected triangles fill that boundary once.
The rounded wall vertices at each angular station share that rim
projection and have strictly ordered heights. Build the bottom fan from
the same wall vertices and the bottom projection of the cap pole. Its
displacement bound follows by radial interpolation between the rounded
center and the wall's lower boundary, charging the larger of their bounds.

For the occupied-volume allowance, write `δ` for the full displacement
of the certified polar mesh and `L` for the exact graph's Lipschitz
bound over the disk. The matched rims enclose the same winding outside
the annulus of radii `r ± δ`. In the common projection, the two cap
heights differ by at most `δ(1+L)` because the horizontal component of
the matched displacement is at most `δ`. Charge this over the disk of
radius `r+δ`. In the annulus charge the full column height. The bottom
plane is shared. Sum both volumes outward. This proves the symmetric
difference without using signed-volume cancellation.

The source provides exact chart derivatives for the rim speed and exact
area densities for the cap and wall. The cap's graph density simplifies
to `R/sqrt(g)` from the identity `g+(x-cx)²+(y-cy)²=R²`. Interval
quadrature encloses those readings.

#### Internal landing and later publication

Task 4 keeps public `Cut` on the faceted route. The internal
`spherecylcut.TryBuild` seam takes the original operands and their completed
faceted `Cut` result. The comparison's mesh and area bounds cap the native
fit and area allowances. The record independently certifies the native fit,
rim lengths, face areas and mesh. Volume, centroid and box readings belong
to the faceted body.

Task 6 attaches the native record privately to the same public faceted body.
Compact STEP is the first reader to use the attachment and certifies its fit
and file rounding against the exact denotation. Existing readers and public
face and edge handles keep the faceted proof. A placement, copy or Boolean
that cannot reestablish the attachment keeps the faceted result. Before
choosing an eager build in `Cut` or a lazy build at export, measure the
baseline's added latency and memory.

A reader can adopt a native reading when its certificate is at least as
strong for every input the reader accepts. Test the comparison against a
real faceted `Cut`. Native public rim edges require parity across the existing
readers before replacing topology. A native `Refine` or a later Boolean using
native mesh evidence has the same requirement.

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
with deterministic `ORIENTED_EDGE` uses and ordered face bounds.
`step.Entity.Components()` and `stepread.Entity.Parts` already represent
complex entities. See the
[ISO 10303-42 geometry schema](https://www.steptools.com/stds/smrl/data/resource_docs/geometric_and_topological_representation/sys/4_schema.htm).

Write the four polar cap and four quarter-wall surfaces from §3.3. At each
rim, the cap's `rho=1` row, the wall's `h=1` row, and the 3D rim edge use
the same `CARTESIAN_POINT` references, weights, knots and degree. Multiply
the baseline degree-24 Bernstein weights of `D^12` by `676039`. Write the
resulting exact integers inline. The common scale preserves shape.
Each radial or vertical seam uses one shared 3D edge with opposite coedges.
Normalize weights on shared rows up to a common positive scalar (the
endpoint values of `D^n` differ by a power of two). Use the same control
references in both incident patches and the seam curve. The collapsed
cap row repeats one `CARTESIAN_POINT` shared by all four patches. One
`VERTEX_POINT` names the pole where the radial seams meet. The cap loop
uses three noncollapsed edges. The planar bottom boundary and each wall
lower row reuse the same quarter-edge geometry. No p-curves or interior
trims enter the first file shape.

The file writes nine `ADVANCED_FACE` entities (four cap, four wall, one
bottom), 16 `EDGE_CURVE` entities (four rims, four radial seams, four
wall seams, four bottom quarter edges), and nine `VERTEX_POINT` entities
(four rim points, four bottom points, one pole). `bodywire.ReadSTEP` and
`bodywire.Read` of this DCS5 product expose the file's nine ungrouped faces
and 16 edges. Eight faces report `KindNURBS` and one reports `KindPlane`.
The nine file vertices are incidence records, independent of the count of
vertices after tessellation. Compact products use the ungrouped STEP
topology reader. Native face labels do not group their cap or wall patches.

The receiver matches each noncollapsed rectangular boundary to its shared
3D edge by exact control and positive-weight proportionality. It accepts
one collapsed cap side only when its whole control row is the shared pole
and both incident seam ends use that vertex. It audits the two edge uses,
all orientations, and the embedded decoded patches. A closed shell alone
does not certify a rounded patch's interior. Run the actual producer bytes
through the real STEP reader before adding a second class. The first case
must round-trip at 0.05 mm within Task 6's size and degree limits.

The file's decimal tokens define its geometry. Certify their control values,
shared boundary rows, pole and interior regularity after parsing. Charge
their displacement against the body in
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

The receiver validates degree at most 25, monotone knots, multiplicities,
positive weights, continuous domains, rectangular boundary and vertex
incidence, loop winds and shell orientation before allocating samples. Parse exact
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

`bodywire.ReadSTEP` and `bodywire.Read` for DCS5 retain read-only faces and
edges, including the file's validated spline control nets. A spline-backed
face reports `KindNURBS` for the held file surface. All received edges still
use the `bodywire.Edge` handle. `Edge.Length` on a B-spline edge and
`Face.Area` on a face whose surface or trim uses splines return
`ErrUnsupported` in this first receiver slice. Existing analytic readings
keep their documented behavior. `TessellateTopology` returns triangles with
their decoded face identities. `decad.ReadSTEP` returns a `MeshBody` of the
decoded, tessellated shape using the caller's chord. Its mesh measurements
describe that mesh. Neither API makes the received shape a modeling operand
or publishes the native result's exact carrier denotation from the STEP file.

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
when deciding available chord against source. Requests at or below the sender
allowance use the existing held-bound refusal when no positive chord remains.
Apply the DCS4 rollout precedent. Upgrade receivers first and keep writing
the existing versions until that compatibility check and a separate approval
for default sending. Older receivers reject the new magic at the header.

## 5. Public contract and refusals

The bounded design is feasible within Decad's proof model. The first graph
class supplies a constructive, exact topology proof. Task 4 uses it through
the internal seam in §4.1. A future change to public topology or readings
requires the corresponding contract amendment.
[`api-design.md`](api-design.md) §2.1 documents the tessellated fallback and
§6.1 attaches exact construction to analytic geometry variants.
[`spline-design.md`](spline-design.md) §7 reserves the existing NURBS markers
for exact source-derived geometry.

- After native topology meets the parity requirement in §4.1, the approved
  `type BoundedSplineCurve struct { Bound units.Value }` can become a sealed `Curve` variant. `Bound` holds the outward upper length of
  the two-sided, parameter-matched distance between the held edge and
  the exact sphere–cylinder intersection on the same quarter. It includes
  control rounding if the native evaluator stores rounded controls. Mesh
  chord error is separate. The private curve carries the span record and
  certificate through its payload. `publicCurve` maps that value to the
  bound-only public variant. `Edge.Curve` reports it on the four rim
  edges. Their seam `Vertex.Position` values use `Approximate` and account
  for fit and any coordinate rounding. `Edge.Length` encloses the true
  rim length by integrating the certified speed of the exact graph chart.
  It returns `ErrUnsupported` if the enclosure cannot be proved within
  the work limit. The fitted spline's positional bound alone proves no length.
- If native topology meets the parity requirement, its cap reports `Sphere` as the exact source carrier over
  its bounded, nonfaceted fitted chart. The wall reports `Cylinder` and
  has a bounded trim. Native area and length refer to the denoted patches.
  Readers needing exact trims or exact incidence must check the private
  fit certificate, rather than admitting a `Sphere` or `Cylinder` tag by
  itself. `Face.NormalAt` on a carrier uses its existing proof or refusal
  on a query point. It does not read a fitted normal as the sphere's normal.
- The owner approved compact STEP for the first class after the actual
  producer's file passes the real receiver. Amend STEP export and format I/O
  before publishing it. A new DCS frame preserves the sender's displacement.
  The owner will decide default DCS sending after the reader-first compatibility check.
- The first producer whose denotation has no analytic carrier proposes
  `BoundedSplineSurface` and an appended `SurfaceKind` in its own follow-up.
  Confirm that public addition there.

### Contract passages to amend before their implementation

| Owner | Passage and change |
|---|---|
| `api-design.md` | §2.1's dispatch exception adds the authenticated graph cut. §6.1's analytic/held tag rule admits the exact carrier over a certified fitted trim chart and lists the sealed curve variant. |
| `spline-design.md` | §7's exact markers and §7.1's source-derived-only scope distinguish native certificated fit records. Table C keeps the separate Sketch rules and names the new positive-weight span readers. |
| `step-export-design.md` | The Geometry contract's supported surfaces and rejection of departed tags add the new whole-body compact planner. The planner verifies actual parsed bytes and never routes departed legacy tags through the analytic writer. |
| `format-io-design.md` | STEP import I4 and T2–T5 add the supported spline graph/trim class, positive weights, bounded degree, roles, and exact decimal incidence. The received readings table adds the spline `Area` and `Length` refusals. |
| `body-wire-design.md` | Binary frame and compatibility add receiver-first DCS5 and its source allowance. Receiver coverage fixes spline kind and measurement behavior. The topology table lists nine ungrouped faces, 16 edges and nine file vertices. |
| `missing-features.md` | Narrow the spline STEP and trimmed Boolean refusal rows only for their implemented classes. Keep unrelated fit, arbitrary trim and Sketch refusals. |
| `docs/api.md`, `docs/data-structures.md`, `topology.go` | Describe `BoundedSplineCurve.Bound`, seam position exactness, result face carriers, and native versus received measurements. |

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

### Task 0. Read translated planar facets (1–2 working days)

- **Depends on** no spline slice. The coordinator released it first.
- **Files** `internal/stepbrep/brep.go`, `agent-docs/format-io-design.md`,
  private `internal/stepbrep/planar_triangle_test.go`, and `.github/private-tests-ref`.
- **Done when** `go test -race ./internal/stepbrep ./bodywire` passes. The real
  faceted writer's unit cube at offset `(2^28,2^28,0)` reads 12 triangles,
  8 vertices, outward winding and volume 1 mm³. A collinear triangle refuses.
  Run full Gallery nut and cube samples outside CI and report any later
  reader or mesh defect separately. See §1.2.

### Task 0b. Measure compact faceted STEP independently

Task 0 lands first. The coordinator reviews the separate Task 0b measurements
and plan before writer implementation. The owner released Task 0b to start
after the Task 0 PR pair merges, with read support before the writer switch.
Task 0b keeps the same facets and labels and removes per-edge entity records.
It has no spline dependency. The measured reductions are about 51% for the
M2 nut and cube edge, against the 45% acceptance floor.

Projection enters the viewer's 128 MiB direct STEP budget for the cube
corner (74.93 MiB) and core half (49.83 MiB). The corner still exceeds the
wire writer's 64 MiB uncompressed STEP ceiling. The core half meets that
size ceiling after compaction but still needs Task 0c for its invalid facet.
These figures are size projections. They do not establish a viewer load.

### Task 0c. Prove and coalesce writer vertex coincidences

Keep this separate from 0b. Compaction re-encodes the same triangles, while
coalescing vertices changes which faces and edges the file represents.
Prove exact source coincidence first and emit one STEP vertex for each such
class. Remove a collapsed facet only after proving the welded boundary
remains closed, embedded and consistently oriented. A positive displacement
requires a two-sided bound carried into STEP and DCS publishing. Coordinate
proximity by itself supplies no evidence of coincidence.

Estimate 3–5 working days to locate existing exact vertex identity and
prove the necessary welds. If the sources cannot establish exact identity,
estimate 5–8 working days for a separately designed bounded weld and audit.
Done when the real nut reads with no misoriented edges and the core half
reads closed at 0.05 mm. Exercise a nearby pair of distinct vertices that
must survive the weld. Owner release for implementation is separate.

### Task 1. Prove one root graph and edge fit (F1, scratch only)

- **Depends on** the current `Cut` producer. The scratch experiment may run
  while Task 0 proceeds.
- **Files** ignored `.tmp/freeform_f1_test.go`, `.tmp/freeform_fit_probe.py`,
  `.tmp/generate_freeform_polar_fixture.py` and its generated
  `.tmp/sphere-cylinder-polar-24.json`. All work in this task stays scratch.
- **Done when** `go test -race -run '^TestFreeformGraphCertificate$' .tmp/freeform_f1_test.go`
  passes the actual `Cut` incidence and boundary proofs in two poses. The
  interpolation probe certifies the baseline at `<=0.0001` mm and cap degree
  `<=25`, with one interval. Run `python3 .tmp/generate_freeform_polar_fixture.py`
  to record the degree-24 rim, cap and wall nets and verify the shared rows,
  collapsed pole and integer weights. On the baseline's 25×25 cap net,
  five runs gave median 0.111 s for a four-coordinate two-axis half restriction,
  0.0032 s for its exact Cartesian box and 0.060 s for its exact chord bound.
  The largest homogeneous coefficient grew from 692 to 711 bits. One
  pole-adjacent path reaches a 0.02332 mm chord bound at depth 3 in 0.557 s.
  These Python timings cover one cell or path. A complete Go patch mesh
  within Task 3's 12 s limit still needs measurement.

### Task 2. Certify rational spans (R, 3–5 working days)

- **Depends on** Task 1 evidence and Phase B release.
- **Files** `internal/freeform/rational_span.go`, `internal/freeform/rational_chord.go`, and
  `internal/freeform/rational_length.go`, private `internal/freeform/rational_span_test.go`, private
  `internal/freeform/testdata/sphere-cylinder-polar-24.json`, `agent-docs/spline-design.md`,
  the internal-checks layout row, its generated lookup index, and the private pin.
- Check in the unmodified fixture generated by Task 1. Its exact rational
  strings and integer weights stand independently of Task 4's fit builder.
- Store clamped homogeneous Bernstein spans with a strictly positive denominator.
  Subdivide their homogeneous nets together. Enclose `P/W` and derivatives
  using the numerator of the quotient rule and a positive lower bound for
  `W`. Sum chord lower bounds and integrated control-polygon upper bounds
  over restricted intervals for the recorded span's length (spline design
  §5.5). Use matched curve-to-chord bounds for sampling. Accumulate on one
  work meter.
- **Done when** `go test -race -run '^TestRationalSpan' ./internal/freeform`
  proves a quadratic circular quarter stays on its circle and encloses its arc
  length and sagitta. The baseline degree-24 rim must certify chording at
  `0.0001` mm with at most 4,096 chords per quarter, with a finite certified
  length bracket. The named tests take under 5 s on the Linux CI runner.
  The from-Sketch unequal-weight refusal still holds.

### Task 3. Certify and tessellate rational patches (5–10 working days)

- **Depends on** Task 2.
- **Files** `internal/freeform/{rational_patch,patch_mesh}.go`, private
  `internal/freeform/{rational_patch,patch_mesh}_test.go`, the §3–§4 proof
  passages, and the private pin.
- Use Task 2's checked-in `sphere-cylinder-polar-24.json` as the baseline
  patch fixture before the native builder exists.
- Evaluate the tensor homogeneous net and its first derivatives with exact
  Bernstein arithmetic. Enclose coordinates and derivatives using a
  strictly positive denominator. Over each cell bound the same-parameter
  distance to its triangles, including coordinate rounding. Synchronize
  shared edge subdivisions between faces and build a fan to the one pole.
  Verify the collapsed row algebraically. The angular derivative has
  an exact factor `rho` there. After factoring it out, prove a nonzero
  projected Jacobian on the full chart, with noncrossing boundary and
  consistent neighboring seams. This certifies orientation and embedding
  through the pole chart. Refuse an unproved cell or exhausted shared meter.
- **Done when** `go test -race -run '^TestRationalPatch' ./internal/freeform`
  certifies the baseline bidegree-(24,24) cap and ruled wall. At 0.05 and
  0.025 mm both meshes close with shared boundary indices, one pole, no
  degenerate triangles and a proved two-sided chord bound. The complete
  baseline stays under 10,000 triangles at 0.025 mm and the named tests
  take under 12 s on the Linux CI runner.

### Task 4. Certify and tessellate the graph internally (F2, 5–10 working days)

- **Depends on** Tasks 2–3.
- **Files** `internal/spherecylcut/`, the internal-features layout row,
  lookup index, private `internal/spherecylcut/` proof tests and the root
  integration tests with their private pin and race manifest.
- Pass operands made through the public builders and the real public `Cut`
  result to the seam in §4.1. Keep the public faceted payload, digest, topology
  and readings on both the baseline and a second pose. Check independently
  varied poses and strict admission, fit, chart, measurement and mesh guards
  with focused fixtures.
- **Done when** `go test -race -run '^TestRd699968dbdd35a43' .` certifies and
  tessellates the native record from the real baseline, with degree at most
  24 and fit bound at most 0.0001 mm. The named tests take under 15 s combined
  on the Linux CI runner. Run at most two real `Cut` witnesses and keep the
  tests out of shard 14. Use CI job log timings for acceptance.

### Task 5. Prove compact STEP codec feasibility (F3a, 5–10 working days)

- **Depends on** Task 4 and the native record access seam.
- **Files** `export/step_spline.go`, `internal/stepread/{parse,spline_numbers}.go`,
  `internal/stepbrep/{spline,spline_trim}.go`, `internal/stepbrep/{brep,topology,classify}.go`,
  `bodywire/topology.go`, the STEP import contract, private
  `internal/stepbrep/spline_test.go`, and the private pin.
- Use the §4.1 seam with the public operands and completed public `Cut`.
  Exercise the resulting native record through the compact planner and
  real STEP codec without default writer dispatch. Certify the exact decimal
  incidence and all operand trim charts. A codec prerequisite failure stops
  expansion before changes outside Decad.
- **Done when** `go test -race -run '^TestSplineSTEP' ./internal/stepbrep`
  decodes polynomial records and the producer's rational cap and walls.
  Assert nine ungrouped STEP faces, 16 edges, nine file vertices, four
  paired rim uses and degree at most 25. A mismatched boundary or a degree-26
  input refuses. The named tests take under 10 s on the Linux CI runner.
- Measure two unknowns on the actual emitted baseline. Record real time,
  allocation and proof-meter cost of exact decimal degree-24 patch
  certification. Separately load and tessellate the unmodified AP214 file
  with an independent STEP reader and record success or its rejection.
  Internal readback alone cannot establish independent-reader portability.

### Task 6. Publish compact STEP for `Cut` (F3b, 4–8 working days)

- **Depends on** Task 5.
- **Files** `export/{step,step_items,step_spline}.go`, `reader_install.go`,
  the STEP export and missing-features passages, private
  `apitest/freeform_cut_step_test.go`, the private pin and apitest manifest.
- Keep the faceted result primary and attach the native record privately.
  Measure the added baseline latency and memory before deciding when to build it.
  Check parity with main for mass properties, fine meshes and exports, placement
  and copy, later Boolean bounds, and point location. A failed attachment or
  revalidation leaves the faceted result usable.
- Public shared rim edges, native refinement, and a subsequent Boolean using
  the native certificates require the reader parity in §4.1. Test each against
  the original faceted result before switching a reader.
- **Done when** `go test -race -run '^TestFreeformCutSTEP' ./apitest` runs
  the real `Cut`, `export.STEP`, and `bodywire.ReadSTEP` at 0.05 mm. The
  file is at most 350,000 bytes at degree at most 25, with nine faces,
  16 edges, nine `VERTEX_POINT`s and four shared rim edges. Readback exposes
  nine ungrouped faces and 16 edges. Two chords produce closed outward meshes and distinct
  triangle counts. Fixed headers give identical bytes and forced faceted
  output still uses its original arm. The named tests take under 10 s on the
  Linux CI runner.

### Task 7. Roll out the bounded DCS frame (F4, 3–5 working days)

- **Depends on** Task 6. Default sender dispatch is subject to the reader-first
  compatibility decision.
- **Files** `internal/stepwire/{stepwire,stepfile}.go`, `bodywire/{bodywire,topology}.go`,
  `agent-docs/body-wire-design.md`, private `bodywire/spline_test.go`, and the pin.
- **Done when** `go test -race -run '^TestDCS5' ./bodywire` round-trips the
  actual writer output to `Read` and `TessellateTopology` at 0.05 mm and
  0.025 mm. The source allowance survives the frame. A below-floor request,
  oversize payload, invalid weight and canceled request use their defined
  refusals. DCS1–4 regressions pass unchanged and the named tests take under
  10 s on the Linux CI runner.

### Task 8. Scope the gallery follow-ups (F5)

Five slices after F1 reach the first compact spline STEP (Tasks 2–6).
The independent conic candidate could reach the nut in five slices after F1
(Tasks 2–3 plus M1–M3) or after eight if it follows the sphere writer.
Both nut counts depend on proving the two obstacles below on the actual
model. The cube edge estimate is eleven slices after F1. These counts exclude
DCS and Tasks 0 and 0b. Each extension needs its own geometry design and first
real producer/receiver run before expanding scope.

- M1 authenticates cones from revolved meridians. M2 certifies cone–plane
  trims and carries the two successive cuts. M3 writes and reads the mixed
  shell. The real `BuildNut` at 0.05 mm must read through `bodywire.ReadSTEP`
  and export fewer than 5,168,582 bytes.
- C1 certifies box–sphere trims. C2 carries curved patches through the
  block–arm union. C3 covers the barrel, shell and inner-sphere cuts.
  C4 certifies the J2 blend. C5 preserves trims through the pocket cuts.
  C6 writes and reads the complete shell. The real `edgePiece` at 0.05 mm
  must read through `bodywire.ReadSTEP` and export fewer than 62,057,132 bytes.

Recommend ruled cone patches for the nut file. First authenticate the actual
revolved cone and keep the clipped conic as the native denotation. Two
obstacles prevent promising an exact compact nut file today.

- The hex corners away from the construction axis use rounded sine and
  cosine coordinates. Evaluating the cone intersection can put the corner
  radii, heights and trim parameters outside the exact rational data. The
  native constructor must enclose the shared vertices and prove incidence
  and order without assuming an exact rational span at those endpoints.
- STEP's `CONICAL_SURFACE` writes a decimal half-angle in radians. Even where
  the native meridian is exact, that file cone need not contain the exact
  rational B-spline chosen from the native hyperbola. A small residual does
  not prove on-carrier incidence in the file.

Use a separate design to fit the cone strip as bounded ruled patches
between its bearing-circle and hyperbola boundaries, with shared control
rows. Start with the proposed bidegree `(4,1)` and verify the common
points, orientation and source displacement on `BuildNut` before fixing
the size estimate. Keep exact circles as `Circle3` or `Arc3` where their
native construction proves them. `Hyperbola3` with approximate vertices
would express the exact native carrier and bounded trim endpoints, but
would add a public variant and still require a bounded file representation.
The file does not need that type. Keep the conic private in the first route
and seek separate approval if a native public hyperbola reader is needed.
A degree fit or endpoint proof miss declines the route and invalidates the
provisional five-slice count until the gap has its own sized work.

M1 is estimated 1–3 working days, M2 3–5, and M3 3–6 for its independent
mixed cone/trim codec. C1, C2, C5 and C6 are estimated 3–5 days each.
C3 and C4 need separate designs before there is a defensible day estimate.
They have to establish component and end-collar proofs for the actual
barrel and blend. Confirm the counts after each first real round trip.
Add `BoundedSplineSurface` with its first qualified surface-fit producer.
Threaded fasteners need their own screw-trim and runout slice.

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
limits including the 300 s shard gate. The repo's test manifests and private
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
