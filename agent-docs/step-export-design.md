# STEP export design

`export` groups STL, OBJ, 3MF, and STEP writers in one package. Every writer takes
`ctx`, `w`, `body`, and a positive length chord tolerance in that order.
`STL`, `OBJ`, and `ThreeMF` accept `decad.TessellateOption` values and default to
`decad.VerifyNone`. They write the mesh returned by `Body.Tessellate` at the
requested verification level. The 3MF package contract is in
`agent-docs/format-io-design.md`. `export` imports decad and
`github.com/lestrrat-3d/step/ap214`; decad's root package does not import
STEP. `NewSTEPFile(ctx, body, tol, header)` returns a `step.Document`. The
`STEP(ctx, w, body, tol, opts...)` writer requires options for a nonempty file
name, author, and organization. It defaults the timestamp to the current UTC
time unless `WithSTEPTimestamp` supplies one. It sets
`Description` to `decad solid`, `PreprocessorVersion` to `decad export`,
and `OriginatingSystem` to `decad`. Callers needing different or multiple
header values pass `WithSTEPHeader(step.Header)` to `STEP`. This uses the
entire supplied header, including zero values, without filling fields from
defaults or individual options. Mixing `WithSTEPHeader` with a field option
returns `ErrDegenerate`. If several header options are given, the last wins.
`ap214.NewBuilder` sets `AUTOMOTIVE_DESIGN` in `FILE_SCHEMA`.
The product description says `analytic decad solid` or `faceted decad solid`
according to the writer path.

`NewFacetedSTEPFile(ctx, body, tol, header)` uses the same boundary verification,
mesh audit, shell grouping and header as `NewSTEPFile`, but always writes its verified
mesh as planar faces. It is an explicit output choice; the normal `NewSTEPFile` continues
to prefer its analytic arm. The body wire writer uses this choice only for a body whose
evaluator already holds faceted geometry, so its transmitted bound describes the same mesh.

## Sheet geometry

A sheet with supported analytic faces and loops is written as a
`SHELL_BASED_SURFACE_MODEL` containing its open or closed shells, in a
`MANIFOLD_SURFACE_SHAPE_REPRESENTATION`. The face keeps its positive-side orientation. The
representation contains no solid and does not claim volume. A sheet with consistently wound facet sets
can instead write one planar face per verified triangle.
Each source shell is paired with one connected facet set; open shells retain boundary edges and closed
shells have none. Nonmanifold, misoriented or mismatched facet sets are refused. The corresponding STEP
reader consumes the actual surface model and returns its triangles as a `MeshBody`.
This follows the ISO 10303-42 shell-based surface model and manifold surface mapping.

STEP assemblies admit sheet parts as surface models. Each occurrence places its shared surface
representation through the same rigid placement as a solid part.

## Geometry contract

- The writer runs no check that an operation left to `Document.Verify`: it writes a solid or sheet whose checks
  are unrun, and returns a refusal that `Verify` has already found (`stepVerification`).
  - The faceted writer and the sheet writer request `Body.Tessellate` at `VerifyNone`. That level builds the same
    mesh and audits that it is closed, or manifold with boundary; it runs neither the facet-contact audit nor a
    check the body carries. The writer's own walk of the mesh (`checkMesh`) is its admission check.
  - The analytic writer requests no mesh. It reads the body's own faces and edges, and admits them only where every
    edge of its loops lies between two faces (`edgesPaired`); any other body
    takes the faceted writer. It refuses the chord tolerances `Body.Tessellate` refuses as arguments.
  - The analytic writer refuses, with `ErrUnsupported`, a tolerance below a vertex bound of the body it writes (a
    faceted body's vertex bounds are not read), or below the distance from an end of a circle or arc edge to the circle written for it (`writtenWithin`). The second
    check is needed because a circle's centre can be farther from its true place than any vertex bound. An exact
    stand-in body that fails either check is not used. The seam vertex and circles the writer makes for a closed
    surface are not checked: their rounding is of the order of 1e-17 mm.
  - Where a solid holds its own faceted mesh beside a separate cut, STEP reads only that mesh's stored refusals.
    A passed cut check leaves the direct mesh's refusal in force. The writer returns that refusal before writing.
    For the other body shapes, where `Verify` has found a check of the body failing, both writers request
    `Body.Tessellate` at `VerifyBoundary` and return what it returns.
  - A part with exact faces that are all proven refers to a representation context that states an uncertainty of
    1e-7 mm (Stated uncertainty below). A faceted part refers to one that states none, and so does an exact part that
    is not proven that near.
- Admit one valid `BodySolid` of one or more lumps, each with one outer shell
  and any number of void shells (§9). Sheets follow Sheet geometry above. Refuse a mesh whose connected
  facet sets do not match the body's shells one to one.
- **Two ways to exact faces** (`admitAnalyticSTEP`).
  - By record: a sheet, or a solid of one shell, whose faces state no departure from their tags (`facedeparture.Stated`)
    and pass the shape checks of `admitAnalyticFaces`. The file states the uncertainty only where every face is also
    proven to keep within it. Two such bodies are written exact and not proven: a square loft with a round bore, whose
    caps hold a chord allowance, and a `Cut` whose cavity touches the outer shell, whose vertices state 3.5e-6 mm.
  - By proof: every face is proven to keep within the stated uncertainty (`admitStatedSTEP`), with cavities and several
    lumps allowed. This way only adds bodies to the first.
  - The way by proof takes a plane face with holes only where each hole is shown to run the other way round from the
    outer loop (`planeHolesRunRight`): the writer turns a face's loops together and takes its neighbours' walks
    from them, so a hole stated the outer loop's way would name the wrong side of a curved neighbour. A hole that turns
    alone (below) needs only a decided direction of its own. A loop's direction
    is read from its whole area, each arc's circular segment included. The check only rejects.
- **Stated uncertainty.** An exact face is true in the file when its proven departure is at most the uncertainty the file
  states. `statedUncertainty` (`export/step.go`) is 1e-7 mm. It is written as an `UNCERTAINTY_MEASURE_WITH_UNIT` in the file's
  length unit, through the `GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT` of the context the exact parts share. It is a claim, so
  the departure of every face, edge and vertex is proven at most that; a body that cannot prove it is written as facets.
  - `facedeparture.GapOf(face, written)` bounds that departure for the surface the file states. It adds how far the true
    patch lies from its tag, how far the worst edge's held curve and vertices lie off the written surface together with
    the bounds the edge and its vertices state, how far a cone written from one of its rims is shifted, and a chorded face's allowance.
    An edge whose builder states no bound for its curve gives no proof: a held curve that lies on the written surface
    says nothing about the true edge. Only a straight edge of stated length needs no bound.
    A printed number adds nothing: the shortest decimal text the writer prints gives the float back bit for bit.
  - A planar patch lies in the hull of its boundary, so its boundary, its `AxialDelta` and its `ExtentDelta` cover it.
  - `facedeparture.TagGapOf` bounds a curved patch against its tag. A revolve record equal to the tag
    (`TagIsRecord`) gives zero, and one that a move or a cone's half-angle rounds gives the bound described next to `G` below.
    A cylinder or cone bounded all round, whose edges all state a bound, lies within twice its boundary's departure,
    because every generator ends on the boundary twice. A face that states nothing has only the rounding of its placement,
    which twice its worst vertex bound and one more rounding cover. Any other face proves nothing.
  - A face that a mesh Boolean kept (`RetainedTag`) has its true patch on the operand face's surface, or on the surface its
    record states. Its normal bounds describe the held triangles, so only `TagDeparture`, on a face without a record, counts
    as a departure of the tag. A fillet's carrier and a stated true cylinder of another radius add their distance.
  - With `G` the record's placed basis and `e` the sum of the magnitudes of `GᵀG − I`, an orthonormal frame lies within `e`
    of `G`. The record's bound adds the gap between the tag's centre or line and the recorded axis point, the
    differences of the radii, `e` times the farthest distance from the record's origin, and the chord between the two
    axes, plus `e` and the tag axis's own departure from unit length, times the surface's reach. A cone adds the
    difference between the recorded radius and the tag's at both ends of the run, over the enclosure of the held
    half-angle's tangent, and for a tip that difference over the slope. The enclosure excludes zero.
  - The value of a departure differs between architectures. The rule compares it with 1e-7 mm only.
  - No comparison of the forms below asks for equality of floats. Each one says which entity a face or an edge becomes and
    ignores differences within the stated uncertainty, which `GapOf` has already proven or refused.
  - `export` reads a face through `internal/facedeparture`, which the root package installs (`reader_install.go`), since a
    public `Face` exposes none of these fields.
- Use analytic AP214 faces when every body face is a `Plane`, a `Cylinder`, a `Cone`, a `Sphere` or a
  `Torus` within the stated uncertainty, every edge is a `Line3`, an `Arc3`, an `Ellipse3` or a full `Circle3`, and every
  face has one of these forms. Any other body takes the faceted writer.
  - A plane's loops are one full circle each, or chains of lines and arcs (at least three edges, or two when one is an arc).
  - A cylindrical wall is full, with exactly two boundary loops whose source coedges agree on one uniform
    reversal (below), or partial: one loop of at least four edges, lines and arcs or ellipses both present. A side line
    split by a neighbouring face's vertex is several `Line3`s. A loop fillet's straight-walk patch is such a wall,
    closed by quarter-meridian arcs or by mitre ellipses.
    Each loop of a full wall goes once round the axis: a full circle, or, in the way by proof alone, arcs that all run
    one way and whose sweeps add to one turn (a rim that neighbouring faces split, `rimRunsCounterClockwise`). A wall
    with such a rim is written with each rim as its own bound and no seam.
  - A conical wall with two one-circle loops is a `CONICAL_SURFACE` placed at the centre of one of its rims with that rim's
    `Radius`, which is larger than the stated uncertainty, and the cone's `HalfAngle`. Where the two start vertices lie
    on one meridian it has a seam along the generator between them; otherwise it has two bounds and no seam.
  - A conical wall of one circle ends in its tip. It gets a vertex at the tip and one seam from the
    circle's start to it, used once each way.
  - A cone patch has one loop of at least three arcs and generators, both present. A loop chamfer's convex corner gives two
    arcs and two generators; a reflex corner gives one arc and two generators meeting at the apex
    vertex. Its face sense is its outward normal against the radial direction at its first vertex off the axis, since the
    `CONICAL_SURFACE` normal leans away from the axis at every point off it.
  - A sphere patch has one loop, of at least three great-circle `Arc3` edges or of one full `Circle3` of any radius up to
    the sphere's. A box corner's fillet ball is three quarter arcs; a revolved hemisphere's equator and a dome's rim are
    full circles. It is written as a `SPHERICAL_SURFACE` at the sphere's `Center`, placed about the world z axis, with the sphere's
    `Radius`; its sense is its outward normal against the direction from the centre. A sphere face with two loops takes the
    faceted writer, because `ReadSTEP` does not read it.

  - A cone that flat sides along its axis cut, such as a nut's corner chamfer or a countersink over an edge, is a ring between
    one circle and one chain of hyperbolas and arcs (`supportsStatedConeRing`), or a patch of one arc and hyperbolas.
  A cone, sphere or horn torus patch's loop is walked by the edge-use rule, never by a parameter-plane
  area, which a cone's or horn torus's apex vertex leaves undefined. Every other face is walked as its own rule below decides. A
  closed shell uses each edge once in each direction, so each patch is walked so that every edge it
  shares with a face already decided runs opposite to that face's use, and the decided set grows until
  no patch is left. A patch that no decided face reaches, or whose shared edges ask for both walks,
  sends the body to the faceted writer.
  A complete sphere or regular ring from an authenticated full Revolve writes analytically under any finite, valid
  placement: a shift, a turn or a mirror. The record proves the complete surface before the placement
  (`closedstep.Coverage.Placed`), and `TagGapOf` bounds the placed tag's distance from the placed record. The one vertex the
  writer adds keeps within the stated uncertainty with that distance (`export/step_analytic_closed.go`). A sphere uses a
  north-pole vertex loop. A ring uses two shared circle edges, each used in opposite directions. Any other case falls back
  to the faceted writer. `ReadSTEP` and the body wire receiver read this writer's whole spheres, rings,
  whole-turn tori, sphere caps, star-shaped sphere patches, torus patches whose meridians are single edges and horn
  torus patches (STEP import I15, I17 and I18 in `agent-docs/format-io-design.md`). They refuse other sphere and torus
  loops this writer admits, and the body wire writer then sends the faceted product.
  Emit one `ADVANCED_FACE`
  per body face. Share `VERTEX_POINT`s and `EDGE_CURVE`s by body topology
  identity. An `Arc3` edge is a `CIRCLE` placed about its own `Axis`, with the
  reference direction to its start vertex, trimmed by its two vertices; it
  sweeps counter-clockwise about that axis from start to end, so its
  `EDGE_CURVE` keeps the circle's sense.
  **Hyperbola edges.** An edge that holds no curve of its own, between a `Plane` along a cone's axis and that `Cone`, is the
  `HYPERBOLA` where the two stated surfaces meet (`internal/conesection/`). Its placement is the point of the plane nearest
  the cone's tip, with the cone's axis as the reference direction; with `d` the distance from the tip's axis to the plane and `α` the half
  angle, its semi-axes are `d/tan α` and `d`. A plane that leans on the axis by more than 2⁻³⁰, or passes within 1e-6 mm of it,
  has none. The edge states how far its true curve lies from that hyperbola (`internal/conedprism/meeting.go`), and the
  uncertainty rule above holds it to that. The `EDGE_CURVE`'s sense says which way the edge runs along the branch. A loop's signed
  area takes the region between the branch and its chord in closed form. A ring wall gets one seam between its circle and its
  other bound, as a split-rim cylinder does.
  An `Ellipse3` edge is an `ELLIPSE` placed at its `Center` about its `Axis`
  with `Major` as the reference direction and `SemiMajor`, `SemiMinor` as the
  semi-axes; it sweeps counter-clockwise from start to end, as the `EDGE_CURVE`
  states. A torus is a `TOROIDAL_SURFACE` at its `Center` about its `Axis`
  with its major and minor radii (a minor above the major, a spindle torus,
  is written as is). A whole-turn torus has exactly two one-circle loops whose
  start vertices lie on one azimuth; it
  receives one synthetic seam, the tube circle through both start vertices,
  used twice in opposite directions. A pipe bend
  (`export/step_analytic_bend.go`) has two one-circle loops too, but each
  circle runs round the tube: its `Axis` is perpendicular to the torus axis; the tube clears the axis, and
  both start vertices lie at one height and one distance from the `Center`.
  Its synthetic seam is the arc about the torus axis through both
  start vertices, used twice in opposite directions. Two tube circles bound two
  bends that together make the whole torus. The edge-use rule fixes how the
  face walks the circles, the walk has the face on its left, and the seam runs
  through that side, so a bend of more than half a turn is written as itself.
  A torus patch has one loop of at least
  four `Arc3` edges, each about the torus axis (a parallel) or in a plane
  holding it (a meridian), both kinds present.
  Its sense follows its outward
  normal against the torus's own, which points away from the tube's centre
  circle, and its loop is reversed when its signed area in the (azimuth, tube
  angle) plane disagrees with that sense. A horn torus patch is a torus whose
  `Minor` equals its `Major`, exactly, so its tube touches its axis at its
  `Center`, bounded by one loop of three `Arc3` edges, each a parallel or a
  meridian: exactly one vertex at
  the `Center` (the apex), every edge at the apex a meridian, and exactly one
  parallel. A pocket mouth fillet's reflex corner (loop-fillet LF6) is one:
  its connector arc and the two meridians that run down to the apex. It is a
  `TOROIDAL_SURFACE` with both radii equal, walked by the edge-use rule, since
  its apex has no azimuth, and its sense is its outward normal against the
  torus's own at its first vertex off the axis, where the surface has a
  normal. The horn patch is a plain `TOROIDAL_SURFACE`
  because that entity has no rule comparing its radii, while
  `DEGENERATE_TOROIDAL_SURFACE` requires its major radius below its minor, and
  no outside STEP reader in this repository checks the result.
  The analytic writer copies each face's tag as it is held: the STEP surface
  is the float image of the `Plane`, `Cylinder`, `Cone`, `Sphere` or `Torus` tag.
  Faces that state a departure of rounding size write exact: a Loft's caps and bore, an extrusion up to a face at an offset
  whose level no float holds, a loop chamfer's corner cone, a drafted wall, a partial revolution and a revolved cone. The
  bodies the rule sends to the faceted writer include one with a sphere or torus band that states a normal bound and has no
  record, one whose vertices bound a crossing of two curved walls by more than 1e-7 mm, and one moved so far that the
  floats there are coarser than that.
  A full cylindrical wall whose two circle start points align with
  its axis receives one synthetic straight seam edge, used twice in opposite
  directions in its STEP loop. When they do not align, write the two original
  circular loops as separate `FACE_BOUND` entities, without a synthetic seam.
  Reuse the same source edges as the cap faces and preserve each directed use;
  do not move or project a vertex to manufacture alignment. A circular loop on
  a cylinder is not a `FACE_OUTER_BOUND` (ISO 10303-42:2003 §5.4.17).
  This admits the two-loop topology without asserting the rounded seam points
  are exactly parallel. Plane faces use their source outer and
  inner loops. A face's plane sense follows its outward normal; reverse its
  loop walks when the source walk opposes that normal. A plane whose outer
  loop is a full circle takes the circle's `Axis` as the placement axis, negated when its
  coedge walks the circle backward, so that the loop runs counter-clockwise about the
  placement axis; a plane whose outer loop is a chain of lines and arcs takes its own plane normal as the
  placement axis, turned so the loop's signed area about it (each arc adding
  its circular segment) is positive; the sense is never read off the turn at
  the loop's first vertex, which a reflex corner reverses. A partial wall's sense follows its outward normal
  against the radial direction, and its loop is reversed when its signed area
  in the cylinder's (θ, z) parameter plane disagrees with that sense.
  A plane's loops turn together with its first loop, except a chain of lines and arcs that is a hole inside a
  whole-circle outer loop (`holeTurnsAlone`): that hole takes its direction from its own signed area, clockwise about
  the outward normal. A hole whose area is inside its rounding turns with the face. A lofted cap states its circle
  against the outward normal, and a `Cut` through it states the hole with the normal.
  A circle-loop plane and a full cylinder wall are written so that each circle runs
  counter-clockwise about the face's outward normal: a `CIRCLE` runs counter-clockwise about its own
  `Axis`, so a source coedge that walks it the other way is written as the reversed use. The exception is a
  plane whose coedge walks its circle backward: its placement axis is the circle's `Axis` negated, not
  the `Axis` itself. A full wall's lower circle runs counter-clockwise about the cylinder's axis and its
  upper circle clockwise (the other way round for a wall whose outward normal points at the axis), and
  its two circles' source coedges must either both agree with that walk or both disagree, so the wall
  reverses both uses or neither; a wall whose two coedges differ is refused, and the body takes the
  faceted writer.
- For a solid with one lump and one closed outer shell that takes the faceted
  path, `STEP` writes one `CARTESIAN_POINT` per vertex its faces name and one planar
  `FACE_SURFACE` per facet face (below). A `POLY_LOOP` per bound references the shared points
  in the face's walk. The bounds and the face use positive
  sense. The plane uses the same construction as a planar `ADVANCED_FACE`.
  A mesh with a triangle side shorter than 1e-7 mm (`compactEdgeFloor`) takes the other faceted path below:
  OCCT merges a loop's points that close and reads an invalid solid, while it keeps such a side as an edge curve.
  A side shorter than about 1e-10 mm is invalid in either form.
- The other faceted paths preserve mesh vertex indices as distinct `VERTEX_POINT`s and
  share one `EDGE_CURVE` per undirected face side. Emit one oriented edge per
  side of a facet face, one `EDGE_LOOP` per bound, and one planar `ADVANCED_FACE`
  per facet face. The resulting file covers the same surface as the held facets, but does
  not carry `Mesh.Bound()` or claim analytic faces survived.
- **Facet faces** (`flatFacets`). Triangles of one source face that are connected across their sides, lie exactly on
  one plane and wind one way about it are one face, bounded by their outline: the outer loop, then a `FACE_BOUND` per
  hole. A vertex whose only two neighbours lie exactly opposite each other on one line through it is dropped from both
  faces there, unless that would leave a loop of two sides or a second side between the neighbours. Both tests are exact,
  so the faces cover the triangles' surface. A region whose outline passes a vertex twice, and every other triangle, is
  written as triangles. The writer then splits each face of more than three corners with the reader's own triangulation
  (`stepbrep.TriangulatePlanar`); where one does not give every triangle wound the face's way, the whole body is written
  as triangles. `NewFacetedSTEPFile` and the body wire write one face per triangle,
  since the wire's bound describes the mesh its receiver reads.
- **Needles** (`stepbrep.SplitNeedles`). `STEP` and `STEPItems` remove a faceted solid's triangles with a corner
  within 64 float steps of the longest side, which a reader rejects as a face. The triangle across that side is split
  at the corner, keeping its label, and the labels are numbered again from 0, so a source face that held only needles
  has no facet. No vertex moves and the written surface moves by at most the needle's height. A needle is split only
  where the two new triangles meet every other facet at shared corners and sides alone and no other vertex lies in the
  tetrahedron the surface sweeps, both by exact predicates. Every other needle is written as it is. `NewFacetedSTEPFile` and the body wire keep every mesh triangle.
- Name each faceted solid face `decad:face:<k>`, k in decimal without leading zeros: the facet's
  source face (`Mesh.SourceFaces`) numbered from 0 by first appearance in the plan's triangle order, restarting for
  each body written (`STEP`, `STEPItems`, `NewFacetedSTEPFile` and the body wire). A facet with no source face is
  `ErrUnsupported`. Analytic faces and sheet facets stay unnamed. A reader may regroup facets by these labels;
  they change no geometry.
- Require each mesh edge twice with opposite directions, and as many
  connected facet sets as the body has shells. These checks only reject an
  inconsistent mesh; they never admit a body that `Tessellate` refused.

## File contract

- Use millimetres for coordinates, radians for plane angles, and steradians
  for solid angles. The single-shell faceted `STEP` path links its
  `FACETED_BREP` through a `FACETED_BREP_SHAPE_REPRESENTATION` to one AP214
  product definition. `NewSTEPFile`, `NewFacetedSTEPFile` and the assembly
  writer use `ADVANCED_BREP_SHAPE_REPRESENTATION` for solid products.
- Allocate entity IDs in deterministic traversal order. The same body,
  tolerance, and explicit timestamp or header produce identical bytes.
- Honor context cancellation while building records. `STEP` validates and
  builds the complete file before touching its writer; `step.Builder.Build`
  validates the header and model, and `step.Document.Write` writes only valid
  documents. I/O errors may leave a partial file.

## 9. A solid with a cavity, and a body of several lumps

Each lump (`Body.Lumps`) is one solid: its outer shell and its void shells. A lump with a cavity writes a
`BREP_WITH_VOIDS` in place of the `MANIFOLD_SOLID_BREP`. Both writer arms write every lump and every void shell. One face
the analytic arm does not take sends the whole body to the faceted arm.

**A round cavity in a mesh body.** A `Cut` whose curved tool lies strictly inside a prism or a stack keeps its mesh
result, which answers more surveys and later Booleans at least as tightly as a record would. `NewSTEPFile`, `STEP` and
`STEPItems` write the exact record instead: the body keeps how to make it from the two operands' records
(`prismboolean.TryRoundCavityCut`, the cavity cut of prism-boolean Part G), and builds it when the writer first asks.
The record is written only where its lumps and shells count as the body's, its volume lies within both bounds of the
body's (a check that only refuses), and the analytic arm takes every face. Any miss or refusal writes the mesh as
above. Only the body the `Cut` returned holds the recipe. No later operation takes it, `Transform` and `Copy`
included: a move rounds the mesh one step at a time and the record by its composed transform, and no bound here
covers how far the two part, so an image writes its mesh and states its mesh's areas.

`Body.Area` and `Face.Area` of that body read the record too, under the same admission as the writer. Each takes the
record's reading only where it states a smaller bound than the mesh's and the two intervals meet, and a face only where
one face of the record carries the body face's operand names. Two intervals that do not meet disprove the record's reading.
The first such call builds the record. `NewFacetedSTEPFile`, the other formats and every other reading of the body take
the mesh alone, `Verify` among them.

| Decision | Rule |
|---|---|
| V1 | Every lump has exactly one non-void shell (`FaceShell.IsVoid` is false). Any number of void shells may follow. A lump without one outer shell is `ErrUnsupported`. |
| V2 | The mesh has one connected facet set for each shell, and `Mesh.SourceFaces` places every facet in one shell of the body. A count that differs, a facet set that spans two shells, or a shell without facets is `ErrUnsupported`. A cavity that touches its outer shell along an edge or at a vertex, as `Cut` returns it, is one shell of the body and one facet set of the mesh, so STEP writes it as that one shell (`TestR1f1309ac3e316c20`). |
| V3 | The body, not the mesh, names the outer shell of a lump. The mesh only locates each shell's facets. |
| V4 | Each shell is a `CLOSED_SHELL` of its own faces, or of its triangles' planar faces on the faceted arm. Each void has its own shell, whose faces look into the cavity, as the body's faces and the mesh's winding both do, inside an `ORIENTED_CLOSED_SHELL` with the orientation `.T.`. |
| V5 | `BREP_WITH_VOIDS(name, outer, (voids))` names the product's solid, the name being the header's. Entity IDs follow the same deterministic order as every file. |
| V6 | Any solid is analytic where all its faces allow it. V2, V3 and V8 read the mesh, so they bind the faceted arm; the analytic arm groups the body's faces by the body's own lumps and shells (`export/step_solids.go`, `addAnalyticLumps`) and applies V1. The item of a lump without a cavity is `MANIFOLD_SOLID_BREP` or, for one lump on the compact faceted stream path, `FACETED_BREP`. |
| V7 | For a solid with cavities or several lumps, one `ADVANCED_BREP_SHAPE_REPRESENTATION` holds one item per lump, in `Body.Lumps` order. |
| V8 | The signed volume of each facet set only refuses: an outer set whose volume is not positive, or a void set whose volume is not negative, is `ErrUnsupported`, so a mesh wound against its shell's kind is never written as an `ORIENTED_CLOSED_SHELL`. |

The tests build a cube with a cubic cavity, a disjoint union of two blocks, and a cavity cube beside a block, check the entity counts, and check that every outer face's normal points away
from the cube's middle and every void face's toward the cavity's. A body of a closed shell (`ShellClosed`) is such a
solid.

## 10. Assemblies (`STEPItems`)

`NewSTEPItemsFile(ctx, items, tol, header)` returns a `STEPItemsFile` (the `step.Document` and one `STEPPart` per distinct
body); `STEPItems(ctx, w, items, tol, opts...)` writes it. `parts` does not import `export`; a caller converts its
parts to `STEPItem{Name, Body, Placement, Tolerance, Color}` as it does for `ThreeMFItems`.

| Decision | Rule |
|---|---|
| A1 | The file is an AP214 product structure: one `PRODUCT` per distinct body (first item's name is its id and name), each with its own `ADVANCED_BREP_SHAPE_REPRESENTATION` for solids or
`MANIFOLD_SURFACE_SHAPE_REPRESENTATION` for sheets, and one assembly `PRODUCT` named by `header.Name` with a `SHAPE_REPRESENTATION`. A flat file of named solids is refused: it has no instances, and a reader may drop solid names. |
| A2 | Each item is one `NEXT_ASSEMBLY_USAGE_OCCURRENCE` named by the item, placed by an `ITEM_DEFINED_TRANSFORMATION` inside the complex `REPRESENTATION_RELATIONSHIP` / `..._WITH_TRANSFORMATION` / `SHAPE_REPRESENTATION_RELATIONSHIP`, attached by a `CONTEXT_DEPENDENT_SHAPE_REPRESENTATION`. `item_1` is the child representation's origin axis, `item_2` the occurrence's axis from `Placement.Basis()` and `Translation()`. The child is `rep_1`, the parent `rep_2`. Placement never moves geometry, so analytic surfaces stay exact. |
| A3 | The exact parts share one `GEOMETRIC_REPRESENTATION_CONTEXT` that states the uncertainty, the faceted parts one that states none, and the file has only those it uses. The assembly and its colours use the faceted parts' where there is one, since they state no geometry. One application context and one `PRODUCT_DEFINITION_CONTEXT` serve every representation. |
| A4 | Each body is written by `planSTEPBody` and the corresponding solid or sheet writer, as in `NewSTEPFile`. Items naming one pointer share one product; they must agree on `Tolerance` and `Color`. |
| A5 | IDs: shared block, then each body in first-item order, then the assembly product, the occurrence axes, the assembly representation, each item's usage records in input order, and last the colour block. No map is iterated for output; equal inputs and header give equal bytes. |
| A6 | Tolerance: a zero `STEPItem.Tolerance` uses the call's `tol`; when a held faceted body refuses it with a `*decad.MeshBoundError` (`errors.As`), the body is planned once more at `Floor()`. The held facets do not depend on a tolerance at or above the floor, so the file loses no detail. `STEPPart.HeldFloor` reports it. A non-zero `Tolerance` is used as given and its refusal is returned. Error text is never parsed. |
| A7 | Colour: `Color` (alpha ignored) writes `COLOUR_RGB` (channel/255) through `FILL_AREA_STYLE_COLOUR`, `FILL_AREA_STYLE`, `SURFACE_STYLE_FILL_AREA`, `SURFACE_SIDE_STYLE`, `SURFACE_STYLE_USAGE(.BOTH.)` to one `PRESENTATION_STYLE_ASSIGNMENT` per distinct RGB, a `STYLED_ITEM('color')` on each representation item of a coloured body, and one `MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION` last. |
| A8 | Not written: material, mass, density, body-less parts. A reflection or invalid placement is `ErrDegenerate`. The whole `step.Document` is built before the writer is touched. |

`decad.ReadSTEP` refuses such a file with `ErrUnsupported` because it does not read placements. `decad.ReadSTEPAssembly`
reads it: names, placements, colours and one mesh per product (`agent-docs/format-io-design.md`, STEP assembly import). The tests check the
graph with the `step.Document` entities (`export/step_items_test.go`). An independent STEP reader has read two
placed sheet occurrences and a mixed sheet-and-solid assembly with the expected area and bounds.
