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
  - Where `Verify` has found a check of the body failing, both writers request `Body.Tessellate` at `VerifyBoundary`
    and return what it returns.
  - The file states no tolerance or uncertainty, so it claims nothing tighter than the body's own bound.
- Admit one valid `BodySolid` of one or more lumps, each with one outer shell
  and any number of void shells (§9). Sheets follow Sheet geometry above. Refuse a mesh whose connected
  facet sets do not match the body's shells one to one.
- Use analytic AP214 faces when every body face is a `Plane`, a `Cylinder`, a `Cone`, a `Sphere` or a
  `Torus` whose tag states no departure from the face's surface (below), and every edge is a `Line3`, an
  `Arc3`, an `Ellipse3` or a full `Circle3`. A plane's loops
  are one full circle each, or chains of lines and arcs (at least three
  edges, or two when one is an arc). A cylindrical wall is either full —
  exactly two one-circle boundary loops with distinct start points whose source coedges agree on one
  uniform reversal (below), else the body takes the faceted writer — or partial: one loop of at least four edges,
  each an `Arc3` about
  the cylinder's axis (its `Axis` that axis or its negation, exactly) or an `Ellipse3`, or a `Line3`
  along it (an exactly zero cross product). A move rounds both, so either comparison also holds within 1e-11 mm
  over the edge, its vertices' own bounds included (`moveGapMax`), with lines and arcs or ellipses
  both present, since a side line split by a neighbouring face's vertex is
  several `Line3`s. A loop fillet's straight-walk patch is such a wall, closed
  by quarter-meridian arcs or by mitre ellipses.
  A conical wall is full or a patch. A full wall has exactly two one-circle boundary loops whose
  start vertices lie on one meridian. It is written as a `CONICAL_SURFACE` placed at the cone's `Origin`,
  with the cone's `Radius` there and its `HalfAngle`, and a seam along the generator between the starts.
  A cone patch has one loop of at least three edges on a cone whose `Radius` is exactly zero, so its
  `Origin` is the apex. Each edge is an `Arc3` about the cone's axis (its `Axis` the cone's or its
  negation and its `Center` on the axis, exactly) or a `Line3` along a generator (an exactly zero cross
  product of its two ends taken from the apex), with both kinds present. A loop chamfer's convex corner
  gives two arcs and two generators; a reflex corner gives one arc and two generators meeting at the apex
  vertex. Every such corner cone is a cap-blend band patch whose tag states a departure, so a chamfered
  body takes the faceted writer. Its face sense is its outward
  normal against the radial direction at its first vertex off the axis, since the `CONICAL_SURFACE`
  normal leans away from the axis at every point off it.
  A sphere patch has one loop of at least three `Arc3` edges, each a great circle: its `Center` and
  `Radius` the sphere's, exactly. A box corner's fillet ball is three quarter arcs. A great-circle cap is a
  sphere patch whose one loop is one full `Circle3` with the sphere's `Center` and `Radius`, exactly; a
  revolved hemisphere's equator is one. A sphere face bounded by a smaller circle is not proven to lie on
  that circle's sphere by these exact comparisons and takes the faceted writer. A sphere patch is written as a
  `SPHERICAL_SURFACE` at the sphere's `Center`, placed about the world z axis, with the sphere's
  `Radius`; its sense is its outward normal against the direction from the centre.
  Every arc of a cone, sphere or torus patch, and a great-circle cap's circle, has both vertices in its own
  plane (an exactly zero dot product of each with its `Axis` from its `Center`), and every vertex of a cone, sphere or horn torus
  patch is `Exact`. Both checks only refuse: an arc record whose axis does not hold its vertices, or a vertex
  whose position carries a bound, is not proven to lie on the curves and surface the file states
  through it, and the body takes the faceted writer. A loop fillet's meridians pass the plane check
  where the record denotes their feet exactly: the fillet holds those feet at the exact point
  (`agent-docs/modify-design.md` Part L §4 step 1), so the rounded plate's top-loop fillet (loop-fillet
  P8 with its top loop filleted r = 2) holds every vertex `Exact` and writes analytic. The vertex
  check covers cone, sphere and horn torus patches only. The same reason
  holds for the other arms, which do not apply it: a plane, cylinder or other torus face writes its held
  vertex coordinates through its curves and surface whatever bound they carry, so such a file states
  points the body does not prove lie on them. The bounds those faces carry are rounding. Applying the
  check to every arm would send each of those bodies to the faceted writer
  (`agent-docs/missing-features.md`).
  A cone, sphere or horn torus patch's loop is walked by the edge-use rule, never by a parameter-plane
  area, which a cone's or horn torus's apex vertex leaves undefined. Every other face is walked as its own rule below decides. A
  closed shell uses each edge once in each direction, so each patch is walked so that every edge it
  shares with a face already decided runs opposite to that face's use, and the decided set grows until
  no patch is left. A patch that no decided face reaches, or whose shared edges ask for both walks,
  sends the body to the faceted writer.
  A turned cone wall of one circle that ends in its tip (`facedeparture.WrittenCone`) gets a vertex at the tip and one
  seam from the circle's start to it, used once each way.
  A complete sphere or regular ring from an authenticated full Revolve writes analytically under any finite, valid
  placement: a shift, a turn or a mirror. The record proves the complete surface before the placement, and the placed tag
  lies within 1e-11 mm of the placed record (`facedeparture.TagDeparts`). The one vertex the writer adds is an exact
  float triple with an exact outward normal, or rounds by less than 1e-11 mm on a face that faces out there
  (`export/step_analytic_closed.go`). A sphere uses a north-pole vertex loop.
  A ring uses two shared circle edges, each used in opposite directions. Any other case falls back
  to the faceted writer. `ReadSTEP` and the body wire receiver read this writer's whole spheres, rings,
  whole-turn tori, great-circle caps, star-shaped sphere patches, torus patches whose meridians are single edges and horn
  torus patches (STEP import I15, I17 and I18 in `agent-docs/format-io-design.md`). They refuse other sphere and torus
  loops this writer admits, and the body wire writer then sends the faceted product.
  Emit one `ADVANCED_FACE`
  per body face. Share `VERTEX_POINT`s and `EDGE_CURVE`s by body topology
  identity. An `Arc3` edge is a `CIRCLE` placed about its own `Axis`, with the
  reference direction to its start vertex, trimmed by its two vertices; it
  sweeps counter-clockwise about that axis from start to end, so its
  `EDGE_CURVE` keeps the circle's sense.
  An `Ellipse3` edge is an `ELLIPSE` placed at its `Center` about its `Axis`
  with `Major` as the reference direction and `SemiMajor`, `SemiMinor` as the
  semi-axes; it sweeps counter-clockwise from start to end, as the `EDGE_CURVE`
  states. A torus is a `TOROIDAL_SURFACE` at its `Center` about its `Axis`
  with its major and minor radii (a minor above the major, a spindle torus,
  is written as is). A whole-turn torus has exactly two one-circle loops whose
  start vertices lie on one azimuth (an exactly zero cross product, or one a move rounded, below); it
  receives one synthetic seam, the tube circle through both start vertices,
  used twice in opposite directions. A pipe bend
  (`export/step_analytic_bend.go`) has two one-circle loops too, but each
  circle runs round the tube: its `Axis` is perpendicular to the torus axis,
  its `Radius` is the torus's `Minor`, its `Center` lies on the tube's centre
  circle, and its start vertex lies in its plane; the tube clears the axis, and
  both start vertices lie at one height and one distance from the `Center`,
  all exactly, or where a move rounded them within 1e-11 mm (`moveGapMax`), the start vertices' own bounds
  included, of the torus as the file states it. Its synthetic seam is the arc about the torus axis through both
  start vertices, used twice in opposite directions. Two tube circles bound two
  bends that together make the whole torus. The edge-use rule fixes how the
  face walks the circles, the walk has the face on its left, and the seam runs
  through that side, so a bend of more than half a turn is written as itself.
  A torus patch has one loop of at least
  four `Arc3` edges, each about the torus axis (a parallel) or in a plane
  holding it (a meridian), both kinds present, every meridian's `Radius` the
  torus's `Minor`, exactly, so the tag holds the tube the meridians run round.
  Its sense follows its outward
  normal against the torus's own, which points away from the tube's centre
  circle, and its loop is reversed when its signed area in the (azimuth, tube
  angle) plane disagrees with that sense. A horn torus patch is a torus whose
  `Minor` equals its `Major`, exactly, so its tube touches its axis at its
  `Center`, bounded by one loop of three `Arc3` edges, each a parallel or a
  meridian holding both its vertices in its own plane: exactly one vertex at
  the `Center` (the apex), every edge at the apex a meridian, and exactly one
  parallel. A pocket mouth fillet's reflex corner (loop-fillet LF6) is one:
  its connector arc and the two meridians that run down to the apex. It is a
  `TOROIDAL_SURFACE` with both radii equal, walked by the edge-use rule, since
  its apex has no azimuth, and its sense is its outward normal against the
  torus's own at its first vertex off the axis, where the surface has a
  normal. Its meridians' `Radius` is the torus's `Minor`, exactly, as on a
  four-edge patch. Every leg only refuses; P2's pocket mouth fillet, r = 1.5,
  writes its four corners so. The horn patch is a plain `TOROIDAL_SURFACE`
  because that entity has no rule comparing its radii, while
  `DEGENERATE_TOROIDAL_SURFACE` requires its major radius below its minor, and
  no outside STEP reader in this repository checks the result.
  The analytic writer copies each face's tag as it is held: the STEP surface
  is the float image of the `Plane`, `Cylinder`, `Cone`, `Sphere` or `Torus` tag. A face whose tag
  is not proven to be the surface the face carries sends the whole body to the faceted writer before
  any face is read. Such a face states a nonzero `topo.Face.NormalBound` or
  `topo.Face.HeldNormalBound`, states a nonzero `topo.Face.AxialDelta` (a planar face displaced along
  its own normal from the level its tag holds), or carries a denoted surface (`topo.Face.Denoted`, a
  revolve face's record, which a mesh Boolean's retained face keeps) that its tag does not equal
  exactly. A `Plane`, `Cylinder` or `Torus` tag equals its record when `stitchflux.TagIsDenoted` says
  so, by exact rational equality on the record's own points; a `Sphere` tag also needs its radius to
  equal the recorded radius, which `TagIsDenoted` does not read. A partial
  revolution's cap equals its record when `stitchflux.CapIsDenoted` finds it on the plane through the recorded axis along
  the recorded cap direction, which a cap at a whole number of quarter turns can be: the revolve places those with the
  exact sine and cosine (`revolveangle.Angle.HeldSinCos`).
  A move rounds a tag and leaves the record exact, so the `Torus`, `Sphere`, `Cylinder` or flat `Plane` tag of a full
  revolution that does not equal its record is also written where `facedeparture.tagNearRecord` bounds its distance from
  the record by 1e-11 mm (`recordGapMax`). With `G` the record's placed basis and `e` the sum of the magnitudes of
  `GᵀG − I`, an orthonormal frame lies within `e` of `G`, so the bound adds: the gap between the tag's centre (or line, or
  plane) and the recorded axis point, the differences of the radii, `e` times the farthest distance from the record's
  origin, and the chord between the two axes, plus `e` and the tag axis's own departure from unit length, times the
  surface's reach. The full circles that bound a cylinder or a flat end keep within the same bound of a recorded end. A
  complete ring or ball placed by such a move keeps the complete-surface arm (`closedstep.Coverage.Placed`): the record
  before the placement proves it complete, the placed tag is what the file states,
  and the vertex and curves the writer adds are rounded by less than that bound. A partial sweep's cap and a moved
  cone have no such bound and stay faceted.
  A `Cone` tag never equals its record: its apex is a float and its half-angle an `atan2`, and no float angle has a
  recorded slope. A full turned cone wall is written from its record instead (`facedeparture.WrittenConeOf`): placed at
  the centre of one recorded rim with that rim's radius, both exact, with the recorded axis and the held half-angle. The
  recorded and the written wall then start on one circle and are compared end to end. With `r0` the radius there, `h`
  the exact height of the other end and `T` the tangent of the held half-angle, points of equal height lie at most
  `|r0 + h·T − r1|` apart, `r1` being the recorded radius at the other end, and a pointed wall's tip also moves by
  `|h + r0/T|` along the axis. Both must keep within 1e-11 mm (`coneDepartureMax`) at the worse end of `T`'s enclosure,
  the written radius must stay positive through a frustum, and the rims' start vertices and the tip must be exact; else
  the body is written faceted. The bound holds for the file read as binary64 numbers, which the writer's shortest
  decimal text gives back bit for bit. The check only refuses: such a face is not proven
  to lie on its tag, so a file stating that surface would claim more than the body proves. `export`
  reads the face through `internal/facedeparture`, which the root package installs
  (`reader_install.go`), since a public `Face` exposes none of these fields.
  The bodies the check sends to the faceted writer include every Loft with a cap not proven to lie
  exactly on its section plane, which states the loft's vertex displacement (`agent-docs/loft-design.md`
  §18; a cap on a tilted plane whose held points round off it), every join Loft whose admitted caps
  state a nonzero plane gap (`agent-docs/prism-boolean-design.md` Part P §4), a Loft bore cylinder
  with a rounded center or an inexact frame map (`agent-docs/loft-design.md` §18), an extrusion up to
  a face at an offset whose level no float holds (a `ToFace` stop 0.1 mm above a cap at z = 10), every
  loop chamfer's corner cone, which is a cap-blend band patch (`agent-docs/modify-design.md` Part R
  §8.3), every drafted wall, plane or cone, whose tag is a rounding of the tilted surface
  (`agent-docs/modify-design.md` Part D DD4), every partial revolution, and every revolved cone. Their
  departures are rounding-sized and differ between architectures.
  A revolved tube's cylinders and annular caps equal their records and keep the analytic writer, and
  so does a world-frame Loft of a square with a centred circle hole, whose bore and caps are exact. A
  revolved ball's sphere and a revolved ring's torus may use the complete-surface arm described above. No producer builds a full conical wall or a
  cone patch that the analytic writer receives; the arm's own tests write a revolved frustum and the
  loop chamfer corners through the writer directly.
  A full cylindrical wall whose two circle start points align exactly with
  its axis receives one synthetic straight seam edge, used twice in opposite
  directions in its STEP loop. When they do not align, write the two original
  circular loops as separate `FACE_BOUND` entities, without a synthetic seam.
  Reuse the same source edges as the cap faces and preserve each directed use;
  do not move or project a vertex to manufacture alignment. A circular loop on
  a cylinder is not a `FACE_OUTER_BOUND` (ISO 10303-42:2003 §5.4.17).
  This admits the two-loop topology without asserting the rounded seam points
  are exactly parallel. The tag-departure gate and the existing STEP precision
  limitations above remain in force. Plane faces use their source outer and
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
  path, `STEP` writes one `CARTESIAN_POINT` per mesh vertex and one planar
  `FACE_SURFACE` per triangle. A `POLY_LOOP` references the shared points
  in triangle order. Its `FACE_OUTER_BOUND` and the face both use positive
  sense. The plane uses the same construction as a planar `ADVANCED_FACE`.
- The other faceted paths preserve mesh vertex indices as distinct `VERTEX_POINT`s and
  share one `EDGE_CURVE` per undirected mesh edge. Emit one oriented edge per
  facet side, one `EDGE_LOOP`, `FACE_OUTER_BOUND`, and planar `ADVANCED_FACE`
  per facet. The resulting file represents the held facets exactly, but does
  not carry `Mesh.Bound()` or claim analytic faces survived.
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

| Decision | Rule |
|---|---|
| V1 | Every lump has exactly one non-void shell (`FaceShell.IsVoid` is false). Any number of void shells may follow. A lump without one outer shell is `ErrUnsupported`. |
| V2 | The mesh has one connected facet set for each shell, and `Mesh.SourceFaces` places every facet in one shell of the body. A count that differs, a facet set that spans two shells, or a shell without facets is `ErrUnsupported`. A cavity that touches its outer shell along an edge or at a vertex, as `Cut` returns it, is one shell of the body and one facet set of the mesh, so STEP writes it as that one shell (`TestSTEPWritesACavityThatTouchesTheOuterShell`). |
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
| A3 | One `GEOMETRIC_REPRESENTATION_CONTEXT`, one application context and one `PRODUCT_DEFINITION_CONTEXT` serve every representation. |
| A4 | Each body is written by `planSTEPBody` and the corresponding solid or sheet writer, as in `NewSTEPFile`. Items naming one pointer share one product; they must agree on `Tolerance` and `Color`. |
| A5 | IDs: shared block, then each body in first-item order, then the assembly product, the occurrence axes, the assembly representation, each item's usage records in input order, and last the colour block. No map is iterated for output; equal inputs and header give equal bytes. |
| A6 | Tolerance: a zero `STEPItem.Tolerance` uses the call's `tol`; when a held faceted body refuses it with a `*decad.MeshBoundError` (`errors.As`), the body is planned once more at `Floor()`. The held facets do not depend on a tolerance at or above the floor, so the file loses no detail. `STEPPart.HeldFloor` reports it. A non-zero `Tolerance` is used as given and its refusal is returned. Error text is never parsed. |
| A7 | Colour: `Color` (alpha ignored) writes `COLOUR_RGB` (channel/255) through `FILL_AREA_STYLE_COLOUR`, `FILL_AREA_STYLE`, `SURFACE_STYLE_FILL_AREA`, `SURFACE_SIDE_STYLE`, `SURFACE_STYLE_USAGE(.BOTH.)` to one `PRESENTATION_STYLE_ASSIGNMENT` per distinct RGB, a `STYLED_ITEM('color')` on each representation item of a coloured body, and one `MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION` last. |
| A8 | Not written: material, mass, density, body-less parts. A reflection or invalid placement is `ErrDegenerate`. The whole `step.Document` is built before the writer is touched. |

`decad.ReadSTEP` refuses such a file with `ErrUnsupported` because it does not read placements. `decad.ReadSTEPAssembly`
reads it: names, placements, colours and one mesh per product (`agent-docs/format-io-design.md`, STEP assembly import). The tests check the
graph with the `step.Document` entities (`export/step_items_test.go`). An independent STEP reader has read two
placed sheet occurrences and a mixed sheet-and-solid assembly with the expected area and bounds.
