# Interchange format design

One part per file-format reader or writer that is small enough to share a document. Each part keeps its own `§`
numbers; cite a `§` number as "Part name §N". STEP export has its own document, `agent-docs/step-export-design.md`.

## STEP import

`ReadSTEP` reads supported planar, cylindrical, conical, spherical and toroidal solids and shell-based surface models into a
`MeshBody`. It is the import counterpart of `export.STEP`'s faceted arm and of the analytic faces I12, I15, I17 and I18 name
(`agent-docs/step-export-design.md`), and adds no geometry kernel. Three plain-data packages
do the work: `internal/stepread` parses the file's syntax, `internal/stepbrep` reads its B-rep and `internal/polytri` cuts
a planar polygon with holes into triangles.

### 1. Contract

```go
func ReadSTEP(ctx context.Context, r io.Reader, opts ...MeshImportOption) (*MeshBody, error)
```

| Decision | Rule |
|---|---|
| I1 | The file is ISO 10303-21 (Part 21): the first `DATA;` section is read, the header and comments are skipped, and an instance may be complex, a run of `NAME(...)` groups in parentheses. A file that is not well-formed is `ErrMalformedMesh`. A value nested deeper than `stepread.MaxDepth` (256) levels is not well-formed: an entity's or complex part's parameter list is level 0, and each nested list and each typed value's parameter list adds one. |
| I2 | Every `MANIFOLD_SOLID_BREP`, `FACETED_BREP` (I2a), `BREP_WITH_VOIDS` and `SHELL_BASED_SURFACE_MODEL` is read. Each closed shell, and each void shell inside an `ORIENTED_CLOSED_SHELL`, gives its faces. A file with none is `ErrMalformedMesh`. |
| I2a | A `FACETED_BREP` names one nonempty `CLOSED_SHELL` of planar `FACE_SURFACE` faces. Each bound names a `POLY_LOOP` of at least three points. A violation is `ErrMalformedMesh`. Each bound charges its point count minus two to the shared triangle allowance before its points are walked, including in the topology reader. Triangulation, winding, vertex welding and face labels use the same rules as the other solid items. SA0 reads a single product with a `FACETED_BREP_SHAPE_REPRESENTATION`. |
| I3 | A face is an `ADVANCED_FACE` or `FACE_SURFACE` on a `PLANE`, bounded by `FACE_OUTER_BOUND` and `FACE_BOUND` loops of `EDGE_LOOP` of `ORIENTED_EDGE` or of `POLY_LOOP`. A loop's vertices are those of its oriented edges' starts, taken backwards where the edge is `.F.`. A `VERTEX_LOOP` bound is read only as a whole sphere's (I18); on any other face it is `ErrUnsupported`, since it is valid STEP the reader does not read. A face that marks no `FACE_OUTER_BOUND` takes for its outline the bound with the largest area, which is the one that encloses the others, whatever its place in the list. The areas are compared exactly, or through their enclosures for arcs, and a face with two or more such bounds whose largest area is not proven is refused. The triangulation then refuses what it refuses of a marked face; it is not a test that the bounds nest or do not cross. Every `EDGE_LOOP`, on this and every other surface, closes: each oriented edge ends at the `VERTEX_POINT` the next starts at, the last at the first one's start, or at one with exactly the same coordinates, compared in the file's length unit before the conversion to millimetres. A loop with a gap, however short, is `ErrMalformedMesh`. |
| I4 | A face on a surface other than a plane, a cylinder, a cone, a sphere (I15, I18) or a torus (I17), or an edge that is no `LINE`, `CIRCLE` or `HYPERBOLA`, is `ErrUnsupported`, naming the entity type. An edge on a `SURFACE_CURVE` or `SEAM_CURVE` is read as that entity's `curve_3d`; its pcurves' 2D geometry is not read and `master_representation` selects nothing. A wrapper is `ErrMalformed` unless it has four fields, an enumerated `master_representation`, and one or two `PCURVE`s or surfaces (a `SEAM_CURVE`: two `PCURVE`s); each `PCURVE` must name a surface and a `DEFINITIONAL_REPRESENTATION` with defined items and context. Free-form surfaces, `DEGENERATE_TOROIDAL_SURFACE`, ellipses and curves are not read. The sphere and torus readers (I15, I17, I18) and the `VERTEX_LOOP` refusal (I3) report a well-formed construct they do not read as `ErrUnsupported`, never `ErrMalformed`: the body wire writer falls back to faceted output on `ErrUnsupported` alone (`agent-docs/body-wire-design.md`). |
| I5 | The face's outward normal is its plane's axis, reversed where `same_sense` is `.F.`. The outer loop is wound counter-clockwise about it, the holes clockwise, whatever order the file lists them in, and the triangles are wound counter-clockwise about it. A void shell's flag `.F.` on its `ORIENTED_CLOSED_SHELL` turns every face of that shell over. The oriented shell's element is a closed shell: one whose element is another `ORIENTED_CLOSED_SHELL`, itself included, is `ErrMalformedMesh`. |
| I5a | A plane face with a three-point outer ring and no holes uses the sampled ring as its triangle. The reader decides winding by the exact sign of the two edge differences crossed and dotted with I5's normal over the decoded coordinates. A zero sign or a nonfinite point is `ErrMalformedMesh`. The triangle uses the same weld and limit as a triangulated polygon. |
| I6 | A polygon with holes is cut by ear clipping after the holes are bridged into the outline, the rightmost hole first. A hole is joined from its rightmost point to an outline point to its right: the one the ray to the right finds, at its last place in the ring, or a point that blocks the way there, the one at the smallest angle with the ray. Several holes may join the outline at one point, which then stands in the ring at several places, and the place taken can face away from the hole. A face refused with those joins is joined again, with each hole at a place whose inside angle holds the hole point, and cut with exact signs, within the second cutting's work limit (section 5). That is done only where the face has a hole, its rings as given to the cutter are exactly well formed (as for the second cutting below) and the joined ring is no longer than the second cutting takes; otherwise, and where this gives nothing, the face keeps its refusal. There, of outline points that make the same angle with the ray, the nearest is taken, except where the slope of that angle overflows, and where no place of the outline point the ray finds faces the hole point, that point's last place stands. The choice of a join, both the outline point and its place, is made in float arithmetic. Where a first join stands at a place that faces away from its hole, two bridges cross there and the first cutting seldom gives an answer, so the second joining is tried before it. The first cutting follows where that gives nothing or drops its last triangle, and such an answer stands only where the first cutting gives none. Every triangle of an answer of the second joining is counter-clockwise. The exact signs of both cuttings are signs on the projected points: they say nothing of the triangle in three dimensions. A face with no area, a hole outside its outline or one that crosses it, a boundary with no ear, and a face whose last three points run clockwise, judged exactly, where dropping them leaves triangles that cover more than the outline less its holes by over 1e-6 of it, are `ErrMalformedMesh`. The last is not a complete test for a boundary that crosses or touches itself: a contour that goes round twice, a counter-clockwise lobe in a hole, a touching or retraced edge (including, at extreme scales, a hole corner on an outline corner), an excess up to the limit, and area missing because float arithmetic dropped a counter-clockwise triangle can still be accepted. It is a compatibility change with a material cost: a file with such a face could be read as an open body that `RepairMesh` closed with the right volume, and is now refused as a whole; the first cutting also refuses a sound face that float arithmetic cuts wrongly by over 1e-6. A face refused for that excess is cut a second time with exact signs, and only where its rings, as they are given to the cutter after the projection (not the points of the file), are exactly well formed: each ring simple with no point twice in a row, no two rings meeting, every hole inside the outline and outside the other holes, the outline counter-clockwise and the holes clockwise. The second cutting's triangles then cover that face exactly once, except where a clockwise last triangle is dropped, on at most 1e-6 of the face's area. The second cutting of the first joins changes no other first answer and no earlier refusal. A sound face whose joined ring has no ear with either joining, or that needs more than a limit (section 5), is refused. Each reader cuts a face in that face's own projection, so the two caps of one plate can be cut differently: a solid is read only where every face of it is cut, at first or again, so a whole plate with a cap that no joining cuts is still refused, even where one of its faces alone, in another projection, is recovered. A face with a projected coordinate that is not finite keeps its earlier answer. |
| I7 | Lengths are in millimetres. The file's unit is the length unit its `GLOBAL_UNIT_ASSIGNED_CONTEXT` lists: an `SI_UNIT` with a prefix of metre, or a `CONVERSION_BASED_UNIT` named `INCH` or `FOOT`. A file that names none is read as millimetres. |
| I10 | A `HYPERBOLA` edge is cut at even steps of its parameter t into chords within the chord tolerance of it, by its second derivative. A `CIRCLE` edge is cut into chords of at most `2·acos(1 − 0.01/r)` radians at the default chord (I16), a function of its radius alone: 0.01 mm is how far the polygon may lie inside its arc. The points are made once for each `EDGE_CURVE`, in its own direction, and reused by every face that walks it, so the chords of two faces on one edge are the same and the mesh closes. An arc runs counter-clockwise about its axis when the edge's `same_sense` is `.T.` and clockwise when not, and is a whole turn when its ends coincide. An arc is cut into at least 2 chords and a whole turn into at least 3, so a ring never has fewer than 3 points at a coarse chord; sphere and torus grid counts keep their own rules (I15, I17, I18). |
| I16 | `internal/stepbrep.ReadAtTolerance` accepts a caller-supplied positive, finite chord in mm in place of 0.01. It bounds the sample count by the triangle limit before allocation, and refuses an unrepresentably small chord. `ReadSTEP` and `ReadSTEPAssembly` read at the `WithChordTolerance` chord (I20), else at `stepbrep.DefaultChord`, I10's 0.01 mm; with the default, `ReadSTEP` makes the call `stepbrep.Read` makes. The option is checked as `Body.Tessellate` checks its tolerance, while the options are folded and before any byte is read: a kind other than `units.Length` is `ErrUnitKind`, a non-finite millimetre value `ErrNotFinite`, a negative one `ErrNegativeMagnitude` and zero `ErrDegenerate`. The last occurrence of the option wins. |
| I11 | A plane's loops may hold arcs: the polygon of their chords is cut as in I6, so a drilled plate's faces read. |
| I12 | A `CYLINDRICAL_SURFACE` or `CONICAL_SURFACE` wall is read in one of two shapes, the same for both: the ladder and the strip use the points of the arcs and their angles about the axis, and never the radius. A wall with one bound of arcs at two heights and lines along the axis, which is a seamed full wall or a partial wall, is a ladder of triangles between its two arcs, the points of each in order of angle and the two lists merged. A wall with two bounds that each go once round the axis, with no seam, is the same ladder between its two rings: each ring is put in order of angle and cut open at its first point, the second at its point at or just before the first ring's, and ends at that point again a full turn on. Each step of each ring is so taken once and the band closes, however the angles round. A triangle spans neighbouring points only, so it lies on the cylinder within the chord tolerance, and on a cone within it for the two arcs' own radii. A cone wall of one bound that touches the axis once, at its tip, is a fan from the tip to the points of its one arc, a whole circle with a seam or an arc between two lines; its area is the ladder's with a second radius of zero. A cone that reaches the axis any other way is `ErrUnsupported`. A cylinder wall with one bound of arcs across the axis and lines along it at more than two heights, as beside a keyway, is cut in the chart of angle and height ear by ear, narrowest in angle first, no triangle wider than the widest step of an arc, so it too lies on the cylinder within the chord tolerance; only the ring's own points are used, at most 2¹⁴ of them. A cone wall with one bound whose angle about the axis rises all along one side and falls all along the other, such as an arc and the hyperbolas between its ends, is cut between those two sides, with one triangle at each end that reaches both, so that no triangle lies in a flat face beside it; where one side is a single chord, the other is folded at its point farthest from it. Any other bound, a wall with holes, a cone with any other bound that leaves its two heights, or a cylinder bound that is not so cut is `ErrUnsupported`. |
| I13 | A wall's triangles face along the cylinder's outward radius, or against it when the face's `same_sense` is `.F.`, as a bore's is, and are turned over with a void shell whose flag is `.F.` (I5). |
| I14 | A file that places its shapes as an assembly is `ErrUnsupported`: any `NEXT_ASSEMBLY_USAGE_OCCURRENCE`, `ITEM_DEFINED_TRANSFORMATION` or `REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION`, as a simple instance or as a member of a complex one. The reader applies no placement, so reading the solids would lay every part at its own origin over the others. A file without them is read as before. `ReadSTEPAssembly` reads such a file (the STEP assembly import part). |
| I15 | A `SPHERICAL_SURFACE` face is read as a cap when it has one bound whose points lie on the sphere and on one circle of latitude about the axis of the ring's walk (Newell's normal). The cap is the part of the sphere to the left of the walk seen from outside, round that axis, and round its opposite where `same_sense` is `.F.`, whose normal points to the centre. It is cut into `ceil(θ·m/2π)` rings of latitude, `θ` the cap's polar angle and `m` the boundary's points, each ring carrying the boundary's own azimuths, and a fan to the pole; the outermost ring is the boundary's own points, so the cap meets its neighbours along the same chords (I10). A bound with a point off the sphere is `ErrMalformedMesh`. A one-bound face of great-circle edges is first tried as a patch (I18). A loop refused as written may hold a **seam**: one arc that lies on the sphere, walked out and then straight back. When every edge of the loop ends at the `VERTEX_POINT` entity the next starts at (equal coordinates are not a join), the other edges are arcs of one circle from the seam's start back to it, all one way round and one turn in all, and the arc leaves that circle's plane into the cap and ends inside it, the seam bounds nothing and the face is the cap those edges state. The mesh then holds no vertex chain along the seam. A boundary that is otherwise not a circle of latitude, a zone with two bounds, and a whole sphere bounded by an edge loop that retraces a seam (a ring enclosing no area, or of fewer than three points from two or more edges) are `ErrUnsupported`. The radius is read in the file's length unit (I7). A cap's triangles face along the radius, or against it where `same_sense` is `.F.`, and turn with a void shell (I5, I13). |
| I17 | A `TOROIDAL_SURFACE` face (placement, major radius `R`, minor radius `r`, both positive) is read when it has exactly one bound; a face with any other number of bounds is `ErrUnsupported` naming `TOROIDAL_SURFACE`, decided before the radii are read. Every boundary point lies on the torus within `1e-7·max(1, R+r)` mm, else `ErrMalformedMesh`. Each oriented edge is a `CIRCLE` that is a parallel (its axis along the torus axis, its centre on it) or a meridian (its plane holding the torus axis, its centre on the tube's centre circle, its radius `r`); any other edge is `ErrUnsupported`. The loop is one of five shapes, decided from its edges alone: a **ring** (one whole parallel and one whole meridian, each walked once in each direction), a **band** (two whole parallels joined by one meridian seam walked once in each direction), a **patch** (a run of parallels, one meridian, a run of parallels, one meridian, no whole turn), a **horn patch** (`R` equals `r` within the tolerance; one parallel and two meridians that meet at the apex on the axis), or a **pipe bend** (two whole meridians, walked in opposite directions round the tube, joined by one parallel seam of less than a whole turn walked once in each direction). Any other loop is `ErrUnsupported`. The two meridians are the rows' ends: row `k` runs from the `k`-th point of one meridian to the `k`-th of the other, both counted from the first parallel run, and its interior points are its left end turned about the torus axis by equal fractions of the first run's signed sweep, as many steps as I10 gives a circle through that end about the axis, and at least 3 when the row goes once round it. Row 0 and the last row are the parallel runs' own points; a horn patch's last row is its apex. Two meridians with different point counts are `ErrUnsupported`; this happens only when their sweeps differ by rounding at a step boundary. Neighbouring rows are joined by a ladder merged by fraction along the row, as I12 merges by angle. The reader reads the rectangle the edges bound whichever way the loop runs; every ladder triangle turns the same way in the rows' own parameters (along a row, then from row to row), and that way is read once per face against the torus's outward normal (away from the tube's centre circle) from the surface's tangents at the first point of a meridian, so a coarse grid faces one way; triangles face along that normal, against it where `same_sense` is `.F.`, and turn with a void shell (I5). The total triangle count is checked against the limit before any row is built. |
| I18 | A `SPHERICAL_SURFACE` face with one `VERTEX_LOOP` bound is a whole sphere. Its vertex lies on the sphere within `1e-7·max(1, radius)`, else `ErrMalformedMesh`, and is one pole of a latitude-longitude grid about the axis through it: `max(2, ceil(π/s))` rows and `max(3, ceil(2π/s))` columns, `s` I10's step for the sphere's radius. A loop of great-circle arcs takes the spherical patch rule below. |
| I19 | Every vertex a curved face (I12, I15, I17, I18) adds lies on its analytic surface to rounding. Each triangle spans at most one sample step along each of its two parameter directions, so its centroid lies within about twice the chord of the surface; the tests allow three times. |

**Spherical patch (I18).** Take a one-bound loop of at least two short great-circle arcs.
Prove that consecutive endpoints coincide and that every arc has the same nonzero azimuth direction about the
vertex-sum pole. The exact determinant of the pole and both endpoint directions gives the azimuth direction of
their positive span. Count crossings of a fixed meridian to prove one turn. The edge walk and surface sense choose
the pole or its antipode. A complementary patch or one whose original pole does not see all its vertices in its
open hemisphere requires exactly matching circle centres and radii and exact endpoint incidence on the circle planes.
In a closed shell, the topology and mesh readers require one use in each direction of every spherical rim
`EDGE_CURVE`, after the `ORIENTED_EDGE` and `FACE_BOUND` flags are combined, else `ErrMalformedMesh`.

Keep the shared rim samples. When the patch reaches behind its pole, subdivide interior angular and radial
intervals and ladder the original rim to the first ring. Reject any triangulation with the wrong winding or
radial error above twice the chord. For a triangle of squared diameter `D²` and radial vertex squares `qᵢ`,
convex weights give a radial square in `[min(qᵢ) − D²/3, max(qᵢ)]`. Check the enclosure with exact dyadic
arithmetic. A loop without a certified star centre takes the existing one-circle cap rule or is refused.
| I20 | `WithChordTolerance(tol)` sets how far a circular edge may lie from its polygon. Every `CIRCLE` edge's polygon lies within the chord of its arc (I10), and a sphere or torus grid within about twice the chord (I19). This is not a proven bound: a `MeshBody` carries no `Bound`. A file without curves reads exactly, so the option binds nothing there: `ReadSTL`, `ReadOBJ`, `ReadThreeMF` and `ReadIGES` check it (I16) and ignore it. `bodywire.Body.Tessellate` refuses it with `ErrDegenerate`, because its tolerance argument is the chord. |
| I8 | Vertices at identical coordinates are welded, as the other readers weld. The one repair is I21's split beside flat triangles, so `MeshBody.Report` says what the faces made. |
| I9 | The limits of `MeshImportOption` apply: bytes before the parse, and triangles as the faces are cut. A canceled context returns its error. Each face also counts the points it places in its rings, rows and grid before allocating them, and a new circular edge's samples before they are made. A ring of n points gives at least n − 2 triangles, so a face whose points pass the remaining triangle budget plus two cannot fit and is `ErrMeshTooLarge` before its points are held. |
| I21 | Where the triangles read make a body that is not closed and `MeshReport.DegenerateTriangles` is not zero, the split beside flat triangles runs on them alone (`meshrepair.SplitFlatOnly`, `agent-docs/mesh-import-design.md` §7.1): no weld, no orientation, no hole fill, the same vertex list. Its mesh is used only if no triangle with area was dropped, it has exactly as many triangles, `NewMeshBody` takes it, it is closed and its exact signed volume is positive; otherwise the body is as read, open. A repeat of a triangle with area is such a drop, and the split step then stops before it splits: one flat can split two triangles, so an equal count does not show that nothing was lost. The count only keeps what `ReadSTEPAssembly` charged each product against the triangle budget. A sum of zero can come from a sheet lying on itself, or from shells of equal and opposite volume. Closed is a statement about edges, as for any reading: several shells, an inner shell, a self-intersection and a contact at a vertex are not looked for, and `SolidFromMesh` decides whether the mesh is a solid. The context's error is the only error this adds. A closed or refused reading, and an open one with no triangle of no area, are not touched. The case it mends is a face whose corner lies on a straight side: the face is cut in its own projection with rounded coordinates, so a triangle of no area in three dimensions can have one there, and `MeshReport` lets it join no edge. |

### 2. What the read does and does not claim

A solid read from a file that decad wrote reads as it was written: the analytic arm's plane faces and the faceted arm's
triangles each give their polygon, so a block, a prism, a cavity, and a cone's tessellation round-trip to their own
volumes. A curved wall reads as the polygon its arcs are cut into, inscribed in the circle: a rod's volume is the
inscribed prism's, which the tests compute from the chord rule (I10) and compare to 1e-6, and it is a little under the
round part's. A sphere or torus face reads as a grid whose vertices lie on its surface (I19), so a ball's, a ring's or a
filleted block's volume approaches the round part's as the chord shrinks. The mesh is the file's polygons and nothing else:
its volume is exact over those triangles (`MeshBody`'s own reading), not a claim about the part the file's author meant.

### 3. Not covered

- Spherical faces other than a cap with one circular bound (I15), a star-shaped one-bound patch or a whole sphere with a
  vertex loop (I18); toroidal faces other than I17's ring, band, patch, horn patch and pipe bend; free-form faces; a cone at its
  apex; cylinder and cone walls with holes or oblique boundaries; and ellipses and splines as edges.
- IGES, nested STEP assemblies (STEP assembly import §6), layers, PMI and units other than length. `ReadSTEP` refuses assemblies (I14); `ReadSTEPAssembly` reads product structure, placements and colours.
- Turning the mesh into a `Body`, which no feature or Boolean takes.
- A face whose cutting dropped its last triangle (I6: three points on one line in the projection) leaves no flat
  triangle to start from, so I21 does not close it and the body stays open.
- An open body that holds flat triangles pays for I21's split each time it is read, also when it stays open.

### 4. Received faces and edges

`bodywire.ReadSTEP` and `bodywire.Read` keep a received body's STEP faces and edges as handles
(`agent-docs/body-wire-design.md` "Received topology and readings"). `internal/stepbrep` walks them (`ReadTopology`),
classifies each face (`Classify`) and measures faces and edges in closed form (`FaceArea`, `EdgeLength`). This section
owns the walk's refusals, the classification and the definitions every reading measures.

| Decision | Rule |
|---|---|
| T1 | `ReadTopology` walks the items, shells and faces in the order `ReadWithLimits` reads them (I2): items by entity number, each shell's faces in list order. Edges are numbered by first use in that walk. An edge both of whose uses lie in one face is a seam. |
| T2 | The walk refuses before any sampling: an assembly (I14) and a face on a surface or an edge on a curve the reader does not read (I4) are `ErrUnsupported`; an unresolved reference or an entity of the wrong type down to every point, vertex and placement a face names is `ErrMalformedMesh`; no solid or surface model (I2) is `ErrMalformedMesh`; more faces than the 5,000,000 triangle ceiling is `ErrMeshTooLarge`. Loop shapes are T3's. |
| T3 | `Classify` decides a face's shape from its vertex points and curve entities only, never from chord samples. A plane's outer bound is its `FACE_OUTER_BOUND`, else the one proven to have the largest area under D3 (I3). A cylinder or cone face is a **band** (two bounds, each of `CIRCLE` edges whose relative sweeps sum to ±2π about the surface axis) or a **ladder** (one bound of exactly two `CIRCLE` arcs at different heights and `LINE` edges). A cone face with a `HYPERBOLA` edge is a **cut cone**: two bounds that each go once round the axis, or one that goes round it no time, all of `CIRCLE` and `HYPERBOLA` edges. A sphere face is **whole** (one `VERTEX_LOOP`), a **patch** (I18's great-circle rule from edge vertices and `CIRCLE` entities), or a **cap**: one `EDGE_LOOP` of `CIRCLE` edges naming one circle (centres within `1e-7·max(1, R)`, equal radii), whose axis â is that circle's unit axis signed so the loop's summed walk sweep about it is +2π, then negated where the face's `same_sense` is `.F.`. A cap refused as written is tried again without its seam (I15). A torus face is a ring, band, patch, horn patch or pipe bend with I17's edge roles. Any other face is `ErrUnsupported`, including a cap bounded by lines or a `POLY_LOOP` and a ladder whose arc at one height is split into several edges. |
| T4 | Angles are relative, never absolute. The counter-clockwise sweep about unit axis â from direction u to direction v is `Δ = π + atan2(y, x)` with `y = −(u×v)·â` and `x = −(u·v)`, which puts atan2's cut where u and v point the same way. It is evaluated with interval atan2 at the corners of the (y, x) box after refusing, with `ErrUnsupported`, a box that meets the cut ray `{y = 0, x ≤ 0}`. A full-turn `CIRCLE` edge (I10's coincidence rule) contributes ±2π directly. In a sum, each edge's sweep is counted with the sign of its circle's axis against the sum's axis; an axis square to it is `ErrUnsupported`. |
| T5 | Every coordinate, direction and radius is the exact rational its text parses to, times the file's unit as an exact rational (an inch is 127/5 mm). Square roots, π and trigonometry are enclosed in rational intervals, so a reading's only bound is that rounding. |

The readings measure these definitions. Where a vertex is not exactly on its edge's circle, a straight connector joins
them; it has zero length for consistent data.

- **D1.** A `LINE` edge is the segment between its two vertex points.
- **D2.** A `CIRCLE` edge from vertex p to vertex q is the connector from p to `c(p) = o + r·unit(proj(p − o))` (o, r,
  â from the `CIRCLE`; a vertex on the axis is `ErrUnsupported`), the arc from c(p) sweeping Δ, and the connector from
  the arc's end to q. A full turn sweeps ±2π and ends at c(p); otherwise Δ is the relative sweep from c(p) to c(q),
  counter-clockwise for `same_sense` `.T.` and clockwise for `.F.`.
- **D3.** A planar face is the region of its `PLANE` bounded by the projections of its loops (D1, D2 edges, `POLY_LOOP`
  points).
- **D4.** A cylinder or cone face is the frustum sector between its two `CIRCLE` arcs' circles (radii from the
  `CIRCLE`s, heights their centres along the surface axis) over the first arc's sweep in walk order (a band's is 2π).
  The area is read from the edges; the surface's own radius and semi-angle do not enter it. A ladder whose second arc's
  sweep differs from the first's by more than 1e-9 rad is `ErrUnsupported`. A cone wall of one arc and two lines that
  meet on the axis ends in its tip, and is the cone itself, so its stated radius and semi-angle are its area's.
- **D9.** A `HYPERBOLA` edge (placement o, x̂, ŷ, ẑ, semi-axes a and b) from vertex p to vertex q is the connector from p to c(p), the
  branch `o + a·cosh t·x̂ + b·sinh t·ŷ` from c(p) to c(q), and the connector to q, where c(v) is the branch's point at the
  height (v − o)·ŷ. An edge that runs against its `same_sense` is `ErrMalformed`. A cut cone is the part of the cone over what
  its bounds enclose seen along the axis, where a hyperbola is its chord.
- **D5.** A whole sphere is the sphere of the `SPHERICAL_SURFACE`'s radius R and centre c.
- **D6.** A sphere cap is the set of sphere points n with `(n − c)·â ≥ (o − c)·â`, o and â from T3's circle.
- **D7.** A sphere patch is the spherical polygon whose vertices are the directions of its edge vertices from c in
  walk order, its sides the great-circle arcs between them.
- **D8.** A torus face is a (u, v) rectangle of its `TOROIDAL_SURFACE`. Δu is the first parallel run's summed walk
  sweep about the torus axis; Δv is the sweep of the meridian walked next, re-expressed about the tube's tangent
  direction; the rectangle's height ends are that meridian's vertex points.

**Edges lie on the surface.** Every edge of a cylinder, cone, sphere or torus face must lie on the surface the face
states, as a whole: a circle all the way round, a line's segment all along (no segment lies on a torus), and the points
of a `POLY_LOOP` or `VERTEX_LOOP` with it; the edge's vertices must lie on the `LINE`, `CIRCLE` or `HYPERBOLA` it names. A hyperbola is read on a cone alone, and must be the one where the plane of its placement meets that cone. The tolerance
is 1e-6 mm and the rounding of the coordinates of the point checked. A reference point a file places far from the edge,
along a line or an axis, never widens it: a distance that cannot be computed that closely from it is refused. A circle on a torus must be a parallel or a meridian of it. A cone's semi-angle is in the plane
angle unit that the file's representation contexts assign (a radian or a degree). A face that fails, or a cone face in a
file whose contexts assign no such unit or two of them, is `ErrUnsupported`. The area reader and the mesh reader both
apply this rule, after their own checks accept the face.

| Reading | Closed form |
|---|---|
| Plane (D3) | `a_L = n̂·V_L` per loop, `n̂` the unit `PLANE` axis, `V_L = ½ Σ w(e)` over its oriented edges: `w(line p→q) = p×q`; `w(arc p→q) = p×c(p) + o×(e − c(p)) + r²Δâ + e×q`, e the arc's end; a reversed edge gives `−w`; `POLY_LOOP` sides are lines. `A = |a_outer| − Σ |a_hole|`. An enclosure at or below zero is `ErrMalformedMesh`; one straddling zero is `ErrUnsupported`. |
| Cylinder or cone (D4) | `A = |Δ₀|·(r₀ + r₁)/2·√((r₁ − r₀)² + (z₁ − z₀)²)`, a cylinder's r₀ = r₁; a band's Δ₀ is 2π. A band bound whose edges name different circles (centres or radii more than `1e-7·max(1, r)` apart) is `ErrUnsupported`. |
| Cut cone (D9) | `A = ||â·V₀| − |â·V₁||·√(1 + (a/b)²)`: the bounds' areas along the cone's axis (D3's `V_L`), over the sine of the half angle whose cotangent is `a/b`. |
| Whole sphere (D5) | `A = 4πR²` |
| Sphere cap (D6) | `A = 2πR·(R − h)`, `h = (o − c)·â`. A height enclosure proven at or beyond R in magnitude is `ErrMalformedMesh` (the circle misses the sphere); one that reaches R is `ErrUnsupported`. |
| Sphere patch (D7) | `Ω = Σ_k 2·atan2(P̂·(b̂_k×b̂_{k+1}), 1 + P̂·b̂_k + b̂_k·b̂_{k+1} + b̂_{k+1}·P̂)`, `b̂_k` the unit directions from c to the edges' walk-start vertices, `P̂` their normalised sum (I18), take its magnitude. If the walk selects the opposite pole, use `4π − |Ω|`; otherwise use `|Ω|`. Multiply by `R²`. A term whose (y, x) box meets atan2's cut, or an Ω that cannot be told from zero, is `ErrUnsupported`. |
| Torus ring (D8) | `A = 4π²Rr` |
| Torus band, patch, horn (D8) | `A = r·|Δu|·|R·Δv + (h₁ − h₀)|`: Δu the first parallel run's summed walk sweep about the torus axis, Δv the walk sweep of the meridian walked next counted about `t̂ = ρ̂ × ẑ` (ρ̂ the radial direction of its circle's centre), so a positive Δv turns ρ̂ toward ẑ, and h₀, h₁ that meridian's walk-start and walk-end vertex heights along ẑ. A patch or horn whose other meridian's sweep differs from the first's by more than 1e-9 rad is `ErrUnsupported`. A concave fillet band, v ∈ [π/2, π], reads `r·|Δu|·(R·π/2 − r)` in either walk direction. |
| `LINE` (D1) | `|q − p|` |
| `CIRCLE` (D2) | `|p − c(p)| + r·|Δ| + |e − q|` |
| `HYPERBOLA` (D9) | `|p − c(p)| + ∫√(1 + (a/b)²y²/(b² + y²)) dy + |e − q|` (`internal/conesection/arclen/`); its `w` in D3 is `p×c(p) + o×(e − c(p)) + ab·Δt·ẑ + e×q`, `Δt` the difference of `asinh(y/b)` |

## STEP assembly import

`bodywire.ReadSTEPAssembly` reads this same product structure into received bodies with
product-scoped face and edge identity; `agent-docs/body-wire-design.md` defines its
receiver limits, identity and tessellation behavior.

`ReadSTEPAssembly` reads the single-level AP214 product structure of a STEP file: the assembly's name, one product per
distinct part with its mesh and colour, and one placed occurrence per usage. It reads every file `export.STEPItems`
writes (`agent-docs/step-export-design.md` §10) whose parts `ReadSTEP` reads alone. `internal/stepasm` walks the
product structure into plain data and reads no B-rep; `internal/stepbrep.ReadItems` reads each distinct product's
solids once, as the STEP import part reads a file's solids. The root keeps the public types and a thin adapter
(`step_assembly.go`).

### 1. Contract

```go
func ReadSTEPAssembly(ctx context.Context, r io.Reader, opts ...MeshImportOption) (*STEPAssembly, error)

type STEPAssembly struct {
	Name        string           // root product's name; "" for a file with no assembly structure (SA0)
	Products    []*STEPProduct   // distinct products, in order of first occurrence
	Occurrences []STEPOccurrence // one per NEXT_ASSEMBLY_USAGE_OCCURRENCE, ascending entity number
}

type STEPProduct struct {
	Name  string
	Mesh  *MeshBody   // read as ReadSTEP reads a solid or surface model, at the call's chord
	Color *color.RGBA // nil when the file states no colour this reader reads (SA13); A is always 255
}

type STEPOccurrence struct {
	Name      string
	Product   *STEPProduct // shared by every occurrence of the same product definition
	Placement r3.Transform // maps Product.Mesh coordinates to assembly coordinates; always proper and valid
}
```

| Decision | Rule |
|---|---|
| RA1 | A nil `ctx` or `r` is `ErrDegenerate`. The options are folded (STEP import I16, I20) before any byte is read. |
| RA2 | The byte limit, the context check and the parse are `ReadSTEP`'s (`readSTEPModel`). Then SA0 dispatches. |
| RA3 | With assembly structure, `stepasm.Read` walks it and `stepbrep.LengthScale` gives the scale. Each product in order: a context check, then `stepbrep.ReadItems` of its items with the triangles the earlier products left, and `NewMeshBody`. No budget left is `ErrMeshTooLarge`. |
| RA4 | The read is all-or-nothing: an error returns no partial `*STEPAssembly`. A product's B-rep error is wrapped with `STEP product %q` and its decoded name, keeping the class sentinel in the `%w` chain. `NewMeshBody` errors pass through. |
| RA5 | Error classes: `stepread.ErrMalformed`, `stepasm.ErrMalformed` and `stepbrep.ErrMalformed` are `ErrMalformedMesh`. `stepbrep.ErrTooLarge`, input past the byte limit and a spent triangle budget are `ErrMeshTooLarge`. `decaderr.ErrUnsupported` passes through as `ErrUnsupported`. A canceled context returns `ctx.Err()` unchanged. |

`internal/stepbrep` gains the read by item that `ReadSTEP` and `ReadSTEPAssembly` share:

| Decision | Rule |
|---|---|
| RI1 | `ReadItems(m, scale, items, limit, maxBytes, chord)` reads exactly the listed entities, in the given order. Each is a `MANIFOLD_SOLID_BREP`, `FACETED_BREP`, `BREP_WITH_VOIDS` or `SHELL_BASED_SURFACE_MODEL`, else `ErrMalformed`. Each call has a fresh weld index and edge cache. It runs no assembly check. Its argument checks are `ReadWithLimits`'s, and a scale that is not positive and finite is `ErrDegenerate`. |
| RI2 | `ReadWithLimits` runs, in order: the argument checks (`m == nil`, limits, chord), `LengthScale`, the assembly check (I14), the ascending IDs of every solid and surface model, the "no solid" check, then `ReadItems`. Its output is unchanged by the split. |
| RI3 | `LengthScale(m)` is I7's scale. `AssemblyEntity(m)` names I14's first assembly entity, or is empty. `DefaultChord` is I10's 0.01 mm. `ContextLengthScales(m)` gives one scale per entity with a `GLOBAL_UNIT_ASSIGNED_CONTEXT` part, in ascending ID order, by `LengthScale`'s preference restricted to that context's units: the first conversion-based length unit, else the first SI length unit. A context with no length unit wraps `decaderr.ErrUnsupported`, naming the context. A unit entity error passes through as `ErrMalformed`. |

### 2. Accepted structure

Every rule is reject-only: the reader never picks a default, swaps an order or chooses one of several candidates.
"U" is `ErrUnsupported` (wrapping `decaderr.ErrUnsupported`) and "M" is `ErrMalformed`. Reverse indexes are built in
one pass over the entities: PDS by `definition`, SDR by `definition`, CDSR by `represented_product_relation`,
`STYLED_ITEM` by `item`, and each representation's item set. No per-occurrence or per-product loop scans every entity.

| ID | Rule |
|---|---|
| SA0 | Root dispatch (in the root adapter, not `stepasm`). No NAUO and `stepbrep.AssemblyEntity` is empty → single product: `Mesh` = `ReadAtTolerance(model, l.Triangles, chord)` exactly as `ReadSTEP`, product `Name` = the decoded name of the only `PRODUCT` when the file has exactly one, else `""` (a decode error keeps its class: M → `ErrMalformedMesh`, U → `ErrUnsupported`), `Color` nil, one occurrence with the product's name and `r3.Identity()`, `STEPAssembly.Name` `""`. No NAUO but an `ITEM_DEFINED_TRANSFORMATION` or `REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION` → U. A NAUO as a member of a complex instance → U. |
| SA1 | Any entity (simple or complex member) named `PRODUCT_DEFINITION_USAGE`, `ASSEMBLY_COMPONENT_USAGE`, `QUANTIFIED_ASSEMBLY_COMPONENT_USAGE`, `PROMISSORY_USAGE_OCCURRENCE`, `SPECIFIED_HIGHER_USAGE_OCCURRENCE`, `MAKE_FROM_USAGE_OPTION`, `MAPPED_ITEM` or `REPRESENTATION_MAP` → U, naming it. |
| SA2 | NAUO has at least 5 params, else M. `name` (param 1) is a `String`, else M. `relating` (3) and `related` (4) are refs to defined entities, else M. Each must be a simple instance named exactly `PRODUCT_DEFINITION`. A simple `PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS`, or a complex instance with a `PRODUCT_DEFINITION` part, → U. Any other entity → M. `relating == related` → M. |
| SA3 | Single level. The set of relating definitions has exactly one member (the root). A related definition that is also relating, or more than one relating definition → U ("nested or several top-level assemblies"). This refuses cycles without walking them. |
| SA4 | Product chain for root and leaves: `PRODUCT_DEFINITION` param 2 → `PRODUCT_DEFINITION_FORMATION` or `PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE`, its param 2 → `PRODUCT`, its param 1 `String` → `DecodeString`. A missing or wrong-type ref or a non-string name → M. A `DecodeString` error passes its class through. |
| SA5 | Shape. Each definition (root and leaf) has exactly one `SHAPE_DEFINITION_REPRESENTATION` across the `PRODUCT_DEFINITION_SHAPE`s whose `definition` is it. 0 or more than 1 → U. The leaf representation is `ADVANCED_BREP_SHAPE_REPRESENTATION`, `MANIFOLD_SURFACE_SHAPE_REPRESENTATION` or `SHAPE_REPRESENTATION`. The root representation is `SHAPE_REPRESENTATION`. Any other → U, naming it. |
| SA6 | Items. ABSR items ⊆ {`MANIFOLD_SOLID_BREP`, `BREP_WITH_VOIDS`, `AXIS2_PLACEMENT_3D`}. MSSR items ⊆ {`SHELL_BASED_SURFACE_MODEL`, `AXIS2_PLACEMENT_3D`}. A plain leaf `SHAPE_REPRESENTATION` admits ABSR items and `FACETED_BREP`. Root items ⊆ {`AXIS2_PLACEMENT_3D`}. Other → U. A non-ref, dangling item or duplicate item in a representation → M. One solid listed by two leaf representations is allowed, and each product reads it. See **Plain leaf shapes** for geometry links and geometry-free leaves. |
| SA7 | Coverage. Every `MANIFOLD_SOLID_BREP`, `BREP_WITH_VOIDS`, `FACETED_BREP` and `SHELL_BASED_SURFACE_MODEL` in the file must be read by some leaf, else U ("#N is in no part; reading would drop it"). |
| SA8 | Occurrence shape. Each NAUO has exactly one PDS whose `definition` is the NAUO, and that PDS has exactly one `CONTEXT_DEPENDENT_SHAPE_REPRESENTATION` (param 1). 0 or more than 1 → U. The CDSR's param 0 is a complex instance whose parts are exactly {`REPRESENTATION_RELATIONSHIP`, `REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION`, `SHAPE_REPRESENTATION_RELATIONSHIP`} in any order, else U. |
| SA9 | Relationship. `REPRESENTATION_RELATIONSHIP` params (name, description, rep_1, rep_2): rep_1 is the related leaf's representation and rep_2 the root's. Exactly swapped → U ("reversed relationship"). Any other mismatch → M. `..._WITH_TRANSFORMATION` param 0 → `ITEM_DEFINED_TRANSFORMATION`, else U. IDT params (name, description, item_1, item_2): item_1 ∈ items(rep_1) and item_2 ∈ items(rep_2), else M. An item that is in its representation but is not an `AXIS2_PLACEMENT_3D` (e.g. item_1 names the solid) → U. |
| SA10 | Placement, using r3 for all vector math (CLAUDE.md "NEVER hand-roll coordinate math"). For an `AXIS2_PLACEMENT_3D`: `o` = location `CARTESIAN_POINT` × scale; a non-finite scaled coordinate → U. `axis` and `ref_direction` are both non-null (`$` → U) `DIRECTION`s with 3 finite numbers (else M). `z, ok := axis.Normalize()` and `d, ok := ref.Normalize()`; either not ok → M. `G, err := r3.NewFrame(o, z, d)`, whose filtered cross product is exactly zero for parallel directions (a plain `Cross` leaves rounding noise that would read as a direction): `ErrDegenerateFrame` (ref parallel to axis) → M, any other error → U. `F, err := r3.NewFrame(o, G.V(), G.N())`, `G.V()` being the ref projected off the axis, with the same errors. The frame normal is then along `z`. Known limit: r3 refuses only directions parallel to within about 2 ulp, so a ref stated as a scaled copy of the axis can, after normalising, rarely build a frame. `Placement = FromFrame(F1).Inverse()` then `.Then(FromFrame(F2))` (the pattern in the `r3.FromFrame` doc comment). Any r3 error there → U. |
| SA11 | Units. `ContextLengthScales(m)` must succeed (its U/M errors pass through), and all its values must be equal, else U. The scale is `stepbrep.LengthScale(m)`; the root adapter computes it and passes it to `ReadItems`. |
| SA12 | Names. `Structure.Name` = root product name, `Product.Name` = leaf product name, `Occurrence.Name` = NAUO `name`, each decoded (`stepread.DecodeString`). Empty and repeated names are accepted: the writer enforces non-empty, unique names, and the reader needs nothing from them. |
| SA13 | Colour, per product. Collect the `STYLED_ITEM`s (simple instances named exactly `STYLED_ITEM`) whose `item` is one of the product's solid/SBSM items. `Color` is set only when every such item has exactly one styled item and each styled item resolves through exactly one ref per step: `PRESENTATION_STYLE_ASSIGNMENT` → `SURFACE_STYLE_USAGE` with side `.BOTH.` → `SURFACE_SIDE_STYLE` → `SURFACE_STYLE_FILL_AREA` → `FILL_AREA_STYLE` → `FILL_AREA_STYLE_COLOUR` → `COLOUR_RGB`, and all of them give the same RGB. Otherwise `Color` is nil. The [0, 1] check applies only to a `COLOUR_RGB` reached through this chain: a channel there that is not a `Number` in [0, 1] → M. Other `COLOUR_RGB` entities in the file are not read. Channel = `uint8(math.Round(v*255))`. |
| SA14 | Order. Geometry-bearing occurrences are in ascending NAUO entity number. Products are in order of first occurrence. `Product.Items` are ascending. |

#### Plain leaf shapes

A plain leaf can list solids directly or supply the leaf's placement axes and
name its geometry in one simple `SHAPE_REPRESENTATION_RELATIONSHIP`. Read the
link from rep_1 (the leaf) to rep_2 (an ABSR with geometry). Apply the occurrence
placement to those solids using the axes of the leaf, so the linked geometry
is in the same leaf coordinate system. Multiple links, a complex or other
unread relationship, a reversed link, or direct and linked solids together
→ U. A missing or dangling target reference → M.

Exclude the relationships referenced by the assembly's actual occurrences
from geometry link lookup. Validate those relationships under SA8–SA10.
Check additional relationships at either endpoint before treating a leaf
as placement-only, even when another leaf already reads the solid.

Validate the occurrence placement even for a plain leaf that lists only axes
and has no geometry link, then omit that occurrence from the result. An empty
item list, an ABSR or MSSR without geometry, or an assembly with no
geometry-bearing product → U.

`stepread.DecodeString` resolves a name's Part 21 control directives: `\\`, `\X\HH`, and `\X2\` and `\X4\` runs closed
by `\X0\`. A page or alphabet directive (`\S\`, `\P?\`) wraps `decaderr.ErrUnsupported`. Any other sequence, a
lower-case or missing digit, an empty run, a surrogate or out-of-range code point, truncation and a result that is
not valid UTF-8 are `ErrMalformed`.

### 3. Refusals

| Input | Error |
|---|---|
| Nesting deeper than 256 (STEP import I1) | `ErrMalformedMesh` |
| `ORIENTED_CLOSED_SHELL` of an `ORIENTED_CLOSED_SHELL` (STEP import I5) | `ErrMalformedMesh` |
| Bad string escape | `ErrMalformedMesh` |
| `\S\`/`\P..\` directive in a name | `ErrUnsupported` |
| Placement entities without NAUO; NAUO in a complex instance (SA0) | `ErrUnsupported` |
| Other usage subtypes, `MAPPED_ITEM`, `REPRESENTATION_MAP` (SA1) | `ErrUnsupported` |
| NAUO with missing params, dangling refs or `relating == related` (SA2) | `ErrMalformedMesh` |
| Nested assembly, several roots, cycle (SA3) | `ErrUnsupported` |
| Broken product chain (SA4) | `ErrMalformedMesh` |
| Product with 0 or several shape representations, or an unread representation type (SA5) | `ErrUnsupported` |
| Unread representation item, product with no geometry (SA6) | `ErrUnsupported` |
| Item listed twice in one representation (SA6) | `ErrMalformedMesh` |
| IDT item that is not an `AXIS2_PLACEMENT_3D` (SA9) | `ErrUnsupported` |
| Unit context with no length unit (SA11) | `ErrUnsupported` |
| Face whose ring points cannot fit the remaining triangle budget (STEP import I9) | `ErrMeshTooLarge` |
| Solid in no product (SA7) | `ErrUnsupported` |
| Occurrence with 0 or several placements, other relationship shape (SA8) | `ErrUnsupported` |
| Reversed rep_1/rep_2, non-IDT transformation (SA9) | `ErrUnsupported` |
| IDT item not in its representation, rep mismatch (SA9) | `ErrMalformedMesh` |
| Null axis/ref direction, non-finite placement (SA10) | `ErrUnsupported` |
| Zero axis, ref parallel to axis (SA10) | `ErrMalformedMesh` |
| Representations in different length units (SA11) | `ErrUnsupported` |
| Colour channel outside [0, 1] (SA13) | `ErrMalformedMesh` |
| Any B-rep refusal of `ReadSTEP` inside a product | same class as `ReadSTEP`, wrapped with the product name |
| Total triangles over the limit; input over the byte limit | `ErrMeshTooLarge` |

### 4. Round trip

Precondition: `f := export.NewSTEPItemsFile(ctx, items, tol, header)` succeeds, and for each k,
`ReadSTEP(export.NewSTEPFile(body_k, f.Parts[k].Tolerance, h), opts...)` succeeds, with `body_k` the body of the
first item of product k. The triangle counts of those `ReadSTEP` meshes sum to at most the call's triangle limit,
because the budget is shared. Then `a, err := ReadSTEPAssembly(ctx, bytes(f.File), opts...)` returns `err == nil`
and:

| ID | Rule |
|---|---|
| RT1 | `a.Name == header.Name`. |
| RT2 | `len(a.Occurrences) == len(items)`, and `a.Occurrences[i].Name == items[i].Name` for every UTF-8 name the writer accepts. |
| RT3 | `a.Occurrences[i].Product == a.Occurrences[j].Product` ⇔ `items[i].Body == items[j].Body`. `len(a.Products) == len(f.Parts)`, and `a.Products[k].Name == f.Parts[k].Name`. |
| RT4 | Every basis component of `a.Occurrences[i].Placement.Basis()` is within 1e-14 of `items[i].Placement.Basis()`, and the translation is within `1e-12·max(1, \|t\|)` mm. |
| RT5 | `a.Products[k].Color` is nil ⇔ the first item's `Color` is nil. Otherwise R, G and B are equal and A = 255. |
| RT6 | `a.Products[k].Mesh` has `Vertices()` and `Triangles()` identical to the `ReadSTEP` result in the precondition: the builders are shared and the items are read in ascending ID order. |

When the per-product precondition fails, `ReadSTEPAssembly` returns the `ReadSTEP` error class of the first failing
product in `Products` order, wrapped with its name. When only the sum fails, it returns `ErrMeshTooLarge`.

### 5. Limits

- Bytes: `WithMaxMeshBytes` (default 512 MiB) applies before the parse, as for `ReadSTEP`.
- Triangles: `WithMaxMeshTriangles` (default 5,000,000) is one budget across all products. Each product is read
  once, however many occurrences it has. Sample counts and grids are checked before allocation (STEP import I16),
  and ring points are charged before allocation (STEP import I9).
- There is no separate occurrence limit: occurrence memory grows linearly with input bytes, which the byte limit
  bounds.
- Recursion: parsing is bounded at depth 256 (STEP import I1), `stepbrep` recursion at depth 2 (STEP import I5), and
  `stepasm` has no recursion (SA3 refuses nesting without walking it).
- Work: `stepasm` is linear in entities and parameters through the one-pass indexes, and `DecodeString` is linear.
- Planar faces: `internal/polytri` ear clipping is O(n²) for a convex ring and up to O(n³), with n a face's ring
  points. A cutting keeps each corner's turn and the corner that blocks its triangle (`polytri.earRing`), so one ear
  costs two new corners. The work limits still count every ear tip looked at and the ring places before its blocker.
  The ring point charge bounds n by the remaining triangle budget plus two, so `WithMaxMeshTriangles` bounds the cost,
  but at the default 5,000,000 one crafted face can still take hours. The joining and this first cutting check the
  context as they go (IGES import I9), with one counter for each face, so a face under 2²⁰ units is not checked
  inside.
- The second joining of a face (STEP import I6) takes the same ring limit and at most 2^27 units; the first
  cutting's work is no measure for it, since a join can fail before any. The context is checked at its start, in the
  check of the rings, before each hole's join and, while more work remains, after every 4096 units of its cutting.
  One hole's join and the comparison of its ring with the refused one are not checked inside. A refused face with
  holes can therefore take longer before its error than its first joins and cutting take.
- The second cutting of a refused face (STEP import I6) takes a joined ring of at most 2^12 places, and at most the
  lesser of twice the first cutting's work and 2^27 units, a unit being an ear tip looked at or a ring place read for
  it. Its check of the rings has no work limit of its own; only the ring limit bounds it. A longer ring keeps its
  refusal. On one processor of an amd64 machine the dearest large face took 45 ns a unit and 1.07 s to check 4096
  places, so the check and the limit together come to about 7.1 s; that is a rate times a limit, not a proven bound.
  At rings up to 4096 places the longest measured stretch between two context checks of a second cutting was 8.2 ms,
  and the peak memory of the measuring process at 4096 places was 15.8 MiB.
- Cancellation: the context is checked after reading, after parsing, before each product and at the end. The joining
  and first cutting of a large face check it as above. A second
  cutting also checks it at its start, in the check of the rings and, while more work remains, after every 4096 units.
  A cancel one of these checks sees returns the context's error unwrapped and without a product name, in place of the
  malformed error such a face would give. A cancel none of them sees is left to the reader's next check.

### 6. Not covered

- Nested (multi-level) assemblies, several top-level assemblies, `MAPPED_ITEM` placement and the other usage
  subtypes (SA1, SA3).
- Colours other than the decad chain (SA13), materials, layers and PMI.
- A per-product partial result: one failing product fails the read.

## IGES import

`ReadIGES` reads the planar-faced solids of an IGES 5.3 file into a `MeshBody`, as `ReadSTEP` does for STEP
(the STEP import part). The record parser is `internal/igesread/`, the B-rep reader
`internal/igesbrep/`, and the triangulation of a planar face with holes is `internal/polytri/`, shared with STEP.

### 1. Contract

```go
func ReadIGES(ctx context.Context, r io.Reader, opts ...MeshImportOption) (*MeshBody, error)
```

| Decision | Rule |
|---|---|
| I1 | The file is the fixed-format records of IGES 5.3: 80 columns, the section letter in column 73 (`S`, `G`, `D`, `P`, `T`), a short line padded, CRLF read as a line end. The Global section fixes the parameter and record delimiters (`1H,,1H;`, or any other pair, set off by the default comma or by the new delimiter), the model space scale (parameter 13) and the unit (parameters 14), whose flag gives the length of the unit in millimetres for inch, millimetre, foot, mile, metre, kilometre, mil, micron, centimetre and microinch. Any other flag, or a missing terminate record, is `ErrMalformedMesh`. |
| I2 | An entity is two directory records, the entity type and form number from them, and its parameter records, gathered by the directory sequence number in columns 65 to 72 and split at the delimiters with Hollerith strings (`nHtext`) taken whole and the Fortran `D` exponent read as `E`. A parameter list whose first number is not the directory's entity type is `ErrMalformedMesh`. |
| I3 | The solids are the manifold solid B-rep entities (186). Each names a shell (514), its orientation flag and any void shells; a shell lists faces (510), a face its plane (108 or 190) and its loops (508), a loop its edges as entries of an edge list (504) with a sense, and an edge list its straight lines (110) and the end vertices as entries of a vertex list (502). A file with no such entity is `ErrMalformedMesh`. |
| I4 | Only planes with straight edges are read. A face on any other surface, an edge that is another curve, a loop entry that is a vertex, a face whose first loop is not its outer boundary, an entity placed by a transformation matrix (directory field 7) and a model space scale other than 1 are `ErrUnsupported`, so a part is never read at a place or size the file did not state. Of several transformed entities the error names the one first in the directory. |
| I5 | A face is cut into triangles in the plane of its outer loop (the Newell normal of the loop as written), with the holes turned clockwise and the loops required to lie in that plane within a billionth of the model's size, by `polytri`. Vertices are welded by exact coordinate after scaling to millimetres. |
| I6 | A file need not agree with itself on which way a loop runs, so each shell's triangles are wound by crossing shared edges, every edge being used by exactly two triangles (otherwise `ErrMalformedMesh`, naming the first such edge in the order the solid's triangles use them), and the faces that cannot be wound consistently are not orientable (`ErrMalformedMesh`). A piece's signed volume then decides its sense: the first shell is wound outward from the material and a void's shell into its cavity. The number of closed pieces must equal the number of shells the solid names. |
| I7 | The reader claims no more than the file's faces: `SolidFromMesh` decides whether the mesh is a solid, and `RepairMesh` is the way to mend one that is not. The one mending the reader does is STEP import I21's split beside flat triangles, on the same terms. A mesh past the triangle limit is `ErrMeshTooLarge`. A face that is over the limit is refused before it is cut. A face that is cut gives at least `len − 3` triangles for its outer ring plus `len + 2` for each hole: every loop holds three points or more (repeated points included); `polytri` joins the rings into one of `n` places, a hole adding its points and the two places of its join, whichever outline place is chosen; every cutting attempt removes one place for each triangle until three are left and may drop only that last triangle. So once a ring's share is more than the limit leaves, the face's remaining loops are still read and checked, no ring is kept and the face is not cut. A face that is over the limit and also malformed in its cutting (a loop off the outer loop's plane, a boundary that cannot be cut) is therefore `ErrMeshTooLarge`, not `ErrMalformedMesh`, and a canceled context that only the cutting would have seen gives `ErrMeshTooLarge` too; errors met while reading the face and its loops come first. The STEP reader has no such early refusal. A loop is decoded once in a read, however often faces name it, so a face holds at most the limit plus three ring points, and the decoded loops together at most the file's loop entries. |
| I8 | The tests write IGES files record by record from the format's layout, so the reader is tested against the format and not against a writer built from it: a block, a block whose faces are written both ways round, a block in each of several units, a block with a cubic void, a frame whose top and bottom faces have a hole, and refusals for another surface, an arc edge, a scaled model space, a transformation pointer, malformed text, a file with no solid, nil arguments and a triangle limit. The parser's own tests cover the delimiters, the units, Hollerith strings and the D exponent. A winding that is not propagated fails them. |
| I9 | A read ends soon after its caller cancels. The record parser, the B-rep reader and `polytri` count their work in `internal/ctxpoll` and look at the context at the first batch that completes 2²⁰ units since the last look; the units past them are dropped. A unit is one byte in the parser; one entity, solid, shell, face, named loop, edge, ring point of one pass, triangle or triangle edge in the reader; and in `polytri` one ring point taken in, one place of a join (the ring so far and the hole it takes in), or one unit of the first cutting. A batch is not interrupted: one pass over the whole text or one record, the tally and joining of one entity's records, the count of the delimiters in one entity's text or in the global section, one parameter, one pass over a ring's points, the check of all rings' lengths before a face is cut, one join with its scans and copies, or one blocker scan with the cross products of the right-turning tips passed since the one before (at most one ring's). A ring with no ear is refused without adding the last of those, so that refusal can come without a look. The reader and the cutting of its faces count in one counter. The context's error comes back as it is, never wrapped as `ErrMalformedMesh`, and it takes the place of any error the rest of the read would have met. A read whose context stays live visits everything in the same order and gives the result and the error it would give without the checks. Not interrupted: the copy and split passes over the whole file, the joining of one entity's parameter records, the count of its delimiters, one parameter's scan, the two sorts of entities and holes, and the exact area test of a refused cutting. STEP reads share `polytri`'s checks, one counter for each face. A face of very many holes can take impractically long, and then ends only when the caller cancels. The records are counted before the file is split into lines, so a file past the record limit is refused without the lines' headers. Whether a canceled read gives its context's error or the refusal of a transformed entity or of an edge follows from the units counted before the refusal. |

### 2. Not covered

- Surfaces and curves with no B-rep (trimmed NURBS surfaces, entities 128, 144, 126), the surface-of-revolution and cylinder entities, arcs, and any curved edge.
- Transformation matrices (124), assemblies and subfigures, and the other entity types of the file, which are ignored.
- A file this reader has not met in practice: the tests are written from the specification, and a real exporter's file that departs from it is refused (`ErrMalformedMesh` or `ErrUnsupported`) and never repaired.
- IGES export is `export.IGES`.

## IGES export

`export.IGES` writes a body as the planar-faced manifold solid B-reps of an IGES 5.3 file, the form `ReadIGES` reads
(the IGES import part). It is the faceted arm of the STEP writer (`agent-docs/step-export-design.md`, Geometry contract and §9)
in IGES records: one planar face for each triangle of the body's verified tessellation.

### 1. Contract

```go
func IGES(ctx context.Context, w io.Writer, body *decad.Body, tol units.Value) error
```

| Decision | Rule |
|---|---|
| E1 | The body is a valid solid, and its tessellation at `tol` is boundary verified, with every edge used by two triangles with opposite senses and one connected facet set for each of the body's shells; the checks and the grouping of shells into lumps are STEP's (`checkMesh`, `meshSolids`), reworded for IGES. A nil context, writer or body is `ErrDegenerate`, an invalid solid `ErrNotSolid`, and a mesh the checks refuse `ErrUnsupported`. A failure writes nothing. |
| E2 | The file is the five sections of IGES 5.3 in records of 80 columns: a start record, the global section (the delimiters `,` and `;`, millimetres by unit flag 2, a model space scale of 1, a resolution of a micron, version 11), the directory entries of two records each, the parameter data of 64 columns with the entity's directory number in columns 65 to 72, and the terminate record that counts each section. A parameter is never split between two records. |
| E3 | A real is the shortest text that reads back as the same float, with a decimal point and an upper case `E` exponent, so a vertex reads back to the last digit. |
| E4 | The entities are one vertex list (502) of every vertex, one line (110) for each distinct edge and one edge list (504) of them, each from the lower vertex to the higher; for each triangle a plane surface (190, form 0, with its point (116) and normal direction (123); shared by triangles of one exact plane; IGES 5.3 does not allow a plane entity 108 under a face), a loop (508) of its three edges, each with the sense in which the triangle runs it, and a face (510) on the plane with that one outer loop; for each connected facet set a shell (514) of its faces; and for each lump a manifold solid B-rep (186) of its outer shell and its void shells. Every entity below the solids is marked physically dependent, and a direction also has entity use 02 (definition). |
| E5 | The triangles are the tessellation's own, wound outward from the material, so a face's loop agrees with the plane's normal for an outer shell and runs into the cavity for a void. `ReadIGES` winds each shell afresh from its edges and does not read the flags, so a reader that does gets the senses the body states. |
| E6 | The tests read each file back through `ReadIGES`, which was written against the format and not against this writer: a block (the same vertices to the last digit, the same triangle count, volume 1200 and the bounds), a cylinder (a closed mesh of the tessellation's volume), a cube with a cavity (a void shell, volume 7000), a body of two lumps (a solid for each, volume 2400); the records (80 columns, numbered sections in order, the terminate counts and 64 entities for a block); each face's surface (a 190 whose point and unit normal carry the face's vertices); and the refusals. Reversed edge senses, a rounded real and a dropped void each fail them. |

### 2. Not covered

- Analytic surfaces and curves: a cylinder is its facets, as in STEP's faceted arm, and no NURBS surface is written.
- Assemblies, colours, layers, names and the other entity types, and a transformation matrix.
- A reader other than `ReadIGES`: Open CASCADE reads the files of a block, a bored block and a ball as one valid solid each; no other CAD system has been tried.

## STL and OBJ export

`export.STL`, `export.OBJ`, `export.MeshSTL` and `export.MeshOBJ` write their lines through one block writer
(`export/block_writer.go`), which the glTF writer uses too.

| Rule | Behaviour |
|---|---|
| Blocks | The writer gets blocks of 32 KiB and one shorter last one, none where the file is an exact multiple. A line can be split across two. |
| One behaviour | Every destination is treated alike. A `bufio.Writer` of the caller's is written to and never flushed. |
| Write error | The first error is returned wrapped with the format's name, and the writer is not called again. The rows are still formatted, so a later context check can return the context's error first. |
| Short write | Fewer bytes taken without an error is `io.ErrShortWrite`. |
| Cancellation | STL checks the context at the start and before each triangle, OBJ also before each vertex. Once a check returns the context's error the writer is not called again, so it holds the whole blocks already sent. A cancellation after the last check is not seen. |
| STL refusal | A mesh with no normal for some triangle is refused with the writer untouched. |

## glTF export

`export.GLTF(ctx, w, body, tol, opts...)` writes one body's tessellation as a glTF 2.0 file. It takes the chord
tolerance and `decad.TessellateOption` values of STL, OBJ and 3MF, and defaults to `VerifyNone`. A successful
`Body.Tessellate` result supplies every vertex and triangle. The writer changes no index or winding.

### File

| Decision | Rule |
|---|---|
| F1 | The file is one JSON document ending in a newline. Its fields follow the order of the Go structs in `export/gltf.go`, so equal body, tolerance and options give equal bytes. |
| F2 | `asset` is version `2.0` with generator `decad`. One scene holds one node, which names one mesh with one triangle primitive (`mode` 4). |
| F3 | The primitive has a `POSITION` attribute and 32-bit indices. It has no normals, tangents, colours, materials or textures, so a viewer shades flat from the winding. |
| F4 | One buffer holds the positions, then the indices. It is embedded as a `data:application/octet-stream;base64,` URI, so the file stands alone. |
| F5 | The two buffer views and accessors use the targets and component types glTF names: `ARRAY_BUFFER` and `FLOAT` for `VEC3` positions, `ELEMENT_ARRAY_BUFFER` and `UNSIGNED_INT` for `SCALAR` indices. The position accessor carries `min` and `max`, which glTF requires. |
| F6 | Positions are in metres, as glTF requires. Each millimetre coordinate is multiplied by `0.001` and stored as a 32-bit float, so a stored coordinate differs from the mesh by the float32 rounding of that product. Negative zero is stored as zero. |
| F7 | No axis is exchanged. decad's +Z stays +Z although glTF viewers conventionally draw +Y up. |
| F8 | Triangles keep the mesh's counter-clockwise winding seen from outside, which is glTF's front face. A sheet writes an open mesh. |

### Errors

- A nil context, writer or body is `ErrDegenerate`. A mesh with no vertex or triangle is `ErrDegenerate`.
- Tessellation errors, including a wrong unit kind for `tol` and cancellation, propagate unchanged.
- A failure in tessellation or encoding, and a cancellation that a check sees before writing, leave the writer
  untouched. A cancellation not seen before writing returns the context's error with the file whole. An I/O error,
  which wins over the context's error, may leave a partial file.
- The file reaches the writer through the block writer of STL and OBJ: the document around an empty data URI, with
  the buffer encoded into it, so neither the buffer nor its base64 text is held.

### Not covered

- Binary `.glb` containers and external `.bin` buffers.
- Normals, materials, colours and per-face groups.
- Scaling to other units or exchanging axes. Transform the body first.
- Reading glTF.

The [glTF 2.0 specification](https://registry.khronos.org/glTF/specs/2.0/glTF-2.0.html) defines the JSON schema, the
accessor and buffer view fields, and the metre unit.

## 3MF export

`export.ThreeMF(ctx, w, body, tol, opts...)` writes one body's tessellation as
a 3MF Core package. It accepts the same chord tolerance and
`decad.TessellateOption` values as STL and OBJ. It defaults to `VerifyNone`;
`WithVerification` can request the stronger tessellation audits. A successful
`Body.Tessellate` result supplies every vertex and triangle. The writer does
not change coordinates, indices, or winding.

### Package

- Write a ZIP archive with `[Content_Types].xml`, `_rels/.rels`, and
  `3D/3dmodel.model` in that order. Use Deflate, fixed metadata, and no
  timestamps from the clock. Equal body, tolerance, and options produce equal
  bytes.
- Map the model part to
  `application/vnd.ms-package.3dmanufacturing-3dmodel+xml`. The package root's
  StartPart relationship points to `/3D/3dmodel.model`.
- Write one `<model unit="millimeter">` in the 3MF Core namespace. Its
  `<resources>` holds one mesh `<object id="1">`; its `<build>` references that
  object with one `<item objectid="1"/>`.
- A `BodySolid` uses `type="model"`; a `BodySheet` uses `type="surface"`.
  The latter records a sheet without claiming enclosed material. The mesh's
  existing solid or sheet manifold audit is the admission gate.
- Write `Mesh.Vertices()` as zero-based `<vertex x y z>` entries and
  `Mesh.Triangles()` as `<triangle v1 v2 v3>` entries. Decimal coordinates use
  the shortest round-trip float form and normalize negative zero.

### Errors

- Reject nil context, writer, or body with `ErrDegenerate`. Propagate
  tessellation errors, including cancellation and invalid tolerance.
- Build the ZIP archive before writing to the caller's writer. A failure in
  tessellation, ZIP construction, or cancellation leaves it untouched. An I/O
  error while copying the completed archive may leave a partial file.

### Several bodies

`export.ThreeMFItems(ctx, w, items, tol, opts...)` writes several bodies as one package. It knows nothing of parts or
of any process; a caller that explodes an assembly passes each part's placement.

- An `export.ThreeMFItem` is a name, a body and an `r3.Transform`. Item `i` becomes object `i+1` and build item
  `i+1`, in input order, with the name as the object's `name` attribute, XML-escaped. An empty name writes none.
- Vertices are moved by the placement before they are written, not through the 3MF `transform` attribute, so every
  reader places them the same way. Triangles keep their indices and winding.
- A body named by several items is tessellated once, at the one tolerance and options.
- A placement that reflects or is not a valid transform, a nil body, an empty item list, a nil context or writer
  are `ErrDegenerate`; a reflection would turn the mesh inside out. Equal input writes equal bytes.
- `ThreeMF` and `ThreeMFItems` share the package writer, so the archive layout, determinism and the
  build-before-write rule above hold for both.

The [3MF Core specification](https://github.com/3MFConsortium/spec_core/blob/master/3MF%20Core%20Specification.md)
defines the ZIP package, StartPart relationship, mesh indices, object types,
and millimetre units.

## G-code perimeter export

`export.GCodePerimeters` writes the first stage of a slicer: the toolpath that prints a body's outline layer by layer,
with rectilinear infill when asked. It reads the same section outline as `export.DXFSection` (`agent-docs/section-outline-design.md`).

### 1. Contract

```go
func GCodePerimeters(ctx context.Context, w io.Writer, body *decad.Body, tol units.Value, spec GCodeSpec) error
```

| Decision | Rule |
|---|---|
| G1 | The file is millimetres, absolute positioning and absolute extrusion: `G21`, `G90`, `M82`, `G92 E0`, then each layer under a `; layer i z=` comment. |
| G2 | With `zmin` the lowest point of the body's box and `h` the layer height, there are `floor((zmax − zmin + s)/h)` layers, `s` the smaller of twice the box's `Bound` and `h/4`; layer `i` is traced along the section at `zmin + (i + 1/2)·h` and printed at `zmin + (i + 1)·h`. `zmin` and `zmax` are the box's ends. This is a capped round-up: where the box cannot tell whether a last layer is needed, the layer may be added, its nominal top up to `s` plus `Bound` above the true top, before coordinates round; a `Bound` above `h/8` can still lose a layer. A computed count below one, or above 100000, is `ErrDegenerate`; the added layer can take a count just under the limit past it. The part above the last whole layer is not printed. |
| G3 | The section is `Body.SectionOutline` at `tol`: every loop, an outer loop and a hole alike, is a travel move (`G0`) to its first point at the layer's height and then extruding moves (`G1`) along it and back to the start. The outline is the mesh's, so a curved wall is chords. |
| G4 | The extrusion of a move is its length times `LayerHeight·LineWidth` over the filament's cross-section `π(d/2)²`, accumulated into the absolute `E`. The feed rate, a velocity, is written in millimetres a minute on each extruding move. |
| G5 | A length of the spec is positive (`ErrDegenerate` for zero, `ErrNegativeMagnitude`, `ErrUnitKind`), as is the feed rate; a nil context, writer or body is `ErrDegenerate`. Every failure writes nothing. |
| G7 | With `InfillSpacing` set (a positive length, else `ErrDegenerate`, `ErrNegativeMagnitude` or `ErrUnitKind`; the zero value writes none) each layer follows its perimeters with rectilinear infill: lines parallel to X on even layers and to Y on odd ones, one every spacing across the outline's extent from half a spacing in. A line is cut at every crossing with a loop, an outer loop and a hole alike, by the even-odd rule, so it runs through material between crossings in pairs, and each piece is shortened by `LineWidth` at both ends so that it does not pile onto a perimeter; a piece no longer than that is dropped. Each piece is a `G0` to its first point and one `G1`, and alternate lines run opposite ways. |
| G9 | `SolidLayers` (a count, zero for none, negative is `ErrDegenerate`) fills the first and last that many layers solid: their infill is G7's with the lines `LineWidth` apart whatever `InfillSpacing` is, and it is written even when `InfillSpacing` is zero, so the solid layers can stand alone. The layers between keep G7's sparse infill. The count is of the print's layers and no skin is found from what lies above or below a layer. |
| G10 | `PerimeterInset` moves each perimeter loop half a `LineWidth` into the material (`insetLoops`): the outer loops inward and the loops of holes outward, so that the printed line's edge lies on the outline. A loop is wound with the material on its left, outer loops counter-clockwise and holes clockwise, by how many other loops enclose it. Each corner is the meeting of its two moved sides, and a corner whose sides turn back by more than 170 degrees is cut off at the inset from the corner instead. The infill's lines are unchanged: they end a full line width from the outline, which is the inset perimeter's edge. |
| G12 | `Retraction` (a positive length, zero for none) pulls the filament back before each travel that follows an extruding move and pushes it forward after: a `G1 E` to the extrusion so far less the retraction, the `G0`, and a `G1 E` back to the extrusion so far, at the feed rate. The first travel of the print has none, the retractions net to nothing so the final `E` is as without them, and a negative or wrongly typed length is `ErrNegativeMagnitude` or `ErrUnitKind`. |
| G13 | `NozzleTemperature` and `BedTemperature` (a `units.AffineValue`, converted to Celsius, above 0 and below 1000, else `ErrDegenerate`; the zero value leaves the heater alone) write, after the header, `M140` and `M104` to set the bed and nozzle and `M190` and `M109` to wait for them, and after the last layer `M104 S0` and `M140 S0`. `StartCode` follows the heating and `EndCode` precedes the heaters going off, each as given with its line breaks. Without them the file is as before. |
| G14 | The tests read each travel after the first of an infilled two layer print for its retraction and push forward at the stated length, and the same final `E` as without; and the order of the heating lines, the start and end code, the Fahrenheit conversion (410 degrees is 210 Celsius) and the refusals. A retraction of twice the length fails the first. |
| G15 | `FanSpeed` (a dimensionless fraction in (0, 1], else `ErrDegenerate`, `ErrUnitKind`; the zero value leaves the fan alone) writes `M106 S<round(255·speed)>` just before the `; layer` comment of layer `FanFromLayer` (from 0 to one less than the layers, else `ErrDegenerate`), and `M107` after the last layer, before the end code. The test reads a half speed from the third layer of a six layer print as `M106 S128` before `; layer 2`, one `M106` only, `M107` before the end code, and the refusals; a fan that starts at the first layer fails it. |
| G6 | The tests print a 20 x 10 x 6 mm block as twelve layers, require each layer top, each coordinate inside the block's outline, the feed rate and an `E` that never backs up, and read the final `E` against the 720 mm of line and the filament's area. A wrong filament area fails them. |
| G11 | The inset tests print the 20 x 10 block, whose perimeter reaches 0.2 and 19.8 mm in x and 0.2 and 9.8 mm in y and runs 58.4 mm a layer, and the 20 x 20 plate with its 6 x 6 hole, whose outer loop reaches 0.2 and 19.8 and whose hole loop 6.8 and 13.2, 104 mm a layer. A loop wound the wrong way, or an inset the wrong way, fails them. |
| G8 | The infill tests print the block with a 5 mm spacing (two lines of 19.2 mm on an even layer and four of 9.2 mm on an odd one, at the stated coordinates, 451.2 mm of infill in all) and a 20 x 20 plate with a 6 x 6 hole (the lines through the hole break into two pieces of 6.2 mm, 63.2 mm of infill a layer), read the final `E` against the lengths, and refuse a negative or wrongly typed spacing. An infill without the inset, or one that ignores the hole, or one that never turns, fails them. A 12 layer print with two solid layers at each end reads 25 and 50 lines on the solid even and odd layers and the sparse ones between, with the solid layers alone as well, and fails with solid layers ignored. |
| G16 | `Skirt` (0 to 20 loops, else `ErrDegenerate`) traces that many loops round the part in the first layer, before its perimeters, from the one nearest the part outward: the outer loops of the layer's outline (`outerLoops`, those no other loop encloses an odd number of times, so a hole gets none) moved out by `SkirtDistance + n·LineWidth` for loop `n` from zero, by `insetLoops` with a negative distance. `SkirtDistance` is a positive length that a skirt requires, and a distance without a skirt is `ErrDegenerate`; the zero `Skirt` writes nothing. The tests print the 20 x 10 block with two loops 3 mm out (the first reaching −3 to 23 in x and −3 to 13 in y, the second 0.4 mm farther, in layer 0 only, before the perimeter, adding 171.2 mm of line), a holed plate (a skirt round the plate and none round the hole), and the refusals. A loop step of twice the line width fails the first, and a skirt round the holes fails the second. |

### 2. Not covered

- Infill other than rectilinear lines, a skin found from what lies above or below a layer, support, acceleration and a bed levelling or purge sequence.
- A toolpath for a mill or a lathe, and a body whose section the outline refuses.
