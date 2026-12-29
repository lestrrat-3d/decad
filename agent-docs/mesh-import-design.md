# Mesh import design

`ReadSTL` and `ReadOBJ` read an STL or OBJ file into a `MeshBody`: triangles and nothing else. A `MeshBody` is not a
`Body`. It has no faces, edges or analytic surfaces, and no feature, Boolean or `Verify` takes it, and only the mesh
writers of §6 export it. It reads out what its triangles say, so a mesh from another tool can be checked (is it closed, how much does it hold, how large is it)
before a model is built around it. The separate type is `agent-docs/api-design.md` invariant 5.

## 1. Contract

```go
// package decad
func NewMeshBody(ctx context.Context, vertices []r3.Vec, triangles [][3]int) (*MeshBody, error)

func (m *MeshBody) Vertices() []r3.Vec
func (m *MeshBody) Triangles() [][3]int
func (m *MeshBody) Report() MeshReport
func (m *MeshBody) Bounds() Box
func (m *MeshBody) Area() (Measurement, error)
func (m *MeshBody) Volume() (Measurement, error)
func (m *MeshBody) MassProperties(ctx context.Context, density units.Value) (MassProperties, error) // §15
func (m *MeshBody) LocatePoint(ctx context.Context, p r3.Vec) (PointLocation, error)
func (m *MeshBody) DistanceToPoint(ctx context.Context, p r3.Vec) (Measurement, error)
func (m *MeshBody) ClosestPoint(ctx context.Context, p r3.Vec) (ClosestPoint, error)
func (m *MeshBody) Clearance(ctx context.Context, other *MeshBody) (MeshClearance, error) // §16
func (m *MeshBody) Section(ctx context.Context, plane r3.Frame) (MeshSection, error) // section-outline design §7

func ReadSTL(ctx context.Context, r io.Reader, opts ...MeshImportOption) (*MeshBody, error)
func ReadOBJ(ctx context.Context, r io.Reader, opts ...MeshImportOption) (*MeshBody, error)
func ReadThreeMF(ctx context.Context, r io.Reader, opts ...MeshImportOption) (*MeshBody, error)
func WithMaxMeshTriangles(n int) MeshImportOption
func WithMaxMeshBytes(n int64) MeshImportOption

var ErrMalformedMesh, ErrMeshTooLarge error
```

The readers live in the root package because a separate public package would need its own race shard
(`agent-docs/testing.md`, Shard manifests). The parsing is plain-data code in `internal/meshparse/`.

| Decision | Rule |
|---|---|
| M1 | A `MeshBody` holds the vertices and triangles it was built from and nothing derived from a tolerance. `NewMeshBody` copies both slices. A reader makes its slices for one body, so the body keeps a slice without spare capacity as it is and copies one with it (`meshbody.Fitted`). No body shares memory that a caller can reach. Coordinates are millimetres. |
| M2 | `NewMeshBody` repairs nothing and welds nothing. A nil context or a mesh with no triangle is `ErrDegenerate`. A vertex that is not finite or an index outside the vertices is `ErrUnsupported`. Both slices are copied before the context is first asked, so the body holds, bounds and reports the mesh as it was given, also when the context changes the caller's slices. |
| M3 | `MeshReport` counts vertices, triangles, zero-area triangles, boundary edges (used by one triangle), non-manifold edges (used by three or more), misoriented edges (used by two triangles in the same direction) and shells (groups of triangles joined across shared edges). `Closed` means every edge is used by exactly two triangles in opposite directions. `Inverted` means closed with a negative signed volume. A zero-area triangle joins no edge and no shell. |
| M4 | `Bounds` is the box of the vertices and is `Exact`. A vertex no triangle uses still counts. |
| M5 | `Area` is the sum of triangle areas. Each is half a square root of an exact rational, so the reading encloses the sum between a directed-rounded lower and upper sum and is `Approximate` unless every root is exact. |
| M6 | `Volume` is `ErrNotSolid` unless the mesh is `Closed` and not `Inverted`. It is the exact sum of signed tetrahedra about the origin, so it is `Exact` when that rational is a float and otherwise carries only the rounding of the nearest float. |
| M7 | `ReadSTL` reads a file as binary when its length is 84 bytes plus 50 per triangle its count names, and as ASCII when it starts with `solid`. Facet normals and attribute bytes are ignored. A binary coordinate is a 32-bit float taken exactly as a 64-bit one. |
| M8 | `ReadOBJ` reads `v` and `f` lines only. A face index is positive (from 1) or negative (back from the latest vertex), and any `/` part after the vertex is ignored. A face with more than three vertices is a fan from its first vertex. |
| M9 | `ReadSTL` and `ReadOBJ` weld vertices with identical coordinates, and only identical ones. A repeated corner joins the triangles that share it, and two corners that differ in any bit stay separate. A stored `-0` is `+0`. |
| M10 | Input past `WithMaxMeshTriangles` (default 5,000,000) or `WithMaxMeshBytes` (default 512 MiB) is `ErrMeshTooLarge`. Malformed input is `ErrMalformedMesh`. A non-positive limit and a nil context or reader are `ErrDegenerate`. |

The readers read their input whole, at most `WithMaxMeshBytes`. A `*bytes.Reader`, `*bytes.Buffer`,
`*strings.Reader` or regular `*os.File`, and a zip entry stored by Store or Deflate, state a size, and one buffer of
that size is read into (`internal/meshparse/read.go`). The size is only a hint: what is read, the errors and their
order are those of `io.ReadAll` over the limit. The size decides only the first buffer, which is at most 64 MiB;
everything after it is read as `io.ReadAll` reads it. A size whose buffer would pass 64 MiB is not used. Any other
reader is read by `io.ReadAll` itself and is never asked for a size, because its `Read` may depend on the buffer's
length. A zip entry of any other method is read by `io.ReadAll` itself for the same reason: a program may register
the method.

## 2. Why the reading is exact

Binary STL and OBJ coordinates are finite floats, so every vertex is an exact dyadic rational. The signed volume, the
edge counts and the zero-area test are computed over those rationals with no tolerance: a sliver triangle is
degenerate only when its area is exactly zero. A mesh that is closed in the file is closed here unless it holds
triangles of zero area, which join no edge (M3), and one with a one-ulp gap between two corners reports the gap as two
boundary edges, as M9 states.

## 3. Point queries

The mesh is its own boundary, so the three queries of `agent-docs/point-containment-design.md` run on it with a
mesh bound of zero and an occupied-volume bound of zero. No tolerance argument exists.

| Decision | Rule |
|---|---|
| Q1 | Each query is `ErrNotSolid` unless `Report().Closed`. A nil context or mesh is `ErrDegenerate` and a point that is not finite is `ErrNotFinite`. |
| Q2 | `LocatePoint` is the exact ray-crossing parity of the point over the triangles, and a point on a triangle is `PointOnBoundary`. It is never `PointUndecided` for a closed mesh. Where the mesh crosses itself the parity decides, so a region covered twice reads as outside. An inverted mesh encloses the same region as its flip. |
| Q3 | `DistanceToPoint` is zero for a point inside or on the mesh, and otherwise the exact distance to the nearest triangle, published as the nearest float with a bound that is the rounding of that float alone. |
| Q4 | `ClosestPoint` returns the point itself when it is inside or on the mesh, and otherwise the nearest point of the nearest triangle, rounded to floats. `OffSurface` is that rounding alone. |
| Q5 | `LocatePoint` lazily builds a parity cache on the immutable mesh body and reuses it for later queries. Concurrent calls share the cache safely. |

## 4. Verification

The tests take the output of the real writers, `export.STL` and `export.OBJ` for a block, through the real readers and
compare the volume, bounds and area against the block's. A cube checks the point queries at inside, outside,
face, edge, corner and one-ulp-off points, in both windings. A tetrahedron checks an inexact volume and its bound. Mutated
meshes check each report count: a dropped face, a flipped triangle, a third triangle on one edge, degenerate
triangles, two shells and an inverted mesh.

## 5. Not covered

- STEP and IGES import (`agent-docs/format-io-design.md`), and 3MF materials, colours, slices and beam lattices (T8).
- Turning a `MeshBody` into a `Body`, or taking one in a feature, a Boolean or `Verify`.
- Reduction that keeps the surface within a stated distance of the source, and remeshing.
- Repair beyond §7: self-intersections, edges three triangles use, bent holes closed to their true surface, and slivers.
- Writing a `MeshBody` as STEP or 3MF.
- Concave or non-planar OBJ faces, which a fan cuts wrongly.
- Units other than millimetres.

## 6. Export

`export.MeshSTL`, `MeshOBJ`, `MeshGLTF`, `MeshPNG` and `MeshDXF` write a `*decad.MeshBody` as the matching body writer does.

```go
func MeshSTL(ctx context.Context, w io.Writer, m *decad.MeshBody) error
func MeshOBJ(ctx context.Context, w io.Writer, m *decad.MeshBody) error
func MeshGLTF(ctx context.Context, w io.Writer, m *decad.MeshBody) error
func MeshPNG(ctx context.Context, w io.Writer, m *decad.MeshBody, view View) error
func MeshDXF(ctx context.Context, w io.Writer, m *decad.MeshBody, view DrawingView) error
```

| Decision | Rule |
|---|---|
| E1 | Each function and its body writer share one core over the vertices and triangles (`export/mesh_body.go`), so the layout, number format and determinism are the body writer's. |
| E2 | The mesh is written as it is. There is no tolerance, no tessellation and no proof, so a mesh read from an STL file and written back holds the same triangles. |
| E3 | A nil context, writer or mesh body is `ErrDegenerate`. A cancelled context writes nothing. |
| E4 | A zero-area triangle has no STL normal and is `ErrDegenerate` for `MeshSTL`. `MeshPNG` shows an open or inside-out mesh with its orange back faces, and `MeshDXF` draws its boundary edges. |
| E5 | STEP and 3MF are not offered: both need a sound solid, which an imported mesh is not. |

## 7. Repair

`RepairMesh` mends a `MeshBody` into a new one. The work is plain-data code in `internal/meshrepair/`.

```go
func RepairMesh(ctx context.Context, m *MeshBody, opts ...MeshRepairOption) (*MeshBody, MeshRepairReport, error)
func WithMeshWeld(distance units.Value) MeshRepairOption
func WithMeshOrient() MeshRepairOption
func WithMeshFillHoles() MeshRepairOption
func WithMeshSplitFlat() MeshRepairOption
```

| Decision | Rule |
|---|---|
| M1 | `m` is unchanged. The result is built with `NewMeshBody`, so its `Report` says what the repair achieved and whether the mesh closed. A repair never claims a mesh sound. |
| M2 | Triangles that name a vertex twice, have zero area or repeat an earlier triangle's vertex set are always dropped. Vertices no triangle uses are dropped with them. |
| M3 | The steps run in this order: weld, drop, split (§7.1, only with `WithMeshSplitFlat`), orient, fill. |
| M4 | `WithMeshWeld` merges each vertex into the first earlier vertex within the distance, found by a grid of that cell size. Zero merges only equal coordinates, found by a map from each position to its first vertex. The merge is greedy and by input order, so it is deterministic and not transitive. |
| M5 | `WithMeshOrient` flips triangles so that every edge two triangles share runs both ways, shell by shell over edges that exactly two triangles use, and flips a closed shell whose volume is negative. A shell holds the triangles joined by such edges, and an edge that three or more triangles use joins nothing. |
| M6 | `WithMeshFillHoles` closes each boundary loop in which every vertex has one way onward: one triangle for a loop of three, otherwise a fan from a new vertex at the loop's centroid. The fan is flat only when the loop is, so a bent loop closes to a surface that need not match the source. A boundary that branches stays open and counts once in `SkippedLoops`. |
| M7 | A weld distance that is negative is `ErrNegativeMagnitude`, not a length `ErrUnitKind`. An option given twice (`WithMeshSplitFlat` included), a nil option, a nil context and a nil mesh are `ErrDegenerate`, as is a result with no triangle. |
| M8 | The float arithmetic here decides only which triangles to flip and drop; with `WithMeshSplitFlat` the zero-area test is exact instead (§7.1). It claims nothing about the result: every reading of the new mesh body is exact over its own triangles, as §2 says. |

### 7.1 Splitting beside flat triangles

A triangle `a, c, b` with `c` on the segment `ab` has no area. A file can be closed by its indices only because such a
triangle stands between a real triangle over `ab` and real triangles over `ac` and `cb`. `MeshReport` lets a triangle
of no area join no edge (§1 M3), and dropping it leaves a gap. `WithMeshSplitFlat` splits the real triangle over `ab` at
`c` and then drops the flat one. It is off by default, and without it `RepairMesh` is as the rules above say: the same
result, report, errors and context checks. With it the input requirements are the same, but the result can differ where
nothing is split: the exact test can drop a triangle the float test keeps, and keep one the float test drops. A mesh
left with no triangle is `ErrDegenerate` (§7 M7), so a mesh that repairs without the option can be refused with it.

The STEP and IGES readers run this step alone on a reading that does not close and holds a triangle of no area
(`agent-docs/format-io-design.md`, STEP import I21), through `meshrepair.SplitFlatOnly`, which takes no option of
`RepairMesh` and, unlike it, splits nothing where a triangle with area would be dropped as a repeat. A change to which meshes the step closes changes what those readers return.

**Which triangles are flat.** The test is exact over the vertices' coordinates (`meshbody.IsDegenerate`), for every
triangle of the mesh after welding, in place of the float test of the drop step. A triangle that names a vertex twice
is dropped. A **line flat** has three distinct positions on one line. A triangle with two different vertices at one
position is flat but not a line flat, and is dropped; `WithMeshWeld(0)` joins the two vertices first.

**Patches.** Line flats that share an edge by vertex index are one patch, so a patch lies on one line. Its points are
its vertices in order along that line, and its pieces are the segments between consecutive points. A patch's boundary
edges are the edges of its flats that a real triangle also uses; a real edge is such an edge of at most one patch.

**Screen.** Before any cut, each patch counts the real triangles' uses of its boundary edges over each of its pieces,
by direction. A patch with two uses of one piece in one direction, or with two points at one position, is skipped.

**Rounds.** Every other patch starts as accepted. In a round, each real triangle of the input is cut at the points of
its edges that accepted patches hold, then every edge use of the cut mesh is counted by direction. A patch is skipped
if one of its pieces that a real triangle uses, or a new edge a cut drew in a triangle that patch cut, is not used
exactly once in each direction. All skips of a round take effect together, and the next round cuts the input's
triangles again. Rounds repeat until none is skipped. There are at most 16 rounds that skip a patch; if the 16th still
skips one, every patch is skipped. A chain of patches, each of which fits only while the one before it is accepted,
reaches that limit.

**One triangle beside several patches** is cut once, its edges taken in the order of their vertex index pairs and each
edge's points from its smaller index. The result depends only on the indices, the coordinates and which patches are
accepted, so no patch order changes it. Two patches that cut one triangle can draw an edge the mesh already uses, and
both are then skipped, though one alone might have fitted.

**Why this place in the order.** A weld makes shared indices and moves corners, so flats are found after it. Repeats of
a real triangle are dropped first, so each edge use is counted once; two flats with the same vertices are not repeats
here, since both belong to their patch. Orient and fill work on edges used twice, so the splits must be done: fill
would otherwise cap the gaps the flats leave. The counts read the winding the input has, so a neighbour wound the wrong
way leaves its patch skipped, also when `WithMeshOrient` then turns it.

**What it keeps.** No vertex is added or moved. A piece of a triangle with area has area. Across the split and the drop
of the flats, the signed volume of the triangles is equal as a rational number, and the area as a real number (`Area`
sums rounded roots, so its reading may differ in the last bits). Nothing is promised across weld, the drop of repeats,
orient or fill. A closed report does not say the mesh does not cross itself.

**Size and time.** A patch of `m` flats has at most `m + 1` pieces, each used at most twice after the screen, so cutting
beside it adds at most `2m` triangles in every round. With `T` triangles of which `F` are line flats, a round and the
result of the split and the drop hold at most `T + F`. A round is linear in that, and there are at most 17 rounds.
`RepairMesh` has no triangle limit; its memory and time are bounded by the mesh it is given. The step checks `ctx.Err`
every 4096 units of work, in every round, and returns the context's error as it is. A unit is one item a loop visits: a
vertex, triangle, flat, patch (skipped ones too), point, piece or drawn edge, a hop in joining flats into patches, a
split, or a piece passed in the search for the one that holds a side. The sorts, of one patch's vertices and points and
of one triangle's sides, and the removal of repeated vertices that follows the first of them, are the only work not
interrupted.

**Report.** `SplitPatches` counts the patches that cut a triangle, `SkippedPatches` the patches left unsplit by the
screen or a round, and `SplitTriangles` the triangles the splits added. A patch with no real triangle beside it is in
neither patch count. A call that reaches the round limit counts every patch with a real triangle beside it in
`SkippedPatches`, those that fitted too.
`DroppedTriangles` counts every flat removed, split or not. `MeshBody.Report` on the result says
whether the mesh closed.

## 8. 3MF

`ReadThreeMF` reads a 3MF Core package into a `MeshBody`. `internal/meshparse/threemf.go` unpacks and parses it.

| Decision | Rule |
|---|---|
| T1 | The model part is the target of the package's `.../3dmodel` relationship in `_rels/.rels`, or `3D/3dmodel.model` when there is none. A package that is not a zip, or has no model part, is `ErrMalformedMesh`. |
| T2 | Every `<item>` of the `<build>` is read, in order, and the meshes are welded together as the other readers weld. A build with no item or no triangle is `ErrMalformedMesh`. Items of type `support` and `solidsupport` are skipped; every other type is read. |
| T3 | An object holds a `<mesh>`, `<components>`, or both. A component places another object by `objectid` with its own optional `transform`. Components nest to 16 deep, and a deeper or looping set is `ErrMalformedMesh`. An object whose walk, within that depth, can add no vertex, meets no missing object, follows no path that names no one part (T10) and needs no part that is not yet read is not walked. The transform that places such an object is still composed, and one that is not finite is refused; the transforms inside it are not composed. Finding such objects checks the context after every 4096 components; nothing is kept of the objects open when it meets a part not yet read, so it takes their components again. |
| T4 | The model's `unit` scales every coordinate to millimetres: `micron`, `millimeter` (the default), `centimeter`, `meter`, `inch` and `foot`. Another unit is `ErrMalformedMesh`. |
| T5 | A `transform` is twelve numbers: the rows of a 3 x 3 matrix then the translation, for a point as a row vector. A component's transform is applied first, then each enclosing component's and then the item's. A transform that is not rigid is `ErrUnsupported`, because `r3.Transform` holds rotations, translations and reflections only. |
| T6 | A reflection reverses the winding of the triangles it moves, so a mirrored body stays outward. |
| T7 | A triangle index outside its object's vertices, a vertex that is not finite, a malformed transform and XML that does not parse are `ErrMalformedMesh`. Parts that together expand past the byte limit or hold more than the triangle limit, as well as input past either limit, are `ErrMeshTooLarge`. |
| T8 | Materials, colours, textures, slices and beam lattices are ignored. |
| T9 | The XML decoder reads the model part. Between two of its tokens, runs of plain `<vertex/>` and `<triangle/>` elements are matched in the bytes (`threemf_plain.go`): bare names, known attributes once each, decimal values. The matcher reports no error and stops before anything else, so the values read, the error texts with their lines, the limits and the places where the context is polled are the decoder's. The matcher never polls, so that nothing of a token is scanned or appended before the poll that precedes it: white space a poll precedes, and an element whose start or end a poll precedes, are left to the decoder. After four elements of one object that are not plain, with no element taken between them, it is not tried again for that object. |
| T10 | Object ids are unique within a part only. A `path` attribute of the production extension namespace, under any prefix, on a build item or a component of the model part names the part that holds the object; empty, or of another or no namespace, it is no path. Without one leading `/`, a path is the model part when it equals the name T1 found without regard to ASCII case and does not spell another entry exactly; else the entry of exactly that name; else the one entry equal without regard to case. No such entry, or two, is `ErrMalformedMesh`. Percent escapes are not decoded, and no relationship is required. A reference without a path stays in its own part. |
| T11 | The walk places all vertices of an object's mesh each time it places the object. It places at most 3 L + D of them over the build, where L is the triangle limit and D the vertices declared by the objects of the parts read so far, support and unplaced objects included; an instance must fit in the bound less the vertices placed, and a part read later lifts no earlier refusal; where 3 L + D does not fit an `int`, the bound is the largest `int`. An instance is checked before any of its vertices or triangles is placed, the triangle limit first, and one that does not fit is `ErrMeshTooLarge`. A build that places each object with an unused vertex at most once is never refused by this rule. The rule bounds vertex work, not peak memory: a file within both limits can still need more memory than the machine has. It does not bound components that place nothing. |
| T12 | The walk calls `ctx.Err` after every 4096 vertices it places, counted over the whole build, so many small instances add up, and returns that error. It can only give the context's error where a later check, "the build holds no triangle", or `NewMeshBody`'s refusal of a vertex that the placement's transform or the unit scale made non-finite (`ErrUnsupported`, met before its first check when the vertex is early) would have answered. A build that places fewer than 4096 vertices makes no such check. It does not cover unzipping, one growth of the welder's map or slice, the triangles of one instance, or components that place nothing. |
| T13 | A part other than the model part is read when the walk first follows a path to it, once. Its checks, in order: it is there (T10), at most 4096 such parts, the context, the byte limit over the model part and all parts read, the parse with its errors in document order (the triangle limit counting over all parts), its unit, which must be the model part's (`ErrUnsupported`), and that no component of it has a path, whatever the value (`ErrMalformedMesh`). Its `build` is read as XML only: nothing inside it is looked at, whatever an element is called. So no reference leaves such a part, and a chain across the boundary counts to the depth of 16 (T3). The walk enters a component in the order: context, composed transform, depth, part, id. A file in which no component or item names another part that is there makes the same checks as before these parts existed. Where one does, the finding of empty walks (T3) may start over at it and so check the context more often, also if the read ends before that part is opened. |

## 9. Reduction

`ReduceMesh` thins a `MeshBody` by vertex clustering into a new one. The work is plain-data code in `internal/meshreduce/`.

```go
func ReduceMesh(ctx context.Context, m *MeshBody, cell units.Value) (*MeshBody, MeshReduceReport, error)
```

| Decision | Rule |
|---|---|
| R1 | Space is cut into cubic cells of side `cell`, aligned to the origin. The vertices of a cell become one vertex at their mean, and each triangle is rebuilt over the replacements. A coordinate that is 2^63 cells or more from the origin has no integer index, and that axis is keyed on the coordinate itself (`internal/cellkey`). |
| R2 | A triangle whose corners share a cell, or that repeats another triangle's three cells in any order, is dropped. The first of a repeated set is kept. Vertices no kept triangle uses are dropped, and the rest are numbered in the order the kept triangles first use them. |
| R3 | `MaxVertexMove` is the greatest distance from an original vertex to its replacement. It bounds how far the vertices moved, never how far the surface moved: nothing here claims the result is close to the source, closed, manifold or free of self-intersection. `MeshBody.Report` on the result says what it is. |
| R4 | The mean lies inside its cell, so a convex corner is pulled in. A cell smaller than the vertex spacing changes nothing, and one larger than the mesh drops every triangle. |
| R5 | A cell that is not positive is `ErrDegenerate` for zero, `ErrNegativeMagnitude` for a negative and `ErrUnitKind` for a wrong kind. A reduction that leaves no triangle, a nil context and a nil mesh are `ErrDegenerate`. |

## 10. Scaling

`ScaleMesh` stretches a `MeshBody` along the world axes into a new one.

```go
func ScaleMesh(ctx context.Context, m *MeshBody, anchor r3.Vec, x, y, z units.Value) (*MeshBody, error)
```

| Decision | Rule |
|---|---|
| Z1 | Each vertex `p` moves to `anchor + (p − anchor)` with its components multiplied by `x`, `y` and `z`. The triangles keep their vertex indices, so the result has the source's triangle and vertex counts. |
| Z2 | The volume of a closed mesh is multiplied by `\|x·y·z\|`. Areas follow no one factor, and a uniform stretch keeps every angle while any other does not. |
| Z3 | A negative factor mirrors across the plane through the anchor square to its axis. When the product of the factors is negative the triangles' second and third corners are swapped, so a mesh wound outward stays wound outward. |
| Z4 | A factor must be dimensionless (`ErrUnitKind`), finite (`ErrNotFinite`) and not zero (`ErrDegenerate`), as must the anchor be finite. A nil context or mesh is `ErrDegenerate`, and the result is read by `NewMeshBody`, so overflowing vertices are `ErrNotFinite`. |
| Z5 | The solid kernel has no per-axis scale: `ScaledAt` is uniform and `Transform` is rigid. Only a mesh stretches. `ScaleBodyMesh(ctx, b, anchor, x, y, z, tol, opts...)` tessellates a solid body at chord tolerance `tol` and stretches that mesh as Z1 to Z4 say, returning a `MeshBody`: the stretched solid as a mesh, not a `Body`. A flat-faced body keeps its volume times `\|x·y·z\|` exactly, and a curved one to its tessellation's own error. |

## 11. Refinement

`RefineMesh` splits the long edges of a `MeshBody` into a new one. The work is plain-data code in `internal/meshrefine/`.

```go
func RefineMesh(ctx context.Context, m *MeshBody, maxEdge units.Value) (*MeshBody, error)
```

| Decision | Rule |
|---|---|
| N1 | In each round every edge longer than `maxEdge` is split at its midpoint, and the rounds repeat until no edge is longer. The midpoint of an edge is one vertex, shared by every triangle that uses the edge, so a closed mesh stays closed. |
| N2 | A triangle with one split edge becomes two triangles, with two split edges three, with three four. The quad left by two split edges is cut along its shorter diagonal. Every piece is wound as its triangle was, so the orientation readings of the mesh stand. |
| N3 | No vertex moves, and every new vertex lies on an edge of the mesh, so the refined mesh covers the same surface. Its area and volume are the mesh's, to the exactness of the arithmetic: midpoints of dyadic coordinates are dyadic, so a mesh of exact floats keeps its exact volume. |
| N4 | `maxEdge` is a positive length (`ErrDegenerate` for zero, `ErrNegativeMagnitude` for a negative, `ErrUnitKind` for a wrong kind). A nil context or mesh is `ErrDegenerate`. A refinement that passes five million triangles, or whose edges are still long after 40 rounds, is `ErrUnsupported`. A mesh with no long edge comes back as a copy. |
| N5 | A diagonal cut in a quad can be longer than `maxEdge` and is split in the next round, so the result has no edge longer than `maxEdge` whatever the diagonals. |
| N6 | `RefineMesh` takes the readings of `m` for the result, without reading the refined mesh, when all of these hold: `m` is closed, has one shell, more than two triangles and no degenerate one; every coordinate of `m` is a float32 value; one round cuts every triangle into four; every midpoint is exact; and the context carries no work budget. Otherwise the refined mesh is read as `NewMeshBody` reads it. |

N6 gives the readings a full read would give, bit for bit:

- Each of the four pieces has exactly one fourth of its parent's area normal and lies in its parent's plane, so the
  signed volumes of the pieces sum to the parent's.
- A float32 coordinate keeps every non-zero normal component between 2⁻²⁹⁸ and 2²⁶⁰, so the directed bounds of a
  normal's length scale by exactly one fourth with the normal. Both ends of the area enclosure are unchanged.
- Each original edge becomes two halves with its two uses and directions. Two triangles share an inner edge of the cut
  only if they have the same three corners, and in a closed mesh such a pair is a shell of its own, which the shell and
  triangle counts exclude. The result is therefore closed and has one shell and no degenerate triangle.
- Every midpoint lies between two vertices and no vertex is removed, so the box is unchanged.

## 12. Reduction within a distance

`ReduceMeshWithin(ctx, m, distance)` is `ReduceMesh` with the cell chosen for a stated surface distance, and it proves the distance.

| Decision | Rule |
|---|---|
| W1 | Clustering moves each vertex to its cell's mean, and the proof goes triangle by triangle. A point of an input triangle is a convex combination of its corners, and its image is the same combination of their replacements, so the two are at most the greatest corner move `M` apart. A kept triangle's images fill its replacement triangle. So every input point of a kept triangle is within `M` of the result. No single map on the input's points is needed: triangles that lie on one another may send a point to different images. |
| W2 | A triangle that collapsed to a segment or a point survives only as its image, which is covered when that segment is an edge of a kept triangle, or that point one of its corners. The reduction checks that for every collapsed triangle and records it as covered; an uncovered one leaves part of the input without a counterpart and the cell is not used. A triangle dropped as a repeat of another has the other's image and needs no check. |
| W3 | Every point of the result lies on a kept triangle and is the image of a point of its input triangle, so the distance holds in the other direction too, from the result to the input. Both directions give `SurfaceBound`: `M` raised by a relative `1e-12` and eight ulps of the largest coordinate, for the rounding of the distances it was measured with. |
| W4 | The cell is chosen by trying `0.9·distance/√3`, whose diagonal is `0.9·distance`, so that in exact arithmetic no vertex would move farther than that; in floats the measured greatest move, not the cell, decides whether a round is used. It then tries 24 coarser cells in steps of 1.25 and keeps the proven reduction with the fewest triangles. Clustering is not monotone in the cell, so a coarser distance can keep more triangles. A distance no cell proves, or one that leaves no triangle, is `ErrUnsupported`. |
| W5 | The bound says nothing of the result's topology: it may be open, non-manifold or self-intersecting even when the input is closed, as `ReduceMesh` says. A mesh that was a thin sheet can thicken or pinch within the bound. |
| W6 | The tests measure both directions by brute force from outside: the distance from a sample of each mesh (vertices, edge midpoints and triangle centroids) to the other's triangles stays within `SurfaceBound`, for a UV sphere and a finely cut block; a bound understated to `0.4·M` fails them. The internal test builds a collapsed piece no kept triangle covers and requires the refusal. |

## 13. Reduction by edge collapse

`CollapseMesh(ctx, m, triangles)` thins a closed mesh by merging edges until it has at most `triangles` triangles.

| Decision | Rule |
|---|---|
| C1 | The mesh must be closed, every directed edge occurring once and its reverse once; otherwise `ErrUnsupported`. A target under 4 is `ErrDegenerate`. |
| C2 | The shortest edge is merged first, at its midpoint, then the next, from a queue that drops an entry when either end has moved or gone since it was queued. Ties go to the lower vertex indices, so the result is deterministic. |
| C3 | An edge is merged only when the vertices its ends share are exactly the two opposite it, and those two do not form a triangle with each end (the link condition). Where both those triangles are present, they and the two beside the edge close a tetrahedron, so a tetrahedron is never merged. So no vertex pinches and no triangle doubles and the surface stays a closed manifold. |
| C4 | A merge is refused when a triangle around the edge would turn so that the cosine of its normals falls to 0.2 or below, about 78 degrees, so a collapse never folds a neighbour over. |
| C5 | At least four triangles remain. Each merge removes two, so the result has `triangles` or one fewer, or more when no remaining edge passes C3 and C4. By C3 a mesh of several parts keeps at least four triangles in each closed part that has no two triangles back to back, and a `triangles` below that is not reached; it is no error, and the report counts the merges made. |
| C6 | The report's `MergedVertices` counts the merges, `DroppedTriangles` is twice that and `MaxVertexMove` is the greatest distance from an input vertex to the vertex its merges ended it at. `SurfaceBound` is the zero Value: no distance to the input surface is proven, and the result can pass through itself where a coarse mesh pinches a thin feature. |
| C7 | The tests thin a sphere to three targets and read the closed manifold, the volume loss and the vertices staying within the sphere, read a mesh already coarse enough unchanged, thin bipyramids (a regular octahedron, a tall and a flat one and two stars with concave corners) to every target and require a closed, consistently wound, positively enclosing result, and check the refusals. Dropping the link condition fails the bipyramids, and loosening C4 to any turn short of a reversal fails them too. |

## 14. Remeshing to even triangles

`RemeshMesh(ctx, m, edge)` rebuilds a closed mesh from near-equilateral triangles of about `edge`.

| Decision | Rule |
|---|---|
| R1 | The mesh must be closed, consistently wound and manifold (C1), otherwise `ErrUnsupported`; `edge` is a positive length, and an `edge` that would make over a million triangles from the mesh's area is `ErrUnsupported`. |
| R2 | The algorithm is Botsch and Kobbelt's incremental isotropic remeshing, eight passes of: split the edges over 4/3 of `edge` at their midpoints, merge the edges under 4/5 of it unless the midpoint would sit over 4/3 of `edge` from a neighbour, flip an edge when that lowers the sum of the squares of the four vertices' distance from six neighbours, and move each vertex half way to its neighbours' centroid within the plane of its area-weighted normal. |
| R3 | A merge keeps C3 and C4. A flip needs the two opposite vertices not already joined and neither new triangle to turn past C4's cosine from the one it replaces. A smoothing move needs every triangle around the vertex to keep C4. So the result stays closed, manifold and wound as it was. |
| R4 | The vertices are not projected back onto the input, so a convex surface shrinks a little and a vertex can leave the input surface by a hair on either side; no distance to the input is proven, and a feature thinner than `edge` can pinch. The same input gives the same result: each pass takes edges in ascending vertex numbers and a vertex's triangles in ascending triangle number. Other architectures may differ in the last bits. |
| R5 | The tests remesh the sphere of the reduction tests (2,208 triangles of uneven shape) at 2 mm and require a closed manifold, a mean edge within a quarter of 2 mm, the spread of edge lengths under a quarter of the mean and under half the input's, over 60 per cent of vertices with six neighbours, a mean square valence distance under 0.3, the volume within 6 per cent and no vertex more than 0.05 mm outside the sphere; coarsen at 6 mm and refine at 0.8 mm; flip edges on a 24-sided bipyramid to a greatest valence of 9; and check the refusals. Dropping the smoothing, the splits, the merges or the flips fails a test each (the flips by the valence distance, 0.17 with them against 0.55 without). |

## 15. Mass properties

`MassProperties(ctx, density)` reads the uniform-density mass, centre and centroidal inertia of the region a closed mesh
encloses. The root adapter `mesh_body_mass.go` gates and caches; `internal/massmoment` integrates and publishes.

| Decision | Rule |
|---|---|
| P1 | The readings are the moments of the triangles' winding field: the exact sums of signed tetrahedra about the bounds centre (`massmoment.HeldMeshIntervals` with a zero occupied-volume difference), shifted to the centre of mass by the parallel-axis theorem. They equal the enclosed region's moments when the mesh does not cross itself. Where it does, a region covered twice counts twice, as `Volume` (M6) counts it, while the point queries (Q2) read it by parity. No crossing audit runs: `SolidFromMesh`'s audit stops at 500,000 triangles. |
| P2 | Each reading is an exact rational rounded once to a float. Its bound is that rounding alone, and it is `Exact` when the rational is a float. A tensor whose published bounds do not prove it positive definite is `ErrUnsupported`. The proof is Sylvester's criterion in exact rationals on the published tensor less its Frobenius error norm times the identity, so it does not depend on how the solid is turned (a diagonal-dominance test refused a turned cylinder of 12 mm by 30 mm at a chord of 0.06 mm or coarser). |
| P3 | A nil context or mesh is `ErrDegenerate` and a canceled context returns its error. The density passes `massmoment.CheckDensity`, the check `Body.MassProperties` runs: a value of another kind is `ErrUnitKind`, a nonfinite one `ErrNotFinite`, a negative one `ErrNegativeMagnitude` and zero `ErrDegenerate`. A mesh that is not `Closed`, is `Inverted` or has an exact signed volume of zero or less is `ErrNotSolid`. |
| P4 | The density-free moment intervals are cached on the immutable mesh body after the first success, under a mutex, and every call scales them by its density. A failed integration, a canceled one included, is never cached. Concurrent calls are safe and agree. |
| P5 | The tests compare closed forms computed in `big.Rat` from the float vertices and the float density (1 g/cm³ is the float 1e-6 kg/mm³): a unit cube and the same cube moved by (1e6, −1e6, 3e5), a tetrahedron by the standard moment formula, two cubes 3 mm apart by the parallel-axis theorem and a cube with an inward-wound cubic cavity. Each value lies within its bound of the oracle and each bound is at most 4 ulp. A block through `export.STL` and `ReadSTL` agrees with `Body.MassProperties` within both bounds. The tests also cover the refusals, 8 concurrent calls and a canceled first call. Dropping the parallel-axis shift fails the tetrahedron. A cylinder of radius 6 mm and height 30 mm, turned 35 degrees about (1, 2, 3) and tessellated at chords from 2 mm to 0.03 mm, reads a volume within the faceting error of pi r² h and a centre on the turned axis, and `MeshReadingsPositive` is tested on tensors that are positive definite without being diagonally dominant. |

## 16. Clearance

Boundary distance for open or closed meshes with displacement bounds is specified in `agent-docs/mesh-surface-design.md`.

`Clearance(ctx, other)` measures the least distance between the regions two closed meshes enclose. The root adapter
`mesh_clearance.go` gates; `internal/pointquery` (`MeshClearance`, `tri_distance.go`) computes, and
`internal/meshbody` (`ShellRepresentatives`) lists one vertex per shell.

| Decision | Rule |
|---|---|
| K1 | Each region is the ray-parity region of Q2, so an inverted mesh is accepted and a region covered twice reads as outside. Both meshes must be `Closed`, otherwise `ErrNotSolid`. A nil context, receiver or `other` is `ErrDegenerate`, and a canceled context returns its error. `m.Clearance(ctx, m)` is zero. Zero-area triangles are ignored everywhere, as M3 leaves them out of edges and shells. |
| K2 | A triangle pair is read exactly. Six closed segment–triangle tests come first, each edge of one triangle against the other: any hit means the pair shares a point, at distance zero. Otherwise the triangles are disjoint and their distance is the least of six vertex–triangle and nine edge–edge candidates. A float axis may prove the triangles disjoint, which skips the six tests, or prove a candidate farther than the best distance found, which skips that candidate. |
| K3 | A dual traversal of both meshes' box trees prunes a node or triangle pair only when its rounded-down squared box gap exceeds the rounded-up best exact squared distance, so every pair that could tie is evaluated. A triangle pair that remains is counted, and then skipped when a float axis proves it farther than the best, or when its boxes prove that it can at most tie with a witness no smaller (K4). It is also skipped when the best witness (a, b) is a pair of floats and, with n = b − a, exact dyadic signs give n·(p − a) ≤ 0 at every first corner p and n·(q − b) ≥ 0 at every second corner q, and no first corner with n·(p − a) = 0 is lexicographically before a: every point pair is then farther than the best, or ties it with a witness not before (a, b). More counted pairs than `proofbound.MaxFacetPairTestsPerCall` is `ErrUnsupported` carrying the work counts. |
| K4 | Among all candidates at the least distance, the witness is the one whose exact (A, B) is lexicographically smallest over A.x, A.y, A.z, B.x, B.y, B.z, so it depends on neither triangle nor vertex order. At distance zero A and B are the same common point. |
| K5 | When no pair touches, the boundaries are disjoint, so each shell lies wholly inside or outside the other region. The smallest vertex of each shell of the receiver, in ascending order, is located against `other`, then the same for `other` against the receiver, reading only triangles with area. The first one inside gives distance zero at that vertex. Only an outside location lets the search go on; any other location is `ErrUnsupported`, and a location error is returned unchanged. |
| K6 | Otherwise `Distance` is the square root of the exact least squared distance, published as the nearest float with the rounding as its bound, and `A`, `B` are the exact witnesses rounded to floats. `OffSurface` is the larger rounding distance of the two. |
| K7 | The internal tests compare closed forms from the float vertices: face–face (0.25, `Exact`), edge–edge (√2/2), vertex–vertex (√3/2), vertex–face, skew cubes whose oracle is the skew-line distance of the two nearest edges, a bar passing through a cube with no vertex inside the other (zero, only the segment–triangle tests find it), touching faces, nesting and a cube inside a cavity. They also run 20 seeded random hull pairs against a brute-force scan of every pair, check that permuting triangles and vertices leaves the witness unchanged, cover the work ceiling and zero-area triangles listed first, and check the refusals. Gridded boxes tied over faces, edges, corners and contacts are compared with the same brute-force scan, and cancellation is taken at each point the call reads the context. The public tests read face–face, edge–edge, an inexact witness with its `OffSurface`, the bar, touching faces, nesting, the cavity, an inverted mesh and a mesh against itself through `MeshBody.Clearance`, read two decad boxes 2 mm apart through `export.STL` and `ReadSTL`, and check the refusals. Dropping the edge–edge candidates fails the skew cubes, dropping the segment–triangle tests fails the bar, and dropping K5 fails nesting. |
