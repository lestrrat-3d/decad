# Section outline design

`Body.SectionOutline` cuts a solid's verified tessellation with a plane and returns the closed outlines of the cut. It
reaches every solid that tessellates with a verified boundary, a mesh Boolean result among them, where `Body.Section`
(`agent-docs/section-design.md`) refuses all but certified classes. The result is a reading of the mesh. It is not a
sketch and enters no feature, because a sketch profile is exact input and this outline is not.

## 1. Contract

```go
type SectionOutline struct {
    Plane      r3.Frame
    Loops      [][]r3.Vec
    OffSurface units.Value
}

func (s SectionOutline) PolygonArea() units.Value
func (b *Body) SectionOutline(ctx context.Context, plane r3.Frame, tol units.Value) (SectionOutline, error)
```

| Decision | Rule |
|---|---|
| O1 | The body is tessellated at `VerifyBoundary` and `tol`, as `DistanceToPoint` does. A mesh without a verified finite boundary bound is `ErrUnsupported`. A sheet or unsound solid is `ErrNotSolid`. A nil body or context, or an invalid plane, is `ErrDegenerate`. |
| O2 | A mesh vertex whose distance along the plane's normal is zero or positive counts as on the normal's side, as if the plane were moved a hair against the normal. The cut then never passes through a vertex, and every outline closes. A plane lying in a face reads the cut just behind it along the normal. |
| O3 | A triangle with vertices on both sides contributes one segment between two points on its crossing edges. Walked counter-clockwise seen from outside, a triangle has one edge crossing toward the normal's side (up) and one crossing back (down), and its segment runs from the down crossing to the up crossing. No geometry decides the direction. |
| O4 | Segments chain by the identity of the mesh edge they cross, not by coordinates. A point on an edge is computed from the edge's vertices in index order, so the two triangles that share the edge compute the same point. A segment that starts no loop or ends at no segment makes the cut open, which is `ErrUnsupported`. |
| O5 | An outer loop runs counter-clockwise seen from the tip of the plane's normal and a hole clockwise, when the mesh winds counter-clockwise seen from outside. |
| O6 | `Loops` are in world millimetres and each loop's last point joins its first. A plane that misses the body gives no loop and no error. |
| O7 | `OffSurface` is the mesh's proven displacement bound plus eight units of float64 rounding at the largest coordinate magnitude of the vertices, the loop points and the plane origin. Every loop point lies within `OffSurface` of the body's true boundary and of the plane. For a faceted body with a per-vertex record the bound is local: taken from the facets the plane can reach (§6). The mesh handle keeps the magnitude of its own vertices after the first section, so a later section of the same mesh does not read them for it again. The slab of §6 reads the vertex distances the cut was made with. |
| O8 | `PolygonArea` sums the shoelace area of each loop seen from the plane's normal, an outer loop positive and a hole negative. It is the polygons' area and no more. |

## 2. What the bound does not say

`OffSurface` bounds how far each loop point lies from the true surface and the plane. It does not bound how far the
true section's outline lies from the loops. Where the plane meets the surface at a shallow angle, the true section can
differ in outline and in area by far more than `OffSurface`, and a plane that touches the surface may cut the mesh
where it misses the true body or the reverse. `PolygonArea` inherits that: it is the polygons' area, not an enclosure
of the true section's area. A caller that needs a certified section uses `Body.Section`.

## 3. Verification

The slicer tests cut a cube at mid-height, through a coplanar face, obliquely and past it, with two shells and with a
cavity wound inward, and cut a mesh missing a triangle. Random cuts, closed and broken, are compared with a second
slicer built on Go maps: every point, every error and the number of context checks, canceled at each of them. The API
tests cut a block, a drilled plate whose hole is faceted, a cube by a plane square to its diagonal and a plane lying in
a face. Reversing the segment direction or counting an on-plane vertex as below turns them red.

The exact slicer of §7 is tested on the cube at mid-height, on coplanar faces with material behind and in front, with a non-unit
normal, with a zero-area triangle crossing the plane, and on a tetrahedron whose vertex lies below the plane by less
than float rounding of its distance. The `MeshBody.Section` API tests cut a box, a cube by a plane square to its
diagonal, a UV sphere and a UV torus against the closed forms of their mesh sections, a roof ridge, a cavity and two
overlapping cubes, and check the refusals. A wire body's tessellated cylinder is cut through `bodywire`, and a
Simpson sum of sphere sections is compared with `MeshBody.Volume`. Counting an on-plane vertex as below, deciding a
vertex's side by a float dot product, or checking the sphere against the smooth sphere's radius turns them red.

The `Regions` tests of §8 group nested, disjoint, shuffled and rotated squares, refuse touching, crossing,
self-touching and wrongly nested loops, drop collinear loops, and read regions of a torus, a cavity, a sphere pole,
two overlapping cubes and a drilled plate's `Body.SectionOutline`. Skipping the simplicity check turns the touching
cases red.

## 4. Not covered

- A sketch or profile result that enters a feature. Use `Body.Section` where it admits the body.
- An enclosure of the true section's outline or area of a `Body`. `MeshBody.Section` encloses its mesh's section
  only, and nothing about a source body the mesh approximates (MS12).
- Sheets, and meshes whose cut does not close. `MeshBody.Section` refuses open, non-manifold, misoriented and
  inside-out meshes, and returns no open curve.
- Regions of loops that touch or cross (RG4).
- Polyline simplification: a loop holds every cut point, including collinear ones.

## 5. Clearance

```go
type SectionClearance struct {
    Distance Measurement
    A, B     r3.Vec
    Overlaps bool
}

func (c SectionClearance) Lower() units.Value
func (s SectionOutline) Clearance(other SectionOutline) (SectionClearance, error)
```

`Clearance` reads how closely two outlines cut by the same plane come, such as two meshing parts cut by one plane.
It measures the material regions the outlines enclose, in the plane. It is a pure reading of the polylines: it runs no
tessellation and takes no context.

| Decision | Rule |
|---|---|
| C1 | The planes must be one frame: origin, `U` and `V` agree within 1e-9 (millimetres in the origin, and in each component of the unit axes). Otherwise, or for an outline without a loop, a loop of fewer than three points, a point that is not finite or an `OffSurface` that is negative or not finite, the result is `ErrDegenerate`. |
| C2 | Points are projected into the first outline's plane. Material is where the winding numbers of an outline's loops sum to a positive number, so an outer loop adds material and a hole removes it, and a loop inside a hole inside an outer loop is material again. |
| C3 | The regions overlap when a segment of one outline properly crosses a segment of the other (each end strictly on both sides of the other's line), or when a loop of one outline lies, away from the other's boundary, inside the other's material. Then `Distance` is zero, `Overlaps` is true and `A` and `B` are the crossing point or a vertex of the contained loop. |
| C4 | Otherwise `Distance` is the least distance between any segment of one outline and any segment of the other, and `A` and `B` are the points of the loops that attain it. Outlines that touch or coincide without a proper crossing read zero with `Overlaps` false. |
| C5 | Both outlines' segments sit in bounding-box trees. A crossing search descends only box pairs that meet. The distance search descends the nearer pair first and prunes every pair no nearer than the best found, so outlines that stay apart cost near `(n+m)log(n+m)`. |
| C6 | `Distance` is `Approximate`. Its `Bound` is the sum of both `OffSurface` values plus thirty-two units of float64 rounding at the largest coordinate magnitude and the effect of the plane tolerance on a point at that magnitude, rounded up. |
| C7 | `Lower` is `Distance` less `Bound`, not below zero, and zero when `Overlaps` is true. A gap is certified only when `Lower` is positive: a reading whose `Bound` reaches `Distance` certifies nothing. |

The bound inherits the limit of §2. `OffSurface` bounds how far each loop point lies from the true boundary and the
plane, so the bound covers the points' displacement. It does not cover a true section whose outline differs from the
polylines by more, which happens where the plane meets the surface at a shallow angle. A reading whose points lie
near such a place states a gap no tighter than its mesh can support.

The tests check two squares at a known gap, a corner gap, touching squares, overlapping squares, a square inside a
square, a square in a hole and a plate with a hole and an island, the bound arithmetic, the refusals, and two boxes
built in decad and cut by one plane. A property test compares the result with an O(n*m) brute force on random
polygons, and a timing test runs two circles of 5,000 segments.

## 6. Local bound

A faceted body (a mesh Boolean result, say) holds its mesh at a floor, the largest facet bound anywhere on it.
`Tessellate` refuses a tolerance below that floor. `SectionOutline` instead reads the held mesh at the floor and judges
the tolerance against the facets near the plane.

| Decision | Rule |
|---|---|
| L1 | A faceted body whose payload carries a per-vertex record has `OffSurface` charged from the facets the plane can reach: each facet `t` whose corners do not all lie farther than `δ(t)`, its largest record entry, plus the rounding allowance of O7 to one side. `OffSurface` is the smaller of the largest `δ(t)` among them and the bound of the mesh that was cut, which the payload's boundary bound `S` caps (faceted-vertex-bounds-design.md §3.2.3). The section uses `S` under the same condition as `Mesh.Bound()`. A mesh with surface patches takes, before that cap, the larger of this figure and every patch bound (L4). |
| L2 | A true point of the section belongs to a facet whose true piece lies within `δ(t)` of it, so that facet is read even when the plane does not cross it. A point of a loop lies on a crossed facet, which is read. |
| L3 | A tolerance below the floor succeeds when the local bound is at most the tolerance. Otherwise the result is a `MeshBoundError` whose `Floor` is the local bound, so `Floor` depends on the plane. Before that refusal the late surface bound (faceted-vertex-bounds-design.md §3.2.6) is read, and the smaller of the two counts. |
| L4 | A mesh with surface patches (faceted-vertex-bounds-design.md §3.2.5) counts every patch with its own bound, wherever it lies: outside the patches the facet bounds hold, and inside one the two surfaces lie within the patch's bound, so no plane reads more than the larger of the two. A body with no per-vertex record, an analytic payload, a held mesh restated under surface bounds (`Refine`), and a mesh whose patches are not all listed or not all bounded behaves as before: the global bound, and a `MeshBoundError` carrying the mesh's floor. |
| L5 | `Tessellate` states a body-wide claim and keeps the global bound, or the late surface bound where that one refuses. |

The tests cut a plate with a blind cylindrical pocket. A plane far above the pocket succeeds at a tolerance just below
the floor, which the whole-mesh bound refused. A plane through the pocket wall, through its top face, or just beside its
rim within the wall's bound, still reads the floor, and a plane beyond that reads the plate's own bound.
`internal/facetedrecord`'s slab test checks that a facet inside the slab with a larger bound is charged and a far facet
is not.

## 7. Mesh body section

```go
type MeshSection struct {
    Outline   SectionOutline
    Area      Measurement
    Perimeter Measurement
}

func (m *MeshBody) Section(ctx context.Context, plane r3.Frame) (MeshSection, error)
```

`MeshBody.Section` cuts a closed `MeshBody`, such as one `ReadSTL` or `bodywire.Body.Tessellate` returns, with a
plane. It follows O2-O6 and returns the same `SectionOutline`, so `Clearance` compares a mesh section with a body
section. A `MeshBody` is its own boundary (`agent-docs/mesh-import-design.md` §3), so the cut is exact for the mesh up
to rounding, and the section's area and perimeter are bounded `Measurement`s. `internal/meshslice` `SliceExact` does
the work and `mesh_section.go` holds the gates and the publication.

The slicer decides each vertex's side by the exact sign of `N·(v − O)`. Where `N` has one nonzero component, that
sign follows from comparing the vertex's coordinate on that axis with `O`'s, which is exact. Any other `N` takes the
sign over dyadics, after a float enclosure filter that never changes it. Each cut point is the exact rational `(b·d_a − a·d_b)/(d_a − d_b)` of its edge `(a, b)`
with `d = N·(v − O)`. A loop point is that rational rounded once to the nearest float per coordinate. The area and
perimeter terms of each segment are taken about `O` from the exact cut points, enclosed by directed float rounding and
summed exactly in `proofarith.DyAcc`. They are published with `meshbody.Interval`, as `MeshBody.Area` is.
`SolidFromMesh` with `Body.SectionOutline` would not serve: it caps the triangle count, refuses a mesh that crosses
itself, and its outline carries no area or perimeter enclosure.

| Rule | Statement |
|---|---|
| MS1 | Input class: a `MeshBody` whose `Report().Closed` is true and `Report().Inverted` false. Closed means every edge of a non-degenerate triangle is used by exactly two such triangles in opposite directions (mesh-import §1 M3). Any plane given as a valid `r3.Frame`. Nothing else is admitted. |
| MS2 | The plane is `{x : N·(x − O) = 0}` with `N = plane.N()` and `O = plane.Origin()` as stored floats. Readings are exact for this plane. |
| MS3 | A vertex with exact `N·(v − O) ≥ 0` lies on the normal's side (O2), decided in exact arithmetic. |
| MS4 | Zero-area triangles (`MeshReport.DegenerateTriangles`) contribute no segment. |
| MS5 | Segments, chaining and orientation follow O3, O4 and O5. Loops start at the smallest unused edge key, so order is deterministic. |
| MS6 | `Outline.Loops` holds each exact cut point rounded to the nearest float per coordinate. A `MeshBody` is its own boundary, so its mesh bound is zero and it has no per-vertex record. O7 reduces to rounding: `OffSurface = max(sectionRoundingUp(0, scale), 2^-1074)`. Local-bound rules L1-L5 do not apply. |
| MS7 | `Area` is the sum over loops of the exact polygons' signed area seen from `N/|N|`, the integral of the winding number over the plane. For a mesh that does not cross itself it is the material's area in the plane. For a self-crossing mesh it counts overlap as `MeshBody.Volume` does. |
| MS8 | `Perimeter` is the sum of the lengths of every segment of every loop, holes and zero-area loops included. |
| MS9 | Both readings are proven enclosures, `true ∈ [Value − Bound, Value + Bound]`, with `Exactness` `Exact` iff `Bound` is zero. Unlike §2, the shallow-angle caveat does not apply: the polygons are the body's section. |
| MS10 | At a degenerate plane every reading is the limit as the plane moves toward `−N` (MS3), per the degenerate-case table. |
| MS11 | A plane that misses gives no loop, `Area` and `Perimeter` zero and `Exact`, and no error (O6). |
| MS12 | The readings describe the mesh only. For a mesh from `bodywire.Body.Tessellate` or `ReadSTEP` they bound nothing about the source body (body-wire design). `SourceBoundaryBound` is the sender's claim, not a proof. |
| MS13 | Errors: nil mesh or context, or invalid plane → `ErrDegenerate`. Not closed, or inverted → `ErrNotSolid` (sheets included). Non-representable reading → `ErrNotFinite`. Canceled context → its error. |

### Degenerate cases

"Behind" means toward `−N`. Readings are one-sided limits (MS10).

| Plane | Loops | Area | Perimeter | Regions |
|---|---|---|---|---|
| Misses the mesh | none | 0, Exact | 0, Exact | none |
| Generic, no vertex on the plane | closed simple loops (non-self-crossing mesh) | section area | section perimeter | one per outer loop |
| Through a vertex with neighbours on both sides | loop passes the vertex, consecutive duplicates | continuous in the plane offset | continuous | ok unless loops touch there |
| Through an apex whose material lies behind (sphere pole, `+N` outward) | one loop of k copies of the apex | 0 | 0 | none (RG3) |
| Through an apex whose material lies in front | none | 0 | 0 | none |
| Holding an edge whose two faces lie behind (roof ridge) | loop along the edge and back | 0 | 2 × edge length | none (RG3) |
| Holding a facet, material behind (box top, `+Z`) | the facet's outline | facet area | facet perimeter | one region |
| Holding a facet, material in front (box top, `−Z`) | none | 0 | 0 | none |
| Through a ring of vertices (UV sphere latitude) | the ring polygon from both normal directions | ring polygon area | ring polygon perimeter | one region |
| Through a vertex where two shells or a pinched shell touch | loops touch at the vertex | sum | sum | `ErrUnsupported` (RG4) |
| Closed mesh crossing itself (two overlapping cubes) | crossing loops | winding integral, overlap twice | sum | `ErrUnsupported` (RG4) |
| Cavity shell wound inward | clockwise loop inside outer | subtracts | adds | hole of its outer region |
| Zero-area triangle crossing the plane | ignored (MS4) | no effect | no effect | no effect |
| Open, non-manifold or misoriented mesh, sheets | — | `ErrNotSolid` | `ErrNotSolid` | — |
| Inside-out mesh | — | `ErrNotSolid` | `ErrNotSolid` | — |

### Bounds

- `Outline.OffSurface`: the true cut point lies on the mesh and on the plane (MS2). The stored float is within half
  an ulp per coordinate, which is at most `√3·eps·scale ≤ 8·eps·scale`. `sectionRoundingUp(0, scale)` therefore
  covers it, with `eps = 2^-52` and scale per O7. The `2^-1074` floor covers subnormal coordinates, where half an ulp
  can exceed `8·eps·scale`.
- `Area.Bound`: the per-term directed rounding (at most one ulp of each term) summed, the `|N|` square-root enclosure
  (zero width when `N·N` is a perfect square, e.g. axis frames) and the publication rounding of `meshbody.Interval`.
  Terms are taken about `O`, so they scale with the loop's distance from the plane origin, not from the world origin.
- `Perimeter.Bound`: per-segment square-root and quotient enclosures summed, plus publication rounding.
- Neither bound covers a source body the mesh approximates (MS12).

## 8. Regions

```go
type SectionRegion struct {
    Outer []r3.Vec
    Holes [][]r3.Vec
}

func (s SectionOutline) Regions(ctx context.Context) ([]SectionRegion, error)
```

`Regions` groups an outline's loops into material regions: an outer loop and the holes directly inside it. It reads
any `SectionOutline`, from `Body.SectionOutline` or `MeshBody.Section`. `internal/meshslice` `Regions` decides it and
`section_outline.go` copies the loops into the result.

Every predicate is exact over plane coordinates `(E1·(x − O), E2·(x − O))` held as dyadics, with `E2 = N × U` and
`E1 = E2 × N`. Since `E1 × E2 = |E2|²·N`, orientation in these coordinates is orientation seen from the tip of `N`.
Candidate segment pairs for the touch test come from a sweep over outward float boxes of the segments. A loop's
parent is the loop of smallest absolute area whose box holds its box and whose winding number at its first point is
nonzero. The nesting search can be quadratic in the loop count, so `Regions` takes a context.

| Rule | Statement |
|---|---|
| RG1 | A pure reading of the outline's float loops, valid for outlines from `Body.SectionOutline` and `MeshBody.Section`. Predicates are exact over the stored floats. decad decides this 2D answer itself rather than asking `sketch`: projecting the 3D points into a `sketch` plane rounds them, which can create or remove a touch (RG4), and a section holds up to ~10^5 segments, a scene that pays for constraint and profile machinery `Regions` does not use. |
| RG2 | Consecutive equal points are ignored for the tests. Returned loops are unchanged copies. |
| RG3 | A loop whose points are all collinear seen along `N` encloses nothing and belongs to no region. |
| RG4 | Loops that share a point with another loop or with themselves (beyond adjacent segments' shared end) → `ErrUnsupported`. Move the plane off the touching vertex to read regions. |
| RG5 | Counter-clockwise loops (positive area seen from `N`) are outer loops and clockwise loops are holes. Each loop's parent is the smallest loop containing it. |
| RG6 | An outer loop at odd depth or a hole at even depth → `ErrUnsupported`. Examples: a solid shell inside another, or an inside-out shell alone. |
| RG7 | One region per outer loop in `Loops` order. Its holes are its direct children in `Loops` order. An island in a hole is its own region. |
| RG8 | Nil context or invalid plane, or a non-finite point → `ErrDegenerate`. No loops → no regions, no error. Canceled context → its error. |
