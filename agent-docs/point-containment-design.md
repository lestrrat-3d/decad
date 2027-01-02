# Point containment and distance design

`Body.LocatePoint` classifies one world-coordinate point against a solid body.
A straight prism with an undisplaced section and exact denoted levels is
classified against its own record in exact arithmetic (§7), and so are an
undisplaced stacked prism, the BRep a stacked `Union` keeps its slabs on (§9),
a line-only A7 crossing blind `Cut` (§9.1), a full solid `Revolve` (§10), a partial one and a solid `Sweep` of lines and
arcs (§11), and a `Coil` (§12). A
mesh Boolean result first combines its operands' exact answers through the
operation history (§8). Every other body, and every point §7 to §12 leave
open, reads a verified mesh and its occupied-volume proof (§2). The query does
not change the body or the document.

## 1. Public result

```go
func (b *Body) LocatePoint(ctx context.Context, p r3.Vec, tol units.Value) (PointLocation, error)

type PointLocation int

const (
    PointUndecided PointLocation = iota
    PointOutside
    PointInside
    PointOnBoundary
)
```

`p` is a world coordinate in millimetres. `tol` is the positive chord tolerance
passed to `Body.Tessellate` at `VerifyAll`. A solid whose payload cannot produce
a mesh returns that tessellation's `ErrUnsupported` when no exact route
decides the point. A sheet or an unsound solid returns `ErrNotSolid`. A nil body or context
returns `ErrDegenerate`; non-finite point coordinates return `ErrNotFinite`. The
tolerance uses `Tessellate`'s kind, finiteness and zero gates, which the exact
routes apply themselves before they read a record, so an invalid tolerance fails the
same way on every body. Retired bodies remain readable.

A body that holds a coarser mesh than `tol` asks for (`MeshBoundError`) is read at the mesh it holds, at the floor
that error names. Every proof below rests on the held mesh and its own bound, never on `tol`, so the answer is the
one a caller asking for the floor gets. Where the held mesh is fine enough the first read succeeds and this read
never runs.

`PointUndecided` means the proof cannot classify this point at the requested
tolerance. It is not an outside reading. The caller may request a finer mesh;
the query can still return `PointUndecided` if a payload publishes no occupied
volume proof or the point is too close to its boundary. `PointOnBoundary` is
reported only when the record places the point on its boundary exactly (§7,
§9, §10), the operands' records do so under §8's set algebra, or the mesh
boundary is exact at that point (§2).

## 2. Proof

`VerifyAll` must publish both `BoundaryVerified` and `VolumeVerified`. The
first proves the held mesh is embedded. The second gives `S`, an upper bound
on the volume of the symmetric difference between its occupied region `M` and
the body's true region `T`. `Mesh.Bound` gives `B`, a two-sided Hausdorff upper
bound between their boundaries. Both bounds are read as exact dyadic numbers
from their held `float64` values; neither is rounded down.

The exact mesh parity kernel classifies the query against `M`. A point on a
held facet is `PointOnBoundary` only if `B = 0`; otherwise it is undecided. A
parity cast that cannot avoid every facet edge also returns undecided.
Repeated queries reuse the held mesh's exact vertex projections and parity
index. The cache is built lazily and guarded while queries fill it, so
concurrent calls keep the same answer without changing the mesh.

For every held facet, compute the exact squared distance from `p` to its
closed triangle over rational coordinates. Let `D²` be the minimum. Round
`sqrt(D²)` downward to a rational `L`; this can only make the query harder to
decide. If `R = L - B` is positive, neither `M`'s nor `T`'s boundary meets the
open ball of radius `R` about `p`. If their membership at `p` differed, their
symmetric difference would contain that ball. Since π > 3, the ball's volume
is strictly greater than `4R³`. Therefore `4R³ > S` rules out different
membership and transfers the exact mesh parity answer to the body. Equality
is undecided. The calculation compares exact rationals and uses no sampled
distance or tolerance-based predicate.

**Free path.** `S` bounds the whole body's symmetric difference, so on a large
faceted result the ball rule decides only far from the boundary: a point in a
bore of a large mesh Boolean result can have `4R³` far below `S`.
`S` is composed by set algebra over the operations that made the body and
names no region, so no part of it can be read as the share near `p`. A point the
held mesh puts outside is then proved outside by a free path, which reads `B` and
no volume. A distance query and a point location both take it where the ball rule
ends undecided, so an answer the ball rule gives costs nothing more.

Take points `q_0 = p, q_1, …, q_k` with exact held-mesh distances
`L_i` (rounded down) and `R_i = L_i − B > 0`. The open ball of radius `R_i` about
`q_i` meets neither boundary: `M`'s lies at least `L_i` from `q_i`, and every
point of `T`'s lies within `B` of `M`'s, so at least `L_i − B` from `q_i`. When
`|q_{i+1} − q_i| < R_i + R_{i+1}`, compared exactly, consecutive balls overlap,
so the chain's union is connected and boundary-free and both solids give all of
it one membership each. The last point lies strictly outside the box of `M`'s
vertices widened by `B` on some axis. `T`'s boundary lies in that box, so `T`
does too (a point of `T` outside a convex box leaves `T` on a ray away from the
box, at a boundary point outside it), and so does `M`. Both solids therefore
leave `q_k`, and so `p`, outside. The chain steps from `p` by just under `R_i`
along trial directions: the six axis directions and both ways along each edge
of the held triangle nearest `p`, which follow a bore's or a slot's wall out of
it. A direction takes at most 64 balls and is dropped when a ball falls below
1/8 of the first or the balls stop overlapping; a query spends at most 128 exact
mesh distances on chains (`maxEscapeSteps`, `maxEscapeScans`, `escapeShrink` in
`internal/pointquery/escape.go`). The directions only steer the search; each
chain is checked exactly.

The callers of a point location ask many points of one mesh, such as a
lattice's. Its chains therefore look for their way through the prepared mesh's
distance index with at most `maxPreparedEscapeScans` floating-point distances,
after one lookup at the point that finds the directions to try. Only a chain
that arrives is checked, and every overlap of it is compared exactly as above.
Its `L_i` are first proven floating-point lower bounds (`triangleDistanceLower`):
for any vector `n`, no point `q` of a triangle has `n·(q − q_i)` below the least
value of its corners, so that value over `|n|`, less a rounding allowance, is a
lower bound, and `n` runs to about the nearest point of the triangle. Where these
bounds do not prove the chain, its exact distances decide. Neither lookup is part
of the limit. The chains step straight away from the nearest triangle,
along its edges, and along the axes of the body's own placement in place of the
world's, so a turned body is left the way the straight one is. The likeliest
directions come first (`escapeWalk.ordered`): one that leaves the box within two
or three balls, then the one away from the triangle, then that triangle's second
longest edge (the longest is the diagonal of a bore's strip), then the other
directions in its plane, then the rest. A direction within about 18° of an
earlier one is left out to spend the distances on different ones; a narrow
opening can be missed that way. A mesh whose index is not clean gets no chain,
since each distance would read every triangle. A point left undecided costs that fixed
number of floating-point index searches, and `maxOffWallScans` more (the path off
a wall below), at most, except where the exact check refuses a chain.

**Path to a larger ball.** A point location also decides a point the held mesh
puts inside, such as one in a thin wall. Its chain ends in a ball with
`4R³ > S` in place of the outside. Neither boundary meets the chain, so each
solid gives `p` the membership it gives that whole ball. If the two differed on
`p`, they would differ on a volume above `S`. The chain follows the same
directions and turns away from the nearest triangle wherever that makes the ball
at least 1.1 times larger, so it leaves a thin wall for the thicker part of the
body. It drops a direction once the ball falls below 9/10 of the first, and it
spends the same `maxPreparedEscapeScans` distances (`PreparedMesh.reachesDeep`).

**Path off a wall.** Near the wall of a long hole or groove every ball of a
straight chain stays as small as the first, and the chain runs out of steps. A
point location whose straight chains to the outside all fail therefore tries
once more (`preparedWalk.outsideOffWall`). It steps away from the nearest
triangle while each ball is at least 1.1 times the last, and follows the same
directions from the larger ball it reaches, with its own
`maxOffWallScans` distances, half of `maxPreparedEscapeScans`. The whole chain is checked as above, so the
proof is unchanged. A point whose first such step does not grow takes no more.

A point whose chains all stop stays undecided, and so does one the held mesh
puts inside in a distance query, which takes no path to a larger ball. The proof is only as sound as `B`: an understated `B` lets a chain
pass a true boundary the held mesh does not show (`TestRf4e65337d781428d`).

The distance kernel tests the orthogonal projection onto each triangle's
plane. If that projection lies in the closed triangle, the squared distance is
the squared plane offset divided by the squared normal length. Otherwise the
kernel minimizes the exact quadratic over each closed edge. A degenerate
triangle is an evaluator failure; tessellation's Geometry row already excludes
it. A triangle's axis-aligned box gives an exact lower bound used only to skip
an exact distance when the current minimum is already no larger.

Parity and distance consider every triangle across every lump and shell. An
internal cavity therefore changes parity twice along a ray and classifies as
outside. No nearest-face selection or local normal decides membership.

## 3. Verification

- A box answers inside, outside and exact boundary, including a retired body.
- A plate with a through bore answers outside inside the bore and inside beside
  it, and on the boundary at a point of its exact circular wall (§7).
- A faceted boolean result answers inside or outside at points whose ball
  proof clears its symmetric-difference bound.
- A point in a bore of a large faceted boolean result, whose ball cannot clear
  the body's symmetric-difference bound, is proved outside by a free path, and
  its distance reads within the mesh bound of the exact one, also after a
  rotation (`apitest/point_distance_free_path_test.go`). A closed cavity has no
  free path, a path within `B` of the mesh proves nothing, and an understated
  `B` would answer wrongly (`internal/pointquery/escape_test.go`).
- A point in the hole of a chamfered plate, whose ball cannot clear the plate's
  symmetric-difference bound at a 0.1 mm tolerance, is located outside by a free
  path, also after a rotation (`apitest/point_location_free_path_test.go`). A
  tunnel longer than the walk's distances reach stays undecided after exactly
  that many (`internal/pointquery/escape_prepared_test.go`).
- A point near the wall of a hole through a loft, mid-way along it, is located
  outside by the path off a wall, also after a rotation
  (`apitest/point_location_free_path_test.go`). A closed cavity stays undecided
  (`internal/pointquery/escape_prepared_test.go`).
- A rotated body answers in world coordinates. A sheet returns `ErrNotSolid`.
- A canceled context, invalid point and invalid tolerance return their stated
  errors without changing the document.

## 4. Distance from a point to a solid

```go
func (b *Body) DistanceToPoint(ctx context.Context, p r3.Vec, tol units.Value) (Measurement, error)
```

The distance is zero for a point in the material or on its boundary. For a
point outside, it is the minimum distance to the body's boundary. The query
accepts the same body, point, tolerance and context inputs as `LocatePoint`,
including a retired solid. It returns the same input errors and the
`Tessellate(VerifyAll)` error when meshing fails. A returned mesh without a
verified boundary is `ErrUnsupported`.

`tol` is a chord tolerance and no accuracy. A body that holds a coarser mesh is read at that mesh as in
`LocatePoint`, and the measurement's `Bound` then exceeds `tol`: it states the held mesh's bound.

Let `D²` be `MeshDistanceSquared`'s exact minimum over every held triangle.
`RatSqrtDown(D²)` and `RatSqrtUp(D²)` enclose the held boundary distance. Let
`B` be the verified mesh's two-sided boundary bound. The Hausdorff distance
inequality puts the true boundary distance in
`[max(0, sqrt(D²) − B), sqrt(D²) + B]`. The query computes these interval
ends over exact rationals from the directed square-root floats and `B`.

`MeshDistanceSquared` computes each triangle distance in exact dyadic
arithmetic and divides once. A downward-rounded float box bound only skips
a triangle whose bound is at least the upward-rounded exact minimum; it never
admits one or decides the value. Triangles are visited smallest bound first
once a float test with a proven error bound, or the exact normal, shows no
triangle is degenerate. A mesh with a degenerate triangle keeps the
index-order scan. Either way the query returns the value, budget steps and
errors of the index-order scan.

`LocatePoint`, `DistanceToPoint` and `ClosestPoint` query a prepared mesh (`PreparedMesh`), which the mesh keeps, through a
distance index instead. The first query that needs a distance checks the mesh once with
the checks above: every vertex finite, every triangle index in range, and
every triangle's exact normal nonzero. A mesh that passes gets a box tree over
its triangles. A query searches the tree nearest box first, using the same
downward-rounded box bound as `MeshDistanceSquared`, and stops at the first
entry whose bound is at or above the upward-rounded exact minimum. It compares
exact fractions and normalises only a new minimum to a `big.Rat`. The result is
the exact minimum `MeshDistanceSquared` returns for that mesh. Of several nearest triangles it names the first in the mesh's
order, and `ClosestPoint` returns that triangle's point (§6). A mesh that
fails the check keeps `MeshDistanceSquared`, with its value and errors. The
index query returns the value and errors of `MeshDistanceSquared` but polls the
context on its own schedule: before the search and every 256 heap pops, not
once per budget step. A cancelled context still returns the context error.
`LocatePoint`'s parity step on a prepared mesh calls `MeshParityAllContext`,
which returns what the scan over facets 0 to n-1 returns.

The body's exact record comes first (§7 to §10). A point it proves inside or
on the boundary has exact distance zero and needs no mesh, unless a check of
the body has not passed. §6.1 measures some bodies off that record for a point outside. The mesh is asked for membership only where the record
leaves it open. When the point is proven outside, that interval encloses the
distance to the solid. When §2 proves inside or on the boundary, return exact
zero. When the occupied-volume proof is missing or membership is undecided, use
`[0, sqrt(D²) + B]`: zero covers an interior point, and the upper end covers
an exterior one. Round the interval's midpoint once, then round its farther
endpoint distance outward for `Measurement.Bound`. A non-finite value or bound
is `ErrUnsupported`; no unbounded `Measurement` is returned.

Verify a box at an interior point, a face point, an exterior face point and an
exterior corner point. Verify a through bore at its center: the interval must
contain the analytic bore radius. A point near an approximate wall may have
a zero lower bound while its upper bound remains finite.

## 5. Distance from a point to one trimmed face

```go
func (f *Face) DistanceToPoint(ctx context.Context, p r3.Vec, tol units.Value) (Measurement, error)
```

The distance is to the selected face's trimmed patch, including its boundary.
It may be positive for a point inside the owning solid. Solid and sheet faces,
including faces of retired bodies, use the same query. A nil face, nil context,
non-finite point, or invalid tolerance returns the matching input error.
An owning body whose payload cannot tessellate returns its tessellation error.

Tessellate the owning body at `VerifyBoundary`. Select only triangles whose
`SourceFaces` entry is the selected face. A face with no source triangles
returns `ErrUnsupported`; a missing source bound returns `ErrBooleanFailed`;
a non-finite bound returns `ErrUnsupported`. Let `D²` be the exact minimum squared
distance to those triangles and `B` the face's two-sided source bound. The
true distance lies in `[max(0, sqrt(D²) − B), sqrt(D²) + B]`. Use directed
square-root endpoints and `pointquery.RatIntervalMeasurement` to return a finite
`Measurement`. This query needs no occupied-volume proof or point-membership
classification.

Verify a box cap for points on the patch, inside the body, and beyond one
corner. Verify a curved wall using its analytic radius and a surface-extruded
sheet face.

## 6. Closest point

```go
type ClosestPoint struct {
    Point      r3.Vec
    Distance   Measurement
    OffSurface units.Value
}

func (b *Body) ClosestPoint(ctx context.Context, p r3.Vec, tol units.Value) (ClosestPoint, error)
func (f *Face) ClosestPoint(ctx context.Context, p r3.Vec, tol units.Value) (ClosestPoint, error)
```

Both methods take `DistanceToPoint`'s inputs and return its input and tessellation errors. `Distance` is the
reading `DistanceToPoint` gives for the same call, and `Point` is the point that attains it, on the mesh unless §6.1
answers.

| Decision | Rule |
|---|---|
| Q1 | The search of `MeshDistanceSquared`, or for a body the distance index of §4 with the same result, finds the exact minimum squared distance `D²` over the held triangles and the first triangle in the mesh's order at that distance. The point that attains it is taken on that triangle alone. A point whose projection falls inside the triangle takes the foot of the perpendicular. Otherwise it takes the nearest point of the three edges. All of it is exact rational arithmetic. |
| Q2 | `Point` is that rational point rounded to the nearest floats. `OffSurface` is the verified mesh bound `B` (the face's source bound for a face) plus the distance from the rational point to `Point`, rounded up. |
| Q3 | `Body.ClosestPoint` returns `p` itself with `OffSurface` zero when `LocatePoint` or §4 proves `p` inside or on the solid. Otherwise it returns the mesh point of Q2, also when membership is undecided. |
| Q4 | `Point` lies within `OffSurface` of the true boundary, because the mesh departs from it by at most `B`. Its distance from `p` is `sqrt(D²)` and so lies within `OffSurface` of the true distance when `p` is outside. |
| Q5 | When membership is undecided, the true distance may be zero. `OffSurface` is then `max(B, sqrt(D²))` plus the rounding of Q2, so Q4's distance statement holds on both sides. |

`Point` is one nearest mesh point. Where two places on the boundary are almost equally near, `Point` can sit at
either, and the other can be much farther along the boundary than `OffSurface`; only the distance statement of Q4 and Q5 is
guaranteed. A face's `Point` lies on the face's own patch.

Verify every exact kind, a pipe and a coil at random points inside and outside against a closed form. Verify a box for
interior, boundary, face, edge and corner queries against the analytic nearest point. Verify a box cap for a point
beside it and above it.

### 6.1 Distance off the record

`pointquery.RecordClosest` answers `DistanceToPoint` and `ClosestPoint` without a mesh for a point the record puts
outside. It takes a prism of §7 or a stack of §9 whose outlines have an arc or a circle, a full Revolve of §10, and a prism
with turned holes and bosses. The mesh of a prism or a stack with straight walls alone is exact, so its distance is too and
it stays there while the mesh can answer. For a displaced prism, where the operands leave the distance open, a cap can
answer if §7.7 puts the projection strictly inside the denoted section. The axial level then gives the distance in
prism coordinates. The placement rule below supplies the world bound. §7, §8, §9 and §10 first place the point.

Every number is an `intervaljet.Interval`, rounded outward, over the enclosures of §7.5.

| Step | Rule |
|---|---|
| Line | The foot of the perpendicular where it certainly lies between the ends, an end where it certainly does not. Where the foot lies between the ends of a line along a coordinate axis, the distance is the other coordinate's difference, with no division. Otherwise the upper value is the nearer end's, and the lower value is the whole line's, which holds the segment. |
| Arc | The distance to the circle, `abs(size − r)`, where the point on the ray from the centre certainly lies on the arc, and an end where it certainly does not. Otherwise as for a line, with the circle in the line's place. |
| Circle | As an arc without ends. Within `2^-26·r` of the centre the ray is not known well, and the circle's point along U is taken: every point of it is about as near. |
| Outline | The least lower value and the least upper value over all pieces. The point is that of the piece with the least upper value, so of two pieces equal within rounding either may be named and the range covers both. |
| Prism | `sqrt(s + h²)`, `s` the squared distance in the plane, zero over the section, and `h` the height beyond the nearer level. |
| Revolve | The distance at the meridian point of §10.3 on the section's side of the axis. No other half plane holds a nearer point. The meridian is read in units of the axis direction's length. |
| Stack | The least over the prisms of its slabs, whose union it is. A slab farther up or down than a prism read before is left out. |
| Turned bosses | The lesser of the prism's distance and each boss's whole tool's: the body is their union. |
| Turned holes | They only take material away, so the prism's distance is a lower bound. It is the answer where the prism's nearest point certainly lies clear of every hole's tool, by that tool's own distance. A point in a hole, or over its mouth and nearer to the prism than to a boss, uses the mesh. |
| Placement | The record's linear map scales a length by a factor within its orthonormality defect of 1 (`massmoment.MapCharge`), so the range is widened by that factor. |

`Point` is the middle of the range the nearest point is mapped into. `OffSurface` is the larger of that range's half
diagonal and the most that `Point`'s distance from `p` can differ from the least distance, so Q4 holds for it.

Verify against closed forms at random points and at a circle's centre, a revolve's axis beyond a cap, a point beside an
arc's end, a point equally near to two walls and a point 1e-9 mm off a wall, on bodies as built and as turned. Verify a
stack between two of its steps, and a plate with turned parts over a boss, between two bosses and beside a hole's rim.

### 6.2 Before Verify

An answer read off a record needs no `Verify`, as `LocatePoint`'s needs none. A point the record puts in or on the solid
has distance zero, and a point outside is measured by §6.1, also for a prism or a stack with straight walls, unless a
check of the body has failed. An answer that rests on the mesh keeps the rule that it needs a verified one, and its
refusal names `Document.Verify`.

A Boolean result without a reading of its own is measured off its recorded operands (§8), and a moved one off the body it
was moved from, with the place carried forward. An operand's distance counts only where the point it was read to certainly
lies on the result:

| Result | Point | Answer |
|---|---|---|
| Union | outside | The least of the inputs' distances. |
| Common part | outside | The result lies inside each input, so an input's distance is a lower bound. It is the answer where that input's nearest point certainly lies inside the other. |
| Cut | outside the target | The target's distance is a lower bound. It is the answer where its nearest point certainly lies outside the tool. |
| Cut | inside the target and the tool | The result lies outside the tool, so the depth in the tool is a lower bound. It is the answer where the nearest point of the tool's boundary certainly lies inside the target. |

"Certainly" means that the whole ball of the place's spread about the point lies on that side. The depth of a point is
read for a straight prism alone: the least of the distances to its two caps and to its outline. Every other point, such as
one whose nearest point is an edge the two inputs share, keeps the mesh route and its refusal.

Verify every row against closed forms, in place and after a turn, and verify that a nearest point on a shared edge is
refused until `Verify`.

## 7. Exact prism route

A point is classified against a straight prism's own record
(`pointquery.readPrism`) before `LocatePoint` builds a mesh. The route returns a decided answer about
the set the record denotes, the same set §2 proves its answers for, or hands
the point to §2 unchanged.

### 7.1 Admission

The body's payload must be a `prismPayload` with zero `SectionDelta`, no
`SurfaceResult`, and finite, nonnegative endpoint bounds. `DenotedZ0` and
`DenotedZ1` must return exact levels in strictly increasing order. A zero bound
uses the held level; a displaced level needs a matching producer certificate.
Missing or stale certificates and malformed bounds go to §2. A faceted Boolean
result goes to §8, a stacked prism and a BRep to §9, and a revolve to §10.

### 7.2 Plane coordinates

The record denotes its plane-coordinate body under the affine map
`x ↦ T + B·O + L·x`, `L = B·[U V N]`: the frame's held origin and axes, the
placement's held basis `B` and translation `T`, all read as exact rationals
(`agent-docs/evaluator-design.md` §5.1, `massmoment.PrismRotation`). `L` is
orthonormal only to rounding, so its transpose is not its inverse. The route
solves `L·x = p − T − B·O` by Cramer's rule over exact rationals, as the
oblique sphere section solves its Gram system
(`agent-docs/section-design.md`, "Oblique plane of an authenticated source
sphere"). This is an exception to CLAUDE.md's "inverse = transpose, never a
solve" rule: the transpose inverts the held map only to rounding, so it could
never place a point exactly on the boundary the record denotes. A zero
determinant hands the point to §2. The solve gives the exact plane
coordinates `(u, v, z)` of `p`.

`z` is compared to the exact denoted levels, not their rounded held values.
A point beyond either level is `PointOutside`, also where the profile is not one
the route reads.

### 7.3 Plane-local region test

This is a decad-side 2D answer under CLAUDE.md's "Ask `sketch` for 2D answers
by default" rule, which admits one where it clearly wins on performance or
correctness and asks the owning design to state the reason. The precedent is
the coplanar contact patch (`agent-docs/multibody-dynamics-design.md` §9.4),
which clips two exact polygons inside decad for the same two reasons.
Correctness: the question is whether an exact rational point lies in the
region the record denotes, and every boundary piece this route reads is exact
rational data, so a fixed set of sign tests over exact rationals decides it
with no rounding, sampling or tolerance. `sketch` publishes no
point-in-profile query (`Profile.Containment(*Loop)` is the only containment
query it exposes), and a private scene rebuilt from the record would rebuild its boundary
from floats and could not say on which side of an exact boundary an exact
point lies. Performance: one query reads each recorded segment once, where a
scene would be built and arranged per point.

The route decides only from exact recorded data. Every point it reads is a
recorded float read as an exact rational, or a line's lerp at its recorded
parameter (`momentinput.ExactLineEnds`). The recorded parameter of a `Partial`
fragment is its definition (`agent-docs/sketch-seam-design.md` §1). A record
holds no uncertified `Partial` fragment: the seam refuses `TExact` false at
recording time (`agent-docs/sketch-seam-design.md` §2.1), so a point is never
decided from an uncertified cut.

| Segment | Read as | Otherwise |
|---|---|---|
| `LineSeg`, whole or fragment | the segment between its exact lerps at `TStart` and `TEnd` | a non-finite field hands the point to §2 |
| whole `CircleSeg`, the loop's only segment | the closed disk of its exact centre and radius | a fragment, a radius not recorded in millimetres or a non-positive radius hands the point to §2 |
| whole `ArcSeg` with `\|End − Center\|² = \|Start − Center\|²` exactly | the circle points on the closed right of the chord `Start → End`, swept counter-clockwise | a fragment, an `End` off `Start`'s radius, or `Start = End` hands the point to §2 |
| any other kind | — | hands the point to §2 |

A whole arc denotes `Start`'s radius at `End`'s angle
(`agent-docs/evaluator-design.md` §4), so its `t = 1` end is the recorded
`End` exactly when the two squared radii are equal; otherwise that end carries
a square root and the route does not read the loop. A circle or arc fragment's
cut end carries trigonometry, so points near a cut curved edge stay with §2.

Each loop is walked into a ring of exact vertices in walk order: each line by
its two ends, each arc by its chord between its walk ends. Each junction
closes as the evaluator closes it (`agent-docs/evaluator-design.md` §4): two
equal ends close at that point, two line fragments close through the exact
crossing of their supports where `momentinput.JunctionCorner` admits it, and
every other junction closes with the straight chord between the two ends.

For one loop and a plane point `q`:

1. `q` on an arc (`|q − C|² = r²` and on the closed right of its chord), or on
   any ring edge other than an arc's chord, is on the loop's boundary.
2. `q` on an arc's chord and not on the boundary hands the point to §2.
3. Otherwise the loop's winding number about `q` is the ring's, from exact
   crossing and side tests, corrected for each arc whose open circular
   segment (`|q − C|² < r²` and strictly right of the chord) holds `q`: `+1`
   when the loop walks the arc from `Start` to `End`, `−1` when it walks it
   back. The loop and the ring differ by exactly those segments' boundary
   curves. Zero is outside, `±1` is inside, and any other value hands the
   point to §2.

The region is the outer loop's less every hole's. A point on more than one
loop, inside two holes, or inside or on a hole but outside the outer loop
hands the point to §2: a sketch-arranged record has none of these.

| Plane class | `Z0 < z < Z1` | `z = Z0` or `z = Z1` |
|---|---|---|
| inside | `PointInside` | `PointOnBoundary` |
| on the boundary | `PointOnBoundary` | `PointOnBoundary` |
| outside | `PointOutside` | `PointOutside` |

The route polls the context through a `proofbound.WorkBudget` once per
segment and ring edge. Its tolerance is unused, but §1's tolerance gates run
before it.

### 7.4 Verification

- A radius-5 cylinder at a 0.05 mm tolerance answers inside at r = 4 and
  r = 4.9, outside at r = 5.5, on the boundary on its wall and caps, and
  inside or outside 1e-9 mm either side of the wall and the top cap; §2 alone
  leaves all of these undecided.
- A plate copied with a 45° rotation answers on its `x = 0` face and 1e-9 mm
  either side of it through the exact placement solve.
- A square drawn as four overshooting lines, every segment a `Partial`
  fragment, answers on its corners and sides and 1e-9 mm either side. A unit
  fixture whose fragment ends fall a few ulps short of each corner answers on
  the corner through the junction corner; with the chord instead, it reads
  outside.
- A quarter pie whose arc `End` lies on `Start`'s radius answers on the arc,
  1e-9 mm either side of it, and outside on the circle beyond the arc; a
  point on its chord falls to §2. The same pie with `End` 500 ulps off the
  radius falls to §2 for every point, which leaves points near its boundary
  undecided.
- A square whose top side carries a half-circle notch walked back from `End`
  to `Start` answers outside inside the notch, where the ring alone reads
  inside and only the arc's `−1` correction decides.
- Unit fixtures hand the point to §2 for each admission gate, a singular
  placement, a circle or arc fragment, a circle in inches, a zero-radius
  circle, an arc whose `Start` equals its `End`, an ellipse, a one-line loop,
  two holes holding one point, a hole outside the outer loop, and a point on
  the outer loop inside a hole. A reversed record answers as its forward twin.

### 7.5 Kept reading and rounded signs

`pointquery.LocateRecord` reads a body's record at its first exact query and
keeps the reading on the body's node (`topo.Body.PointReading`): the levels,
the rings, a revolve's axis, and the map of §7.2 as an adjugate and a
determinant. A payload is written only while its body is built, and a placed
copy is a new node, so a reading never outlives its record. Only a complete
reading is kept: a canceled query leaves none. §8 keeps one on each operand it
reads.

A query first runs in floats (`pointquery.roundedPoint`). Every number of the
reading carries its enclosure, exact when the number is a float and one step
wide on either side otherwise. The point goes through the enclosed inverse map
in `intervaljet.Interval` arithmetic, which rounds outward, so its plane
coordinates lie in the resulting ranges. §7.3 asks a point only for signs. A
finite range on one side of zero gives the exact sign. Any other range marks
the query uncertain, its answer is thrown away, an early one too, and the exact
query runs. An unmarked query read the exact sign at every test, so it took the
exact query's branches and gives its answer, undecided included. A sign of zero
is never certain, so `PointOnBoundary` from a zero sign comes from the exact
query alone.

§9 reads its levels in the same way. §10 encloses `R` and its root, and a point
whose `R` is not certainly positive goes to the exact query, so §10.3's axis rule
is exact.

Verification: unit fixtures place a bored prism, a stack, an arc prism, a
cylinder and a torus by a turn that is orthonormal only to rounding, and compare
the answer with the exact query's for points from 5 mm to the last bits from a
wall. With the exact map taken out, points 1e-9 mm either side of a square's
wall are still decided, and points on its wall, cap and corner are not. A range
that is not finite, or a point without its enclosure, gives no certain sign.
A reading stopped at any step it is charged for is not kept, and eight
goroutines share one body's reading.

### 7.6 A slanted end

A `slantPrismPayload` (`agent-docs/orthogonal-design.md` B22) states a prism's section and frame, the start plane (the sketch
plane, or a `StartOffset` level) as one cap, and the other cap as the plane `z = a·u + b·v + c` with `a` and `b` exact and `c` within `delta`. The point's
exact plane coordinates give its side of the start plane and its height over the slanted plane. A height over `delta` or
under `−delta` is a side; one between them leaves open a point that the start plane and the section do not put outside.
A record without displacement has `delta = 0`, and a point exactly on the slanted cap is on the boundary. The section is
read as §7.3 reads a prism's.

### 7.7 A displaced section

A record with a positive `SectionDelta` is read with the same levels and frame,
where it has no `Rounded` or its `Rounded` states a loop bound for this very
section. Each recorded loop corresponds point for point to the denoted
loop, closing paths included, with matched points at most `SectionDelta` apart
(prism-boolean Part K §3, CR1–CR4 and Lemma H). The straight-line motion between the
two never passes through a point farther than `SectionDelta` from every line,
arc, circle and closing path of the recorded loop, so that point has the same
winding number about both (Corollary W). The route answers for it from the
recorded outline. A nearer point is undecided.
A blend over such a receiver is not read: its wedges stand at the recorded edges.

A lateral carrier blend (prism-boolean Part K §5) rounds its connector outside
`SectionDelta`. Its lazy `Rounding` table states the loop bound: the same carrier
and junction proof over the receiver's entries, its own `Rounded` and the
corners' rounding, closed by Lemma H. The margin adds it to `SectionDelta`. Any
other producer of `Rounded`, a table joined or restated from others, and a
section that differs from the one the bound was stated for are not read. The
reading answers locations only; a distance from such a body is the mesh's.

A whole arc of such a section may end off its start's radius. The record denotes
the point of the start's circle on the recorded end's bearing, which has a square
root. The route ends the arc at a rational point of that circle, the start turned
by the angle whose half has a float tangent, adds the two points' distance bound
to the margin, and refuses a sweep that bound cannot tell from none or from a
whole circle.

A cut circle is the arc between its two turns. Each end is read at the middle
of its sine and cosine enclosure, and the two widths times the radius join the
margin. The distance to an arc is bounded from below: farther than the margin
from the arc's circle, or farther than it to the far side of the arc's chord.

## 8. Boolean results through history

`pointquery.LocateBoolean` classifies a point against a Boolean result
by combining its operands' answers through the operation history
(`agent-docs/operation-history-design.md`, "Point location through history").
It answers about the set §2 proves its answers for, or hands the point to §2
unchanged. It re-runs no geometry and builds no body.

### 8.1 What the history proves

A body built by a public `Cut`, `Union` or `Intersect` denotes that
regularized operation over its recorded consumed inputs, unless the build
moved accepted geometry. Its published bounds relate its held mesh to that set
(`agent-docs/faceted-vertex-bounds-design.md` §2), so that set is §2's true
region `T`. `agent-docs/prism-boolean-design.md` Part R, "Eligibility of an
expandable body", states when the record is that set-equality proof, and
`boolchain.Expandable` decides it. The route reads `boolchain.RecordedOperands`,
which is that function for a mesh result and the last bullet for an exact one:

- The payload is a `facetedrecord.Payload`, or an exact record of the last
  bullet. Any other analytic result is classified by its own record (§7, §10)
  or by §2.
- The document's producer record for the body is a `Cut`, `Union` or
  `Intersect` with the body as its output, read through `historyProducers`
  (`boolean_regroup.go`). A `Cut` must carry exactly a `target` and a `tool`.
- `PointCone` is nil. `MatchingFaces` of `decad.Cut` and `decad.Intersect` reaches only the point-cone
  route, and its result denotes the declared match with its effect charged
  into the bounds, not the operation over its inputs.
- Every `OperationWarnings` record is classified as moving no geometry: a
  `CodeChainAllowanceApplied` with no `Change` mechanism, which relaxes a
  gate and moves nothing. Any other record, including a code added later,
  makes the body a leaf. A gap-shifted retry or an embedding reach moved
  accepted geometry, so the result is not the operation over its inputs,
  however small the move.
- An exact result is a `breprecord.Payload`, a `prismrecord.Payload`, a
  `stackedrecord.Payload`, a
  `revolveinset.Payload`, a `revolvebore.Payload` whose tool runs past both ends (`Candidate.Overrun`), a `pipejoin.Payload`
  (`agent-docs/coplanar-contact-design.md` §29.6, §29.7) or a record of round
  bars that cross (`boolchain.BooleanRecord`, `agent-docs/bored-shaft-design.md`)
  with no
  warning that moves geometry, no `PrivateShift`, and a producer with two
  inputs for a `Cut` or at least two for a `Union` or an `Intersect`. The exact
  routes build the regularized operation over those inputs. Where a wall is
  crossed the record holds rounded corners, and its displacement bounds how far
  they lie from the denoted ones, so the set stays the operation itself. §7 or §9
  answers first; it declines a displaced record, and the operands then answer.
  A modify operation is another producer, so a filleted result is a leaf. A
  placement is read through its source (§8.2).

- Point location can also read a full solid Revolve produced by intersecting two bodies. A rounded meridian leaves
  the point to the consumed inputs when the record retains their side origins and the intersection has no operation
  warnings or private shift. The exact operands decide by the rule in §8.3. When they leave the point open,
  the result's mesh supplies the existing fallback.

For a union or intersection of two exact circular prisms whose result has a displaced outline, point location
can first combine the two source readings. An upright circle admits strict signs from outward intervals.
An uncertain sign uses the exact leaf reading. When the operands leave the point open, the result's
displaced outline can still decide it, as at a shared cap.

Every other body is a leaf.

### 8.2 Leaves and placements

A leaf whose payload is a `prismrecord.Payload` is classified by §7, a
stacked prism or a BRep by §9, and a revolve by §10. A leaf those routes do
not decide, and every other leaf, reads undecided. The route reads no leaf's
mesh: that would tessellate each retired operand at `VerifyAll`.

A body made by one `Transform`, `Mirror` or `Copy` is read through its source (`internal/pointquery/moved_location.go`).
The query point is carried back by the exact inverse of the map between the two solids, and the walk goes on at the
source with that rational point. The map comes from the two records:

- An exact record (a BRep, a stacked prism, a prism or shaft with turned holes, a joined pipe) denotes the image of one
  local solid under its placement, read as exact rationals. The moved record differs in the placement alone, so the map
  is the new placement times the inverse of the old one. Both records must be of one type.
- A mesh result denotes the image under the float delta that its vertices were moved by (`facetedrecord.PlacementDelta`).
  A copy that denotes an exact rotation is read by that rotation, and one whose rotation is not kept stays open. So does
  a motion that leaves the held placement as it was although it moved the solid.
- A body with a `PrivateShift`, or with a warning that moves geometry, stays open.
- The map of a recorded mirror must reflect. A `MirroredJoin` is recorded as a mirror too, but it is a union that keeps
  its source's placement, so its map does not reflect and it stays open.

A carried point (`pointquery.queryPoint`) holds an interval for each coordinate and works out its rational coordinates
only when a rounded sign of §7.5 is not certain. The map is kept with the body's reading. A placed prism leaf, such as a
rotated `Copy` operand, is solved through its own held placement (§7.2).

### 8.3 Set algebra

Every operand is a regular closed set. Each operand gives `p` one of four
answers: inside (in its interior), on its boundary, outside (in the interior
of its complement) or undecided (any of the three). Write `A ∧ B` for the
regularized intersection, `¬A` for the closure of the complement, and
`A ∨ B = ¬(¬A ∧ ¬B)` for the union. Then `Intersect(A, B) = A ∧ B`,
`Cut(A, B) = A ∧ ¬B` and `Union(A, B) = A ∨ B`. Complement swaps inside and
outside and keeps the boundary, because a regular closed set and the closure
of its complement share one boundary.

| `A ∧ B` | B inside | B on boundary | B outside | B undecided |
|---|---|---|---|---|
| A inside | inside | on boundary | outside | undecided |
| A on boundary | on boundary | undecided | outside | undecided |
| A outside | outside | outside | outside | outside |
| A undecided | undecided | undecided | outside | undecided |

Union is the complement of the meet of the complements, so its table
follows from the one above with inside and outside swapped:

| `A ∨ B` | B inside | B on boundary | B outside | B undecided |
|---|---|---|---|---|
| A inside | inside | inside | inside | inside |
| A on boundary | inside | undecided | on boundary | undecided |
| A outside | inside | on boundary | outside | undecided |
| A undecided | inside | undecided | undecided | undecided |

| `¬A` | A inside | A on boundary | A outside | A undecided |
|---|---|---|---|---|
| answer | outside | on boundary | inside | undecided |

Proof of each row of the meet table:

- Outside either operand: a ball about `p` misses that operand, so it misses
  `A ∧ B`, which lies in both.
- Inside both: a ball about `p` lies in both interiors, so in the interior of
  `A ∧ B`.
- Inside `A`, on `B`'s boundary: take an open ball `N` about `p` inside
  `A`'s interior. Then `int A ∩ int B ∩ N = int B ∩ N`, so
  `(A ∧ B) ∩ N = cl(int B ∩ N) ∩ N = cl(int B) ∩ N = B ∩ N`, since `N` is
  open and `B` is regular. Near `p` the result is `B`, so `p` is on its
  boundary.
- On both boundaries: two boxes that share one face meet in no volume, so a
  point of that face is outside their meet, while a box met with itself keeps
  the point on its boundary. The answer is undecided.
- Undecided with any answer other than outside: the row's answers differ over
  the three classes the undecided operand may have.

`Intersect` and `Union` records with `k` inputs fold the table left to right;
each step is sound for every class consistent with its inputs, and `∧` and
`∨` are associative. The walk stops a `Union` at the first inside and an
`Intersect` or `Cut` at the first outside, and reads a `Cut`'s tool only when
its target is not outside. These answers hold whatever the remaining operands
are.

The route combines answers by these theorems over exact leaf answers. It
admits no geometry: eligibility is the record and payload facts of §8.1, and
no residual, sampled distance or tolerance takes part. It computes no 2D
answer of its own; the plane-local tests are §7's.

### 8.4 Walk

The walk is depth first over each producer's recorded consumed inputs, in
recorded order (a `Cut`'s target, then its tool). A body is consumed at most
once, so the walk is a tree over the document's finite history. The route
polls the context through a `proofbound.WorkBudget` once per body visited.
An inside, outside or on-boundary answer at the root is returned; undecided
hands the point to §2, whose decided answers agree with §8's because both
are about the same set. A body of exact crossing cylinders holds no mesh, so
`LocatePoint` asks its operands first and builds the mesh only for a point that
they leave open. A refused mesh therefore refuses only such a point.

### 8.5 Verification

- A 30 × 30 × 4 plate united with a 20 mm wide plate copied with a 45° turn
  about the x axis, a mesh result with no warning, answers inside 0.001 mm
  and 1e-9 mm under the flat top face, on that face, and outside 0.001 mm and
  1e-9 mm over it. An identity `Copy` of it gives the same answers. A point on the top face inside the
  turned plate answers inside; one on the turned plate's end face stays
  undecided.
- A 20 × 20 × 8 plate cut by a radius-2 pin through it answers on the pin's
  wall and the plate's top face, and inside or outside 1e-9 mm either side of
  the wall. A point on the bore's rim is on both operands' boundaries and
  stays undecided. The same pin intersected with the plate answers on the
  wall, on the top face inside the pin, and inside or outside 1e-9 mm either
  side of them.
- A `Cut` of the pin through the crossed plates answers through two levels of
  history: on the pin's wall inside both plates, inside or outside 1e-9 mm
  either side of it, and inside 0.001 mm under the top face.
- A quarter pie whose arc end lies 500 ulps off its radius (§7.4), united
  with a box, answers inside 1e-9 mm inside a box face because the box alone
  decides it. On the box face beyond the pie, and 1e-9 mm inside the pie's
  arc beyond the box, the pie's answer is undecided and so is the result.
- The 30 × 30 × 4 plate united with its full-width turned copy shares the
  plates' end faces, takes a gap-shifted retry, and stays undecided on its top
  face and 0.001 mm under it, also after a shift. A `Transform` of the warning-free crossed plates
  stays undecided on the image of the top face and 1e-9 mm under it.
- A shaft with a cross hole, a shaft with a round branch, two joined bars and
  their common part locate clear points and points 1e-9 mm beside one wall with
  no mesh built. A point on both walls builds it (`bore_locate_test.go`).
- A box with a cross hole answers 1e-6 mm either side of its walls and of the hole's wall after a copy, a shift, a turn,
  a mirror, and a second turn. So do the crossed plates after a turn, after an exact copy, and as the target of a later
  `Cut`.
- Unit fixtures move a `Cut` far away, by a turn and by a mirror, in every pair, as a mesh, a BRep and a stack, and read
  1e-9 mm either side of its faces. They leave open a mirrored join, a mirror whose map does not reflect, a gap shift, a
  private shift, a source of another type, a lost motion, and an exact copy whose rotation is not kept.
- Unit fixtures check the meet, union and complement tables of §8.3 for
  every answer, each operation over two overlapping cubes, the
  fold over three inputs, a `Cut` over a `Union`, and each stop, which reads
  no later operand. They decline a point-cone record, a gap shift, an
  embedding reach, an analytic payload, a missing producer record, a
  one-input `Cut`, a mesh operand with no record and a section-displaced prism
  operand; a chain allowance still combines, and a canceled context returns
  its error. They also cut a stacked leaf by a cube and unite a revolve leaf
  with a cube (§9, §10).

## 9. Stacked prisms and stack BReps

A point is classified against an undisplaced stack of slabs
(`pointquery.readStacked`, `pointquery.readStackBrep`) before `LocatePoint`
builds a mesh. Like §7, the route returns a decided answer about the set the
record denotes or hands the point to §2 unchanged.

### 9.1 Admission

Two payloads carry a slab stack:

- A `stackedPrismPayload` (`agent-docs/prism-boolean-design.md` Part S §2.1) denotes
  the union of every slab's regions swept over that slab's interval, carried
  through §7.2's map with its own frame and placement (evaluator §5.1). Its
  interfaces are derived from the slabs, so the route does not read them.
  `SectionDelta` and every slab's `Z0Delta` and `Z1Delta` must be zero, so
  each level is its held float.
- A `brepPayload` that keeps a `Stack` (`agent-docs/prism-boolean-design.md` Part G
  §3 "A1 as a brep", §4.1) is built from exactly the stack's loops at the
  stack's levels, each face within the stack's section displacement of the
  set it denotes. The route requires that displacement and every stack level
  displacement to be zero, at least one face, every face's displacement and
  both level displacements zero, every side-line split's level displacement
  zero, no blend face, no loop band, and no boss or pocket shell band. Unlike
  the BRep's scale conversion, it does not require line-only faces: a curved
  loop reads through §7.3's own gates.
  Then the body is the union of the stack's slabs. The BRep joins each
  junction at one canonical vertex (general-boolean §4.1), so the route also
  requires every stack loop's junctions to close at two equal ends, where
  that vertex is the recorded end. The stack is stated in the reference
  frame: the first face's frame, which the stacked BRep build gives its first
  cap. The route requires that first face to be a planar cap (a region and no
  sweep) and reads §7.2's map with its frame and the payload's placement.

A shell's cup (`cupPayload`, `agent-docs/modify-design.md` Part R §9.1) stores its own two-slab stack, and
`pointquery.readCup` reads that stack where the offset region's displacement and the thickness's conversion
displacement are zero.

A crossing blind cut (general-boolean §3 A7), an opposed-pocket result (A8)
and a class-B result keep no A1 operand stack, and a displaced stack or cup is not its held record; all of them go to
§2 unless the A7 result carries its query-only source prisms. That field is
attached only while the initial BRep body is built, when both inputs and every
result slab contain lines only and both input sections have zero displacement.
It cannot be read as a later Boolean operand. The query route classifies both
source prisms through §7 and combines their exact answers as a regularized Cut.
Displaced levels or any other §7 refusal leave the point to §2. Placement or
another generic BRep rebuild drops the field.

The route checks, reject-only, that the stack has a slab, every slab has a
region, every slab has `Z0 < Z1` exactly, and consecutive slabs share one held
level (stacked §2.2's I3 and I4). A record that fails goes to §2.

### 9.2 Classification

The route solves the plane coordinates `(u, v, z)` of `p` as §7.2 does. Let
`L_0 < … < L_n` be the levels and `c_i` the class of `q = (u, v)` in slab
`i`'s material: §7.3's class against each region, combined by §8.3's union
table. That table holds for regular closed sets in the plane as in space, so
a slab whose regions touch reads undecided where two of them meet.

- `z < L_0` or `z > L_n` is outside.
- `L_i < z < L_{i+1}` reads `c_i`. A ball about `p` short of both levels meets
  slab `i` alone, where the material is the region times an interval.
- `z = L_k` combines `a = c_{k−1}` below and `b = c_k` above, with `a` outside
  at the bottom level and `b` outside at the top level:

| level `z = L_k` | b inside | b on boundary | b outside | b undecided |
|---|---|---|---|---|
| a inside | inside | on boundary | on boundary | undecided |
| a on boundary | on boundary | on boundary | on boundary | on boundary |
| a outside | on boundary | on boundary | outside | undecided |
| a undecided | undecided | on boundary | undecided | undecided |

Proof. Near `p` only slabs `k − 1` and `k` meet a ball about `p`: every other
slab's interval lies a positive distance from `z`. So near `p` the material
is `R_{k−1} × (−∞, z]` together with `R_k × [z, ∞)`, an empty region standing
for a missing slab.

- Inside both: a disk about `q` lies in both regions, and the ball over it
  lies in the material.
- Outside both: a disk about `q` misses both regions, and so the ball over it
  misses the material.
- Inside one and outside the other: `p` is material, and the points straight
  through the level on the outside side are not.
- On `a`'s boundary: `q` lies in `R_{k−1}`, so `p` is material, and points
  `(q′, z − ε)` with `q′` outside `R_{k−1}` lie arbitrarily close to `p`
  outside the material, whatever `b` is. The same holds for `b` above.
- Undecided beside inside or outside: the row's answers differ over the
  classes the undecided side may have.

§7.3's height table is this table with one side outside.

The route polls the context through §7's budget per segment and ring edge
and once per slab region.

### 9.3 Verification

- A 10 mm cube with a radius-2.5 blind pocket answers on the pocket floor,
  inside and outside 1e-9 mm either side of it, inside at the interface level
  in the material, on the foot of the pocket wall, on the wall and 1e-9 mm
  either side of it, outside at the pocket mouth, and on the rim, the top,
  the outer wall and the bottom. The mesh alone leaves the floor and every
  1e-9 mm point undecided.
- A plate under a union-built round boss answers inside at the interface
  under the boss, on the boss foot and the plate top beside it, and on the
  boss wall and 1e-9 mm either side of it.
- Unit fixtures read a bored stack at every level and region class, and a
  prism group whose two squares share a side, which reads undecided on that
  side. The level table is checked for every pair.
- Unit fixtures hand the record to §2 for each stacked gate (a section or
  level displacement, a slab with no region, an empty interval, levels that
  do not meet, no slab, a singular placement) and each BRep gate (no stack,
  a stack or stack level displacement, no face, a loop band, a boss or
  pocket shell band, a face or face level displacement, a blend face, a
  displaced split, an open junction in an outer loop or a hole, a swept or
  restated first face).
- Through §8: a mesh `Cut` of the pocketed cube by a turned pin answers on
  the pocket floor and wall, 1e-9 mm either side of the floor, and inside at
  the interface level. A mesh `Cut` of the flush corner boss BRep by a turned
  pin answers on the shared wall, at the interface and 1e-9 mm either side
  of it, inside under the boss, and on the plate and boss tops and 1e-9 mm
  from them. The leaf reads no mesh, so without §9 these stay undecided. A
  stack BRep's own faces are planar here, so its own mesh is exact and §2
  alone decides it.

### 9.4 Rounded shells of a block

A BRep whose record states a rounded shell of a block (`breprecord.Payload.ProvenShell`, modify-design §8) is read from
that statement: the block `[lo, hi]`, the thickness `t` and the removed faces, in the shell's frame under the record's
placement. No mesh is read. `p` is solved into that frame in exact rational arithmetic (§7.2), and `d²` is its squared
distance from the block.

- `p` beyond the plane of a removed face is outside: every wall ends flush with that plane.
- `d² > t²` is outside and `d² = t²` is on the boundary, on the flat or round outer skin.
- `0 < d² < t²` is inside, or on the boundary where `p` lies on a removed face's plane (the rim).
- `p` in the block is on the boundary where it lies on a kept face's plane, the wall of the cavity, and outside
  otherwise: in the cavity, or in the opening.

Every point is decided. A statement holds only for the faces it was made for, so a record an operation built again takes
the routes above.

Tests locate points on every flat, round and inner face of an open and a closed shelled block, `1e-9` mm either side,
in the cavity, at the opening and on the rim, in place and turned.

## 10. Full solid Revolve

A point is classified against a full solid `Revolve` from its recorded meridian
(`pointquery.readRevolve`) before `LocatePoint` builds a mesh. The route returns a decided answer about the set the record denotes or hands the point
to §2 unchanged.

### 10.1 Admission

The payload must be a `revolvePayload` with `Full` set, no `SurfaceResult`,
zero `SectionDelta`, and a sweep whose two ends denote exactly one turn apart
(`revolveangle.Sweep` with equal `Rad` parts and `Turn` parts exactly one
apart). The resolver records every stated sweep it snaps to full as one turn
(`agent-docs/evaluator-design.md` §6). The resolved axis must carry zero anchor and direction bounds, a zero
radial admission allowance and a zero snap allowance, the axis gates the
exact meridian section reads (`agent-docs/section-design.md`, "Plane through
or normal to the axis of a full Revolve"). A zero direction makes §10.2's
map singular.

Every meridian segment must be a whole line, a whole millimetre circle, or a
whole arc whose `End` lies exactly on `Start`'s radius (§7.3's table without
its line fragments), and every junction must close at two equal ends, so the
meridian is its recorded points. Reject-only, every line end, arc end and
centre, and circle centre must lie on the material side of the axis: its
exact radial coordinate `ρ = d × (P − A)` is not negative, and is either zero
or above the axis frame's `SnapTol`, since the build reads a point that close
as on the axis. Any other record goes to §2.

One reader takes a displaced meridian (`pointquery.readChargedRevolve`): the host of a bore from a flat floor
(`coplanar-contact-design.md` §29.17), and a full Revolve whose Boolean left a charge, as a pair of §29.5 whose radius at
a cut is no float does. No denoted point of that meridian lies farther than the charge `delta` from the recorded one,
both ways, so a point farther than `delta` from every recorded piece off the axis has the recorded meridian's answer, and
a nearer one goes to the operation history or the mesh. The second case also measures (`readMeasuredCharged`), for a
meridian with no blend or arc shift: §6.1's revolve distance, widened as §10.5 widens it. A piece no longer than the
charge has no distance enclosure; its start is measured in its place. Several such solids apart measure as the least of
their distances.

### 10.2 The denoted set

A meridian point `P` at angle `φ` denotes
`T + B·(A3 + W·z + (E0·cos φ + E1·sin φ)·ρ)`, with `z = (P − A)·d` and
`ρ = d × (P − A)` about the axis anchor `A` and direction `d`,
`A3 = O + U·a_u + V·a_v`, `W = U·d_u + V·d_v`, `E0 = V·d_u − U·d_v` and
`E1 = W × E0`, every leaf the held float read exactly. This is the
construction evaluator §6's swept-vertex comparison proves every vertex
against (`revolvemesh.RevolveLift.SweptPointGap`); it holds whether or not
`d` is a unit vector, and whether or not the frame is exactly orthonormal.
The body is therefore `G(S₀)` for the affine map
`G(z, x, y) = T + B·(A3 + W·z + E0·x + E1·y)` and the solid of revolution
`S₀ = {(z, x, y) : (z, √(x² + y²)) ∈ M̂ ∪ M̂′}`, where `M̂` is the meridian
region `M` mapped by `P − A ↦ (z, ρ)` and `M̂′` is its mirror `ρ ↦ −ρ`.

The route solves `G(z, x, y) = p` by Cramer's rule over exact rationals, as
§7.2 solves its map and for §7.2's reason: `W`, `E0` and `E1` are orthogonal
only to rounding. A zero determinant hands the point to §2. `G` is an
affine bijection, so `p`'s class in the body is `(z, x, y)`'s class in `S₀`.
Let `R = x² + y²`. The plane points with axis coordinates `(z, ±√R)` are
`Q± = A + (z·d ± √R·e)/|d|²`, `e = (−d_v, d_u)`, and the map
`P − A ↦ (z, ρ)` is linear and invertible, so classes in `M̂` are classes
of these points in `M`.

`S₀` is symmetric about its axis. A ball about `(z, x, y)` turns about the
axis onto a disk about `(z, √R)` in one meridian half-plane, and `S₀` meets
that plane in `M̂ ∪ M̂′`. So `(z, x, y)`'s class in `S₀` is `Q+`'s class in
`M ∪ M′`, `M′` the mirror of `M` across the axis, and this holds for a point
on the axis too.

The build orients the axis so the meridian lies on its non-negative side
(`revolveaxis.ResolveSide`), and a zero radial admission allowance states
the radial minimum was proven non-negative (evaluator §6). So `M` lies in the
closed half-plane `ρ ≥ 0`, and `M′` in `ρ ≤ 0`.

### 10.3 Classification

- `R > 0`: the answer is §8.3's union of `Q+`'s and `Q−`'s §7.3 classes in
  `M`, because `Q−`'s class in `M` is `Q+`'s class in `M′`. The union table
  holds for any regular closed sets; with `M` on `ρ ≥ 0`, `Q−` lies outside
  it and the answer is `Q+`'s class.
- `R = 0`: `Q = A + z·d/|d|²` is a rational point on the axis. Inside,
  outside and undecided carry over. On `M`'s boundary, the point is inside
  when every boundary piece through `Q` (a ring edge that is not a chord, an
  arc, a circle) is a line with both ends exactly on the axis line, and on
  the boundary otherwise.

Proof of the axis rule. If every piece through `Q` lies on the axis, near
`Q` the boundary of `M` lies on the axis. The open half-disks on either side
then hold no boundary point, and `M` is regular, so one of them lies in `M`'s
interior and `M ∪ M′` holds the whole disk: inside. If a piece through `Q`
leaves the axis, it holds boundary points of `M` with `ρ > 0` arbitrarily
close to `Q`: a line not along the axis leaves it on one side, and a circle
meets the axis line at most twice. Near such a point `M′` is absent, so it
is a boundary point of `M ∪ M′` too, and no disk about `Q` lies in
`M ∪ M′`: on the boundary.

`Q±` has an irrational coordinate. Each coordinate is `r₀ + r₁·s` with
rational `r₀`, `r₁` and `s = √R`. Every §7.3 test is a sign of a polynomial
of degree at most two in the query point's coordinates: a cross product, a
dot product of two offsets, a squared distance less a squared radius, and a
height comparison. With `s² = R` each is `a + b·s` for rationals `a` and
`b`. When `a` and `b·s` have one sign, that is the sign. Otherwise the term
of larger magnitude decides, found by comparing `a²` with `b²·R`, and equal
magnitudes give zero. No square root is formed and no comparison is rounded.

The route polls the context through §7's budget per segment and ring edge.

### 10.4 Verification

- The stepped shaft (r = 10 over z ∈ [0, 20], r = 6 over z ∈ [20, 40] about
  world z) answers on its wall at three angles, inside and outside 1e-9 mm
  either side of it, inside or outside at `(5√2, 5√2, 5)` by the sign of
  `x² + y² − 100` over its held coordinates, on the shoulder and 1e-9 mm
  either side of it, inside at the shoulder level within the neck, on both
  cap centres, and inside on the axis, at the shoulder level and 1e-9 mm
  inside the bottom cap. The mesh alone leaves the wall, shoulder, cap and
  1e-9 mm points undecided.
- A capsule (r = 5 over z ∈ [0, 10] under a hemisphere) answers on the pole,
  1e-9 mm either side of it and of the sphere, and on the equator. A tube
  (r ∈ [4, 10]) answers outside on its axis and on its bore wall. A
  translated shaft answers on its moved wall and cap centre, and a copy turned
  45° about x answers 0.001 mm inside and outside its wall.
- Through §8: the stepped shaft united with a box crossing its wall, a mesh
  result, answers on the shaft wall beside the box and 1e-9 mm either side of
  it, inside on the wall within the box, on the box's end face, on the
  bottom cap centre and inside on the axis.
- Unit fixtures revolve a rectangle and a quarter pie about the plane's v
  axis: walls, an irrational radius, axis points, cap centres, the pole and
  the pie's chord, which falls to §2. A frame turned about z is solved
  through its held axes. A circle touching the axis, which the build refuses,
  reads its axis point on the boundary.
- Unit fixtures hand the record to §2 for each admission gate: a partial
  sweep, a surface result, a section displacement, a radian-stated sweep, a
  turn with a radian part, a derived span, no denotation, each axis bound,
  the radial admission and snap allowances, a negative snap tolerance, a zero
  direction, a singular placement, a line fragment, an open junction, a point
  across the axis, a point inside the snap band and an arc centre across the
  axis.
- `surdSign` is checked against agreeing terms, vanishing terms, opposed
  terms of either larger magnitude and exact cancellation, and the surd
  point's tests against a rational point where `R` is a square.

### 10.5 A rounded junction blend

A fillet or chamfer on a meridian junction can round its new coordinates, and `Payload.BlendDelta` bounds how far
the recorded meridian then lies from the asked one. This holds for a full turn and for a partial one (§11). A record
reading keeps its answer only where the query's meridian points lie farther than `BlendDelta` from every recorded
piece off the axis that the blend moved. `Payload.BlendHeld` lists the unmoved segments: a wall the rewrite copied, or
a line whose new ends lie exactly on its old line. An exact wall so keeps its boundary answers; a nearer point is undecided and goes to the mesh, whose bounds charge the same figure. A distance
read off the record is widened by twice `BlendDelta`.

A prism with turned holes answers the distance of such a point off a hole's tool. The moved wall that leaves it open
lies within `BlendDelta` of the part's boundary, so the distance is at most twice the sum of `BlendDelta` and the
point's distance to that wall, and at least zero (`RoundedClosest`).

## 11. Partial turns and sweeps

A solid `Sweep` along one line or a full circle is read as its prism (§7) or full revolution (§10). This section reads a
partial solid `Revolve`, a sweep along one arc, and a composite sweep of lines and arcs. Its answers rest on rounded signs
(§7.5). There is no exact query behind a turn, so a sign that is not certain leaves the point to §2.

### 11.1 Admission

- The section is made of whole lines, whole circles and whole arcs, and every junction closes at two equal ends. Its
  displacement is zero.
- A turn is rigid in its plane's own coordinates, which the held `U`, `V` and `U × V` carry into the world exactly as §10.2
  states, so a tilted plane needs no more. A composite mixes turns with prisms, whose normal is the held `N`, and its
  frames follow each other by turns in the world. Its held axes must be exactly orthonormal: `U·U = V·V = 1`,
  `U·V = 0`, `U × V = N` over rationals.
- A turn is less than a full one, its section lies strictly on one side of the axis (`RadialLower > 0`), and the radial
  admission and snap allowances are zero. The axis may carry its bounds `AUBound`, `AVBound`, `DUBound` and `DVBound`:
  they widen the ranges of its numbers.
- The sine of the turn's angle has a certain sign, which tells whether the turn is wider than a half, or the turn is
  exactly a half.
- A composite's path is carried again from its first section (`sweeptransport`). Every frame on it must be exact. Each run
  must hold exactly the frame of its path point, the one section and the one placement, and what the path's own record
  gives there (`sweeprecord.SpanPayload.Follows`): the levels of a line, the axis and both angles of an arc. A bend that
  turns against the path and an axial run (`agent-docs/sweep-design.md` §19) are refused.

The last test proves each joint. A run that starts in a section and moves as the path's record says ends in the frame carried
to the next path point, and the next run holds that frame exactly, so both end in one and the same section. A small gap
between two computed discs would prove nothing. A record with a run moved by one step of a float, a shorter line or a
smaller turn is left to §2.

### 11.2 A turn

`(u, v, y)` are the point's coordinates in the section's plane and along its normal. With the axis `(A, d)`, `|d| = 1` and
the section on its left, `x = d × ((u, v) − A)` is the distance of the point's foot from the axis and `ρ = √(x² + y²)` the
point's own. The turn carries the section point `(u, v) + (ρ − x)·(−d_v, d_u)` through the point. For `x > 0`, `ρ − x` is
read as `y²/(ρ + x)`, which keeps the range narrow near the section's plane. §7.3 classifies the section point.

A point is past the end at angle `φ₀` when `y·cos φ₀ − x·sin φ₀ ≥ 0`, and before the end at `φ₁` when
`x·sin φ₁ − y·cos φ₁ ≥ 0`. A turn up to a half holds the points that pass both tests, a wider one those that pass either.
The sines and cosines are the enclosures of the denoted angles.

### 11.3 A composite

Run `i` lies between the planes of the sections `i` and `i + 1`. The sign of the point's height over each plane is exact:
it is read in rounded numbers first and by the exact map where that is not certain. These signs take the place of §11.2's
angle tests. A straight run asks §7.3 at `(u, v)`, exactly where the rounded signs are not certain.

A run's class counts its two sections as part of its interior where they are joints. That is sound for the union: both
neighbours hold the whole section, and their material lies on opposite sides of it near it. Hence:

- a point inside any run is inside;
- a point outside every run is outside;
- a point on the wall of one straight run, off its sections, and outside all others is on the boundary, and so is a point
  on the open end of a straight run;
- the rim of a joint, the end of a bend and every other point go to §2.

### 11.4 A path built beside the given one

A sweep along rounded numbers (`agent-docs/sweep-design.md` §3.6), such as a line and a bend of 37°, records the
distance `D` within which each piece of the stated body differs from the built one: a point farther than `D` outside a
built piece is outside the stated piece, and a point farther than `D` inside one is inside it.
`pointquery.readRoundedSweep` reads each built piece in its own held frame: a line as its section and its length, a bend
as §11.2's turn. The pieces share no exact section, so the joints of §11.3 are not used. The point's coordinates in a
piece's frame are widened by `2·D` each, so a point with enough clearance is decided; the undecided band is no sharp
distance, as a corner of that box lies `2·√3·D` from the point, plus rounding. The point is inside where that box lies inside one piece, outside where it lies
outside all of them, and goes to §2 otherwise, so no point is on the boundary. This route also reads a single rounded
line or bend. A single rounded line also measures: §6.1's distance off the built prism, with the placed `D` added to each
side of the interval and to the distance by which the nearest point may miss. The path's `Off.Distance` is that of the unplaced record; the point is carried back through the placement
before it is widened.

### 11.5 Verification

- A bored pipe of three lines and two bends answers in its bore, its wall and outside, 1e-9 mm either side of each wall, in
  every run, exactly at each joint and 1e-15 and 1e-9 of a run beside it, and on a copy turned about a skew axis. Points
  on its open ends, on its wall and in its bore wall read the boundary. No mesh is built. The expected answers come
  from the pipe's centre line.
- The pipe joined to a plate answers through §8.
- Single bends from 37° to 323°, a half turn among them, and bends whose section lies across the axis from the path answer
  1e-9 rad either side of both ends. So do rings turned to both sides of their sketch by degrees and radians, also in a tilted plane whose held axes are not exactly
  orthonormal.
- A pipe is not read by this route when its last run is moved by one step of a float, a line is one step shorter, or a bend
  has a smaller angle or another axis.

## 12. Coils

A `Coil` denotes the image of its closed section `Ω` under `agent-docs/helix-design.md` §3's screw map
`Φ(ρ, ζ, θ)`, `θ ∈ [0, 2π·turns]`, in the plane's own coordinates, lifted by the held `U`, `V` and `N` (its §5.3). The route
reads the section, axis, pitch, turns and hand from the record. It reads no held facet, so it needs neither a mesh nor the
crossing audit that `Verify` runs. Its answers rest on rounded signs (§7.5), and a sign that is not certain leaves the
point to §2. A section test that fails because the point is level with a corner is asked once more with heights counted
along a slanted direction (`profileRing.locateRounded`): how often a loop winds about a point does not depend on that
direction. §11's turns do the same.

**Admission.** The section is made of whole lines, whole circles and whole arcs whose every junction closes at two equal
ends. The axis may carry its bounds, which widen the ranges of its numbers.

**Classification.** The point goes into the plane's coordinates by the exact inverse of the held map. Its height `h` along
the axis, its distance `ρ` from it and the angle's share `t` of a turn come as ranges. Every `(ρ, h − pitch·τ)` with
`τ = t + m`, `m` whole, screws onto the point at the turn `τ`, and no other place does. A range that certainly lies outside
`[0, turns]` drops the place. §7.3 classifies each of the others. Only the few `m` that bring the height into the section's
own reach are tried.

- The point is inside when one place is inside `Ω` and strictly between the ends. `Φ` has the Jacobian `ρ > 0`, so it
  carries a neighbourhood of that place onto one of the point.
- The point is outside when no place lies in `Ω` with `τ ∈ [0, turns]`. The coil is closed and the point is not on it.
- Every other point goes to §2.

Neither answer needs `Φ` to meet no point twice.

**The angle.** `turnOf` divides the smaller coordinate by the larger, subtracts the nearest of 17 table angles
`atan(k/16)`, and sums the alternating series of the rest, below 1/16, over eight terms. The first dropped term bounds the
remainder. The table and `1/2π` come from `proofbound`'s rational enclosures. The result is a range less than 2⁻⁴⁹ of a turn
wide for an exact point. The branch of the angle runs from −3/8 to 5/8, so a range about any axis direction is one piece.

**Verification.** A coil of a triangle answers 1e-3, 1e-6 and 1e-9 mm either side of each wall at twelve angles, for both
hands, both senses of the axis, from 0.4 to 3.3 turns, in a tilted plane and on a placed copy, 1e-9 of a turn either side of
both ends, and on the axis. The expected answers come from the screw formula. `turnOf` is compared with
`proofbound.Atan2Interval` over all directions and beside each table step.

## 13. Blended face edges

A `Fillet` or `Chamfer` along edges of a planar face, whose walls leave the face square to it, takes a wedge from the body or
fills a concave corner with one. The result denotes the receiver less, or joined with, those wedges
(`internal/pointquery/blend_location.go`). The receiver is read by its own record, and each wedge by one plane distance.

**The record.** A capblend payload states its prism and its chamfered loops, so it is read as it is. Every other result is a
BRep, whose blended faces do not name the receiver. The blend keeps the receiver's record and the wedges on it
(`breprecord.BlendSource`, `PointQueryBlend`), where it did nothing else (`internal/brepmodify/cap_wedge.go`):

- On a prism, every selected edge lies on a cap. The edges may be whole loops or some of a loop's segments.
- On any other exact record, the selection is complete loops that share no edge.
- The setbacks are exact, the two of a chamfer are the caller's one distance, and the receiver's record has no section
  displacement, inset rim or carrier charge.

A rebuild and a placement drop it. A moved result is read through its source (§8.2).

**Admission.** The receiver's record is one this document reads. The face's level is exact, its region reads by §7.3, and
the blended loop closes at every junction. A part of a loop holds straight edges alone, and just one of the two points
beside the middle of each lies in the face, which tells the side of the material.

**The wedge.** Let `s` be the setback along the wall, `c` the one along the face, and `t` the height left from the point to
the end of the band on the wall, from 0 to `s`. Every level curve of the band is an exact offset of the blended edges
(`agent-docs/modify-design.md` Part L), at the distance

- `a(t) = c·t/s` for a chamfer, and
- `a(t) = r − √(r² − t²)` for a radius `r = s = c`.

A point is in the wedge when its foot is in the face's region and its distance `d` in the plane from the blended edges is
less than `a(t)`. It is on the band when `d = a(t)`. `RequireBandReach` and the closure of the built body keep the band clear
of every other edge of the face. A point in the face's plane, or in a wall under a blended edge, counts as in the wedge
where the wedge meets it: on the other side of that face the receiver has no material, and where the wedge fills a corner
it has nothing else. §8.3's algebra then gives the answer.

**Some edges of a loop.** A point is in the wedge when its foot lies between the ends of a blended edge, on the material side,
nearer than `a(t)`. It is outside when it is farther than `a(t)` from the line of every blended edge. A point beyond the end
of an edge and near its line goes to §2, because the neighbour's wall shapes the band there.

**Signs.** The rounded test compares `d²` with `a(t)²` in intervals, with §6.1's distances. The exact test needs no root for a
straight edge: `d < a(t)` is `d² < (c·t/s)²`, or `d < r` with `4·r²·d² < (d² + t²)²`. For a circle or an arc of rational
radius `R`, `d = |√w − R|`, and each comparison is the sign of `a + b·√w` (§10.3). An arc of any other radius has rounded
signs only.

**Verification.** Unit fixtures blend a disc, a bored plate, an L, an oblique four-sided face and a face with an arc, by a
chamfer, a steep chamfer and a round, whole and along one edge, in a turned placement. 3000 points each, most of them
1e-7 mm off the band, agree with the formula, and so do the exact tests alone. Points on the faces, the wall and the band
of an unmoved plate answer on the boundary, one with a 3-4-5 round. A filled corner between a plate and a boss answers in,
on and beyond the fillet. Through the public API, a cylinder with rounded and chamfered rims, a box with one and with two
rounded edges and a boss with a rounded root answer 1e-6 mm either side of every face, after a turn and after a later `Cut`.

### 13.1 An end rim of a bored shaft

`Chamfer` or `Fillet` of one end rim of a bored round shaft (bored-shaft design)
returns a mesh with checks left to `Verify`, so it keeps a `RimShaft` record for
point queries: the shaft, each bore's tool, the end and the setback. The body is
the shaft less the rim's wedge and less each bore.

| Condition | Rule |
|---|---|
| Receiver | A whole shaft with bores: no other solid it is a wall of, no pipe, no union. |
| Selection | One edge, the shaft's circle at a cap, its two faces carrying the shaft's own wall and cap origins. |
| Size | One exact setback or radius, below the shaft's radius and height, with no tangent chain. |
| Clearance | Each bore's two end centres, less its radius and the placement errors, lie past the setback along the shaft's axis. |
| Owner | Only the body the record was made for reads it. A copy or a moved body reads its own routes. |
| Checks | A check of the body that has failed withdraws the record. A check not yet run does not. |

The record decides locations only. It measures no distance.
