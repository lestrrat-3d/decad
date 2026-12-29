# Mesh surface boundary-distance design

This design specifies the planned mesh surface API and its internal kernels.

### Contract

This section is the contract that Task 1 transcribes into `agent-docs/mesh-surface-design.md`. Row IDs are stable.

#### Representation (S)

| ID | Rule |
|---|---|
| S1 | A `MeshSurface` is an immutable snapshot of vertices, triangles and a displacement bound `b` (millimetres). It stands for an unknown surface Σ: every point of Σ lies within `b` of the triangle set, and every point of the triangle set lies within `b` of Σ (two-sided Hausdorff bound). A reading named "mesh" is about the triangle set; every other reading is about Σ. |
| S2 | The triangle set is a point set. A triangle with a nonzero exact normal is its closed triangle. A zero-area triangle whose three corners are equal is that point. Any other zero-area triangle is the closed segment between its two corners at the greatest exact distance. Winding, closure, manifoldness and self-intersection are not read: open, closed, non-manifold and self-crossing meshes are accepted. |
| S3 | `NewMeshSurface(ctx, m)` copies `m`'s vertices and triangles; `b = m.Bound()` at any verification level. `NewMeshBodySurface(ctx, m, bound)` copies `m`'s vertices and triangles; `b = bound`, a caller claim decad does not check. Zero means the triangles are Σ. |
| S4 | No accessor exposes vertices, triangles or indices. |
| S5 | `Bounds()` is the box of the corners that triangles use (a vertex no triangle uses is not in the point set), with `Bound = b` and `Exactness = Exact` iff `b == 0`. Σ lies within that box widened by `b` on every side. |
| S6 | A nil context, `*Mesh` or `*MeshBody` is `ErrDegenerate`. More triangles than `math.MaxInt32` is `ErrUnsupported`. `bound` must be `units.Length` (`ErrUnitKind`), finite (`ErrNotFinite`) and not negative (`ErrNegativeMagnitude`). A canceled context returns its error. |
| S7 | Every method is safe for concurrent use on one value. No method mutates the value or a shared cache; per-call scratch only. |

#### Guarantees (G)

| ID | Rule |
|---|---|
| G1 | Every triangle-set distance `d` (pair, point, point set) is the exact minimum over the S2 point sets, computed over the float coordinates read as dyadic rationals. No tolerance, epsilon or margin enters any decision. |
| G2 | `MeshDistance` publishes `d`: the exact `d²`, its square root enclosed by `proofbound.IntervalSqrt(proofbound.PointInterval(d²))`, published by `pointquery.RatIntervalMeasurement`. It is `Exact` when `d` is a float. |
| G3 | `Distance` charges the bounds. With `D` the distance between Σ_A and Σ_B: `max(0, d − bA − bB) ≤ D ≤ d + bA + bB`, by the triangle inequality and S1's two-sided bound. For a point or point-set query, `bB = 0`. The published interval is `[max(0, dLo − bA − bB), dHi + bA + bB]` in exact rationals, where `[dLo, dHi]` is G2's root enclosure, published by `RatIntervalMeasurement`. |
| G4 | `MeshSurfaceDistance.Lower()` is `max(0, RatFloatDown(Value − Bound))` of `Distance`, computed in exact rationals. It never exceeds G3's lower end. It is a proven bound, as `Mesh.Bound()` and `OffSurface` are, not a fourth bounded result: it carries no `Exactness` because it is a one-sided limit derived from `Distance`, which carries one (`agent-docs/api-design.md` §5.3's three bounded results stay three). Precedent: `SectionClearance.Lower`. |
| G5 | `ProveFartherThan(ctx, other, c)` returns true iff `d² > (c + bA + bB)²`, compared exactly in rationals. True proves `D > c`. False means the triangle sets come within `c + bA + bB`; it proves neither `D ≤ c`, contact nor interference. The answer depends only on the float inputs. It may differ from `Distance(...).Lower() > c` only where `Lower` lost a rounding step. |
| G6 | Witnesses: `A` is on the receiver's triangle set (or is the query point), `B` on the other's. Both are exact points rounded to the nearest floats (`roundPoint`); `OffSurface` is the larger rounding distance, rounded up. Among all candidates at the least `d`, the witness is the one whose exact `(A, B)` is lexicographically smallest over A.x, A.y, A.z, B.x, B.y, B.z, so it does not depend on triangle or vertex order. Witnesses are triangle-set points, not Σ points. |
| G7 | These are boundary distances. A surface inside a closed surface reads its positive gap to the enclosing boundary, where `MeshBody.Clearance` reads zero. No query reads containment. |
| G8 | `s.Distance(ctx, s)` (same pointer) is zero, `Exact`, for both measurements, with `A = B` = the lexicographically smallest corner that a triangle uses. `s.ProveFartherThan(ctx, s, c)` is false. Two distinct values built from one mesh are not special-cased. |
| G9 | More exact simplex-pair evaluations than `proofbound.MaxFacetPairTestsPerCall` in one pair query is `ErrUnsupported` wrapped by `proofbound.WithWorkLimit` with resource `"mesh surface pairs"`. More exact point–simplex evaluations than the same constant in one point or point-set query is the same, with resource `"mesh surface points"`. |
| G10 | A nil context, receiver or `other` is `ErrDegenerate`. `c` passes `sectionrecord.MagnitudeIn(c, units.Length, units.Millimeter, "the distance")` (wrong kind `ErrUnitKind`, nonfinite `ErrNotFinite`, negative `ErrNegativeMagnitude`). A canceled context returns its error; queries check it on entry and every 256 heap pops. A result whose measurement is not finite is `ErrUnsupported`. |

#### Points (P)

| ID | Rule |
|---|---|
| P1 | `DistanceToPoint(ctx, p)`: `p` finite, else `ErrNotFinite`. `A = p`; `B` is the nearest triangle-set point (G6 tie-break with `A` fixed). |
| P2 | `LeastDistanceToPoints(ctx, points)`: at least one point (`ErrDegenerate`), at most `math.MaxInt32` points (`ErrUnsupported`), every point finite (`ErrNotFinite`, naming the first bad index). Its reading equals `DistanceToPoint` at the point that attains the least distance, field for field, with G6's tie-break over `(A, B)` across all points. Points are read as given; there is no shift argument. |
| P3 | Query points carry no bound. A caller whose points stand for another surface charges that surface's bound itself. |

#### Transforms (T)

| ID | Rule |
|---|---|
| T1 | `Transformed(ctx, t)` returns a new value. `!t.IsValid()` is `ErrDegenerate`. Each vertex becomes `t.Apply(v)` (r3's float evaluation). A nonfinite result is `ErrNotFinite`. Triangle order and box-tree topology are kept; only boxes are refit, so it costs one pass over vertices and nodes. Simplex classification (S2) is recomputed on the new vertices. |
| T2 | The result stands for `QΣ + t₀`, where `M` is the exact linear part of `t` (`massmoment.PlacementRotation`), `Q` is the orthogonal polar factor of `M`, and `t₀ = t.Translation()`. A reflection is accepted. Distances between surfaces transformed by one `t` are therefore Σ distances under one rigid motion. |
| T3 | New bound `b' = RatFloatUp((1 + 2e)·b + √3·e·R + √3·ε)`, computed in exact rationals, where `e = massmoment.MapChargeOf(M).Stretch` (the entrywise absolute sum of `MᵀM − I`, rounded up); `R` = the largest absolute coordinate of any corner a triangle uses; `ε = 2⁻⁵⁰·(max_i Σ_k \|M_ik\|·R + max_i \|t₀_i\|) + 2⁻¹⁰⁷⁰`. √3 enters as the exact rational upper bound `1732051/1000000`. |
| T4 | T3 derivation, recorded in the design doc. (a) Every eigenvalue of `MᵀM` lies in `[1−e, 1+e]` (`MapCharge` doc), so each singular value σ satisfies `\|σ − 1\| ≤ e` and `‖M‖₂ ≤ 1 + e`. (b) `\|Qy − My\| ≤ e\|y\|`; points of Σ satisfy `\|y\| ≤ √3·R + b`; so `H(QΣ + t₀, MΣ + t₀) ≤ e(√3R + b)`. (c) `H(MΣ + t₀, MT + t₀) ≤ (1 + e)b`, `T` the triangle set. (d) `r3.Transform.Apply` evaluates each coordinate as three rounded products and three additions, so each coordinate's error is at most `γ₄(Σ_k\|M_ik v_k\| + \|t₀_i\|) + 6·2⁻¹⁰⁷⁵ ≤ ε`; the rounded triangle set is within `√3·ε` of `MT + t₀` because each point is the same convex combination of corners. Sum: `(1+2e)b + √3eR + √3ε`. |
| T5 | `MapChargeOf` refusing (defect ≥ 1/2) is returned unchanged (`ErrUnsupported`). |
| T6 | Chaining `Transformed` accumulates bounds. The doc comment tells callers to transform the base value once with the composed transform. |

### Public API

File `mesh_surface.go` (root package). Doc comments are part of the contract; the implementer may reflow them but
keeps every stated rule.

```go
// MeshSurface is a triangle set read as a point set, with a displacement bound, for boundary-distance
// queries (agent-docs/mesh-surface-design.md). It stands for an unknown surface whose points all lie within
// Bound of the triangles, and whose triangles' points all lie within Bound of it. A triangle with area is
// its closed triangle; a zero-area triangle is the segment between its two farthest corners, or a point
// when its corners coincide. Winding and closure are not read, so open, closed and self-crossing meshes
// are accepted. It answers boundary distance, not region clearance: a surface inside a closed one reads
// its gap to the enclosing boundary, where MeshBody.Clearance reads zero.
//
// A MeshSurface is immutable and safe for concurrent use. It exposes no triangles or indices. Calling
// Bound or Bounds on a nil *MeshSurface panics.
type MeshSurface struct {
	_ noCopy
	s *pointquery.Surface
}

// NewMeshSurface snapshots m's vertices and triangles. Its Bound is m.Bound(), which holds at every
// verification level. A nil context or mesh is ErrDegenerate, more triangles than an int32 indexes is
// ErrUnsupported, and a canceled context returns its error.
//
// NewMeshSurface reads m's private node data (m.n.Vertices, m.n.Triangles, m.n.Bound), which only this
// package holds, and passes copies to pointquery.NewSurface.
func NewMeshSurface(ctx context.Context, m *Mesh) (*MeshSurface, error)

// NewMeshBodySurface snapshots m's vertices and triangles with the caller's displacement bound: a claim,
// which decad does not check, that the surface the caller means lies within bound of the triangles and the
// triangles within bound of it. Zero reads the triangles as the surface. bound must be a Length
// (ErrUnitKind), finite (ErrNotFinite) and not negative (ErrNegativeMagnitude). A nil context or mesh body
// is ErrDegenerate, and a canceled context returns its error.
//
// NewMeshBodySurface reads m's private vertices and triangles, which only this package holds, and passes
// copies to pointquery.NewSurface.
func NewMeshBodySurface(ctx context.Context, m *MeshBody, bound units.Value) (*MeshSurface, error)

// Bound returns the displacement bound, in millimetres.
func (s *MeshSurface) Bound() units.Value

// Bounds returns the box of the corners the triangles use. Its Bound is the displacement bound, so the
// surface lies within the box widened by Bound on every side; it is Exact when the bound is zero.
func (s *MeshSurface) Bounds() Box

// Transformed returns the surface moved by the rigid motion t: the image under the orthogonal polar factor
// of t's linear part, then t's translation. Every vertex is mapped by t.Apply. The new Bound adds the
// rounding of that evaluation and t's departure from orthonormal (agent-docs/mesh-surface-design.md T3), so
// it is at least s.Bound(). Triangle order and the box tree's shape are kept and only boxes are refit, so a
// surface sampled at many poses costs one pass per pose. Transform the original surface by a composed
// transform rather than chaining calls: each call adds its rounding to the bound.
//
// An invalid t is ErrDegenerate, a vertex that leaves the float range is ErrNotFinite, a nil context is
// ErrDegenerate and a canceled context returns its error.
func (s *MeshSurface) Transformed(ctx context.Context, t r3.Transform) (*MeshSurface, error)

// Distance returns the least distance between the two surfaces' boundaries. MeshDistance is the exact
// distance between the triangle sets; Distance charges both bounds, so the true distance lies within it.
// A and B are the lexicographically smallest exact pair attaining MeshDistance, A on s and B on other.
// s.Distance(ctx, s) is zero. A nil context or other is ErrDegenerate. More exact pair tests than
// decad's per-call ceiling is ErrUnsupported carrying the work counts. A canceled context returns its error.
func (s *MeshSurface) Distance(ctx context.Context, other *MeshSurface) (MeshSurfaceDistance, error)

// ProveFartherThan reports whether the surfaces are proven farther apart than distance: whether the exact
// distance between the triangle sets exceeds distance plus both bounds. It decides exactly and stops at the
// first triangle pair that comes within that limit, so it is cheaper than Distance. False is inconclusive:
// it proves neither that the surfaces are within distance, nor contact, nor interference. distance must be
// a Length (ErrUnitKind), finite (ErrNotFinite) and not negative (ErrNegativeMagnitude). Errors otherwise
// follow Distance.
func (s *MeshSurface) ProveFartherThan(ctx context.Context, other *MeshSurface, distance units.Value) (bool, error)

// DistanceToPoint returns the distance from p to the surface. MeshDistance is the exact distance to the
// triangle set and Distance charges the bound. A is p and B the nearest triangle-set point. A nonfinite p is
// ErrNotFinite; other errors follow Distance.
func (s *MeshSurface) DistanceToPoint(ctx context.Context, p r3.Vec) (MeshSurfaceDistance, error)

// LeastDistanceToPoints returns the least distance from any of points to the surface: the DistanceToPoint
// reading of the point that attains it, with A that point. Among equal distances the lexicographically
// smallest (A, B) wins. No points is ErrDegenerate and a nonfinite point is ErrNotFinite; other errors
// follow Distance.
func (s *MeshSurface) LeastDistanceToPoints(ctx context.Context, points []r3.Vec) (MeshSurfaceDistance, error)

// MeshSurfaceDistance is a boundary distance read by a MeshSurface query.
type MeshSurfaceDistance struct {
	// Distance encloses the distance between the surfaces the meshes stand for: the triangle-set distance
	// widened by both displacement bounds (by the one bound for a point query) and its rounding.
	Distance Measurement
	// MeshDistance is the exact distance between the triangle sets (or from the point to the triangle
	// set), published as the nearest float with its rounding as the bound.
	MeshDistance Measurement
	// A and B attain MeshDistance, in millimetres, rounded from exact points: A on the receiver's triangles
	// or the query point, B on the other's triangles. They are triangle-set points, not surface points.
	A, B r3.Vec
	// OffSurface is how far A or B can lie from its exact point: the rounding alone.
	OffSurface units.Value
}

// Lower returns the smallest distance the reading allows: Distance less its Bound, rounded down, and not
// below zero. A gap is certified when Lower is positive. ProveFartherThan decides a threshold exactly and
// can prove a gap that Lower misses by one rounding.
func (d MeshSurfaceDistance) Lower() units.Value
```

No new error sentinels. No change to `Mesh`, `MeshBody` or `MeshClearance`.

### Internal kernels (`internal/pointquery`)

New exported internal surface (the implementation reviewer checks it):

```go
// surface.go
type Surface struct { /* unexported fields below */ }
func NewSurface(ctx context.Context, verts []r3.Vec, tris [][3]int, bound float64) (*Surface, error)
func (s *Surface) Bound() float64
func (s *Surface) Box() (lo, hi r3.Vec)

// SurfaceReading is one query's result; the root adapter maps it field for field.
type SurfaceReading struct {
	Distance     measurement.Measurement // G3
	MeshDistance measurement.Measurement // G2
	A, B         r3.Vec                  // G6
	OffSurface   float64                 // millimetres, G6
}

// surface_distance.go
func SurfaceDistance(ctx context.Context, a, b *Surface) (SurfaceReading, error)
func SurfaceFartherThan(ctx context.Context, a, b *Surface, distance float64) (bool, error)

// surface_points.go
func (s *Surface) PointDistance(ctx context.Context, p r3.Vec) (SurfaceReading, error)
func (s *Surface) LeastPointDistance(ctx context.Context, points []r3.Vec) (SurfaceReading, error)

// surface_transform.go
func (s *Surface) Transformed(ctx context.Context, t r3.Transform) (*Surface, error)
```

Internal errors use `decaderr` sentinels (the root re-exports the same values, `errors.go`). Internal inputs are
`float64` millimetres; only the root validates `units.Value`.

#### K1 Box tree extraction (Task 2)

- Move the tree half of `buildDistanceIndex` into `box_tree.go`:
  `type boxTree struct { nodes []distanceNode; order []int32; boxLo, boxHi [][3]float64 }`,
  `func buildBoxTree(verts []r3.Vec, tris [][3]int) boxTree` (the lo/hi/mid computation, `order` init, `buildNode`,
  slot boxes), and `func (t *boxTree) buildNode(lo, hi, mid [][3]float64, start, end int) int32` (body unchanged).
- `distanceIndex` embeds `boxTree`, so `ia.nodes`, `ia.order`, `ia.boxLo` in `mesh_clearance.go` keep compiling.
  `buildDistanceIndex` keeps its checks and calls `buildBoxTree`. No behavior change.
- Task 6 adds `func (t boxTree) refit(verts []r3.Vec, tris [][3]int) boxTree` in `box_tree.go`: same `nodes`
  topology and `order`, new slot boxes from `verts`, node boxes recomputed from the last node to the first
  (`buildNode` appends a parent before its children, so every child index exceeds its parent's). Pattern ref:
  gallery `rotate.go` refit loop. It lands with its only caller so lint's `unused` check never fires.

#### K2 Simplex classification and kernels (Task 3)

- `type simplexKind uint8` with `simplexPoint`, `simplexSegment`, `simplexTriangle`;
  `type simplex struct { kind simplexKind; v [3]int32 }` (point: `v[0]`; segment: `v[0]`, `v[1]`; triangle: all).
- `classify(verts []r3.Vec, tri [3]int) simplex`: `normalNonzeroFloat` true → triangle; else `degenerateTriangle`
  false → triangle; else all three corners equal (float compare is exact) → point; else the corner pair with the
  largest exact squared distance (`dot(subtract(..))` over `exactVec`), first pair in order (0,1),(1,2),(2,0) on ties.
- `simplexPairNearest(s, t [3]ratVec, ks, kt simplexKind, boxesDisjoint bool) (pairWitness, error)`, `s`'s point
  first:
  - triangle–triangle: `trianglePairNearestWithDisjointBoxes`.
  - triangle–segment (either order; swap the witness for segment–triangle): unless `boxesDisjoint`,
    `segmentTriangleHit` → distance 0 at the hit. Otherwise the best of: each segment end to the triangle
    (`triangleNearest`), the segment against each triangle edge (`segmentPairNearest`).
  - triangle–point: `triangleNearest`. segment–segment: `segmentPairNearest` (both lengths positive by S2).
  - segment–point: `segmentNearest`. point–point: the squared difference.
  - Every candidate compares with `pairWitness.better`, so G6 holds within the pair.
- `pointSimplexDistance(p proof.DyV3, ...) dyFraction` for the point-query fast path: triangle →
  `triangleDistanceFraction`; segment → `segmentDistanceSquared`; point → squared difference as a fraction with
  denominator 1. `pointSimplexNearest(p ratVec, ...) (*big.Rat, ratVec, error)` for feet: `triangleNearest`,
  `segmentNearest`, or the point.

#### K3 Surface construction (Task 3)

- `Surface` fields: `verts []r3.Vec`, `exact []proof.DyV3`, `tris [][3]int`, `simplices []simplex` (parallel to `tris`), `tree boxTree`,
  `bound float64`, `lo, hi r3.Vec` (corner box), `smallest r3.Vec` (lexicographically smallest used corner, for G8).
- `NewSurface` takes ownership of `verts` and `tris` (the root passes copies). It refuses: no triangle
  (`ErrDegenerate`), `!distanceIndexFits` (`ErrUnsupported`), an index out of range (`checkTriangleIndices`), a
  nonfinite vertex (`ErrNotFinite`), a negative or nonfinite bound (`ErrDegenerate`). It polls `ctx` every 4096
  triangles. It stores each vertex as exact dyadics once; point queries reuse them and convert only tie corners to rationals.

#### K4 Pair distance (Task 4)

- `SurfaceDistance` follows `closestTrianglePair` (`mesh_clearance.go`): min-heap of node pairs on `boxPairLower`;
  stop when `top.lower > bestUpper`; at a leaf pair skip a slot pair whose `boxPairLower > bestUpper`; else count
  the evaluation (G9), call `simplexPairNearest(..., triangleLower > 0)`, keep `w.better(best)`,
  `bestUpper = proofbound.RatFloatUp(best.distance)`. Lazy exact vertices per call (`newLazyVertices`). `a == b`
  short-circuits to G8. Strict `>` pruning keeps every tying pair.
- Two triangles with a positive box lower bound go through `trianglePairWithin` (`mesh_clearance.go`) in place of
  `simplexPairNearest`, with `bestUpper` as the cutoff. It orders the fifteen feature candidates by float distance
  and skips one that a float axis proves farther than the cutoff or than a candidate already evaluated, so ties are
  evaluated exactly and the witness is the one `simplexPairNearest` gives. An empty or farther witness leaves `best`
  unchanged. The pair still counts toward G9. Pairs with overlapping boxes, pairs with a point or segment, and
  `SurfaceFartherThan` call `simplexPairNearest`.
- A leaf pair first drops every slot of one leaf whose `boxPairLower` to the other leaf's box exceeds `bestUpper`.
  A slot box lies inside its leaf's box, and `boxPairLower` never exceeds the exact squared distance of the boxes it
  is given, so every triangle pair in the dropped row or column lies farther than `bestUpper` and cannot decide the
  result. `bestUpper` never grows, so a dropped slot stays out for the rest of the leaf pair. The slot-pair bound
  itself can fall one rounding step below the leaf bound when a gap squares to a subnormal or zero, so a dropped
  pair is not always one the slot test would skip; such a pair skips an exact evaluation the search would have
  counted toward G9's ceiling, and changes no verdict or witness.
- Tie skip (`surfaceTieSkip`): once `best` exists, a popped node pair or a slot pair is skipped when its exact
  squared box gap (`boxGapSquares`) exceeds `best.distance`, or equals it and no pair it holds at exactly
  `best.distance` can have a witness lexicographically before `(best.a, best.b)` (`tiesNotBefore`). For such a
  pair, `(A_k − B_k)² ≤ best.distance − Σ_{j≠k} gap_j²`, since its other two axis separations are at least their
  box gaps. A negative residual means no pair ties. Otherwise `A_k ≥ max(alo_k, blo_k − r_k)` and
  `B_k ≥ max(blo_k, alo_k − r_k)` with `r_k` the residual's square root rounded up, and `r_k = 0` when the residual
  is exactly 0, as on two flush parallel faces: a long triangle whose own box starts left of the witness is still
  ruled out by the facing box's corner. A corner pair not before `best`'s witness leaves G6's witness and the
  reading unchanged. A float upper bound on the box gap (`boxPairUpper`) below `NextDown(bestUpper)`, a float no
  greater than `best.distance`, rejects the skip before any exact arithmetic. The corner compare rounds `best`'s
  witness coordinates down and up on first use after `best` changes, and reads the exact value only when a float
  corner falls between them; geometry that never reaches it allocates nothing more.
- The heap keeps its plain `lower` order, and a skipped pair never changes `best`. The order among equal `lower`
  values depends on the heap's contents, so a skip can reorder such entries. No tie-break is added: ordering equal
  `lower` values by box corner spent the G9 cap before any `best` existed
  (`TestSurfaceDistanceTieSkipKeepsHeapOrder`).
- Two 8×8 unit grids evaluate these pair tests without and with the tie skip: 1936 and 6 at gap 0.5, 900 and 10
  offset by (0.25, 0.5) at gap 0.5, 1320 and 32 on parallel slanted planes, 900 and 10 in flush contact offset by
  (0.25, 0.5). Two triangles spanning 16×16 against the 8×8 grid at gap 0.5 evaluate 256 and 6.
- Publication helper `surfaceReading(d2 *big.Rat, a, b ratVec, charge *big.Rat) (SurfaceReading, error)`: G2 then
  G3 with `charge = FloatRat(bA) + FloatRat(bB)` exact; witnesses via `roundPoint`.

#### K5 Threshold proof (Task 4)

- `limit := (FloatRat(distance) + FloatRat(bA) + FloatRat(bB))²` exact; `limitUp := proofbound.RatFloatUp(limit)`.
- Root boxes: `boxPairLower > limitUp` → true. Else min-heap traversal: prune a node or slot pair when its lower bound
  `> limitUp`; at an unpruned slot pair (after Task 8's filter) evaluate `simplexPairNearest`; `distance ≤ limit`
  (exact `Cmp`) → return false at once. Heap exhausted → true. `a == b` → false. Same G9 counter and polling.
- Soundness: a pruned pair has `boxPairLower ≤` its exact squared box gap `≤` its exact squared distance, so
  `exact > limitUp ≥ limit`; no pruned pair can be within the limit.

#### K6 Point and point-set queries (Task 5)

- `PointDistance`: min-heap over the tree with `boxLower`; stop when `top.lower > minimumUpper` (strict, unlike
  `distanceIndex.distanceSquared`'s `>=`), and push a child node or slot when `lower <= minimumUpper` (unlike its
  `<`), so tying slots are reached. Each slot: `pointSimplexDistance`; keep the minimum and
  the slots that tie it. At the end compute feet for the tie set with `pointSimplexNearest` and keep the
  lexicographically smallest `B`. Publish with `charge = FloatRat(b)`.
- `LeastPointDistance`: refuse more than `math.MaxInt32` points with `ErrUnsupported`; copy `points`, build a point box tree (leaf 8, split at the median of the longest axis,
  sort key `(coordinate, original index)` for determinism; pattern ref: gallery `meshgap_point_tree.go`). Dual
  min-heap over (surface node, point node) on `boxPairLower`, split the node with the larger box diagonal (squared,
  float compare; ties split the surface node), strict pruning. At a leaf pair, skip a slot pair only when its box lower bound strictly exceeds the best. For each remaining pair compute its exact distance; keep
  the minimum and the tying `(point index, slot)` pairs. At the end compute feet for ties and keep the
  lexicographically smallest `(A, B)`. This makes P2's equality exact.

#### K7 Transform (Task 6)

- `Transformed`: `t.IsValid()` else `ErrDegenerate`; `M, err := massmoment.PlacementRotation(t)`;
  `charge, err := massmoment.MapChargeOf(M)`; new vertices `t.Apply(v)` for every vertex (unused vertices too, so
  indices stay valid); nonfinite → `ErrNotFinite`; `simplices` reclassified; `tree.refit`; `lo, hi` from the refit
  root box, which is the box of the used vertices; `smallest` from the vertices when every vertex is used (`allUsed`,
  set by `NewSurface`), else from the triangles' vertices; bound by T3 via `transformBound(bound float64, M [3][3]*big.Rat, t0 r3.Vec, stretch, R float64) float64`
  in exact rationals. A nonfinite resulting bound is `ErrUnsupported`. The immutable triangle list is shared; exact
  dyadic vertices are rebuilt for the transformed coordinates. Poll `ctx` on entry and every 4096 vertices and triangles.

#### K8 Separating-axis filter (Task 8)

- For a triangle–triangle slot pair that survives box pruning, in both `SurfaceFartherThan` (threshold = `limit`,
  exact) and `SurfaceDistance` (threshold = the exact `best.distance`, only once `best` exists; never the float
  `bestUpper`, which can be +Inf): axes = the two float normals `n_A = (b−a)×(c−a)` and `n_B`, the nine float edge
  crosses `e_i × f_j`, the six float in-plane edge normals `n_A × e_i` and `n_B × f_j`, then the witness axis
  `p_A − p_B` from `witnessAxis` (`surface_witness.go`). Skip an axis that is
  zero or has a nonfinite component (`proof.DyVec` panics on a nonfinite float; edge crosses overflow at coordinates
  near 1e154 and above).
- The in-plane edge normals separate parallel triangles that lie side by side with overlapping boxes. Every edge
  cross of such a pair lies along the shared normal, so without them each pair falls through to an exact
  `simplexPairNearest`. They come after the normals and edge crosses, so a pair an earlier axis proves pays nothing
  for them.
- The witness axis joins float nearest points `p_A` and `p_B` of the pair, the closest of the six corner-to-triangle
  and nine edge-to-edge float nearest pairs. A pair whose nearest points are corner to corner or corner to edge has no
  other axis along its nearest direction, so near the threshold it would fall through to an exact
  `simplexPairNearest`; the witness axis projects its distance to rounding. Its float search costs more than one
  projection, so it runs only after every other axis fails the float pass. Its rounding and degenerate cases can only
  weaken the filter: any finite nonzero axis is sound, and a zero or nonfinite one is skipped.
- For axis `n` (float components read exactly with `proof.DyVec`), project the six float corners (read with
  `proof.DyVec`) exactly with `proof.DyMul` and `proof.DyAdd`; `gap = max(minB − maxA, minA − maxB)` with
  `proof.DySubScalar` and `proof.DyCmp`. Skip the pair when `gap > 0` and `gap² > threshold · (n·n)`, compared
  exactly as `big.Rat` (`Dyadic.Rat()`).
- Before that exact pass, a float pass (`axisFloatSeparates`) tries every axis with float projections and a proven
  error bound, against `thresholdUp ≥ threshold` (the search's `bestUpper`, which is `limit` or `best.distance`
  rounded up). It returns 1 only when the bound proves `gap² > threshold · (n·n)`, so it decides nothing the exact
  pass would not; the exact pass runs only when no axis is proven in floats. Its error term charges each float
  projection `γ₃·(1+4u)·Σ|n_i·v_i|`, with `M·2⁻⁴⁸ + 2⁻¹⁰⁰⁰` as the gap allowance, and it refuses squares below
  `2⁻⁹⁰⁰` so every rounding stays relative. The function comment carries the full bound.
- Soundness: projection onto `n/|n|` is 1-Lipschitz, so the exact distance is at least `gap/|n|`; the filter only
  skips pairs whose exact squared distance exceeds the threshold, which K4/K5 pruning would also never let decide.
  Strict `>` keeps ties for G6.
- `surfaceAxisCompare` returns 1 when an axis proves `gap² > threshold · (n·n)`, 0 when an axis proves equality and
  none proves more, else -1. `SurfaceDistance` skips a 0 only under K4's tie skip corner rule (`tiesNotBefore`) on the
  slot boxes; this catches ties on faces whose boxes overlap, such as two parallel slanted planes.
  `SurfaceFartherThan` skips only a 1, since a pair at exactly the limit decides false.
- `var surfaceAxisFilter = true` is a package variable only so a benchmark and a test can turn it off.
- The filter improves `SurfaceDistance` by 24–37× on the measured coaxial geometries. The threshold benchmark uses
  radius 1 inside 1.2, length 1, bounds 0, and `c = 0.1` so that pairs reach the filter after box pruning.


## Test plan

Tests live in decad-test at the same paths as the code they test. Internal tests in
`internal/pointquery/` use `raceDetector` (`race_enabled_test.go`) to shrink sweeps under `-race`; plain builds run
the full sweep. Failure output is bounded: port the gallery's `mismatches` reporter (count + 4 samples). No
`require.Equal` on a `*Surface` or slices of exact values.

Shared test helpers land in the task whose tests first call them, because lint runs with the overlay and flags an
unused test helper:

- Task 3, `internal/pointquery/surface_simplex_helpers_test.go`: `randomExactSample(rng, s [3]ratVec, k simplexKind)
  ratVec` (exact random barycentric point on a simplex).
- Task 4, `internal/pointquery/surface_helpers_test.go`: `randomSurface` builds the gallery soup classes, and
  `bruteSurfaceDistance` orders pairs by an independently downward-rounded box bound. It prunes only when that
  bound exceeds the exact best distance. The moderate sweep has at most eight large-mesh cases.
- Task 5, appended to `surface_helpers_test.go`: `brutePointDistance(s *Surface, p r3.Vec)` scanning every simplex
  with `pointSimplexNearest`, and ported `leastPointSets`.
- Task 6, `internal/pointquery/surface_transform_helpers_test.go`: `cubeSurface` ported from gallery
  `rotate_helpers_test.go` (not `rotateAbout`: the tests rotate with `r3.Rotation` and `t.Apply`).

In `internal/pointquery` tests, "Lower > x" means `Distance.Value − Distance.Bound > x` on the `SurfaceReading`
(exact `big.Rat`); `Lower()` exists only at the root. `RatFloatNearest` means `sweeppath.RatFloatNearest`.

Race-size check (`agent-docs/testing.md`, "Test scope"): before a sweep runs a smaller set under `raceDetector`,
remove each guard listed here one at a time, run the race-size set with `-race`, confirm it fails, restore the guard,
and record the result per guard in the PR description.

| Sweep (task) | Guards to remove one at a time |
|---|---|
| `TestSurfaceDistanceMatchesBruteForce` and `TestSurfaceDistanceExtremeScales` (4) | strict `>` node pruning in K4 replaced by `>=`; the `segmentTriangleHit` step for triangle–segment; the segment-against-edge candidates for triangle–segment; the G6 tie-break (`w.better` replaced by a distance-only compare). |
| `TestBoxPairLowerNeverExceedsExact` (4) | the `proof.NextDown` on the squared gap in `boxPairLower` (replace with the plain product). |
| `TestSimplexRandomSamples` (3) | the segment-against-edge candidates for triangle–segment; the `segmentTriangleHit` step. |
| `TestLeastPointDistanceMatchesBruteForce` (5) | the `<=` child push in K6 replaced by `<`; the tie-set feet step (keep the first foot found). |
| `TestSurfaceAxisFilterAgreesWithoutIt` (8) | the nonfinite-axis skip (expect a panic at large scales); strict `>` in the filter replaced by `>=`. |
| `TestSurfaceDistanceTieSkipKeepsHeapOrder` (K4 tie skip) | a corner-order tie-break among equal heap `lower` values (expect the one-pair cap to fail). |
| `TestSurfaceDistanceParallelFaceTies` (K4 tie skip) | the slot-pair tie skip; the axis-filter tie skip; the facing corner `max(alo_k, blo_k)` at zero residual; the room `r_k` at positive residual; the corner rule in the box skip; the corner rule in the axis-filter tie skip. The sweeps above catch the exact box-gap compare and `r_k` replaced by 0. The node-pair tie skip and the strictly-farther shortcut save work, not pair tests, so no pair cap sees them. The negative-residual return keeps a negative residual out of the square root; with both skips running, no pair reaches it. |

| Gallery test (`internal/meshgap`) | decad-test destination | Adaptation |
|---|---|---|
| `TestDifferentialQueriesMatchReference` | `surface_distance_test.go` `TestSurfaceDistanceMatchesBruteForce` and `TestSurfaceDistanceExtremeScales` | The moderate sweep runs 300 cases (40 under race), with at most eight large-mesh cases. The separate extreme sweep runs at least 8 cases per scale (4 under race). Reference is `bruteSurfaceDistance`. Compare `MeshDistance`, `Distance`, `A`, `B`, `OffSurface` exactly, both argument orders. For each clearance in the case list plus `RatFloatNearest(d − bA − bB)` and its two float neighbours (when `≥ 0`), require `SurfaceFartherThan == (d² > (c+bA+bB)²)` by exact compare. Require ≥ 1 case per soup kind and per layout (count and assert). |
| `TestDifferentialTreeBuildMatchesReference` | Not ported | Compared a gallery refactor with its old copy; Task 2 is covered by the existing `prepared_distance_test.go` and `mesh_clearance_test.go`. |
| `TestDifferentialLowerBoxGapMatchesReference` | `surface_distance_test.go` `TestBoxPairLowerNeverExceedsExact` | 400,000 random box pairs (40,000 under race) from `randomBox`; require `0 ≤ boxPairLower(a,b) ≤` exact squared gap, and `boxPairLower(a', b) ≤ boxPairLower(a, b)` for a random enclosing box `a' ⊇ a` when no separated gap has a subnormal square. A subnormal square can round to zero while still rounding down the running sum; an overlapping enlarged box skips that extra step. A separate case checks that such a bound does not prune a candidate within the threshold. |
| `TestDifferentialRoundDownMatchesReference` | Not ported | Gallery-only helper `roundDownOrdered`; decad uses `proof.NextDown`. |
| `TestClearanceThresholdUpperFollowsExceedsRoundingOrder` | Not ported | Pinned the gallery's rounding order; decad's limit is exact. |
| `TestExceedsClearancePrunesSeparatedMultiTriangleTree` | `TestSurfaceFartherThanPrunesSeparatedTree` | Same 9-point-triangle geometry (`[3]int{i,i,i}` point simplices, 2e-6 apart): `SurfaceFartherThan(c=0)` true both orders, equal to brute force. Pruning check (not parallel): with `maxSurfacePairs` lowered to 0 the call still returns true, because box pruning (`boxPairLower > limitUp`, `limitUp = 0`) removes every pair, including the near pair at squared box gap 4e-12, before any exact evaluation. |
| `TestExceedsClearanceMatchesExceeds` (subtests) | `TestSurfaceFartherThanEdges` | touching → false; charged margin: bounds 0.125 and 0.25, `c = 0.5`, limit `0.875` exact: point at `limit` → false, one ulp below → false, one ulp above → true; multi-triangle pair at `c = 1e-6`, bounds 0: `x = 1e-6` false, below false, above true; sliver and degenerate pairs equal brute force; coordinates `1<<16`, `(1<<16)+1`, `70000`, `1e200` equal brute force (no fast path exists). Invalid inputs move to K3/G10 refusal tests. |
| `TestExceedsClearanceRowSkipKeepsEqualLowerBound` | `TestSurfaceFartherThanRowSkipGeometry` | Same vertices, bounds 0. At the gallery clearance `1.0301886252127567e-06` the exact answer is true (`d = farX − x0 ≈ 2.03e-6`; the gallery's false came from its `1e-6` margin). At `c = farX − x0` (a float, exact by Sterbenz's lemma, so `c = d`) the answer is false, and one float below it is true; this pins the strict comparisons at the limit. Require each equals brute force. |
| `TestTouchingBearingCaps`, `TestBearingBoundaryGaps` | `apitest/mesh_surface_test.go` `TestMeshSurfaceTubeGaps` | decad-built tubes (annulus extrude along +Z from the placement origin, chord 0.02 mm, `VerifyAll`), not the gallery bearing model (`agent-docs/testing.md`, "Test scope"). Sizes are decad-side: the smallest tubes where every case's gap is at least 10× the chord bound and each case reaches its branch (cap contact, axial gap, empty bore, enclosed in material, wall crossing, far apart). Tube `(bore, outer, width)` in mm. Base tube (2, 6, 2) at origin. Cases: touching caps — base at `Z=2`, c=0: false, `MeshDistance` 0; axial_gap — base at `Z=3`, c=.1: true, Lower > .9; permitted_gap — base at `Z=2.1`, c=.2: false; inside_empty_bore — (0.5, 1, 0.5) at `Z=0.75`, c=.1: true, Lower > .4; contained_in_material — (3, 4, 0.5) at `Z=0.75`, c=.1: true, Lower > .4, and `MeshBody.Clearance` of the same two meshes (via `NewMeshBody` on `Vertices`/`Triangles`) is 0; crossing_wall — (1, 5, 0.5) at `Z=0.75`, c=.1: false; far_sideways — base at `X=10`, c=.1: true, Lower > 3.9. Every case checks the reverse order agrees. |
| `TestMeshSnapshotAndBounds` | `TestMeshSurfaceChargesBothBounds` | Base tube and a copy at `Z = 2 + 1.5·bound`, `bound` the base mesh's `Bound()` (both tubes share it): `ProveFartherThan(0)` false, which fails if only one bound is charged. Snapshot half dropped: decad accessors already copy. |
| `TestInvalidMeshGapInputs` | `TestMeshSurfaceRefusals` | nil ctx/mesh/body/other, wrong-kind, negative, NaN, infinite bound and distance, nonfinite point, empty point list, invalid transform; `errors.Is` on each sentinel. |
| `TestDegenerateTriangleHasFiniteGap` | `TestSimplexPairKernels` (Task 3) + `apitest` `TestMeshSurfaceDegenerateTriangle` (Task 7) | Triangle `{0,0,1}` over `(0,0,0),(1,0,0)` against the z=2 triangle: in Task 3, `simplexPairNearest` returns squared distance exactly 4; in apitest, through `NewMeshBody` + `NewMeshBodySurface`, `MeshDistance` exactly 2, `Exact`. |
| `TestDistantSliverDoesNotHideClearance` | `TestSurfaceFartherThanDistantSliver` | Same vertices and bounds (.026, .0006), c=.05: true both orders, Lower > .05; touching variant false. |
| `TestPointDistanceToBearingBoundary` | `apitest` `TestMeshSurfaceTubePointDistance` | Base tube (2, 6, 2): point (2, 0, 3.5) above the cap at 1.5, point (4, 0, 1) outside the rim at 1, point (0, 0, 1) on the axis at the bore radius 1: `Distance` encloses the expected value; `MeshDistance` within `Bound` of it. |
| `TestClearanceNearSliver`, `…NearSliverContact`, `…NearOverlappingSliverBoxes` | `TestSurfaceSliverPairs` | Same vertices: c=.06 true both orders with Lower > .06, c=.5 false; contact case false; overlapping-box case c=.06116 true; each equals brute force. |
| `TestLeastPointDistanceMatchesBruteForce` | `surface_points_test.go` `TestLeastPointDistanceMatchesBruteForce` | Point sets include repeated mesh vertices and the gallery sizes 120 and 700 at scale 1 (race omits 700), moved by all three shifts. Cross-node contact fixtures and a 17-triangle sweep cover tree traversal. Require field-for-field equality with the minimum over `PointDistance`, and require each `PointDistance` reading's exact squared `MeshDistance` and `B` to equal `brutePointDistance`'s, at every scale (exact everywhere, so the gallery's 1e-3..1e12 window is gone). |
| `TestLeastPointDistanceEmptyPoints`, `…EmptyMesh`, `…NonfinitePoint` | `TestLeastPointDistanceRefusals` | nil/empty points `ErrDegenerate`; NaN/Inf point `ErrNotFinite` at any position; nil surface `ErrDegenerate`. The overflowing-shift case becomes a caller concern. |
| `TestLeastPointDistanceSinglePoint`, `…Ties`, `…KnownValue` | Same names, prefixed `TestSurface` | Single point equals `PointDistance`; repeated point equals single; known value exactly 2 with `Exact`. |
| `TestLeastPointDistanceExtremeScales` | Merged into the brute-force test | Exact at every scale. |
| `TestRotatedMatchesRebuiltMesh` | `surface_transform_test.go` `TestTransformedMatchesRebuiltSurface` | For each angle, `t = r3.Rotation(axis, units.Radians(angle))`; compare against `NewSurface` over `t.Apply` vertices: `MeshDistance`, `A`, `B`, `Box()` bit-identical; `SurfaceFartherThan` at the clearances equals the rebuilt surface's when evaluated with the transformed bound; transformed bound `≥` source bound and equals `transformBound` recomputed in the test with `big.Rat`. |
| `TestRotatedKeepsOriginDistance` | `TestTransformedKeepsOriginDistance` | Rotation about an origin axis: `\|MeshDistance(rotated).Value − MeshDistance(base).Value\| ≤ (b' − b) + MeshDistance(rotated).Bound + MeshDistance(base).Bound`, with `b'` and `b` the two surfaces' bounds (all exact in `big.Rat`). |
| `TestRotatedRejectsBadInput` | `TestTransformedRefusals` | Invalid transform `ErrDegenerate`; nil ctx; vertices near `math.MaxFloat64` moved past range `ErrNotFinite`. |
| `TestRotatedLeavesClearanceFastPath` | `TestTransformedLargeCoordinates` | Same geometry (cube at 50000, π/4): `SurfaceFartherThan` equals brute force and returns true at 0.5 and 1, false at 5. |
| `mounts_test.go` (6 tests) | Stays in the gallery | Retargeted in Task 23. |

For `TestMeshSurfaceTubeGaps`, the plain build uses chord 0.02 and checks distance in both orders. The race build uses
chord 0.03, checks threshold proofs in both orders, and omits reverse distance checks. For the bore and material cases,
the race lower threshold accounts for both mesh bounds and is at least 0.38 mm; a 0.35 mm gap must fail it.

New decad-only tests:

- `surface_simplex_test.go`: closed forms for every K2 kind pair (point–point, point–segment interior/end,
  point–triangle face/edge/vertex, segment–segment skew/parallel/collinear-overlapping, segment–triangle crossing,
  parallel above, end nearest, edge nearest); classification of `{i,i,i}`, collinear with a repeated corner, collinear
  with the middle corner listed first; and a seeded random check (200 pairs, 20 under race) that the kernel distance
  is at most the exact distance between 16 random exact barycentric samples per pair and that `|A − B|²` equals the
  returned distance with `A`, `B` on their simplices.
- `surface_distance_test.go`: `TestSurfaceDistanceTieBreakIgnoresOrder` (pattern: `TestMeshClearanceTieBreakIgnoresOrder`
  with `permuted`), `TestSurfaceDistanceSelf` (G8), `TestSurfaceDistanceWorkCap` and `TestSurfaceFartherThanWorkCap`
  (lower `maxSurfacePairs`, a package variable like `maxClearancePairs`), `TestSurfaceDistanceOpenSheets` (two
  parallel open squares 0.25 apart: `MeshDistance` 0.25, `Exact`; an open square strictly inside a closed cube:
  `SurfaceDistance` positive and equal to brute force, while internal `MeshClearance` with the open square first reads
  0, region semantics, because it has no closure check), `TestSurfaceQueriesCanceled`, `TestSurfaceConcurrentQueries` (8 goroutines,
  results equal).
- `apitest/mesh_surface_test.go`: `TestMeshSurfaceBounds` (S5: `Min`/`Max` equal the tessellated tube's corner box,
  `Bound` equals `Mesh.Bound()`); `TestMeshSurfaceTransformedTube` (base tube turned 30° about X through the origin,
  then translated by (5, 0, 0): `Bound()` is at least the source bound, and `DistanceToPoint` at the posed images of
  the three `TestMeshSurfaceTubePointDistance` points has a `Distance` enclosing 1.5, 1 and 1, allowing `1e-14` mm
  for rounding the transformed query point);
  `TestMeshSurfaceOpenMeshRefusedByClearance` (an open square strictly inside a closed cube, both through
  `NewMeshBody`: `MeshBody.Clearance` satisfies `errors.Is(err, decad.ErrNotSolid)`, while `MeshSurface.Distance`
  reads a positive `Lower()`); `TestMeshSurfaceDegenerateTriangle` (the `TestDegenerateTriangleHasFiniteGap` row);
  `TestMeshSurfaceLower`
  (on 50 seeded point queries against the base tube, `Lower()` equals the largest float not above the exact
  `Value − Bound` of `Distance`, clamped at 0, recomputed in the test with `big.Rat` and `math.Nextafter`; no
  internal package import).
- `examples/mesh_surface_example_test.go`: two blocks 2 mm apart, tessellated: prints `ProveFartherThan(1 mm)` true
  and `Distance.Value`, with a verified `// Output:` block.
- `internal/pointquery/surface_bench_test.go`: `BenchmarkSurfaceFartherThanCoaxial` — a 64-segment cylinder
  surface (radius 1, length 1) inside a 64-segment tube (inner radius 1.2), bounds 0, `c = 0.1`, result true;
  sub-benchmarks `filter` and `nofilter` toggle `surfaceAxisFilter`. For radius 1.4 inside 1.6, length 10, bounds
  0.01 and `c = 0`, boxes prune every pair before the filter.
