# Joining bodies that share a cone

Two bodies trimmed by one cone each hold it as their own flat triangles. The two sets lie within a few microns of each
other and cross at angles near zero. A mesh Boolean that lets them cross divides its bounds by the sine of that angle,
and cuts needle facets that rounding can turn over. This document states how the join keeps the two copies apart, and
how `Verify` reads such a pair.

## 1. Accepted input

A `Union`, `Cut` or `Intersect` of two solids on the mesh route, with a face of each on one cone, both facing the same
way: away from the axis, or towards it. How the bodies were made does not matter: a revolve, a loft, an extrusion
trimmed by a cone and an earlier Boolean all qualify.

The join never refuses a pair because of this document. An attempt that gives no result leaves the pair to the
ordinary evaluation. Pairs that `Verify` reads for interference build no body, and keep their ordinary reading.

## 2. Which faces are taken as one cone

`sharedConePairs` compares the `Cone` tags: apex, axis, and the half-angle's sine and cosine must agree within `1e-5`.
This comparison proves nothing. The move of §3 is charged in full, whether or not the two true cones are the same. Two
cones that differ by a rounding, as two separately drawn ones do, are therefore joined as well as one cone.

Only facets whose boxes come within four times the two faces' summed bounds of the other face take part. A pair whose
near facets do not all face the same way is left alone.

## 3. Moving the second copy

Let `a`, `c` and `s` be the tag's held axis, cosine and sine, each read as the exact number its floats state, and `w` the
vector from the held apex to a point. The join reads `F(p) = c·|w − (w·a)·a| − s·(w·a)`, the signed distance from the
cone when `a` has length one. `F` is convex for every `a`, because `c > 0`, so nothing below assumes that length:

- The largest value of `F` on a facet is at a corner.
- For a vector `e` no longer than one, `F ≥ c·e·(w − (w·a)·a) − s·(w·a)`. The right side is linear, so its least value on
  a piece of a facet is at a corner of the piece. `coneRangeOf` reads a facet in up to 16 pieces, each with its own
  `e`, and proves `e·e ≤ 1`. A piece is split only when its bound is below the least value found so far.

Every step carries its own rounding bound, so the range it returns holds each value of `F` on the facets. Two sets of
facets with separate ranges share no point, whatever `F` means. The join moves each near vertex of the second operand
along the cone's normal by 1.1 times the distance that separates the two ranges, then reads the moved facets again and
gives up when the proven ranges still overlap.

| Operation | Direction of the second operand's copy | Face that bounds the result |
|---|---|---|
| `Union` | into the first body | the first operand's |
| `Cut` | out past the target's face | none: the shared face goes away |
| `Intersect` | out of the first body | the first operand's |

The true body does not move, so the moved mesh is a slightly worse approximation of it. With `d` the longest move
(`chargeMoved`):

- A moved vertex's bound, the bound of every face that touches one, and the mesh's bound and coordinate bound grow by
  `d`. A true point within `β` of a facet lies within `β + d` of the moved facet.
- The volume error grows by the volume the moved facets sweep. For a facet with area vector `A`, edges `u` and `v`, and
  corner moves `δₖ`, the area vector during the motion is `A + s·A₁ + s²·A₂`, with `|A₁| ≤ d·(|u| + |v|)` and
  `|A₂| ≤ 2d²`. The facet sweeps at most `Σ|δₖ·A|/3 + d²·(|u| + |v|) + d³`.
  A `d` below 2⁻²⁰⁰ mm is charged as 2⁻²⁰⁰ mm here, so that no term underflows to zero.
- The area error grows by the sum of the moved facets' area changes.

The planar record is dropped. Readings that need the operand's own facets are skipped for the pair, and the occupancy
record and plane slabs are widened by `d`.

Both operands are meshed at 0.8 of the pair's chord, unless they restate a held mesh. The finer chord pays for the volume
the move sweeps. The attempt is dropped when a moved facet turns over, or when `d` exceeds half the distance of §2 within
which facets take part. A move that adds at most 2% to the two operands' summed volume error is taken. A larger one is
taken only when the summed error with the move is no larger than that of the two ordinary meshes the join replaces
(`ordinaryVolumeError`). Those meshes belong to a trial that is dropped, so the result rests on neither. Both limits
only choose the route: the move is charged in full either way. A long chain of joins can still end with a volume error
slightly above the ordinary one, because each join may add up to 2%.

The chain gate allows the second operand `d` on top of its limit, since its own mesh is no coarser than before.
The attempt scans its moved facets for folds (gap-tolerance-design §5.2) and is dropped on one. A facet can fold
without turning over, and the scan chooses which mesh the result is built from, so the operation runs it rather than
leave it to `Verify`. `Verify` repeats the attempt from the bodies and the recorded chords, with the same scan.

The attempt's meshes are a trial's (`booloperand.MeshTrial`). While it runs, it reads and writes private copies of the
bodies' mesh caches and of the document's contact memo, and lists the checks it assumed apart. So it reads what it
wrote. An attempt that gives the result publishes the copies, and the caches end as they would had it used them
directly. A dropped attempt publishes nothing, so the bodies keep the meshes they had cached and the result inherits no
check of a mesh it does not rest on. A work ceiling that its finer chord runs into does not start the coarser rungs of
`revolve-loft-design.md`, Operand coarsening §2. Only the ordinary evaluation's own ceiling does.

## 4. One cone, proven

The proximity gate finds the two copies close everywhere, and no depth tells them from a touch. It takes the pair as
decided only when the pair is one the move parted, and both conditions below hold. Otherwise its answer is the ordinary
one.

The first condition is that both faces' `Denoted` records state one cone in rational arithmetic
(`surfacenormal.Revolved.ExactCone`): the same apex, the same axis and direction, and the same slope. Every leaf of a
record must be a point, its basis must be orthogonal with radial vectors of one length, and every meridian run must
lie on the one cone.

## 5. The outlines on the cone

The second condition is that the two faces' outlines cross in the true model as the held ones do
(`flushface.SectionsClear`). Both outlines are projected along the axis. The projection maps one side of a cone one to one
onto a plane and never lengthens a distance, so a vertex bound still holds there. One rounding of each coordinate is
added to the bounds.

A chain is a run of outline edges with one neighbour face. It is a **section** when its true curve lies in one plane: the
neighbour is planar, or it is an exact surface of revolution about the cone's own axis that is not the cone itself, and
the curve is then part of a circle about the axis.

The true end of a chain is a true corner, which lies on both true chains that meet there. It is searched for outward from
the held corner: once each chain is farther than the summed widths from the other chain's stretch, the true corner is
inside that distance. The pair is proven when:

1. Every corner of one outline, with that radius, stays clear of the other outline.
2. The parts of the two outlines within their bounds of each other fall into separate zones, each with one chain of each
   outline, and both are sections.
3. Each zone holds at most one held crossing, and it is a proper one by exact orientations.
4. Two chains that share a zone have one or two zones with a crossing.
5. At least one zone has a crossing, so the true outlines provably cross.

**Why this is enough.** Move the held chains to the true ones. By 1 no chain ends in a zone and by 2 no crossing leaves
its zone, so each zone keeps an odd or an even number of crossings. Two different planes meet in a line, and a line meets
one side of a cone in at most two points unless it lies on the cone. With one or two odd zones, each odd zone therefore
has exactly one true crossing and each even zone none. Two chains that share a stretch of curve would share it up to an
end of one of them, which 1 excludes, or all the way round, which leaves only even zones and fails 4.

Outlines that never cross (nested or apart), touching outlines, a corner on the other outline, and a neighbour whose
section is not known to be plane stay undecided.

## 6. Exact turned copies

`CopyRotation` about a cone's axis maps the cone onto itself. `facetedrecord.ExactGroupPlaced` keeps the tag, the denoted
wall and its bound for such a face when the exact rotation fixes the denoted axis (`coneFixedBy`). A copy placed by a float
transform is not exactly rigid. Its tag still selects the pair in §2, and `Verify` leaves the result undecided.

## 7. What stays undecided

- Two cones that differ, by however little.
- Copies placed by a float transform.
- Outlines on the cone that do not cross, such as a boss whose end lies wholly inside the other body's face.
- Sections that are not plane, such as a fitted tooth flank's.
- A pair in which one operand's own mesh is coarser than the chain gate allows, as for any other pair.

## 8. Files

| Path | What it does |
|---|---|
| `internal/booleaneval/shared_cone.go`, `shared_cone_charge.go` | Select the pairs, move the second copy and charge the move (§2, §3) |
| `internal/booleaneval/shared_cone_range.go` | Proves two sets of facets apart (§3) |
| `internal/booleaneval/shared_cone_scalar.go` | Bounded scalar arithmetic for that proof, equal to `proofbound` bit for bit (§3) |
| `internal/booloperand/trial.go` | Gives the attempt's meshes private copies of the caches (§3) |
| `internal/surfacenormal/exact_cone.go` | States a denoted cone or axis in exact rationals (§4) |
| `internal/meshbool/shared_cone.go` | Reads a parted pair in the proximity gate and projects its outlines (§4, §5) |
| `internal/flushface/sections.go` | Decides the two outlines (§5) |
| `internal/facetedrecord/place.go` | Keeps the cone of an exact turned copy (§6) |
