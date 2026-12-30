# Crossing round bars of one radius

Sections 1 to 5 cover two bars that cross fully. Section 6 covers bored tees.

Two round bars of one radius whose axes meet have walls that cross in two plane curves and touch at the two points where
those curves meet. The mesh Boolean cuts one wall's facets by the other's there, at angles that go to zero, so its corners
near those points lie far off. `internal/equalbars` meshes the result directly instead, with every corner in its place.

## 1. Accepted input

A `Union` or an `Intersect`, and an `IntersectionVolume`, of two plain round bars, in either order:

- each is a prism of one full circle with no hole, whose levels and section state no error;
- both record the same radius;
- the axes meet in one point, at an angle whose sine is at least 1/8 (§2);
- each bar reaches past the other on both sides: with `a` the angle between the axes, both ends lie farther than
  `r·(1 + |cos a|)/sin a` from the meeting point.

The bars may stand anywhere, as long as the held numbers pass §2. Every other pair takes the ordinary mesh Boolean, and
so does a `Cut`, whose result is two pieces that touch.

## 2. When the walls cross in plane curves

A bar is the set of points `C + α·U + β·V + s·D` with `α² + β² ≤ r²`. `C`, `U`, `V` and `D` are the placed centre and frame
axes, read as the exact numbers the record states. Let `ν = D₁ × D₂`. The route requires, in exact arithmetic,
`ν·(C₂ − C₁) = 0` and `(ν·U₁)² + (ν·V₁)² = (ν·U₂)² + (ν·V₂)²`. The first says that the axes meet. A rounded test would not
do, because a tiny offset turns the two curves into one.

With `N` that common sum, `x = ν·p/√N` is one function for both bars, and each bar has a second coordinate `mᵢ` with
`α² + β² = x² + mᵢ²`. The three are independent, so they are coordinates of space, in which bar `i` is
`|mᵢ| ≤ w(x) = √(r² − x²)`. The walls therefore cross exactly where `m₁ = ±m₂`. This holds for held axes that are not
quite of unit length.

- The union is `min(|m₁|, |m₂|) ≤ w(x)`, and the common part is `max(|m₁|, |m₂|) ≤ w(x)`.
- Near each touching point the surface is the graph of `x` over `(m₁, m₂)`, so it is one sheet with the solid on one side.

Each bar's axes must also be of unit length and at right angles within 2⁻⁴⁸. Lengths, areas and volumes below are those of a
rigid bar, and the factor `slop` covers the rest.

## 3. The mesh

Both circles get corners at the same `x₀ > … > x_K`, from `r` to `−r`, with `wₖ` on the circle. A line of one wall then
meets a line of the other in the point `(xₖ, ±wₖ, ±wₖ)`, on the true curve. Each wall becomes flat strips along its
axis, whose crossing ends are those points; nothing is cut. An end becomes strips across its circle. The chord height is a
quarter of the ordinary mesh Boolean's, and half a circle has at least 200 chords, so that a long thin bar gets tight
bounds too.

The unrounded mesh is the union, or the common part, of the two chorded bars. Its boundary is closed and does not cross
itself, by §2 with the chords' `u(x)` for `w(x)`. The held corners are rounded, so `Verify` compares all facets.

## 4. Bounds

`near` is the least distance of a held chord from its circle's centre, and `sag = (r/near − 1)·r`.

- **Distance.** A chord point goes to the circle along its ray from the centre, by at most `sag`. On an end this moves the
  point by as much. On the crossing it moves by at most `sag·√(1 + q²)` with `q = (1 + |cos a|)/sin a`. A point of a wall's
  line keeps its share of the way between the line's two ends, so it moves by no more than the ends do.
- **Volume.** Each chorded bar lacks a sliver of the section between circle and chords, times its length. In the common
  part only the `2r·q` around the meeting point counts.
- **Area.** The pairing above runs round the circle at speed `r` and along the chord at a speed from `near` to `r²/near`.
  The bound integrates the largest difference of the two speeds, times the line's length, and adds the change of that
  length, at most `2·q·sag`. Nothing is set off against anything, so the bound also holds for a part of a face.
- **Rounding.** `round` bounds the distance of a corner's floats from its place. It is in every corner's bound. The volume
  adds what that motion can sweep, and the area adds what it can change of each facet, which also covers a part of a facet.

## 5. Tests

`apitest/equal_bars_test.go` compares joined and common bars at a right angle, slanted and in both orders with closed
forms: with `a` the angle, the common part has volume `16r³/(3 sin a)` and area `16r²/sin a`. It checks the faces, the
mesh at 0.01 mm and the verdict. A radius or an offset changed by its last digit must take the ordinary mesh Boolean.
`internal/equalbars/mesh_test.go` holds the area bound of a pair far from the origin, where rounding is most of the error.

## 6. Bored tees

A pipe tee of one size has the same two touching points, on both its outer walls and its bores. A cut of a bore into such
a tee is meshed directly from the bars instead of from the mesh of the step before.

### Accepted input

- Every bar and tool has held frame axes of unit length and at right angles, exactly. Its section is then a circle of the
  recorded radius, so equal radii give equal widths across the two axes. A frame that is off by rounding holds an ellipse,
  and takes the ordinary steps.
- The trunk is a plain round bar. Each branch is a plain round bar of exactly the trunk's radius `R` that starts on the
  trunk's axis at a right angle, with its direction equal, opposite or at right angles to the first branch's.
- A branch reaches farther than `R` from the axis. Both trunk ends lie farther than `R` from each branch's start, and two
  branches start more than `2R` apart. The margin in each is `R·2⁻¹⁰`.
  Each is compared in exact arithmetic on the unrounded offsets and lengths, and the build's rounding of a corner must be
  below an eighth of the margin.
- Every bore has one radius below `R`. The trunk bore is coaxial with the trunk and passes both its ends. A branch bore is
  coaxial with its branch, starts on the trunk's axis and passes the branch's end. It is cut after the trunk bore.
- Every meeting, direction and radius is compared in exact arithmetic on the held numbers, and no operand is placed.

A `Union` that makes or extends such a tee keeps its ordinary result and only stores the record on it. A `Cut` that bores
it builds the mesh below. Every other call takes the ordinary steps. The record names the mesh it describes, so a moved,
scaled or rebuilt body loses it. The record is left out of the body digest.

### Mesh and bounds

Every circle has the same 384 stations, so a trunk station and a branch station see the same distance from the meeting
point, and their walls meet in points of the true crossing curve. A branch's start cap lies inside the trunk and has no
face. The unrounded mesh is the union of the chorded outer bars less the union of the chorded bores. The bounds follow §4
with `q = 1`, one term for each bar and each bore, and a mouth term for each branch on the trunk.

The mesh rests on no operand's mesh, so the result does not inherit their checks. `Verify` compares all its facets.
