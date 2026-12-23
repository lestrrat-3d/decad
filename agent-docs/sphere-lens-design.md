# Closed-form volume of two crossing balls

`Document.IntersectionVolume` answers two crossing balls without building a body. `Intersect` is unchanged.
`internal/spherelens` owns the route.

## 1. Accepted input

Both operands MUST pass `contactround.SphereAtPose` at the identity pose: a full solid Revolve of one semicircle and
its on-axis diameter, on a cardinal frame and an exact axis, placed by a signed-axis motion (translations and quarter
turns). The recorded sweep MUST denote exactly one turn: a sweep the resolver only snapped to one is not a ball. That
gives each ball an exact dyadic centre and radius. A spherical face tag alone is not enough.

With radii `R`, `r` and centre distance `d`, the spheres MUST cross: `(R-r)² < d² < (R+r)²`, compared exactly in
dyadic arithmetic.

Every other pair takes the `Intersect` evaluation: a body that is not a proven ball (including a ball turned by any
other rotation), and balls that are separated, touching or nested.

## 2. The volume

With `s = R+r` and `k = R-r`:

    V = π (s-d)² (d² + 2sd - 3k²) / (12d)

`d` lies between the two floats `proof.DySqrtBounds` gives for `d²`. Over that interval `(s-d)²` and `1/d` fall as `d`
rises and `d² + 2sd - 3k²` rises, and each is non-negative at the true `d`. The lower end of `V` therefore takes
`(s-d)²` and `1/d` at the upper `d` and the last factor at the lower `d`; the upper end is the mirror of that. π is
`proofbound.PiLower` and `proofbound.PiUpper`. All of it is rational arithmetic, so the two ends enclose `V`.

The published value is the float nearest the middle, and its bound reaches both ends. A value or bound with no finite
float falls back to the `Intersect` evaluation.

## 3. What differs from Intersect

- The value encloses the true lens volume. `Intersect` returns the volume of a faceted body with a facet bound.
- A pair `Intersect` refuses can still be answered.
- The operand gates, their errors, cancellation and document option errors are unchanged: the route runs after the
  gates, and a canceled context or a bad option takes the build, which reports it.
- The call reads the two payloads and writes nothing, so it keeps the concurrency and commit-nothing contracts.
