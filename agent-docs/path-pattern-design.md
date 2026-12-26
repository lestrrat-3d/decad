# Path pattern design

`PathPattern` repeats a body at points spaced along a `Path`, by count or by distance. It places each instance with
`Copy` and a translation and adds no geometry kernel. The points come from `internal/pathsample/`, which works on plain
millimetre vectors.

## 1. Contract

```go
type PathStations interface{ pathStations() }
type PathCount struct{ Count int }
type PathSpacing struct{ Spacing units.Value }

func PathPattern(b *Body, path *Path, stations PathStations) *PathPatternCommand
func (c *PathPatternCommand) Follow() *PathPatternCommand
func (c *PathPatternCommand) FollowAbout(pivot r3.Vec) *PathPatternCommand
func (c *PathPatternCommand) Do(ctx context.Context) ([]*Body, error)
```

`PathPattern` is an operation command (`agent-docs/command-api-design.md`). The choice between a count and a spacing is
the sealed `stations` argument (rule M4), so a call names exactly one. `Follow` and `FollowAbout` write one follow slot
and the last call wins (rule M5). The constructor records a nil `b` (subject `body`) and a nil `path` (subject `path`).
`FollowAbout` stores its pivot and the fault validating it, which `Do` refuses at F7's position naming `FollowAbout`.
Every error carries `OperationCopy`.

| Decision | Rule |
|---|---|
| P1 | Instance 0 is `b`, taken to sit at the path's start. With `PathCount{Count: count}` the result holds the `count − 1` other instances, as `PatternCopies` does, and `b` stays live. |
| P2 | Instance `i` is `Copy(b).Place(CopyTransform{Translation(point(i) − point(0))})`, where `point(i)` lies `i/(count − 1)` of the way along the path's total length. The last instance sits at the path's end. |
| P3 | Instances keep the orientation of `b` unless `Follow` or `FollowAbout` is called (§5). |
| P4 | Points are spaced by arc length over the whole path, not per segment. A short segment can hold no instance and a long one many. |
| P5 | A `PathCount` below 2, a nil `stations`, a nil path, a nil context and a body of no document are `ErrDegenerate`. A retired body is `ErrRetiredBody`. |
| P6 | A failed or canceled call returns the error and leaves the document as it found it: no copy is live, and no history entry or producer number of the call remains. A successful call records one `OperationCopy` entry per copy. |
| P7 | Exactly one of `PathCount` (P1, P2) and `PathSpacing` (§6) places the instances, as the type of `stations`. A nil `stations` or a nil pointer to either is `ErrDegenerate`, named `stations`. The count is an `int`: it counts instances and measures nothing, like `LinearPattern.Count`. The spacing is a length `units.Value`. A failure is reported as an `OperationCopy` failure. |

## 2. Sampling

`pathsample.Sample` resolves each segment to a length and a position-at-length function.

- A `LineTo` segment is the straight line from the previous end, with the exact linear interpolation.
- An `ArcThrough` segment is the circle through the previous end, the through point and the end. Its centre is the
  point of the plane of the three that is equally far from them, and its sweep runs from the previous end, through the
  through point, to the end. The arc turns counter-clockwise about the normal of those three points in that order, so
  the sweep is the angle of the end in `[0, 2π)` and a clockwise arc in the world frame is a counter-clockwise one
  about the opposite normal.
- An `ArcAround` segment samples its explicit center and oriented axis using the path record's held directed angle.
  Its radii must be exactly equal and square to the axis; a path that is only rounded there is refused.
- Points are the first at the start and the last at the end exactly. Those between come from arc length and so carry
  float rounding.

## 3. Exactness

A copy translated by a float vector is a `Copy` under a rigid motion, with the readings `Copy` gives for that motion.
The translation of an arc point is not exact, so such an instance reads as `Approximate`.

## 4. Not covered

- Turning instances about the path's own axis.
- Helical paths. A path carrying a helix returns `ErrUnsupported` before sampling or copying bodies.

## 5. Following the path

`Follow` and `FollowAbout` turn each copy to follow the path's direction of travel. `pathsample.SampleStations` returns each
point with the unit direction there, and `pathsample.Turn` gives the shortest rotation between two directions.

| Decision | Rule |
|---|---|
| F1 | The body is taken to sit at the path's start with its own forward along the path's direction there, which is the direction of instance 0. |
| F2 | Instance `i` is the turn about the path's start by the shortest rotation taking the start direction onto the direction at `point(i)`, followed by the move of P2. A body away from the start swings round it. |
| F3 | A line's direction is constant, and an arc's is the derivative of its circle at that length. A point where two segments meet takes the direction of the segment that holds it, and the last point takes the direction at the path's end. |
| F4 | The turn has no roll about the direction of travel: it is the shortest rotation, so a copy never twists about its own forward beyond what the path's bending carries. |
| F5 | A direction exactly opposite the start's has no shortest axis and is `ErrDegenerate`. |
| F7 | `FollowAbout` replaces the path's start in F2: the turn is about the stated point, in millimetres, and the move of P2 follows it. A body centred on the pivot turns in place. A non-finite pivot is `ErrNotFinite`, after the `stations` refusals and before the liveness gate. |
| F6 | A direction equal to the start's leaves the copy unturned, so a straight path gives the same copies with and without `Follow`. |

## 6. Spacing by distance

`PathSpacing` places copies at a stated arc length instead of a count. `pathsample.SampleSpaced` returns the points.

| Decision | Rule |
|---|---|
| S1 | Instance `i` lies `i · spacing` of arc length along the path, for every `i` with `i · spacing` within the path's length. The first is at the path's start. |
| S2 | A spacing that divides the length, up to a relative 1e-12 of rounding, gives the last instance at the path's end exactly. Otherwise the last lies short of the end. |
| S3 | The `PathSpacing` value is a positive length. A wrong unit kind is `ErrUnitKind`, a negative value is `ErrNegativeMagnitude`, and zero is `ErrDegenerate`. |
| S4 | A spacing that leaves no copy, because it is longer than the path, is `ErrDegenerate`. One that would place more than 100000 points is `ErrDegenerate`. |
| S5 | Orientation, `Follow`, the path's segments, failure and the copies' exactness are as with `PathCount` (P1 to P6, §5). |

## 7. Joining the copies

| Decision | Rule |
|---|---|
| J1 | The join is `Union(target, feature, copies...)` over the result of `PathPattern`, `feature` being instance 0. It takes the routes `Union` takes over those operands, and its result and refusals are `Union`'s. |
| J2 | A refused `Union` leaves `target`, `feature` and every copy live. The caller removes the copies with `Remove`. |
| J3 | The history holds the copies' `OperationCopy` entries and the `Union`'s own entries. |
