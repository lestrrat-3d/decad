# Round bores through a round shaft

`Cut(shaft, bore)` builds exact faces and no mesh where the shaft is one extruded circle, or the result of earlier such
cuts, and the bore is one extruded circle whose wall passes the shaft's wall as two separate closed mouths. Every other
pair takes the Boolean it always took. The cost of one cut does not depend on a tolerance or on the number of earlier
bores, except for one clearance proof against each of them.

## 1. Two shapes

The body has two shapes, as a directly threaded part has (`agent-docs/thread-surface-design.md` §2, `cut_shape.go`).

- Its own shape is `boredshaft.Payload`: the shaft's prism and one tool prism for each bore. `boredshaft.Build` states it.
- Its second shape is the Boolean of the same two operands, built by the first reader that needs a mesh, under the producer
  the cut reserved. Bounds and identities of that shape are the Boolean's own.
- `directBore` (`bore_direct.go`) runs in `performBoolean` before the operands are read as cut, and only where
  `Document.DefersBuild` allows. It reads the target's own node, so a chain of bores builds no mesh.
- `cutShape.exact` marks the body. The own shape has no mesh of its own, so `readerMesh` and `Verify` read the second shape
  at once instead of first trying the own one.

## 2. Faces and edges

The shaft's two ends and its wall come from `prismrecord.Build` and keep the origins the shaft had before its first bore.
Each bore adds one face, turned inward, with what the tool's wall carried: its origins, its cylinder and the record that
charges a normal read from that cylinder (`topo.NormalRecord`). The bore's wall is that same denoted cylinder, so no place
or axis rounded here stands for it. Each bore also adds two closed edges. An edge is a
`surfacegeom.CylinderCrossing3{Shaft, Bore, Far}`, shown as the public `decad.CylinderCrossing`; it has one vertex, at the
point of the mouth farthest along the normal to both axes. Each mouth is a hole loop of the shaft's wall and a loop of the
bore's wall.

## 3. The class

With `a` the angle between the axes, `n` the unit normal to both, `e` the offset of the bore's axis from the shaft's along
`n`, `R` and `r` the radii, and Foot the bore's axis point nearest the shaft's axis, `boredshaft.Measure` and
`Payload.cuts` prove with outward-rounded intervals:

- The two held places are off by at most `2⁻³²·R` (`level`), which is rounding. A pair placed less exactly, such as one whose
  frame origin and placement cancel, takes the Boolean.
- `|e| + r < R`, so the mouths are two separate closed curves without a tangency.
- `sin a ≥ 1/8`.
- Every removed point has a height within `(r + R·|cos a|)/sin a` of Foot's, and that slab lies strictly between the ends.
- Both ends of the tool lie farther along its axis from Foot than `(R + r·|cos a|)/sin a`, the reach of any removed point.
- The new bore is clear of each earlier one (`boredshaft.Clear`). Every point a bore removes lies within `r` of the piece of
  its axis inside that reach about Foot. Two bores are clear where their height slabs are disjoint, or where interval
  bisection over the two axis parameters proves the pieces farther apart than the sum of the radii. The centre line clipped
  to the shaft is not used: it does not cover every removed point.

No proof starts from a rounded position. Each prism's held centre is charged its own lift bound
(`prismrecord.Payload.PointBound`), which covers a frame origin and a placement that cancel, and each held map its defect
from a rigid one (`LiftFactor`): the bore's position is widened by both centres' bounds, and every radius, length, direction
and coordinate by four times the defects, which covers the stretch and shear of a section across an axis, plus `frameSlack`
for the rounding of the reading itself. A pair any proof leaves open is outside the class.

## 4. The mouth

For the bore's cross-section point `x = r·cos t` along `n` and `y = r·sin t` across it, the mouth's point lies
`(±sqrt(R² − (e + x)²) + y·cos a)/sin a` along the bore from Foot. The sign picks the mouth. The square root's argument is
positive by the first proof of §3, so an interval evaluation encloses any piece of the curve. `Far` names the mouth
with the positive root, the one the bore's axis leaves the shaft by. With `m = d × n` across the bore, `t` turns
counter-clockwise seen from the tip of the bore's axis `d`, and the edge runs that way from its one vertex at `t = 0`. The
shaft's wall walks the far mouth against the edge and the near one along it, so the wall is on the walk's left seen from
outside; the bore's wall walks each the other way.

The two named cylinders are held ones, so their crossing is not the true mouth. `Bound` encloses the distance between the two
curves at the same `t` (`crossingGap`). It is more than the distance between the cylinders: with `g = e + x`, the root
`w = sqrt(R² − g²)` moves by up to `(|g|·|Δg| + R·|ΔR|)/w`, which grows without limit as a mouth nears the shaft's side. The bound
takes the least `w` of the mouth and the widths of the enclosures that hold both the true pair and the held one.

## 5. Stated values

Each is one integral over `x` in `[−r, r]`, scaled by `4/sin a`:

- removed volume: `sqrt(R² − (e + x)²) · sqrt(r² − x²)`;
- shaft wall removed, both mouths: `R · sqrt(r² − x²) / sqrt(R² − (e + x)²)`;
- bore wall added: `r · sqrt(R² − (e + x)²) / sqrt(r² − x²)`;
- first moment along `n`: the volume's integrand times `x`. The removed solid is symmetric in the two other directions about
  Foot, so its centroid is Foot plus that moment over the volume, along `n`.

`x = ±r(1 − t²)/(1 + t²)` maps each half to `t` in `[0, 1]` and removes the end singularity. The midpoint rule over fixed
cells is charged `(b − a)·h²/8` times an interval enclosure of the second derivative on each cell (`intervaljet`), so the
bound is proven, not sampled. Bores are proven apart, so the body's volume is the shaft's less each removed interval, and
its centroid the quotient of the remaining first moment and volume. The mouth edges state no length.

## 6. Readers

| Reader | Shape read |
|---|---|
| Volume, Area, Centroid, Faces, Edges, selectors | own |
| A later bore in the class | own, plus one tool |
| Tessellate and every reader of a mesh | second, with facets named by the own faces where the two shapes' faces match |
| Verify | second, or the own one with the refusal as its held check where the second was refused |
| Any other operation | second, as for every body with two shapes |

A placement composes its motion with the placement of the shape it is given. The own shape has the shaft's, and the second
one, a mesh in the world, has none.

An edge query on the second shape also takes `EndpointAt` with an end read from the own shape, since that is the public one.
`boredshaft.PairEdges` finds the edge it stands for: the one between the same two faces, on the same side of the shaft.

Only running the Boolean proves that it will not refuse, and the cut does not run it. Where the first reader finds that it
does refuse, `cutShape.refused` keeps that refusal, which names the cut. Every reader of a mesh and every later operation
returns it, and the body's held check (`topo.HeldCheck`) gives it to `Verify`, which then never reports `Sound`.

## 7. Next class

A bore through one wall of a pipe crosses two coaxial walls and ends in the hollow. A point reflection about Foot maps both
cylinders and the bore to themselves and swaps the two wall crossings, so one crossing removes half of the outer wall's
volume less the inner wall's, and the areas halve the same way. Along the bore the removed piece spans the two roots at each
cross-section point, so its first moment there is `(R² − Ri²)/2` times the bore's cross-section area over `sin a`, a closed
form. `Measure` takes one radius at a time and serves both walls.

## Crossing bars

`Union` and `Intersect` of two round bars take the exact route where cutting the thinner bar from the thicker one is in the
class of §3 with one bore. `boredshaft.BarsOf` tries both orders of the operands, and every other pair keeps the Boolean.
With V, A and M the volume, area and first moment of the bars (1 the thicker), and Vc, As, Ab and Mc the volume, the shaft's
wall area, the bore's wall area and the first moment that `Measure` encloses:

| Value | Union | Common part |
|---|---|---|
| Volume | V1 + V2 - Vc | Vc |
| Area | A1 + A2 - As - Ab | As + Ab |
| First moment | M1 + M2 - Mc | Mc = Foot·Vc + n·Moment |
| Box | the box of both bars' boxes | the extremes of the two mouths |

- A union has seven faces: the thicker bar's ends and its wall with two mouths, and the thinner bar's ends and the two outer
  pieces of its wall. The common part has three: two patches of the thicker bar's wall, and the thinner bar's wall between them.
- The mouths lie alike about Foot (a half turn about n swaps them), so each patch has half of As, and each outer piece of the
  thinner wall is the wall up to Foot less half of Ab.
- A union keeps the outer side of both walls at a mouth, so its mouths are concave and each loop runs as in a cut shaft. The
  common part keeps the inner side of both, so its mouths are convex and both loops run the other way.
- Every face of the common part is made of straight lines that end on the mouths, so its box is the box of the two mouths. Each
  side is a largest value of a linear function over eight arcs, enclosed by halving cells until both ends of the enclosure are
  close, or until a fixed number of cells is read. The cells still open then count at their upper ends, which widens the bound.
- The two pieces of one wall have the same origins. `cutshape.Pair` matches the exact faces to the mesh's faces by origins,
  and asks the record (`cutshape.Sided`) for the side of the shaft where two faces share them.
- `Document.IntersectionVolume` builds the same common part as `Intersect` and returns its volume, so the two agree and fall
  back together.
