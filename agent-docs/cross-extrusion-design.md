# The common part of two crossing extrusions

`Intersect` of two straight extrusions whose sweeps are at right angles builds exact faces and no mesh where every wall
is flat or round and each slice across both outlines is one interval. The package is `internal/crossprism/`. Every other
pair takes the route it always took.

## 1. Coordinates

`w` runs along the normal to both sweeps, `u` along the first extrusion's sweep and `v` along the second's. The first
outline lies in the (`v`, `w`) plane and bounds `v`. The second lies in the (`u`, `w`) plane and bounds `u`. At one `w`
the common part is therefore the product of two intervals, a rectangle. The whole body is a stack of such rectangles, so it
is one lump with one shell, no cavity and no hole. The record keeps the first operand's frame and placement.

## 2. Accepted input

Every gate refuses silently, and a refused pair goes on to the mesh Boolean.

- Both operands are solid prisms with one outer loop, no hole, no section or level displacement and no carrier record.
  Each outline has at most `maxWalls` walls.
- The two frames hold the same three axis vectors, bit for bit up to sign and order, with the sweeps along different
  ones. Both placements have the same basis. The offset between the frames is solved in rationals. A pair that is a hair
  off square is refused, never squared up.
- Every recorded segment is a line exactly along an outline axis, a circle or an arc.
- After clipping (§3), every `w` between the ends of the body meets each outline in exactly one interval.
- Two distinct coordinates are equal, or at least `apart` times the operands' reach from each other. So two outlines that
  nearly touch, or nearly share a level, are refused.
- The two walls of an outline are proven more than that far apart between its levels as well. They may meet only at an end
  of the body. Two bites that touch from both sides are refused: the body would touch itself along a line there.
- Two round walls that bulge away from each other and run level at one `w` are refused: the body would touch itself there.

The route is the last one before the mesh in `booleandispatch.BodyScaled`. It runs only for a caller that puts the mesh
off, so a build that wants the mesh gets the mesh. A prism result, such as a box that only shortens the other operand, is
found by an earlier route.

## 3. Outlines

An outline is read into slabs between levels of `w`, each with a low and a high wall. An arc is split where its circle
runs level or upright, so each wall is single-valued in `w` and turns one way. Each outline is then clipped to the other
extrusion's two caps, and the two stacks are merged over one list of levels.

Coordinates stay rational. The only other number is the height at which a cap meets a circle, `mid ± √square`, which is
enclosed and carries its two rationals, so two equal heights are recognised exactly.

This package clips the outlines itself and does not ask `sketch`. The levels of the two outlines have to be ordered
against each other and against each cap's place on the circle, and `sketch` gives that place as a float without a bound.
One clip is a single square root, so the exact answer is also much faster than a scene.

A recorded arc end that lies within `snap` times the reach of a quarter of its circle is read as that quarter. The distance
it moved, the radius bound and the rounding of a centre are the displacement of that arc. `Delta` adds them up with the error
of every level, and bounds how far a held point is from the operand's own. `Moved` adds up only the displacements of the
walls that are left after the clipping.

## 4. Faces and edges

A face is a maximal set of cells that touch and lie on one source surface: a wall of either extrusion, a cap, or a level
side. It keeps every origin of the operand faces it lies on, as the mesh result does.

An edge is a chain of cell borders between the same two faces. It ends where two round walls both run level, since the line
that goes on from there leaves in another direction. A chain that closes keeps one vertex. The curve is:

| Walls | Curve |
|---|---|
| flat and flat | `Line3` |
| round and flat | `Arc3` or `Circle3`, with its bound |
| round and round, one radius and one centre height | `Ellipse3`, a part of one plane section |
| round and round otherwise | `NURBSCurve`, whose zero value names a space curve with no closed form here |

A line where one side runs on smoothly into another is tangent. It is neither convex nor concave, as in a prism. A wall
that is level at the line and folds back over the material leaves a knife edge, which is convex.

## 5. Readings

Volume, first and second moments, wall areas and the lengths of the space curves are integrals over `w` of products of
wall places. In each slab `w` is replaced by a polynomial in `t` that runs level where a wall runs level, which makes every
integrand smooth. Taylor expansions over intervals (`intervaljet.Series`) enclose each cell's share: the terms below an
even order at the middle, and that order's coefficient over the whole cell. A cell is halved until its remainder is small.

The integrals enclose the levels with their errors, so only `Moved` is charged on top: in the volume as the strip along
each outline times the other extent. Wall areas and edge lengths charge `Moved + √(8·R·Moved)`, since near a level point
a displaced circle moves its wall by a root. The placement is charged as a prism's is.

The box takes the walls' extremes, which are at levels for an axis of the record and on round walls otherwise.
`MassProperties` integrates the second moments in the same way, when it is first asked.

## 6. Mesh

Every slab is cut into rows at shared values of `w`, close enough that no chord leaves its circle by more than the
request. All faces use the same rows, so the mesh closes without a stitch. Each facet of a round wall has its corners on
that wall. The mesh states the largest sagitta as its bound and the circles' segment areas as its volume difference.

## 7. Later operations

`Verify`, the measurements, the mesher, the exporters, `Copy`, `Transform` and `Mirrored` read the record. Every later
Boolean, blend, shell, hole or draft answers as on the mesh Boolean of the same two operands: `Body.spare` keeps its recipe,
`readsPairMesh` puts it in the place of the body, and it is built once, by the first operation that needs it. So do
`Section`, the wall, undercut and concave-radius surveys, and the motion engine.

The first such operation pays for the record and for the mesh. The record's share is small beside the mesh, but for two
equal crossing rods, whose mesh Boolean is itself quick.
