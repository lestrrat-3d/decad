# Flats on a turned shaft

`Cut(shaft, tool)` builds exact faces and no mesh where the shaft is a turned solid and the tool takes flats, ramps or steps
off it beside its axis. Every other pair takes the Boolean it always took.

## 1. Two shapes

The body has two shapes, as a bored shaft has (`agent-docs/bored-shaft-design.md` §1).

- Its own shape is `flatshaft.Payload`: the shaft's `Revolve` record and one tool prism for each flat. `flatshaft.Build` states
  it. A further `Cut` of the same class adds to the record.
- Its second shape is a mesh, built by the first reader that needs one. `internal/crossmesh/flat.go` builds it straight from
  the exact faces (§6). Where that declines, the Boolean of the same two operands builds it.
- `exactBars` (`bore_direct.go`) dispatches the cut, and `Body.spare` holds the recipe of the ordinary Boolean mesh, which
  `Refine` reads.
- `Copy` and `Transform` place the second shape. STEP export writes that shape too.

## 2. The class

- **Target.** A solid full `Revolve` about one of its sketch plane's own axes, under the conditions of
  `revolveplan.Payload.RoundWalls` on the turn, the axis and the frame (`revolveplan.Payload.AxialMeridian`).
- **Tool.** One prism of whole lines without holes or a displacement, or one body of such prisms that are proven apart
  (`apartrecord.Payload`). A prism's sweep is along the axis or across it, to rounding (`square`, 2⁻³²). `outlineOf` reads it as
  an outline: corners at a distance `u` from the axis, along one direction across it, and a height `z`.
- **Flat.** The sides of the outline that are not proven outside the shaft follow one another up the axis. They give one distance
  `d(z) > 0` from the axis, linear between corners. Only the first and the last may lie square to the axis, where they leave a
  step. Every other side of the tool is proven clear of the shaft.
- **Shaft beside the flat.** Over the tool's heights the meridian is whole lines with one radius `r(z)` at each height, so the
  solid there is the whole disc of that radius. A bore, a groove beside the flat or an arc there is outside the class.
- **Several flats.** Their height ranges are proven apart, so no two share a wall's rim. They may face different directions.
- **Order.** The order of any two heights, and the sign of `r − d` at each of them, is proven with outward-rounded intervals. A
  pair left open, such as a flat that ends at a shoulder or that touches the wall without cutting it, is outside the class.

A pair that another exact route states keeps that route. A level flat over the whole length of a plain round bar is such a
pair, and so is one tool of level flats on a shaft of cylinders where an exact route takes it
(`agent-docs/prism-boolean-design.md` Part G §3 "Revolved shaft as a prism"). For the second kind
(`flatshaft.Payload.Stepped`) `performBoolean` runs every exact route of the Boolean first, and comes back to this one where
they all miss (`booleandispatch.Hooks.NoMesh`).

No part of the code decides whether an edge on a cone is an ellipse, a parabola or a hyperbola: the formulas below hold for
all three, and the slopes that separate them can be equal to rounding.

**2D answers.** The crossings of `r(z)` and `d(z)` are crossings of two lines, which decad encloses itself instead of asking
`sketch`. They only bound readings and the ends of edges, and never become recorded entities, so the exception of
`agent-docs/prism-boolean-design.md` Part T applies. The record holds the two operands as they were drawn.

## 3. Pieces

`flatshaft.Layout` splits each flat at the ends of the walls and at the corners of the outline. Over one `Piece`, `r` and `d` are
both linear and `r > d`, but for an end where the flat runs out of the shaft. There `r = d`, at one point.

## 4. Readings

With `w = sqrt((r − d)(r + d))` and `a = acos(d/r) = 2·atan(w/(r + d))`, a piece takes these from the shaft:

| Reading | Integrand over `z` |
|---|---|
| Volume | `r²·a − d·w` |
| Wall area | `2·r·a·sqrt(1 + r'²)` |
| Area of the flat's side | `2·w·sqrt(1 + d'²)` |
| First moment along the flat's direction | `2/3·w³` |
| First moment along the axis | `z·(r²·a − d·w)` |
| Length of one edge between side and wall | `sqrt(1 + d'² + w'²)` with `w·w' = r·r' − d·d'` |

A segment cut from a flat face across the axis has the area `r²·a − d·w`. Where the flat runs out, `z` moves from that place by
`t²` times the piece's length. `w` is then `t` times a root that stays positive, so every integrand is smooth. `Piece.sum` is
the interval Taylor quadrature of the bored shaft. `arctan` halves its angle twice and encloses the rest of an alternating
series by its next term.

`Body.MassProperties` integrates the inertia too, with the second moments of each segment, and needs no mesh. With `c = d/r` and
`s = w/r`, the integrals of `u²` and `v²` over a segment are `r⁴·a/4 − w·d·(d² − w²)/4` and
`r⁴·a/4 − r²·w·d/3 + w·d·(d² − w²)/12`, where `v` runs across the flat.

The body's volume, area and centroid are the shaft's own less these, with the map charge of every operand.

**Box.** Along each axis of the world the result goes as far as the shaft did, or less where a flat took the farthest point.
`builder.reach` proves that a whole circle that far along is left, or else searches the cut walls for the farthest place.

## 5. Faces and edges

The shaft's faces come from its own build and keep their order, surfaces and origins. Each flat adds one face for each side that
meets the shaft and one for each step, with the surface, origins and normal record of the tool's face, turned over.

| Edge | Curve |
|---|---|
| A level side on a cylinder, and every line across the axis | `Line3` |
| A ramp on a cylinder | `Ellipse3` |
| Any side on a cone | `NURBSCurve` |
| A step on its wall, and what is left of a cut rim | `Arc3` |

An edge that runs over the place where its flat runs out is one edge. `Edge.Length` answers for every edge.
`Layout.Edges` lists them with the face on each side, and both the topology and the mesh are made from that list.

## 6. The mesh

`crossmesh.BuildFlat` takes the shaft's own mesh at 17/20 of the chord its Boolean would use. It makes anew the strips of
each wall that a flat meets, and every flat face that a flat cuts. A strip lies between two neighbouring lines of the wall. The
mesh gets up to 23 more lines where a corner of a flat would lie close beside one. On a line at the angle `t` from the flat's
direction the flat is at the height where `r(z)·cos t = d(z)`, which is linear in `z`. Between two lines an edge gets further
corners where its chord would lie too far from it. `departs` bounds that distance by the second derivative of the edge.

**Volume.** Take the wall of radius `r(z) ≥ 0`, linear over `[z0, z1]`, and the strip with middle direction `m` and half angle
`h`. Let

    K = { (p, z) : z0 ≤ z ≤ z1, |p| ≤ r(z), m·p ≥ r(z)·cos h }

`|p| − r(z)` is convex and the other two conditions are half-spaces, so `K` is convex. This holds on a cone as on a cylinder. `K`
is what lies between the true wall over the strip and the plane through the strip's two lines. Then:

1. `K` holds the true wall of the strip. It also holds both lines, and so the two facets of the shaft's own mesh.
2. Every corner that a flat adds in the strip lies on the true wall, so it is in `K`. So are the facets on those corners, and
   every chord between two of them.
3. An edge of a flat is split at every line it crosses, so each of its parts and the chord of that part are in one `K`. The
   straight move from the part to its chord stays in `K`.
4. The new facets and what is left of the true wall therefore bound, with those moves, a part of `K`.
5. The moves on a flat face, a ramp, a step or an end of the shaft lie in the plane of that face and sweep no volume. Each move
   is used by the two faces at its edge in opposite directions, so the moves cancel in the sum over all faces.

So the symmetric difference of the new mesh and the true result lies in the union of the `K` of all strips. The shaft's own mesh
has facets only on the lines, so its symmetric difference with the whole shaft is exactly that union, for lines at their true
places. Its stated `VolSymDiff` bounds the volume of that union. The new mesh therefore takes `VolSymDiff` and its located cells
unchanged, and adds only the volume that moving the corners from their true places to the held ones sweeps.

**Area.** A facet and the wall over it are compared through their common projection on the plane of the strip's two lines. With
`x` the place between the lines, from −1 to 1, the wall is at most `(1 + x²·stretch)/f` times that projection, where `f` is the
cosine between the plane and the wall at the strip's middle: `f² ≥ 1 − (1 − cos h)²`, and `f = 1` on a cylinder. The
larger of the two excesses is charged. Each chord of a curved edge also charges its length times its distance from the
edge, once for a flat face and twice for a wall.

**Bounds.** A corner states at least the root of the squares of the strip's sagitta and of the distance of the chords there, plus
the distance of the held corners from their true places.

`Mesh.Check` compares the new facets with every other facet, at the first verification.

## 7. Later operations

A later Boolean reads the mesh of §6 (`askMeshes` does not ask for the ordinary one). Its flat faces are whole polygons, and
its bounds are no wider than the ordinary mesh's. A command that refuses it runs once more on the ordinary mesh.
