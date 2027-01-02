# Cones across the sides of a prism

`Cut(prism, tool)` builds exact faces and no mesh where the tool's cone runs out over a flat side of a straight prism: the
corners taken off a nut or a bolt head, or a countersink wider than the part beside it. Every other pair takes the Boolean it
always took. `Union` of such a body and a round solid on the cones' axis, as of a bolt's head and its shank, keeps exact faces too
(§8).

## 1. Two shapes

The body has two shapes, as a bored shaft has (`agent-docs/bored-shaft-design.md` §1).

- Its own shape is `conedprism.Payload`: the prism's record and one turned tool for each cone. `conedprism.Build` states it. A
  further `Cut` of the same class adds to the record, and so does a `Union` of §8.
- Its second shape is a mesh, built by the first reader that needs one. `internal/crossmesh/coned.go` builds it straight from
  the exact faces (§6). Where that declines, the Boolean of the same two operands builds it.
- `exactBars` (`bore_direct.go`) dispatches the cut and the union, and `Body.spare` holds the recipe of the ordinary Boolean
  mesh, which later operations read (§7).
- A `Copy` or `Transform` that turns or shifts the body moves the record (`conedprism.Moved`). Any other placement reads the
  ordinary mesh.

## 2. The class

- **Target.** A straight prism that is one solid, or a body of this class. Its outline is 3 to 64 whole lines, in any shape
  that holds the cones' axis strictly inside, and its holes are at most 64 whole circles. It carries no displacement.
- **Tool.** A solid full `Revolve` about one of its sketch plane's own axes (`revolveplan.Payload.AxialMeridian`). Its axis is
  along the prism's sweep to rounding (`square`, 2⁻³⁰ of the prism's size), at any place. Where one hole of the prism is about
  that axis, it is the **bore**.
- **Cone.** Exactly one line of the meridian meets the range of radii and heights that the prism fills, and it is slanted. At
  the distance `ρ` from the axis it lies `k·(ρ − b)` below one end of the prism, with `2⁻¹⁰ ≤ |k| ≤ 2¹⁰`. Every other line of the
  meridian is proven clear of that range, so the tool inside it is one side of the cone.
  - `k > 0` takes the corners off. The cone leaves the prism past its farthest corner.
  - `k < 0` opens from the bore. The cone leaves the prism by the bore's wall, below the end and above the other one.
- **Crossing.** At least one cone meets a side. A cone that stays inside every side is left to the routes of
  `agent-docs/prism-boolean-design.md`.
- **Several cones.** Each end takes at most one cone of each kind, and the two circles `ρ = b` of one end are in order. The depths of
  two cones of a kind on opposite ends add up to less than the prism's height at the radius where both are deepest. The
  depth, taken as zero where a cone removes nothing, is convex in `ρ`, so no point is taken twice.
- **Other holes.** Each is proven inside the circle of a cone with `k > 0`, or outside that of one with `k < 0`.
- **Order.** Every comparison is proven with outward-rounded intervals. A pair left open is outside the class, such as a circle
  that touches a side or passes through a corner.

No number of sides, angle or size is singled out, and the outline need not be regular.

**2D answers.** The crossings of a cone's circle and a side are crossings of a circle and a line, which decad encloses itself
instead of asking `sketch`. They only bound readings and the ends of edges, and never become recorded entities, so the
exception of `agent-docs/prism-boolean-design.md` Part T applies. The record holds the operands as they were drawn.

**Placement.** Where the tool stands under the prism's own placement and its axis is exactly along the sweep, `axisOf`
compares the two records as they stand. The bounds then hold only the rounding of a few products.

## 3. Spans

A side at the distance `h` from the axis has the points `h·n + x·a`, with the radius `R(x) = sqrt(h² + x²)`. `conedprism.Layout`
splits its edge at each end of the prism where a circle `R = b` crosses it. Each `Span` is then a part of the end's edge or a part
of one cone. A side whose span lies on a cone has `h > 0`.

A cone that reaches only the corners leaves one face for each of them, and these share the names of the tool's one face.
`Payload.Piece` tells them apart by the arc of the circle that each lies over.

## 4. Readings

With `b` and `k` of the cone, the integrals over one span are made of `∫dx`, `∫R dx = (x·R + h²·arsinh(x/h))/2` and the angle `θ`
that the span covers.

| Reading | Value over one span |
|---|---|
| Volume | `k·(h·∫R dx/3 − b·h·∫dx/2 + b³·θ/6)` |
| Area taken from the side | `k·(∫R dx − b·∫dx)` |
| First moments | The integrals of `(cos, sin)·(R⁴/4 − b·R³/3 + b⁴/12)` over the angle, times `k` |
| First moment from the end | Half of `k²·∫(ρ − b)²·ρ dρ` over the angle |

A cone that opens from the bore takes the whole ring from the bore to its circle, less the sectors beyond the sides. The area
of a cone is that of its shadow on the end times `sqrt(1 + k²)`. The shadow is bounded by lines, arcs and circles, and
`Layout.plan` sums them round its loops.

`Edge.Length` of a curve is the integral of `sqrt(1 + k²·x²/R²)`, by the interval Taylor quadrature of the bored shaft.

Where the area is in the class of `internal/chamferarea`, the payload carries its exact record through later cuts and moves
(`chamferarea.Next`, `chamferarea.Stated`), and the body states the area to the last place.

The box reads the corners and the farthest points of the curves (`bounds.go`).

## 5. Faces and edges

The prism's faces keep their order, surfaces and names. Each cone adds its faces, with the surface, names and normal record of
the tool's face, turned over.

| Edge | Curve |
|---|---|
| A side on an end, and a side on a side | `Line3` |
| A side on a cone | `NURBSCurve` |
| A cone on an end | `Circle3`, or `Arc3` where a side cuts the circle |
| A hole on an end or on a cone | `Circle3` |

The curve of a side on a cone is a part of a hyperbola. `Layout.Edges` lists the edges with the face on each side, and both the
topology and the mesh are made from that list.

## 6. The mesh

`crossmesh.BuildConed` lays rays from the axis through every corner that a cone has on a side, and divides the angles between
them until each facet keeps within the chord. Its chord is the sum of those that the two operands' meshes would take, which is
what the ordinary Boolean mesh departs by. All corners on a cone or on the bore lie on rays, and two lines of a cone meet at its
tip. The two facets between neighbouring rays therefore lie in one plane.

**Volume.** Between two rays the depth `k·(ρ − b)` is convex where `k > 0` and concave where `k < 0`. The facets have it right
on both rays and are linear between, so they lie on one side of the cone throughout. The volume between them is the difference
of the volumes above each, and §4 states the cone's in closed form. The bore's wall and every other hole are charged their circle's
segments times the full height, and so is the strip of a countersink between the bore's circle and its chord. The flat faces
move in their own planes and sweep no volume.

**Area.** With `q` the sine of half the angle between two rays, the facets' slope is at most `|k|/sqrt(1 − q²)`. The excess over the
shared shadow is charged, and where only one of the two has a shadow, between a circle and its chord, all of it. Each flat
face charges the area between its curved edges and their chords.

**Bounds.** A corner states how far the cone, the bore and the curves at its facets lie from those facets, plus the distance of
the held corners from their true places. `coneOff` turns the height of a circle's segment into the distance on the cone.

`Mesh.Check` compares every pair of facets at the first verification.

## 7. Later operations

- A later Boolean, blend, mirror, scale or pattern reads the ordinary Boolean mesh (`askMeshes`, `askPocketBlend`), and so gives
  the result it gives without this record. Where a later pair allows only a finer mesh than the ordinary one, as a second
  countersink in the same plate can, the operation builds that mesh again (`rewallRefused`,
  `agent-docs/faceted-vertex-bounds-design.md` §5). The mesh of §6 splits the rims of a blend between its rays.
- An edge query with `Circular` or `LongerThan` is answered on the ordinary mesh too (`pocketEdges`), whose picks a blend can
  take. That mesh states the circles of a cone and the curves only as facets. Every other query reads the exact edges.
- A later `Cut` by a cone takes the ordinary Boolean where the body has a joined solid: the tool could take a part of that solid
  beyond the end.
- `Verify`, `Tessellate`, the exports, sections, distances and `MassProperties` read the mesh of §6. STEP writes the exact faces, and the
  curves between sides and cones as hyperbolas (`agent-docs/step-export-design.md` "Hyperbola edges"). Each such edge states how far
  its true curve lies from the hyperbola of the two held surfaces: with p and c the distances from the held plane and, across the
  axis, the held cone, that is at most `p + (p + c)/tan α` plus the plane's lean and the rounding (`meeting.go`).

## 8. A joined round solid

`Union(a, b)` takes the operands in either order. One is a body of this class, and the other is a round solid: a full `Revolve`
read by `AxialMeridian`, or the plain `Extrude` of one circle.

**Class.**

- The prism has no bore, so no cone opens from one. Each end takes at most one joined solid.
- The solid's axis is the cones' axis, to the same rounding as a tool's (§2). Its section is one loop of lines that touches the
  axis.
- Exactly one line of the section crosses the plane of one end, at the radius `a`, and no corner lies in that plane.
- The part on the prism's side of the plane stays within a radius that is proven less than the distance of every side, the
  circle of every cone and the near edge of every hole. It ends before the other end. The prism therefore holds it all, and the
  union is the prism and the part beyond the plane.
- The part beyond the plane may have any lines, also ones that widen it past the prism or lead back toward the end. It ends on
  the axis with a flat face, and each of its corners turns by a proven side.

**Record.** `Payload.Joins` holds the operand, and `Layout.Posts` the chain of its section from the end to the axis: `Rings` are
the corners and `Walls` the lines between them.

**Readings.** A line from `(r₀, z₀)` to `(r₁, z₁)`, with `z` away from the end, adds `π·(r₀² + r₀r₁ + r₁²)·(z₁ − z₀)/3` to the volume,
which is negative for a line that leads back. It adds the matching moment, and its face has the area `π·(r₀ + r₁)·slant`. The end loses
the disc of radius `a`.

**Faces and edges.** The end gets a loop about the disc. Each wall keeps the surface, names and normal record of the operand's
face, and each ring is a `Circle3`. An operand's face that lies wholly inside the prism is gone.

**Mesh.** The corners of each ring lie on the rays of §6, which are divided until the widest ring keeps the chord too. The facets
of a wall between two rays lie in one plane. They are charged the circle's segment of the wider ring times the wall's height, and
the difference of the two areas in closed form.
The chord is the least that the Booleans of the operands take, not the sum of §6: the joined solid meets no cone, so its own Boolean
states one chord.
