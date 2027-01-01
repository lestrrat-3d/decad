# Round bores through a round shaft

`Cut(shaft, bore)` builds exact faces and no mesh where the shaft is one extruded circle, or the result of earlier such
cuts, and the bore is one extruded circle whose wall passes the shaft's wall as two separate closed mouths, or as one
where the hole is blind: the tool ends inside the shaft. `Intersect` of the shaft with such a blind tool is exact too. Every
other pair takes the Boolean it always took, but for the pipes of §7. The cost of one cut does not depend on a tolerance or on the number of earlier
bores, except for one clearance proof against each of them.

## 1. Two shapes

The body has two shapes, as a directly threaded part has (`agent-docs/thread-surface-design.md` §2, `cut_shape.go`).

- Its own shape is `boredshaft.Payload`: the shaft's prism and one tool prism for each bore. `boredshaft.Build` states it.
- Its second shape is a mesh, built by the first reader that needs one, under the producer the cut reserved.
  `internal/crossmesh/` builds it straight from the exact faces of all the bores at once (§8), so a chain of bores is meshed
  once. Where it declines, the Boolean of the same two operands builds it.
- `directBars` (`bore_direct.go`) runs in `performBoolean` before the operands are read as cut, and only where
  `Document.DefersBuild` allows. It reads the target's own node, so a chain of bores builds no mesh.
  `Hole` reaches the same build, `deferredBars`, through `combineTools`, and commits it as its own operation. Its site is read
  from the second shape, so each further `Hole` builds the mesh of the part drilled so far.
- `Body.spare` holds the recipe of the ordinary Boolean mesh as well (`agent-docs/prism-boolean-design.md` Part G §3). A command
  that refuses the second shape runs once more on that mesh, as `Refine` does, which takes only the history of mesh Booleans.
  A Boolean that no exact route takes, or a placement, reads the ordinary mesh from the start (`askMeshes`), so the other operand's flat faces
  stay whole, and reads the second shape only where the ordinary mesh refuses.
- `cutShape.exact` marks the body. The own shape has no mesh of its own, so `readerMesh` and `Verify` read the second shape
  at once instead of first trying the own one.

## 2. Faces and edges

The shaft's two ends and its wall come from `prismrecord.Build` and keep the origins the shaft had before its first bore.
Each bore adds one face, turned inward, with what the tool's wall carried: its origins, its cylinder and the record that
charges a normal read from that cylinder (`topo.NormalRecord`). The bore's wall is that same denoted cylinder, so no place
or axis rounded here stands for it. Each bore also adds two closed edges. An edge is a
`surfacegeom.CylinderCrossing3{Shaft, Bore, Far}`, shown as the public `decad.CylinderCrossing`; it has one vertex, at the
point of the mouth farthest along the normal to both axes. Each mouth is a hole loop of the shaft's wall and a loop of the
bore's wall. A blind bore has one mouth and one edge, and one more face: the flat end of the tool inside the shaft,
reversed, whose rim is the first loop of the bore's wall (`floorOf`).

## 3. The class

With `a` the angle between the axes, `n` the unit normal to both, `e` the offset of the bore's axis from the shaft's along
`n`, `R` and `r` the radii, and Foot the bore's axis point nearest the shaft's axis, `boredshaft.Measure` and
`Payload.cuts` prove with outward-rounded intervals:

- The two held places are off by at most `2⁻³²·R` (`level`), which is rounding. A pair placed less exactly, such as one whose
  frame origin and placement cancel, takes the Boolean.
- `|e| + r < R`, so the mouths are two separate closed curves without a tangency.
- `sin a ≥ 1/8`.
- Every removed point has a height within `(r + R·|cos a|)/sin a` of Foot's, and that slab lies strictly between the ends.
- Each end of the tool lies farther along its axis from Foot than `(R + r·|cos a|)/sin a`, the reach of any removed point, or
  one end lies inside: nearer than `(sqrt(R² − (|e| + r)²) − r·|cos a|)/sin a`, so that its whole flat end is inside the
  shaft (`stopsInside`).
- The new bore is clear of each earlier one (`boredshaft.Clear`). Every point a bore removes lies within `r` of the piece of
  its axis inside that reach about Foot, cut off at a blind end. Two bores are clear where their height slabs are disjoint,
  where the flat end of one lies between all that the two remove (`beyondEnd`), or where interval
  bisection over the two axis parameters proves the pieces farther apart than the sum of the radii. The centre line clipped
  to the shaft is not used: it does not cover every removed point.

`boredshaft.place` proves all of the above but the four integrals of §5, which cost far more, so a pair that is refused
pays for none of them.

No proof starts from a rounded position. Each prism's held centre is charged its own lift bound
(`prismrecord.Payload.PointBound`), which covers a frame origin and a placement that cancel, and each held map its defect
from a rigid one (`LiftFactor`): the bore's position is widened by both centres' bounds, and every radius, length, direction
and coordinate by four times the defects, which covers the stretch and shear of a section across an axis, plus `frameSlack`
for the rounding of the reading itself. That rounding and the stretch act on lengths of the two bodies and, in the bore's
position, on the offset between the two centres. The position is first charged by both centres' distances from the origin;
where that exceeds `level`, as far from the origin it does, it is charged by twice the offset instead, the centres' own
bounds staying as they are. A pair any proof leaves open is outside the class.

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

`x = ±r(1 − t²)/(1 + t²)` maps each half to `t` in `[0, 1]` and removes the end singularity. Each cell of `t` is
integrated from its Taylor expansion about the middle, with coefficients enclosed up to order 8 (`series.go`). The terms
below an even degree are read at the middle and the coefficient of that degree over the whole cell, which encloses the
integral at every even degree, so the narrowest is taken and the bound is proven, not sampled. A cell is halved, down to
1/512, while that narrowest remainder is wider than `2⁻³⁰` times the cell's width and the integrand's size on the four
first cells. Bores are proven apart, so the body's volume is the shaft's less each removed interval, and
its centroid the quotient of the remaining first moment and volume. The mouth edges are computed with no length, and their first `Edge.Length` reading encloses
one (§5 "Mouth length").

**Mouth length.** A mouth's point is `x` along `n`, `y = ±sqrt(r² − x²)` across and `(±w + y·cos a)/sin a` along the
bore, `w = sqrt(R² − (e + x)²)`, three orthonormal directions, so

`L = ∫ Σ± sqrt(r² + ((±(e + x)·|y|/w + x·cos a)/sin a)²) / |y| dx` over `x` from `−r` to `r`.

Both mouths of a cut have it. The same quadrature reads it. The bound holds the Taylor remainder and the widths of §3's
enclosures of `R`, `r`, `e`, `sin a` and `cos a`.

The integrand is that of two round cylinders. It is read only where one linear map carries two exactly round ones onto the
shaft and the bore (`roundTogether`): both frames are exact isometries, and the two placements are one map or exact
isometries too. What that map stretches is charged as for every other length. Where the two maps differ by rounding, as
for a bore whose sketch plane is turned by an angle with no exact cosine, the shaft can see an elliptic bore whose speed
and its derivatives no enclosure here covers, and `Edge.Length` refuses.

The length is computed on the first `Edge.Length` call and kept, since it costs about a third as much as the rest of a
small cut; an enclosure that comes out unbounded leaves `Edge.Length` refusing. The edge node stays
`LengthUnbounded`, so no other reader of an edge's length uses it.

A blind bore removes half of the through bore's volume and areas, moved by where its floor is (`Cut.taken`, "Crossing
bars" below), and adds the floor's area `πr²`.

**Inertia.** `boredshaft.Payload.UnitInertia` states a shaft or a pipe as its prism's moments less each bore's. A removed
point is `Foot + x·n + y·m + s·d` with `m = d × n`, and integrating over `s` and then `y` leaves three more integrals over
`x`, of `x²·h·w`, `h³·w` and `h·w³` with `h² = r² − x²` and `w² = R² − (e + x)²`, summed as above. A blind bore's odd
moments are moments of the disc `x² + y² ≤ r²`, and its even ones half the through bore's less the disc's up to the floor.
A pipe's bore takes what it takes at `R` less what it takes at `Ri`. Rounded maps can leave a section slightly elliptic
or a floor slightly tilted. `Cut.Slip` bounds, across the shaft, how far the stated wall or floor lies from the denoted
one, so the two removed sets differ only within `Slip` of the radius or, inside the cylinder, of the floor's height. Each
moment is widened by the volume of that shell times the farthest distance, or its square.

## 6. Readers

| Reader | Shape read |
|---|---|
| Volume, Area, Centroid, Faces, Edges, selectors | own |
| `MassProperties` | own, where §5 states the inertia, and else second |
| A later bore in the class | own, plus one tool |
| `Body.Section` | the two operands, through the operation history (`agent-docs/section-design.md`); refused where an operand is itself a Boolean result |
| `LocatePoint` | the operands, through the operation history (`agent-docs/point-containment-design.md` §8); second where they leave the point open |
| Tessellate and every reader of a mesh | second, with facets named by the own faces where the two shapes' faces match |
| Verify | second, or the own one with the refusal as its held check where the second was refused |
| Any other operation | second, as for every body with two shapes |

A placement composes its motion with the placement of the shape it is given. The own shape has the shaft's, and the second
one, a mesh in the world, has none. Where the record carries the motion ("Copies and placements"), the own shape is placed
and the second one is made anew.

An edge query on the second shape also takes `EndpointAt` with an end read from the own shape, since that is the public one.
`boredshaft.PairEdges` finds the edge it stands for: the one between the same two faces, on the same side of the shaft.

Only running the Boolean proves that it will not refuse, and the cut does not run it. Where §8 declines the mesh and the first
reader finds that the Boolean refuses too, `cutShape.refused` keeps that refusal, which names the cut. Every reader of a
mesh and every later operation returns it, and the body's held check (`topo.HeldCheck`) gives it to `Verify`, which then
never reports `Sound`. Where §5 states no inertia, `Body.MassProperties` is refused before `Verify` without building the second shape. The mesh of a
later bore rests on the shaft and the tools (`cutShape.parts`), and not on the refused mesh.

## 7. Bores through both walls of a pipe

A pipe is a shaft whose section is one whole circle with one whole circle about the same centre as its hole, and
`boredshaft.Of` takes it where the bore of §3 also passes inside the hole's radius: `Measure` proves `|e| + r < Ri` for
the inner radius `Ri`, as it proves `|e| + r < R` for the outer one. A bore that grazes the hollow, misses it or touches
its wall is outside the class. §3's other conditions are those of the outer radius, so two bores must be clear of each
other as in a solid shaft, whether or not they meet only in the hollow.

A plain full-revolution tube also enters this path through its one exact `TubeSteps` prism. The prism's four face
roles pair with the meridian segments of the two walls and end faces, so the cut keeps the turned tube's provenance.

- **Faces.** The pipe's two ends and two walls, and two walls for each bore, one on each side of the hollow. Each wall of a
  bore has one mouth on the pipe's outer wall and one on its inner wall, and both carry the tool's origins.
- **Values.** What a bore takes is what `Measure(R)` encloses less what `Measure(Ri)` encloses: the volume, the first moment
  about Foot and the area of the bore's wall. The outer wall loses `Measure(R)`'s mouths and the inner wall `Measure(Ri)`'s.
  A half turn about `n` through Foot maps both walls and the bore to themselves and swaps the two walls of the bore, so each
  has half of their area.
- **Mesh.** `crossmesh.BuildTube` meshes the two walls from the exact record (§8). The ordinary Boolean supplies the
  fallback recipe (§1).

**One wall.** A tool whose one end lies in the hollow takes one side of the above. `seat.measure` admits it only where the
whole flat end is proven inside the radius `Ri`, not its centre alone (`stopsInside`): with `E` the end's place along the
axis from Foot, `(|e| + r)² + (|E·sin a| + r·|cos a|)² < Ri²`. The half turn about `n` halves the volume, the areas and the
moment along `n`. Along the bore the halves no longer cancel: the first moment there is `±(R² − Ri²)·π·r² / (2·sin² a)`,
positive for the side the axis leaves by. The bore has one wall and the pipe gains one face.

## 8. The mesh from the exact faces

`crossmesh.Build` works in the shaft's own coordinates (`boredshaft.Model`), where every corner's true place is an interval on
both cylinders. The cylinders are chorded at the tolerances the Booleans of the same cuts ask for (`booleaneval.CutChords`):
every bore at the finest one of all bores, because that rule asks less of a bore turned from the world's axes, and the shaft at
0.9 of its finest one, because the narrow facets beside a mouth add to the area bound.

**Corners.** The shaft's lines are evenly spaced. They turn together where a mouth's end would lie beside one. A mouth has a
corner wherever a shaft line crosses it, and between those as many as keep its chords near the curve. The two mouths' corners
are paired by index, and each pair is one line of the bore's wall. Where lines cross both mouths at almost the same `t`, one pair
serves both.

**Facets.** The bore's wall is one quad for each two neighbouring lines. The shaft's wall between two of its lines is a cell. Its
boundary is the two lines, the rims and the mouths' chords, and it is triangulated by the distance along the cell's chord and the
height. Both cells beside a line read the same list of corners. The points of a line are bent inward by `2⁻²⁰` of the cell for the
triangulation alone, so that three of them are never one facet.

Of the two diagonals of a pair of triangles the cell keeps the one that crosses less of it (`triangulation.SwapEdgesWhere`),
because that one lies nearer the wall. A long diagonal can pass close under a later mouth, whose cut then leaves a thin facet that
tilts away from the wall, and a further Boolean refuses to start from it.

**Mouth chords.** A mouth's chord lies within `sqrt(c² − s²)` of the curve, where `c` is the larger of the two chord tolerances and
`s` the larger sagitta, so a facet beside it stays within `c` (Distance, below). A later Boolean of the same size asks for that much
of its operand. The chord is never held to less than a quarter of `c`.

**Flat ends.** Where a bar's axis is one of the world's, the corners of its flat ends are held at the coordinate that the bar's own
record holds there (`Model.OnEnd`), and the step to it is added to the corner's move. A face of a later operand flush with the end
then lies in exactly the same plane, as the flush rule asks (`agent-docs/flush-contact-design.md` §4.1).

**Declining.** The build looks only at the sign of each wall facet, and at whether a facet at a mouth faces the way the bore leaves the
shaft. A wrong sign leaves the mesh to the Boolean. This happens where a mouth comes within a small part of the chord tolerance
of the shaft's side. The build does not compare facets with each other. That comparison is the mesh's held check, which `Verify` runs.

**Volume error.** For a cell let `K` be the cylinder's circular segment over the cell times the shaft's height, and for a quad the
bore's segment over the quad's angles times the length between the mouths. Every `K` is convex. The true wall over the patch, the
patch with its corners at their true places, and the straight moves from its arcs to their chords all lie in `K`. Held patch minus
true patch minus the moves of its edges is a closed surface in `K`, so it bounds a solid chain there. Each move is used by two
patches in opposite directions and cancels in the sum. So the two solids differ only inside the union of the `K`, whose volumes
are added up (`VolSymDiff`) and located in boxes. The boxes and a further charge cover the corners' move to their held places.
The proof does not need the held facets to be free of crossings.

**Distance.** A facet lies within the sagitta `s` of its wall along the radius. A mouth lies within `e` of its chord, at most
`dt²/8` times an interval bound of its second derivative. The two are at right angles, so the bound of a facet at a mouth is
`sqrt(s² + e²)`.

**Area.** A facet and the wall over it are both at least their common projection, so they differ by at most the larger of two
excesses: the facet's over the projection, and the wall's, which is the projection times the mean stretch of the cylinder over it.
Each facet is charged that larger one.
Over a point at the share `x` of the cell's half width the stretch is at most `x²` times the one at a line, and the mean of `x²`
over a triangle is `(Σx² + (Σx)²)/12`. A quad's strip has every corner's angle from its middle bounded. Where the two mouths' corners
of a line are not one place in the bore's cross-section, the quads beside it are charged the largest stretch and not the mean, and the line pays the area between the
places on the wall that it stands for in the two strips. Each mouth chord is charged its length times `e` on both walls. All
charges are positive, so any set of facets has at most their sum.

**Stated volume and area.** The mesh stands for the same solid as the exact faces, so its body states their volume, centroid
(`heldmass.Tighter`) and surface area (`heldmass.TighterArea`), with the bounds of the integrals of §5. Those bounds say nothing
of the facets. The volume the facets enclose differs by a chord error, which stays in `VolSymDiff` and in `Mesh.Bound`, and their
area by one that stays in `AreaSlack`. Every reader of the mesh takes those. A later `Chamfer` or `Fillet` starts from the stated
area and adds only what `AreaSlack` grows by (`agent-docs/modify-design.md`, "Area from the source").

**Pipes.** `crossmesh.BuildTube` meshes a bored pipe (§7, `boredshaft.Drilled`) as two such walls sharing one list of corners,
both with the same number of lines at the same angles (the larger circle's count, turned clear of the mouth
ends of both walls): the pipe's wall, and the hole's wall built facing outward and then turned round. The two have the same
tolerance. A bore's wall runs from a mouth on one to the mouth on the other, so it has one strip for each wall of the pipe it
passes, and none for the wall a bore that ends in the hollow stops short of. A flat end is two facets between each two
neighbouring lines, so the hole's rim lies inside the pipe's. Each facet must still turn the way its end does by more than the
corners' move. Each of the hole's `K` adds material where the pipe's takes it away, and the sum of their volumes covers both.

The existing gates of the class prove the true bores apart from each other and the ends, not the sampled mouth polygons. So the
mesh's held check, which compares all of a pipe's facets, the flat ends' included, runs while the mesh is built, and a mesh it
refuses is left to the Boolean.

**A coarser mesh.** The public `Body.Tessellate` of a bored pipe builds `BuildTube` again at the asked tolerance `tol`, for the
walls and every bore, where `tol` is at least four times the chord the Booleans ask for. Without it a `tol` of 0.12 mm returns
the Booleans' mesh, many times finer, and takes far longer to build. The mesh is audited at the call's verification level and
states `Bound ≤ tol`. A build refused at `tol` runs once more at two thirds of it. Where that or the audit is refused, the
call reads the Booleans' mesh. Nothing else reads the
coarser mesh: `Verify`, later Booleans and every internal reader keep the chords of §8, and a body whose cut has been refused
is not meshed this way.

**Wall.** `Verify`'s wall reading casts a ray from each facet's centre and states only an upper bound
(`agent-docs/mesh-wall-survey-design.md`). Near a mouth these facets are larger than a Boolean's, so it states no thinner
wall beside a mouth's edge. No edge of the pipe's mouths is within the default draft allowance, so such an edge is no wall
(`agent-docs/verification-design.md` §6).

## Bores through a wall of another solid

`Of` also takes a turned solid. `revolveplan.Payload.RoundWalls` lists its round walls, for a full turn about one of the sketch
plane's own axes with a meridian of whole lines, arcs and circles. Each wall is an exact cylinder between its rims, and the
record's `Shaft` is that cylinder. `boredshaft.host` keeps the solid's own record and what its faces were called.

- **The cut.** With the bore in the class of §3 for that cylinder, its finite tool must also be apart along the axis from every
  other meridian segment that is not on the axis (`host.clear`). Over the tool's heights the meridian region is then a bounded set
  with no end but the axis and the wall, so the solid there is the cylinder, with its material inside the wall. What the tool takes
  from the solid is what it takes from the cylinder, and §5's figures hold.
- The spans are read from the record and widened by what the held map can stretch and shear them, as the tool's place is (`hold`).
- **The faces.** `Build` rebuilds the solid from its own record, checks that every face has the surface it had, and gives each its
  old origins. The mouths, the bore's wall and the figures are then added as for a plain shaft.
- **The Boolean keeps** a hole along the axis, a step, a groove or a chamfer beside the tool, a part turn, a sheet, a second hole
  through another step, and joined bars or a pipe with such a shaft.
- **The mesh.** `crossmesh.BuildTurned` takes the solid's own mesh, at the full check level, and makes anew the strips of the wall
  that a mouth meets, with §8's cell builder and the same charges. Both strips beside a line that a mouth crosses are new. The
  other facets stay as they are.
  - Volume: the difference from the true body lies in the solid mesh's own error, the circular segments over the new strips and the
    bore's quads, and what the corners sweep. Each segment is charged once.
  - Area: the solid's own figure is a sum of charges per cell and per triangle, so it holds for the facets that stay. The new facets
    are charged by §8.
  - The corners of the wall's rims are measured against the places the record gives their lines, and the largest distance moves
    every new facet. A wall whose lines are not evenly spaced, or a record with a section displacement, goes to the Boolean.
  - The lines cannot turn, so the solid is meshed with up to 23 more of them until no mouth ends within 1/16 of a strip of one.

## A bore across another bore

`Cut` takes the exact route where a round tool enters one straight side of a prism with round holes, square to that side, lies in
the section's plane, crosses one of the holes and stops inside (`boredshaft.HoleOf`). Only that one pair of bores may meet;
`Holes.Crossings` is a list so that the record can hold more. "Square" and "in the plane" are exact: the rim in the side is
published as a circle, so the dot products of the recorded frames are zero in exact arithmetic, read before the placement,
which the part and the tool share. A tool tipped by any amount, or placed apart from the part, takes the Boolean.

- **The class.** The bore from the side it enters to its floor is the shaft of §3 and the crossed hole is its bore, so `|e| + r < R`
  with R the new bore's radius, and both mouths lie between the side and the floor. A crossed hole as wide as the bore or wider
  stays with the Boolean, as do equal radii. The bore clears the two caps, every other side and every other hole.
- **What the cut removes** is the bore as the target without the hole would lose it, less the two cylinders' common part. With
  V, A and M the target's volume, area and first moment, h the bore's depth, and Vc, As, Ab and Mc as for crossing bars, the
  result has volume `V − πR²h + Vc`, area `A + 2πRh − As − Ab` (the floor makes up the mouth in the side) and first moment
  `M − πR²h·(its middle) + Mc`.
- **The faces** are the target's, with the crossed hole's wall parted in two, the bore's wall with three loops and the floor.
- **The mesh.** `crossmesh.BuildHole` takes the target's own mesh, meshes the bore and the two pieces of the hole's wall as
  joined bars turned inside out, and triangulates again the side the bore enters by and the two faces the hole ends in.

- **Refine.** A copy of the exact record keeps its original mesh if it meets the requested bound. If the mesh's
  tolerance floor is higher, the copy builds a mesh from the same faces and is published only after that mesh
  passes the requested bound and verification.

Two live bodies with equal records are one solid. `Verify` reports their overlap as that solid's volume and runs no mesh
test on the pair.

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
  and asks the record (`cutshape.Pieces`) which piece each one is where faces share them.
- `crossmesh.BuildBars` meshes both results from the exact faces with the corners, mouth chords and charges of §8. A union keeps
  the shaft's wall and rims as they are. Each outer piece of the thinner wall is one quad for each two neighbouring corners of
  its mouth, out to the corners' own lines at the bar's end. Its volume error is the bar's segment over the quad's angles times the
  length from the end to the mouth. The common part has the bore's quads turned round, and the thicker wall inside the mouths:
  every cell's chords run the other way, there are no rims, and the segment counts only over the heights the mouth has in the
  cell. The wall between the mouths is not part of a union and is charged nothing.
- A union takes further bars, in either order of the operands, each thinner than the first shaft and in the class of §3 with it.
  The sums above run over all of them. Two bars may meet inside the shaft, as in a cross fitting, because a bar adds only what it
  has outside. There they must be apart (`ClearOutside`): with e, r, a as in §3, no point of a bar outside the shaft lies nearer
  to Foot along its axis than `(sqrt(R² − (|e| + r)²) − r·|cos a|)/sin a`, so the axis pieces from there to the bar's ends must be
  farther apart than both radii. Two bars closer than that keep the Boolean, though they may still be apart.
- A joined bar may pass the wall once and end inside, where its whole flat end is proven inside the shaft (`stopsInside`). It keeps
  one mouth, one wall piece and one end. With E the place of the inner end along the axis from Foot and σ = +1 where the bar
  leaves by the far mouth or −1 by the near one, `Cut.taken` states what goes: the volume Vc/2 − σE·πr² and the area
  (As + Ab)/2 − 2πr·σE + πr². The first moment about Foot is Moment/2 along n, σ·cot a·πr⁴/4 along d × n, and
  `σ/2·((cos² a·πr⁴/4 + (R² − e²)·πr² − πr⁴/4)/sin² a − E²·πr²)` along the bar. The last two do not cancel as they do for a whole
  common part.
- Copies of one bar have the same origins on all their wall pieces. The record tells them apart by their cylinders.
- `Document.IntersectionVolume` builds the same common part as `Intersect` and returns its volume, so the two agree and fall
  back together.

## Pipes

A union of bars may then be bored: first through the thickest bar, then along each of any others. `boredshaft.Pipe` holds two
unions of bars, `Outer` and `Inner`, and the body is Outer less Inner. Bores cut in another order, or before the last join, keep
the Boolean.

- `Bars.trim` ends each bore at the flat ends of the bars it runs along and passes, so Inner lies in Outer. The bore runs along a
  bar where the two axes are parallel within `level`, and the bore's circle is proven inside the bar's at both flat ends
  (`along`). It need not share the bar's axis. The place of the end on the bore's own prism is known within a bound, which the
  prism records as `Z0Delta` and `Z1Delta`. A bore that ends in the very plane of the bar's end needs no bound.
- Inner is a joined union in the class above, with the thickest bar's bore as its shaft. So each other bore passes the wall of
  that bore, is apart from the others outside it, and ends at a bar's flat end or in the hollow. An end in a wall is refused, as
  is one inside a bar.
- What a bore's tool holds past the end that it opens must miss the other bars (`Pipe.clearOf`). The bore through the thickest
  bar needs no such check: no bar has a point as near to its axis past its ends, as §3 proves of every joined bar's heights.
- `BuildPipe` builds both unions and turns Inner inside out. Its walls face the hollow, its edges change between convex and
  concave, and its loops run the other way. Each flat end of a bore leaves a ring: the bar's end loses the disc and takes its rim
  as a second loop.
- The volume and the first moment are Outer's less Inner's. The area is the sum of both, less twice each opened disc.
- `crossmesh.BuildPipe` meshes both unions with `BuildBars` and turns Inner's facets round. An opened end is the plane polygon
  between the two rims there. The true solids differ from the two meshes in the cells of either, so their volume and area errors
  add up. With every corner at its true place a ring is the bar's end less the bore's, so it adds only its corners' move.

## Copies and placements

`Copy`, `Transform` and a placed copy of a bored shaft, crossing bars or a bored pipe keep the exact record where the motion
is no reflection (`boredshaft.Rebuild`, `movedBores`). The operands keep their frames, sections and levels, and every one
takes one shared placement: the shaft's, followed by the motion, composed once. An operand written under another
placement is first restated under the shaft's (`revolveseat.PrismUnder`), and the body stays on the mesh where that takes
a rounding. The moved record therefore denotes exactly the image of its local solid: no operand is rounded against
another, the mouth curves and the cap trims move with the body, and point queries carry a point back through the two
placements (`pointquery.readMotion`). The body is built from the moved record as a fresh cut is, but every record keeps its
measured cuts: they are stated in the shaft's own coordinates, so no integral is run again.

A moved record denotes its solid under the held placement, with whatever rounding the composition committed
(`agent-docs/interference-design.md` §3.2, `agent-docs/point-containment-design.md` §8.2), so chains of moves stay exact.
The readings take the charge of a placed prism for a map that is not an exact isometry
(`agent-docs/evaluator-design.md` §5.1), the widest of the record's prisms'.

The image's second shape is the placement of the source's second shape where that is the mesh of its faces (§8), or an
image of one, the shaft's placement followed by the motion composes with no rounding (`boredshaft.ExactImage`), and the
placed mesh's own placement delta is the motion itself. A bored pipe that holds no mesh yet builds its own
for this: meshing its moved faces proves a tilted mesh, which costs more than meshing the pipe and moving it. The other
bored bodies mesh their moved faces faster than that, so their source builds none. A mesh turned before takes
a later move as what is left after undoing its own placement, which rounds.
The placed mesh is then that of the moved record. Otherwise it is the mesh of the moved faces. A
turned image states the turn's rounding on its faces, and no blend reads such a face, so a turned body also keeps the
recipe of the mesh of its moved faces (`keepFacesMesh`). A command reads it only in one more run, after the run on the
image refuses. A composition that rounds
can drop a shift that the mesh would keep, and a mesh the Boolean built may sit apart from the faces, so neither is carried
ahead of that. Where `internal/crossmesh` declines, and under no motion, the second shape is the placement of the source's.

The image is made the other way, from the source's second shape, where the motion is a reflection, where a moved record is
not proven to stay in the class, and where a turned solid with a bore (below) is moved: `crossmesh.BuildTurned` reads that
solid's mesh where it was built. A mirrored prism would state other circles than its source, so no exact map would carry
a point of one to the other.

## A slanted hole through a plate

A `Cut` of a convex prism of straight sides by a leaning round prism that passes right through both caps keeps exact
faces (`internal/boredshaft/slant.go`, record `Slant`).

The class, proven from the recorded numbers with the frames' rounding charged:

- the target is a whole straight prism with one convex outline of at most 64 whole lines, no hole, no taper, no
  displacement, no surface result and no reflected placement;
- the tool is a whole round prism whose axis is neither parallel to the sweep nor within `2^-20` of square to it in
  `tan²`, and whose lean is below `100`;
- both end disks of the tool lie wholly outside the caps, one below the start and one above the end;
- both ellipses lie strictly inside every side. The section's centre moves in a straight line with height, so this
  holds at every height between.

Any other pair takes the Boolean as before.

With `t` the centre's movement in the section per millimetre of height, `S = sqrt(1 + |t|²)` and `h` the height, each
cap loses the ellipse area `πR²S`, the body loses the volume `πR²Sh`, the centroid of that volume is the axis point
at half height, and the wall's area is `2πRhS`. The result's faces are the prism's, each cap with one more loop of one
`Ellipse3` edge (semi-axes `RS` along `t` and `R` across it), and one cylinder wall between the two. Only the rim's
length needs a series (`internal/slantend`). The box is the prism's own.

The mesh (`internal/crossmesh/slant.go`) takes the prism's own mesh and retriangulates both caps around polygons
inscribed in the ellipses, with the same angles on both. Each strip of the wall is then a flat parallelogram, but for
the rounding of its corners. What the mesh misses of the hole is the slice between the ellipse and the polygon, the
same at every height; its volume, the area difference and the corners' rounding are charged.

Every reader that does not know the record reads the mesh body, as for the other exact bored bodies. `Copy` and
`Transform` read it too.
