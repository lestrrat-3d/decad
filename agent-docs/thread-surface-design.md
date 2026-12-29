# Thread surface design

The surface a thread leaves on a cylinder, built directly instead of by a mesh Boolean. `Thread` builds this mesh where
§4 admits the part, and keeps the recipe for its cut, which later operations read. `agent-docs/thread-design.md` owns
the operation, its groove and the cut.

| Increment | Contents | State |
|---|---|---|
| 1 | The wall mesh, its bounds and its room: `internal/screwshell/` (§3 to §6) | Built |
| 2 | Floors under the cut's area bound and surface bound (§4 rule 8, §7): `internal/coilshell/cut_floor.go` | Built |
| 3 | Two shapes of one body, `Verify` passes and the report's fields (§2, §7): `internal/cutshape/`, `cut_shape.go` | Built |
| 4 | The section test, the plate, and the route in `Thread` for whole and stopped threads on rods and bores: `internal/threadpart/`, `thread_direct.go` | Built |
| 5 | The route in `Hole` for a tapped through hole in a plain prism (§4): `thread_direct.go`, `internal/threadpart/bored.go` | Built |
| 6 | Several threads in one part, by `Hole` and `Thread` (§3 to §7): `internal/threadpart/` | Built |
| 7 | The route in `Hole` for a blind tapped hole in a plain prism (§3 "A blind hole", §5): `internal/threadpart/`, `thread_direct.go` | Built |
| 8 | The route in `Hole` for a through hole with a `Counterbore` in a plain prism (§3 "A counterbored hole", §5): `internal/threadpart/`, `internal/screwshell/`, `thread_direct.go` | Built |
| 9 | The route in `Thread` for a wall that runs through a whole stack or a turned tube with steps outside (§4 rule 1, §5 "A stack"): `internal/threadpart/stack.go` | Built |
| 10 | The route in `Thread` for a stopped groove on a rod that ends at a shoulder (§3 "A rod that ends at a shoulder", §5): `internal/threadpart/` | Built |

A thread of a hole with a `Countersink`, or of a blind hole with a head, of a `Boss`, of a hole in a stack, of a wall that ends at a shoulder outside the class of §4 rule 1, of
any other part that is no plain prism with or without direct threads, and one with a lead-in, are cut. So is one in an image of a threaded part, which keeps no record of its walls. A thread made
inside a `RunSteps` step is built directly as outside one, so both give the same body. Its cut may be built after the
step has ended: it takes the producers the step reserved for it, and mints no level or curve.

## 1. Contract

- No result that is valid with the cut becomes undecided or refused. This covers later Booleans and stopped bores.
- Checks run only inside the `Verify` calls (`agent-docs/command-api-design.md` §3.1), and the report says which surface
  each result covers.
- Work is limited and stops with the caller's context. Every stated bound is an upper bound with its rounding included.
- The input class is geometric: a straight-flanked groove on a whole circular wall of an unblended prism or stack, under the
  rules of §4. A part outside the class takes the cut.

## 2. Who reads which shape

A threaded part holds the new mesh, which never changes. The cut is a second, private body. The first operation that
needs it builds it, and it is published once, when it is complete.

| Reader | Shape |
|---|---|
| Measurements, topology, `Section`, `Tessellate`, `SourceFaces` and every export | The new mesh |
| Point, outline, mass and pair queries | The new mesh. They read the cut only where a verification has built it and its checks have passed. They never build it. |
| `Document.Verify` | The new mesh. What it leaves undecided is read from the cut, for that call (§7). |
| `VerifyMotion`, `VerifyLinkage`, `VerifyJointBox` | The cut. They also run the new mesh's checks, which later queries read. |
| `Digest`, `PairDigest` | Both |
| `Transform`, `Mirrored`, `Copy`, `MirroredCopy`, `ScaledAt` | Both. The result holds the new mesh's image at once, and the cut's image when an operation first reads it. |
| Every other operation | The cut |

- An operation checks what needs no geometry first: the body is live in this document, the units and signs of its
  values, its selectors' kinds. Only then does it build the cut, under its own context (`readOperands`). A bad request
  is refused ahead of a canceled build. A read that has no context never starts one.
- A body with one shape gets exactly the errors it got without this design, in the same order. An operation that asks
  later whether a body is live asks earlier only of a body with two shapes (`readLiveOperand`).
- A history walk follows the shape under review: the own mesh of an image to its source's own mesh, a cut to the cut.
- One caller builds the cut. Others wait for it or for their own deadline. A canceled build publishes nothing.
- Both shapes have one face for each set of origins. A face of the new mesh given to an operation is matched by origin.
- Where the cut is refused, operations read the new mesh.

## 3. The mesh

**The groove.** `threadplan` returns four corners in a fixed order that says which are root and which are mouth. The
mouth is planned 0.05 of a pitch past the surface. The new route slides each mouth corner back along its flank to the
part's radius. The root is not read from the distance to the surface, because the mouth is the farther corner when the
depth is below 0.05 of the pitch. The route also refuses a groove whose mouth is not exactly at the radius, or whose
root is not on the material side.

**The wall.** One set of station angles covers one turn and serves every turn. At a station, the profile is a chain of
points from one end plane to the other, all on the true surface. Matching chains of two stations are joined by
four-sided cells, each split into two triangles.

- The angles where a groove corner crosses an end plane are stations, and the step is halved towards them. The thread
  is therefore cut off exactly at the end planes.
- The angle where a stopped groove ends is a station too, and the groove's flat end lies in that half-plane. Past it
  the plain cylinder passes to finer rings, at the chord the cut meshes the cylinder at.

**The end faces.** Every part takes its end faces and other walls from a "plate": the same prism, with the threaded
circle replaced by a polygon at the station angles, 0.025 of a pitch past the root. A flat strip joins the thread's rim
to it.

**The bored part.** A tapped `Hole` first gets its bore. Where an exact route of the Boolean makes that part a prism, its
wall is threaded as `Thread` threads it. On a placed plate the Boolean would mesh both. That Boolean is not run: the part
is recorded as the plate's own section with one more circle. Its faces keep the plate's origins and the hole's wall gets
the tool's, as the mesh Boolean names them. This is the same part, because rule 4 of §4 keeps every other wall clear of
the hole. The bore's coil, the bored part and the result have the producers the chain of cuts gives
them, and the cut that later operations read is that whole chain.

**A blind hole.** The part is still recorded as the plate's own prism, with the hole as a step on it: the circle, the
level of its mouth and the level of its floor. A mesh Boolean on a placed plate is not run. Where the cut route bores
the plate with an exact Boolean, that Boolean is run once for its names alone: it records a stacked prism, whose faces
carry its own names, and the direct part must carry the same. Each face of the direct part takes the names of the
stacked face on the same plane or cylinder. Several faces can lie on one plane, as two walls of two pockets do, and the
two parts may list them in different orders, so there the corners must match too. The one stacked face left over names the
floor: it is square to the axis at the hole's depth, with its corners on the bore's circle. Faces that do not match one for
one send the hole to the cut.

- The shell is as long as the hole is deep, not as the plate is thick. Its groove is a stopped one, because a thread
  ends short of the floor (`agent-docs/thread-design.md`), so its far rim is a plain circle at the floor's level, at the
  chord the cut meshes the cylinder at.
- The floor is a fan of facets from one corner on the axis to every corner of that rim. It is a `Plane` at the recorded
  floor level, with the tool's far end as its origin. Its tag comes from the wall's frame and the depth, not from the
  held corners, as a stopped groove's flat end does. The face states how far the tag's normal may be from the true one
  (`NormalRecord`: the frame's own allowance and the part's stretch) and how far the true floor may lie from the tag
  (`AxialDelta`: the largest of each fan corner's bound plus its held distance from the plane), so both hold for a
  plate drawn or placed far from the origin.
- The plate is the same prism as for a through hole, with the ring on both ends. At the mouth a strip joins the ring to
  the shell's rim. At the other end a second fan closes the ring, from a corner on the axis, and its facets belong to
  the plate's end face. The plate's walls over the ring are left out as before.
- Several blind and through holes share one plate. Each wall states its own two levels.

**A counterbored hole.** The part is recorded as the plate's own prism with the bore's circle through it, and the recess as
a step on that wall: its circle, the level of its floor, and the names of its wall and floor. `R₂` is the recess's radius
and `H` its depth.

- The shell starts at the recess floor, not at the mouth. Its axis frame has its origin there, as the tap's plan has, and
  its length is the plate's thickness less `H`. The groove runs out into the recess, as it runs out of a plate.
- The plate's ring for this wall is the recess's circle at `R₂`, on both ends of the plate. Each step between two stations
  is split into equal parts until the ring's sides lie within the wall's chord of the circle.
- The recess's wall is a band of two facets a side between the plate's ring at the mouth and a lower ring at the floor's
  level. It is the `Cylinder` of the recess. Its corners stand on that cylinder, and each states the ring's sagitta and the
  rounding as its distance from it.
- The recess's floor is the strip from the lower ring to the shell's near rim. It is a `Plane` at the floor's level, with
  the same two statements a blind hole's floor makes (`NormalRecord`, `AxialDelta`).
- At the far end the strip from the plate's ring to the shell's far rim belongs to the plate's end face. It is wider than
  on a plain hole, because the plate's ring is one circle on both ends.
- The volume and the areas also carry what the ring's sides cut off the circle: `R₂²·Δ³/12` for each side of angle `Δ`,
  times `H` for the volume, once for the mouth's face and once for the recess's floor, and `H·R₂·Δ³/24` for the band.
- The names come from the tools or, where the cut route bores the plate with exact Booleans, from their result, as for a
  blind hole. Two faces are left over there. The recess's wall is the one on the recess's own cylinder, with its corners
  at the mouth and at the floor's level. The floor is square to the axis at that level, with its corners on the recess's
  circle or the bore's. Any other pair sends the hole to the cut.

**A rod that ends at a shoulder.** A bolt's shank runs from the part's end to the underside of its head. The groove
stops inside it, so the shell's far rim is a circle at the radius, on the shoulder's level.

- The plate's ring for this wall stands outside the rod, at the radius plus 0.05 of a pitch plus 1.1 chords. The strip
  from the shell's far rim to the ring is part of the shoulder's face, and faces back along the rod as that face does.
- The rod's free end is a fan of facets from one corner on the axis to every corner of the shell's near rim. The plate's
  own face there, and the corners only it and the wall over the ring used, are left out.
- The shell ends at the shoulder's level, the part's own float. The fan's facets carry the free end's names and the
  strip the shoulder's.

**Several threads.** A threaded part keeps its plain part, the names of that part's faces, and its threaded walls
(`threadpart.Request`). A further thread adds its bore to the plain part and its wall to the list, and the whole mesh is
built anew, so no Boolean runs. One plate holds the ring of every wall. The faces keep their names, as a Boolean keeps
those of a mesh.

**The cut of a further thread.** The put-off cut first takes the cut of the part before it. It then selects the face
again and plans the hole or the thread on that cut, as `Hole` and `Thread` do on a part with one shape. The plan can
differ: a through tool is as long as the body's box with its bound, and a mesh cut out of a placed part has no exact
circles at the ends, by which the coil gets its finer stations. The cut numbers its levels and curves aside, so it takes
none of the document's (`agent-docs/steps-design.md` I6). The private parts of a direct build do the same. Where the
first cut is refused, operations read the direct mesh, and a further thread without a direct route is cut out of that
mesh.

**Placement.** Every corner goes through the prism's own `Payload.Point`, about the recorded circle's centre and between
the recorded levels. The circle is the loop that the selected face names, not the nearest match.

**Names and surfaces.** The faces carry the same origins as the cut's, on both hands and for both rods and bores. The
flat end of a stopped groove is a `Plane` and its edge with the land is a `Line3`, as in the cut. That plane comes from
the angle where the plan stops the groove, not from the held corners: their rounding can turn a plane through them by
more than its normal states, the more so far from the origin. The face states how far the plane's normal may be from the
true one (`NormalRecord`, which only `NormalAt` reads) and how far the true face may lie from the plane (`AxialDelta`).

## 4. When it applies

Rules 1 to 7 and the first half of rule 9 read the inputs and the station angles, before any mesh exists. Where one
fails, `Thread` cuts. No rule refuses a part.

1. The body is an unblended prism with no displaced section or levels, and its frame is orthonormal to 1e-10. Or it is a
   stack of such prisms along one axis: `stackedrecord.Payload` with one region a slab, no displacement and one face at each
   shoulder, whose threaded wall runs from one end to the other. Or it is a rod that ends at a shoulder, which `Thread`
   takes where the groove stops inside it, the rod is one slab that holds its circle alone, it runs from the part's near
   end along the part's own axis, and the part gets no other thread. Every other loop then lies past the shoulder and
   must stand outside the rod's ring by 0.05 of a pitch plus 1.1 chords. A turned tube, plain or with steps outside, is read as the
   prism or stack with a round hole that denotes the same solid (`threadpart.Tube`, `agent-docs/prism-boolean-design.md`
   Part G §3 "Revolved tube as a prism"). The threaded part's faces have the tube's names. A mesh Union of a whole round
   rod and a head moved onto it is read as the stack that denotes it (`threadpart.Moved`), where all of these hold: both
   operands are unblended prisms without holes, displaced sections or displaced levels; their placements differ by a
   translation along the common axis alone; each level of the head, shifted by that translation, is one float; the head
   starts at the rod's far level; and the stacked Union (`prismboolean.TryStackedUnion`) gives the rod's circle under the
   head's outline, its faces pairing one to one with the Union's by the operands' names. The threaded part's faces have
   the Union's names. The Union itself stays the mesh body, and the cut put off (§7) cuts that body. A Union that was
   placed or rewritten afterwards keeps no record of its operands, and `Thread` cuts it. The stack is built again under
   the attempt's budget below.
2. The threaded face is a whole circle of the section. The other loops are lines and circles.
3. The mouth is at the circle's radius, and the root is strictly on the material side.
4. Every other wall of every slab clears the root by 0.05 of a pitch plus 1.1 chords. Another threaded wall counts at its ring. The
   part's chord is below 0.022 of a pitch.
5. No flank is so steep that the surface folds: `(dρ/dz)·pitch·w/2π` stays below half the smallest radius for the step
   `w`.
6. Neighbouring corners lie farther apart than their bounds. The step search stops at 1024 nominal steps a turn, before
   the extra stations at end crossings.
7. A stopped groove ends clear of both end planes.
   A blind hole's floor is the far end plane of its wall. Its thread ends 0.01 of a pitch short of the floor at the
   least (`agent-docs/hole-design.md` §8 X4), so the rule holds for a thread of the full depth too. The floor lies
   farther from the part's far end than 0.05 of a pitch plus 1.1 chords, as another wall would (rule 4).
   A recess is wider than the root by more than 0.05 of a pitch plus 1.1 chords. Rule 4 reads the recess's circle in place
   of the root, for this wall and for its neighbours.
8. The mesh is no coarser than the floor under the cut's bound (§7), and it can be read back at its own bound. A groove
   without that floor is cut.
9. Its corners have more room than their rounding (§5), first for the shell and strips, then for the plate's facets and
   the clearance of its outline.

Rules 5 and 6 only avoid building a mesh that would be thrown away. A miss costs time, not a verdict.

A shell has at most 2^20 facets, the ceiling a coil has, with its finer rings counted in before they are made. Without
room for them the shell has none. The plate's sweep makes at most 2^24 comparisons. One budget covers the whole attempt
for all walls together (`threadpart.NewWork`): 2^30 units of work and 2^26 records. A unit is a facet, corner, side,
face origin or comparison read. A record is one of those stored. The budget looks at the context once per 4,096 units
and at each reservation. Past any limit the thread is cut.

The attempt's context carries the budget from its start (`proofbound.WithWork`), before the bore's exact Boolean. Every
counter a pass below makes from that context (`proofbound.NewWorkBudget`) pays the budget for each block of 256 steps
before it takes them. So the cap's clearance, bridges and ears, the diameter's partitions and pairs, and every sort whose
length grows with the part (`proofbound.SortWithin`) pay for what they do, not for an estimate. `sketch` pays the same
budget for the bore's arrangement and stops with it or with the context (`prismcells.ArrangeScene`). A counter whose first
block is refused fails at its first step, and no mesh or index is kept from a spent or canceled attempt. Passes that
count nothing are charged by their size, and lists are reserved before they are made. The attempt asks once more before
it commits, because a pass may take a spent budget for a miss of its own. The commit, the cut put off and the kept
answer of a held check run without the budget.

## 5. Why the new surface's check cannot refuse

The held-mesh check has no work limit. It refuses only a facet without area, or two facets that meet where they share no
corner. `Thread` works out a distance, the **room**, by which every corner may move, each its own way, before that can
happen. It takes the new route only if the room is larger than the rounding. `internal/screwshell/room.go` and
`clearance.go` compute it.

A *piece* is a facet, an edge or a corner. Two pieces are *separate* if they share no corner. `D` is the smallest
distance between two separate pieces. **The room is at most `D/2`.** The steps below are numbered so that each can be
checked alone.

### The three rules used

**R1. If no two separate pieces touch, the check passes.** Suppose two facets meet at a point outside what they share.
If they share a corner, follow the ray from it through that point. It leaves one facet on the side opposite the corner,
at a point the other facet also holds. That side and the other facet share one corner fewer. Repeat until they share
none. A facet without area is the same case, because one of its corners lies on its opposite side. A point of a piece
moves no farther than the piece's corners do. So pieces that start `D` apart stay apart while every corner moves by less
than `D/2`.

**R2. In a flat triangulated picture that does not overlap itself, `D` is at least the smaller of two lengths:** the
least height of a facet, and the *clearance*, the least distance from a corner of the outline to an outline side it is
not an end of. The closest two pieces are a corner and a side. The shortest way from that corner either starts into a
facet and crosses it, or runs along a side of it, or starts outside the outline and must come back to it. If the picture
is convex, it cannot start outside, and the heights alone count. A straight view of the mesh never lengthens a distance.
The loops do not cross and only one is an outer one, so a way that starts outside comes back to the loop it left. Only a
corner and a side of the same loop need clearance.

**R3, the foot rule.** Two pieces `A` and `B` lie on two sides of a plane, or `B` lies in it. The corners of a piece
that are on the plane form its *foot*. Every other corner is at least `x` from the plane. No side is longer than `y`,
measured along the plane. The two feet are separate pieces at least `d` apart. Then `A` and `B` are at least
**`d·x/(x+y)`** apart.

- Take a point of `A` that has the share `s` of its weight on corners off the plane. It is at least `s·x` from the plane.
  Seen along the plane, it is at most `s·y` from a point of `A`'s foot. For a point of `B`, use the share `u`.
- So the two points are at least `(s+u)·x` apart, and also at least `d − (s+u)·y`. The larger of the two is least where
  they are equal, and is then `d·x/(x+y)`.
- A piece without a foot is at least `x` away.

### The thread and its strips

These figures come from the groove, the stations and the ring alone:

| Figure | Meaning |
|---|---|
| `h` | Least height between two corners of one station, or of a corner above or below an end plane or a level ring |
| `lo`, `hi` | Least and largest radius of a corner, the ring included |
| `ε`, `ω` | Smallest and largest step, as angles. `ω` is at most 30°. |
| `c = 0.85·lo·ε` | Every corner is at least this far from the half-plane of each station beside its own. `lo·sin ε` is at least `0.95·lo·ε`. |
| `o` | Clear width between root and ring, less `hi·ω²/8` for the chords |
| `t = hi − lo + hi·ω` | Longest reach across the axis inside one wedge |
| `f = t + L` | Longest side |

1. **Wedges with a whole wedge between them: `c`.** A point of a facet is at least `lo·cos 15°` from the axis. The other
   piece lies in a sector at least `ε` away. The distance is at least `lo·cos 15°·sin ε`, and that is above `c`.
2. **Two pieces of the wall in one wedge: `h·c·lo/(2·hi·f)`.** Look along the ray of the wedge's first station.
   - *The outline.* That station becomes a straight upright line. The corners of the other station all lie at least `c`
     to one side of it, so its chain does too. Both chains climb by at least `h` from corner to corner. So a corner is at
     least `c` from the other chain and `h` from a side of its own chain, or of the top or bottom, that it is not on. The
     clearance is at least the smaller of `h` and `c`.
   - *The facets.* A cell has the corners `a, b` on the line, `b` above `a`, and `a', b'` at the widths `X, X'`. The facet
     `a, a', b` has twice the area `X·|ab|`, at least `c·h`. The facet `a', b', b` has twice the area `X'·g`. Here `g`
     is how far the line through `b, b'` passes above `a'`.
   - *Between two helical edges*, each climbs by the same `P·w` over the step `w`. So `g` is at least
     `|ab| − P·w·(1 − X/X')`. On a flank the last term is at most `|ab|/2`, because `Thread` asks that
     `slope·P·w` be below `lo/2`. On the root and the land it is zero.
   - *Above an end rim*, `a'` has height 0. The line `b b'` rises, and `b'` is at least `h` high, so `g` is at least
     `h·lo/hi`. *Below an end rim*, `b b'` is level and `g` is at least `h`.
   - So each facet has the right way round and twice the area `h·c·lo/(2·hi)` or more. The cells lie one above the other,
     so the picture does not overlap itself. A height is twice the area over a side of at most `f`. Apply R2.
3. **Wedges side by side: `d₀·c/(c+f)`.** Use R3 with the half-plane between them. Every other corner is at least `c` from
   it. The feet are corners and edges of one chain that climbs by `h` each time, so separate feet are `d₀ = h` apart.
4. **The flat end of a stopped groove** lies in such a half-plane.
   - It is a convex four-sided figure cut into two facets. Each has a side at least as long as the root is wide, `r`, and
     a third corner at the depth `e`. No side is longer than `e+P`. So its own pieces are `r·e/(e+P)` apart by R2.
   - Any other foot in that half-plane is one of its own sides or corners, or lies above or below it by `h`.
   - So step 3 holds for it and for the two wedges beside it, with `d₀` the smaller of `h` and `r·e/(e+P)`.
5. **The finer rings past a stopped groove.** `ε` here includes their step.
   - Pieces above and below a level ring: R3 with the ring's plane. The ring is convex, and its separate pieces are `c`
     apart as in step 1. This gives `c·h/(h+t)`. Pieces with a whole layer between them are `h` apart.
   - Pieces of one layer in one wedge: seen along the wedge's middle, the layer is a rectangle cut into facets with twice
     the area `c·h` or more. By R2, this is above step 2's figure. Pieces in two wedges are covered by steps 1 and 3.
6. **Two pieces of a strip: `q = c·o/t − 2·need`.** The strip is flat. Rim and ring keep `o` apart, because their radii do
   so even where a chord cuts in. In each wedge every facet has twice the area `c·o`: either a side of at least `o` on a
   station's ray and a corner `c` away from that ray, or a chord of at least `c` and a corner `o` away from its line. Its
   sides are at most `t`. A corner of a loop is `c` from the sides of its own loop, by step 1. Apply R2. The strip's ring
   corners are the plate's own, each at most `need` off the exact ring, so `2·need` is taken off. `need` is the rounding
   of a corner, explained below.
7. **The wall against a strip: `q·h/(h+t)`.** Use R3 with the end plane. A foot of the wall is a corner or an edge of the
   rim, so it is a piece of the strip, and step 6 gives `d = q`.
8. **The wall against any piece of the plate: `o − 2·need`.** Seen along the axis, the wall lies on one side of the ring.
   The plate's end faces lie on the other side, up to the ring, and rule 4 of §4 keeps its walls beyond the ring too.
   This figure holds for the wall only. **A strip meets the plate's end face on the ring, so `o` says nothing about those
   two.** Step 11 covers them.

The room of the thread is half the least of these. A part with several threads has the least room of them.

**Two threads.** Seen along the axis, each thread's wall and strips lie on their own side of its own ring. The plate's
end face lies between the rings, and step 9 proves that the rings do not cross. The shortest way between pieces of two
threads crosses the wall's distance `o` from the first ring and then the plate. So it is longer than the figure of step 8,
or, for two strips at one end, than that of step 11, whose picture holds every strip. A strip has a corner on its ring, and
two rings are `d` apart by the plate's clearance.

### The plate

**The reference.** The plate is compared with one exact prism. Its section is the list of plane coordinates read from
the bottom corners. The floats in that list are taken as exact numbers. The two ends are that same section at the
heights 0 and `L`. A top corner belongs to the bottom corner it is built with. `stray` is the largest distance of any
held corner, top or bottom, from its corner of the reference, plus 2^-48 of the coordinates for the floats of that
measurement. `need` is the larger of `stray` and the shell's rounding. So the displacement of both ends is counted, and
against one figure.

9. **The loops do not cross, and just one runs counterclockwise.** The mesher does not establish this: its
   check (`tessellation.RequireLoopClearance`) compares different loops, on its own coordinates. So `Clearance` proves it
   on the reference. For every two sides without a common corner, either their boxes are apart, or both ends of one lie
   surely on one side of the other's line. If it cannot tell, it returns zero, and `Thread` cuts.
10. **The end face does not overlap itself.** Every facet must surely be the right way round. Then the number of facets
    over a place is never negative. That number is also the sum of the loops' turns around the place. The loops are simple
    by step 9, only one adds 1, and the others subtract 1 or nothing. So the number is 0 or 1. The orientation of the
    facets alone does not show this: facets the right way round can still cover a place twice.
11. **Two pieces of the whole end, strip and end face together: the smaller of `q` and `d`.** Here `d` is the smaller of the
    least facet height of the plate's end face and the clearance of all its loops, the ring included.
    - *One picture.* The strip and the end face use the same ring corners. The strip fills one side of the ring and the
      end face the other, and neither overlaps itself (steps 6 and 10). So the two make one flat triangulated picture
      that does not overlap itself. The ring is no longer part of its outline. Its sides are ordinary inner sides.
    - *Heights.* A facet of the strip has at least the height `q`, and one of the end face at least `d`.
    - *Outline.* It is the groove's rim and the plate's other loops. A corner of the rim is `c` from the sides of the rim,
      which is more than `q`. A corner of another loop is `d` from the sides of its own loop. No clearance between two
      loops is needed (R2).
    - By R2, any two separate pieces are at least the smaller of `q` and `d` apart, whichever side of the ring each is on.
    - *A strip against a wall of the plate.* Seen along the axis, the wall is a side of this same picture. The strip has
      no corner on that side, because rule 4 keeps the walls off the ring. So the two are separate in the picture, and the
      same figure holds.
    - Two pieces of the end face alone are `d` apart. Pieces at the two different ends are `L` apart.
12. **Two walls: `min(d, L)/√5`.** Seen along the axis, a wall is a side of the section. Walls over separate sides are `d`
    apart. Pieces of one wall lie in a rectangle, where R2 gives `min(d, L)/√2`. What is left is two sides `vp` and `vq`,
    with pieces that touch the line over `v` at opposite ends.
    - Take points at the shares `s` and `u` of the way from `v`. Let `m` be the larger share, say `s`. Shrinking the figure
      towards `v` by `s` puts the first point on `p` and the second still on `vq`. So they are at least `m·d` apart
      across the axis.
    - The first is at most `s·L` from one end and the second at most `u·L` from the other. So they are at least
      `(1−2m)·L` apart along the axis, if that is positive.
    - The two are at right angles. With `μ = min(d, L)`, the square of the distance is at least `m²μ² + (1−2m)²μ²`. Its least
      value is `μ²/5`.
13. **A wall and an end face: `min(d, L)/√2`.** The same, with only the wall's share `s`: `s·d` across and `(1−s)·L` along.
    If the end piece reaches out farther than `s`, shrink by its share instead, which is larger.

The room of the plate is `min(d, L)/4.5`, because `2√5` is 4.47. The room is the smaller of the two rooms. So it is at
most half of every figure above, `q` and `d` included.

### A blind hole's floor and far end

`f` is the height of the floor above the far end, lowered by `2·need`, and `c₁` the least side of the shell's far rim.

14. **The floor alone: `c₁·cos(π/n)`.** All `n` facets share the corner on the axis, so two
    separate pieces lie in different facets and none holds that corner. The fan is one flat picture that does not
    overlap itself, a convex polygon cut from an inner point, so R2 gives the least height of a facet. That is the
    height on a spoke, `c₁·cos(π/n)` for `n` equal sides, and the code takes the least over the facets as built.
15. **The floor and the shell: step 14's figure times `h₁/(h₁+t)`.** Use R3 with the floor's plane. The floor lies in
    it. A shell piece's foot is its corners on the far rim, and the floor uses every corner of that rim, the finer
    ones too, so both feet are pieces of the fan's flat picture and step 14 keeps separate ones apart. Every other
    corner of the shell is at least `h₁` above the plane, the height of the last ring lowered by the shell's rounding,
    and no side of the shell reaches farther along the plane than `t`. A piece without a foot is `h₁` away.
16. **The far fan.** With the plate's end face it is one flat picture, as the strip is in step 11: both use the ring's
    corners and fill its two sides. The ring's least side `c₂` takes the place of `q`, in the form of step 14.
17. **The floor or the shell, and the far end face or the far fan: `f`.** They lie on two sides of the slab between the
    floor's level and the far end.
18. **The floor and the plate's walls or its mouth end.** Seen along the axis the floor lies inside the ring, which
    rule 4 keeps clear of every wall, so step 8's figure holds. The mouth end is the hole's depth away.

### A counterbored hole's recess

The wall's own figures (steps 1 to 5) stay as they are. Those of steps 6 to 8 for a ring 0.025 of a pitch past the root
stay in the least as well, although no such ring exists here: they only lower it. `g` is the least of three lengths: the
least height of a facet in the wall's two strips, read from the mesh as built, the clearance `c` of the rims, and the
clearance `d` of the plate's loops, the ring included. Four times `need` is taken off it.

19. **One strip: `g`.** Its facets must all turn the same way. Its two loops, the rim and the ring, are simple and do not
    cross, because the rim lies within the root's radius and every side of the ring outside it. So the strip does not
    overlap itself, by the argument of step 10. R2 then gives the lesser of the facets' heights and the outline's clearance.
    The rim's corners are `c` from its other sides (step 6), and the ring's are `d`.
20. **A strip and the shell: `g·h/(h+t)`.** R3 with the strip's plane, at each end. The shell's corners on the rim are its
    foot, and the strip uses every corner of the rim, so both feet are pieces of the strip's flat picture and step 19 keeps
    separate ones `g` apart. The code reads the least rise and the longest side of the shell's
    facets on that rim from the mesh, as step 15 does.
21. **The recess's floor and the band: `g·H/(H+s)`,** where `s` is the ring's longest side. R3 with the floor's plane: the
    band's corners on the lower ring are its foot, a piece of step 19's picture, and its other corners are `H` above.
22. **The band by itself, with the plate's mouth face, and with the plate's walls.** The band is a wall of a plate as thick
    as `H` over the ring, and the ring is a loop of the plate's section. So steps 12 and 13 hold with `H` in place of `L`.
    The lower ring's corners have the same reference as the ring above them, at the height `H`, and `stray` counts them.
23. **The band and the shell: `o`,** at least the width between the root and the ring's sides. Seen along the axis every
    piece of the shell lies within the root's radius.
24. **The recess's floor and the plate.** Seen along the axis the floor lies inside the ring, which is `d` from every other
    wall of the plate. The mouth's face is `H` away and the far face `L − H`.
25. **The far strip and the plate's far face:** step 11, with `g` for `q` and `d`: the strip and the
    end face are one flat picture whose outline is the rim and the plate's other loops. The far strip and the band are `L − H` apart.

The plate's room reads the least of `L`, `H` and `L − H` in place of `L`.

The room is at most half of each of these figures too.

### A stack

The plate of a stack is the stack with the ring in every slab. Its reference is an exact stack: the section of each slab is
the loops the mesh holds there, and the levels are floats taken as exact numbers. Each corner belongs to the level nearest
to it. `L` is now the least distance between two levels. `d` is the clearance of all loops laid over one another, seen
along the axis, and the least height of any flat facet. A loop that several slabs share without a break is one wall and
counts once. Two walls over the same loop at other heights would touch in this picture, so the clearance is zero there and
`Thread` cuts.

26. **One flat face.** The outline of each flat face, an end or a shoulder, is read from its own facets, and `Clearance`
    must prove by itself that it is one outer loop with holes. So step 10 holds for each face alone, and step 11 for two
    pieces of it. The strips lie at the two ends only.
27. **Two walls, and a wall and the face it ends at.** Steps 12 and 13 use the wall's own height `H ≥ L`. Two sides that meet
    at a corner of the section belong to one loop without a break, so to walls of the same two ends. The gap `(1−2m)·H`
    along the axis is positive there, so it is at least `(1−2m)·L`. Walls of different loops are `d` apart as seen along the axis.
28. **Two flat faces at different levels** are `L` apart.
29. **A wall and a shoulder it does not end at.** If the shoulder's level lies beyond the wall's ends, they are `L` apart. If
    the wall passes the level, they are `d` apart as seen along the axis: the code requires one corner of the wall's loop
    to lie surely outside every facet of the shoulder. The loop does not cross the shoulder's outline, so all of it lies
    outside. The shortest way from it to any point of the shoulder, inner ones too, meets the outline first, and that is `d` away.
30. **The shell and a shoulder.** The ring passes every shoulder's level, so by step 29 every shoulder lies outside it. Seen
    along the axis the shell lies within the root's radius and step 8's figure holds.
31. **A strip and a shoulder** lie at different levels, `L` apart.

### Every kind of pair

One figure may stand for several kinds of pairs only where its step covers each of them. This table lists all kinds. The
flat end and the finer rings of a stopped groove count as wall.

| Pair | Figure | Step |
|---|---|---|
| Wall, wall | The least of steps 1 to 5 | 1 to 5 |
| Wall, strip | `q·h/(h+t)` | 7 |
| Wall, plate's end face or wall | `o − 2·need` | 8 |
| Strip, same strip | `q` | 6 |
| Strip, plate's end face at the same end | Smaller of `q` and `d` | 11 |
| Strip, plate's wall | Smaller of `q` and `d` | 11 |
| Plate's end face, same end face | `d` | 11 |
| Plate's end face, plate's wall | `min(d, L)/√2` | 13 |
| Plate's wall, plate's wall | `min(d, L)/√5` | 12, 27 |
| Shoulder, itself, or the plate's wall that ends or passes there | As the plate's end face, `d` for a wall that passes | 26, 27, 29 |
| Shoulder, an end face, strip or shoulder at another level | `L` | 28, 31 |
| Shoulder, shell | `o − 2·need` | 30 |
| Strip or end face, one at the other end | `L` | 11 |
| Floor, same floor | `c₁·cos(π/n)` | 14 |
| Floor, shell | Step 14's figure times `h₁/(h₁+t)` | 15 |
| Far fan, plate's end face at that end or itself | Smaller of `c₂·cos(π/n)` and `d` | 16 |
| Floor or shell, far fan or far end face | `f` | 17 |
| Floor, plate's wall | `o − 2·need` | 18 |
| Floor, strip or end face at the mouth | The hole's depth | 18 |

### Rounding

Each figure is a floor on the exact number, not a rounded value.

- **A corner and a side.** The distance is exactly the hypotenuse of two lengths: the distance to the side's line, and how
  far the corner lies past an end of the side, measured along it. The code never rounds a closest point. It lowers each
  length by a bound on its own error first: 2^-49 of the sum of the absolute products. The final factor `1 − 2^-48`
  covers the division and the root.
- **A facet's height.** Twice the area is lowered the same way, then divided by the longest side.
- **The sweep.** Its filters keep everything within the current best plus 2^-50 of the coordinates, so no side is dropped
  that lies closer than the result.
- **The shell.** The differences `h`, `o` and `e` are lowered by the shell's rounding, and `ε` by 2^-50 of a turn. The
  rest are products of positive numbers, covered by the factor `1 − 2^-40`.
- **Images.** A copy, mirror or scaling multiplies the room by its scale, times `1 − 10^-9`, and subtracts 2^-48 of the
  largest coordinate for its own rounding. It keeps the new mesh only while room is left. Otherwise the image is that of
  the cut. `Verify` plays no part in that choice.

If the plate has a corner off its levels, or a wall facet of another make, `Thread` cuts.

**This is not a check outside `Verify`.** The sweep reads the outline only, to choose the route, and it states nothing
about the result. The full check still runs in `Verify`, and its answer still decides.

### A rod that ends at a shoulder

The wall's own figures (steps 1 to 5) stay, and those of steps 6 to 8 stay in the least, although no ring lies inside
the rod: they only lower it. `c` is the clearance of the rims, `d` that of the plate's loops with the ring, and `g` the
least of `c`, `d` and the least facet height of the far strip, read from the mesh as built.

32. **The far strip and the shoulder's face** are steps 19, 20 and 25, with `g`. The strip's facets must all turn the
    same way. Its two loops do not cross, because every side of the ring lies outside the radius. The strip and the
    plate's face at the shoulder are one flat picture whose outline is the rim and the plate's other loops.
33. **The free end.** The fan is one flat picture whose outline is the near rim. Its angles rise, so it does not overlap
    itself. R2 gives the lesser of its least facet height and `c`. Against the shell, R3 with the end plane, as step 20.
34. **The fan against the rest, and the shell against the plate.** Every other face lies at least one level away from the
    fan. The plate's walls over the ring and its own face at the free end are left out. Seen along the axis, the shell
    lies within the radius and the shoulder's face and every other wall beyond the ring, so step 8's figure holds. A face
    at a higher level may cover the axis, and it is at least one level away.

The room is at most half of each of these figures too.

## 6. The bounds

Every charge matches a held point with the true surface's point at the same angle and height. For a triangle that spans
the angle `w`, with radii `lo` to `hi`, `dr = hi − lo`, slope `s` and `b = |s|·pitch/2π`:

| Term | Charge |
|---|---|
| Straight chord for the arc | `er = hi·w²/8` |
| Turning error | `et = dr·w/4 + hi·w³/24` |
| Distance | `er + et²/(2(lo − er)) + b·et/(lo − er)`, given to all three corners |
| Volume swept | The averages of the same terms times the unrolled area |
| Area | The average over the triangle of the absolute difference of the two area densities, from the triangle's own normal |
| Across a wall's edge | A match can land on the next wall. `b` uses the steepest slope on or beside the wall, and the area pays for the strip. |
| End faces | The strip between the held rim and the true one, at both ends |
| Groove's flat end | Its corners are true, so it pays rounding only. |
| Rounding | `r` along every edge for area. For volume, `r` times the largest area the surface can have while its corners move (`PerturbedAreaUpper`). `r·(2 + slope)` at corners. |
| Plate | Its own volume, area and corner bounds, added |

**Rounding.** `internal/screwshell/charge.go` works out every term of the wall and the rims in outward-rounded intervals
(`internal/intervaljet`), and every sum is rounded up.

- A corner's reference has the exact angle the shell holds. Its radius and height are floats, so each enters as an
  interval as wide as the rounding and the snapping of end crossings allow.
- Two end crossings take one station where they lie closer than the held placement's own error, and their corners' bound
  holds that shift. A moved part's length is read back a little off, so crossings that share an angle can part by that much.
- The flat end of a stopped groove keeps its own angle to the last bit. An end crossing within the rounding of that angle
  takes it, and so moves along its groove edge only. Two crossings that close share one station the same way.
- A floor (`clearance.go`, `room.go`) is zero where a product or quotient is too small for its rounding to be relative.
- The facet's angle off the radius is read from its normal at both ends of its angles. No inverse function is used. Sines
  and cosines come from their alternating series with the next term as the error.
- A step too wide for a term to hold, or a normal that does not face outward at both ends, gives an infinite bound.
- A cell between two groove edges has the same exact figure on every turn, so its charge is worked out once.
- `departure`, which chooses the stations, is a plain float estimate. No bound is taken from it.

**Tests.** `TestR4533929ea7418ce0` measures every facet and rim chord of random shells against its own charge, on
steps of up to a twelfth of a turn, with absolute local differences, so nothing cancels. Taking out any one of these
terms fails it: the sagitta and the steepness term in the distance, in the volume and at the rims, both slope terms of
the area and their bend. No sampled facet needs the squared turning error, the mean distance in the area, or the strip
across a wall's edge. The derivation includes them, so they stay.

## 7. Verify

`Verify` changes nothing. For a body that keeps a second shape it answers from the body's own shape, and from the cut only
what the own shape leaves open. Both shapes prove facts of the same true body, so their answers may stand beside each other.

| Open on the own shape | Read from the cut |
|---|---|
| Validity | The whole row of the body |
| Area, volume, centroid or box | All of these and the validity, where the cut is proven valid |
| A pair with another body | That pair's answer |
| Wall, pull or concave radius | That survey's result |

1. The first run reads every body's own shape. A proven violation or interference is no open question. Undercut faces listed
   on the own shape are asked again.
2. A further run reads the open pairs with the cuts of their bodies. It also reads, for the first time, the pairs of a body
   whose validity only its cut can prove. This repeats while a pair opens on the own shape of one more body with a cut, so it
   ends. A pair that is decided is never read again. A cut that is not proven valid takes part in no pair:
   its body goes back to its own shape if that one is proven valid, and its open pairs with the cuts of others are read once more.
3. Each cut whose row or surveys are asked is then verified alone, and only for what is open.
4. A pair or a survey takes the cut's answer only where the cut decides it, or where a pair gains a row that it did not have.
   So an option never widens a reading that is proven without it. A cut's undercut answer is not taken where it does not
   name every face that the own shape lists. Where the cut proves an undercut but its faces do not match the body's, the finding names no face.

The report marks what is of a cut: `AsCut` on a row for its validity and core readings, `AsCut` on each survey's result, and
`ACut` and `BCut` on the operands of a pair's interference, clearance or diagnostic. `Rechecked` lists each body with an
answer from its cut.

A thread's cut is not asked for the concave radius, because a thread's flanks square to no axis and a faceted body with such
faces has no such survey (`agent-docs/orthogonal-design.md`, Wall survey §4). An image of a thread keeps that mark.

**The one shortcut.** An area miss does not ask the cut where the cut is proven to miss as well. The cut passes
only if its area bound `x` is at most `rel` times its own area, which is at most `a + e + x`, with `a` and `e` the new
mesh's area and bound. So passing needs `x <= rel(a + e)/(1 - rel)`. The floor under `x` is the coil's own area
allowance plus, for each facet with a side on the root's edge or the crest, a bound times that side. The bound is the
facet's own on the root and the flanks. A facet of the land takes its flank's, because a crest corner has at least the
bound of both facets that meet there. A crest side counts only its length across the axis, because a clipped end moves
along its flank. The same reading gives a floor under the cut's surface bound: the bound of a root corner the cut keeps.
Every sum rounds down.

The floors of several threads add up. Each Boolean of the chain adds the whole area allowance of its target to those of
its tool and its rounding, and a body's area bound adds to that a sum over its facets. Threads that clear each other (§4,
rule 4) share no facet, and a cut elsewhere keeps an earlier thread's corners with their bounds. The floor under the surface
bound is the largest of the threads' floors, because the chain keeps every root corner.

The coil of a further thread is planned on the cut before it, which may lack some of the exact circles the direct mesh
has at the ends. The floors are then the lesser of those of two coils, one with all the ends and one with those every
shape has, less a share of 2^-40 for the plan's floats.

A root side and a crest side count only where they are proven to exist: whole root chords in the held stock, and whole
mouth chords outside it. The stock's facets may lie as far as the cylinder's chord tolerance inside the true cylinder, so
a groove shallower than that has no such proof. The floor under its area bound is then the coil's own allowance, and the
floor under its surface bound is zero.

## 8. What an export writes

`Tessellate` and every export read the mesh the thread holds, before and after `Verify`, and `Vertices` reads the same
mesh. The report hands the cut out as a body of its own, which can be read and exported but not modeled on.

## 9. Not proven

- No upper limit is proven for the distance between matching corners of the two shapes beyond the sum of their two bounds.
- §5 is a written argument with tests, not a machine-checked proof.
