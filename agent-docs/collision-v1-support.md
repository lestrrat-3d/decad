# Collision and dynamics support

Test files named in this guide live in the private `decad-test` repository.

`Document.ContactPair` checks two posed solids and can return a certified
contact manifold. `Document.SweepPair` checks their paths over time.
`Document.SweptBox` encloses one body's whole path in an exact box, and
`SweptBox.StrictlyDisjoint` proves two such paths clear without a sweep.
`dynamics.World.Step` changes velocities only when those geometry queries
prove the contact and its continuation. An advanced step includes a state,
events, conservation readings, and a trace that `Trace.Sample` can replay.
The box collision example (`examples/dynamics_box_collision_example_test.go`)
shows a box impact and computed rebound.

## Certified shape pairs

| Pair | Admitted contact and motion | Step response |
|---|---|---|
| Source boxes | Face patches under affine motion; selected oblique and rotating paths | Rebound, rest, sliding friction, edge exit, selected spin |
| Source sphere and source box | Point strictly inside one box-face corridor; selected centered sphere rotation or orthogonal box pose | Frictionless rebound and fixed-floor Coulomb response |
| Two source spheres | Center-line point, affine center paths, centered rotating departure | Rebound, rest, graze, and admitted planar Coulomb impact |
| Full source cylinder and source box | Axial disk in a wide face, including a disk resting or sliding on it; vertical extruded sidewall against a broad face | Centered frictionless rebound; rest on an end disk |
| Verified faceted Boolean and source-box floor | One exact rectangular lower face, vertical affine path, contained footprint | Frictionless rebound or rest |
| Full source cylinder sidewall, against a planar face or a parallel full source cylinder | Two-end ruling line at identity query poses; against a signed-axis face of an exact planar solid, a tray's floor included, a touch, gap or `ContactBand` at any pose, and a rolling touch or band track from such a start | Rolling on a fixed floor or tray floor in a scheduled world, with and without gravity |
| Two exact planar solids | Gap, touch, or overlap at any pose with a positive-determinant basis; a manifold when one is convex, with the support set under a positive `SupportBand`; a clear path, first impact, departure from touch, or persistent touch or band track under rotating or affine paths | Vertex, edge and face impacts under rotation, tipping, and rest on a face of a floor or a `Cut` tray's floor |
| A planar solid and a held-mesh solid: a positive-bound faceted Boolean, a cap-loop chamfer, cup, loft, sweep or general revolve, a curved one at the request's `HeldChord` | Gap, overlap, or `ContactBand` with the held mesh's displacement charged; a manifold against a face of a body with no displacement, the lifted set within `max(SupportBand, δ)`, and a deep overlap's face-local patch; a clear path, first impact onto the band, or band track | A chamfered block lands and rests on its lifted corners; a revolved bottle lands and rests on its lifted base, its solve publishing the witness torque its δ leaves |

The source-box path starts from rectangular source prisms. Signed-axis
face patches cover affine approach, persistent contact, and the first edge
exit. Selected co-oriented oblique faces, clipped horizontal patches, and
rotating drifts have separate proofs. A rotated box's edge or corner inside
another box's face, which those patches do not cover, takes the planar
manifold below. Fixed-floor friction and selected
two-dynamic face impulses can change linear velocity and spin.
Box step tests (`dynamics/step_test.go`) and
friction tests (`dynamics/friction_step_test.go`) exercise these responses.

The source-sphere path uses a full semicircle source. A sphere-box point
must stay inside one complete box face. An exactly orthogonal rotated box
has a separate bounded face-point proof. A centered sphere can slide or
spin on a fixed floor when its rotating point track and rounded replay pass.
Sphere-floor tests (`dynamics/sphere_floor_friction_test.go`) exercise
contact, sweep, friction response, and trace.

Two source spheres use their recorded centers and radii for a bounded point
and an exact affine center-distance sweep. Frictionless paths include
off-axis impact, persistent touch, and an isolated zero-impulse graze.
Positive-friction off-axis impact requires two dynamic spheres with exact
centered isotropic supplied mass, no incoming spin, planar XY motion,
positive restitution, and an exact positive pair coefficient. Initial or
exactly timed interior touch can then change both velocities and Z spins.
Off-axis friction tests (`dynamics/sphere_pair_offaxis_friction_test.go`)
check the complete response and replay.

For a **separated rotating sphere pair**, `SweepPair` also proves a clear
path, a first-impact bracket, or an isolated graze when each sphere rotates
about its exact source center and its full translation is exactly
representable. The exact center-distance path of the affine centers decides
the outcome, and the event manifold bounds the exact ideal pair. It replays
rounded poses. An off-center pivot returns `SweepUndecided` on this path. The
rotating sphere-pair tests (`apitest/contact_sphere_pair_sweep_test.go`)
check the pair query against the closed-form impact time. A three-dynamic
world also consumes this proof for the clear outer pair after a coupled
sphere impact and for a later event-free spinning step. Its integration test (`dynamics/three_body_dynamic_friction_test.go`)
samples both traces.

The cylinder path accepts a full circular extrusion or a full revolve of
an axis-incident rectangle. A disk must stay inside a broad source-box
face under signed-axis, zero-spin translation. A vertical circular
**extrusion** also has a complete sidewall line against a broad box face.
The solver admits centered frictionless rebound with supplied or
density-derived mass. Cylinder impact tests (`dynamics/cylinder_sidewall_impact_test.go`)
pass real contact and sweep reports through the step and trace.
An end disk touching a box face also continues on a persistent track while
the disk stays inside the face and neither body moves along the face normal
relative to the other. A world uses it to land a cylinder on its end and
keep it resting. The disk track tests (`apitest/contact_cylinder_sweep_test.go`)
and the cylinder rest test (`dynamics/cylinder_rest_test.go`) check the
track's point and the resting trace.

A full source cylinder's sidewall, including a revolved cylinder on its
side, uses the clearance kernel's ruling certificate at identity query poses.
Its carriers must be exact: an unplaced full revolve or extruded circle,
sketched on an XY plane. It must touch a planar face along its whole tangent
ruling, or touch a parallel full source cylinder with positive axial overlap.
The manifold publishes the ruling's two exact ends with the faces'
`Face.NormalAt` normals. At any other pose, a full source cylinder lying
along a face of an exact planar solid whose normal is a signed axis proves a
touch or gap exactly at a signed-axis pose. At a turned pose, whose float
basis stretches its section by rounding, it proves a gap or a `ContactBand`
whose width charges that stretch and any tilt of the axis. Its manifold is
the two lowest rim points with the face's exact normal. A face with material
in front of it, such as a tray's floor below its walls, is read only while
the walls and rim stay laterally clear of the cylinder's box. A gap there is
at least that clearance, and a touch or band needs a clearance wider than
the band. The
ruling manifold tests (`apitest/contact_analytic_manifold_test.go`) check these
contacts against the float pose's exact occupied set, and their refusals.

A cylinder lying on a face of an exact planar solid that only translates,
from such a ruling touch or band at any start pose, can roll. Under `ContinueCertifiedTouch` and a
spinning drift, `SweepPair` carries a track whose two ruling ends stay within
the published `Band()` depth of the face and over it. Rolling about its own
axis without slip is an exact `SweepPersistentTouch` over a whole turn. A
sink, an off-axis pivot or a tilt of the axis adds its own computed depth.
From a turned start the track also carries that start's band. On a tray's
floor the track ends before the cylinder's path box reaches a wall. The
track's points, normal and replay follow the planar band track. A scheduled
world rolls such a cylinder on a fixed floor or tray floor, with
each kick stopped at the step start, or with the contact set carrying the pair
when nothing kicks it. Rolling tests (`apitest/contact_sweep_rolling_test.go`) check the ruling ends,
the depth and the contact point's speed, and the
rolling step test (`dynamics/rolling_test.go`) checks one turn's travel,
velocities and contact-point speed.

The faceted floor path requires one complete rectangular lower face with
an exact source plane and a live Face identity. The proof admits a zero-bound
Boolean, its translation-only placed copy with a saved exact source mesh,
or a positive-bound mesh `Union` that retains a source-box lower face while
the other operand's certified lower extent stays strictly above it. The
footprint stays inside a wide source-box floor; both paths translate equally
in X and Y, with zero spin. Faceted floor tests (`dynamics/faceted_floor_step_test.go`)
exercise density-backed impact, rest, and trace replay.

Two exact planar solids are prisms over straight-edged sections with no
recorded displacement, zero-bound faceted Booleans, directly or after a
translation-only `Transform`, or closed all-planar `Stitch` solids welded in
place with every vertex bound zero. `ContactPair` proves their relation under any
rotation: an enclosed gap, a touch at a vertex, edge or face, or an overlap,
including one body nested in the other's material. When neither body is
convex, a touch whose every contact lies on one flat face of one body, with
the other body wholly on or in front of that face's plane, publishes the
other body's corners strictly inside the face with its normal: a shelled cup
on a tray's floor publishes its four bottom corners. Any other touch or
overlap of two non-convex bodies names `ContactNonConvex`, such as that cup
against the tray's floor and wall at once. A touch it cannot resolve
locally, such as two flush bodies meeting at a saddle point, stays
`ContactUndecided`. Planar pair tests (`apitest/contact_faceted_pair_test.go`)
check each relation.

When one body is convex, a touch also publishes a manifold of exact points.
A face flat against a face publishes every corner of their exact clipped
patch. An edge or a corner inside a face publishes the edge's clipped ends
or the corner, with that face's normal. Two edges crossing publish their
crossing point. A box in a tray corner publishes each face's part with its
own normal. Two convex bodies that overlap slightly publish the patch at
depth when one shallowest push separates them through two opposed faces.
When only one of them has a face across that push, the other's deepest edge
or corner pokes through it: its ends, or the corner, are published with
their feet on the face, at that depth. A convex body whose corner or edge
pokes through one flat face of any planar body, such as a turned box landing
on a `Cut` tray's floor, publishes the same points when the overlap crosses
that face alone, the sunk part lies over the face, and no part of the other
body in front of the face reaches the convex body. The manifold is withheld
with `ContactAmbiguousFeature` when a corner or edge meets only a face's rim,
when a hole cuts into the patch, when a convex face rests on an edge of a
non-convex body, or when an overlap crosses two faces, such as a corner
driven into a tray's floor and wall at once. The scheduled step's islands use it.
Planar manifold tests (`apitest/contact_faceted_manifold_test.go`) check each case.

`SweepPair` checks two such solids under any path, spinning or not, when no
narrower path admits them. It proves a clear path, or brackets the first
impact within `TimeResolution` onto a sample where one body's corner is
provably inside the other. Planar sweep tests (`apitest/contact_sweep_faceted_test.go`)
check a tumbling wedge's first corner impact against its exact time.

A pair that starts touching continues when one body's face plane holds that
whole body behind it and the other body's corners on or in front of it. A
face of a body with material in front of it, such as a tray's floor, serves
too when that body only translates and every part of it in front of the
plane stays laterally clear of the other body's path, at least the clearance
the sweep publishes; a body leaning over a wall's rim fails that test. If
every touching corner moves away from the plane, the sweep proves a
departure over a stated time and searches the rest. Otherwise, under
`ContinueCertifiedTouch`, a plane body that does not spin carries a band
track: every touching corner stays within the published `Band()` depth of
the plane, the other corners stay clear, and the touching corners stay over
the face. A box tipping about its resting edge is such a track. With zero
depth through the whole step the track is an exact `SweepPersistentTouch`.
Source boxes whose own proofs cannot continue a touch take this path too.
Touches no such plane covers, such as two crossing edges or a box in a tray
corner, stay `SweepUndecided`. These reports replay rounded poses without
rerunning the pair test. A rotating impact replays its bracket too, up to
its right end: the rounded pair lies within `PointResolution` of the left
end's proven gap less the travel since. A fast body's bracket narrows
below `TimeResolution` until that holds at its right end. `BandAt` reads a
band track's depth over any prefix. Band and departure tests (`apitest/contact_sweep_band_test.go`)
check the depth and the departure time against their closed forms.

A positive-bound faceted Boolean, a placed or certificate-welded closed
all-planar `Stitch` solid, and every other solid without an exact contact
family of its own (a cap-loop chamfer, a cup, a loft, a sweep, a general
revolve) are checked through their held triangle meshes. A source sphere or
cylinder keeps its exact path. A body whose every face is flat is read
unchorded; a body with a curved face is read at `ContactRequest.HeldChord`,
and a zero chord leaves it undecided. The true surface lies
within δ of the held one: the mesh's `Bound`, or for a stitched solid its
largest vertex bound. A body whose δ is zero, such as an exact cup, loft or
straight sweep, is checked as an exact planar solid. A held gap wider than the two
bodies' δ summed is a true gap with that δ added to its bound, and a corner
deeper than it inside the other body is a true overlap. A held touch, or a
held gap or shallow depth within it, is `ContactBand`: the true pair lies
within `Gap.Bound`, twice the summed δ, of touching. Its manifold is the
held one with each point's ball grown by its body's δ, and it is published
only when a face of a body with no displacement supplies the normal. A held
gap within `max(SupportBand, δ)` over which a face of the body with no
displacement holds corners of the other is `ContactBand` with
`Gap = [0 ± (g + δ)]`, g the held gap's upper end, and those corners as its
manifold, each ball grown by its body's δ and each `Separation` by the
summed δ. A deep overlap publishes the held patch of a convex body poking
through one face, its conditions read over the held corners grown by that
body's δ, then the corners within the band, charged the same way.
`SweepPair` brackets a first impact onto a band sample; a pair that starts
in its band never departs, and under `ContinueCertifiedTouch` it carries a
band track whose `Band()` adds twice the summed δ.
Band tests (`apitest/contact_band_test.go`) check the band, the charges, and
each refusal.

A positive `ContactRequest.SupportBand` adds the support set to two exact
planar solids. A touch, or a shallow overlap through a face, also publishes
every corner of the resting body, convex or not, that lies within the band
above that face plane, with its foot strictly inside the face and its exact
height as its `Separation`. A pair apart by at most the band is `ContactBand` with
`Gap = [0 ± g]`, g the gap's upper end, and those corners as its manifold.
`SweepPair` carries such a start, or a touch, on a band track over the whole
support set. The track ends before any corner of the set reaches the face,
unless the corner closes no faster than the request's `RestSpeed`: that
corner is held on both sides of the face within the track's depth. Each
corner's curvature term reads its own distance from the spin axis, so an
edge turning about itself is an exact touch. An exact pair whose corners all
rise departs from a band start.
Support set tests (`apitest/contact_support_band_test.go`) check the published
heights, the rim, and a tray's floor and wall, and
band and departure tests (`apitest/contact_sweep_band_test.go`) check the track's
end and depth over the support set, and the departure, band track, wall
impact and rim refusal on a tray's floor.

In a scheduled world, a pair that an event leaves inside such a band
continues on its band track. It leaves the contact set once its event poses
read separated. The step's `RestSpeed` is `VelocityResidual`, so a corner the
solve left resting stays on the track. A corner held below the face is
corrected at the next event, and a slice that starts there solves on the
contact at its start poses, correcting up to the penetration the previous
step admitted. The tumble rest tests (`dynamics/tumble_rest_test.go`)
drop a hexagonal prism and a wedge on a vertex and check that each rests flat
on its cap, spin a box on its corner inside the band, and rest a box on its
face at a `5 µm` band. At a `0.5 nm` band a tumbling box does not rest: it
rocks between its edges, landing on one edge at each step's kick and lifting
the other.

## Bodies and response

`NewWorld` admits two or more sound solids and lists every body pair in
canonical world order (`World.Pairs`), with an exclusion or a material
override per pair, in any role mix. Each dynamic body uses either density-derived mass and inertia or a complete
caller-supplied bounded record. Density-derived properties currently cover
source boxes, admitted untapered prisms under any frame or rigid placement,
full source spheres, qualifying revolved cylinders, full or partial revolves
about an exact in-plane axis, sweeps and cups built from those prisms and
revolves, and verified faceted Booleans. Every other solid
whose `VerifyAll` mesh carries an occupied-volume proof is integrated over
that mesh: solid lofts, unplaced exact stitched solids, and sweeps, cups and
revolves the analytic paths refuse, refined until the tensor interval proves positive. A
placed or certificate-welded stitched solid, and any payload whose mesh
carries no such proof, returns `decad.ErrUnsupported`. Those payloads may need
supplied properties, but those properties cannot replace a missing contact
proof.

Every world, whatever its body count and in any role mix `NewWorld`
admits, kicks every dynamic body once and moves every body from event to
event along its drift or driver. Its
broad phase sweeps only the pairs whose `SweptBox` values are not strictly
disjoint. An initial contact, an impact or a transition cuts the step at its
exact fraction, and every body advances there on its certified path. Pairs
that touch or shallowly overlap there with a bounded manifold, and the pairs
they rest on, form islands of dynamic bodies with their fixed and kinematic
supports. Each island is solved for normal impulses and, where the pair's
friction is positive, Coulomb friction impulses, and certified in exact
interval arithmetic: every friction impulse lies in its cone, a sticking
point stops sliding, and a slipping point's friction opposes its slide.
All of an island's impulses act at once, so friction at one contact can
drive a body into another: a sphere striking a floor and a wall together
can take about twice its frictionless normal impulse at each.
Shallow overlaps within `ContactSlop` and the impact bracket's travel are
corrected, and bodies resting on one another move together. A curved pair
that bounces apart and still overlaps by an ulp after the correction, or
ends apart by less than can be proved, is pushed provably clear within the
same allowance. A resting pair the correction leaves an ulp off is moved
back into exact touch where a touching pose exists, as for a disk on a face;
otherwise, as for two spheres resting off center, it is pushed apart by half
of `ContactSlop` and lands again at the next step, and on a persistent track
it returns `dynamics.Undecided`. A body landing on a body that rests on a
fixed support is corrected and pushed alone. Two spheres spinning after a glancing
frictional impact meet again through the rotating sphere-pair impact
bracket. Co-moving bodies leave with one exact common velocity, so a stack
can bounce and land as one.
A transition or a graze publishes a zero-impulse event, and the step then
continues from the event; a graze of a positive-friction pair returns
`dynamics.Undecided` with `StepUnsupported`.
A pair that touches at zero speed and needs no impulse joins the contact set
without an event. A pair in the contact set may ride a band track: it
continues while the track's depth stays within `PenetrationResidual`, and
the slice ends at the last grid time it does, where the pair enters an
island again. A rotating pair's impact advances to its bracket's right end,
and its island takes the manifold the rounded poses there show. A
`ContactBand` is a touch whose band must lie within `PenetrationResidual`,
and `NewWorld` admits a `SupportBand` only within it. A band track's end
solves on the support set the rounded poses there show, which holds the
corner whose arrival ended the track. A wider band leaves the step `dynamics.Undecided`, and so does a fixed pair
in such a band, with `StepFixedPairRelation`. A bounce sequence ends when an incoming speed falls to
`ImpactSpeed`; one whose events reach `MaxEvents` with time remaining stops
the step after the event that reached it. Kinematic bodies take
`PoseSegment` drivers, translating or rotating, and an island reads each
contact point's driver velocity, and the driver's work there, from the
driver's exact velocity field. A graze with a rotating driver returns
`dynamics.Undecided` with `StepUnsupported`. An `Undecided` report names its time interval, the
island's bodies and the exceeded limit, and its `Trace` replays the certified
prefix. `dynamics.Timeline` chains steps from one state, stops at the first
`Undecided` step, and samples any time up to its certified end, from many
goroutines at once.
A step's `Next` state carries the pairs resting at its end. The next step
continues each pair whose bodies the kick leaves unchanged with no solve;
a kicked pair is solved again. `Next` also carries the step's swept boxes, pair sweeps and island
solves, and a later step reuses any whose inputs repeat exactly, with the
same published result. `MaxPairSweeps` caps the `SweptBox` and `SweepPair`
calls a step makes.
Schedule tests (`dynamics/schedule_test.go`) check the swept pairs, the
drift poses and trace samples, and the reuse across a resting pyramid's
steps. Event tests (`dynamics/schedule_event_test.go`)
bounce a sphere five times in one step, bounce a box stack, lift a sphere on
a kinematic platform, and graze and slide off an edge.
Island tests (`dynamics/island_test.go`) rest a 3-2-1 box pyramid under
gravity and rerun the two-sphere impact through the island solver.
Island friction tests (`dynamics/island_friction_test.go`) rerun the
four-corner Coulomb slide and slide a box across a box the floor holds.
Timeline tests (`dynamics/timeline_test.go`) bounce a sphere over three
steps against the closed-form bounce times.
Tip tests (`dynamics/tip_test.go`) tip a box from its edge through band
slices and rotating impacts until it lands on its far edge. Under a zero
`SupportBand` it then rocks between its two bottom edges, and the step stops
`Undecided` once a far edge closes within one grid step of the near edge's
touch. Under `SupportBand = PenetrationResidual/2` it comes to rest flat: a
four-corner solve stops it with exactly zero velocities, and every later
step absorbs its kick on all four corners.
Band rest tests (`dynamics/contact_band_test.go`) rest a body on a
displaced one within `PenetrationResidual` and stop below its band, and drop
a chamfered block onto the tray, where it bounces and rests on its four
lifted corners. They also drop a revolved bottle, read as a held mesh,
which bounces twice and rests on its lifted base; each landing's published
witness torque matches the one recomputed from its contact points.
The stack-and-drop scene test (`dynamics/scene_test.go`) runs 2 s of a
box pyramid resting under friction while three spheres land on the floor and
on each other and roll away, and a cylinder lands on its end disk; the `_gallery` module
renders the same timeline frame by frame. The same file's tumble scene
test drops four spinning boxes, a hexagonal prism, a wedge and a stitched
tetrahedron, each on a corner, into a `Cut` tray: every body bounces on
corners and edges and comes to rest face down on the tray's floor within a
third of a second. The whole 3 s scene takes minutes, so `dynamics` runs
it when `DECAD_TUMBLE_FULL` is set and runs four of its bodies otherwise;
the `_gallery` module runs and renders all of it.
Its parts-bin scene test drops a shelled cup, a block chamfered `2.3 mm`, a
loft, a straight hexagon sweep and a revolved bottle onto the same tray while
a cylinder rolls across its floor without slipping. The block and the bottle,
read as displaced held meshes, rest on their lifted bands; the bottle's
landing publishes its witness spin; the cup rests on its four bottom corners.
The whole 4 s runs in the `dynamics` tests, and the `_gallery`
module runs and renders all of it.

Two- and three-body worlds take the same step as larger ones.
Kinematic impact tests (`dynamics/kinematic_impact_test.go`)
check driver work and replay, and the
rotating driver tests (`dynamics/kinematic_rotation_test.go`) strike a box
with a turning driver and check the impulse its velocity field gives.
Three-body friction tests (`dynamics/three_body_friction_island_test.go`)
strike a sphere into a fixed floor and wall at once, sticking, sliding at
the cone, and bouncing. The
three-dynamic friction test (`dynamics/three_body_dynamic_friction_test.go`)
solves symmetric, unequal-mass and asymmetric-speed three-sphere islands.

Two dynamic spheres that move on together in persistent touch after a
zero-restitution impact stop the step at that impact with
`StepPairUndecided`: the persistent sphere-pair replay needs the corrected
centers exactly one radius sum apart at every rounded pose. The
two-dynamic test (`dynamics/three_body_two_dynamic_test.go`) checks the
impact and the refusal.

## When a proof stops

| Call | Result when the request exceeds its certified path |
|---|---|
| `ContactPair` | `ContactUndecided`, or a proved relation with no manifold and a reason such as `ContactNoNormalProof`; `decad.ErrUnsupported` while a body has a check that only `Document.Verify` runs |
| `SweepPair` | `SweepUndecided` with a cause and unresolved interval; `decad.ErrUnsupported` as `ContactPair` |
| `SweptBox` | `decad.ErrUnsupported` when the body's bounds or the path's travel bound are not finite, or as `ContactPair` |
| `Body.MassProperties` | `decad.ErrUnsupported` when density-derived bounded mass or inertia is unavailable |
| `NewWorld` | `dynamics.ErrUnsupported` for fewer than two bodies, positive friction on a pair with a kinematic body, or an effective friction outside the finite range; `decad.ErrUnsupported` for a body with a `Density` while it has a check that only `Document.Verify` runs |
| `World.Step` | `dynamics.Undecided` with `Next == nil` when contact, response, or replay lacks proof, and for an island gate beyond its limit, an uncorrectable overlap, events reaching `MaxEvents` with time remaining, calls beyond `MaxPairSweeps`, or a rounded pose a box exclusion no longer covers |
| `Trace.Sample` | `dynamics.ErrUnsupported` if a rounded pose loses its cached proof or a box exclusion, or the step stopped before it certified its input state; `dynamics.ErrInvalidInput` for time outside the step or its certified prefix |
| `Timeline.Advance` | `dynamics.ErrTimelineStopped` after an `Undecided` step stopped the timeline |
| `Timeline.Sample` | `dynamics.ErrUnsupported` for a time below zero or beyond `End()`, and at time zero with no advanced step while a body has a check that `Document.Verify` has not passed or after a first step that certified no state |

A generic positive-bound faceted body can prove strict clearance above a
floor without proving a touching support face. Sphere contacts at box edges,
tilted cylinders, posed or swept cylinders on their sides against anything
but a signed-axis face of an exact planar solid, and other rotating contacts
also stop at their first missing proof. The detailed gates and algorithms are
in the [collision design (Part C)](multibody-dynamics-design.md) and its linked
contact, sweep, mass, and rigid-dynamics designs.
