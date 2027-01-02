# Faceted Vertex Bounds Design

Per-vertex displacement bounds on faceted bodies, carried through every mesh
boolean, so that a chain of booleans over planar-faced bodies is limited by
the bound of the geometry each new pair touches rather than by one global
held-mesh bound per body. Companion to `agent-docs/tessellation-design.md`, whose
§2 proof record, §7 faceted restatement and §11 boolean composition this
design refines, and to `agent-docs/evaluator-design.md` §9, which owns the mesh
boolean. References of the form "core §N" are to `agent-docs/api-design.md`;
"tessellation §N" to `agent-docs/tessellation-design.md`; "evaluator §N" to
`agent-docs/evaluator-design.md`; "sweep §N" to `agent-docs/sweep-design.md`.

No public type changes. `Vertex.Bound`, `Faceted.Bound`, `FacetedCurve.Bound`, `Measurement.Bound`,
`Box.Bound` and `Mesh.Bound` report proven per-vertex numbers. The one caller-visible behaviour is §5's
chain-depth refusal, which core §8 "The chain depth" states.

## 1. Problem

A global composition would give a boolean's `facetedPayload` ONE displacement bound, `MeshBound`, for every held
vertex of the body (`internal/facetedrecord/payload.go`). Every reading would compose from it: every `Vertex.Bound`, every face's
`Faceted.Bound`, every rim edge's `FacetedCurve.Bound` and length bound, the
area bound (`MeshBound × perimeter`), and the box bound (`Radius3D(MeshBound)`).
Restating the result (`facetedrecord.Restate`) would give every face that one number as `sourceBound`, and
the next boolean would divide the SUM of the two operands' global bounds by the sine of the SHALLOWEST crossing
anywhere in the pair (tessellation §11 step 7).

So one union's rim bound would become the whole body's bound, and the next union would amplify it again at every
vertex, whether or not the new pair touches the old rim. The factor per union is `1/sin θ_min` plus the weld, so
a chain of shallow crossings compounds geometrically. A global chain-depth gate would refuse the result as an operand
once `MeshBound` exceeds the next pair's chord tolerance (`meshbool.ChordFactor` `×` the pair diameter). Long before,
the published volume, box and vertex bounds would grow for a body whose held vertices never moved.

Tessellation §2 allows a `facetedPayload` to "retain a tighter displacement per live faceted face". A per-FACE
bound is not enough: a trunk wall is one face cut by every branch that enters it, and a cone wall is one face
cut at both ends, so a per-face figure carries every rim's amplification across the whole face. The held vertex
is the unit that stays local.

## 2. The bound model

Every held mesh has, for each vertex `v`, a **vertex bound** `β(v)`:

> There is a point `v*` of the true boundary with `|v − v*| ≤ β(v)`. `v*` is
> the point the held vertex stands for: the exact rational vertex a mitred
> sweep rounded, the exact crossing point of two true faces for a rim vertex,
> or any nearest true point for a vertex of a chorded analytic mesh.

A facet `t = (a, b, c)` then has the **facet bound**

```text
δ(t) = max(β(a), β(b), β(c))
```

and the claim tessellation §2's `sourceBound(face)` makes for a face is made
per facet: the true piece of the boundary that facet stands for lies within
`δ(t)` of the facet, two-sided, under the certified correspondence the facet's
own producer proved. `sourceBound(face)` is the maximum `δ(t)` over the
face's facets, and `Mesh.Bound()` is the maximum over the mesh, so both keep
tessellation §2's meaning unchanged.

**Why the facet bound is the corner maximum.** Every point `x` of a held
facet is a convex combination `Σ λ_i v_i` of its corners. The point
`x* = Σ λ_i v_i*` lies on the plane through the three true points, and
`|x − x*| ≤ Σ λ_i β(v_i) ≤ δ(t)`. For a PLANAR true face the three true
points lie in that face's plane, so `x*` is a point of the true face's plane
and the affine triangle `(a*, b*, c*)` is the facet's true piece exactly;
this is the model tessellation §2's `stitchPayload` and `chainPayload` rows use ("the largest `Vertex.Bound()` over the
vertices that face's own triangles touch"), and `PerturbedTriangleAreaAllow`
already charges area under it. For a CURVED true face the affine triangle is
not the true piece, and the corner bounds alone do not cover the chord
sagitta between them; §2.1 states how such a mesh enters this model.

**End correspondence.** Flush admission (`agent-docs/flush-contact-design.md` §4.2) reads one more property of
these bounds, an invariant of every producer whose faces read as carrier faces: every held outline vertex `v` of a
planar face stands for one point `v*` of the true outline with `|v − v*| ≤ ρ(v)` (flush-contact §4.3), the held
outline edge `(a, b)` stands for the true outline arc from `a*` to `b*`, and at a corner vertex `v*` is the true
corner. The producers keep it as follows:

- an analytic payload (prism, BRep, cup, every chorded analytic mesh): a vertex that ends a rim between two planar
  faces is a record vertex (a section vertex, a cap–wall corner, a sketch fillet's tangent point), displaced only by
  the coordinate, section, axial and placement terms §2.1's reading folds into `β`;
- a Faceted payload (§3): a kept operand vertex keeps its point and bound (§3.1); a vertex placed on a held facet
  edge (§3.3), and every vertex in the middle of an outline chain along one neighbour face, stands for the affine
  point of that edge's true counterpart within its `β`; a rim vertex at a corner stands for the meet of its two rim
  segments' true curves, within `ρ(v)`, which can exceed `β` (flush-contact §4.3);
- placement and similarity map `v*` with the body (§4) and charge the rounding in `β`.

A producer that cannot state it does not enter flush admission: its faces read as no carrier faces.

### 2.1 What each mesh publishes

A mesh node (`topo.Mesh`) keeps a per-vertex record beside `FaceBound`:

```text
VertexBound []float64   // one entry per vertex, millimetres; nil when absent
```

| Producer | `vertexBound` | Why it is sound |
|---|---|---|
| `mitredSweepPayload` (sweep §16) | each vertex's own rounding gap, `Radius3D(ProvenUpRound(gap_v))`, where `gap_v` is the largest per-coordinate gap between that vertex's exact rational and its float (the per-vertex value the build already computes before taking `delta` as the maximum, `internal/sweepmitre/placement.go`) | the true faces are the exact polygons on the rationals, so every facet's true piece is the affine triangle on its corners' rationals |
| `facetedPayload` | the payload's own per-vertex record (§3), restated unchanged | composed by §3 from operand records |
| `stitchPayload`, `chainPayload` | every corner's `Vertex.Bound()` | those rows already state the corner-maximum model |
| every chorded analytic payload (prism, BRep, cup, revolve, loft, cap-blend) | ABSENT (`nil`) | the facet's own sagitta is not a corner property |

**A mesh with no per-vertex record reads `β(v)` as the largest `faceBound`
over the faces whose facets touch `v`.** That is a two-sided statement the
mesh already made: `v` lies on a facet whose face's true patch is within
`faceBound` of it, so a true point within `faceBound` of `v` exists, and
`δ(t) = max corner β ≥ faceBound(face(t))` keeps every facet's own published
displacement, including its chord sagitta, because every corner of `t` touches
`face(t)`. The reading is looser than `faceBound` only at a corner shared with
a coarser neighbouring face, which is the conservative direction. A curved
payload that later wants a per-vertex record must fold its facet departure
into every corner's `β` itself; a separate per-facet departure term is not
part of this design.

**A mesh with a planar record** (`topo.PlanarRecord`, tessellation §2) and no record of its own reads less at a
planar face's corners when a mesh Boolean prepares it (`booleaneval.planarVertexBounds`). On such a face the chording
moves only the region between each chord and its arc, so away from there a facet's true piece is the triangle on its
corners' true points, within the record's own bound:

- A corner on a curved face takes the largest `faceBound` over the faces that touch it, as above.
- Any other corner takes the largest own bound over the facets that touch it.
- A facet with no corner on a curved face that a chord's region can reach (`meshbool.ChordIndex`) counts with its
  `faceBound`.

So `δ(t) ≥ faceBound(face(t))` holds for every facet a chord's region can reach: it has a corner on a curved face, or
the last rule applies. Every other facet keeps its own bound, and a wall's straight corners owe nothing to the arcs
beside them. The shifted copy's stored bounds, which a shift certificate seals, keep the coarser reading.

## 3. Composition through one boolean

The mesh boolean (evaluator §9; `internal/meshbool`'s `MeshBoolean`, `CutTriangle` and `StitchFacetsContext`, driven by `boolean.go`'s
`evaluateBoolean`) produces three kinds of result vertex. Each gets its bound from one rule, and no rule
reads a global figure.

### 3.1 An operand vertex keeps its own bound

A kept vertex that was a vertex of operand A lifts to the exact rational of
its float (`booleaneval.PrepBoolMesh`) and rounds back to the identical float at the
final weld (`StitchFacetsContext`), so its weld displacement is exactly zero and
`β_result(v) = β_A(v)`. The same holds for operand B.

### 3.2 A rim vertex takes the pair's own trim amplification

A rim vertex `r` is an exact point of the contact segment of ONE facet pair
`(t_A, t_B)` (`TriContact.P0`/`P1`). Its bound before the weld is

```text
β_pre(r) = upRound( (δ(t_A) + δ(t_B)) / sin θ(t_A, t_B) )
```

with `sin θ(t_A, t_B)` the proven lower bound `SinLowerBound(c.Sin2)` of THAT
pair's crossing angle, read from the contact's own exact `Sin2` rather than
from the pair-wide minimum §1's global composition divides by. The argument is that composition's, applied per
pair: the true piece of `t_A` lies within `δ(t_A)`
of `t_A`'s plane and `t_B`'s within `δ(t_B)` of `t_B`'s, the intersection of
two slabs of those half-widths crossing at `θ` is a tube of half-width
`(δ(t_A) + δ(t_B))/sin θ` about the exact crossing line, and the true rim
point `r*` lies in that tube. A rim vertex two contact segments share (a
chain vertex) takes the larger of the two values, and §3.2.1 where the rim turns there. The pair-diameter refusal
stays per vertex: a `β_pre(r)` at or above the pair diameter `dPair`, or a
non-finite one, refuses the operation with the same `ErrUnsupported`.

**Corners.** The tube bounds movement across the crossing line only. Where the rim turns from one source face to
another, §3.2.1 bounds the movement along it.

Both operand facets of a contact are known exactly where the contact is
classified, so `MeshBoolean` computes the pair's `RimBound` from its `Sin2`,
`δ(t_A)` and `δ(t_B)` there and records it against each segment endpoint's
exact point. `KeepSide` then gives every kept facet corner its pre-weld bound
(`KeptFacet.Beta`): an operand corner its own `β`, a recorded rim point its
`RimBound`, a point that is both the larger, and any other point §3.3's.

#### 3.2.1 Corners of the rim

The tube above bounds movement across the crossing line. It bounds a rim vertex only where the rim runs on between
the same two source faces. Where the rim turns from one source face to another, the vertex stands for the point where
a crease (the edge between two source faces of one operand) crosses the other operand's boundary, and that point also
moves along the line. `meshbool.settleRimCorners` reads those vertices:

- **Exact.** Every segment that ends there has a zero `RimBound`. The vertex lies on the true planes of all its
  facets, and the bound stays zero.
- **Pierced.** Every crease through the vertex pierces the other operand by the rule below. The vertex takes the
  largest of its segments' `RimBound` and the rule's bound for each crease.
- **Bounded by places.** That rule fails, or states more than twice the segments' own bound (`looseCorner`). The vertex
  takes the reach of the places below, where that is less.
- **Bounded by its own proof.** A point a flush pair or a native rim record bounds keeps that bound.
- **Unproven.** Any other corner: neither rule below bounds it, or its bound is over an eighth of the smaller operand's
  diagonal (`vagueCorner`). A bound that large says no more than §3.2.2's wide bound, and as a held bound it would make
  every later operation refuse.

**The pierce rule.** Let `w` be the largest `β` of the crease's vertices near the held corner `p`, `n` the unit
normals of the other operand's facets near `p`, `d` their largest `δ`, and `s` the least `n·e` over those normals and
the directions `e` of the crease's edges, all of one sign. Then the true corner lies within `(w + d)/s + w` of `p`.

*Proof.* Let `q` be the point of the held crease a length `t` along it from `p`. Suppose a near facet has a point `y`
with `|y − q| < t·s`. For every near normal, `(y − p)·n = (q − p)·n + (y − q)·n ≥ t·s − |y − q| > 0`. The straight way
from `p` to `y` leaves the held solid at `p` and can reach its boundary again only against a normal, so `y` does not
exist. The true crease runs within `w` of the held one (§2, "End correspondence") and the other true boundary within
`d` of the held facets, so past `t = (w + d)/s` the true crease is clear of that boundary, inside it at one end and
outside at the other. It crosses in between, at a point within `w` of some `q` with `t ≤ (w + d)/s`. ∎

*Straight crease through flat facets.* A facet whose plane holds `p` has its true piece within its slab half-width of
that plane, so its `d` is that half-width. When every near facet's plane holds `p` and the crease's edges share one
direction, the true corner lies within `w` of a line through `p` and within `d` of a plane through `p`. The farthest
such point is `hypot(d, (w + d·cos)/s)` from `p`, with `cos² = 1 − s²`, and the rule takes that value
(`flatPierce`).

*A single straight edge.* The bound of a crease's end also counts how far an earlier corner slid along that crease, and
the slide moves no point of the crease off its line. Where one held edge reaches past `p` by more than the rule needs on
both sides, `creaseTube` bounds `w` again and the smaller value serves. An operand the gap tolerance moved keeps the first
value.

- Two walls that cross: the crease lies in the slabs of both facets, so within the section of the two slabs.
- Two cylinders about parallel axes, or a cylinder and a plane along its axis (`rulingTube`): seen along the axis, the
  points within both surfaces' bounds make one patch at a tangency and two apart otherwise. The crease is connected and
  keeps to one patch, so no point of it lies farther sideways from its true end than the patch is wide. The smaller of the
  two ends' `β`, that width and the lean of the held edge against the axis add up to `w`.

"Near" is every facet within its own `δ` plus `(w + d)/s + w + d` of `p`; the rule reads facets and crease again until
that reach stops growing. The rule holds whichever source face of the other operand the true crease crosses.

**Three source faces.** For a live single pierced crease without a moved operand, `pierceSurfaceBound` reads all facets
whose whole bounds let their true pieces reach the ball from the pierce rule. The search grows the facet-box query
by the largest difference between a whole bound and a facet bound. Its exact distance test uses the whole bound,
including the reach of a planar trim beside a chord. Where a trim can reach the ball, keep the pierce bound. When
the facets name three source faces in total and one surface
carrier per face, the corner lies on all three carriers inside the ball. Each carrier lies within its
outward-rounded tangent slab there. `planesMeet` encloses the intersection of the slabs in another ball. Repeat up to
three times while the radius at least halves. Each ball encloses the same corner. An absent or ambiguous carrier leaves
the pierce bound in force. The original corner bounds still decide which corners can pass a rim point and which
neighbourhoods need a surface graph. Once a pass is admitted, the true corner is one witness for the passed point.
Its distance is at most the distance between the two held points plus the tighter bound around the held corner.
Only that pass takes the smaller bound. A pass drops out when the lower distance between the held points strictly
exceeds the sum of the tighter corner bound and the neighbor's own floor. The two balls then lie on opposite sides
of a separating plane. The point keeps its own floor and the bounds of its other passes. A possible pass above the
floor still enters the facet slab read when tightening reaches the floor. The surface graph fallback keeps the
largest rim point bound before this tightening.

**Places.** `meetBound` reads where the creases near `p` can meet the other operand at all. It takes any number of faces
and creases. A *place* belongs to one held edge of a crease and one facet of the other operand: it is the stretch of the
edge, with the bound of its ends around it, that comes near enough to the facet, to the facet's plane, and to the point
the planes of the three facets share. Places that touch hang together. The true corner lies in one of the places that hang
together with `p`.

*Proof.* Take the held faces to the true ones along straight ways. All the while an edge of a crease stays within its
ends' `β` of the held edge and within the slabs of its two facets, and a facet of the other operand within its slab and
its `δ`. So a point where a crease meets the other operand is always in some place. Such a point moves without a jump,
also where it passes from one crease to the next, and starts at `p`, so it never leaves the places that hang together with
`p`. It can end only by meeting another such point, and then both vanish. ∎

The rule refuses where a mesh ends beside a place and past 256 places. After 32 refusals or bounds past `vagueCorner` in one
Boolean it is not asked again, because one already leaves the body undecided.

*Reach.* At the end of the way the corner also lies on the three true surfaces (Exact surfaces, below). `trueReach` leaves
out the parts of the places those surfaces do not pass through. Within `r` of a point, a surface lies within `K·r²/2` of
its tangent plane there, for `K` its largest second derivative, so it lies in a thin slab (`TrueSurface.near`). A ball
around the farthest part of the places is dropped where a slab misses it, shrunk to the box its three slabs cut out, or
halved along the line two slabs share. The farthest ball left bounds the corner after every step, so the loop can stop at
any time. A facet with no exact surface keeps the slab of its plane.

**Along.** A crease may stay within the bounds of the other operand's facet from end to end (`staysAlong`), so the bounds
do not say where it passes through. Where the exact surfaces leave single points there (`pinnedParts`), the corner is one of
them: the crease has places like any other, and *Reach* bounds the corner by those points (`joinedPlaces`). A ball past the
end of its crease on the true end face is dropped (`pastEnd`).
Each place is searched once by itself (`placeSearch`). `placeTally` reads the answer for several places from those searches
where it is sure to be the one of a search over all of them, and `pinnedParts` searches them together otherwise. Where the
three pieces share a stretch of a straight line, `sharedLine` reads from the first ball the least number of steps the search
needs. More than its limit means no single points. The searches it saves run after all where a later place would extend how
far the corner is read, for the place they would have ended at sets that. A metered pass always searches, so its charge does
not depend on what was read before.
It reads the same of an arc where an exact plane square to the axis of an exact cylinder cuts it and a cone about that axis
passes through the circle (`arcStretch`), such as where a sleeve's inner rim lies on a tapered post. The arc lies within
rounding of all three surfaces, so their slabs hold it at any center, and no face ends it. The arc read first is the one
about the point of the circle nearest the ball's center. Where that point lies over the middle of a flat facet of the
round face, the arc touches the side of the facet's slab, so the arcs two half angles to either side are read too. An
arc counts only where it lies inside every facet's held slab by more than the rounding of that slab's height about
another ball's center (`heightRounding`), so no later ball drops a point of it. One search alone stops at its limit, so
such a count does not stop the walk: the walk goes on, and the searches put off run in order before it reads farther.

**Resting creases.** Where the true crease lies on the other operand's surface from end to end, every point of it is a
point the corner can be, so the corner needs no single place (`restsOn`). The crease is the circle in which an exact plane
and an exact cylinder meet square to one another, and the other surface is an exact torus whose tube has that circle:
its radius is the tube's, its plane holds the torus's axis, and its center lies on the torus's own circle
(`circleOfTube`, decided exactly). Or one of the crease's own two faces lies on an exact cylinder, and the other
operand's face on the same one (`TrueSurface.same`): the crease lies on that cylinder with its face. Or the other
operand's face is proven exactly planar, the crease's operand is a Revolve whose record states no displacement of its
meridian or origin (no section, blend or arc shift: a curve bound does not count a junction blend's rounding), and every
edge the crease's two faces share is a circle or an arc with a zero curve bound that lies in that plane
(`SourcePlane.HoldsCircle`), whatever the two faces are, such as the junction of a countersink and its bore lying in the face a Cut enters. An attempt that
moves an operand takes none of these (`BoolMesh.StatedSurfaceOf` is nil there). The solid it states has the crease off the
other's surface, and the two then meet at single points, however short the move: a circle moved in its own plane meets
its old place in two points only, which can lie its radius away from the held corner.

*Proof.* Let `w` be the largest `β` of the held crease edge's ends, `d` the largest `δ` of the torus's facets at `p`, and
`ϱ` the lesser of the tube's radius and the radius of the torus's hole, so no part of the torus bends more than `1/ϱ`;
for a shared cylinder `ϱ` is its radius, and "torus" below reads as that cylinder; for a plane `ϱ` is unlimited and the way below is straight. The
held corner `p` stands for a true crease point `x` with `|p − x| ≤ w`, and `x` lies on the torus. The held facet at `p` has a
point `z` of the true face within `d` of `p`. So `|x − z| ≤ w + d < ϱ`, and a way over the torus shorter than `2(w + d)` joins
them. If `x` were off the true face, that way would cross the face's rim within `3w + 2d` of `p`, and a facet of a
neighbouring face would come that near, with its own bound. The rule reads every facet within `4(w + d)` and requires that
reach to stay below `ϱ`. So `x` lies on both true boundaries, and the corner's own bound, at least `w`, covers it. ∎

**Unplaced corners.** Where the surfaces leave no single points, as at a flush contact or at a cone both operands share, or
where the places cannot be followed, nothing says where on such a crease the corner lies. The result marks the vertex
(`Payload.Unplaced`), and the mark follows placement and scaling. The vertex, and an edge that ends there, state the
corner's reach of §3.2.5, or the late wide bound where no reach is stated. Such a corner is no miss for `maxMeetMisses`. A corner whose pierce bound is proven and no larger
than `vagueCorner` uses that one instead. The operation keeps the segments' bound for its own use, and §3.2.5 bounds how
far apart the surfaces lie there. A later operation reads the marks (`BoolMesh.Unplaced`): a crease of the operand
does not count as ending at its held end where a window reaches a patch of §3.2.5.

**Exact surfaces.** A corner needs the surface under a facet's true piece, also where the face's tag no longer proves a
normal. `BoolMesh.TrueSurfaceOf` names it from these sources:

| Surface | Stated by |
|---|---|
| Plane, cylinder, cone, sphere, torus | the retained tag of the operand's face, or `topo.FaceTruth.Wall` (`agent-docs/faceted-source-retention-design.md` §3.8) |
| Screw | a coil's wall over a straight profile line, read from a coil operand or from a groove named for the operation, found by its role (`meshbool.ThreadWalls`) |
| Twist | a wall of a straight twisted sweep (`agent-docs/sweep-design.md` §17.1) |
| Curves in a plane | a wall of a loft of lines and arcs, for its two section planes (`agent-docs/loft-design.md` §5) |
| The surface of a split face | the producer of the split (`meshbool.SplitSurfaces`) |

**A moved operand.** An operand the gap tolerance moved is decided against the solid the result states, whose bounds
leave out the move (`BoolMesh.DecidedBound`, `agent-docs/gap-tolerance-design.md` §5.2). Both rules decide with those
bounds, and state the corner's bound with the charged ones: the pierce rule in its formula, the places at the edges that
pass through `p`.

**Split faces.** Rounding leaves the triangles of a cutter's flat or conical bevel on many planes, and the solid built
from them has a face per plane. The producer states which faces are parts of one true face (`brepmodify.MeshRims.Part`),
and those faces share one `topo.SplitFace`. An edge between two such faces is a line of the mesh, not a crease, so the
rim runs on across it as it does inside any curved face. Trimming, moving and scaling keep the statement; a merged face
keeps it when all its members share it. No geometric test declares a split face: a nearly flat edge between two faces of
their own is a crease.

A moved corner may pass rim vertices near it. Let `R` be the corner's bound, `k` such a vertex and `e` the direction
from the corner to `k`. Either the true corner lies as far along `e` as `k`, and is then within `R` of `k`, or the true
rim runs from the corner past `k` and crosses the plane through `k` across `e`, on a face pair of one of the segments
between. That crossing is within `(o + r)/c` of `k`, for `o` the distance from `k` to the segment's line, `r` its
`RimBound` and `c` the cosine between the line and `e`. `k` takes the largest of these (`alongRim`). The walk goes to at
least 64 segments and then until it has walked twice the sum of the distance from the corner to `k`, `k`'s bound and
`R`, so a finely divided rim is followed as far as a coarse one. Where the rim cannot be followed past `k`, or `k` is
itself a corner, `k` takes its distance to the corner plus `R`. Where the exact surfaces place the true corner in a
small ball (`trueCorner`), `k` takes its distance to that ball instead when it is less. `R` is the corner's own movement
here, not the larger bound of its segments (`rimPoint.moved`). Two corners whose true places a plane
across the line between them keeps apart do not widen each other (`cornersApart`). Balls of the decided bounds that are
apart prove it. So do the reaches of the two corners along the unit way `e` between them, where they add to less than the
distance: a corner the pierce rule decided lies, on each of its creases, within `w` of a point of the held crease a length
at most `t = (w + d)/s` from it, so along `e` it lies at most `t·max|e·u| + w` from the held corner, over the directions
`u` of the edges of that run. The larger figure of two creases counts, and never more than the decided bound. A corner
that `meetBound` decided, or one with a crease that has no proof, counts its ball. The scan reads the vertices in each corner's window along X, and a replay's work budget is charged for
each one read.

**An unproven corner.** A corner the rules above leave without a usable bound is unproven, except on a crease that runs
along a facet (*Unplaced corners*). The operation neither refuses nor searches for a proof. It keeps the segments'
`RimBound`, which assumes a proof that nothing has given, and the result carries a held check (`topo.NewUnprovenCheck`)
under `agent-docs/command-api-design.md` §3.1. `Verify` reports the validity of the result, and of every body built from
it, as undecided. Later operations read the kept bounds, and public readings state §3.2.2's. Rim bounds in the refusal
of §3.2 (the pair diameter) read segments alone, so a corner's bound never refuses an operation.

#### 3.2.2 What an unproven body states

The kept bounds of a body with an unproven corner may be far too small: a crease that meets a wall at 0.005° ends
9.6 mm from its held end while every segment bound reads under 0.002 mm. Two readings therefore exist.

- **Held bounds** stay on the topology nodes and in the payload. Operations read them to size tools, choose chords and
  gate a chain, so an unproven corner refuses no later operation. Their results carry the same check.
- **The wide bound** (`topo.WideBound`, `Body.Wide`) is what every public reading states: `Vertex.Position`,
  `Edge.Curve`, `Edge.Length`, `Face.Surface`, `Face.Area`, `Face.Centroid`, `Body.Bounds`, `Body.Area`,
  `Mesh.Bound` and the exports that quote it. The larger of the held and the wide bound is published.

`Reach` is at least the distance between any point of the true body and any point of the held one. For a mesh Boolean
(`topo.PairWideBound`) it is the diameter of the operands' joint box, each grown by its own bound, plus the `Reach` of
every unproven operand: the held and the true result are both parts of that box. `Area` is the sum of the operands'
area upper bounds, because the result's boundary is part of theirs. A placement or a uniform scale carries both under
its stretch and rounding (`WideBound.Placed`).

An operation that builds its result from an unproven body's boundary without a mesh Boolean, such as a blend, gets a
derived wide bound (`topo.widen`, called where a result takes over its sources' checks). A Boolean composes its volume
and centroid from the operands' occupied-volume proofs, which no corner enters (§6), so those two readings keep their
bounds. A derived body has no such composition, and its volume and centroid are widened too.

`Body.Tessellate` returns an unproven body's held mesh at every tolerance, with no proof flag and `Reach` as its bound:
no finer mesh exists, and a refusal would say no more. `Refine` proves a surface bound from the source solids and reads
no corner (`agent-docs/body-refine-design.md` §5), so a refined body's mesh states that bound and refuses a tolerance
below it.

#### 3.2.3 How far apart the surfaces lie at a corner

A corner's `β` bounds its movement along a crease. The two surfaces stay closer than that: a wedge edge that leaves a
10 mm post at 4° has its corner 0.0094 mm off, while mesh and solid lie 0.0008 mm apart. `Payload.Boundary` states that
second distance `S` for a whole mesh Boolean result: every point farther than `S` from the held boundary lies in the
true solid exactly when it lies in the held one. `BoundaryBound` reads it.

**Away from the corners** the bound each vertex had before `settleRimCorners` raised it covers the surface.

**Around a corner** (`meshbool.graphWithin`) the result, or for a Union what it leaves out, is what two sets `X` and `Y`
share:

| Operation | `X` | `Y` |
|---|---|---|
| Intersect | the first operand | the second operand |
| Cut | the target | what the tool leaves out |
| Union | what the first operand leaves out | what the second operand leaves out |

A point `p` of the true result lies in the true `X` and the true `Y`. A move that leads from there into both held sets ends
in the held result, so `p` lies no farther from it than the move is long. The same holds from the held result to the true
one. `S` is the longest such move, over both ways and over every choice the two sets leave open. Two readings of a set give
the moves that lead into it. Below, `δ` is the largest facet bound of that operand near the corner, or the operand's own `S`
where that is less.

*Against every normal.* A move `m` with `n·m ≤ −δ` for the outward normals `n` of all the set's facets near the corner
leads from the true set into the held one, and back. No way against every normal leaves the held set, and `m` ends at least
`δ` inside it, where the true operand agrees with the held one.

*Into one face* (`hollowFaces`). Each true face `g` near the corner is read against one plane: the tangent plane of its
exact surface at the corner, or its facet's own. Let `over(g)` be the greatest height of `g`'s own facets above that plane,
and `under(g)` the greatest depth of all the facets near the corner below it.

- The part of the window above every plane by more than `over` holds no boundary. One point of it proven outside the set
  shows that all of it is outside, so every point of the set is at most `over(g)` above the plane of some `g`.
- The part below the plane of `g` by more than `under(g)` holds no boundary. One point of it proven inside the set shows
  that all of it is inside.

So a move of `over(g) + under(g)` against the normal of `g` leads into the set, but `g` may be any of the faces. The true
faces have the same two figures: at most `δ` more, and for an exact surface at most its bend within the window. Where a set
has two near faces, both exact, and neither goes on below the other's surface, the bends also bound `under` (`endsAt`). From
the true set into the held one the move takes the true `over` and the held `under`, and back the other two. Where either
point is not proven, the set has no such move. The points are placed by the exact parity test and lie farther than `2δ` past
the planes' figures, so the true set gives the same answer there. ∎

For one plane from each set, the shortest move runs along one normal where that also answers the other plane, and otherwise
to the line the two planes share (`pairMove`).

"Near" is every facet that comes, with its own bound, within the corner's `β`, the rim's own bound and the length of the
move. A move against every normal needs that length twice, because it asks about the operand around its end. Where no move
exists, as at a thin sliver, the corner's raised bounds stand.

| Step | `Boundary` |
|---|---|
| Weld | adds the rounding and the lift of split facets (`StitchedMesh.Move`) |
| Placement, uniform scale | carried under stretch and rounding, dropped when the rebuild after it changes the mesh |
| Next Boolean | bounds the operand's kept vertices off the rim, and `δ` above (`BoolMesh.Surface`). Slab half-widths never read it, because the nearest true boundary may belong to another face |
| Seated Revolve Union (`chargeSeat`) | adds the overhang (`Payload.MoveTruth`) |
| Bounded replay, zone charges | not stated, so `MeshBound` stands |

#### 3.2.4 How far a facet's true piece leaves its plane

A corner that slid along the rim raises `δ` of every facet that touches it. The next Boolean would read that `δ` as the
facet's slab half-width and divide it by its own crossing sine, so the slide would count twice. A corner that slides stays
on the true surfaces of its faces, and leaves the plane of a facet by much less than it moved.
`Payload.FacetSlab` states that second distance for each facet of a mesh Boolean's result. `BoolMesh.FacetSlabs` reads it.

Let `t` be a facet of true face `g` with normal `n`, and `B` the farthest a point of its true piece lies from it. Such a
point `x` lies in the true piece of some facet `f` of `g` in the operand, no farther than `B` from `t`. With `s` the slab
half-width of `f`, `d` its facet bound and `φ` the angle between the two planes, `x` leaves the plane of `t` by at most the
smaller of

```text
s + d·sin φ + (greatest height of f's corners over t's plane)
s + (B + s)·sin φ + (greatest height of t's corners over f's plane)
```

The slab of `t` is the largest of these over every such `f`, and at least the `β` of each corner of `t` that did not slide.
It is never more than `δ(t)`.

*Rounding.* The planes and all six corners are exact, so the heights and `sin φ` have exact values too. `offPlane` first
reads them in floats and adds a rounding allowance relative to the coordinates of both triangles. The coordinates of `t`
alone do not suffice: over a facet of `f` far larger than `t`, float differences lose the whole height. Where the
allowance is more than 2⁻¹⁶ of the bound, it takes the exact values rounded up (`slabPlane`). The other readings near a
corner (§3.2.1, §3.2.3) follow the same rule. A test that a facet is too far to count is proven
(`pointTriDistanceExceeds`, `segSegDistanceExceeds`), and a height over a facet either charges the way to that facet's
corner or is exact (`planeHolds`).

*Which face the corner is on.* A true corner may lie on another face than the held one does, as where two rods of one radius
meet and all four faces of the joint pass through one point. Slid corners whose bounds overlap are therefore read as one
group (`slideReaches`). `B` reaches from `t`'s corner to the end of the bound of every corner in the group. A true face that
comes near a group's corner but holds no facet at any corner of the group has no facet that stands for it, and then the
facets of the group keep `δ`.

| Reader | What it does with `FacetSlab` |
|---|---|
| The rim's own bound (§3.2) | takes the smaller of it and the facet's slab half-width (`BoolMesh.rimSlab`) |
| The chain gate (§5) and every other reader | does not read it, because a corner may still have slid within the plane |
| Placement, uniform scale | carried by the rule below (`FacetSlab.Carried`), dropped when the rebuild after it changes the mesh |
| Seated Revolve Union (`chargeSeat`) | adds the overhang to both values (`Payload.MoveTruth`) |
| Moved operands, coplanar admissions, bounded replay | the result states none |

*Carrying a slab.* A move of the held corners turns the facet's plane, and a point of the true piece that lies past the
facet's edge then leaves the plane by more than any corner moved. On a thin facet the turn is large. The record therefore
states two values: `Half`, the distance from the plane, and `Reach`, the distance from the facet, which is `B` above. A map
that stretches a length by at most `k` and rounds each corner by at most `r` gives

```text
Reach' = k·Reach + r
Half'  = k·Half + r + k·Reach·sin ψ        sin ψ ≤ (2r·(|u| + |v|) + 4r²) / |u × v|
```

with `ψ` the turn of the plane and `u`, `v` the two shortest edges of the new facet. `Half'` is never more than `Reach'` or
`δ(t)`. `|u × v|` is exact before its root, and so is the normal that `offPlane` reads, because the rounded cross product of
a thin facet can point far off. A corner that moved by no rounding adds no turn.

#### 3.2.5 How far apart the surfaces lie along a crease

An unplaced corner (§3.2.1) has no `β`, but the held and the true surface stay close together there. A **patch**
(`topo.SurfacePatch`) states that for one edge: within `Radius` of the segment the two surfaces lie within `Bound` = `E` of
each other. `meshbool.newAlongRead` finds the edges when the Boolean is built, and `AlongRead.Patches` bounds them on the
first read. The search waits until the result's surface check is made (`AlongRead.Follow`), so an attempt that ends before that
does not make it. It runs in the mesh pass where the context carries a work budget (`proofbound.WithWork`): it draws on that
budget, so to skip it could change what a later step of the same attempt answers.

**The edges.** Start at the corner and follow the creases that hang together with it by the places of §3.2.1
(`alongCreases`). The true corner lies in one of those places, so it lies within `Radius` of one of the edges found, for
`Radius` the place's own width. A place proof encloses the true crease in a tube around one segment, and that segment
is not always the held edge: where a slab bounds the crease, it is the slab's line, which may run past the edge's ends
(`slabLine`). The edge found is the segment and the radius that were proven together (`meetPlace.span`, `whole`), never
one of them with the other's partner, so the tube holds the true crease wherever the corner slides along it.

**First reading** (`segmentWithin`). It is the proof of §3.2.3 with a window around a whole segment. The two sets `X` and `Y`,
and what a move into both shows, are the same.

1. The window is every point within the edge's radius plus the room the move needs.
2. Where faces far apart along the edge spoil the answer, the edge is halved. The windows of the halves cover the window of
   the whole, so the larger of their bounds holds.
3. Each true face near the edge has one plane, and `over` and `under` are how far held facets rise above it and lie below
   it. If a point above every plane is proven outside, and one deep below each single plane inside, a point of the set is at
   most `over` above some plane, and a move of `over + under + δ` against that plane's normal leads into the set. If a point
   below every plane is proven inside, and one far above each single plane outside, a move against all the normals does. If
   neither holds, a move of `δ` against every facet normal is tried.
4. The true faces differ from the held ones by at most `δ`, and the tested points lie more than `2δ` past the planes, so the
   true solid gives the same answers.
5. A pair of planes, one of each set, needs no move if no point lies below both. That holds where both faces have one exact
   plane and face each other, and all their held facets near the edge lie on one plane exactly (`samePlaneHeld`). The held
   facets count too: held slightly apart, they leave a thin piece the true solid lacks.
6. `E` is the longest of the shortest moves over the pairs left, plus rounding.
7. Any plane serves a face, because `over` and `under` are measured from the plane taken. The closer reading below takes one
   square to the mean normal of the face's facets, which makes both small on a curved face.
8. The reading ends before any point is tested where two faces, one of each set, look so squarely at each other that no move
   leads out of both (`opposed`). Every choice of moves asks for `n·x ≥ δ₁` and `m·x ≥ δ₂` along a normal of each face, so
   `|x|·|n+m| ≥ δ₁+δ₂`, and there is no bound where that needs more than the window's room. Two faces of one exact plane
   are left to step 5.

**Second reading** (`cellBound`). It answers for mixed regions, equal cones and slivers, where the first gives no bound.

1. Each face near the edge becomes a slab, and the slabs cut the window into cells. No boundary passes outside them. One exact
   point test decides a cell; the point lies farther from every near facet than that facet's bound, so the true solid gives
   the same answer.
2. Every held facet is clipped to the window grown by the facet's own bound, and its slab is widened by how far the true piece
   can leave the clipped part. A true point in the window comes from a point of its facet no farther away than that bound, so
   no true piece is lost.
3. A cell proven to lie in both sets, held and true, is a goal. Every cell that may hold a point of what the sets share is
   moved as a whole into a goal, and `E` is the longest move. Without a goal there is no bound.
4. The held side uses the held facets, and the true side the slabs of the true faces.
5. A true face on an exact plane, cylinder or cone splits its slab in two. Write the surface as `F = 0` with a gradient of
   length 1, and let `turn` bound how far the gradient inside the window differs from its value `n` at the middle. A direction
   `u` with `|n·u| > turn` crosses the surface at most once. It must also leave the slabs concerned before the window ends. A
   window near the axis is refused, which keeps out a cone's apex and its other half. On the side of an operand the gap
   tolerance moved this step is left out, because its records describe the unmoved solid.
6. Two faces share one split only where their exact records are equal. Their true surface is then one surface, and it also lies
   in the slab the record itself gives over the window (`sheetSlab`): the height at the middle, plus or minus how far the
   surface can bend away from its plane there. The slab of the pair is what both allow, so it does not grow with how coarsely
   a mesh holds the surface. For the held side and for the goals it is widened again to take in both faces' held facets.
7. An exact test on the facets' planes decides whether a very thin cell is empty.

**Closer reading** (`coverBound`, `creaseReader.near`). Where both operands hold one curved face, the first reading charges the
coarser mesh more than once. `sharesSheet` picks such edges by comparing facet planes. They are read down to `closeBound` times
the coarsest facet bound near them, or to the coarsest one of the operands, which the result states anyway. Where the corner
that led to the edge states more than that, the first reading serves if it stays within the corner's bound. All this decides
only how much is tried: the bound is the smallest that any reading gives, and each reading holds alone. The second reading
costs the most, so an operation with more than `maxCellEdges` edges does without it here, and uses the first one only in the
first `closeParts` parts of an edge.

For a Union, `coverBound` reads the window along one direction `n`, a facet normal of operand `K`.

1. Take every line along `n` through the window, for a height `deep` above and below its middle. `lowest` is the lowest held point
   of `K` in that tube and `highest` the highest held point of either operand. Facets are clipped to the tube grown by `δ`, the
   largest bound of any facet that comes within its own bound of the tube, so every true point in the tube has its held point
   among those read.
   The read asks the facet tree for the tube alone (`slabBox`): a facet whose box, grown by its bound, lies apart from
   the tube along one of the tube's three axes has no point in it and is left out, which changes no height read. The tube is
   deep and thin, so most facets within `deep` of the edge are of that kind.
2. So above `highest + δ` the tube holds no boundary of either operand, held or true, and below `lowest − δ` none of `K`'s.
   Each of the two parts is connected. One exact point test, farther than `δ` from every facet, answers for the whole part: the
   upper one lies outside both operands, the lower one inside `K`.
3. Every line then starts inside the Union and ends outside it, held and true alike. It crosses the held boundary between
   `lowest` and `highest`, and the true one between `lowest − δ` and `highest + δ`. All of either boundary in the tube lies
   there too, because below that `K` fills the tube.
4. A point of the one boundary in the window therefore has a point of the other on its own line, at most
   `highest − lowest + δ` away.

If a point test fails or the tube is not high enough, there is no bound from this reading.

**Witness reading** (`witnessBound`). Where no reading above bounds an edge, one point still does. The edge is read in parts.

1. Take a point `q` on a held facet `t` of one operand, near the part. Let `δ(t)` be the facet's bound.
2. `q` must lie farther than `δ(t) + δ(g)` from every facet `g` of the other operand, by an exact test, and on the side of
   that operand the result keeps: inside it for an Intersect and for the cutter's facets of a Cut, outside it otherwise.
3. `q` is then a point of the held result's boundary. The true face of `t` has a point `q'` within `δ(t)` of `q`. `q'` lies
   farther than `δ(g)` from every held facet of the other operand, so the true operand answers as the held one does, and
   `q'` is a point of the true result's boundary.
4. Every point within `Radius` of the part lies within `far + Radius` of `q`, for `far` the distance from `q` to the farther
   end of the part. So `E = far + Radius + δ(t)` plus rounding holds for the part, and the largest over the parts for the
   edge.

The points tried lie on the facets near the part, along up to four ways in each facet's plane from the part's middle and its
ends, nearest first, and a point beside one already found on the wrong side waits. Each way of each facet stops after three
points on the wrong side, so that the few ways that lead to the kept side get their turn where a crease ends on the other
operand's face. A part that one operand has no facet within `Radius` and the facet's bound of needs no point: neither
boundary of that operand passes there, as in the first reading, and `E = 0` for it. Where a part finds no point, the
whole edge takes one from farther off (`farWitness`): steps 1 to 4 never use that `q` lies near, only `far`. It tries the
same points with a step eight times longer each time, and the middles of the facets, nearest first, until a search holds
both operands whole, so an edge has no bound only where none of those points is proven clear on the kept side, or the
work ends. Only the
last fallback asks for it: `witnessRooms` reads the near points alone. A patch bounded either way is marked
(`SurfacePatch.Loose`). Its bound is several facet bounds wide, so the windows a last part is still read in are no wider
than `witnessRooms` times it.

**Quick reading** (`AlongRead.Settle`). `Verify` needs three things from the edges of a Union, and none needs the `E` of
every edge. It applies to a Union of two bodies where they stand, neither of them with a patch or an unplaced corner
(`quickUnion`): the operation moved nothing, and every patch is one of its own edges.

1. *Validity* needs a crease reading of every edge that is not loose, not how small its `E` is. `hasCreaseBound` goes down the
   halves in the order of `creaseReader.part`, and takes the first answer for a part. It asks the window of four facet bounds
   first, and then the cells. `cellReading` looks for one shift, no longer than its window's room, that takes a whole convex group of
   cells into a cell both sets are proven to hold. Every cell of the group then has a shift, so the cells need no reading one by
   one. A group counts as the most cells it can have against `maxCells`. A part counts as the most parts its halves can have,
   with room for the rounding of each middle (`partsBelow`), against `maxCreaseParts`, unless the next window has no bound for it. So wherever `hasCreaseBound` answers, `creaseBound` has a
   bound too. Where it does not, `creaseBound` itself decides. The layer reading below comes before it and proves all edges
   at once or none. Its proof is its own, so it may answer for an edge that `creaseBound` has no bound for. An edge without a bound of the faces ends the reading, and the
   patches are read as before. A shared point near both boundaries proves a distance and not that the crease is there, so it
   never counts here.
2. *Area* needs the edges' `windowArea`, which no `E` enters.
3. *The box* needs no edge (`Body.unionBox`). The true box of a Union is the hull of its operands' true boxes, and each of
   those lies within its operand's stated bound of the stated box. The least of two coordinates moves no farther than the one
   that moves more, so a corner of the hull moves by at most the length of the two bounds together, or by one of them where
   that operand decides every axis alone. The distance from the held corner to the hull's corner of the stated boxes is added,
   at a right angle where it lies along axes that no operand with a bound decides.
   The published bound is that, or the held one where it is larger. A placed, scaled or seated copy has no such boxes and
   reads its patches.

Each edge is read on its own, and the answer is kept beside the check's own (`HeldCheck.SetQuick`), so no number of workers and
no earlier reader changes it. A Union with a loose edge fails the quick reading, and the check refuses over it. Only the limit
on the work of all edges together can part the two: the quick reading does less, so it may end within `maxReadWork` where the
patches do not. `Body.Bounds`, `Body.Area`, `Face.Area` and
`Verify`'s own checks use it (`Body.SurfaceBounded`, `Body.RunCheck`). Every reader of `E`, and every operation, reads the
patches and refuses over a loose one as before. `Verify` reads them too where another check leaves the body undecided, to say
whether the body only touches itself there.

**Layer reading** (`layerReading`, `settleLayers`). It answers the first need of the quick reading for a Union of two bodies
stacked on one plane, with walls that face outward near every edge. Which ways lead out of a wall does not depend on the
edge, so each facet is read once for all edges. `δ` is the coarsest facet bound of the two operands.

It holds under these conditions. Where one fails, or its own limit of `maxReadWork` is spent, every edge is read alone.

1. No operand was moved. Near the first edge a facet of each lies on one plane `P`, and the two face each other. That `P`
   holds their true faces is proven without any rounding (`BoolMesh.ExactSurfaceOf`). A tag that states no departure does
   not prove it: a wall drawn at 6 mm from a frame at 0.2 mm is held at the rounded sum. An exact cap at that sum closes the
   gap in the held Union only, and no held boundary lies near the two true faces in the middle of the cap.
2. Every vertex of the first operand lies on `P` or below it, and every vertex of the second on `P` or above it, by an exact
   test.
3. A facet is *flat* where it lies exactly on a plane parallel to `P` that its record names. On `P` it also needs the proof
   of condition 1, and elsewhere its bound is enough. Two such planes lie at least `4·reach` apart, for `reach` = 20δ plus rounding. Every other facet is a *wall*.
4. A move is `15δ` long. It leads one of 16 ways along `P`, and up or down by 0.15 of its length. For each edge, one of these
   ways leads out of every wall within the edge's radius plus `reach`, by at least 0.2 of the move, both rising and falling.

Then the held and the true boundary of the Union lie within `18δ` of one another near each edge:

1. Take a move from a point outside a held operand, or on its wall, that starts in one layer between flat planes and leads
   away from the nearest of them. It meets no flat facet, and it could enter the operand only against the way of a wall, so
   it stays outside. All ways within `arcsin 0.2` of it lead out too, so it ends at least `3δ` from every wall of that layer.
   It ends at least `2.25δ` from every flat plane, `P` too, and so from the held operand across `P`.
2. The held and the true form of an operand agree at every point farther than `δ` from its held facets. So the end of a move
   lies outside both *true* operands, although a true wall may reach up to `δ` across `P`, where no held one does.
3. *From held to true.* A held point `p` of the Union's boundary lies within `δ` of a point of one operand's true boundary,
   which is in the true Union. Off `P`, move on the side of `p`. On `P`, points outside the held Union come arbitrarily close
   to `p` on one side of `P`, so move into that side from there, or from `p` where it is on a wall. By 2 the end is outside
   the true Union, so the true boundary passes within `16δ` of `p`.
4. *From true to held.* Let `p` be a true point of the Union's boundary. If a held wall lies within `3δ` of it, a move from
   there ends outside the held Union, so the held boundary passes within `18δ`.
5. If no held wall lies that close, `p` is within `δ` of a held point `q` on a flat facet. Off `P`, or where `q` is not inside
   the held Union, `q` is on the held Union's boundary. The case left, `q` on `P` inside the held Union, cannot be. Within
   `3δ` of `p` the only held facets are flat ones on `P`, so there each held operand fills its side of `P`. Within `2δ` of `p`
   the true boundaries are those of these facets, which lie on `P` itself by condition 1. So each true operand fills or leaves each side of
   `P` whole there. At `1.5δ` from `P` it agrees with the held one by 2, so the true Union fills both sides and `p` is inside.

`reach` covers the longest of these paths: `p` may lie `2δ` outside the edge's window, the wall `3δ` farther, and the move
is `15δ`. Condition 2 is what makes a move that leaves one held operand end outside the other.

Only the existence of the bound is used, and no reading states `18δ`. The areas are those of the edges' windows, found
through the tube around each edge (`tubeArea`).

**The corner's reach** (`AlongRead.Reach`). The true corner lies within `Radius` of one of the edges that hang together with
it, so it lies no farther from the held corner than the farthest end of those edges plus their radius. The ends are those
of the proven segments, so a slab's line past a held edge's end counts in full. Where the search came
to a crease that an earlier corner found, that corner's edges count too, and so on. The search finds this when the Boolean is
built, at no cost of its own. `Payload.UnplacedReach` carries it to the vertex. A search that could not follow an edge states none.

A later Boolean keeps the reach of a mark it takes over from an operand (`BoolMesh.UnplacedReach`), where the attempt
leaves the operand in its place. A moved operand keeps the mark and states no reach, because growth moves the far end of a
crease more than the vertex. The reach bounds every point of the creases the corner slides on, not only the corner, so
whatever the operation leaves of them, and any end it gives them, lies within it. Where the vertex is also a corner of
the operation's own, the larger reach holds. A placement or a uniform scale carries the reach under its stretch and
rounding, as it carries the wide bound (`WideBound.Placed`). A rebuilt mesh marks every vertex and states none.

**Areas.** Outside the patches every corner has a proven bound, and the area bound of §4.2 covers the difference. Within a
patch a corner may slide any way along the crease. The crease stays within `w` of its held line and each rim segment within its
`RimBound` of its own, so the held and the true trim of a face part only within `Radius` of the edges found. Both results are made
of pieces of the operands there, so their areas differ by no more than the area the operands have within `Radius` of the edge
(`windowArea`). `Face.Area` and `Body.Area` add that figure for every patch of the body. A face does not say which patches are
its own, so it takes them all. Volume needs no such term: §6 composes it without a corner.

A check states the patches of the checks it stands for as well as its own. `topo.SurfaceChecks`, which every reader of patches
goes through, therefore leaves out each check that another one of the body stands for, also through others (`standsFor`), so
that each patch counts once. A Union of many bodies needs the whole chain: its last step inherits what all earlier steps
assumed, and its check stands directly for the step before it alone. The body keeps the checks left out
(`Body.UnrunChecks`): one of them may have refused before the check that stands for it has run, and
`brepmodify.knownRefusal` reads that refusal without running any.

**Work.** An edge is halved at most 14 times and read in at most 200 parts, and a second reading takes at most 20 planes and
4,000 cells. `maxAlongWork` bounds the search for the edges of one operation, the rebuilding of its operands with their patches
for the first read, and each pass that raises facet bounds or looks for near edges. `maxReadWork` bounds the reading of all
edges one read asks for. What an edge takes does not depend on the others, and a read past the total is refused as a whole, so
its answer depends on their sum and not on their order. An edge has no limit of its own: one costly edge must not refuse a
read that the total still holds. An edge read before counts
again (`AlongRead.work`). An edge without a bound is
remembered (`AlongRead.refused`), and a later read that wants it answers at once. A reader that drops all its
patches over a loose one (`topo.WithoutLoose`) has a read of some edges end at the first loose bound. A read of the whole
check never ends there, so the bounds a body states do not depend on it. Past the limit `ApplyPatches` raises every facet to the largest patch bound, and `NearEdges` names every edge it has not
reached; both hold, and neither refuses. Where even the most work that all its edges can
take stays under the limit, `NearEdges` ends each edge's search at the first near facet, and its answer is the same. A search for near facets is charged before it builds a tree, visits nodes or
reads facets, and stops at the first refusal. In a replayed corner pass the search's first charge also pays for its first 64
nodes, so small searches cost a replay what they always did. An operand's size and coarsest bound are measured once. The
search for the edges also charges its own tables before it builds them: the twin table of each operand, each stretch of
facets around a corner, each crease edge, and each step through the corners whose creases a later corner came to. The
readings charge each list of near facets every time they scan it, the planes of a second reading times the facets they are
cut by, the facets a window's area is summed over, and each candidate point of a witness reading before it is made, sorted
or compared. A side test of a live corner pass charges the operand's size once where the parity index is not built yet.
A side test of the workers that read the edges does so where an axis of the operand has no index. `ParityMesh.indexesAll`
proves from the facet count and the coordinates that all three would build. The workers then build none and ask the box tree
for the facets along a line through the point (`treeParity`), at the same charge and with the same answer, also where every
ray is ambiguous. A facet edge-on to the line is ambiguous for every point in its plane along it, near or far, so those are
listed once before the workers start (`edgeOn`). The search leaves the order of its two box trees with the operands' data, without the boxes, and the first
read makes the same trees again from it (`BoxTree.layout`, `filled`). Past any other limit there is no bound, and the body
states the size of the pair (`BindLateWide`). Each edge counts alone, so the answer depends neither on the number of workers nor on which edges a reader asks for. The build is never refused over them, and its
own budget is not charged: a replay's answer must not depend on a bound that nobody may read. Every step checks the context.
The loops over a whole operand look at it every few thousand items: the twin table, the box tree of the operand's facets,
which stops between nodes of more than 4,096 facets (`buildBoxTreeHalting`), the three axes of the parity index, which the
read fills before its workers start where `indexesAll` proves nothing, the scan of wide corner windows against the edges
(`CornerSurface.Clear`) and the matching of unplaced corners to vertices (`bindUnplaced`). One build step of the parity index and the first split of the box
tree run to their end once started.

**The first read.** The answer is a held check with a value (`topo.NewSurfaceCheck`). The body keeps the operands'
vertices, facets, bounds and surface records as the operation met them; the exact data is built again from those, always
the same. The first reader computes the patches, and others wait for it. A cancelled read is not kept. A result has one
check, which includes those of its operands, and a placed or scaled body has one that moves its source's
(`topo.MovedSurfaces`). A placement charges every moved patch twice the most it raised one vertex's bound, measured
before a rebuild renumbers the vertices, plus the lift of that rebuild's splits. A patch's end may be no vertex, so its
`Radius` also takes the larger of the two ends' own rounding in that move (`PlacedMesh.PointRound`, zero where the image
is exact). Two operands whose facet bounds are all zero are the true solids and get no check. Where a patch has no bound
the check refuses: `Verify` reports the body undecided unless the quick reading answers for every edge, and every other reading states the late wide bound
(`Body.LateWide`), which is §3.2.2's. Where every patch has a bound but one is marked loose, the check refuses too, so
`Verify` decides as it does without a bound, and the check still gives its patches (`topo.StatedPatches`). The readings
of the whole boundary below state the patches' bounds all the same (`topo.StatedSurface`, `Body.StatedWide`): they are
proven, and far below the late wide bound. A reading of one edge or face does not: a patch says how far apart the two
whole boundaries lie, not which edge or face a point belongs to, so any refusal widens it to the late bound
(`Body.SettledWide`). `ContactPair` has no undecided form, so it refuses a body with a patch that has no bound, and
answers one with loose patches, whose bounds its classifiers take in like any other (`topo.RequireHeldChecksStated`). A
reader with several checks reads every one of them under its context, past one that refuses (`topo.ReadSurface`), so
that none is left for a call without one.

**No order of calls changes an answer.** Only `Verify` runs a surface check as a condition (`topo.SettleHeldChecks`). Any other
operation uses a patch's value, or the late wide bound where there is none, and never asks whether the check has been read. The
late bound is known when the body is built, a result derived from such a body takes over one of its own (`topo.widen`), and a
patch found by a partial read is kept when the whole read refuses. A partial read (`topo.SurfacePatchesOf`) answers for the
patches it names alone, from the kept whole answer too: a refusal over loose patches reaches it only where a patch it names
is loose, or where it names a patch the check read itself while one the check took over from an operand is loose, since the
check reads its own patches with those in the facets' bounds (`HeldCheck.refusalFor`). A loose patch elsewhere says nothing
to it. So `Tessellate`, a Boolean or an edit gives the same result before and after `Mesh.Bound`, `Body.Bounds` or `Verify`.
A Boolean that keeps the places of its operands' volume errors (`locatePair`) likewise never asks whether an operand's check
has refused (`Body.Unproven` is `Verify`'s alone): it gives them up only where its own attempt read all the patches of an
operand and they refuse (`operandSurfaces.whole`).

**Later Booleans** (`readNearSurfaces`). A Boolean reads only the patches that the other operand's mesh comes within `margin`
of, for `margin` 32 times the larger of the edge's radius and the pair's coarsest facet bound, and at least `1e-6` of the largest
coordinate. They raise the bounds of the facets beside them (`ApplyPatches`). The choice reads geometry only, never whether a
patch is known, so the result is the same either way. A loose patch among those it reads raises no facet: the result's check takes the operand's
patches over as they are and refuses as the operand's does, so its readers state them. If the corner pass looks as far as an unread patch, the Boolean runs again
with that one read, and a third time with all of them. The first run makes that test as soon as its mesh
pass has read the corners and runs again from there, before it keeps, stitches or records anything. If that run refuses, the
first run goes on, so that a refusal it reaches before the test stands, and at the test it answers with the second run's
refusal. A run with a work budget keeps the test at the end alone. The result's own check proves later that the patches left out were too
small to matter, and refuses where it cannot (`operandSurfaces.leftClear`). Near a patch left out, its operand's true
boundary lies within the patch's bound of the held one, loose or not, and the other operand's within a facet's bound of that
facet or within the largest bound of that operand's patches, since any of them may lie there. With the windows the operation
read, twice, that sum must stay under `margin`. Where it does not, the patch is read against the other operand's mesh again
at that sum, with the facet bounds the operation worked on, and only a patch that then comes near refuses. A corner window
too wide to count among the windows is held that sum and 4 times its own reach away from the patch, as the operation held it
`margin` and 4 times its reach away. So an operand's
loose patch, whose bound is far above `margin`, does not refuse every later operation on the body. A Boolean that ends empty has no result to carry a check, so it reads them at once, also where the gap tolerance moved an
operand first. A loose bound holds like any other, so where the attempt left one out it runs once more with the loose
patches raised into the facets, and decides the emptiness from that. The boxes that authorise a moved operand take the
stated bound the same way (`replayBoxes`). If one of them has no bound, the emptiness is unproven and the operation refuses with `ErrUnsupported`. Only
boxes that hold both true solids and lie apart still prove an Intersect empty. The same holds for an operand whose check
does not list all its edges (`HeldCheck.Partial`), because the walk along its creases stopped: no patch can then be found near
or far. Every result and placed body made from it carries the mark on.

**Edits.** `Fillet`, `Chamfer`, the rim windows and the native rims read the patches near what they edit
(`facetedrecord.SettledNear`) and work on the raised bounds. The result keeps the source's check. A patch without a bound
leaves the edit as it is, and `Verify` reports the result undecided.

**Readers.**

| Reading | Beside a patch |
|---|---|
| `Mesh.Bound` of either tessellation, point and surface distances, section outlines, contact, motion, the gap between copies, `Verify`'s wall, pull, clearance and interference | the larger of the held bound and `E` |
| `Body.Bounds` | the held box, with a bound of at least `E`, or for a Union under the quick reading's conditions of at least the hull's |
| `Face.Area`, `Body.Area` | the held bound plus the patches' areas |
| `Vertex.Position` at an unplaced corner | the corner's reach, or the late wide bound where none is stated |
| `Edge.Curve` and `Face.Surface` of an edge or face that ends at an unplaced corner | the widest reach of its corners: a true point lies within the entity's own bound of the held one, or within the reach of that corner |
| `Edge.Length` and `Face.Centroid` there | the late wide bound: a reach says where the edge ends, not how long it is or how the centroid follows |
| `Vertex.Position`, `Edge.Curve`, `Edge.Length`, `Face.Surface`, `Face.Centroid` where a check refuses, over a loose patch too | the late wide bound |
| `Tessellate` | does not refuse over `E`, so `Mesh.Bound` may pass the tolerance asked for. A mesh under Refine's bounds leaves `E` out: with `E` present Refine proves every facet from the source solids, in both directions |

`Mesh.Bound`, `Body.Bounds` and the topology readings take no context, so a first read they start runs to its end. A call that
has a context reads the surface under it first: `Verify`, the motion and linkage checks, and, through `heldproof.ReadSurface`,
the body writer, `GCodePerimeters` and the readings of `parts`. A body in the wire format
(`agent-docs/body-wire-design.md`) is a mesh with one claimed bound and carries neither checks nor marks.

| Measured (mm) | Largest distance of a sample from the other surface, over `E` |
|---|---|
| Random box pairs (`TestR7a6a03d40b94991b`) | 0.94 |
| Random cones (`TestR445d56464b05c220`) | 0.48 |
| Random round walls (`TestR1edc9a4cc5112550`) | 0.97 |

#### 3.2.6 The late surface bound

Where the rim crosses at a small angle `θ`, its crossing line can slide `(δ_a + δ_b)/sin θ`, while the two surfaces stay
about `δ_a + δ_b` apart. `Boundary` (§3.2.3) states the slide away from the corners, and a Boolean on that rim divides it by
the next angle again. `Payload.LateBoundary` is a second bound of the same distance `S` that reads the surfaces there.

**When it is read.** `Body.Tessellate` and `Body.SectionOutline` read it for a tolerance they would refuse without it; a
section first asks its own slab. A static `ContactPair` query reads it, through `facetedrecord.SurfaceDelta`, for an answer
that is a band or undecided and has no manifold (multibody-dynamics-design.md §10.4, "Surface distance"). Every other
reader, later Booleans, `Mesh.Bound`, `Body.Bounds` and the body digest use `Boundary`. The answer is kept in the bound
itself and never in a cached mesh, so no answer depends on what was asked before. A refusal states the smaller of the two
bounds as its minimum, and a request at that minimum is answered.

**Two kinds** (`LateSurface.Capped`). A late bound is capped where no uncapped one is stated: the gap tolerance moved an
operand, the pair is flush, or the only reason to keep one is an operand's capped bound (no shallow segment of its own
gives one, and no operand has an uncapped one). `Tessellate` and `SectionOutline` read either kind. `ContactPair` reads a
capped bound only, and takes `Boundary` for every other body, so a static query never pays for an uncapped reading. An
uncapped reading ignores an operand's capped bound, so it answers as if there were none.

**Bodies `Refine` takes.** A body that still carries its occupancy record or its bevel join record keeps its refusal, and
neither `Tessellate` nor `SectionOutline` asks the late bound. `Refine` lowers the bounds the next Boolean reads (body-refine-design.md R6) and the late
bound does not, so an answer here would lead a caller that refines on a refusal to a Boolean `Verify` cannot decide.
`ContactPair` refuses nothing, so it reads the capped late bound of such a body too.

**What it says nothing of.** `S` is the distance between two whole boundaries: the nearest true point of a held point may lie
on another face. In a cross-section let the held boundary be `max(0, −e·x)` and the true one `max(0, e·(d − x))`. They lie at
most `e·d` apart, but the held flat face starts at `x = 0` and the true one at `x = d`, so its rim is `d` off. So the mesh
`Tessellate` returns states the late bound as `Bound` only. It is the restatement at `MeshBound` (§4.4), and keeps the `β` of
its vertices and the face bounds that follow from them, which cover each trimmed face both ways (§2).

**What it covers.** Call a segment shallow when its bound is more than twice `δ_a + δ_b` of its own two facets. The late
bound is the largest of these:

| Part of the result | Bound |
|---|---|
| Kept facets and vertices off the rim | their operand's largest kept `δ` and `β`, or that operand's own `S`, late or not, where less |
| Rim points of a flush pair | the bound each publishes |
| Segments that are not shallow, in-plane contact ends | their `RimBound` |
| A shallow segment | the window reading below, at least `δ_a + δ_b` and at most its `RimBound` |
| A corner | the least of the window readings of the first part of each of its segments, or §3.2.3's bound for a corner with no reading |

A point where the held and the true result differ lies within the facets' own bounds of an operand's kept surface, within
`RimBound` of a rim segment, or in the window of a corner. ∎

**Both ways.** `ContactPair` needs a second statement besides that one: every point `h` of the held boundary has a true
boundary point within `S`. `h` lies on a kept facet of one operand `A`. Off every window the facet and vertex claims of §2
give it, as for `MeshBound`. In a window, `h` lies on the boundary of the set `X ∩ Y` of §3.2.3 (the result, or for a Union
what it leaves out), and two true points lie within `S` of it:

- `x`, in both true sets. `h` is a limit of points of the held `X ∩ Y`, and the window reading moves those into the true one
  by at most `S`. Its moves are bounded both ways, held to true and back.
- `z`, on the boundary of the true `A`, and so a limit of points outside the true `X ∩ Y`. `A` states a true point within its
  facet bound of `h`, or within its own `S` where that is less, and the late bound is at least each of those.

The segment from `x` to `z` stays in the ball of radius `S` about `h`, and it meets the true boundary. ∎ Placement and the
weld keep both statements, by the stretch and the move they add.

**Flush pairs.** An in-plane contact places points whose bounds no reading of the rim replaces. The late bound counts every
rim point of such a pair at the bound it publishes. Elsewhere the formula is the one `Boundary` uses beside a flush contact:
an operand's own surface bound stands for its vertex bounds off the rim.

**Moved operands.** The facet bounds of a copy the gap tolerance moved contain the whole move, so a window reading bounds
the distance to the unmoved solid and to the moved one. The readings that use exact surfaces leave a moved operand out
(`hollowPlane`, `cellBound`), because those surfaces are the moved solid's. `noFilm` compares such surfaces too, so a late
reading of a moved operand does not take any pair of faces for one film.

**The window reading** (`partBound`). The window holds every point within `RimBound` of the segment, or for a corner within
the reach §3.2.3 reads around it; a segment that starts at the corner has that ball in its window. The two crease readings
of §3.2.5 (`segmentBound`, `cellBound`) answer in it. Where they give more than twice `δ_a + δ_b`, the segment is halved, at
most three times, and the larger answer of the two halves counts if it is less.

**Faces with a gap between them** (`disjointBelow`). At a thin tip the two sets have faces that nearly face each other, and
no short move leads out of both. No move is needed where no point of the window lies below both planes. Let `n`, `m` be the
normals, `h`, `k` the planes' heights over the segment's middle, `R` the window's half-size, and `o_n`, `o_m` the most a
held point of each set lies above its plane. A held or true point `x` of both sets has `n·x ≤ h + o_n + δ` and
`m·x ≤ k + o_m + ε`, so `(n+m)·x ≤ h + k + o_n + o_m + δ + ε`. In the window `(n+m)·x ≥ −|n+m|·R`. If the sum is less than
`−|n+m|·R`, no such point exists. ∎ For a set read as what all its planes hold, `o` is `overAll`. The choice of a move against
every normal of any other set names no plane, so it never uses this step. Only the late reading takes it.

| Step | `LateBoundary` |
|---|---|
| Weld | raised as `Boundary` is |
| Placement | stretched whole, plus the rounding; dropped where the rebuild after it changes the mesh |
| Next Boolean | states the operand's `S` in that result's own late bound, even where the rim is exact; capped over capped operands, and an uncapped result ignores a capped operand's |
| Uniform scale, seated Revolve Union, edits on raised bounds (§3.2.5), bounded replay, zone charges | none |

The bound keeps the operands' held meshes, as a §3.2.5 check does, and builds the exact data again when read. A read past
`maxReadWork` states no bound, and the refusal stands on `Boundary`.

**The capped reading** (`lateRim.readNear`, `rim_near.go`). One pass over each operand's facets keeps those whose grown box
meets a window around a shallow segment, or around a corner that needs a reading. No exact table, edge table or tree of
the whole operand is built, and with no such segment or corner no window is read. A search inside a window reads the
list: a facet whose grown box meets the search box meets the window too, so none is left out. Any other search reads every
facet. Hits are sorted by number, so a window's size changes no answer. The work is counted, and past `maxNearWork`
(2^21) there is no bound. The sign
of each operand's volume (below) reads every facet, so their count is charged first, and both sums stop with the context. A bound keeps its own count and a parent adds it, so the answer depends neither on the machine
nor on which body was asked first. A body whose two operands both carry capped bounds, level after level, can take one cap
per level.

**The side test** (`containsNear`). The held boundary is closed, does not cross itself and faces outward. Let `w(x)` be 1
inside the held solid and 0 outside, and take the segment from `p` to a point `q` near it. `OrientSign` is exact. A facet
whose plane has `p` and `q` strictly on one side is missed, and so is one for which two of the three edge signs of the line
differ strictly. Any other zero sign gives this `q` up. What is left crosses the facet strictly inside, between `p` and
`q`. With `out` the crossings along the normals less those against them, `out = w(p) − w(q)`, so `out = 1` gives
`w(p) = 1` and `out = −1` gives `w(p) = 0`. At `out = 0` another `q` is tried, up to `maxAnchors`, and then `p` stays
unknown, which the reading takes as not proven. How `q` is chosen uses floats and proves nothing. ∎

**What the side test assumes, and where it comes from.** Each operand mesh is closed, does not cross itself and faces
outward. Closure and each shell's orientation are audited when a faceted body is built. That a mesh does not cross itself
is a held check, which results inherit. `ContactPair` refuses until every such check has passed
(`topo.RequireHeldChecksStated`), and `Tessellate` states its bound subject to those checks, as it states `Boundary`. Prism,
cup, brep, draft, slanted prism and patch meshes with one shell face outward by construction, and no check proves it
(`topobuild.RequireShellWinding` audits two shells or more). An inward operand would swap inside and outside and could give
a bound that is too small, and the stitch and result audit do not always refuse it. A mesh Boolean refuses such an
operand (evaluator-design.md §9), and a static contact query prepares none. So both late readings, capped or not,
state no bound unless both operands have positive signed volume (`tessellation.OrientationSign`). That reads the total sign
only: one inward shell of a multi-shell operand is left to `RequireShellWinding`.

A result with a loft among its operands (`topo.Mesh.LoftProof`, carried in the payload) states from
`Body.Tessellate`, at every tolerance it accepts, the smallest of the held mesh's bound, its boundary bound and its
eligible late reading. A loft's flat wall cells give such a result vertex and boundary bounds that fit tolerances which
would otherwise be refused and answered from the late reading.

### 3.3 A new vertex on an operand facet that is not a rim point

The conforming pass and the artificial split line of `CutTriangle` create
vertices on a facet's own edges that no contact segment ends at. Such a vertex
lies on the held facet, so by §2's facet claim it takes that facet's bound:
`β_pre(x) = δ(t)`, with `t` the operand facet for a cutter point and the kept
facet being split for a conforming insertion. A point two facets place takes
the larger of the two.

### 3.4 The weld, per vertex

`StitchFacetsContext` already measures every stitched vertex's per-coordinate
rounding gap before taking the maximum as `round`. The per-vertex figure is
kept: `weld(v) = Radius3D(ProvenUpRound(gap_v))`, zero exactly for every
operand vertex (§3.1), and

```text
β_result(v) = upRound( β_pre(v) + weld(v) )
```

A face of the result whose held facets are exactly coplanar, hole-free, with
every vertex claim zero and float corners is re-triangulated on its corners
before the weld, so it holds no vertex the cutter placed and its vertices
weld at zero (`agent-docs/coplanar-contact-design.md` §7).

A Boolean of two operands (`StitchOptions.WeldUnwritable`) also tries one more weld first: the corners of each side
that the rounding's own welds leave apart become one, where the side is no longer than 1e-10 mm and no longer than 64
float steps of the mesh's largest coordinate. A STEP reader reads no face on such a side (chords of two equal round
corners cross at points that near). A longer side is geometry the caller modelled, such as a step of 2^-40 mm between
two faces, and stays. The moved corner's `weld(v)` measures the move.
Where that weld opens the boundary, pinches it, removes a component, drops an uncovered facet or folds the mesh, the
rounding runs as it does without it.

`StitchedMesh.RoundingVolumeBound` charges occupied-volume error. Its global
bound is `SweptVolumeAllow(round, preArea)`. After positive-reach repair it
also sums each pre-round triangle's swept-volume bound using the largest
rounding distance of that triangle's corners, and takes the smaller proven
bound. Collapsed triangles remain in that sum. The bound is owned by
`proofbound.PerturbedAreaAndRoundingVolumeContext`; inherited vertex bounds
do not enter this rounding charge.

### 3.5 Why the result's facets satisfy §2's claim

A result facet `f` is a sub-triangle of exactly one operand facet `t_A`
(subdivision never merges). Its corners are operand vertices of `t_A` (§3.1),
rim vertices (§3.2) or edge vertices (§3.3), and by §2's affine argument every
point of `f` is within `δ(f) = max corner β_result` of the affine triangle on
its corners' true points. For a planar true face that triangle is `f`'s true
piece. The true piece's boundary along the cut is the true rim, and every
point of it is within `β(r)` of the held rim by §3.2, so the correspondence
is two-sided at the cut as well as in the interior. For a curved operand face
`δ(f) ≥ faceBound(face(t_A))` holds by §2.1's reading, which is the two-sided
statement tessellation §11 already makes for the whole face; this design
localises WHICH facets also carry a rim amplification, never what one facet's
displacement means. The volume composition is unchanged, since the rim never
enters `volSymDiff` (tessellation §11 step 6); the hidden-tangency pre-pass
of the NEXT boolean reads each face's `sourceBound` as the maximum `δ(t)` over
that face's facets, which is at most the global `Delta`, so every
admission it makes is one the global figure would also have made, and every
refusal it drops is one a tighter proven bound makes unnecessary. The gate
stays reject-only: it compares a proven bound against a proven depth and
never reads the geometry to admit.

### 3.6 Shallow crossings

A rim vertex's bound divides the pair's summed facet bounds by `sin θ`, so two facets that cross at a shallow
angle give a large bound however small their own bounds are. A spiral bevel member whose rim pairs cross at
a very small `sin θ` therefore carries a large rim bound, and `VerifyAll` at a tolerance below it refuses with
"requested tolerance ... is below the faceted body's minimum mesh bound".

These pairs have nearly equal outward normals, so for Union and Intersect the result's corner at the rim is
nearly flat, and the nearest point of the true boundary is much closer than `(δ_A + δ_B)/sin θ`. A flat-corner
rule of the form `min((δ_A + δ_B)/sin θ, √2 · max(δ_A, δ_B))` for `n_A · n_B ≥ 0` (`-n_B` for Cut) is NOT part of
this design. It rests on a band premise: that the true solid lies inside every point farther than `δ` on a
facet's inner side and outside every point farther than `δ` on its outer side, within a ball of radius
`√2 · max(δ_A, δ_B)` about the rim vertex. Boundary closeness does not establish it:

- Two thin plates thinner than `δ`, nearly parallel and co-oriented, are boundary-close to their meshes, yet
  their true Intersect is empty near the rim and the nearest true boundary lies about `2δ/θ` away.
- Another facet of the same operand inside the ball breaks the premise for the points past it.
- The flat-corner bound is a distance to the result's boundary. It is not a distance to the true crossing of the
  two true faces, so §2's definition of `v*` for a rim vertex and §3.5's per-corner affine argument would change
  with it.

A sound version needs a one-sided-band flag published by every producer (including the chorded loft and revolve
payloads, which have no vertex record), an exact rational clearance check of every other facet of the operand
against the ball, and a redefined meaning of the bound with every consumer updated. Until then the rule above
stays as §3.2 states it.

**Known gap: a cut that only grazes a curved face can leave a rim figure too small.** Two cases are known:

- `FacetedCurve.Bound`, from the true curve to the held chain: in one grazing cut of a unit cylinder held as 16
  facets, by the plane `y = 1 − z/1000`, the bound is about `0.197 mm` while the true rim point `(0, 1, 0)` lies
  more than `4.815 mm` from the chain.
- `Edge.Length` and its bound: a kept straight edge does not cover a part removed between a round cutter's flat
  facets and its true surface. In one such cut the true cutter splits the edge into two pieces of about
  `5.87357 mm` in total, while `Length` reads `6 mm` with a bound below `3e-15 mm`.

### 3.7 Keeping a rim's bound beside the rim

A kept piece of an operand facet has a rim corner `u` whose bound is far above the facet's own `δ(t)` and, as its
other corners, operand corners or points `δ(t)` covers. The piece's facet bound is the largest corner bound, so the
rim's bound stands for the whole piece. A facet that runs the height of a tube wall carries it along the whole
height, and the next boolean that crosses the piece, however far from the rim, reads it and amplifies it again.

`RimBound` reads the facet's slab (faceted-source-retention §11), so on a retained `Plane` or `Cylinder` the later
boolean reads how far the true face lies from the piece's plane, which the rim's corner bound does not raise, and a
chain of rims on one such wall does not compound. On any other curved face the slab is the facet bound.

`meshbool.SplitSpread` splits such a piece. On each edge from a rim corner `u` to another corner `v` it places a
candidate point `x` at `1/2^j` of the edge from `u`, with the largest `j` that keeps `x` at least `4 β(u)` from `u`
and deeper than a multiple of the clearance below from the other operand's held boundary. The piece becomes a rim
piece, which keeps `β(u)`, and far pieces: those with no rim corner. The corners of a far piece are operand corners
and split points. A split point takes `β(x) = δ(t)` (§3.3), because it lies on the held facet `t`.

The claim is over the far piece, not over its split points. A far piece's facet bound is `δ(t)`, the largest corner
bound, and the next boolean reads it for every point of the piece. The distance from a point of the piece to a convex
other operand is not concave along a segment, so it can dip below the clearance between two points that both clear it,
and a proof at the split points leaves the points between them unproven.

A far piece `T` carries `δ(t)` when every point `q` of it is farther than `δ(t) + δ_o` from the held boundary of the
other operand, `δ_o` the largest bound that operand holds. The true piece of `t` within `δ(t)` of `q` is a point `p*`
of the true surface, and it is part of the result's boundary only if the other operand's true boundary does not trim
it. The held and the true boundary of the other operand differ by at most `δ_o`, and the segment `q p*` is at most
`δ(t)` long. So when every point of `T` is farther than `δ(t) + δ_o` from the held other boundary, the segment meets
neither boundary, and `p*` is on the same side of the true other boundary as `q`.

`SplitSpread` proves that for the whole closed triangle `T`. `farPiecesClear` takes each facet of the other operand
whose box comes within the clearance of `T`'s box, grown by the corners' rounding. It proves the distance from `T` to
that facet above `δ(t) + δ_o`, first by a float separating axis with its rounding charged (`triGapAbove`), then by
`DisjointTriDistanceAbove`, the exact rational distance. A facet neither proof clears, whether it crosses `T`,
touches it or stands too near, refuses the split. A candidate split is emitted only when every far piece it makes is
proven. Otherwise the next candidate is tried: the clearance margin takes the values 1, 8, 64 and 512
(`spreadMargins`), so there are at most four candidates. A piece with no passing candidate stays whole. The test is
reject-only: a float distance at or below the clearance refuses without the exact proof, and only an axis gap or the
exact distance admits. On a facet an axis separates, only the float distance's six corner-to-plane feet can read that
low, so only those are read.

Which pieces never pass:

- A far piece with a corner on the other operand's boundary, such as a chain corner that holds a low bound, never
  passes: its distance to the other operand is 0 there. The piece stays whole and keeps the rim's bound.
- A far piece that reaches within the clearance of the rim `u` or of the chain beside it never passes. A flat triangle
  whose rim corner lies almost on the opposite edge makes such a piece however far the split points stand, and it
  stays whole.

Further conditions:

- The pieces keep the orientation, the source face and the operand facet's bound. They only add vertices, and a
  rim corner, an operand corner and every other bound of the piece are unchanged. The stitch's conforming pass
  inserts a split point into the facet across a shared edge, and that facet keeps its own bound. A neighbour that
  is not split at that point takes the point with the neighbour's own facet bound, which is at least `β(u)`, so
  the insertion undoes the split for the far pieces that use that point and never lowers a bound.
- A piece on a planar face is never split. A split point lies on no boundary loop of its face, and
  `internal/retainedblend` re-triangulates a face from its boundary loops and refuses a vertex off them
  (`a face holds a vertex off its boundary`).
- Only a document that sets `decad.WithRimSplit` is split, and a two-body `Union` that §5's gate refuses, which
  rebuilds its recorded `Union` history with splitting on (`agent-docs/prism-boolean-design.md` Part R, "Rim-split
  rebuild"). A vertex that no boundary loop of a curved face reaches
  is refused by the retained-blend reading too (`a face holds a vertex off its boundary`, or `the blend consumes the
  wall`), so a document that edge-finishes its mesh results keeps the faces that expect it. Only a rim corner
  above the pair's chord tolerance is split. `Fillet` and `Chamfer` may refuse a split face. A blend that succeeds
  reads the far pieces' facet bounds, which the proof above covers, and its result bound is lower for it.
  `WithRimSplit` adds no refusal for bounds, because no bound a blend reads is unproven. The refusals that remain come
  from the split vertex lying off the face's boundary loops.
- A bounded replay applies the same pass. It charges the scan of the other operand's facets, a flat 64 work
  (`spreadExactWork`) per exact distance proof, and the records of each split. It reserves the output slice's storage
  before it allocates it or grows it, and every append to that slice goes through the reservation. The exact-arithmetic
  temporaries (`proof.Xlerp`, `PointRoundBound`, the rationals inside `DisjointTriDistanceAbove`) reserve no bytes;
  they are bounded by a constant multiple of the corner sizes, and their cost is the flat 64 work.
- The rim-split choice lives on the evaluation context, not in the recorded body. A replay of a recorded boolean must
  run under the same option, or it builds a different mesh.

### 3.8 The planar record of a result

A corner where a planar face meets a curved one holds the curved face's chord error in its `β`, though the planar
face's own true corner lies in its plane much closer. §2.1's planar record states that smaller figure on a fresh mesh,
and a mesh Boolean carries it to its result (`topo.FlatRecord`, set by `booleaneval.flatResult`).

**Per kept corner.** A piece of facet `t` on a planar face `f` records at each of its corners
`max(Own[t], rim bound, coplanar bound, band reach)`: every charge §3.2, §3.3 and the coplanar pass put on that corner,
with `Own[t]` in place of the operand vertex's `β`. An uncut facet takes the rim bound of its own
corners too, as where the other operand crosses one of its edges and cuts no facet. `meshbool.FlatBounds` keeps the
largest figure per source group and rounded corner. A corner whose figure
is not below its `β` is not recorded, except on a piece a band charges. Neither is a corner that is no operand corner, no
end of a contact and no coplanar point: a line that opens a hole loop adds it, and it may lie inside a rim chord, whose
bound only the stitch gives it. Each figure bounds how far the corner lies from
the one true corner of the face there, whichever facet of the face stated it.

**Per result facet.** `Own` is the largest recorded figure of its corners plus the stitch's `Move`, and never more than
the facet's `δ`. A corner with no record takes its `β`. That is sound because `β(v)` bounds the true corner of every
face at `v`. So does a held corner that stands for several exact ones, for one the weld or the retry moved off its own
rounding, or for the middle of a collapsed facet's split (`StitchedMesh.Merged`): their figures lack a charge their `β`
has. A corner that a conforming split put on a facet's edge takes that facet's bound into its figure on the facet's face
(`StitchedMesh.Inserted`), also where its `β` is larger already. Its figures on other faces do not change. The chords
and reach of a group are its operand face's, unchanged: a Boolean keeps a subset of the face, so every trim arc of the
result that came from the operand lies by one of them. When a Union merges flush faces into one group
(union-face-merge-design.md), the new group takes the chords of all its members and their largest reach
(`FlatRecord.Regroup`). A group with a figure and no reach drops the record. An arc the Boolean itself made is a rim.
Its bound is in the figures or the `β` of the corners on it, and `Own` states no more there than `δ` does.

**When it is stated.** The result of a plain attempt only: no replay, no shift, no moved operand or gap, and no zone
charge, which raises bounds after the pieces are kept. A result with no gain states none. The record is read only while
its digest matches the held vertices and `β`, so a later change of either drops it.

**Placement.** A float placement moves the chords, multiplies `Own` and the reach by its stretch, and adds the
rounding of the facet's corners and of the chord ends. An exact rotation, a replay and a rebuilt mesh drop the record.

**Reading.** `facetedrecord.Restate` states it on the mesh by face (`Mesh.SetFlatRecord`), and `Mesh.Planar` returns it.
A held mesh states its own `β`, so `planarVertexBounds` does not run on it; only the per-facet bound of a facet clear of
its face's chords falls to `Own`. The slab stays the one the facet's `δ` gives. That `δ` covers a curved trim already,
so a contact beside one reads this slab, and not the whole face's bound as on a fresh mesh (`BoolMesh.HeldRecord`,
`agent-docs/faceted-source-retention-design.md` §11). So a record makes no rim wider. A surface patch that raises a
facet's bound raises `Own` with it (`BoolMesh.RaiseFacets`). The area reading of a Boolean (`booleaneval.areaOperand`)
does not use the record of a held mesh, and takes its facets' bounds from the `β` of their corners (`wholeBounds`): the
record would charge each small facet its own `Own`, which can add up to more than the mesh's one area slack. A gap
retry's shifted copy drops the record (`boolshift.carryPlanar`), as the copy reads its vertices' `β` as a held mesh
does.

## 4. Consumers

### 4.1 The faceted payload record

`facetedPayload` carries `VertexBound []float64`, one entry per held vertex. `MeshBound` is the maximum `δ(t)`
over the held facets, so every reader that wants one body-wide figure gets one never looser than the global
composition's: `Verify`'s planar faceted contact kernel
(`internal/planarpose/pose.go`, through `planarband.FacetedSolid`; `internal/contactfaceted/floor.go`), the
mass-property reader (`internal/massdispatch/dispatch.go`, which reads `pp.MeshBound`), and the
translation-only zero-bound fast path (`internal/planarsnapshot/faceted.go`'s `translationOnly`), whose
condition is "every `VertexBound` entry is zero". A nil `VertexBound`
on a payload is an invariant failure, never a fallback: the composing boolean
always writes it.

### 4.2 Body readings

| Reading | Global reading of §1 | Per-vertex reading |
|---|---|---|
| `Vertex.Bound` | `MeshBound` | `β(v)` |
| `Faceted.Bound` (a face) | `MeshBound` | `max δ(t)` over the face's facets |
| `FacetedCurve.Bound`, `Edge.Length` bound | `MeshBound`; `ChainLengthBound(n, MeshBound, len)` | `max β` over the chain's vertices; `ChainLengthBound(n, that max, len)` |
| face area bound | `MeshBound × perimeterUpper + AreaSlack + SumSlop + Σ_t FacetAreaTermSlop(t)` | `min(δ_f × perimeterUpper, Σ_t PerturbedTriangleAreaAllow(t, δ(t)), C_f, W_f, B_f) + AreaSlack + SumSlop + Σ_t FacetAreaTermSlop(t)`, with `δ_f` the face's own `Faceted.Bound`, `C_f`, `W_f` and `B_f` the readings "By its corners", "By its wall" and "By its border" below, and the sum the `stitchPayload` row's term over the face's facets, through `AbsSumUpper` |
| body area bound | the same with the summed face perimeters | the sum of every face's geometric term, plus `AreaSlack + SumSlop + Σ_t FacetAreaTermSlop(t)` over every facet |
| `Volume` | `symA + symB + SweptVolumeAllow(round, preArea)` | `symA + symB + StitchedMesh.RoundingVolumeBound()` (§3.4) |
| `Centroid` | from `VolSymDiff` and `reach` | unchanged; `reach` is below |
| `Box.Bound` | `Radius3D(MeshBound)` | `BoxRadius(e)`, the length of the three per-axis errors, each the larger over that axis's two extremes of `max(max_v (v.x + B(v)) − m, m − max_v (v.x − β(v)))` for a held maximum `m` (the minimum mirrored), where `B(v)` is the largest `δ(t)` over the facets touching `v`, formed exactly and rounded up |

`reach` is `DPair` unless the payload carries an `Enclosure`: a box proven to contain the true result without reading
the held mesh. It is then the farthest any point of that box or of the held box can be from the held centroid `c`: `√3`
times the largest per-axis distance, plus the rounding error of `c`. The held first moment about `c` is zero, so the true
centroid is off by at most `VolSymDiff × reach / trueVolume`. The held box and its `Box.Bound` are not an enclosure: a
true lump the held mesh lost lies outside them. Only an unshifted `Intersect` sets one, from each operand that is a prism
or an exact faceted body (`internal/booloperand/chord.go`'s `IntersectionEnclosure`); every other build uses `DPair`.

The area terms are proven upper bounds on the same displacement, so the
smallest is one too: the perimeter term is at most the global one because
`δ_f ≤ MeshBound` (§4.1), the facet sum is tighter on a face of few facets
whose rims carry a large bound, and `C_f`, `W_f` and `B_f` are tighter where
one corner of a long border is loose.

**By its corners** (`facetedrecord.cornerTerms`). `C_f` bounds how far the area of the held facets lies from that of
the same facets on the true corners. It needs no known surface and holds for every face, but a face whose `W_f` or
`B_f` is under `coarseArea` skips it. Corner `v` moves by `a_v`, with `|a_v| ≤ β(v)`. A held facet `t` has the area
`A`, the unit normal `n_t`, and the edge `e` across from its corner `v`.

1. The vector area of `t` changes by `D = Σ_v ½ e × a_v + Σ ½ a_p × a_q`, the second sum over the edges from `p` to `q`.
2. The area of the moved facet is `|A·n_t + D|`. It exceeds `A + n_t·D` by some `R ≥ 0`. With `d = |D|` and `x = n_t·D`,
   `R = √(A² + 2Ax + d²) − A − x`. Over `−d ≤ x ≤ d` it is largest at `x = −d²/(2A)`, where it is `d²/(2A)`. For
   `d > 2A` that `x` is out of range and `R` is largest at `x = −d`, where it is `2(d − A)`. Both grow with `d` and shrink
   with `A`, so an upper bound of `d` and a lower one of `A` are safe.
3. Over the facets of the face around `v`, the first sum of `n_t·D` adds up to `a_v·G_v`, with `G_v = Σ_t ½ n_t × e`. It is
   at most `β(v)·|G_v|`. `G_v` is zero inside a flat face, and small inside a smooth one.
4. An edge inside the face lies in two facets, which wind it opposite ways, so its part of the second sum is
   `½ (a_p × a_q)·(n_t − n_s)`. At the border it is at most `½ β(p)β(q)`.

`C_f` is the sum of the charges of steps 2 to 4 over the facets, corners and edges of the face, inner corners included. A
facet too thin for its float normal to be trusted counts `|D|` in place of all of them.

**By its wall** (`facetedrecord.wallTerms`). A thin facet on a curved wall really gains area when its corners leave its
plane, so `C_f` is wide there though the wall itself gains none. `W_f` compares the held facets with the true patch on its
cylinder. It is read for a retained `Cylinder` group whose `TrueWall` or `AreaWall` states its tag `S` of radius `r`
(`agent-docs/faceted-source-retention-design.md` §3.8), and that states no displacement, extent or denoted patch. The true
patch then lies within `Δ` of `S`, with a normal within `NormalBound` of that of `S`. Let `π` project away from the axis onto
`S`. At a point with the distance `ρ` from the axis and the part `x` square to it, `π` changes the area of a surface with the
unit normal `n` by the factor `(r/ρ²)·(n·x)`. It is negative where the surface looks the other way.

1. On a held facet `n·x` is linear, so it lies between its values at the corners. `ρ²` is at most its largest value at a
   corner, and at least its smallest there less a third of the largest squared edge length square to the axis. The gap
   between the facet's area and its projected area follows from both ranges. It holds the chord deficit of the facet.
2. On the true patch the factor lies within `κ = Δ/(r − Δ) + NormalBound²` of 1.
3. The projected facets and the projected true patch are two regions of `S`, counted with their sign. On a cylinder without
   ends, two such regions with the same border are the same. So their areas differ by at most what the border sweeps from
   the one to the other. A vertex inside the face plays no part.
4. `π` keeps every place along the axis. Around it, a step of length `s` at a distance of at least `c` from the axis
   moves the projection by at most `s·r/c`. So `L`, the end radii `ρ_p` and `ρ_q`, and `m = max(ρ_p, ρ_q)` of a border
   edge turn into `L̂`, `ρ̂` and `m̂` on `S` by the factor `max(1, r/c)`. Unroll `S`. The projected edge leaves the
   straight line between its ends by at most `b = r·(ℓ/c)²/4`, with `ℓ` its length square to the axis, and sweeps at
   most `b` times its rise along the axis. Moving the straight line's ends sweeps `½(ρ̂_p(L̂ + ρ̂_p) + ρ̂_q(L̂ +
   ρ̂_q))`. The true rim lies within `m` of the held edge (`agent-docs/flush-contact-design.md` §4.3), so within `w =
   m̂ + b'` of the straight line, and the moved line lies within `m̂` of it. One strip around the straight line holds
   both, so between them lies at most its area `2w(L̂ + 2w)`. `b' ≤ b` is `b` times the slope of the line: the bend
   runs around the axis, so a level edge, as at a square rim, stays on its line.
5. An end stands for a true point within `ρ = β` inside one rim (§2, End correspondence). At a corner of the face
   two rims meet, and the true corner can slide along both. The wall is read only where a mesh Boolean settled each
   such corner (§3.2.1), because `β` then covers the slide. No wall is read whose border holds an unplaced vertex or
   runs through a vertex twice (`wallEnds`, `wallRims`). Such a wall keeps the other terms.

   `Payload.RimsSettled` says of a whole held mesh that its corners are settled. It needs a live Boolean that left no
   corner unproven, with each operand analytic or settled itself. It also needs that no coplanar contact was accepted
   and that no corner kept the bound of a native rim record or lies on an accepted graze (`BoolMesh.SkippedCorner`),
   because those bounds need not cover a slide. Between two exact operands that nothing shifted, the held solid is the
   true one, and the statement holds without these conditions. An operand the gap tolerance shifted keeps the
   statement: its corners are decided against the solid the result states, and the shift is charged on top (§3.2.1, A
   moved operand). A placement or scale that keeps the mesh keeps the statement, and any other change of it drops the
   statement.

`W_f` is the sum of steps 1, 2 and 4, with `ρ = β` of step 5. Each square root, length and product is
rounded to the safe side.

**By its border** (`facetedrecord.planeTerms`). `B_f` is read for a flat face whose true plane `P` is known. A
mesh assembled under a bounded shared budget or by a replay reads none of `C_f`, `W_f` and `B_f`, and neither does one
whose `AreaSlack` holds its borders. `Payload.AreaByBorder` says which bodies did, so the retained edge blend reads
the very term a body was charged (`BorderAreaTerms`, `agent-docs/modify-design.md` Part E §6.3). The build also keeps
each face's term on the payload in `Faces()` order, bound to the held mesh, its vertex bounds, `FaceOf`
and that flag (`Payload.AreaTerm`), and the blend computes one again only for
a payload that keeps none.

§2 makes each facet's true piece the triangle on its corners' true points, which lie in `P` and are shared by the facets
around a corner. So the true area is the size of the sum of the facets' signed areas on those points. In that sum the edges
inside the face cancel, and what the corners' moves within `P` change is a sum over the border. An edge of length `L` has
ends `p` and `q` with the bounds `β_p` and `β_q`.

1. Take each held corner to its foot in `P`. A facet's area changes by no more than `PerturbedTriangleAreaAllow` at the
   largest distance of its corners from `P`, which is at most `β`. Every vertex of the face counts here, also one inside it.
2. A facet whose foot is turned over enters the signed sum with the wrong sign, so it counts twice its own area. That holds
   for every facet not proven to face the same way as the face. A facet with three exact corners is its own true piece.
3. Take the feet to the true points, by `a` at `p` and `b` at `q`. The edge `e` from `p` to `q` sweeps the signed area
   `½(e × a + b × a + e × b)`, at most `½(β_p(L + β_p) + β_q(L + β_q))`.
4. Where the other face at the edge has a known plane too, `p*` and `q*` lie on the line the two planes share. Measured
   along that line, the swept area is `½(h_p·x_p + h_q·x_q)`, with `h` the distance of a foot from the line and `x` at most
   `L + β` of the same end. `h` is at most the sum of the corner's distances from both planes over the sine of the angle
   between them. A slide along the line sweeps nothing, however large `β` is.

The chord deficit of a border arc is in `AreaSlack`, as for the other terms.

The true plane is known for a retained `Plane` group with no axial departure, extent bound or denoted patch, unless its
`TruePlane` is unproven (`agent-docs/faceted-source-retention-design.md` §3.7). It is the plane the group states as exact,
or the one through three corners: those its `TruePlane` or `AreaPlane` states, or three of the face's own held corners
(`TightCorners`), whichever fixes it most closely. `meshbool.SourcePlaneOfCorners` bounds how far the true plane lies from
that one and how far it is turned. The distance holds within a reach that covers every vertex of the face, held and true.

A payload with `BordersInSlack` has no such term: the builder of the whole body proved that its `AreaSlack` contains the shift
of every face boundary (`agent-docs/loft-sections-design.md` §4.1, and `agent-docs/loft-design.md` §20.1 and §20.2 for a
point loft and its slabs).

The `min` covers only the area moved when the face boundary shifts. The chord
deficit of a curved face is charged separately through `AreaSlack` (`W_f` holds it too), so a tall
cylinder wall is bounded by the whole sum, not by `δ_f × perimeterUpper` alone.

`SumSlop` bounds the float loop that sums the facet areas, and
`FacetAreaTermSlop` bounds each facet's own float area term. The second is
charged at the scale of the facet's edge products, not its area, because a
sliver facet's cross product cancels: its rounding can exceed any relative
charge on the area it cancels to.

For the box, every true boundary point lies within `δ(t)` of a point of some
held facet `t`, whose coordinate on the axis is at most its largest corner's,
so the true maximum is at most `max_v (v.x + B(v))`; and every held vertex has
a true point within `β(v)`, so the true maximum is at least
`max_v (v.x − β(v))`. A vertex inside the held box whose own reach passes the
extreme widens `e`, which the extreme vertex's own bound alone would miss.

### 4.3 Transform

`facetedPayload.Placed` adds `RigidRoundAllow(|v|_max, |translation|_max)` to
each vertex's own `β(v)`, at that vertex's own largest coordinate magnitude
rather than the body's: the rounding a rigid motion commits on one vertex depends on that vertex's inputs
alone (`internal/proofbound/bounds.go`,
`RigidRoundAllow`). A vertex whose exact image under the stored basis and
translation is itself a float (`proof.XptDenotes`) commits no rounding and adds
nothing, so a whole-number translation of whole-number coordinates leaves every
bound where it was. `MeshBound` is recomputed as the maximum `δ(t)` after the
addition. The exact-source record for a translation-only placement is kept or dropped under §4.1's zero condition.
Ordinary placement keeps a point loft's `PointSection` source record only for
an exactly identity delta; a later float composition to identity cannot
restore it. An exact rotation copy drops the record regardless of angle.

Placement carries every analytic group tag (`Plane`, `Cylinder`, `Cone`,
`Sphere`, `Torus`) to its float image under the delta
(`surfaceplace.TransformSurface`) unless the delta is exactly the identity.
The moved tag is a bounded stand-in (`agent-docs/api-design.md` §6.1). A retained
group adds the departure of `agent-docs/faceted-source-retention-design.md` §3.4 to
its `normalBound`; any other group's `normalBound` is 2, the largest distance
of two unit normals. A denoted
group proves `NormalAt` against the denoted patch's exact image and does not
read `normalBound`. A reflection flips only a `Plane` group's orientation. A
`NURBSSurface` tag is a marker with no geometry and does not move.

An exact-rotation placement (`CopyRotation`) places the held mesh by the
same float transform, but denotes an exactly orthogonal rational rotation. It
adds `|Q - D|·|v|_max + |t_Q - t_D|` to each vertex's rounding allowance in
place of the stretch factor and determinant charge, where `Q` is the exact
rotation and `D` the float one. If the held mesh folds, the retry rounds each
`Q*v + t_Q` directly. Its vertex charge bounds the distance from that rational
point to the final held corner, including any embedding repair. It drops every analytic surface tag and
`denoted` patch, because those describe the float placement.

### 4.4 Faceted restatement

`facetedrecord.Restate` publishes the payload's `VertexBound` on the mesh, `faceBound[f] = max δ(t)` over the facets `FaceOf` maps to
`f`, and `bound = MeshBound`. Below `MeshBound` it restates the same facets under the surface bound: Refine's σ(f), or
§3.2.3's `Boundary`, with no per-vertex record. Tessellation §7's refusal applies below that bound: a caller who asks for a
finer mesh than the body holds gets `ErrUnsupported`. `Body.Tessellate` then asks the late surface bound (§3.2.6) and, where
that meets the tolerance, returns the same facets with it as the mesh's `Bound` alone. The boolean's own request is separate (§5).

### 4.5 The prepared operand

`meshbool.BoolMesh` carries the operand mesh's per-vertex bounds (or §2.1's derived
reading when the mesh publishes none) and exposes `δ(t)` per facet, which is
what the contact classifier records on each `Xseg` (§3.2) and what §5's gate
reads.

## 5. The chain-depth comparison

The gate is local. A global comparison (every operand asked for a mesh at the pair's chord tolerance `tol`,
a faceted operand with `MeshBound > tol` refused in `facetedrecord.Restate` before any contact is examined)
compares the wrong number once bounds are per vertex: one coarse rim far from the new contact would refuse a
pair whose every new rim is composed from fine geometry.

**What the gate must certify.** Every rim vertex this operation creates is
composed from operand facets whose bounds are at most the pair's own chord
tolerance, so that

```text
β_pre(r) ≤ 2·tol / sin θ(t_A, t_B)
```

holds for every rim it makes: the same ceiling a rim of two freshly chorded
analytic operands has. Geometry the pair's contacts do not touch keeps the
bound it already published, which the caller could read before planning the
chain (core §8), and is never the reason for a refusal.

**The rule.** The boolean asks a RESTATING operand for its mesh at
`max(tol, heldFloor)`, where `heldFloor` is the payload's own `MeshBound`
(`facetedPayload`) or `delta` (`mitredSweepPayload`, `coilPayload`,
`twistedSweepPayload`), read by a
`booloperand.HeldFloor` reader beside `booloperand.sectionDisplacement`; a restatement
returns the same vertices at any tolerance at or above its floor, so the mesh
is the one the boolean needs and the request never refuses.

**A held primitive raises the pair's tolerance.** An operand built as one
fixed held mesh — a coil, mitred sweep, or twisted sweep with proven `delta`,
or one certified `LoftFaces` or circular-to-fitted `LoftSections` result with
proven `MeshBound` — raises the
pair's chord tolerance itself to that bound, as a displaced prism section
already raises it past twice its displacement (`meshbool.PairChordFrom`, through
`booloperand.heldPrimitiveFloor` beside `booloperand.sectionDisplacement`). Every facet such an
operand touches the partner with then holds `δ(t) ≤ heldBound ≤ tol`, so the gate
below admits it. A boolean result's `MeshBound` does not raise the pair
tolerance: it is the figure a chain grows, and the gate exists to refuse it.
Rigid placement of either loft keeps the primitive classification while
charging its new bound; scaling and a Boolean result clear it.
The analytic partner is meshed at the smaller of the pair tolerance and the
larger of its diameter-derived chord tolerance and its own floor
(`meshbool.OperandChord`). A held primitive's raised pair tolerance therefore
does not coarsen that partner. The result's rim, area and volume bounds compose
the bounds each operand publishes. After the contact classification has run
and before any facet is cut, the gate walks every operand facet the
classification reports as meeting the other operand (`ContactPoint`,
`ContactSegment`, or within the pre-pass slack) and refuses with
`ErrUnsupported`, through `meshbool.BooleanExpectedStaging`, when any such
facet of a RESTATING operand has `δ(t) > tol`, where a facet of a retained `Plane` states
the slab half-width of `agent-docs/faceted-source-retention-design.md` §11 in place of `δ(t)` — which a held primitive's
facets never do (`meshbool.RefuseCoarseHeldContact`,
called from `MeshBoolean` on the classified contacts and from the hidden-tangency
pre-pass (`meshbool.RefuseUndecidableProximity`, run by `internal/booleaneval/eval.go`) on the facets within its slack;
`meshbool.StagingError` restates it in the boolean's own terms). The message names the operand (`Cut`'s
target or tool, else first or second), the bound of the touched facet, the
pair's chord tolerance, and says that a boolean takes no tolerance. A chorded
analytic operand is not gated: its `sourceBound` may exceed `tol` by tessellation §1's Tolerance row.

**Who runs it.** An operation builds with its touched facets' own bounds and keeps the gate's refusal on the
result (`BoolMesh.LeaveChainGate`). `Verify` reports it as validity undecided (`agent-docs/evaluator-design.md` §9,
"Who runs the pre-pass"). Where this section says that a pair is refused, an operation's result fails `Verify`.

**Chain tolerance.** A document may state the coarsest facet bound a contact
may touch (`decad.WithChainTolerance`). The gate then compares a touched facet
against the larger of the pair's chord tolerance and that figure. The pair's
chord tolerance, and so the partner's mesh, is unchanged; only the refusal
moves. Every rim the contact makes still composes from the proven bounds of
the facets it touches, so a larger tolerance admits a larger bound on the
result and no unproven one.

**Rebuilding the coarse operand.** A chorded analytic operand is chorded at its own pair's tolerance, and a later
pair over smaller bodies has a smaller one, so a wall the first Boolean chorded once can fail the later gate by a
little. An operation whose result keeps that refusal builds the refused operand again, from the two bodies it came
from, chorded no coarser than 0.99 of the later pair's gate, and runs the Boolean on the rebuilt body
(`rewallRefused`). The input class is any `Cut`, `Union` or `Intersect` over an operand that is itself the faceted
result of a two-body Boolean. An operand with exact faces that a direct route built (`deferredBars`), such as a prism less a cone
across its sides, is read as its ordinary mesh, and that mesh is such a result too (`standsForExact`). Its rebuild reads the
ordinary meshes of the bodies it came from, as the mesh itself did. The second result replaces the first only when all of these hold:

- the rebuilt operand is faceted, states no warning, no larger mesh bound than the operand, and its faces carry the
  same roles;
- the second result is faceted, states no warning and no larger mesh bound than the first, and every held check it
  adds passes. The operation runs those checks itself; each keeps its answer for `Verify`.

Neither Boolean takes a coarser rung after a work ceiling, and a held floor past the 0.99 ceiling refuses the rebuild,
so the ceiling is never exceeded.

Otherwise the first result stands, so the rebuild adds no refusal, and an operation whose first result carries no
gate refusal does no extra work. The gate and its numbers are unchanged: no facet coarser than the gate is admitted.
The rebuilt operand is private. It takes the operand's producer identity, so selectors and face roles read as
before, and the document records the operation over the operands the caller gave. It rebuilds one level: a wall
chorded by an earlier Boolean than the operand's own keeps the refusal. A result that the rebuild replaces states
the finer mesh's volume, area, bounds and facet-derived topology.

**Reject-only.** The gate compares two proven numbers, a facet's published
bound and the pair's tolerance, and refuses when the first exceeds the second.
It admits nothing: a facet it passes enters the composition with its own
bound exactly as §3 states, and no measurement of the handed geometry decides
the answer. It can refuse a pair whose rims would have been fine, as a global comparison can; that is the accepted price.

**What changes for a caller.** A chain of booleans over planar-faced bodies
is refused only where a new contact lands on earlier rim geometry whose bound has outgrown the pair tolerance;
A result can carry a `Bound` above the next pair's tolerance in
untouched regions and still serve as an operand. A `Union` that the gate refuses because earlier rims spread along
long facets of a curved wall is rebuilt from its recorded `Union` history with §3.7's split on
(`agent-docs/prism-boolean-design.md` Part R, "Rim-split rebuild"), so each step's contact composes from the
face's own bound where the split proves it. Core §8's "The chain depth"
paragraph, evaluator §9's operand and rim bullets and tessellation §7/§11
state this rule.

### Cylindrical sides at an aligned pad

An unshifted Cut by a direct Loft can retry a coarse contact on a stock whose
aligned pad rim still identifies the native flange. The proof registers all facets
of one convex circular side over the heights that can reach the complete tool.
Projection in angle and height must cover the native strip once, with outward
orientation, matched endpoints and a bounded radial distance on each facet.

The complete current shell must exclude any foreign trim boundary from the open
strip. A held point whose original error ball lies strictly inside its angular and
axial limits supplies a surviving point on the same true face. The registered cap
height includes the exact displacement from its rounded held level. A radial
closing chord to the following walk contributes its full length. Other native
planes may touch an endpoint. If a plane crosses near an endpoint, the proof
can use a smaller angular interval. Each facet receiving the registered bound must
keep both its original error ball and its registered image inside the certified
angular range. At the transition, the larger of its original slab bound and
registered bound covers both assignments. The full facet bound must cover the
registered distance in either case. Exterior angular and axial intervals exclude
a continuation of the same face beyond its native end or cap.

Only the coarse-contact gate reads these local distances. Cutting and publishing
the intersection curves use the operand's original bounds.

## 6. Measured growth

The fixture used by §8's tests is a tree of mitred sweeps: a 16-gon trunk of circumradius 5 mm along a two-span
path `(0,0,0)→(0,0,30)→(3,0,60)` scaled `1, 0.9`, and fifty 16-gon branches tapering 1.5 → 1 mm along a three-span
path, each tilted 40° from the trunk axis, its root 2.6 mm from the axis, 1.1 mm higher than the previous root and
turned by the golden angle. Each union is `Union(tree, branch)`.

Under §3, a trunk facet that a new branch cuts carries its own `δ(t)`, so a rim `β` stays near the operand's own
rounding gap. A global bound grows by `1/sin θ` plus the weld per union (§1). The comparison is the pair
tolerance against the per-vertex maximum.

Interpolating the corner bounds at the cut point instead of taking their maximum (an affine bound over the facet,
with the rim denominator reduced by the two facets' bound gradients) would tighten rim bounds; it is not scheduled.

**Curved operands, estimated.** A chorded cone wall's facets carry
`δ(t) ≈ tol` (the sagitta), so a cone-to-cone union's rims carry
`≈ 2·tol/sin θ`, about `8·tol` where `sin θ ≈ 1/4` (the hand-off's crossings). Under §5's rule
the next union is refused only when its contacts touch those rims; a branch
whose root is buried in the previous segment's END region touches facets that
still carry their own `≈ tol`, so an end-to-end chain of cones continues at
every length, with each joint's rims carrying `≈ 8·tol` and nothing compounding
across joints. A chain whose every union cuts the previous rim compounds
exactly as a global bound would.

## 7. Curved operands

| Option | Gains | Costs |
|---|---|---|
| **A. Per-vertex bounds, chain-depth gate stays global** (PRs 1–3 alone) | planar chains run to fifty unions and beyond with per-vertex bounds; no contract change; `Bound`s shrink for every faceted body | a curved operand's result still carries `≈ 8·tol` as its global bound and is refused at the next union, so mtilt's request 1 stays refused |
| **B. Per-vertex bounds and the local gate of §5** (PRs 1–4) | curved chains continue wherever a new contact avoids earlier rims, with the rim ceiling `2·tol/sin θ` certified per union; planar chains are additionally protected against one coarse rim far from the contact | core §8's chain-depth paragraph, evaluator §9 and tessellation §7/§11 are rewritten; a result can publish a `Bound` above the next pair's tolerance and still be an operand, which callers judging with `WithTolerance` at `Verify` already handle |
| **C. Drop the chain-depth gate** | simplest code; nothing is ever refused before contact | the only ceiling left is the pair-diameter refusal of `RimBound`, so a chain can publish a bound of millimetres on a part of centimetres without any refusal naming it; core §8's promise that a chain is limited by a stated comparison is gone |

**Chosen: B.** The gate certifies a stated inequality, and B is the only option under which the hand-off's
curved chain continues.

## 8. Increments

All of PRs 1–4 are implemented; PR 5 is not. Files are named by role. "The mesh-boolean pipeline" is `internal/meshbool` (the contact gather, the facet
cutter and the stitch) together with `internal/booleaneval/eval_mesh.go`, which prepares each operand for it.

| PR | Lands | Files | Tests and the red leg each must show |
|---|---|---|---|
| **1** | the mesh node's `VertexBound` (`internal/topo/mesh.go`) with its setter and reader, `topobuild.SetVertexBounds` and `topobuild.VertexBounds` (`internal/topobuild/mesh.go`); the mitred sweep build keeps each vertex's own rounding gap and publishes it, with `faceBound[f]` the corner maximum over `f`'s triangles and `delta`/`bound` the overall maximum (`internal/sweepmitre/build.go`); §2.1's derived reading for a mesh with no record, as one reader the pipeline calls | mesh record, mitred build, mitred restatement | A mitred sweep with its path start at the origin and an axis-aligned first span publishes `β = 0` at every start-cap vertex and `β ≤ delta` everywhere, with equality at one vertex; red leg: publish `delta` at every vertex and the zero assertion fails. The derived reading on a revolve mesh equals the largest incident `faceBound` at a cap-wall corner; red leg: read the vertex's own face alone and the corner assertion fails |
| **2** | the composition of §3: facet bounds on the prepared operand, `Sin2`/`δ` recorded on each contact segment, corner provenance on kept facets, per-vertex weld in the stitch, `facetedPayload.VertexBound`, `MeshBound` as the facet maximum; measurements still read `MeshBound` | mesh-boolean pipeline, `boolean.go`'s composition, the payload build | Union of two crossing mitred branches (the existing `apitest` fixture): every surviving operand vertex keeps its operand `β` to the bit; every rim vertex's `β` equals `upRound((δ(t_A)+δ(t_B))/SinLowerBound(Sin2)) + weld` recomputed from the fixture's own facet pair; `MeshBound` is at most today's. Red legs: divide by the pair-wide `sinMin` and the rim equality fails at a rim whose own crossing is not the shallowest; drop the per-vertex weld and tessellation §14's "rational intersection vertices round inexactly" fixture reports a rim `β` below the measured rounding gap |
| **3** | §4's readings: `Vertex.Bound`, edge bounds, `Faceted.Bound`, area, box; `Transform` per vertex; `facetedrecord.Restate` publishes the record and per-face `faceBound`; the pre-pass reads per-face slack | `internal/booleaneval/eval_mesh.go`, `internal/facetedrecord/restate.go` | A three-union chain: an untouched trunk vertex reports the trunk's own `delta` as its `Vertex.Bound`, an untouched trunk face reports it as `Faceted.Bound`, and the box bound equals `BoxRadius(e)` recomputed from the published vertices; red leg: publish `MeshBound` to every vertex and the untouched-vertex equality fails. A fixture whose largest-`β` vertex sits inside the held box but within `β` of one face of it: the box bound covers `m − (v.x − B(v))`; red leg: drop that term and the fixture's exact source box (the exact rationals) escapes the published bound. `Transform` of a boolean result: each vertex's bound grows by `RigidRoundAllow` at its own magnitude; red leg: charge the body-wide magnitude and the near-origin vertex's bound is strictly looser than the assertion allows |
| **4** | §5: `booloperand.HeldFloor`, the per-operand request tolerance, the post-classification gate and its message; companion edits to core §8 "The chain depth", evaluator §9's rim bullet, tessellation §7 (the boolean's request) and §11 steps 7–8 and the result-payload paragraph; `meshbool.StagingError` rewritten | `boolean.go`, the mesh-boolean pipeline's contact gather, the three design docs | Twenty unions of §6's fixture succeed with every union's rim `β` at most `2·tol/sin θ` of its own pair. A fixture whose operand carries one rim with `β > tol` away from the new contact succeeds, and the same operand with the new contact placed ON that rim refuses with the new message; red leg: compare the operand's `MeshBound` and the first fixture refuses. A cone-to-cone-to-cone chain (the hand-off's request 1 shape) builds three segments; red leg: the global comparison refuses the third |
| **5** (not implemented) | the interpolated rim rule of §6 | mesh-boolean pipeline | only if a measured chain needs it |

## 9. Decisions the user may want to overturn

| Decision | Default | Alternative |
|---|---|---|
| Rim rule | corner maximum (§3.2) | interpolated corner bounds, with a gradient-corrected denominator to prove |
| Gate scope | restating operands only; chorded analytic operands keep tessellation §1's Tolerance row | gate every operand's contacted facets, which would newly refuse an analytic operand whose `deltaStore` exceeds `tol` |
| Whether the gate exists | §7's option B | option C |
| Weld and placement rounding | per vertex (§3.4, §4.3) | the global maximum at every vertex, the global composition of §1 |
| Per-facet departure term | none; a curved per-vertex record folds it into `β` (§2.1) | a `facetBound []float64` beside `vertexBound`, needed only when a curved payload wants per-vertex bounds below its sagitta |
| Box bound | the six-extreme rule of §4.2 | `Radius3D(MeshBound)`, which stays sound and is what §4.1's maximum makes available |
