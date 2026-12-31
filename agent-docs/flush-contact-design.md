# Flush Contact Design

Admit a coplanar contact between two planar faces whose outlines are held within a bound, when both true planes are
proven equal exactly and the two outlines keep the same arrangement under every move their bounds allow: current
behavior (§1), required behavior and definitions (§2), approach (§3), the rule (§4), the face merge anchor (§5), the
chain of Booleans that makes and joins a flush cap (§6), soundness (§7), refusals that stay (§8), performance (§9),
tests (§10), documentation (§11), risks (§12), open questions (§13), tasks (§14).

Companion to `agent-docs/coplanar-contact-design.md` (§3.1 admission, §3.3 in-plane edges, §3.5 bounds, §4 positive
face bounds, §6 gate obligations), `agent-docs/union-face-merge-design.md` (§2, §4.2 rule 3, §8),
`agent-docs/faceted-vertex-bounds-design.md` (§2, §2.1, §3) and `agent-docs/interference-design.md` §5.2. Adds no
public API and no option.

## Router

Navigation, not authority.

| Question | Section |
|---|---|
| Why does a flush cap with a round on it come out `Faceted` and off its plane? | §1 |
| Which coplanar pairs does this admit, exactly? | §2, §4 |
| Which held vertex stands for which true point? | §4.2 |
| What may move, and how far? Which edges are straight? | §4.3 |
| How is "same arrangement" decided? | §4.4 |
| Which flush pairs have outlines that cross on a circle, and how are they charged? | §4.4.1 |
| Which mesh-pass sites change? | §4.6 |
| What backs the gate's deferral of a flush pair? | §4.7 |
| What bound does a point on a flush pair get? | §4.8 |
| How does the merged face prove its plane? | §5 |
| Why does the Cut that makes the cap need the same rule? | §6 |
| Why can this never admit a pair whose true contact differs? | §7 |
| Where does each part live? | §14 |

## Assumptions

- "Carrier-exact facet" is coplanar-contact §16.1's notion computed for every op: `SlabBound == 0`, an unplaced
  analytic plane the facet lies in exactly (`analyticPlaneFacet`), or a record naming the face's exact plane
  (`trueFacePlane`, §17). The placed analytic reading (`placedCarriers`, §17.2) is not used (§13 Q2). A face that
  carries a `CapRecord` is read against the plane its record denotes instead of its float tag (§4.1).
- A face is **planar** when its true face is provably a plane: its surface is a `surfacegeom.Plane` or
  `topo.Face.HeldPlanar` holds (a Faceted face descending only from planar sources); it states no axial displacement
  and no extent departure (`AxialDelta`, `ExtentDelta`) unless it states `FlatPatch`; and it is no wall of a chorded
  loft (faceted-source-retention §11 "Chorded loft walls": a `Plane` through three held vertices of a curved ruled
  wall). The loft test is one shared predicate, `booleaneval.chordedLoftWall(owner, face)`, which
  `chordedLoftPlane` also calls; `booleaneval` passes the whole planar test to `meshbool.AttachFlushFaces` as a
  function, because `loftrecord` imports `meshbool`. Flush reads count a facet as carrier-exact only when its face is
  planar in this sense. A Faceted face descending from a chorded loft wall carries `chordedLoftPlane`'s `AxialDelta`,
  so the displacement rule excludes it even where `HeldPlanar` is set.
- Vertex bounds mean what faceted-vertex-bounds §2 says; §4.2 states the correspondence this design reads from them.
- Shifted, grown and fixed-tool attempts admit nothing new (coplanar-contact Assumptions).
- decad tests use neutral minimal fixtures and name no consumer model (`agent-docs/testing.md` "Test scope").

## 1. Current behavior

| Pair | Today |
|---|---|
| host box `[-10,10]×[0,16]×[-10,0]` ∪ tool drawn on `y = 0` (a strip `x ∈ [-1,1]` up to `z = 6` from feet at `z = -2`, 8-chord quarter rounds of radius 0.7 at both roots), extruded 4 toward +y | mesh path, no shift; one face on `y = 0` (union-face-merge R5) |
| the same tool with its top closed by a true arc of radius 1 about `(0, 6)` | the gate defers the coplanar pair, the mesh pass refuses it (`TouchCoplanar`: the cap reads the arc's sagitta), the retry moves the tool: `CodeGapShiftApplied`, every tool face `Faceted`, the cap 0.0019 off `y = 0` |
| that arc tool built as a chain: a longer prism cut back flush to `y = 0` by a box, minus a block whose lower face lies flush, facing down, on the foot tops; then ∪ a host made by an analytic Union of two co-directional prisms, one with a sketch fillet | the end Cut's flush pair is refused the same way and takes a gap shift, so every tongue face carries at least 2.4e-6; the Union with the host is refused and shifted |

Findings:

- **The cause is the admission, not the tessellation.** Both planes are exact. coplanar-contact §3.1 admits a coplanar
  facet pair only when both facets carry bound zero and both faces read zero. A face with a true arc anywhere on its
  outline reads the arc's sagitta, so every facet pair of it is refused, however far the arc is from the contact. The
  gap retry (gap-tolerance §5.2) then moves the operand.
- **Bounds are coarser than the outline near the contact.** On the analytic host every vertex reads the fillet's
  sagitta (no per-vertex record, faceted-vertex-bounds §2.1). On the faceted tongue the far cap's arc sagitta reaches
  the far ends of the long straight edges that run to it, and earlier Cuts leave vertices with rounding bounds near
  `1e-14` on straight edges. A per-facet or per-vertex zero test fails on every one of these faces.
- **The merge cannot fix it afterwards.** A shifted result is never merged (union-face-merge §6), and a face whose
  every vertex carries a bound has no zero-bound facet to fix its plane (§4.2 rule 3 there).

## 2. Correct behavior and definitions

**Rule.** Two planar faces of different operands form a **flush pair** when both are carrier faces in one exact plane
and their outlines keep their arrangement (§4.4). The mesh pass admits every coplanar facet pair of a flush pair as it
admits an exact pair (§4.6), which backs the gate's deferral of the face pair (§4.7), and a flush `Union` keeps every retained
tag, takes no shift, and merges the two coplanar faces (§5).

| Term | Definition |
|---|---|
| Carrier face | A face of one operand whose every facet is carrier-exact and whose every corner lies in its first facet's plane, exactly (`carrierFace`). Its true face lies in that plane. |
| One plane | The three corners of the first facet of one carrier face lie in the first facet's plane of the other (`OrientSign` zero). Facing may be equal or opposite. |
| Outline edge | A held edge of the face whose twin facet belongs to another face of the same operand. |
| Corner vertex | An outline vertex where the outline passes from the boundary with one neighbour face to the boundary with another. |
| Straight edge | An outline edge whose face and twin face are both planar and whose twin face's true plane provably differs from the face's own (§4.3): its true counterpart lies on the line where the two planes meet, so it is a straight segment. |
| Line edge | A straight edge whose true counterpart lies on the held edge's own line: both endpoints have `β == 0`, or the twin face is a carrier face in a plane other than the face's own and both endpoints lie in it exactly (the true boundary lies in both exact planes, so on their exact line). |
| Corner radius `ρ(v)` | How far the true point of outline vertex `v` may lie from `v` (§4.3): `β(v)`, or a strip bound at a corner of a faceted face. |
| Moving part | An endpoint with `ρ > 0` (it may move by `ρ`), or a non-line edge with an endpoint `ρ > 0` (its points may move by the larger endpoint radius). |
| Reach `D(F)` | The largest `ρ` over the outline vertices of `F`; the true outline lies within `D(F)` of the held one. |
| Robust crossing | Two straight edges, one of each face, that cross and keep crossing under every move of their endpoints within their bounds (§4.4). |

**Out of scope:** curved coplanar or tangent contact; faces whose true planes agree only within a bound (coplanar-contact
§18 keeps that refusal); placed analytic bodies read through `placedCarriers` (§13 Q2); a refined surface bound
(`FaceSurface`) as a source of carrier exactness.

**Success criteria.**

- **S1.** The arc-topped tool flush with the host (§1 row 2) unions with no `CodeGapShiftApplied`, no `Faceted` face,
  exactly one face on `y = 0`, and the volume of the exact solid within its bound, in five exact placements.
- **S2.** The chain of §1 row 3 builds with no `CodeGapShiftApplied` at any step and one face on the flush plane.
- **S3.** A tool whose cap lies off the host's plane by `2^-40` or `10^-3` keeps two faces; a tool whose arc crosses the
  host's outline is refused as today (retry in a default document, `BooleanUnsupportedContact` under `ExactOnly`); a
  tool placed by an inexact turn keeps today's shifted result.
- **S4.** Every Boolean that succeeds today still succeeds; an exact pair's result does not change.

**Live pass only.** Flush admission runs in the live mesh pass alone. The bounded replay evaluation
(`booleaneval.EvaluateReplay*`, with `pair_cuts.go` and the `brake_*_replay` pass behind it) has no production caller,
so the bounded pass attaches no `FlushFaces`, reads no flush pairs, and refuses a coplanar pair of inexact faces as it
does any other.

## 3. Approach

Decide flushness once per face pair, from data both prepared operands already hold, before the gate runs:

1. Read carrier faces and their planes (§4.1).
2. Read each carrier face's outline: its edges, which are straight and which are line edges, and its vertex bounds
   (§4.2, §4.3).
3. For a pair of carrier faces of the two operands in one plane, decide whether the outlines keep their arrangement
   (§4.4), lazily, memoised per face pair.
4. Admit coplanar facet pairs of flush pairs in the mesh pass (§4.6), which backs the gate's coplanar deferral (§4.7),
   and give every point the coplanar pass places on a flush pair a bound that covers both outlines (§4.8).
5. Let the face merge fix a group's plane from an exact retained plane tag as well as from a zero-bound facet (§5).

**Reject-only.** Admission rests on exact plane equality (exact signs and zeros) and on proven lower bounds of
distances and orientations that exceed proven upper bounds of displacement, as the gate's far skip does. No residual
admits anything (CLAUDE.md "A decad-side check may only FALSIFY").

**Not a `sketch` question.** The test reads decad's own held edges and their proven bounds; `sketch` has no
padded-clearance or perturbation-robust crossing query, and a scene per face pair would cost a scene build per
examined pair for no gain in exactness. The reason is coplanar-contact §3's, which computes its clips itself.

**Alternatives considered.**

- *Faces whose planes agree within a bound.* Rejected by coplanar-contact §18.2: a tolerance answer.
- *Per-facet or per-vertex zero test.* Rejected: §1's findings show the real faces carry bounds that come from parts far
  from the contact.
- *Admit only when every moving part is far from the other FACE.* Rejected: a tongue's foot lies inside the host face,
  and the end Cut's foot-top edges cross the block. Only the other face's outline can change the arrangement.
- *Forbid every crossing of a moving part (clearance only).* Rejected: the foot-top edges of §6 step 2 run from an
  exact end to an end that reads the far cap's sagitta, and they cross the block's outline. The crossing is robust by
  millimetres; §4.4 admits it with its bound.
- *Read the BRep mesh's planar record here.* Not needed: line edges cover straight rims between carrier faces (§13 Q1).
- *Prefer an unshifted result at another chord before a shifted one.* Not needed once the Cut's flush pair is admitted.

## 4. The rule

### 4.1 Carrier faces

`meshbool.FlushFaces` holds, per operand, each face's facets (by `BoolMesh.Src`), whether it is planar and a carrier
face, and its first facet. Carrier-exactness per facet comes from `carrierFacets(m, placed)`, factored out of
`SetSeats` (lines 46–63), which `SetSeats` then calls unchanged; flush reads pass `placed = nil` and also require the
facet's face to be planar (Assumptions), which keeps a chorded loft wall, a single held triangle on a curved surface,
from reading as a carrier face. A face is read lazily.

A face that carries a `CapRecord` (an analytic cap, or a Faceted group that retained one) is a carrier face only when
every facet corner also lies exactly in the plane its record denotes: `{B(O + u·U + v·V + z·N) + t}` with `B`, `t` the
record's `Xform`, every held value an exact rational, and `z` the denoted level `ZDenoted`, or the held level `Z` when
the face states a zero `AxialDelta` (`capRecordPlane`). The float `Plane` tag is a rounded re-expression of that
plane: where `O + Z·N` rounds, the tag and the held corners sit off the true cap while the face still states a zero
displacement against its record, so `analyticPlaneFacet` alone would read a cap the true face does not lie in. Such a
cap is no carrier face, and its coplanar contact keeps today's refusal and shift (§8). A face without a record keeps
the `carrierFacets` reading; `SetSeats` is unchanged.

In a Union of two faces that point the same way, a plane face with a revolve record whose meridian runs at one exact
level is also a carrier face when every facet lies exactly in the plane that record denotes (`onDenotedPlane`,
`agent-docs/coplanar-contact-design.md` §17.1). This admits a flush face on an unplaced revolve, which carries the
record but no retained tag, so `carrierFacets` does not read it. Cut, Intersect and faces that point opposite ways do
not take this reading.

### 4.2 Vertex correspondence

The rule reads one property of vertex bounds, stated here as an invariant of every producer it reads:

> **End correspondence.** Every held outline vertex `v` stands for one point `v*` of the true outline with
> `|v − v*| ≤ ρ(v)` (§4.3), and the held outline edge `(a, b)` stands for the true outline arc from `a*` to `b*`. At a corner
> vertex, `v*` is the true corner.

Why each producer keeps it:

- **Analytic payloads (prism, BRep, cup, and every chorded analytic mesh).** A vertex that ends a rim between two
  planar faces is a record vertex: a section vertex or a cap–wall corner, which the record states exactly (a sketch
  fillet's tangent point is one shared record point of the line and the arc). Its true point is that record point,
  displaced only by the coordinate store, section, axial and placement terms that its faces' bounds already charge,
  so `β(v) ≥ |v − v*|` under §2.1's reading. An interior chord sample is no end of a rim between two planar faces.
- **Faceted payloads (faceted-vertex-bounds §3).** A kept operand vertex keeps its point and bound (§3.1). A vertex
  placed on a held facet edge (§3.3), and every vertex in the middle of an outline chain along one neighbour face,
  stands for the affine point of that edge's true counterpart, within its `β`. A rim vertex at a corner is weaker:
  each of its two rim segments' true curves lies within that segment's tube width of the held segment (§3.2), and the
  vertex takes the larger width, but the true corner is where the two true curves meet, which can lie up to
  `(w₁ + w₂)/sin φ` away (`φ` the angle of the two held edges). §4.3 gives such corners that radius instead of `β`.
- **Placement and similarity** map `v*` with the body (faceted-vertex-bounds §4) and charge the rounding in `β`.

So the invariant holds with `ρ(v)` in place of `β(v)`, where §4.3 defines `ρ`. A producer that cannot state this does
not enter flush admission: its faces read as non-carrier. Every carrier face today comes from the producers above
(`carrierFacets` admits analytic planes, retained planes, and record planes). The analytic terms are the ones
tessellation-design §2's `sourceBound(face)` row charges ("every current trim/chording, coordinate-construction, and
placement displacement"), which §2.1's reading folds into `β`.

### 4.3 What may move

For a carrier face `F` in plane `P`, walk every facet of `F` and edge `k` with the operand's twin lookup
(`TwinFacet`). A missing twin is a broken mesh (`ErrBooleanFailed`). For an outline edge `(a, b)` with twin face `G`:

- it is **straight** when `F` and `G` are planar and `G`'s true plane provably differs from `P`: `G` is a carrier face
  with a corner of its first facet off `P` (exact sign), or `G`'s `Plane` surface has a unit normal farther than
  `NormalBound + TagDeparture`, padded by a relative `1e-9` and `1e-12`, from both `n` and `−n`, where `n` is `P`'s
  unit normal (a proven departure bound against a larger float distance, as the gate's far skip). A seam with a
  coplanar neighbour, or a `HeldPlanar` neighbour without such a tag, is not straight;
- it is a **line edge** when both endpoints have `β == 0`, or `G` is a carrier face, some corner of `G`'s first facet
  lies off `P`, and `a`, `b` lie in `G`'s first facet's plane (exact signs).

Each outline vertex `v` gets a radius `ρ(v)`:

- `0` when `β(v) == 0`;
- `β(v)` when the operand's vertex bounds are §2.1's reading (no per-vertex record: an analytic payload), or when both
  outline edges at `v` border the same neighbour face (a vertex in the middle of a chain);
- otherwise (a corner of a faceted face) `ρ(v) = √3·(w₁ + w₂)/sin φ_lo`, where `w_i` is `0` for a line edge and the
  larger endpoint `β` of edge `i` otherwise, and `sin φ_lo` is the projected exact cross product of the two edges'
  directions over their rounded-up projected lengths, rounded down; two line edges on different lines give `0`; a
  zero or non-finite `sin φ_lo` gives `+Inf`, which refuses every pair the face is in;
- at such a corner, the smaller of that and the **seam radius** when the two neighbour faces `G₁`, `G₂` that meet `F`
  at `v` give one (`seamRadius`). The seam is every held facet edge with a facet of `G₁` on one side and one of `G₂`
  on the other; `w` is the largest `β` of its vertices. When `v` is a seam vertex and every other seam vertex lies
  farther than `w` from `P` (exact), `ρ(v) = w·(1 + max |m − v|/h_m)` over the seam segments `(v, m)`, `h_m` being
  `m`'s distance from `P`. The true seam lies within `w` of the held one (§4.2) and ends at the true corner, which
  lies in `P`. Only a point of a segment from `v` can then lie within `w` of it, and such a point lies within
  `w·|m − v|/h_m` of `v`. A prism wall's vertical seam reads `2w`, where two tangent rims would give a radius many
  times larger.

By §4.2, a line edge's true counterpart lies on its held line between `a*` and `b*`; a straight edge's is the segment
`[a*, b*]`; any other edge's lies within the larger endpoint radius of it (faceted-vertex-bounds §2: a chord's
endpoints carry its sagitta, by §2.1's reading for analytic meshes and by §3.1–§3.3 through each Boolean, and §4.8
keeps it for points this design places). `flushface` reads `RA`, `RB` as the endpoints' `ρ`. `D(F)` is the largest
`ρ`.

### 4.4 Same arrangement

`internal/flushface` decides on plain data (`Edge{A, B r3.Vec; RA, RB float64; Line, Straight bool; Circle *Circle}`
per outline edge, and the projection axis: the largest component of the plane's float normal). For faces `X` and `Y`,
every moving part `m` of `X`, with radius `r` (an endpoint's `ρ`, or a non-line edge's larger endpoint radius), is
tested against every outline edge `e` of `Y` whose box comes within `pad = upRound((r + w(e))·(1 + 1e-9))` of `m`'s
box, where `w(e) = max(e.RA, e.RB)` bounds how far `e`'s true counterpart lies from it:

1. Boxes that stay apart by more than `pad` on some axis are clear. The gap is the rounded difference stepped one float
   toward minus infinity, so it bounds the exact gap from below. A pair whose boxes meet is also clear when the exact
   distance between the two held parts, projected to the plane that drops the axis, exceeds `pad`; a projection never
   lengthens a distance, so this too bounds the true distance from below.
2. Otherwise `m` must be a non-line straight edge `s`, `e` must be straight, and `s`, `e` must cross robustly:
   projected to the plane that drops the axis, each orientation `orient(c, d, a)`, `orient(c, d, b)`, `orient(a, b, c)`,
   `orient(a, b, d)` (exact rationals) has the opposite sign of its partner, and its magnitude exceeds the largest
   change the endpoint moves can make. Orientation is bilinear, so moving `p`, `q`, `r` by `εp`, `εq`, `εr` changes
   `orient(p, q, r)` by at most `|q − p|·(εr + εp) + (εq + εp)·|r − p| + (εq + εp)·(εr + εp)` (lengths rounded up).
   Against a line edge only the tested point moves off its line. Sliding `c` and `d` along that line scales
   `orient(c, d, ·)` by a positive factor, or flips every such sign together if they swap, which leaves the
   opposite-sign test unchanged; the tested point's move changes it by at most `|q − p|·εr`.
3. Anything else is a failure `(m, e)`. With no failure the pair is flush; otherwise §4.4.1 decides.

The test runs the items of `X` against `Y`, then of `Y` against `X`, collecting every failure. It also returns
`Cross`: the largest `(w_s + w_e)/sin θ · √3` over the robust crossings, where `w` is an edge's tube width `Edge.W`,
its larger endpoint `β` (zero for a line edge), capped by its larger endpoint radius `ρ`. §4.2's chord invariant puts
the true counterpart within that width of the held edge, and the orientation tests prove the two true counterparts
cross, so they cross where the two tubes meet. `ρ` also covers a corner sliding along its true edge, so at a corner it
can be several times `β` and plays no part in the strip. A zero `W` on an edge that is not a line edge reads as `ρ`.
`sin θ ≥ |cross(b − a, d − c)| / (|b − a|·|d − c|)` comes from the projected cross product
(rounded down), and `√3` covers the projection's largest shrink of a distance in the plane. The axis comes from a float
normal, so its exact component may fall a hair under `1/√3`; the relative `1e-9` of every pad covers that. It steps the caller's
budget once per box comparison and once per crossing test, and uses no meshbool helper (meshbool imports it).

#### 4.4.1 Crossing circle intervals

A Union of two same-facing carrier faces may also be flush when every failure lies where an outline chain of one face
crosses an outline chain of the other on a circle each chain's true counterpart is known to lie on.

**Reading.** `readOutline` gives an outline edge of carrier face `F` (plane `P_F`) the circle `Circle{C, N, R}` when the
face across the edge carries a `topo.PlaneRim` whose plane is `P_F` exactly (every corner of `F`'s first facet satisfies
`(x − O)·N = 0`, and `C` lies in the plane), whose radius is positive and finite, and whose side `σ` (Claim S) is the
carrier's material side, the one opposite its outward normal. Only a Union reads circles, and only for two faces whose
first facets' exact normals have a positive dot product (same facing); every other outline reads none. By Claim P the
true counterpart of such an edge lies on the circle.

**Interval.** A run is a chain of consecutive outline edges (the outline is walked by shared end points) that state one
circle, are neither `Straight` nor `Line`, and have a positive width. An interval is a stretch of one run, and an
interval pair `(I, J)` takes `I` from one face and `J` from the other. The pair of faces is clear when the failures are
covered by interval pairs that pass:

- **I1 Cover.** Every failure `(m, e)` has `m` in one interval and `e` in an interval of the other face, and an
  endpoint part `m` is an interior vertex of its interval.
- **I2 Disjoint.** Intervals on one face share no edge and no vertex (touching intervals merge), and an interval
  belongs to exactly one pair.
- **I3 Guards.** Each end vertex of an interval passes the endpoint test against every edge of the other face with pad
  `ρ(v) + w(e)` and the exact distance, also when `ρ(v) = 0`. An interval grows along its run until both ends pass;
  an end that fails at the end of its run refuses.
- **I4 One held crossing.** `I` and `J` have exactly one common point `x_h`, a proper crossing decided by exact
  orientations over the edge pairs whose boxes meet; a touch or an overlap refuses.
- **I5 Transversal circles.** The circles differ and `(R_I − R_J)² < |C_I − C_J|² < (R_I + R_J)²`, exactly.
- **I6 Zone.** The zone bound below is finite.
- **I7 The second circle point.** Of the two points where the circles meet, enclosed by exact rationals, exactly one meets
  the box `T` of the held chains grown by `w_IJ`, the largest endpoint radius of `I ∪ J`, and the other is apart from `T`.
- **I8 No vertex changes side.** Every failing vertex of `J` is classified strictly against `K_I` grown by its Bound
  `b_I` (`|v − C_I| + ρ(v) + b_I < R_I` or `|v − C_I| − ρ(v) − b_I > R_I`, exactly, with `ρ(v) + b_I` rounded up), as are
  `J`'s two end guards, which fall on opposite sides, and a vertex falls on its first guard's side exactly when it comes
  before `x_h` along `J`. The same holds with `I` and `J` swapped.

**Why the arrangement holds.** By I1 and I3 a part of one chain comes near the other face's outline only inside its
interval pair, so the true counterparts `A` and `B` of `I` and `J` are arcs of the two circles that meet the other face's
true outline only in each other (F3 holds pair by pair). The guards keep their side of the other face, so `B` goes from
one side of the other face to the other; by I5 and I7 it crosses `A` exactly once, at the true corner `p`, and by I8 no
vertex changes side: only interior points of edges near `x_h` do.

**Zone.** For the pair let `Z` be the union of `box(m) ∩ grow(box(e), pad(m, e))` over its failures together with `x_h`,
and `r_Z` the largest distance from `x_h` to a corner of those boxes plus `w_IJ`, rounded up with the rounding of `x_h`.
The zone is the disc of radius `r_Z` about `x_h`. Its box picks the triangles the corner certificate charges, and `r_Z`
enters no bound. The zone also carries each interval's circle (`Circle.Bound`, the record's Bound, and `Circle.Out`,
the sign of `N·n_F`), each interval's whole run, and every outline edge of both faces with its width. `Arcs` reports
that every edge of each run turns one way about its circle's centre. Then `Inside` says whether the face lies inside its
circle: the face lies left of its edges seen against `n_F`, and the centre lies left of a run that turns positively
about `N`.

**Routing.** `meshBooleanStats` charges the kept facets of both operands together, after both side passes
(`zone_charge.go`). A kept facet that may meet the zone's box is charged: its box meets it and no axis separates the
triangle from it exactly (the box axes, its normal, and its sides crossed with the box axes). The zone's box holds every
point whose place the held outlines leave open, so a triangle proven apart from it needs no charge. A zone with no
charged triangle refuses, and two zones may not charge one triangle. The corner certificate below charges the planar
triangles (`zone_corner.go`, `zone_window.go`), and the band certificate the others (`zone_band.go`, `zone_chart.go`,
`zone_interval.go`).
Both work on held mesh points and their bounds, which no `sketch` scene records, so they run on exact rationals and
outward-rounded intervals in decad, as the rest of §4.4 does. Neither has a fixed slack.

**The corner certificate.** The true face near the crossing is bounded by an arc of each circle that meet at `p`. The
certificate maps every charged triangle onto a piece of that true face and charges it the distance.

- **p.** The two meeting points of the circles are enclosed by rational segments. `p` is the one whose segment ends both
  lie nearer `x_h` than both ends of the other's; otherwise the crossing refuses. `|x_h − p|` is bounded by the farther
  end, rounded up.
- **W.** `W` is the disc about `x_h` of radius `r_W`, rounded down: the least of `R − Bound` over the two circles,
  `dist(x_h, e) − w(e)` over the outline edges on neither run, and `|v − x_h| − w` over the end vertices of a run that
  does not close. Inside `W` each face's true outline is the arc of its circle.
- **Outline.** The planar triangles whose boxes meet the charged triangles' boxes count their sides. A vertex of one
  triangle that lies exactly inside the side of another splits that side. A piece that one triangle owns lies on the
  result face's outline, and a piece that three own refuses.
- **True points.** Each charged triangle is read as the polygon of its corners and the vertices on its sides. The held
  crossing stands for `p`. A vertex on the held edges of exactly one run with `|v − x_h| + ρ < r_W` and `2ρ < R`, where
  `ρ` is the edge width plus the circle's Bound, is a window: its true point lies on the arc of the circle within `ρ` of
  it, in held order about the centre, and on its own side of `p`. The arc is cut at `p` when the boxes decide it, and an
  arc wholly on the wrong side of `p` refuses. Any other outline vertex on a held edge lies within that edge's width of
  its true point, and an outline vertex on no held edge refuses. An interior vertex is its own true point when it is
  certified in the true face: inside `W` on its face's side of a circle beyond the Bound, or inside a face's held outline
  by parity and farther than each width of that outline's edges. An interior vertex not certified refuses.
- **K1, each piece keeps its orientation.** A held triangle that turns against the plane normal refuses, as does a
  degenerate one with a moving vertex. A triangle whose vertices are all interior keeps its own place. Otherwise every
  polygon edge `(a, b)` must satisfy `orient(q, a*, b*) > 0` for all true points `a*`, `b*`, from one point `q`. For a
  3-gon with an interior vertex, `q` is that vertex and only the opposite edge is tested. For a 3-gon with the held
  crossing, the opposite edge is tested from both ends of `p`'s segment, since the orientation is linear in `q`.
  Otherwise `q` is a point in the kernel of the candidate positions, found in floats and lifted exactly onto the plane;
  its accuracy decides only whether K1 can pass. The edge tests are:
  - Two fixed true points take the interval orientation.
  - A window and a fixed point take the orientation at both arc ends less `|n|·|x − q|·ρ²/R`: the arc lies within
    `ρ²/R` of its chord.
  - Two arcs of one circle, `p` counting as a one-point arc, take the secant rule. With `Δ` the angle from `a*` to
    `b*`, `orient(q, a*, b*) = |n|·2R·sin(Δ/2)·(R·cos(Δ/2) − (q − C)·u)`, `u` the unit radial at the mean angle. When
    `b` comes after `a` in held order it suffices that `(q − C)·u` stays below the distance from `C` to the middle of the
    chord from `a`'s first arc end to `b`'s last, for every `u` between the mean directions of the first ends and of the
    last ends. When `b` comes before `a`, `q` must lie beyond the tangent at both mean directions.
  - Anything else takes the disc bound `orient(q, a, b) > |n|·(ρ_a·|b − q| + ρ_b·|a − q| + ρ_a·ρ_b)`.
- **K2, no lens across p.** A face inside its circle adds a lens between each result chord and its arc. For every
  polygon edge from the held crossing to a window `c` of the other circle, `(c* − p)·(p − C) > |p − C|·ρ²/R` must hold
  at both ends of `c`'s arc. The other side's chord then leaves the disc at `p` and meets no lens.
- **K3, W holds what the circles certify.** A window needs `|v − x_h| + ρ < r_W`, and an interior vertex is certified by
  a circle only inside `W`.

**The charge.** A charged triangle `t` takes `δ_t = D + s + λ` at every corner and in its facet bound, each the larger
of its own bound and `δ_t`. `D` is the largest move of a vertex to its true point: 0 for an interior vertex,
`|x_h − p|` for the held crossing, `ρ` for a window or another outline vertex. `s` is the largest sagitta
`R − √(R² − L²/4)` over the polygon edges along one circle, `L = |a − b| + D_a + D_b`. A chord as long as the
diameter refuses. `λ = 2·(Bound_I + Bound_J) + m_p` covers the true face's distance from the face the two circles
bound, since each true outline lies within its Bound of its circle, and `m_p` the move of the true corner. Every pair of
radii within the Bounds must still cross, `r_i > b_i` and `|r_0 − r_1| + b_0 + b_1 < D < r_0 + r_1 − b_0 − b_1`, or the
zone refuses. Then the meeting point moves along the centre line by at most `A = (b_0(2r_0 + b_0) + b_1(2r_1 + b_1))/(2D)`,
and across it by at most `(b_0(2r_0 + b_0) + A(2|a| + A))/h`, from `h'² − h² = 2r_0e_0 + e_0² − (a'² − a²)` and
`h' ≥ 0`; `m_p` is their sum. A triangle whose vertices are all interior takes `λ` alone.

**The band certificate.** A charged facet off the plane lies on a band of one carrier face. Its operand facet's record
must state Claim C for the zone's circle of that face: the same `C`, `R` and `N`, `Side` opposite `Out`, `O` in the
plane exactly, a finite nonzero `K` and a positive `H`. The true band then lies within the record's Bound, radially, of
the cone `ρ = R + K·t` down to depth `H`. Each face's cone gets a chart that projects a point onto the cone along its
meridian and unrolls the cone: `F(x) = ℓ·e(s·θ)`, with `ℓ` the slant distance from the apex, `s = sin α`, `tan α = |K|`,
and `θ` the angle about the axis from `e1`. Face 0's `e1` runs from `C_0` to `C_1`, face 1's back, and `e2 = n × e1`
with `n` the record's normal turned to its side. Unrolling keeps lengths, so a chart distance is a distance on the cone.

- **Interval ends.** Every chart operation's result has the tightest float ends that enclose its exact rational result,
  and no end is `-0`. Sums, products, quotients and square roots of float ends take the nearest float and step it by the
  exact sign of its error: Knuth's two-sum for a sum, one `math.FMA` residual for the others. An operand with an end
  that is no float, a magnitude whose error a float may not hold exactly, and a divisor that reaches zero take the
  rational path, which rounds the exact result to the same ends. The chart's trigonometric readings round rational enclosures. Readings of `γ` and of
  sine and cosine are kept by their interval for one certificate only.
- **Cones and rim.** Both bands must lie on one side of the plane. The true rim between them is `γ`: at depth `t` the
  meeting point near `p` of the circles about `C_0` and `C_1` with radii `r_i = R_i + K_i·t`. Its distance `a` along
  `C_1 − C_0`, its height `h` across it, and its frame angles and their derivatives are closed forms in `t` whose
  factors are linear in `t`, so their enclosures stay narrow. Both sides take `b_i = b`, the largest Bound of every
  record the certificate admits, charged or near, so a tighter record never hides a looser one. Every pair of radii
  within them must cross: `r_i > b_i` and `|r_0 − r_1| + b_0 + b_1 < D < r_0 + r_1 − b_0 − b_1` at depth 0 and at the smaller
  `H`, and so between. The true rim then lies within the drift of `γ`: the corner move `m_p` of the planar charge, read
  on enclosures of `r`, `a` and `h` over each of 256 pieces of `[0, H]`. The drift must stay below `10⁻⁶` mm.
- **Rim order.** The sides two band facets of different faces share form the held rim. It runs from the held crossing
  through each rim vertex once, deeper at each step, or the zone refuses.
- **True points.** The held crossing stands for `p`. An outline vertex takes its window from the corner certificate,
  which must be on its own face's circle, read as an interval of `θ` on `K`, the cone's circle at depth 0. A rim vertex
  with bound `β`, widened by the drift, takes the depths in `[t − β, t + β]` where `γ` may come within `β` of it, read
  on 256 pieces through `|γ(τ) − x|² = (τ − t)² + (r(τ) − ρ)² + 4·r(τ)·ρ·sin²((θ(τ) − θ)/2)`, found by halving
  `[t − β, t + β]` and dropping a span that lies farther than `β` as a whole. A rim vertex with no such depth, or
  deeper than the smaller `H`, refuses. Any other vertex is pinned to its projection onto the cone, which must lie
  deeper than the plane and within `H`. The vertex is kept, so it lies outside the other operand. Its projection lies
  its cone distance `m` from it, so every held facet of the other operand must lie farther than `m` plus its bound
  from the vertex, by separating axes, or the zone refuses. A facet is skipped unread only when its box, grown outward
  by a float past that reach, misses the vertex's coordinates rounded both ways. The other face's cone is never read there: it describes
  the other operand only on that face's band.
- **K1, each piece keeps its orientation.** Every held triangle of one band must turn the same way in its chart. One
  corner `q` is the apex. Its own sides may be straight or along `K`, which a point of `K` sees turning one way, but not
  along `γ`. The opposite side `(a, b)` must keep `orient(q*, a*, b*)` for all true points. A straight side reads the
  three boxes. A side along `γ` reads `orient(q, A, B) = ∫ (A − q) × γ'(τ) dτ` over `τ` from `A`'s depth to `B`'s, so
  `(A − q) × γ'` must keep the sign times the rim order. A side along `K` takes the planar secant rule in the chart,
  where `K` is the circle of radius `R/s` about the apex. Each test bisects the widest window, up to 4096 boxes. A
  triangle that no apex passes refuses.
- **K2 on the bands, no lens across p.** On a cone with `K < 0` the depth runs toward the apex in the chart, so the
  band lies inside `K` there and each side `(a, p)` along `K` has its lens between the chord `a* p` and the arc on the
  band. Every other side from `p` in a charged facet of that band must leave `p` on the apex's side of each such chord
  for all true points. A straight side to `b` reads `orient(a*, p, b*)`; a side along `γ` reads
  `(p − a*) × γ'` over `b`'s whole window, as K1 does. Each test bisects as K1's do. A side that may enter the lens
  refuses. A cone with `K > 0` puts its band outside `K`, away from that lens.
- **Local geometry.** The certificate reads the true geometry only within each charged facet's reach of it: its charge,
  its corners' bounds, which hold their windows, and `|x_h − p|` at the crossing. Every true point there lies on the
  piece of a held facet within its own bound, so every operand facet that separating axes cannot place farther than the
  reach plus its bound must be a facet of its carrier face or of its band. Such a band facet's record must state the
  chart's slope, since a record of another slope states another surface through the same circle, and must reach below
  the deepest point the certificate reads or below the facet's own deepest point plus its bound, and its Bound may not
  exceed the charged facets'. The charged facets of one band must share one slope too. Inside that region each true operand is the wedge between the plane and its cone, and
  the true rim is `γ`.

**Separating axes.** A pair of held triangles is farther than `m` apart when some listed axis `n` has a gap `g` between
their projections with `g > 0` and `g² > m²·|n|²`: both normals, and for each pair of sides their cross product, the
difference of their corners and the line from each corner across the other side. The axes are read first on outward-rounded
float intervals. Each interval axis is built by the same operations from intervals holding the exact corners, so
it holds the exact axis, `g` and `m²·|n|²`. The pair is apart when one gap's lower bound proves the test. It is not apart
when every axis has its gap's upper bound at most zero, or that bound's square at most the lower bound of `m²·|n|²`: no
axis then passes the test, a zero axis included. Every other pair is decided by the same axes in exact rationals.
`m²` is checked once, before any axis. `m²·|n|²` and the gap squares are read, and checked, only on an axis whose upper
gap is positive. The first corner, `m²`, axis component, projection, gap, `m²·|n|²` or gap square with a nonfinite end
stops the interval read and sends the whole pair to the exact axes, whatever a later axis would show. A nonfinite `m`
is declined the same way; the exact read then panics on the nil rational it makes of `m`.

**The band charge.** A charged band facet takes `δ = d_f + e_f + D + L + λ + drift` at every corner and in its facet
bound. `d_f` is its largest distance from its cone: the largest corner distance plus the sagitta `c·w²/(8 ρ_min)`.
`e_f = (s·w²·d_f + 2s·w·D_f·d_f + 2c·ρ_max·w·D_f·sin ψ_f)/(2ρ_min²)` bounds how far the chart bends the facet, with
`D_f` its diameter, `ρ_min` and `ρ_max` its radius range widened by `D_f`, `w = (ρ_max + D_f)·Δθ`, and `ψ_f` its largest
angle from the cone's tangent planes over its angle span. `D` is the largest chart distance from a corner's held image
to its true points, read on 64 pieces of its window. `L` bounds each curved side's lens: a sub-arc of length `ℓ` whose
tangents stay within `a` of its chord lies within `(ℓ/2)·a` of it, with `ℓ` and `a` read on 64 pieces. `λ` is twice
the circles' and the records' Bounds. Every corner moved by its bound must stay within the smaller `H`.

A charged band facet one of whose corners touches a facet no certificate of the zone charged takes `2δ + δ_nb`
instead, `δ_nb` the largest corner bound of those uncharged facets. A facet touches a vertex when it is one of its
corners or when one of its sides passes through it, as a long side does through the corners of a shorter one it holds. They keep their own pieces, which reach within
`δ_nb` of their shared corners and sides, while the charged piece reaches within `δ`. The charged piece takes their
seam as its boundary there: it gains the region between the two seams, at most `δ + δ_nb` wide, and gives up the part
beyond, so each point of the facet stays within `2δ + δ_nb` of what is left.

### 4.5 Where flush pairs are computed

`booleaneval.evaluate` attaches one `FlushFaces` to both prepared operands right after `SetExactFacets`, on the
unshifted, unfixed live attempt alone, charging `proofbound.NewWorkBudget(ctx)` once per facet read, exact sign, and
box or crossing test. The bounded replay attempt attaches none (§2, "Live pass only"). The memo is keyed by the
unordered pair of global source ids, so a gate call with the operands swapped reads the same verdict. A face pair is decided
only after a cheap exact check that the two faces' first facets share a plane.

`flushPair(mx, my, i, j) (bool, error)` reads the memo; `pairExact(ma, mb, i, j) (bool, error)` is
`isExact(i) && isExact(j)` or `flushPair`. Every caller propagates the error; an error never reads as "not flush".

### 4.6 Admission in the mesh pass

| Site | Live (`boolean_pair_cuts.go`) | Bounded (`pair_cuts.go`) | Rule |
|---|---|---|---|
| coplanar region pair (coplanar-contact §3.2) | `admitted :=` | exact pair only | `pairExact(i, j)` |
| coplanar point touch | `pointCoplanar` | exact pair only | `c.Coplanar && pairExact(i, j)` |
| in-plane edge of `ma` (§3.3) | `EdgeCoplanarBounded` branch | exact pair only | today's exact rule, or `flushPair(adjacent, p.J)` with `adjacent` recorded with `p.J` in `cp.coplanarA` |
| in-plane edge of `mb` | the same | exact pair only | today's exact rule, or `flushPair(p.I, adjacent)` recorded in `cp.coplanarA[p.I]` |
| isolated point (`seatPoint`) | `pairExact` | exact pair only | `pairExact(i, j)` replaces the exact pair; a point between a wall facet and a flush face stays a refusal (§8) |

The bounded column reads exact pairs alone: that pass has no production caller and attaches no `FlushFaces` (§2).

The in-plane edge case reads `adjacent`, the coplanar neighbour `EdgeSide` returns, because the edge's own facet is a
wall that does not lie in the plane: the wall's rim is an outline edge of the flush face, which §4.4 covers, and the
gate still examines the wall's surface off the plane. `Exact` and every reader of `isExact` alone (`seat.go` wall
exactness) are unchanged. A coplanar facet pair whose faces are not flush is refused as today.

### 4.7 Proximity gate

The gather defers a face pair on its first coplanar region (interference-design §5.2), which
needs a backing: the mesh pass either classifies the pair exactly or refuses it. A face pair with a positive summed
reading was backed by the refusal; it is now backed by the refusal or, for a flush pair, by the flush admission (F5). A
flush pair whose held facets never overlap (a coplanar near miss) is examined by the depth test as today, and may be
refused there. The occupancy re-run (`composeOccupancy`) is unchanged: it already drops its record whenever the mesh
pass admitted a coplanar point (`Stats.Coplanar != nil`). Walls whose rims lie on a flush face keep entering the gate
and `RefuseCoarseHeldContact`, except for a face pair whose every true contact lies on the rim of an admitted flush
pair, which the gate leaves to the mesh pass (§4.10).

### 4.8 Bounds of points the coplanar pass places

coplanar-contact §3.5 gives a clipped endpoint the bound of the facet it is cut into, which is zero for an exact pair.
On a flush pair the endpoint lies on a held edge of the partner facet and inside the facet it cuts, and the result's
boundary may follow either outline there. The coplanar pass records, for each clipped endpoint of a flush (non-exact)
pair `(ta, tb)`, the key with `max(FacetBound[ta], FacetBound[tb], Cross)`, keeping the largest over pairs. Keep side
gives a kept corner that is neither an operand corner nor a rim key `max(FacetBound[i], record[key])`
(`keepSideWith` after `CutCornerBound`). An exact pair records nothing, so its results do not change.

An in-plane edge contact (§4.6) that the flush rule accepts runs along a wall's rim, an outline edge of the flush pair.
Its ends are points the coplanar pass clipped for that pair, so they take the bound above. The `RimBound` of the
contact's own facet pair does not apply to them: that pair is the wall's facet against the flush face, and a wall
that meets the plane at a small angle (the first chord of a round tangent to it) makes that bound many times the
pair's. The pass therefore holds each in-plane contact's `RimBound` until the contact is decided. An end of an edge
the flush rule accepted through the pair `(a, b)` takes the bound that same pair recorded for its key. An end that pair
did not record, or that another rule accepted, keeps its `RimBound`: another pair's bound at the same key says nothing
about this contact. Every contribution at a key is kept, the largest winning.

### 4.9 Ruling and cone-section edges

A face's outline in a flush plane may hold an edge it shares with a curved neighbour. Two such edges are readable
exactly, and `readOutline` marks them from the neighbour's source face (`flush_rulings.go`):

- **Ruling.** The neighbour is a cylinder of proven zero tilt: a `Denoted` revolve wall (valid, not circular, not a
  cap) whose every meridian run holds `dρ` exactly zero, with a point axis leaf, or the `Cylinder` tag of an
  unplaced analytic body (identity transform, no retained tag, zero departure, normal bound and axial delta;
  coplanar-contact §16.1). When the plane's exact normal is orthogonal to that axis, the shared edge lies on one
  ruling: it is `Straight`, and `Ruling` carries the exact axis.
- **Cone section.** The neighbour is a `Denoted` wall with one meridian run whose `dρ` interval excludes zero and
  whose axis is an exact point. The plane meets it in a curve that no line along the axis meets twice; `Monotone`
  carries the axis.

`flushface.Clear` pairs a moving edge with an outline edge when both are straight (§4.4 item 2), or when one is a cone
section and the other a straight edge whose exact direction runs along the section's `Monotone` (`graphCross`): the
ruling's `Ruling`, or `B − A` of a `Line` edge. Such a straight line meets the true section at most once, so a robust
crossing of the held pair is the only crossing of the true pair. The robust test keeps §4.4's orientation bounds,
with the curved edge's true counterpart anywhere in the strip of half-width `w` about its chord: the two
orientations against the curved edge's line grow by `|a − b|·(R + w)`, where `R` is the other edge's larger endpoint
radius. Anything else stays not clear.

### 4.10 Contacts on the rim of a flush pair

The tangency gate refuses a face pair whose held facets come close (§4.7), even when the true faces touch only where
the mesh pass classifies exactly: on the rim of an admitted flush pair. `flushRimDefers` (`flush_rim_gate.go`) lets
the gate defer such a pair, `(F, C)` in either order, after its evidence check. It changes no admission; it only stops
the gate refusing a pair the mesh pass already classifies or refuses.

C must be a planar carrier face of one operand beside a planar carrier face S of the same operand (an outline
neighbour), with S's plane P read exactly. Every true point of C must lie strictly on one side of P except C's rim:

- every held vertex of C lies on one side of P, or on P;
- every outline edge of C with both ends in P is shared with S (a rim edge);
- every other edge is either straight and shared with a planar neighbour, with each end beyond its reach from P (the
  larger of `ρ` (§4.3) and `β`) or a rim end, or an arc a builder proved exact (`CurveBounded` with a zero `CurveBound`)
  on a circle whose axis runs along P and crosses C's plane, whose centre lies on C's side at a distance of at least its
  radius. A circle that touches P must have an end on P at a rim end;
- where neither proof applies, a held outline segment may stand for a straight edge when it matches the two exact
  endpoints of the unique shared `Line3` edge of the two source faces, in either order. Both source faces must carry
  their own records, both source endpoints must have zero displacement, and both held endpoints must clear P strictly
  on C's side, with their mesh bounds included and beyond their reach. The finite source segment stays on that side
  because its signed distance from P is affine along the segment. The proof applies to this outline segment alone.

So the true C meets P only along its rim, which lies in S's closure. C may have several such neighbours S, and
each is tried. C, S and a planar F must be proven faces (§4.12), because a held contact in P may be a gap when a wall's
plane is rounded. F must meet S's flush pair in one of three ways:

- F lies in P, and `(F, S)` is a clear flush pair that is not `Separated`. The true contact of F and C lies in P ∩ C,
  which is the rim, and the coplanar pass classifies F against S there.
- F is the cylinder of §4.11, and the proven face W across F's in-P edges forms a clear flush pair with S that is not
  `Separated`.
- F is a planar carrier face whose close facets each lie beyond a rim plane of C (§4.12).

### 4.11 A cylinder crossing the rim

F is an exact circular cylinder (`exactCylinder`: point leaves, one constant `ρ`, orthonormal frame with
`|E0| = |E1|`) whose axis runs along P and which crosses P (its axis lies closer to P than `R`). Its close facets have
no corner on C's side of P, and their corners on P are ends of F's seam edges, the in-P outline edges F shares with W.
All of these readings are exact.

`singleCrossing` finds the one held point `q` where a seam edge crosses a rim edge of C, exactly, and refuses two
crossings, an overlap, or none. The deferral then needs a ball about `q` of radius `ρ` that

- stays inside the cylinder's radius and clear of its second ruling in P, `2·√(R² − d²)` from the first, so within
  it the cylinder meets P along the seam ruling alone;
- stays clear of every non-seam outline edge of F, less F's bound, so within it F's only boundary is the seam;
- holds every possible true contact: the close facets' box padded by F's bound, met with C's close facets' box padded
  by C's bound, lies within `ρ` of `q` less the flush pair's `Cross`.

`ρ` is that radius less `Cross`, shrunk by `1e-6`. Within the ball the true F is one side of a ruling, and a held point
of a close facet farther than its bound on the far side of P from C (`sideWitness`) fixes which side. So the true F
meets C's side of P only on the seam, its contact with C lies on the seam's crossing of the rim, and the coplanar pass
cuts that point: the crossing chain of F ends there on S's facet, a rim junction (coplanar-contact §3.6).

A rounded frame breaks the exact readings (an axis or normal off by one ulp), so such a pair stays refused.

### 4.12 A planar face that ends on the rim

F is a planar carrier face that ends on W, as the side wall of a cutter does whose end cap W is flush with a wall S
beside C. A facet of F is beyond P when all of these hold (`facetBeyond`):

- Each corner lies on the far side of P from C by more than its reach, or lies on P at an end of a seam. The reach is the
  larger of `ρ` (§4.3) and `β` at a corner of F's outline, and `β` inside F. At least one corner lies beyond P.
- A seam is an outline edge of F with both ends in P whose neighbour W forms a clear flush pair with S that is not
  `Separated`. A corner that also ends an in-P edge beside any other face is no seam end.
- Each of its outline edges is straight (§4.3).

F, C, S and W must each be a proven face (`provenFace`): it is proven to lie in its held plane (`inTruePlane`), and so is
every neighbour whose held plane alone makes an outline edge of the face a line (§4.3). A carrier face alone does not
show that: it may be a wall whose held plane is rounded. One drawn at 6 mm on a frame at `y = 0.2` is held at `y = 6.2`,
`1.7e-16` above its true place, so a face at exactly `6.2` does not touch it. The proof is one of these:

- `Face.TruePlane` states the held plane exactly (faceted-source-retention §3.7). Any other statement refuses the face.
- The face carries a `CapRecord`, whose exact plane holds every corner (§4.1).
- The face keeps no plane tag from an earlier Boolean, and every facet's slab is zero.

A face that `DenotationMayDiffer` marks is refused.

The true piece of such a facet is the triangle on its corners' true points: F is planar, and a straight outline edge's
true counterpart is the segment between its true ends. A seam end's true point lies in P, because it lies on W and
W lies in P. Every other true corner lies strictly beyond P. So the true piece never enters C's side
of P. It meets P only on a seam, at a seam end, or on an inner edge of F that joins two seam ends. A contact on such an
inner edge is also one of the facet across it, which is then close too and reaches C's side of P, so S does not cover
it. Were it beyond the plane P′ of another neighbour S′, the whole edge would lie in P′ as well, with seam ends for S′.
F meets P and P′ in that one line, so the outline edge at a seam end would border one W flush with both S and S′, which
lie in different planes. So the pair is refused. C meets P only on its rim. The contact of the two is therefore one of
W's outline with C's rim in P, which the coplanar pass classifies on `(W, S)`.

C may end on several flush faces, so each neighbour S of C is tried, and each close facet of F needs one S whose plane
it lies beyond. A cutter between two parallel walls has some of its side wall's facets beyond each. The pair is
deferred only when every close facet is covered.

## 5. Face merge anchor

union-face-merge §4.2 rule 3 fixes a group's plane from a facet whose three corners have `β == 0`. A group on a flush
pair can have no such facet. Rule 3 gains a second anchor:

- **Tag anchor.** The group is `Retained` with a `surfacegeom.Plane` surface, `NormalBound == 0`, no axial displacement
  (`!HasAxialDelta || AxialDelta == 0`), and every vertex of every facet lies exactly in the tag's plane (exact dyadic
  dot product with `U × V`, as `planeSlab`).

Such a tag is the face's true plane: `retainedPlaneOf` reads it so, and faceted-source-retention-design's Claim R is
why a retained tag without departure is the true surface. With every held facet in it, rule 4 holds and union-face-merge
§8 step 1 holds with the tag as the anchor. A zero-bound facet stays an anchor; a group with neither stays apart.

## 6. The chain that makes and joins a flush cap

1. **Cut-back.** A prism started early and cut back by a box whose face lies on the intended plane: the box face
   crosses the prism's walls, no coplanar pair. The new cap is the box's face (exact, retained tag).
2. **End Cut.** A block cut out of the tongue whose lower face lies flush on the foot tops, facing the other way. A foot
   top meets the foot's outer wall along a line edge, but its inner edge borders a polyline round's first chord face,
   a retained plane whose float tag is not exact, so that edge is straight but not a line edge; its far end reads the
   far cap's sagitta. That edge crosses the block's outline at right angles, millimetres from every end: a robust
   crossing, whose bound is the far end's `β` at most. The pair is flush; `Cut` keeps the target's copy of an
   opposite-facing patch (coplanar-contact §3.4) and the tongue takes no shift.
3. **Union with the host.** The host's straight rims are line edges between analytic carrier planes, so only its far
   corners move; its fillet chords lie far from the tongue. The tongue's round chords cross the host's top rim; their
   ends near it are exact, the rim is a line edge, so the crossings are robust. The tongue's moving parts (arc chords,
   far ends, rounding left by step 2) lie hundredths of a millimetre or more from the host's outline. The pair is
   flush, the Union takes no shift, and §5 merges the two faces.

Without step 2's admission every tongue face carries step 2's shift and loses its tag, so step 3 has no carrier face.

## 7. Soundness

Claim: a flush pair's held coplanar contact has the same arrangement as the true one, so classifying it on held facets
gives the true result within the bounds the result carries, and nothing the gate defers is hidden.

- **F1. One true plane.** Each face is a carrier face: every facet's true piece lies in its own plane (coplanar-contact
  §16.1, §17) and every corner lies in the first facet's plane exactly. The pair test puts the other face's corners in
  that plane exactly. Every decision is an exact sign.
- **F2. The true outlines.** By §4.2–§4.3, deform each held outline edge to its true counterpart: a line edge slides
  along its line, a straight edge moves its ends by at most their `ρ` and stays a segment, any other edge's points move
  by at most the larger endpoint bound. Parts of no moving part do not move.
- **F3. Same arrangement.** During the deformation, a moving part of `X` that §4.4 step 1 cleared stays farther than
  `r + D(Y) − r − D(Y) > 0` from `Y`'s moving outline, so it never meets it. A part step 2 admitted is a straight edge
  whose crossing with a straight edge of `Y` keeps all four orientation signs (the bilinear bound covers every
  endpoint move), so the two segments keep crossing exactly once and nothing else of them comes near (two segments meet
  at most once). Exact parts do not move. So the outlines never gain or lose a crossing or a touch, and the regions of
  the plane they bound keep their inside/outside relation. Every crossing or touch the exact predicates of
  coplanar-contact §3 decide is either between non-moving parts, where held equals true, or a robust crossing, whose
  true point lies within `Cross` of the held one (two strips of half-widths `w_s`, `w_e` meet within
  `(w_s + w_e)/sin θ`, and the projection shrinks a distance by at most `√3`).
- **F4. Bounds cover the rest.** The held result differs from the true one only inside moving parts and at robust
  crossings. Operand vertices keep their bound, and §4.8 gives every point the coplanar pass places at least both
  facets' bounds and `Cross`; `δ(t)` bounds every point of a facet.
- **F5. The deferral is backed.** The gate defers a face pair only where nothing a chord could hide exists between
  those two faces (interference-design §5.2). For a flush pair both true faces lie in one plane (F1), so their true
  contact is the overlap of their true regions, which F3 shows the held outlines carry and the mesh pass classifies.
  Every other face pair, and every flush pair the gather does not defer, is examined unchanged.
- **F6. The merge stays exact.** §5 fixes the true plane exactly. The two merged faces are truly adjacent along a
  true seam, which F3 gives (union-face-merge §8 step 3 assumes it); steps 2–8 there hold unchanged.

The bounded replay admits no flush pair (§2, "Live pass only"), so it adds nothing to these claims.

## 8. Refusals that stay

| Case | Why |
|---|---|
| A coplanar pair whose faces are not both carrier faces in one exact plane | F1 |
| A cap whose held corners leave the plane its `CapRecord` denotes, such as a cap at a level that rounds | F1, §4.1 |
| A moving part within its pad of the other outline that is not a robust crossing (an arc that crosses or touches the other outline; a rounded vertex on the other outline; a near-parallel crossing), unless the operands form a separated cap pair or every such part lies in an interval pair of §4.4.1 | F3; `agent-docs/coplanar-contact-design.md` §19 |
| A crossing of circle intervals whose zone charges no triangle or a triangle another zone charges, whose band certificate fails (a charged facet off the plane with no cone record of its circle, bands on both sides of the plane, a rim that branches, turns back or is not transversal for every radius within the records' Bounds, records of another slope, records too loose to place the rim, a corner beyond Claim C's depth, a rim vertex farther than its bound from `γ`, an interior vertex outside the kept cone or nearer the other operand's held facets than its cone distance plus their bound, a piece that may fold, a side at `p` that may enter the lens of `K` on a band, a facet near a charged facet on neither the carrier face nor its band or past its record), or whose corner certificate fails (no `p`, circles that may not cross within their Bounds, an empty `W`, an interior vertex not certified in the true face, an outline vertex on no held edge, a piece that may fold, a lens across `p`); an operation other than Union, opposite facing, a circle read from a face without Claim S on the carrier's material side, a straight or line edge in an interval, equal, tangent or nested circles, a guard inside its pad | §4.4.1 |
| A point contact between a wall facet and a flush face's partner that is not an exact or flush pair | the isolated-point rule keeps its refusal |
| Faces whose planes agree only within a bound, placed by an inexact turn | coplanar-contact §17.4, §18 |
| A placed analytic body (`placedCarriers`) | §13 Q2 |
| Shifted, grown, fixed-tool attempts | coplanar-contact Assumptions |

## 9. Performance

- Only coplanar region pairs of the mesh pass ask `flushPair`, after the exact pair test. A cheap exact check that the
  first facets share a plane comes first; a face read is linear in its facets; a pair test is linear in moving parts
  times the other outline's edges, after one outline-box test that clears every far part.
- Exact pairs never reach the memo in the mesh pass.
- `BenchmarkR7f08f2652f9426fd` (`internal/flushface`) measures a 1000-edge outline against a 1000-edge outline.

## 10. Tests

"Flush check": the result payload is `facetedrecord.Payload`, no `CodeGapShiftApplied`, no `Faceted` face, exactly one
face on the flush plane with one outer loop.

### 10.1 Unit tests

| ID | Package, function | Case | Expect |
|---|---|---|---|
| U1 | `internal/flushface`, `TestRf38bf445f7624ff8` | two square outlines 1 mm apart, every endpoint `β = 1e-3` | clear, `Cross == 0` |
| U2 | `TestR9d2bc49d38b772fc` | an endpoint with `β = 1e-14` on an edge of the other outline; then `1e-14 + D` farther than the pad | not clear; clear |
| U3 | `TestR2da30a42ee0d814e` | a straight edge from `β = 0` to `β = 3e-4` crossing a line edge at right angles mid-length | clear, `Cross ≤ 3e-4·√3·(1+1e-9)` |
| U4 | `TestR17af974ee625c1dc` | the same crossing at a shallow angle so an orientation falls under its bound; a non-straight edge crossing | not clear; not clear |
| U5 | `TestRf3674581877dace5` | both outlines exact, crossing | clear |
| U6 | `TestR38c0a22e194bb12c` | a cancelled context | the context error |
| U6a | `TestRa5a25670aa914f2d`, `TestRce3296903fb8662c` | a moving edge near an exact edge while a far edge sets the other outline's reach; a diagonal whose box holds an exact edge 0.6 mm away | clear by the edge's own width; clear by the exact distance; refused inside the pad |
| U6b | `TestR31638edcca1d17a3`, `TestR23d4235a83daad89` | a chord polygon of a circle of radius 11.5 against a root circle of radius 1.0 cut from a lug face, centred 12.4 mm away, crossing twice | clear with two zones that hold the true crossings; refused for a failure outside every pair, two crossings in one interval, a second crossing in one pair, tangent and equal circles, a straight interval edge, an edge with no circle |
| U6c | `internal/meshbool`, `TestChargeCorner*`, `TestR863b2d7e1546b51e`, `TestRd2322d9448d1e08d`, `TestRaec3b9652c296fde` | zones from `flushface.Clear` on a plug circle against a root circle (cut from a lug face, and as a disc), with a planar strip along the result outline whose first layer is thinner than the vertex radius | the strip is admitted and each charged triangle takes the closed-form move plus sagitta, plus twice the Bound and the corner's move; unit circles 1.9999 mm apart with Bounds 0.00001 mm take a corner move between their true 0.001056 mm and four times it, and with Bounds 0.0001 mm refuse; a vertex in the notch, an edge that shrinks `W`, a chord that turns back into the other circle, a facet off the plane with no record, two zones on one triangle and an empty zone refuse |
| U6d | `internal/meshbool`, `TestBand*`, `TestR61c2eb099239b707*`, `TestRf4d53e29c3a83d23`, `TestRd68f3d92af6bd0db`, `TestRfb9291e560e0f94a` | the U6c zone with the lug cut around the root circle and a cone record under each circle (the plug's widening by 1 per mm to 0.5 mm, the hole's narrowing by 1 per mm to 23/48 mm) | the chart matches `ℓ·e(s·θ)`; `γ` and its derivative match the float rim through the chart; a rim vertex's window is narrower than its depth range, and one farther than its bound refuses; a lens of `K` lies between its sagitta and four times it; the `γ` rule keeps the true orientation either way along the rim and refuses the other; an interior vertex passes with no plug facet near and with one 0.1 mm away whose bound is 0.05, and refuses once that bound is 0.2; a side at `p` to a vertex beyond the lens of a 0.3 rad side along `K` passes, and one inside it refuses; a facet with an uncharged neighbour takes `2δ + δ_nb`, also when the neighbour's longer side only passes through its corners; a plug facet near a charged piece refuses with a record of the opposite slope; a facet `2^-26` from a point at `x = 2^30` fails a clearance of `2^-25` though rounding moves the point away; circles of radius `2^-13 + 2^-30` that stop crossing within Bounds of `2^-40` refuse, also when a looser record on one side is followed by a tighter one; a facet from `p` down the rim closed by a vertex inside the lens of its `γ` side refuses, though `p` sees the straight side the right way round; a record of the wrong radius, side, depth, slope or plane reads none; triangles a corner-to-side distance apart separate; a thin triangle whose box meets a box but not it is not charged |
| U7 | `internal/facemerge`, `TestR8b70ce9d8f369f81` | base fixture with every vertex `β = 1e-6`, top groups retained planes at `z = 1`; then `NormalBound > 0`; then the tag at `z = 1 + 2^-40` | the top pair merges; then not; then not |
| U8 | `internal/meshbool`, `TestR0cac97af61156063` | hand-built `topo.Mesh`/`BoolMesh` operands (a box; a box whose top is split into two coplanar faces; a box with one corner bound raised, with and without a per-vertex record) | an edge between carrier planes reads as a line edge; the seam between the coplanar top faces reads as not straight; a faceted corner's `ρ` equals `√3·(w₁ + w₂)/sin φ_lo` and an analytic one's equals `β`; reach is the largest `ρ` |
| U9 | `internal/meshbool`, `TestR4cfd303cdb62eca6` | a prism with a sketch fillet tangent to a straight side | the tangent vertex's `β` is at least its distance from the record point (red without §2.1's reading) |

### 10.2 Root tests (`flush_contact_test.go`, package `decad`)

| ID | Function | Case | Expect |
|---|---|---|---|
| R1 | `TestR21c6069f5b663e33` | §1 row 2 in the five placements of union-face-merge R5 | flush check; 14 faces; volume `3200 + 4·(A + π/2)`, `A` the profile's polygon area above `z = 0`, within the bound |
| R2 | `TestRe9839205af992763` | R1 identity in an `ExactOnly` document | succeeds, 14 faces |
| R3 | `TestR93d43df922ab5175` | hull: R1's profile drawn on `y = -1`, extruded 9 toward +y, cut back by a box over `y ∈ [-3, 0]`; tongue: hull minus a block `x ∈ [-3,3]`, `y ∈ [3,3.5]`, `z ∈ [-0.5, 8]` (lower face flush on the foot tops at `z = -0.5`); host: Union of a prism drawn on `y = 0` (profile `x ∈ [-10,10]`, `z ∈ [-10,0]`, corner `(-10,-10)` rounded by a sketch fillet of radius 2) extruded 16 toward +y and a co-directional prism drawn on `y = 8` (profile `x ∈ [-10,10]`, `z ∈ [-10,-5]`) extruded 12 toward +y | the tongue's block moves by the smallest step, because its lower face and the foot tops cross within rounding (`agent-docs/gap-tolerance-design.md` §5.2, "Faces flush within rounding"); no `CodeGapShiftApplied` on the result; flush check on `y = 0`; volume equals `V(host) + V(tongue) − V(host ∩ tongue)` within the summed bounds (each read by decad) |
| R4 | `TestR2cd222ea96f94bfb` | R1's tool on `y = 2^-40` and on `y = 10^-3` | two faces on the two planes, no merged group, volume within bound |
| R5 | `TestR6143dedb8a828c40` | tool profile a circle of radius 1 about `(0, 0)` drawn flush, so its chords cross the host's edge `z = 0` | default document: `CodeGapShiftApplied`; `ExactOnly`: `BooleanUnsupportedContact` |
| R6 | `TestR4d4e23709fcc67e8` | R1's tool turned 37° about z and back (30° and back composes to the identity exactly) | `CodeGapShiftApplied`, no merged group |
| R7 | `TestR3673595cf363ca00` | R3's end Cut alone; then under `ExactOnly`; then the block 2^-40 higher | the smallest step, and `Verify` reports nothing; then no shift, no face on `z = -0.5` inside `y ∈ [3, 3.5]`, and the same volume within the bounds; then a thin slab remains (a face at `z = -0.5 + 2^-40`) |
| R8 | `TestRabe14c4e52618b12` | a chorded circular loft (two circles of radius 2, 3 apart along z) whose start cap states no displacement (`AxialDelta == 0`, `loftrecord.stateCapLevels`) and lies flush on a box face, the box overlapping the loft's foot (`z ∈ [0, 1]`) and its edge crossing the cap 0.5 from its centre | the cap reads as a carrier face and its rim edges as neither line nor straight (the walls are not planar), so the arc chords crossing the box edge refuse the pair: `CodeGapShiftApplied` as today; red without the `chordedLoftWall` exclusion (the pair is admitted) |
| R9 | `TestRc43fa0add8609a7d` | R1 identity | every result vertex the coplanar pass placed on the flush plane carries `β ≥` the tool cap facets' bound there; the exact R5 of union-face-merge keeps its bounds |
| R12 | `TestR66c16517e22225c5*` | a chamfered plug (cap circle radius 11.5) and a chamfered post (cap circle radius 1.0) whose axis lies 12.4 mm away at 0, 37 and 90 degrees, start caps flush on one plane, in an `ExactOnly` document; then, in a default document, a post at 90 degrees and a second one at 270 degrees after it | no `CodeGapShiftApplied`; volume equals both posts' `∫ π r(z)² dz` less their overlap, the circles' lens area integrated over the post's height, within the bound, after each join; red with the band route replaced by a refusal, with the zone's triangle test reduced to boxes (37°), and with rim windows the whole depth range |
| R11 | `TestRcd353895f4303c8e` | `ExactOnly`: a square tool on the frame through `z = 1e9`, extruded `nextafter(2, 0)`, its end cap held at the blank Loft's upper cap level while its record denotes a level `2^-52` lower; `Cut` | `ErrUnsupported` (the cap is no carrier face, §4.1); red without the `CapRecord` rule (a hole through the cap) |

### 10.3 API test (`apitest/flush_contact_test.go`)

| ID | Case | Expect |
|---|---|---|
| A1 | R1 identity through the public API | `Faces(Facing(-y)).Exactly(1)` is a `Plane`; no operation diagnostic; volume within bound |

### 10.4 Existing tests this changes

Tests that expect a gap shift, a `Faceted` face or a refusal for a flush pair of carrier faces flip to the flush
result; each flip is listed in the PR and must match §2. `TestR1868ab7e8a2d3ce0`'s seated `Union` stays refused: its two
bore rims coincide, so their chords are moving parts on each other's outline.

### 10.5 Consumer acceptance (gallery; not committed in decad)

With a `go.work` pointing at the decad checkout, the gallery's flag sliders build with no gap shift on the tongue's end
Cut or the tongue Union, and their stem chamfers build.

## 11. Documentation

| File | Change |
|---|---|
| `agent-docs/coplanar-contact-design.md` | §1 out-of-scope line, §4 "Positive face bound", §8 last bullets, §9 items 5–6: flush pairs per this design; §3.1 admission is `pairExact`; §3.3 the in-plane edge flush branch; §3.5 the flush bound; §6 the deferral's flush backing |
| `agent-docs/union-face-merge-design.md` | §2 "Plane-exact", §4.2 rule 3: the tag anchor; §7 "Exact-face reading"; §8 step 1; Q4 resolved |
| `agent-docs/interference-design.md` §5.2 | the deferral is backed by exact classification, a flush admission, or a refusal; Verify's measured interference reads flush pairs the same way |
| `agent-docs/faceted-vertex-bounds-design.md` §2 | the end correspondence of §4.2 as an invariant, with its producers |
| `internal/meshbool/tangency_gate.go` doc comment | the three backings |
| `agent-docs/missing-features.md` | the contact row narrows to pairs that are not flush |
| `docs/api.md` (lines 315–317) | under `ExactOnly`, a coplanar contact of faces with a positive bound is refused unless they are flush |
| `agent-docs/layout/design-docs.md`, `agent-docs/layout/booleans.md` | rows for this document and `internal/flushface/` |

## 12. Risks

| Risk | Effect | Mitigation |
|---|---|---|
| A test or consumer relied on the shifted result of a flush pair | different face count, tags and diagnostics | §10.4; counts are not contract (`api-design.md` §3) |
| §4.8 raises bounds of points on flush pairs | a later gate reads a larger bound | only flush pairs, which today shift by far more |
| The bounded replay evaluation gains a production caller | that caller refuses flush pairs the live pass admits | attach `FlushFaces` on the bounded attempt and its admission sites before wiring the caller (§2, "Live pass only") |
| Verify's measured interference now admits flush pairs | an `Intersect` of flush bodies reads the same as the Boolean | the same rule and proof (F5) |

## 13. Open questions

- **Q1. Read the planar record of a BRep mesh?** `brepbandmesh` records one, and the operand preparation reads it for
  vertex, facet and slab bounds (faceted-vertex-bounds §2.1). A (chosen): this rule does not read it; line edges cover
  straight rims. B: read it here too, which needs a case that line edges do not cover.
- **Q2. Read placed analytic bodies (`placedCarriers`) for flush pairs?** A (chosen): no; it runs only for a live
  `Intersect` and has no bounded reading. B: yes; gains quarter-turned analytic bodies; costs the replay reading.
  Recommendation: A.
- **Q3. Exact segment distance when boxes come within the pad but nothing crosses?** A (chosen): refuse. B: exact
  segment-to-segment distance; gains slanted moving parts near the other outline; costs exact arithmetic per pair.
  Recommendation: A until a case needs it.

## 14. Tasks

Each task is one PR, merged before the next, and passes the Module boundary gate: owning section of this design, input
class "coplanar planar faces of a mesh Boolean's two operands", no new root adapter.

### Task 1: Clearance kernel

- Files: `internal/flushface/clear.go`, `internal/flushface/clear_test.go`,
  `agent-docs/flush-contact-design.md`, `agent-docs/layout/design-docs.md`, `agent-docs/layout/booleans.md`.
- Work: §4.4. Tests U1–U6, `BenchmarkR7f08f2652f9426fd`.
- Depends on: nothing.
- Done when: `go test ./internal/flushface/` passes; `go test . -run '^TestRa94cbdf5051f9ef4$'` passes;
  `golangci-lint run ./...` is clean.

### Task 2: Face merge tag anchor

- Files: `internal/facemerge/merge.go`, `internal/facemerge/merge_test.go`, `agent-docs/union-face-merge-design.md`.
- Work: §5. Test U7.
- Depends on: Task 1 (for the design doc).
- Done when: `go test ./internal/facemerge/ && go test .` (run in CI) pass; lint clean.

### Task 3: Flush faces, live

- Files: `internal/booleaneval/chorded_loft_plane.go` (`chordedLoftWall`),
  `internal/meshbool/flush_faces.go` (new), `seat.go` (`carrierFacets`), `boolean_mesh.go` (`Flush` field,
  keep-side bound), `boolean_pair_cuts.go`, `coplanar_cover.go`, `tangency_gate.go` (doc comment);
  `internal/booleaneval/eval.go` (attach); root `flush_contact_test.go`; `apitest/flush_contact_test.go`;
  `.github/test-shards.txt`, `.github/test-shards-apitest.txt`; the §11 docs.
- Work: §4.1–§4.8 for the live pass. Tests U8, U9, R1–R9, A1, and every §10.4 flip.
- Depends on: Tasks 1, 2.
- Done when: `go test ./internal/meshbool/ ./internal/booleaneval/ ./internal/facemerge/ ./internal/flushface/`
  pass; `go test . ./apitest/` (run in CI) passes;
  `go test . ./apitest/ -run '^TestCI'` passes; lint clean; CI green.

