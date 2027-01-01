# Faceted Source Retention Design

A mesh Boolean result stores, for each of its faces, the analytic surface of
the operand face it came from. Without retention such a face reads `Faceted`, so a
filleted cube that a tilted tool drilled would report its six planes and four
blend cylinders as polygons. Each face that descends from one operand face
publishes that face's surface, and the readers that need an exact plane or a
bounded normal use it. Companion to
`agent-docs/evaluator-design.md` §9 (the mesh Boolean),
`agent-docs/faceted-vertex-bounds-design.md` ("vertex bounds §N": per-vertex
displacement) and `agent-docs/payload-verification-design.md` §5 ("payload §N": the
faceted boundary certificate this design supplies the source identity for).
"core §N" is `agent-docs/api-design.md`.

No public type changes. `Face.Surface()`, `Face.NormalAt`, selectors and the
body-relative stops give a tighter answer on faces that would read `Faceted` or be
refused without a retained tag (§6).

## 1. Problem

A 40×20×20 box with four lateral edges filleted at r=3, then the next operation.

| Row | Next operation | Path | Result faces |
|---|---|---|---|
| P1 | Cross-drill Ø8 tool, same placement (offset-plane sketch, `Symmetric`) | class B (general-boolean §3) | 11 faces: 6 `Plane`, 5 `Cylinder` |
| P2 | Same cross-drill, tool moved by `Transform` | mesh | every face `Faceted` |
| P3 | Same tool rotated 20° about z | mesh | 12 faces, all `Faceted` |
| P4 | `Fillet` of the four x-parallel cap edges | `Fillet` on the filleted prism | `ErrUnsupported` (brep-modify SB7: the end face is the blend cylinder) |

P1 shows the ideal: the part is still an analytic solid after a
drill, and a later hole or fillet is computed against the true cube. P3 shows
the loss without retention. Of its 12 faces, ten come from the filleted box and two from the
tool's exact `Cylinder`. `internal/facetedrecord/assemble.go` assigns
`surfacegeom.Faceted` to every face whose group has no `Surface`, so a group
that carries no tag loses its face's identity. `booleaneval.sourceGroup`
(`internal/booleaneval/eval_mesh.go`) fills the tag from the operand face (§3.1).

A face that reads `Faceted` costs a caller:

1. `Face.Surface()` is `Faceted`, `NormalAt` is `ErrUnsupported`, and
   `Facing`/`ParallelTo`-style selectors cannot read the plane normal of a
   flat face.
2. `ToFace`, `ToFaceAngular` and `MirrorFace` refuse a flat face that is
   `Faceted` (`internal/extent/to_face.go`, `mirror.go`).
3. Every later mesh Boolean treats an untouched plane or blend as the
   polygons the first Boolean left, with that Boolean's bounds.
4. Chains of modify operations cannot tell a flat untouched face from a
   curved one (P4 gives the refusal for a body that is one analytic fillet
   away from a clean route).

## 2. What a retained source claims

**Claim R.** Let group `g` be the facets that descend from operand face `F`
whose built surface is `T` (a `Plane`, `Cylinder`, `Cone`, `Sphere` or
`Torus`). Every point of the true result patch of `g` lies on `T`, and the
patch's outward normal at that point is `T`'s natural normal, negated when
`Reversed`.

Why it holds. The true result is the Boolean of the true operands, and its
boundary is made of pieces of the operands' boundaries. A piece of `F`
stays on `F`'s surface. The held mesh already relies on the same
correspondence: `MeshBound` is the distance from the true boundary to "the
held mesh's corresponding piece" (`facetedrecord.Payload.MeshBound`), and
payload §5.1 requires each held facet to map to one true patch. The
hidden-tangency refusals (payload §5.3) are what keep the correspondence
from flipping.

What Claim R does not say:

- The held facets of `g` lie on `T`. They lie within the face's `Faceted`
  displacement `δ_f` of the true patch, which lies on `T`.
- `T` is fitted to polygons. The surface comes from the operand face's
  recorded `Surface` at Boolean time. A `Faceted` operand face and a
  `NURBSSurface` face contribute no surface (§3.2). A face with a `Denoted`
  patch contributes its tag and carries the patch with it
  (`facetedrecord.SourceTag`), and its true patch lies on the surface the
  patch denotes. Provenance roles are never used to rebuild one (payload §5.2).
- `T` is the design intent. The operand's own displacement of what it
  denotes from its design intent is already inside `sourceBound`
  (payload §5.3) and enters the result through `δ_f`. Claim R takes `T` to be
  the surface the operand denotes for `F`. For a built face of an operand at
  the identity placement the group states no departure from it. A placed
  analytic operand's tag is a float image of that surface, and the group
  states how far it may lie off it (§3.5).

Residuals. A distance from a held vertex to `T`, computed from the vertex
floats and the recorded surface, is a computation on two known objects. It
bounds how far that facet sits from `T`. It never replaces `δ_f` as the
statement of how far the facet is from the true patch, and it never admits an
input (CLAUDE.md, "may only FALSIFY"): `T` is trusted because the operand
recorded it, not because the polygons happen to sit near it.

## 3. The record

### 3.1 What a group carries

`booleaneval.sourceGroup` (`internal/booleaneval/eval_mesh.go`) fills each `facetedrecord.Group` from its operand face:

| Field | Value |
|---|---|
| `Surface` | the operand face's surface when §3.2 admits it, else nil |
| `Retained` | true when `Surface` came from an operand face; a structural builder's authenticated tag leaves it false, except a sector join under a `ChargedSide` certificate and its bore (`agent-docs/revolve-loft-design.md`, "Source admission"), which copy the operand faces' tags |
| `Structural` | true on the groups of such a sector join and its bore, whose builder authenticated the `Surface` too; a face A4 declines then keeps the `Surface` as an unretained tag (§3.2) |
| `Reversed` | the operand face's `Reversed`, flipped for the faces of the subtracted operand of a `Cut` |
| `NormalBound` | the tag's own departure `ε_F`: zero for a built face of an operand at the identity placement, the placement charge of §3.5 for a built face of a placed one, the operand's `TagDeparture` for a retained one, the operand's own `NormalBound` for a denoted face (§3.3) |
| `Denoted` | the operand face's denoted patch, when it has one |
| `CapRecord`, `AxialDelta`, `HasAxialDelta` | for a `Plane` group, the operand face's. A Boolean of unmoved operands leaves each plane where it is, so the exact-plane record transfers verbatim; a plane the shifted retry translates or a float placement moves keeps a displacement stated with no record and drops one stated against a record with the record; a similarity scales a displacement stated with no record by `|s|`; an exact rotation copy keeps it for a plane the rotation maps onto itself (retained-modify-reach §6). For a `Cylinder` group, the operand face's `AxialDelta`, the charge of a wall a retained edge blend kept (retained-edge-blend §6.1, "Publishing a charged wall"): a Boolean, the shifted retry, a placement and an exact rotation copy keep it with the tag, and a similarity scales it |
| `Source` | an immutable `SourcePatch`: the operand body's `Origin.Producer`, the operand position, the face's ordinal in `topobuild.Faces`, and `Parent`, the operand face's own record when it is faceted (nil for a built face). It rides every group of a moved operand on the shifted retry, including one that keeps no tag. It traces origin only: no admission rule, bound or reader consults it |

On the shifted retry (`agent-docs/gap-tolerance-design.md` §5.2) the second
operand's pieces may move. A face of a piece translated by `s` takes its tag
translated by `s`, charged as a placement by that translation (§3.4), with
`ε_F` kept. A face of a grown piece, a face whose facets lie in several pieces,
a denoted patch and a `Cone` keep no tag. A face of a piece that does not move
keeps the fields above.

`Union` and `Intersect` keep both operands' orientations; `Cut` keeps the
target's and flips the tool's, because the tool's natural normal points into
the result. A second-generation Boolean reads the same fields from the
operand's face, so a tag survives a chain.

### 3.2 Admission

A group takes the tag only when all of these hold; a group that fails stays
`Faceted`, and the Boolean does not refuse.

| # | Condition | Why |
|---|---|---|
| A1 | The operand face's surface is `Plane`, `Cylinder`, `Cone`, `Sphere` or `Torus` | Each has a normal whose sensitivity to a displaced point reads from its radii and, for a cone, its axial range (§3.3) |
| A2 | A built operand face with no denoted patch has `NormalBound == 0`, or is a flat patch that Claim F bounds; a retained face or a face with a denoted patch is admitted | A built face with a stated tilt (a ruled chamfer band's cone, a tilted-frame cylinder) departs from its tag by more than the tilt, so its tag is not its geometry. A flat patch (`topo.Face.FlatPatch`) is the exception: its true patch is planar, so the tilt and Claim F's extent say where it is, and the group keeps the tag as an oblique plane with `NormalBound` the tilt and `ExtentDelta` the extent, the form charged-window-chamfer §2.2 gives a stacked view's oblique wall. A denoted patch proves the normal against the surface it denotes, which the result's patch still lies on, so the group carries the patch and `NormalAt` keeps judging against it |
| A3 | A patch with no loop is a `Sphere` or `Torus` and the body's only face | A loop-less face is a closed surface. `AuditSolidBoundary` (`internal/boundaryaudit/audit.go`) accepts a retained one on the audited closed mesh, as it does a one-face `Faceted` image |
| A4 | After assembly, `2·δ_f / R < 1` for a curved group (§3.3) | Past that the normal bound is the trivial 2 and the tag says nothing a reader can use. A `Cone` group that states the bound 2 already, as the scaled image of a cone that reaches its axis does, keeps its tag |
| A5 | The operand face is not already `Faceted` with no retained tag | Nothing to carry |

**Claim F (a flat patch's extent).** A route-L chamfer band's flat patch (`internal/capblend`, modify-reach §8) states
`FlatPatch`: its true patch lies in one plane `P*`, the region its one loop's true counterpart bounds, each true vertex
within its vertex's `Bound` and each true edge no longer than its edge's `Length + LengthBound`, and `P*`'s unit
normal lies within `NormalBound` of the tag's (the stamp is the ruled patch's departure from the tag plus its turn from
the denoted patch, so the triangle inequality bounds the denoted normal against the tag; the flag is set only while
the stamp is a sum of proven terms, below its cap). Write `θ = min(1, NormalBound)`, `P = Σ (Length + LengthBound)`
over the loop's edges and `d_v = dist(v, T) + Bound(v)` for each vertex `v`, `T` the tag plane. Then every point of
the true patch lies within `E = min_v d_v + θ·P/2` of `T` (`facetedrecord.FlatPatchExtent`).

*Proof.* Two unit normals at a distance `s` make an angle whose sine is at most `min(1, s)`, so the distance to `T`,
restricted to `P*`, is an affine function whose gradient has length at most `θ`. Its largest value over the planar
region lies on the region's boundary, the true loop, a closed curve of length at most `P`. Every point `q` of that
curve lies within `P/2` of the true vertex `v*` of any `v`, along the curve and so in space, and
`dist(q, T) ≤ dist(v*, T) + θ·P/2 ≤ d_v + θ·P/2`. ∎

`dist(v, T)` is read exactly, in dyadic arithmetic, from the held position and `T`'s frame normal and origin, and
every sum and product rounds up. The result's patch is a piece of the true operand patch, so `E` bounds it too, and
§11's slab and every reader of charged-window-chamfer §4 read the group as they read an oblique wall. A flat patch's
face that fails any premise (a stamp at its cap, two loops, a length or bound that is not finite) keeps no tag.

A4 is evaluated per built face, not per group: the group's patches may carry
different `δ_f`. A patch that fails it reads `Faceted`, and the group's other
patches keep their tag. A patch of a `Structural` group that fails it, such as a
shaft's conical tip that reaches its apex, keeps the `Surface` with
`RetainedTag` false: the structural builder proved that surface for the patch
without reading the held displacement, so `NormalAt` answers for it.

### 3.3 The face normal bound

`assemble.go` already computes `δ_f`, the largest facet bound over a built
face (`facetproof.FaceProofs`). For a retained face it sets

```
NormalBound_f = ε_F + L_T(δ_f)      (no denoted patch)
HeldNormalBound_f = L_T(δ_f)        (denoted patch; NormalAt adds it to the denoted proof)

L_plane    = 0
L_cylinder = L_sphere = 2·δ_f / R
L_cone     = cos(α) · 2·δ_f / ρ_min
L_torus    = 2·δ_f · (1 + 2M / (M − m)) / m
```

`ρ_min` is a lower bound on the distance from the cone's axis of every true
point of the patch. A cone's radius grows linearly along its axis, so it is
the radius at the lowest axial coordinate a true point can have: the lowest
held vertex coordinate less `δ_f`, less the rounding of the arithmetic. A
patch that may reach the apex has no bound and reads `Faceted`. The torus
uses `ρ ≥ M − m` for every true point, with `M` the major and `m` the minor
radius, and a torus with `M ≤ m` reads `Faceted`. The tube centre of a torus
point moves with its radial direction, which is where the factor
`1 + 2M / (M − m)` comes from. Every term is capped at 2 and rounds upward,
and A4 declines the face once the term reaches 1.

`ε_F` is zero for a built face of an operand at the identity placement, the
placement charge of §3.5 for a built face of a placed one, and `TagDeparture`
for a retained one, so a second-generation Boolean recomputes the held term against its own `δ_f`
instead of adding the previous one. The cylinder and sphere term follows
from `|a/|a| − b/|b|| ≤ 2|a−b| / max(|a|,|b|)` applied to the radial parts
of a held point `p` and its nearest true point `q`: `|p−q| ≤ δ_f`, the
radial map is 1-Lipschitz, and `q`'s radial part has length `R`. Both terms
round upward through `proofbound`. `NormalAt` adds the tag's own arithmetic
allowance, as it does for every analytic variant
(`internal/topobuild/normal.go`).

### 3.4 Placement

`Transform` and `Copy` carry the tag to its float image
(`surfaceplace.TransformSurface`), and so does the shifted Boolean retry for a
piece of its second operand translated by the shift (§3.1). A retained `Plane`, `Cylinder`, `Sphere` or
`Torus` group keeps its departure `ε_F` and adds the departure of the float
image from the exact image of the tag under the placement
(`facetedrecord.PlacedTagDeparture`). The held term of §3.3 is then recomputed
against the placed mesh's own `δ_f`, as for any Boolean result. A group that
is not retained, a retained `Cone`, a placement whose orthonormality defect
`e` exceeds `10⁻³`, and a displacement that reaches A4 keep the bound of 2.
An exact rotation copy keeps a `Cone` group verbatim, with its denoted wall,
when the rotation fixes the denoted axis (`shared-cone-join-design.md` §6).

Let the placement be the linear map `B` and the translation `t`, read as exact
rationals, with orthonormality defect `e` (`massmoment.MapCharge.Stretch`).

- **Plane.** `(B·U)×(B·V) = det(B)·B⁻ᵀ(U×V)`, so the exact image of the tag
  lies on the true normal's line. Only the rounding of the moved frame vectors
  remains. With `a` the largest distance of a moved vector from `B` applied to
  it, the crossed normal moves by under `3a`, and normalising by a length of at
  least 0.99 gives under `7a`. The charge is `8a + 4e + P`, with `P` the
  distance of the moved origin from the exact image of the origin. `4e` and `P`
  are not needed by the normal; they keep a zero bound meaning "the tag is the
  exact image plane", which `MirrorFace` reads (§4). When `a = 0` and `e = 0`
  the moved frame vectors are the exact images under an exactly orthogonal map,
  so the moved plane is parallel to the exact image plane, and `P` is only the
  component of the origin's gap along the normal `U × V`, computed in exact
  rationals (`offsetAlong`). A rounding within the plane leaves `P = 0`. No
  reader of a retained plane needs the frame origin itself: `MirrorFace`
  reflects across the plane (`r3.Reflection`), `ToFace` reads the `CapRecord`,
  and the edge rules, the blends and the slab bound read the plane. §3.5 states
  when a plane with a coordinate-axis normal is charged zero although `a > 0`.
- **Cylinder, Sphere, Torus.** The true normal is `B⁻ᵀn` and the tag's is
  `B·n`. Their difference `B⁻ᵀ(I − BᵀB)n` has length at most `e/σ`, with
  `σ² ≥ 1 − e`, so the unit normals differ by at most `2e/σ² ≤ 4e`. The tag
  surface sits away from the true image by at most `P` for the origin, plus
  `(a + 2e)·D` for the moved axis and the stretch, where `D` bounds the
  distance from the tag's origin to any true point (the farthest held vertex
  plus the mesh bound and the largest vertex bound). The charge is `4e` plus
  the held term of §3.3 at twice that displacement. For a `Cylinder` with
  `a = 0` and `e = 0` the moved axis is the exact image, and `P` is only the
  component of the origin's gap across the axis: a cylinder shifted along its
  axis is the same cylinder. A `Sphere` or `Torus` keeps the whole `P`.

A translation or a signed permutation has `e = 0` and `a = 0`, so the charge is
the part of the origin's rounding that moves the surface. A tag whose moved origin is the exact rational
image adds nothing: `P = 0`, and the held term of §3.3 at a zero displacement
is exactly zero (`HeldNormalTerm` takes no upward rounding step for a zero
displacement). The `CapRecord` follows the placement already, because the
placed plane is the record's image.

### 3.5 Placed analytic operands

An analytic operand whose payload carries a placement (its accumulated
`Transform` is not the identity) denotes its record carried through that
placement, read as exact rationals. Its built faces hold the float result of
that lift. A tool whose bore is at `x = 28`, moved by `36 + 2^-47`, denotes the
bore at `64 + 2^-47` and holds `64`. The operand's vertices charge that
rounding (`agent-docs/evaluator-design.md` §8), so `δ_f` covers the held facets.
The face states nothing about its tag, so the Boolean charges it here.

`booleaneval` rebuilds the operand from its record at the identity placement,
in a scratch document (`unplacedTwin`), and pairs its faces with the
placed body's by position in `topobuild.Faces`. Each built face's tag is
charged against the exact image of its twin's tag under the placement
(`placedOperandDepartures`, `facetedrecord.PlacedBuiltDeparture`), and the
group's `NormalBound` adds the charge.

| Twin tag | Charge |
|---|---|
| `Plane` | §3.4's `8a + 4e + P`, `P` the gap along the normal when `a = e = 0`. A build under a reflection swaps the frame's axes to keep the outward normal, so the frame is read with its axes swapped where that is nearer the image: both frames span one plane |
| `Cylinder`, `Sphere`, `Torus` with the twin's radii | §3.4's `4e` plus the held term at twice `P + (a + 2e)·D`, a `Cylinder`'s `P` the gap across the axis when `a = e = 0`. `D` bounds the distance from the twin's origin to a true point: a true point lies within `far` of the placed origin (the placed mesh's farthest vertex plus `tagReach`), that origin lies within `P` of the exact image, and the inverse map stretches by at most 2, so `D ≤ 2·(far + P)` |
| `Cone` | zero when the placed tag is its exact image under an exactly orthonormal map, otherwise no bound. A shift along the axis moves the apex, so the whole origin must map exactly |
| another variant, different radii, or a failed rebuild | no bound |

The charge is zero exactly when the placed tag is the exact image surface: a
translation whose sums are exact floats, or one whose rounding stays within a
plane or along a cylinder's axis. A `Plane` with a coordinate-axis normal is
also charged zero when the placed tag is the exact image plane: in exact
rationals, `(B·U)×(B·V)` is parallel to the placed `U × V` and the image of the
origin lies on the placed plane (`samePlaneImage`). A turn about the plane's
normal is the usual case: it rounds `U` and `V` within the plane, so a circle on
that plane is still published. This also needs proof that the source tag is the
true plane: the face's `CapRecord` must give an exact plane that holds the tag
frame (`TagOnCapPlane`). A producer rounds a tag's origin, so a zero
`AxialDelta`, which is relative to the record, does not prove it. A face with no
record keeps the charge. A translation whose sum moves the surface
charges that rounding. Any other rotation charges `e` and `a`: no float basis is
exactly orthonormal except a signed permutation, and `r3.RotationAround` never
builds one, because `cos(π/2)` of the float `π/2` is about `6.1·10⁻¹⁷`, not 0.
`r3.FromBasis` with signed unit axes builds an exact quarter turn. A face with no bound keeps its provenance and no tag. A charged
tag reads as departed everywhere a `TagDeparture` gates: its curved rims keep
`FacetedCurve` (§10.1 E12), a retained blend refuses it (SR1), the trim lift
refuses it (L2), `ToFace` and `MirrorFace` refuse its plane (§4) and its plane facets keep
`β` (§11). `ToFace` refuses a charged cap even where its `CapRecord`, which the
stop reads, is exact, because its gate reads `NormalBound`, which does not
tell an offset from a tilt. A faceted operand states its own departure (§3.4), and a face with a
denoted patch is judged against the patch (E12), so neither is charged here.
The rebuild costs one evaluation of the operand's record per mesh Boolean
whose operand is placed and not faceted; `Evaluate` keeps it across the
shifted retry's attempts.

The lift at the identity placement is not charged. A face built on a frame
that is not exactly orthonormal, or whose lift rounds at the identity
placement, states a zero departure.

### 3.6 The plane-and-circle record

`topo.PlaneRim{O, N, C, R, Side}` (`topo.Face.PlaneRim`, `facetedrecord.Group.PlaneRim`) states two claims about a
face's true patch. `O`, `N`, `C` and `R` are floats read as exact rationals.

- **Claim P.** Every point the true patch shares with the plane `P = {x : (x - O)·N = 0}` lies on the circle in `P` with
  centre `C` and radius `R`. `C` lies in `P` exactly and `N` is not zero.
- **Claim S.** `Side` is +1 or -1, the sign of `(x - O)·N` on the closed half-space that holds the whole true patch, or
  0 when the record states no side.
- **Claim C.** `K` and `H`, zero when stated by no one. When `H > 0` and `Side` is not zero, every point of the true
  patch at depth `0 <= t <= H` from `P` on side `Side` (`t = Side (x - O)·N / |N|`) lies on the cone `rho = R + K t`,
  `rho` the distance from the axis through `C` along `N`. `N` is exactly a unit vector whenever a record states it. A
  record with side 0 reads no Claim C.
- **Bound.** `Bound` is a distance in millimetres, at least zero, zero for the exact claims above. When it is positive,
  Claim P reads that every point the true patch shares with `P` lies within `Bound` of the circle `(C, R)`, and Claim C
  that every point at depth `0 <= t <= H` lies within `Bound`, radially, of the cone `rho = R + K t`. The `capblend` band
  requires a zero curve bound and states `Bound` 0.

Both are properties of the true patch, so every subset of the patch keeps them. A carry is sound exactly when the
receiving group's true patch is part of the source group's. Nothing reads a held edge, a neighbour or a curve bound to
decide either claim. No reader consumes the record yet.

**Producer.** A `capblend` chamfer band over a whole circle states it. The band's cap directrix is a whole-circle cap
edge (`wholeCircleEdge`) with `CurveBounded` and `CurveBound == 0`, and the cap face has an exact plane
(`capplane.OfFace`) that its tag frame holds exactly. `CurveBound == 0` is a sum of proven terms that are all zero
(`prismrecord.CircleCurveBound`), so the held circle is the denoted cap directrix. The band runs from that directrix at
the cap level to the side directrix at the side level, and every other point lies strictly between the two levels.
`P` is the tag plane, `C` and `R` are the cap edge's held circle (its centre must lie in `P` and its axis along `N`,
both exactly), and `Side` is the body's side of the cap plane. A draft band, a cap edge that is not a whole circle, a
nonzero curve bound or a failed exact check gives no record and refuses nothing.

The band also states Claim C when its side directrix is a whole circle with a zero curve bound on the same axis: the
denoted band is then the ruled cone between two exact coaxial circles, `K = (sideRadius - capRadius) / level` and `H` the
level difference along `N` toward the body, both floats equal to the exact values.

**Cutter producer.** The arc's cap edge must state a finite curve bound: the true arc lies within `CurveBound` of the
held one, the cap arc and the wall sharing one held radius. Each certified cell states `Bound` as twice that bound,
rounded up, and every distance test of the certificate (the cap domain, the wedge, the other pieces, the clips) reads
the cell's box widened by it. The interior cells of a partial-loop chamfer's cutter state `R = R_w -/+ d`, `K = -/+ 1` and the
deepest passing `H`, with side 0, on a prism receiver (agent-docs/modify-design.md Part R §8.3.2). `cutterMesh` returns the
record index of each triangle, `brepmodify.Hooks.MeshSolid` passes it with the record table (`brepmodify.MeshRims`), and
the mesh conversion gives a plane group a record only when every triangle of the group names the same one. The
chamfer's Cut gives the result groups that carry a record with side 0 the side `Side` of the receiver's cap plane, since
the Cut result lies in the closure of an analytic prism at the identity placement.

**Carries.**

| Site | Rule |
|---|---|
| `booleaneval.sourceGroup` | Copies the operand face's record to its group on an attempt that is not shifted, not a fixed tool, not replayed, whose mesher stands no moved copy in for an operand (`movedCopyMesher`), and whose operand is not placed (`planeRimCarried`). A kept facet descends from a facet of the operand face, so the group covers part of it. A seated Union (`booleandispatch.seatedUnion`) clears every group's record. `View` and the shifted-attempt snapshot carry none |
| `facetedrecord` assembly | Copies the group's record to `topo.Face.PlaneRim`, except in a bounded replay |
| `facemerge` | A merged group carries none |
| `retainedblend` | `build` keeps a group's record only when every output facet of the group is a bit-identical copy of an input facet of the same group (`keepPlaneRims`). A group with a moved, trimmed, split or reversed facet drops it, and a blend's own group carries none. A rewrite that does not go through `build` drops every record, and `publishChargedWalls` keeps them because it leaves the mesh unchanged |
| the other rewrites of a faceted payload | `native_rim_surface`, `rimextension`, `trimrebuild` and the prism boss shell drop every record |
| placement, exact rotation, similarity | Drop. The record states the unplaced circle and plane |

### 3.7 The true plane of a rounded tag

A tag's frame is a float frame. A wall of a prism along the direction `(1, 3)` gets the rounded unit vector, so the
plane of the tag is turned from the plane the sketch records by a rounding, and `NormalBound` is zero all the same: it
states departures from the tag, and the tag states none from the record. A reader that measures from the plane itself
reads `topo.TruePlane`, carried by `Group.TruePlane` and `topo.Face.TruePlane`.

**Statement.** A `TruePlane` says one of three things:

- **Exact.** The plane of the tag is the true plane.
- **Through three corners.** Three held points with bounds. The one true plane passes through a point of each ball.
- **Unproven** (`NoTruePlane`). The face is merged from parts that are not proven to share one true plane, or its true boundary may leave its
  plane beside a seated Revolve. Every reader refuses it.

The first two name one tag and say nothing of another one. The third holds for the face whatever tag it has. A `TruePlane` is
never changed, so any number of groups and faces hold one.

**Producer.** `prismrecord.Payload.StateWallPlane` writes Exact on a straight wall with a rounded corner when the wall's tag
holds the recorded plane exactly (`HoldsWall`): the plane through the images of both ends of the recorded line, along the image of
the frame's normal, with frame and placement read as exact numbers. Every piece of a wall over several recorded lines must pass. A
section displacement above 0 states nothing. The prism and stacked builders, the builders that use their walls, and
`breprecord` call it. A composite sweep of an exact path also has it state the walls of the first straight run whose corners are
all exact: the joined mesh gives the corners at the following bend their bounds, so those corners alone no longer prove the plane. A wall at `x = 0.1` whose corners are rounded along the wall and in height keeps its exact plane this way.
So does a block 8.1 high on the plane `z = 10`, whose upper corners are rounded since `10 + 8.1` is no float: when a slope cuts its
top off and it joins the block below, its walls merge by their tag alone, and only this statement proves them.

`facetedrecord.SourceTruePlane` writes the rest when a mesh Boolean copies a retained `Plane` tag from an operand face
(§3.1). The first row that fits decides.

| Operand face | Statement |
|---|---|
| It carries one for its tag, or is unproven | handed on |
| The group states a departure from its tag | none (see *The plane for the area*) |
| Its feature built it, and its `CapRecord` denotes the plane of the tag exactly | Exact, whatever corners the cap has |
| Its feature built it | Exact when the corners fix a plane, every one has bound 0 and every one lies in the tag's plane, all in exact arithmetic; else three of its corners |
| It is retained and carries none, as a retained chamfer's plane does | none; a reader reads the face's own corners (`facetedrecord.FaceTruePlane`) |

A corner near the tag proves nothing: a corner with a bound of its own never gives an exact statement. Corners fix a plane
when three of them lie on no common line. The one corner of a disk or the two of a half disk fix none, so without a
`CapRecord` such a face states nothing.

**The drawn plane.** Corner balls do not tell on which side of the tag the true plane lies. So `StateWallPlane` also states
`topo.DrawnPlane`, the recorded plane as exact numbers, on a wall of one recorded line that fails `HoldsWall`. The face
keeps it in `FaceTruth.Drawn`. `SourceTruePlane` hands it on beside the three corners, and a move maps it exactly. It is
worked out at each read, from the record's numbers, which the body digest covers. Only `agent-docs/coplanar-contact-design.md` §20.4 reads it.

**The plane for the area.** A turned prism wall states a departure for the rounding of its placed frame alone, and its own
corners still fix its true plane. `Group.AreaPlane` and `topo.FaceTruth.AreaPlane` hold them (`SourceAreaPlane`), and a
move and a scale map them as they map a `TruePlane`. The area bound (`agent-docs/faceted-vertex-bounds-design.md` §4.2) and
the flat sheets of a shifted Boolean (`agent-docs/evaluator-design.md` §9) read them. The contact gates read only an exact
statement (§11, "Turned plane"). As a `TruePlane` three corners would
also reach the contact gates, where they change which attempt a Boolean takes and double some mesh bounds. A result face's
own corners do not replace them: after a cut most of them are rim points with wide bounds.

**Choice of the corners.** `facetedrecord.CornersApart` takes the first corner of the face's walk, the one farthest from
it and the one farthest from the line through both, and the earlier of equals. The order of the walk is part of the body,
so one body gives one choice. Corners that all lie on one line give no statement, and a reader refuses the face. Corners
nearly on one line give a wide enclosure; when the bounds leave the normal or its side open, the reader refuses.

**One plane for each face.** Three corners fix the plane only of a face whose true piece is planar.

| Maker of the tag | Why its face has one plane |
|---|---|
| Prism, draft, sweep and stacked walls over a line | the wall is ruled from one line along one direction |
| Caps, patches and section caps | the face lies in the plane of one section |
| A loft triangle, a band's flat patch | three corners; a patch that leaves its plane states a departure and gives no statement |
| An all-edge chamfer, a retained chamfer | the chamfer plane holds both trim lines |
| A shell's cavity face | the offset of one plane; it gives a statement only when its tag holds that plane exactly. With a departure above 0 it carries none, and a reader that asks gets the corners |
| A merged face | only when its members are proven to share one: see below |

**Merged faces.** `facemerge` joins faces whose held facets lie in one exact plane `H`. A member with a zero-bound facet has `H` as
its true plane. A member that only its tag anchors may have another: cut points with bounds can lie on a rounded tag exactly, and a
move too small for the floats leaves every tag, corner and bound as it was. Equal floats therefore prove nothing.
`facemerge.mergedTruePlane` takes the first row that fits.

| Proof that the members share one true plane | Statement of the merged face |
|---|---|
| Each member has a plane tag and a zero-bound facet, or no rounded corner at all, or states its tag, which holds all its vertices, as Exact. Then `H` is the true plane of each | Exact when the donor's tag is `H`, else three held corners with bound 0 |
| All members carry the same `TruePlane` record, so they descend from one operand face that no move parted | that record |
| The `CapRecord`s of all members denote one plane in rational arithmetic (`capplane`), at the denoted level | the donor's |
| None of these | `NoTruePlane` |

An unproven member leaves the merged face unproven, since its facet or its `CapRecord` speaks for one of its parts. Every merged
face with a plane tag carries a statement, beside a departure too, and the next Boolean hands it on. A merge whose members have no
plane tag has no tag to state a plane for: it keeps the mark of an unproven member, and else it states nothing.

Why one exact facet speaks for all of a member with a plane tag: a member is what is left of one operand face, and a maker tags a face
only when its true piece lies in one plane. Two makers tag a face joined from several. `loftcylinder.TagCaps` does it for caps whose prisms have
equal levels and no displacement, and a bridged cap loses its tag. `facemerge` does it, and each such merge states one proven plane or
`NoTruePlane`. That mark outlives every move, scale, lost tag, stitched copy and further merge. So a tagged member without
the mark has one true plane, also when an earlier Boolean made it, and three of its points with bound 0 fix it.

A member without a tag may be joined from several faces: `loftdirect` puts both triangles of a flat wall
into one group, and `facemerge` joins faces without a tag. It needs bound 0 at every corner of its facets, which then show the plane one by one.

Why one record means one plane: a `TruePlane` is made for one face. The assembly of a Boolean and the rewrites that keep a face in place
copy the pointer with the tag. Every map other than the identity writes a new statement or none, however small it is, and the mark, which does
pass through a move, proves nothing.

**Merges that stay unproven.** No public body is known that reaches one. A Union without a shift needs exact planes on every side of the
contact, and a Union with a shift merges nothing. A rounded tag alone does not leave a merge unproven, since a shared record or equal exact
caps speak for it. By reading, no such row may fit, and a member would have to be held by its tag alone and be one of: a wall
whose tag is not the recorded plane, such as one along `(1, 3)`, with every vertex on the tag exactly; a chamfer, a draft wall or a band patch with
rounded corners; a cap whose denoted level is not that of the other cap, as `0.1 + 10` is not `10.1`; a wall of a displaced section. Or it has no tag and some rounded corner.

**Carries.**

| Site | Rule |
|---|---|
| `facetedrecord` assembly | copies the group's statement to the face |
| a bounded replay, a scale without a stated tag image, a lost tag | nothing stays, and the moved corners speak for the one plane |
| every carry of `NoTruePlane`, also where the face loses its tag | it stays (`TruePlane.Untagged`) |
| placement, exact rotation, similarity, the shifted retry | Exact stays when the map carries the plane of the tag exactly onto the new tag, else nothing stays and the moved corners speak. Corners take the exact map; their bounds take its stretch and the rounding of the new coordinates. Each move writes a new statement, so faces moved apart never share one |
| `retainedblend`, `trimrebuild` and the other rewrites | an untouched group keeps its statement with its tag |
| `stitchrecord` and `patchchain` copies | only `NoTruePlane` stays: the copy has no retained tag |
| a Union on a seated Revolve's clipped record (coplanar-contact §29.4) | `NoTruePlane` on each prism wall the removed part passes and on the cap that closes the clip. Every other group keeps its statement |

**Reader.** The closed shell (trim-graph Component 6) reads it. So does the check of a built Boolean in `Verify`, for the
planes of two close flat faces (`agent-docs/evaluator-design.md` §9, "Source planes a small gap apart"). `NormalAt`, §11's slab bound and `MirrorFace` read the
tag and do not read it.

**A rounded cylinder.** `Group.TrueCylinder` and `topo.FaceTruth.Cylinder` do the same for a `Cylinder` tag whose radius a
stacked BRep rebuilt from its wall's first vertex: they name the tag and the drawn cylinder the true patch lies on. A mesh
Boolean of such a BRep states it (`booleandispatch.stateOperandCylinders`), `SourceTag` copies it, and `placedTrueCylinder`
keeps it where tag and cylinder both map with no rounding. The published surface stays the tag. Only the view that joins the
pieces of one wall reads it (`joinedwall.OfRetained`, modify-design Part B §2.3).

### 3.8 The exact wall under a face

A group keeps its tag only while the held facets prove a normal on it. The surface itself stays true after that, and the
corners of a later Boolean's rim need it. `Group.TrueWall` and `topo.FaceTruth.Wall` state it apart from the tag:
the true patch lies within `Delta` of `Surface` or `Twist`, and it meets each plane in `Rims` within the rim's `Delta` of a
stated curve. It proves nothing about the held facets. No published reading, admission rule or slab reads it, and only
`booleaneval.groupSurface` does.

| Step | What happens |
|---|---|
| a built face with an exact curved tag | `sourceGroup` states the tag (`exactWall`) |
| a built cylinder, sphere or torus that a placement moved | the moved tag, with a quarter of the placement's departure times the radius as `Delta` (`placedWall`) |
| a wall of a straight twisted sweep, and its caps | the builder states them (`twistsweep.stateTwistWalls`) |
| a wall of a loft of lines and arcs between parallel planes | the builder states the section curves (`loftrecord.stateWallRims`) |
| a further Boolean, and a copy in place | it stays |
| a placement, exact rotation, similarity or gap shift that moves the face, and a displaced wall | it is dropped |

**The wall for the area.** A placement, an exact rotation and a gap shift keep the cylinder under a retained tag as
`Group.AreaWall` and `topo.FaceTruth.AreaWall` (`PlacedAreaWall`). Each adds a quarter of the departure it charges (§3.4)
times the radius to `Delta`, for that departure is at least `4/R` times how far the tag comes off the true patch. The map
stretches the old distance too, by less than its defect `e`, and the departure is at least `4e`: so the old `Delta` also
grows by the departure times itself. Only the
area bound (`agent-docs/faceted-vertex-bounds-design.md` §4.2, "By its wall") reads it, so no rim corner or contact gate
changes. A similarity and a displaced wall drop it.

## 4. Readers

The existing readers fall into three groups. Each row says what the reader
does with a retained tag; the audit in §7 keeps the table complete.

| Reader | Reads | With a retained tag |
|---|---|---|
| `Face.Surface()`, `surfacegeom.SurfaceTypeName`, `decadtest` formatting | the tag | reports `Plane`/`Cylinder`/`Sphere` instead of `Faceted`; examples and tests that print the kind use the retained kind (§8) |
| `Face.NormalAt` | tag + `NormalBound` | answers with the bound of §3.3 instead of `ErrUnsupported` |
| `internal/selectorquery/topo_views.go` planar and cylindrical views | the tag | a flat retained face matches `Facing`/`ParallelTo` by its plane normal, signed by `Reversed` |
| `internal/extent/to_face.go`, `angular_stop.go` | `Plane`, `NormalBound == 0`, `CapRecord`, `HasAxialDelta` | admits a retained `Plane` whose group carried `CapRecord` and `NormalBound == 0`; a float-placed or scaled body drops the record, so it refuses as before; an exact rotation copy keeps it on a plane the rotation fixes (a cap normal to a rotation about z) |
| `mirror.go` `resolveMirrorFace` | `Plane` | mirrors across a retained `Plane` with `NormalBound == 0`; a placed body's tag is a float image and keeps refusing |
| `Face.isPlanar` | `Plane` or `HeldPlanar` | unchanged; both stay true |
| `internal/contactfaceted/floor.go` `AxisSupportAtPose` | `HeldPlanar && Kind == Faceted` | **must change.** The predicate drops every retained plane from the support proof. It becomes `HeldPlanar && face is held geometry`, where a new `topo.Face.RetainedTag` flag marks a tag on a faceted payload (§5) |
| `internal/contactbox/`, `internal/contactround/`, `internal/contactruling/`, `internal/contactruling/placed/` | `Surface.(Plane/Cylinder/Sphere)` | gated by payload class (`prismPayload`, source cylinder) before they read a face; a faceted payload never reaches them. §7 pins this |
| `internal/clearance/stitch_carriers.go`, `internal/stackedrecord/mesh.go` | `Plane` | gated by `stitchPayload` / `stackedPrismPayload`; unreachable from a faceted payload |
| `export/step_analytic.go` `supportsAnalyticSTEP` | `Plane`/`Cylinder` plus each loop's edge curves | a retained face's edges are `FacetedCurve`, which the loop check refuses, so the whole body takes the faceted writer |
| `section.go` cardinal cone section | two faces, one `Cone`, one `Plane` | also requires the revolve payload record; a faceted payload never matches |
| `internal/boundaryaudit/audit.go` | `KindFaceted` for one-face loop-less images | a retained loop-less `Sphere` or `Torus` takes the same proof (A3) |

A reader that treats `Surface()` as the built geometry of a face's loops
(exact polygons in the plane, exact circle for a rim) is gated by payload
class and must stay so. `RetainedTag` is the one flag a reader may test when
it has to tell "tag that is the face's built geometry" from "tag on a face
whose geometry is held polygons".

## 5. Topology flag

`topo.Face` gains `RetainedTag bool`. `assemble.go` sets it on every face it
builds from a group that carries a `Surface`. `Reversed`, `NormalBound`,
`CapRecord` and `HasAxialDelta` already exist on `topo.Face`. `HeldPlanar`
stays as it is. Structural builders that already put a `Surface` on a
faceted group (point-loft cone trims, the smooth loft) set the flag through
the same path, and their `Denoted` patch continues to take precedence in
`NormalAt`.

## 6. What a caller sees

For row P3 of §1, with this design:

- `Face.Surface()` reports 6 `Plane` and 4 `Cylinder` faces for the
  untouched box faces and blends, and 2 `Cylinder` patches for the tool's
  wall; no face reads `Faceted`.
- `Face.NormalAt(p)` on a cut plane returns the plane normal with bound 0
  plus the tag's arithmetic allowance. On a blend cylinder it returns the
  radial direction with bound `2·δ_f / r` plus the allowance.
- An `Extrude` with a `ToFace` stop at an untouched planar
  face of the Boolean result builds; a `Faceted` face is refused (§1 item 2).
- A selector `Faces(Facing(+z))` returns the top face by its plane normal.

Two readings change that are not improvements. A retained face no longer
publishes `Faceted.Bound`, its held displacement `δ_f`; a caller reads it from
the face's vertex bounds. `ScaledAt` keeps a retained `Plane`, `Cylinder`,
`Cone`, `Sphere` or `Torus` at its similar image, charged for rounding only
(`agent-docs/modify-design.md` Part M §7).

What does not change: the held polygons, `Volume`, `Area`, `Centroid`,
`Box`, every vertex and edge bound, `Verify` results, and the tessellation.
An edge between two retained faces publishes the analytic curve of §10
(`Line3`, `Circle3` or `Arc3`) where an admission rule holds, and its length
reading is unchanged.

## 7. Tests and the red leg each must show

Each test asserts on computed geometry. Each is shown red first by deleting
the clause named.

| Test | Asserts | Red leg |
|---|---|---|
| P3 fixture | the 12 faces of §6 by kind, `Reversed` on the tool wall, plane normals to the bit | stop setting `Reversed` for the tool of a `Cut`: the tool wall's `NormalAt` points into the part |
| Cut / Union / Intersect orientation | `NormalAt` of every retained face points out of the material (sampled at the centroid of an interior facet) | invert the `Cut` flip: the hole wall's normal points into the void |
| Second generation | a Boolean of P3's result keeps its untouched planes and blends | read the operand's `Surface` through `Faceted` only: the chain loses the tags |
| A4 refusal of the tag | a patch with `δ_f ≥ R/2` reads `Faceted`; its siblings keep the tag | drop A4: `NormalAt` reports a bound of 2 on a face that claims an analytic cylinder |
| A3 | a scaled whole ball and a scaled whole ring keep `Sphere` and `Torus` and stay valid | drop the only-face case: both read `Faceted` |
| `internal/contactfaceted/floor.go` predicate | the support proof still finds the floor face of a retained-plane body | keep the old `Kind == Faceted` test: the proof finds no valid face and the contact returns `ContactPayloadUnsupported` |
| `ToFace` on a retained plane | the stop level equals the plane's exact coordinate; `AxialDelta` is the operand's | clear `CapRecord` on the group: `ToFace` refuses |
| Placement | a translated and a 20°-rotated copy of P3 report `NormalAt` bounds within 1e-9 of the unplaced copy's, and the rotated normal lies within the two bounds of the rotated reading; a plane that the rotation turns never reads as an exact mirror plane | keep the old constant 2: the placed `NormalAt` bound is 2 |
| Placed analytic operand (§3.5) | `PlacedBuiltDeparture` states zero for a cylinder moved by an exact translation, at least `2·2·2^-47/R` for one whose moved origin rounds by `2^-47`, a positive charge for a rotation, no bound for a twin of another variant or radius, and zero for a cone only as its exact image; a rounding along a cylinder's axis or within a plane states zero and one along the normal or across the axis a positive charge | return zero unconditionally: the rounding, rotation, mismatch and cone cases fail; charge the whole origin gap (§3.4): the along-axis and in-plane cases fail |
| Rounding that leaves the surface in place (§3.4) | a Ø6 pin sketched at z = −30 and moved by (0, 0, 0.1) bores the plate with both mouths `Circle3`, and its top mouth takes a fillet and a chamfer by the hole-mouth volumes; a box tool sketched at z = 10 and moved by (0, 0.1, 0) steps the plate at x = 30, and the step's concave and convex edges each take a fillet (`apitest/faceted_retained_blend_test.go`); the saddle chamfer's shaft moved by (0.1, 0.2, 0.3) rounds only along both axes and builds | charge the whole origin gap: the mouths read `FacetedCurve` and every blend refuses SR1 |
| Reader audit | a test lists every non-test file under the module that matches `Surface\.\(surfacegeom\.` or `Surface\(\)\.\(`, and fails on a file this document's §4 does not name | add a reader without a §4 row: the audit fails |
| Existing assertions | the `decad.Faceted` / `KindFaceted` assertions under `apitest/` and `examples/` (for example `apitest/mirror_test.go`, whose premise is a Boolean wall that carries no `Plane`) are rewritten to the retained kind where §3.2 admits the face, and kept where it declines | a test that still asserts `Faceted` on a face §3.2 admits asserts the wrong thing |

Tests do not pin a bound or a volume by literal: float bounds are
architecture-specific (FMA differs between amd64 and arm64), so tests
assert relations (`NormalBound_f ≥ 2·δ_f / R`, equal to the recomputed
expression) and not a printed number.

## 8. Files and fallout

| Area | Change |
|---|---|
| `internal/booleaneval/eval_mesh.go` (`sourceGroup`) | fill `Surface`, `Retained`, `Reversed`, `NormalBound` from the operand face (§3.1, §3.2) |
| `internal/facetedrecord/assemble.go` | compute `NormalBound_f` per built face, apply A4, set `RetainedTag` |
| `internal/facetedrecord/place_tag.go`, `placed.go` | placement rule of §3.4 |
| `internal/booleaneval/placed_operand.go`, `internal/facetedrecord/place_tag.go` (`PlacedBuiltDeparture`) | placed analytic operand charge of §3.5 |
| `internal/topo/face.go` | `RetainedTag` |
| `internal/contactfaceted/floor.go` | predicate of §4 |
| `internal/facetedrecord/edge_curve.go`, `topology.go`, `internal/topo/edge.go` | edge curves and their witness flag (§10) |
| `internal/meshbool/plane_slab.go`, `internal/booleaneval/retained_plane.go` | slab bound of a retained plane facet (§11) |
| `internal/meshbool/cylinder_slab.go`, `internal/booleaneval/retained_cylinder.go` | slab bound of a retained cylinder facet (§11, Claim C) |
| `internal/booleaneval/chorded_loft_plane.go` | states a chorded loft wall's displacement (§11) |
| `mirror.go`, `internal/extent` | admit a retained `Plane` per §4 |
| `internal/selectorquery/topo_views.go` | none; the existing views read the tag |
| Tests | the `Faceted` assertions of §7's last row |
| Docs | `agent-docs/evaluator-design.md` §9 (group fields), `agent-docs/api-design.md` §6.1 (the tagged-stand-in paragraph), `agent-docs/faceted-vertex-bounds-design.md` §4.3 (placement), `agent-docs/payload-verification-design.md` §5.2 and §13 (the source identity half of the faceted certificate), `agent-docs/missing-features.md` (the row for `NormalAt` on a faceted face, if present), and this document's row in `agent-docs/layout/design-docs.md` |

## 9. Increments

All six increments are in. Increments 1–4 do not depend on 5 or 6.

| # | Lands | Gate to start the next |
|---|---|---|
| 1 | §3.1–§3.3 for `Plane`, `Cylinder`, `Sphere`; `RetainedTag`; the `internal/contactfaceted/floor.go` predicate; `NormalAt`, selector and `Surface()` readers; the reader audit; test updates | the P3 fixture and the generation-two fixture pass; `go test ./...` on CI |
| 2 | `Cone` and `Torus`, faces with a denoted patch (revolved walls and caps), and `ToFace` / `MirrorFace` on a retained plane | a revolved shaft keeps its cone, cylinder and caps through a cut |
| 3 | §10: `Line3`, `Circle3` and `Arc3` on an edge between two retained faces, the `Curve` reader audit and the Boolean-rim witness flag | the P3 fixture's edges publish their curves and the STEP test passes |
| 4 | Placement rule of §3.4 | a rotated copy of P3 reports a finite `NormalAt` bound below 2 |
| 5 | A later mesh Boolean charges a retained `Plane` facet's slab half-width by its measured distance from `T` instead of `β` (§11) | a second cut beside the first hole, which the held-mesh gate refuses with `β`, builds with rim bounds below the first cut's |
| 6 | §10.5–§10.6: `Ellipse3` on an oblique `Plane`/`Cylinder` rim, with its sweep rule and the whole-turn convention | the `RetainedEdgeCurve` unit tests publish the oblique ellipse |

Increments 1–4 publish what Claim R and Claim E prove (increment 4 adds the placement charge of §3.4).
Increment 5 uses the tag to tighten later arithmetic; its proof is Claim S in §11.

## 10. Edge curves

An edge of a Boolean result is a chain of held chords between two faces and
publishes `FacetedCurve` (`internal/facetedrecord/topology.go`). When both
faces carry a retained tag, the true edge lies on the intersection of the two
tags, and the tags are exact recorded surfaces. The edge then publishes that
curve instead.

**Claim E.** Let an edge's two faces be distinct retained faces with tags
`T1` and `T2`. The true edge is a connected piece of `T1 ∩ T2`, because a rim
between two faces lies on both of their true surfaces (Claim R) and a chain is
one connected rim between two face patches. When `T1 ∩ T2` has several
components (two generators of a cylinder cut by a plane), the chain follows
one of them.

### 10.1 Admission

`facetedrecord.RetainedEdgeCurve` decides it from the two faces and the
chain's held vertices with their bounds. An edge that no rule admits keeps its
chord chain; nothing refuses.

| # | Condition | Curve |
|---|---|---|
| E1 | The faces are distinct and both `RetainedTag` | |
| E2 | `Plane` and `Plane` with normals not parallel (`|n1 × n2| > 10⁻⁹`) | `Line3` |
| E3 | `Plane` and `Cylinder` with the axis normal to the plane (`|axis × n| ≤ 10⁻¹²`) | `Circle3` for a closed rim, `Arc3` for an open one: centre the axis-plane crossing, radius `R`, axis `±n` |
| E4 | `Plane` and `Cylinder` with the axis in the plane (`|axis · n| ≤ 10⁻¹²`) and the plane at distance `s` from the axis with `R² − s²` not below `−slack·R` | `Line3`. Two generators exist at `±√(R² − s²)` from the axis's foot, and a tangent plane gives one; either passes if the falsifier accepts it |
| E5 | `Plane` and `Sphere` with `R² > d²` for `d` the centre's distance from the plane | `Circle3` or `Arc3`: centre the foot of the sphere's centre, radius `√(R² − d²)` |
| E6 | The falsifier: every chain vertex lies within `bound(v) + slack` of the curve, `slack = 64·2⁻⁵²·max(1, |coordinate|)` | |
| E7 | For an `Arc3`, the chain has an interior vertex. A vertex whose angle about the axis lies within `4(max bound + slack)/R` of the last kept vertex decides nothing and is skipped. At least one step is kept, each kept step stays below `π` less that floor, the kept steps have one sign, and they sum below `2π` less the floor | the sign picks `Axis = ±n` so the run is counter-clockwise |
| E8 | `Plane` and `Cylinder` with the axis oblique to the plane: `|axis × n| > 10⁻¹²` and `|axis · n| ≥ 10⁻³` | `Ellipse3`, §10.5 |
| E10 | `Cylinder` and `Cylinder` with parallel axes (`|a1 × a2| ≤ 10⁻¹²`) at distance `s` with `|R1 − R2| < s < R1 + R2` within slack | `Line3`. Two generators exist, at the cross-section's circle intersections; either passes if the falsifier accepts it (reach §8) |
| E11 | `Cylinder` of radius `r` and `Torus` of tube radius `r` (equal within slack) with the cylinder axis `d` normal to the torus axis `a` (`|d · a| ≤ 10⁻¹²`), where `c` is the point of the cylinder's axis nearest the torus centre `C`: `c − C` lies in the torus's equatorial plane (`|(c − C) · a| ≤ slack`) at distance `Major` from `C` (within slack) | `Arc3` about `c` of radius `r`, axis `±d`, or `Circle3` for a closed rim. This is the junction of two retained blends (reach §5.4); the falsifier E6 and the sweep rule E7 apply |
| E12 | When either face's tag may lie off its true surface, only E2 applies. A tag may lie off it when the face states a nonzero `TagDeparture` (§3.4, §3.5), or when it carries a denoted patch (§3.1) and `stitchflux.TagIsDenoted`, given no edge curves, does not prove the tag exactly equal to the denoted surface | A departed tag is a float image of its true surface: a placement of the result or of an analytic operand, or a shifted retry, whose moved origin rounded or whose map is a rotation, or a revolve wall re-expressed in floats. A denoted face states its departure in `NormalBound` against the denoted patch and leaves `TagDeparture` at zero, so the exact surface comparison decides it; a placed denoted patch is the exact image of the record, so a rounded tag fails it. A `Circle3`, `Arc3` or `Ellipse3` publishes the tags' centre, axis and radius with no curve bound, and the `Line3` of E4 and E10 is straight only while the two directions are exactly parallel, so those pairs keep `FacetedCurve`. Two `Plane` tags stand for two true planes however far they lie off them, so E2 still publishes a `Line3` |
| E13 | A `Cylinder` tag that states a charge `δ > 0` (`AxialDelta`) admits a curve only when `δ` lies within the chain's slack of E6, as a displaced plane's circle does; a larger `δ` keeps `FacetedCurve`. A wall a stacked brep's faceted view marks (`ViewCharge`) admits any finite `δ`; only the view and the blend's intermediate bodies carry the mark (retained-edge-blend §6.1) | as E3, E4, E10, E11 |
| E14 | `Sphere` (`C1`, `R1`) and `Sphere` (`C2`, `R2`), with `d = |C2 − C1|`, `|R1 − R2| < d < R1 + R2`, and crossing sine `d·ρ0/(R1·R2) ≥ 10⁻³`. Neither face states a nonzero `AxialDelta` or `ExtentDelta` | `Circle3` for a closed rim, `Arc3` for an open one: centre `C1 + x0·â`, `x0 = (d² + R1² − R2²)/(2d)`, radius `ρ0 = √(R1² − x0²)`, axis `±â`, `â = (C2 − C1)/d`. A closed rim's axis runs from the lexicographically smaller centre (X, then Y, then Z) to the larger; an open rim's comes from E7. The falsifier E6 and the sweep rule E7 run with `slack14 = slack·(1 + max(R1, R2)/ρ0)`, because `ρ0` loses about `max(R1, R2)/ρ0` times the rounding of `x0` |

A `Line3` carries no parameters, so E2 and E4 assert only that the edge is
straight between its vertices. The other pairs (`Cylinder`/`Cylinder` with crossing axes, `Cone`,
any other `Torus` pairing, and a `Plane`/`Cylinder` pair E8 declines) keep `FacetedCurve`.

E6 can only reject. A vertex far from the curve disproves the pairing (a bug,
or a chain that does not follow the intersection), and the edge stays a chord
chain. A vertex near the curve proves nothing; the curve is trusted because
Claim R holds for both faces. This is the direction CLAUDE.md allows for a
residual.

E7 skips a short step, it does not refuse the arc for it. A vertex within the
floor of the last kept vertex has an angle the bounds can move by that much
either way, so its order against that vertex decides nothing, and the arc's
sense is read from the kept vertices alone. Each kept step stays below `π`, so
consecutive kept vertices are still joined the short way round, and the skipped
vertex lies within the floor band of its anchor. E6 still places every vertex,
skipped or kept, within its bound of the circle, and stays reject-only. E7 only
picks the sign of `Axis`; the curve is trusted through Claim R.

A two-vertex plane/cylinder rim may use E7's sign after proving both endpoints and excluding a sweep of π or
more. The plane is an exact axis-aligned carrier with a `CapRecord`, and the cylinder axis is exactly normal to
it. At each endpoint the two other incident faces name a seam; the seam radius of flush-contact §4.3 bounds
the true corner. E7's floor uses the larger seam radius. Every point of the rim's true arc lies in the held
segment's tube of radius `max(ρ(a), ρ(b))` (flush-contact §4.3). A sweep of at least π contains one of two
opposite points of its exact circle. If both points lie outside that tube, that sweep is impossible. The
test uses exact circle points and conservative axis-aligned bounds of the tube. A missing seam, an undecided
corner, or an uncertain exclusion keeps `FacetedCurve`. The unmetered route reads at most 1024 edge chains,
65536 facets, and their count product at most 2000000; metered builds keep `FacetedCurve`. Cancellation stops
the scans.

### 10.2 What the curve says and does not say

The curve parameters (`Center`, `Axis`, `Radius`) are the exact intersection of
two recorded surfaces, floats rounded once. A curve with parameters comes
only from two tags E12 admits: each states a zero `TagDeparture`, and a tag
with a denoted patch equals the denoted surface exactly. Vertex positions stay the held
positions with their `Bound`. An edge therefore runs between two vertices that
may sit up to their bound off the curve, and a reader that wants the curve
reads the curve, not the endpoints. `topo.Edge.CurveBounded` stays false: the
edge states no `CurveBound`, so a reader that needs one refuses as before, except
`internal/edgewedge`, which proves its own bound for one class (§10.3).
`Length`, `LengthBound` and `LengthUnbounded` keep their chain values. A rim on
a curved source refuses `Length` unless §10.7 reads it from its retained curve.

`topo.Edge.RetainedCurve` marks the edge and `ChainBound` keeps the chord
bound the curve replaced. Three modify routes take a `FacetedCurve` as the
witness that an edge is a Boolean rim (`internal/brepmodify/prism_union.go`,
`internal/obliqueboss/fillet.go`, `internal/crossbore/mouth.go`); each accepts a retained
curve in its place.

### 10.3 Readers

The curve readers split the same way the surface readers did in §4.

| Reader | With a retained edge curve |
|---|---|
| `internal/selectorquery/topo_views.go` | `ParallelTo`, `Circular` and `EndpointAt` match a retained edge by its curve |
| `internal/edgewedge/curve_bound.go` (`Edge.Wedge`, `Reflex`, `Salient`) | a `Circle3` or `Arc3` between a retained plane and a retained cylinder whose tags state no departure, the plane's U × V, the cylinder's axis and the circle's axis exactly parallel and the radii equal in millimetres, takes as curve bound the exact distance from its held centre to where the cylinder's axis meets the plane: the tags are the true surfaces, so the true rim is the cylinder's circle about that point in a parallel plane. Every other retained curve gives no bound and its wedge stays undecided |
| `internal/selectorquery/topo_views.go` (`Circular`) and `internal/retainedblend/sphere_sphere.go` (R6b) for a sphere-sphere rim (E14) | `Circular` matches the `Circle3` or `Arc3` of two retained spheres. R6b reads the closed `Circle3` as a rim: it compares the published circle with the closed form of the two tags and refuses a circle that differs from it. An open arc is an R8 sphere-chain candidate by its tags (`looksLikeSphereChainEdge`), which ignores the curve |
| `internal/modifyselect/edge_context.go` | a refusal message renders a retained closed rim as `closed circle through (p), centre (c), radius r mm` |
| `export/step_analytic.go` | `supportsAnalyticSTEP` requires the circle seams of a cylinder wall to align exactly. Held rim vertices do not, so a retained body still writes one planar face per triangle |
| `internal/brepmodify/prism_union.go`, `internal/obliqueboss/fillet.go`, `internal/crossbore/mouth.go` | accept `RetainedCurve` as the Boolean-rim witness (§10.2) |
| `internal/brepmodify`, `internal/modifyselect` | read the curve after a payload-class gate. A `facetedPayload` stays `ErrUnsupported` at modify S3/SX9, so the new curve opens no modify route by itself |
| `internal/extent/angular_stop.go`, `patch_body.go`, `internal/clearance/edge_topology.go`, `internal/gatediameter/body_gate.go` | each is gated by its own payload class |
| `Edge.Length` | reads the classes of §10.7 through `topo.Edge.LengthLater`; `LengthBound` and every other reader of the node keep the chain values (§10.2) |
| `internal/selectorquery/topo_views.go` (`Circular`), `internal/modifyselect/edge_context.go`, `export/step_analytic.go` for an `Ellipse3` rim | `Circular` does not match an ellipse; the refusal message keeps its existing ellipse text for an open arc and gains `closed ellipse through (p), centre (c), semi-axes a and b` for a whole turn; the STEP loop check refuses a retained body's edges as for any `FacetedCurve` |

Tests that must tell a mesh result from an analytic one cannot use a face or
edge kind any more. `decadtest.PayloadClass` names the payload class through a
hook (`internal/payloadclass`) that the root package installs; it adds no
public API.

### 10.4 Tests

| Test | Asserts | Red leg |
|---|---|---|
| Drilled filleted box | 16 `Line3`, 8 `Arc3` of radius 3 about z, 2 `Circle3` of radius 4 about y through (20, ·, 10) | return the chord chain unconditionally: no edge is a line, arc or circle |
| `RetainedEdgeCurve` unit tests | plane-plane and plane-cylinder (tangent generator, bore circle) accept; a mispaired chain, a face meeting itself, an untagged face and parallel planes decline; a counter-clockwise run sweeps about +z and a clockwise one about −z; two vertices or a doubled-back chain decline | drop E6: the 0.5 mm-off bore chain publishes a circle |
| STEP | a retained drilled plate still writes planar triangles and no analytic entity | none; the test pins that the analytic writer stays off |
| `SphereSphereCircle` (E14) | spheres (0, 0, 0) of radius 10 and (12, 0, 0) of radius 6 cross at centre `x0 = 26/3`, radius `√(100 − (26/3)²) = 4.988876…` and sine `12·ρ0/60`; tangent, nested, concentric and non-finite inputs decline | swap `R1` and `R2` in `x0`: the centre fails |
| Sphere-sphere unit tests (E14) | a closed chain on that circle publishes a `Circle3` whose axis runs from the lexicographically smaller centre in either argument order; an open chain publishes an `Arc3` with E7's sign; a crossing sine below `10⁻³`, disjoint or nested spheres, a nonzero `TagDeparture`, `AxialDelta` or `ExtentDelta`, and a chain displaced by twice its bound plus `slack14` decline | drop the sine gate: the grazing pair publishes a circle; drop E6: the displaced chain publishes one; skip the centre order, or only its Y step on centres of equal X: the axis flips; narrow the slack to `slack` without its `(1 + max(R1, R2)/ρ0)` factor: a chain between `slack` and `slack14` declines; drop the delta check: the displaced tag publishes one |
| Sphere-sphere bodies (E14) | the `Union` and `Cut` of a ball of radius 10 and a placed ball of radius 6 at distance 12 each have one sphere-sphere edge, a `Circle3` of the closed form within `10⁻⁹`, and `Circular` selects it; the sphere-sphere edges of a sphere united with a rounded box corner are `Arc3` on the circle of the closed form | remove the `sphereSphereRim` call: the edge is a `FacetedCurve` |
| Retention differential | the vertices, triangles, mesh bound, volume, area and every non-sphere-sphere edge's curve kind of the corner, rim, arc, chain and ball fixtures and their blends hash to the amd64 golden of the fixture, one file per fixture under `apitest/testdata/retention_differential/`, so E14 changes only the curve of a sphere-sphere edge; each digest is checked in the test that builds the fixture identically, and `TestRd1d59aa9184959cf` checks the two-ball fixtures, and `TestRffa395272d827b4f` requires the directory to hold exactly the pinned fixtures' files | double `w.tau` in `newWork`: the digests differ; add a stray golden file: the listing test fails |
| Departed tag (E12) | the drilled box, bored at x = 28 by an extruded tool and by a revolved one sent through the meshes, moved by 36 keeps both bore rims as `Circle3` at x = 64; moved by `36 + 2^-47`, whose sum `64 + 2^-47` rounds to 64 while the front and back planes move exactly, the bore wall keeps its `Cylinder` and both rims read `FacetedCurve`; the same holds when the tool is moved by `36 + 2^-47` before the Cut and the box by exactly 36 (§3.5); a revolved tool left to the exact route gives a revolve-inset record instead, not a faceted result, whose rims stay `Circle3` at x = 64 with a curve bound and vertex bounds that cover the `2^-47`; a revolved tool at 60° to x bores the box with both mouths `FacetedCurve`; the unit test declines every curved rim and E4 line of a departed tag and keeps the line of two departed planes | drop the `TagDeparture` arm: the extruded rounded bore publishes two `Circle3` centred at x = 64; drop the denoted arm: the revolved rounded bore does the same and the oblique revolved mouths publish `Ellipse3`; drop the placed-operand charge: the extruded tool moved before the Cut publishes two `Circle3` centred at x = 64 |

### 10.5 The oblique plane and cylinder

A plane with unit normal `n` through `o` meets a cylinder with unit axis `a`,
origin `c` and radius `R` in one closed ellipse when `a · n ≠ 0`. Write
`k = |a · n|` and let `m` be the unit vector along `a − (a · n)·n`, the axis
projected into the plane. The ellipse is

| Field of `Ellipse3` | Value |
|---|---|
| `Center` | `c + t·a` with `t = n · (o − c) / (n · a)`, the axis-plane crossing |
| `Major` | `m` |
| `SemiMajor` | `R / k` |
| `SemiMinor` | `R` |
| `Axis` | `±n`, chosen as in E9 |

*Check.* Take `p = Center + x·m + y·(n × m)` in the plane. The part of `p − Center`
along `a` is `x·√(1 − k²)`, so the squared distance of `p` from the axis is
`x² + y² − x²(1 − k²) = x²k² + y²`. Setting it equal to `R²` gives
`(x / (R/k))² + (y / R)² = 1`. ∎

E8 stops at `k ≥ 10⁻³`. Below that the centre's `1/k` amplification of the
rounding in `o`, `c` and `a` exceeds what E6's slack covers, and the pair keeps its
chord chain. The pair has no second component, so there is no choice of branch as
in E4.

**E6 for an ellipse.** The distance from a point to an ellipse has no closed form.
The falsifier uses two necessary conditions instead: a vertex within
`bound + slack` of the ellipse is within that distance of the plane,
`|n · (v − o)| ≤ bound + slack`, and of the cylinder,
`| |radial(v)| − R | ≤ bound + slack`. Either one failing disproves the pairing. A
vertex that passes both may still be farther from the ellipse than its bound (the
distance to the curve is at most `bound / sin γ` for `γ` the angle between the two
surfaces there), so the test rejects less than the circle's. It admits nothing
(§10.1, E6): the curve is trusted because Claim R holds for both faces.

**E9 sweep sense.** Let `w = n × m`. A chain vertex `v` has the eccentric angle
`φ = atan2(w · (v − Center), k·(m · (v − Center)))`, the angle `Ellipse3` measures. A
vertex displaced by `b` moves `φ` by at most `b / R`, because the curve's speed per
unit of `φ` is at least `SemiMinor = R`. E7 then holds with these angles: every
step clears `4(max bound + slack) / R`, stays below `π`, has one sign, and the steps
sum below `2π`. The sign picks `Axis = n` for a positive run and `−n` for a negative
one. The edge runs from its start vertex to its end vertex counter-clockwise about
`Axis`, as `Arc3` does.

**Closed rims.** A closed rim publishes one whole ellipse, and the edge's start
vertex equals its end vertex. For `Ellipse3`, start equal to end means one full
turn from that vertex, the way a `Circle3` edge reads. `agent-docs/api-design.md` §4
states the convention in `Ellipse3`'s comment.

`supportsAnalyticSTEP` returns false for a face whose loop holds a whole-turn
`Ellipse3`: a planar loop admits `Line3`, `Arc3` and a closed `Circle3` only, and
a cylinder wall with two loops needs closed circles. The faceted writer then
takes the body.

### 10.6 Tests for E8 and E9

| Test | Asserts | Red leg |
|---|---|---|
| Plate drilled 30° off the normal by a rotated tool | the rotation charges the tool's wall (§3.5), so the wall keeps its `Cylinder`, both mouths keep `FacetedCurve` and the plate's 12 edges stay `Line3` | drop the placed-operand charge: both mouths publish `Ellipse3` |
| `RetainedEdgeCurve` unit tests | an open chain sweeping counter-clockwise publishes `Axis = +n` and a clockwise one `−n`; a chain 0.5 mm off the cylinder declines; a chain 0.5 mm off the plane declines; `k = 5·10⁻⁴` declines; a doubled-back chain declines | drop the cylinder half of E6: the off-cylinder chain publishes an ellipse; negate the sweep sign: the clockwise chain reads counter-clockwise |

E8 publishes an `Ellipse3` only from the unit tests: an oblique cylinder from a
rotation states a departure (§3.5), and no sketch plane gives an exact
oblique tag, so no end-to-end test reaches it.

### 10.7 Lengths of retained rims

A retained rim whose chain bounds no length states `LengthLater`
(`internal/facetedrecord/edge_length.go`), which only `Edge.Length` reads. It is
a reading of the retained curve and the two vertices, never of the chords.

The rules of §10.1 name a curve within a tolerance: a plane and a cylinder
within `10⁻¹²` of parallel read as a `Line3`. That names a curve and does not
measure it, since such a rim is a long ellipse that vertex bounds cannot limit.
A length is read only where the two tags meet in the curve exactly, with no
stated displacement or departure on either. A plane's relation to the axis is
read from the exact cross product of its frame's stored `U` and `V`, never from
the rounded `Frame.N`.

| Retained curve | Faces | Length | Bound |
|---|---|---|---|
| `Line3` | at least one `Cylinder` along a coordinate axis; the other a cylinder along it, or a `Plane` whose normal has no component along it | the distance between the two held vertices | the two vertex bounds, since each true corner lies within its bound and the rim between them is straight |
| `Circle3` | a `Cylinder` of exactly the circle's radius and a `Plane`, whose axis, normal and curve `Axis` are one coordinate axis | `2πr` | the enclosure of π and the float rounding |
| `Arc3` | as for `Circle3` | `r·θ`, `θ` the sweep counter-clockwise about `Axis` from the start vertex to the end vertex | each end angle moves by at most `asin(δ/r) ≤ x + x³`, `x = δ/r`, for a true corner within `δ` of its vertex |

An arc declines where `x > 1/2` or where the two end uncertainties could carry
the sweep across zero or a whole turn. A body or vertex that states a wide bound
declines. A declined rim refuses `Length` as a rim with no retained curve does.
Circles that a sphere or torus states, ellipses, tilted axes and rims of a mesh
result with no analytic curve are not read.

Tests drill a plate and notch a rod through the mesh path and compare each rim
with the closed form, require a tilted cross bore's rim to keep refusing, and require a
plane and cylinder that are only nearly parallel to read no length.

## 11. Why the hint helps a later Boolean, and its limit

A later Boolean refuses where its new contact lands on a facet of the earlier
result whose published bound `FacetBound` exceeds the pair's chord tolerance
(`agent-docs/faceted-vertex-bounds-design.md` §5), and composes each rim vertex it
creates from the two contacting facets' bounds (`meshbool.RimBound`). A planar
facet next to an earlier cut's rim has a corner on that rim, so it carries the
rim's bound, though its three corners lie in the plane. In second cuts after the P3 drill
the held-mesh gate refuses mostly on facets of a retained `Plane`; the
hidden-tangency pre-pass (`RefuseUndecidableProximity`) does not.

**What RimBound reads.** Its proof (`agent-docs/faceted-vertex-bounds-design.md`
§3.2) needs only that the true piece of each facet lies within a slab about the
facet's own plane. `FacetBound` is a sufficient half-width. For a facet of a
retained `Plane` a thinner one holds.

**Claim S.** Let a facet have its true piece in the plane `T` (Claim R), within
`β = FacetBound` of the facet. Let `h` be the largest distance of the facet's
corners from `T`, and `φ` the angle between the facet's plane `P` and `T`.
Then the true piece lies within `h + β·sin φ` of `P`.

*Proof.* The distance to a plane is convex, so every point `y` of the facet
lies within `h` of `T`. Take `x` in the true piece and `y` in the facet with
`|x − y| ≤ β`, and let `y_T` be the projection of `y` onto `T`. The projection
does not lengthen distances, so `|x − y_T| ≤ β`. The distance to `P` is affine
on `T` with slope `sin φ`, and `dist(y_T, P) ≤ |y_T − y| ≤ h`. So
`dist(x, P) ≤ h + β·sin φ`. ∎

**A planar face with a curved trim.** The slab bounds how far the true piece lies from the plane. It bounds a rim only
where the piece exists: beside a chord the true face can stop short of the held facet, or run past it. So for a facet
of a fresh mesh that the planar record (tessellation §2) covers (a held one follows faceted-vertex-bounds §3.8):

- Only a facet clear of every chord's region (`meshbool.ChordIndex`) reads the record's own bound for its slab.
  Any other facet keeps its face's bound.
- A contact on a clear facet checks the rim it makes (`meshbool.trimClearRim`). The true rim lies within the rim bound
  of the held segment, so the box around the segment must stay farther from every chord than the chording's reach plus
  that rim bound. A contact that fails this for either facet reads both faces' whole bounds, because the wider
  rim reaches farther than the other facet was cleared for.
- A facet that is not clear as a whole can still carry a clear contact: a fan from a hole vertex keeps the trim's
  bound over its whole length, however far from the hole a cut crosses it. Where both facets lie on flat faces and the
  whole segment, widened by each face's reach and by the rim bound of the two own bounds, is clear of both faces'
  chords, the rim point has that rim bound of the two own bounds as a **lower figure**.

**Lower figures.** A lower figure is a second bound per vertex, never larger than the stated one. Only the put-off
contact check of `Verify` (and of the reads that run it) reads it, as that operand's bound. Every stated bound, facet
bound, slab and decision of every operation is what it is without lower figures, so none rises.

- An operation that puts its contact check off records them. A rim point takes the figure above, or the larger of its
  corner figure and its segments' figures; a kept vertex takes the operand's; a split point takes the operand facet's.
- They pass the weld by stitching the kept facets a second time with the lower figures in place of the bounds. The
  result states them only where that stitch gives the same vertices, triangles and sources bit for bit. Where it does
  not, and beside a crossing of circle intervals, the result states none and the check reads the stated bounds.
- A facet with a lower figure carried from an earlier Boolean gives it to the next rim directly: it is a true bound for
  that facet, so the rim bound of two such figures holds.
- The payload holds them with a digest of the vertices and stated bounds they were recorded for, so a placement, a
  charge or any other change of the mesh drops them.

**Displaced plane.** A retained `Plane` that states `AxialDelta` δ (a source
whose level does not convert exactly) may lie δ off its tag along the normal.
Then `|x_T − y| ≤ β + δ` for the foot `x_T` of the true point on `T`, and the
true piece lies within `h + β·sin φ + 2δ` of `P`.
`meshbool.BoolMesh.SetChargedSlabBounds` adds `2δ`; a negative or non-finite δ
applies no slab, so `FacetBound` stays in force.

**Turned plane.** A tag whose frame a placement rounded states a `NormalBound` above 0, and names no `T` by itself. Where the
face's `AreaPlane` (§3.7) says that the plane of that very tag is the true one, the tag's plane is `T` and Claim S holds with
δ = 0 (`booleaneval.turnedPlane`). The claim needs the true piece to lie in `T` and nothing else, and no fact about the normal
the tag was turned from. A cap turned about its own axis is the common case. Without this a flush face of a cut made by a
turned tool keeps its whole chord bound as contact slack, and the next Union is shifted past it. Three corners in place of the
exact statement, or a face with any other departure, name no plane here.

**Displaced walls (rule DW).** The recorded `Plane` or `Cylinder` of a side wall of a displaced loop lies only within that loop's bound of the wall the body denotes, offset and tilted, and a tag publishes its normal with no bound. `booleaneval.sourceGroup` therefore keeps no tag on a side wall of a `capblend.DisplacedPayload` loop with `LoopDelta[l] > 0`, nor on any non-cap face that is not a band patch of a selected loop (`internal/displacedface.Walls`, decided once per operand with that call's context, at both the mesh `Boolean` and `booleaneval.View`). A displaced prism's walls keep their tags.

**Chorded loft walls.** A wall face of a loft is a `Plane` through its own three
held vertices. For a circular or free-form pair (`loftrecord.Payload.Chorded`)
that triangle only chords a ruled patch, so the plane is not the surface the
loft denotes, and Claim R does not hold for it with the displacement zero. The
group of such a wall states the loft's own facet departure
(`loftmesh.MeshProof.FacetDeparture`) as its `AxialDelta`
(`booleaneval.chordedLoftPlane`), and the displaced-plane reading above charges
it: a chorded wall's slab bound carries `2δ`, so a facet that sits within `δ`
of its operand's chord reads `β`, not zero. The statement needs no `CapRecord`: `SourceTag` carries an `AxialDelta`
from a retained face with no record, and a translation, a placement and a
moved piece keep a displacement stated with no record, because it is relative
to the tag alone. A cap of a loft is a true plane and states none.

A directly constructed mixed line-and-arc loft also records each straight cell's
departure from each of its two wall planes. The four exact endpoint corners lie
within the assembly's vertex displacement of their held positions. Their convex
hull contains both straight wall halves. The largest of the four held distances
to the tagged plane plus that displacement therefore bounds the whole cell.
The Boolean uses the smaller of that bound and the loft-wide departure only for
the original face and plane stored together at construction.

A rim between a displaced plane and another plane or a cylinder parallel to
the plane's normal moves by at most `4000δ` (planes meeting at a sine of at
least `1e-3`). `RetainedEdgeCurve` widens its line falsifier by that, and only
for a `Line3`. A `Circle3`, `Arc3` or `Ellipse3` carries no curve bound, so a
circle or ellipse rim declines when any plane's δ exceeds the arithmetic
allowance `64·ε·scale`; a zero δ changes nothing.

`h` and `sin φ` are computed in exact rational arithmetic from the held
floats and the tag's frame, and rounded up (`meshbool.SetSlabBounds`). The
slab bound is `min(β, h + β·sin φ)`. In-plane displacement of the facet's
boundary stays in `β`: the slope term charges it, so the claim needs no
statement about where the true patch ends.

**Where it applies.** A facet takes the slab bound only when its source face is
a `RetainedTag` `Plane` with `NormalBound == 0` and either no denoted patch or
a denoted revolve patch whose tag is exactly the plane the patch sweeps. A
placed tag with a stated departure needs the positional proof below.

**Denoted revolve planes.** A revolve wall swept from a meridian segment
perpendicular to the axis is a planar ring or disc, tagged `Plane` and carrying
its record as `Denoted`. By Claim R its true result patch lies on the surface
the record denotes, not on the float tag. `stitchflux.TagIsDenoted` decides in
exact rationals whether the two coincide: the record's leaves are points, its
basis is exactly orthonormal, every recorded meridian end lies at one axial
level, the tag's `U` and `V` are exactly perpendicular to the recorded axis,
and the tag's origin lies exactly at that level. When it holds, the true patch
lies on the tag plane and Claim S applies unchanged
(`booleaneval.retainedPlaneOf`). A tag that only re-expresses the record in
floats (a tilted or rounded axis, a level no float holds, a cap's record)
keeps `β`. The check reads only the face's own record and tag, so it adds no
admission by geometry: a facet whose corners stray from the plane still pays
`h + β·sin φ`.

A revolved disc with a bore shows what the slab gives. Its planar faces are
fans of long facets from the bore's rim to the outer edge. The bore's rim
vertices carry about twice the pair's chord tolerance, and each fan facet
takes that corner bound over its whole length, so `β` alone would refuse a
later small hole that lands on such a facet however far from the bore. A fan
facet whose corners lie exactly in the plane has a slab of zero, so the hole
builds.

**Claim C (a retained cylinder).** Let a facet have its true piece on the
cylinder `T` of axis `O + s·D` and radius `R` (Claim R), within `β` of the
facet, and let `P` be the facet's plane with normal `N`. Write `σ(p) = D·(p − O)`,
`ν` for the unit part of `N` normal to `D`, `M = |N × D|/|D|`, and `τ` for the
unit vector along `D × N`. Take `x` in the true piece and `y` in the facet with
`|x − y| ≤ β`, and split `x − O = (σ(x)/D·D)·D + z`, `z ⊥ D`, `|z| = R`. Then

```text
N·(x − c0) = (N·D/D·D)·σ(x) + M·(ν·z) − N·(c0 − O)
```

`σ(x)` lies within `β·|D|` of the corners' range of `σ`, and `τ·z` within `β` of
the corners' range of `τ·(p − O)`, because both are affine and the projection
normal to `D` does not lengthen distances. Since `y` lies on `P`, the smallest
`ν·y_⊥` over the facet is at a corner; when it exceeds `β`, every such `z` has
`ν·z > 0`, so `ν·z = √(R² − (τ·z)²)`, which the `τ` range bounds above and below.
The distance from `x` to `P` is `|N·(x − c0)|/|N|`, so the true piece lies within
the largest value of that expression over the ranges. ∎

For a facet of a chorded wall the result is about the chord's sagitta, however
large `β` is. A facet beside an earlier rim carries the rim's bound as `β`, and
the slab keeps a later `RimBound` from reading it, so the rims a chain of
Booleans leaves on one cylinder wall do not compound.
`meshbool.CylinderSlab` forms `N`, `D·D`, `N × D`, `σ` and the `τ` numerators
exactly from the held floats and combines them in float intervals rounded
outward. It proves nothing, and the facet keeps `β`, when the plane holds the
axis direction's normal (`N × D = 0`) or the corner test fails. A cylinder that
states a wall charge `δ` (`AxialDelta`: the true wall lies within `δ` of the
tag) reads `β + δ` for `β` and adds `δ`.

A facet takes the cylinder slab only when its source face is a `RetainedTag`
`Cylinder` with no tag departure (`TagDeparture == 0`) and either no denoted
patch or a denoted revolve patch whose tag is exactly the cylinder the patch
sweeps (`stitchflux.TagIsDenoted`), with a finite, non-negative wall charge
(`booleaneval.retainedCylinderOf`). A placed tag with a stated departure needs
the positional proof below. The face's `NormalBound` holds the held displacement term, which bears on
`NormalAt` and not on where the true piece lies, so it is not read.

**Ordinary placement of a retained plane or cylinder.** Start with the live
faceted source face authenticated by the non-denoted slab rule above, or
with its existing positional proof. Check each published fragment of a
source group against the same carrier. Read the actual placement matrix
`B` and translation `t` as exact rationals. Let `e` bound `||BᵀB−I||`,
`p` bound the rounding of the mapped carrier origin, and `D` bound the
distance of the true patch from the source tag origin using the held mesh
and its two-sided reach.

- For a plane, project the source point to its tag plane. The foot's
  distance from the frame origin is at most `D`. The sum of the absolute
  coefficients in the nearly orthonormal `U,V` basis is at most `4D`.
  If either mapped basis vector rounds by at most `a`, the mapped foot
  is within `p + 4aD` of the moved tag plane.
- For a cylinder, the orthogonal factor `Q` of `B` satisfies `||B−Q|| ≤ e`.
  If the moved axis differs from the mapped axis by at most `a`, the
  corresponding unit axes of the moved tag and the `Q` image differ by
  at most `2(e + a/|Axis|)`. A rotation taking one unit axis to the other
  differs from the identity by that distance in operator norm. It maps
  the exact-radius `Q` image onto the moved cylinder, charging the mapped
  origin separately by `p`. For an axis of length at least ½ the charge
  is at most `p + (3e + 4a)(D + source charge)`.

The source carrier charge grows by at most `1 + e`. Add it to the new
placement charge and bind the positional proof to the moved tag and its
published face. An identity Copy and unshifted Boolean fragments carry it.
An ordinary placement proves it again. A shifted retry, exact rotation,
scale or structural rewrite publishes no transferred proof. At contact,
the proof runs the charged plane or cylinder slab rule. The two-sided
trim, proximity and occupied-volume proofs still use their original inputs.

A retained straight fillet on a circular rim can also carry a certified
distance from its ideal torus to the stored torus. The producer includes
rounding in the cylinder, cap level, center and major radius. On an unshifted
Boolean contact refusal, the evaluator can bound the signed height of the
finite patch over its held triangle. It uses the torus signed-distance
gradient over the triangle's existing two-sided neighborhood and charges
the certified carrier distance. Bounded interval subdivision may tighten
the one-sided slab. The original two-sided bound still governs the finite
trim. Placement, scaling and gap movement discard the carrier certificate.

**What reads the slab.** The slab bound replaces `β` in the
held-mesh gate (`RefuseCoarseHeldContact`) and in `RimBound`. A vertex the
cutter places on a facet's interior keeps `β`, because its true boundary point
may sit anywhere within `β`. A `Cone`, `Sphere` or `Torus` group keeps `β`, and a
refusal whose worst facet lies on one stays.

## 12. Rejected shortcuts

- **Fit a plane or cylinder to a group's polygons.** It blesses a surface
  from the polygons it should be checked against (CLAUDE.md). The tag comes
  from the operand's record only.
- **Reconstruct the tag from `Origins`.** Roles name the creating feature,
  not the surface; payload §5.2 forbids it.
- **Retain the tag and set `NormalBound` to 0 for curved faces.** `NormalAt`
  would claim the radial direction of the held point exactly while the point
  sits up to `δ_f` off the surface.
- **Read a denoted face's float tag as its true surface.** A revolve tag
  can be a float re-expression of the surface its record denotes, so a reader
  that needs the true surface (`NormalAt`, §11's slab) reads the copied
  `Denoted` patch, or the tag only where `stitchflux.TagIsDenoted` proves the
  two equal.
- **Refuse the Boolean when a group fails admission.** Admission affects what
  a face reports. The Boolean's own proof is unchanged, so refusing would
  remove a result that builds today.
- **Re-tessellate a retained surface to a finer chord in a later Boolean.**
  The trim region of a cut face is the held rim, which is not an analytic
  curve. A finer facet set would need the true trim, which this design does
  not record.

## 13. Decisions the user may want to overturn

| Decision | Default | Alternative |
|---|---|---|
| Declining a group that fails A4 instead of retaining it with a bound of 2 | decline (`Faceted`) | keep the tag with `NormalBound` 2: callers see the surface kind, `NormalAt` is useless |
| `Cone` and `Torus` | increment 2 | in increment 1; blocked only by the axis-distance lower bound |
| `ToFace` on a retained plane | increment 2, with the carried `CapRecord` | increment 1; needs a `CapRecord` for every operand plane first |
| `Line3`/`Circle3` on edges | increment 3, after 1 and 2 | never; keeps `FacetedCurve` everywhere |
| Fillet and chamfer of an edge between two retained planes | out of scope here; needs its own route in `agent-docs/modify-design.md` Part R (SX9) | include as increment 7 |
| Oblique `Plane`/`Cylinder` edges as `Ellipse3` | increment 6, with the whole-turn convention for a closed rim (§10.5) | keep `FacetedCurve`, or add a separate whole-ellipse curve type |
