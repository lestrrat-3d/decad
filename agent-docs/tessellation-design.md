# Tessellation Design

Normative design for `Body.Tessellate`: the public
mesh contract, the shared chording rules for prism and cup payloads, exact loft
restatement, faceted-body restatement, revolve tessellation, and the private
proofs the mesh boolean consumes. Companion to
`agent-docs/api-design.md` (public surface, "core §N"),
`agent-docs/evaluator-design.md` (analytic evaluator + boolean, "evaluator §N"), and
`agent-docs/verification-design.md` (how bounded results are judged,
"verification §N"). `agent-docs/modify-design.md` owns the cup payload; this document
owns how that payload is tessellated.

A payload row without an implementation is `ErrUnsupported`; no payload returns a mesh before that row's
boundary and area proofs are met. Boolean admission additionally requires the row's occupied-volume proof.
§13 lists the increments T1–T11 that built the rows.

## 1. Contract

`Mesh` is an output, NEVER a body representation (core §3 invariant 1). Its
public surface is:

```go
type Verification int

const (
    VerifyNone     Verification = iota // skip the audits and proofs below
    VerifyBoundary                     // + the facet-contact audit (§9)
    VerifyAll                          // + every proof this payload supports
)

func WithVerification(v Verification) TessellateOption

func (b *Body) Tessellate(ctx context.Context, tol units.Value, opts ...TessellateOption) (*Mesh, error)

func (m *Mesh) Vertices() []r3.Vec
func (m *Mesh) Triangles() [][3]int
func (m *Mesh) SourceFaces() []*Face
func (m *Mesh) Bound() units.Value
func (m *Mesh) BoundaryVerified() bool
func (m *Mesh) VolumeVerified() bool
```

`Tessellate` propagates `ctx` through every cancellable chording,
clearance, triangulation, and audit phase and returns `ctx.Err()` unchanged.
An uncanceled call produces the same deterministic mesh every time.

**`VerifyAll` is the default, and a mesh built at it is the only mesh any
boolean admits.** The request is an ORDERED level because choosing how much work
to do is a total order; what a mesh then publishes is two independent readings,
because the proofs are not a chain. `BoundaryVerified()` reports that every
boundary audit this payload supports ran and passed, the facet-contact audit
included, and with it every held check the body carries unrun
(`agent-docs/verification-design.md`, "Unrun held checks"). Meshing
runs none of them. While one is unanswered, `Body.Tessellate` withholds both
readings and returns the same triangles and `Bound`. A refusal `Verify` has
found is returned at `VerifyBoundary` and above.
Inside a modeling operation the operand mesh is read as if the checks pass,
and the result inherits them. `VolumeVerified()` reports that the occupied-volume proof holds, which
is what admits the mesh to `Union`, `Cut` and `Intersect` (§11). A payload whose
own occupied-volume proof has not landed returns `VolumeVerified() == false` at
every level, exactly as its `symDiffOK` is false (§2), and a stitched
body's volume proof rests on its vertices being exact rather than on more work —
so neither reading is derivable from the other.

Every successful mesh MUST satisfy all rows, at every level:

| Property | Requirement |
|---|---|
| **Geometry** | `Triangles` index `Vertices`; every triangle has positive area; on a `BodySolid`, every directed edge is matched by its reverse and every audited vertex link is one connected cycle; on a `BodySheet`, every component is a consistently oriented 2-manifold WITH BOUNDARY (§1.2); the winding is consistent across every shared edge and outward under the construction's own convention (§4) |
| **Deviation** | `Bound` is a two-sided boundary bound: every point of the analytic boundary is within `Bound` of the mesh, and every point of the mesh is within `Bound` of the analytic boundary |
| **Tolerance** | The chording component is `<= tol`; `Bound` also includes inherited payload displacement and vertex rounding, so it can exceed `tol`. The mesh reports that `Bound` and is not refused for it |
| **Provenance** | `len(SourceFaces()) == len(Triangles())`; entry `i` is the live body face whose patch triangle `i` approximates |
| **Sharing** | Two facets meeting along one analytic edge reuse the same vertex indices; coincident coordinates in separately allocated vertices do not satisfy this rule |
| **Determinism** | Equal payload + equal tolerance + equal level → equal vertex order, triangle order, source-face order, and export bytes. The level changes which proofs are published, NEVER a vertex, an index or an order: a `VerifyNone` mesh and a `VerifyAll` mesh of one body at one tolerance are vertex- and index-identical |
| **Immutability** | Accessors return copies; callers cannot change the held mesh or its proof data |

A mesh built at `VerifyBoundary` or above additionally satisfies:

| Property | Requirement |
|---|---|
| **Embedding** | The facet set is embedded: no non-adjacent facet pair touches, and an adjacent pair meets only along the vertex or edge its indices share (§9; a placement proves it for the faceted body it rounds, and `Verify` runs the check a Boolean leaves, §7). `BoundaryVerified()` is true |

That row is what makes the word "outside" well defined. The Geometry row's
winding is consistent and outward under the construction's own convention at
every level; a self-intersecting closed mesh can carry a positive signed volume
while having points where "outside the body" names nothing, so below
`VerifyBoundary` the outward claim is the construction's convention and not a
geometric statement. `Mesh.Triangles`'s own doc comment states that caveat in
the caller's terms.

`VerifyAll` additionally publishes §2's `areaSlack` and, where the payload
proves one, `volSymDiff`. Below it a mesh publishes NEITHER: it withholds the
proofs it did not run rather than publishing an incomplete term, and its
`VolumeVerified()` is false. `Bound()` and `sourceBound(face)` are published at
every level and are never withheld — a zero `Bound` is a positive claim of
exactness, so there is nothing honest to publish in place of the proven figure,
and §10.1's chain is per patch and per vertex and rests on no facet-pair audit.

The closed-mesh audit is mandatory for every `BodySolid` payload. It counts
directed edges:
each directed edge occurs once and its reverse occurs once. A payload with
several shells or lumps may produce several closed components; the audit is per
whole mesh and permits that. The audit is a safety net after construction, not a
replacement for shared sampling. The facet-contact audit is NOT mandatory: it is
the one audit a level below `VerifyBoundary` declines, and §9 states what runs
in its place.

`tol` is a length magnitude. Wrong kind → `ErrUnitKind`; non-finite →
`ErrNotFinite`; negative → `ErrNegativeMagnitude`; zero → `ErrDegenerate`.
A retired body remains readable, so it may be tessellated. A nil body or a body
with no evaluator payload is rejected before dispatch.

### 1.1 One-entry tessellation cache

Each immutable `Body` may retain one complete successful tessellation. The
cache is bounded to one entry. **Its key is the validated tolerance AND the
verification level**: the exact `math.Float64bits` value of the tolerance after
conversion to millimetres, paired with the `Verification` the call asked for.
Unit spellings that normalize to different represented millimetre values are
different keys, even when they are mathematically close, and two levels at one
tolerance are different keys too. A successful lookup returns the stored mesh
pointer, while the mesh accessors continue to return fresh slices.

**The level in that key is normative, not an implementation detail.** A caller
who asks for a `VerifyNone` mesh at some tolerance, followed by a boolean whose
own internal tolerance lands on the same value, would otherwise be handed the
unverified mesh as a boolean operand — and the boolean's own gates are stated
over a mesh it believes was proven. Keying on the tolerance alone is the single
place this split can go wrong silently.

The entry lives in the body's node (`topo.Body.Tess`, a `topo.TessEntry` that
holds the mesh's node), and a hit maps that node back to the one `*Mesh` that
holds it. The cache pointer is mutable implementation state only. It does not
change the body's logical geometry, topology, measurements, or payload,
and a cached mesh remains read-only through the public API. `Transform`
and `Copy` construct new bodies with independent cache state. They never inherit
the source body's entry, because its mesh names the source's faces.

**A moved revolve, sweep or extrude takes the parts of its source's mesh.** The mesher computes each
vertex unplaced and carries it through the placement last. The first mesh leaves its
unplaced vertices, its triangles and one role per run of triangles (`Mesh.Kept`,
`internal/revolvetess/kept.go`, `internal/compositemesh/kept.go`), and a placement passes them on (`Body.KeptMesh`).
The placement itself builds no mesh. The parts name no body and no face. The mesher
takes them when the body asks for a mesh and its own plan chose the same level and
the same counts. The vertices and the triangles are then those of a fresh mesh, bit
for bit, and a reflection swaps two corners of every triangle as it does there.

The proofs that read placed vertices rest on one length, `shift`: the two rounding
stages of the placements and the stretch of their linear parts times the size of the
body (`internal/keptmesh`). Up to a rigid motion each vertex lies within `shift` of the
source's. The figures follow from it:

- The bounds of a revolve's vertices, faces and volume come from their own formulas (§10, §11)
  at the new placement. The rounding of that placement is read off the moved vertices, exactly
  as a fresh mesh reads it (`revolvemesh.PlacedRound`), so the distances are the fresh mesh's.
  The areas they need are the source's, grown by `shift`.
- The area slack keeps the source's cell terms, which read no placement: a circular
  cell is widened by the meridian's own displacement, and the source charged at least that.
- The mesh encloses a positive volume while the source's volume exceeds what a move of
  every vertex by `shift` can sweep.
- The first mesh proves the area and the separation of its facets at a displacement
  with room for a move of 1024 mm, and at its own displacement where that is refused.
  Where the work ceiling refuses at room, the walk that counts the pairs also counts them at
  the mesh's own displacement, and a mesh refused at both is not counted again.
  The moved mesh reads those answers while `shift` and its own displacement fit in the
  room. Otherwise its own vertices are checked.

A sweep of several spans keeps the joined mesh. Each span's mesher leaves the unplaced
vertices and the room of its own facet checks, and the joined mesh adds the room of the
checks between spans. All of them must hold the move. No figure needs a span's formula:
the linear map from one placement to the other carries the source's mesh and body along
together, and each moved vertex lies within `shift` of its image. With `e` the sum of the
stretch of both placements, the map changes a length by at most `e`, an area by at most
`2e` and a volume by at most `8e` of itself (`keptmesh.Move`). So each distance and the
volume between mesh and body take that part of themselves, the area slack takes it of the
areas of mesh and body, and each takes what a move of every vertex by `shift` adds.

The work ceiling of the contact checks (§5) reads boxes that turn with the body. The kept
mesh is therefore admitted at its own placement, span by span and between spans
(`Room.Admits`). Where the ceiling refuses it, the body is meshed anew and the fresh mesh
decides, so a refusal never depends on whether the source had a mesh.

Where one of these does not hold, the body is meshed anew. A revolve or sweep mesh with
refined counts or a free-form section leaves no parts.

An extrude keeps the parts that read its section alone: the chorded loops, their proven
clearance and the triangles of the caps (`internal/prismtess/kept.go`). They serve the
same section and levels at the same chord. The vertices, the mesh check and every figure
are computed anew, so they are those of a fresh mesh, and a figure of zero stays zero.

`Verify` also holds a cache of its own for the length of one call. It meshes
each body once, at one chord, for every pair that reaches the read-only mesh
intersection (`agent-docs/interference-design.md` §5.3). That call-scoped cache fills
this one as a side effect, through the same entry, so its key rule applies to
those meshes too.

Validation of context, body, tolerance, and payload precedes cache lookup. A
cache hit still checks cancellation immediately before returning. Errors,
refusals, cancellation, and partial work never populate or evict an entry. A
successful build performs one final cancellation check before publication.

Concurrent cold calls do not coordinate: each caller may independently build a
mesh for the same missing key. Each complete success may replace the one entry,
and the last completed success wins. A caller that loses that race still
returns its own complete mesh; later hits return whichever success was stored
last. Cache operations are race-safe and do not mutate payload or mesh data.

### 1.2 The sheet audit

**A `BodySheet` payload runs the manifold-with-boundary audit in the
closed-mesh audit's place**, over the same directed-edge count and with the
same safety-net role:

| Requirement | Statement |
|---|---|
| directed edges | each directed edge occurs at most once; an interior edge's reverse occurs exactly once; a free boundary edge has no reverse |
| orientation | every interior edge's exactly-one-reverse is proven by the count above, which is the whole of what this audit decides about orientation |
| free boundary | every mesh free edge lies on a body free edge, and every body free edge is covered by mesh free edges |
| vertex links | every stored vertex's combinatorial link is ONE connected component that is either a cycle, every link vertex at degree two, or a path, exactly two link vertices at degree one and the rest at degree two |

The orientation row's OTHER half — that the shared winding matches the
shell's own positive side (`agent-docs/surface-design.md` §2.3) — is never audited
here. It holds by CONSTRUCTION: the mesh is built from the walls with the
payload's own winding, so a facet and its neighbor already traverse their
shared edge in opposite senses before any audit runs. A per-triangle sign
test against a bounded `Face.NormalAt` would add a geometric admission gate
where construction already proves the answer, which `CLAUDE.md`'s
reject-only rule forbids, so the tests assert it directly instead of this
audit re-deriving it.

The signed-volume orientation audit §4 runs after the directed-edge closure
audit applies to a CLOSED mesh only and never runs here: on an open mesh that
sum is anchor-dependent, since nothing pins where the missing material would
have been, and it decides nothing.

The free-boundary row's chain count, on both sides, is a CONNECTED-COMPONENT
count, never an edge count. A face's free boundary can carry several free
Edge objects that are nonetheless one connected chain — two rims sharing an
interned vertex, which a revolve wall meeting the axis produces, are one
chain, not two — and the mesh side's own free directed edges are grouped the
same way, by connected component over vertex indices. Counting free Edge
objects, or free directed edges, instead of components would disagree with
the other side on exactly that case.

A sheet vertex's link needs its own rule because a closed mesh's link, one
cycle at every degree-two vertex (§9), is not what a boundary vertex has: a
free edge's two endpoints each have a link that is an open PATH, terminated
by the two free edges meeting there, not a cycle. The vertex-links row above
admits either shape, one connected component that is a cycle or a path, and
refuses anything else — more than one component, or a fork — with
`ErrUnsupported`.

A sheet with no free edge is CLOSED: every directed edge then has its
reverse, so the free-boundary row holds vacuously and this manifold-with-
boundary audit is what a closed sheet runs. It passes for the same reason
the closed-mesh audit would, since the two audits agree completely once there
is no free edge to tell them apart.

Every other row of §1's table binds a sheet mesh unchanged, and so does §1.1's
one-entry cache. Both audits in this section's table run at every verification
level: they are linear in the facets and the vertices, and they are what §1's
Geometry row rests on for a sheet, so a `VerifyNone` sheet mesh runs exactly the
pair a `VerifyAll` one does.

**§1's table states no vertex-link requirement for a `BodySolid` mesh, but
§12's "a vertex link is not one connected cycle" refusal row assumes one
runs.** A payload calls `tessellation.RequireVertexLinks` on its solid branch, beside
`internal/tessellation.RequireClosedMesh`, only where it welds or joins independently walked or independently
authored geometry (the revolve, composite sweep, cap-blend, chamfer and stitched-solid paths, e.g.
§2's `stitchPayload` row, `internal/stitchtess/stitch.go`). Nothing upstream proves a pinched vertex cannot occur
there, as a single swept prism or cup section's own construction does for those. A payload that does not call it
has no such audit.

**The free-boundary row's attribution needs no role at all for an OPEN
stitched sheet's mesh** (`stitchPayload`, T8), unlike every other sheet row
above, which attributes by the role this evaluator's own build stamped on a
face it created. `stitchPayload.TriFaces` names the live rebuilt `*Face` of
an all-planar triangle directly. T10's source-to-live pairing names that
face for a revolve-backed triangle. `Body.Edges()`'s own `Faces()` reads that
identical pointer back off the same rebuilt topology
(`agent-docs/surface-design.md` §10), so `topobuild.RequireSheetMesh` numbers
the body's faces in order and hands both the per-triangle grouping and
`topobuild.FreeChainCountsByFace`'s per-`Edge` grouping to
`internal/tessellation.RequireSheetBoundary` as those numbers, and pointer
identity is what still groups them — never by a role that two independently welded operands could
share (§4). This audit's own admission gate is unmodified for a stitched
face set: it was written against a role-keyed attribution and holds
unchanged against a pointer-keyed one, since it only ever compares face
identities, never a role string.

**A sheet mesh carries no occupied-volume proof, so §11 never admits it to a
boolean.** That follows from §11's own rule rather than adding one: admission
is on the occupied-volume proof, and a body that encloses no region has no
occupied volume to prove. `export.STL` and `export.OBJ` still write a sheet mesh —
both formats are triangle lists and neither requires closure — and `STL`'s doc
comment states that an open body produces a file that is **not** a solid, so a
caller learns it before handing the file to a slicer rather than after.

A chain `Sweep`'s radial line/half-circle composite (`agent-docs/sweep-design.md`
§15.8) uses the same sheet audit; other composite chain sheets refuse. Its
straight wall contributes one exact quad; the half-annulus contributes angular cells sampled with exact-turn trig
intervals. Both walls reuse the source-indexed join vertices. The outer
radius bounds each chord's sagitta, and certified station errors add to the
per-face boundary bound. At `VerifyAll`, each face's certified area interval
and exact facet-area intervals bound the sheet-area difference. `VerifyNone`
keeps the same facets and withholds the area and contact proofs. The sheet
never publishes an occupied-volume proof.

## 2. Private proof record

The public surface exposes only `Bound`; the evaluator also keeps private proof
data on every `Mesh`:

| Proof | Meaning | Consumer |
|---|---|---|
| `sourceBound(face)` | two-sided displacement between the true trimmed operand face patch and the held facets used by the current boolean; analytic faces carry every current trim/chording, coordinate-construction, and placement displacement, and faceted faces carry inherited/composed boundary-certificate error | boolean hidden-tangency pre-pass |
| `areaSlack` | cut-stable upper bound on area error: the integral of absolute local true-vs-held area-density error under the certified correspondence, plus separate trim and coordinate-movement allowances | boolean result area bounds |
| `volSymDiff` + `symDiffOK` | upper bound on `volume(TrueBody △ MeshSolid)`, present only after that payload's occupied-volume proof lands | boolean operand error composition |
| `vertexBound` | optional per-vertex displacement `β(v)`: a true boundary point lies within `β(v)` of each held vertex, and each facet's true piece within the largest of its corners' `β` (`agent-docs/faceted-vertex-bounds-design.md` §2); when present, every `sourceBound(face)` is that corner maximum over the face's own triangles, and a mesh without it reads `β(v)` as the largest `sourceBound` over the faces its facets touch (§2.1 there) | mesh boolean per-vertex composition |
| planar record | optional (`topo.PlanarRecord`, prism meshes and BRep meshes without blend bands or a stretching placement): on each planar face, the chords its curved trims leave and how far from them the chording can move the true face, and per facet the bound away from that region, its corners' store plus the section and axial terms (`tessellation.PlanarFacetRecord`); it is keyed to the vertex and triangle arrays, the global bounds and the face-bound map, so a copy that moves, widens or swaps any of them drops it (`topo.Mesh.Planar`), and a gap shift that translates the whole mesh restates it (gap-tolerance §5.2). A face with no curved trim lists no chord | mesh boolean operand vertex, facet and slab bounds, and the proximity gate's local slack where a contact stays clear of every chord |

`sourceBound` is mandatory for every returned mesh, at every verification
level. `areaSlack` and `volSymDiff` are mandatory for a `VerifyAll` mesh and
are WITHHELD below it: a level that did not run those proofs publishes no term
for them, leaves `symDiffOK` false, and so never reaches a boolean at all. That
withholding costs a caller nothing it can consume — §11 admits only a proven
operand, and the mesh boolean is `areaSlack`'s only consumer — while publishing
a partly composed term would widen what the mesh asserts past what it proved.
`volSymDiff` is mandatory before a boolean may consume it; a payload without that proof may return an
export-only mesh with `symDiffOK == false`. `Mesh.Bound()` is the
maximum `sourceBound` over the body, for every payload class. For an analytic
payload, each source bound includes every displacement introduced by the
current tessellation, including trim chording and every proven coordinate-
construction and final-placement rounding allowance. A planar carrier does not
make a trimmed patch exact: zero requires proof that the held polygon equals the
true trimmed patch and that its stored coordinates add no displacement.
A faceted restatement publishes the payload's own per-vertex record, and
each face's bound is the largest facet bound over that face's own facets, a
facet's bound being the largest of its corners' vertex bounds
(`agent-docs/faceted-vertex-bounds-design.md` §2, §4.4). It is zero only when every
corner of every facet of that face is held exactly. A proof is rounded up at
every sum/product that could understate it. A non-finite proof is a refusal,
never an infinite bound.

A `facetedPayload` boundary certificate MUST retain the global `MeshBound`,
the largest facet bound over the held mesh, beside its per-vertex record. Every
per-face value is at most `MeshBound` and covers every true patch mapped to
that face. A payload whose per-vertex record is missing or does not match its
mesh is an invariant failure; it NEVER falls back to zero.

`areaSlack` is computed from non-cancelling local bounds. For each certified
true-to-held patch correspondence, integrate the absolute local area-Jacobian
difference, then add trim and coordinate-movement allowances separately. This
is stronger than taking an absolute difference after integrating a patch or a
whole boundary: opposite-sign error may cancel at either scale, but a later
boolean can retain only one sign.

`volSymDiff` is about occupied volume, not signed volume. A mesh can have the
right signed volume while losing material outside one wall and gaining the same
amount inside a hole. Cancellation is forbidden.

The payload table is normative. Its lowercase work names (`sweptVolumeAllow`, `perturbedAreaUpper`,
`perturbedTriangleAreaAllow`) are the exported `proofbound` functions of those names. Its `prismPayload` row covers an analytic and a
free-form wall alike: a section carrying a free-form (Tier A NURBS) wall chords
through `agent-docs/spline-design.md` §10 P5's own dyadic station chain, whose sagitta,
station rounding, area slack and occupied-volume terms enter the same columns an
analytic walk's do (`agent-docs/tessellation-reach-design.md` §5).

| Payload | Geometry source | `sourceBound(face)` | `Bound` | `areaSlack` | `volSymDiff` |
|---|---|---|---|---|---|
| `prismPayload` | one chording per recorded section loop, shared by walls + caps | wall sagitta; each cap's maximum curved-trim sagitta; plus `sectionDelta`, per-end axial displacement, and proven coordinate/placement rounding; zero only for an exact held trim with exact stored coordinates and no section displacement | max per-face source bound | non-cancelling wall error + both cap circular-segment deficits + coordinate-movement allowance + section-displacement area (§5) | section symmetric-difference allowance × sweep height + coordinate swept allowance (§5) |
| `patchPayload` | one chording per recorded outer or hole loop, shared by the sole planar face and its free rims | maximum trim sagitta across all loops plus the largest recorded-station, frame-lift and placement displacement at a triangle corner | the single face's source bound | one planar chord-segment deficit per curved walk plus each triangle's coordinate-movement allowance at `VerifyAll` | no occupied-volume proof; `symDiffOK == false` for a sheet |
| `cupPayload` | one chording per outer/cavity loop, shared by walls + floors + rims | wall sagitta; each floor/rim patch's maximum curved-trim sagitta; plus `zDelta`, the offset displacement on every face the offset region bounds (its walls, its own cap, every rim), and proven coordinate/placement rounding; zero only for an exact held trim with exact stored coordinates and no offset displacement | max per-face source bound | non-cancelling per-wall/per-planar-patch error + coordinate-movement allowance + the offset region's displacement area on its cap and on the rims, and its displacement length over its height | outer-prism + cavity-prism allowances + offset displacement area × the offset region's height + coordinate swept allowance (§6) |
| `loftPayload` | held wall triangles plus both cap ranges for a solid; only `tris[:walls]` for a sheet | the payload's facet departure `absSumUpper(matchedDelta, maxTwistOffsetUpper)` (loft §5.2), zero only when both terms are zero | that facet departure | the payload's nonnegative per-triangle perturbation and wall area-gap terms; its cap allowances also remain on a sheet as conservative excess | solid: `sweptVolumeAllow` plus `wallLeg`, `skirtLeg` and `twistVolumeUpper` (loft §8.1), `symDiffOK == true`; sheet: no occupied-volume proof, `symDiffOK == false` |
| `unstitchPayload` | triangulate a straight planar face or extract its attributed facets from the original body's mesh at the requested verification level | source face bound under the placement, plus placement rounding; planar faces use their vertex and axial bounds | max per-face source bound | planar facet perturbations or the source face area interval against its exact facet-area sum | no occupied-volume proof; `symDiffOK == false` for a sheet |
| `chainLoftPayload` | the audited triangular sheet faces and shared vertices held by `LoftChain` | the largest vertex bound of each face | max per-face source bound | each source face's certified area interval against its exact held-triangle area interval | no occupied-volume proof; `symDiffOK == false` for a sheet |
| `revolvePayload` | one meridian chording + one global angular sequence, then final rigid placement | current meridian + angular displacement for that analytic patch, plus construction rounding `deltaC`, final-placement rounding `deltaR` and the meridian's `ReadingDelta` (section displacement or junction-blend rounding, plus arc shift); `deltaC + deltaR` for otherwise exact planar patches | max per-face source bound (§8) | integral of absolute local true-vs-held area-density error + cap deficits + construction/placement area allowances (§10) | meridian/angular + construction/placement homotopy allowances (§11) |
| `facetedPayload` | held polygons + inherited boundary certificate | the largest facet bound over that face's own facets, each the largest of its corners' per-vertex bounds, which the restatement publishes as the mesh's own record | max per-face source bound | payload's composed slack | payload's composed symmetric-difference bound |
| `capBlendPayload` | `agent-docs/tessellation-reach-design.md` §7 owns this row: one count per wall walk shared by the trimmed side wall, the band patch and the cap contour | that document's per-patch term table | max per-face source bound | that document's per-patch composition | that document's §7 slice-wise proof — the chord-polygon segment integral over the trimmed and band ranges plus `sweptVolumeAllow` over the per-vertex motion — with `symDiffOK == true` for a band whose every corner is a line-line miter or an exactly G1 join, or a whole turn; `symDiffOK == false` for every other band |
| `stitchPayload` | the triangle set `Stitch`'s own build assembled and audited (`agent-docs/surface-design.md` §6.4), all-planar only (`stitchrecord.AllTetrahedronEligible`), CLOSED or OPEN; attributed by the payload's own recorded per-triangle live face, never by role (§4) | the largest `Vertex.Bound()` over the vertices that face's own triangles touch; zero only when every one of them is | max per-face source bound | `perturbedTriangleAreaAllow` per triangle at that triangle's own largest vertex bound, summed through `absSumUpper`; zero wherever every vertex bound is zero | zero, `symDiffOK == true`, for a CLOSED body (`b.Kind() == BodySolid`) whose every vertex carries a proven bound of exactly zero (`stitchbounds.ZeroBound`) and whose lumps `stitchrecord.FaceLumpsProvenSeparate` proves separate: every held vertex is then the true boundary vertex, every triangulated polygon is that face's own exact `Line3` boundary, and ear clipping tiles it exactly, so the held triangle set occupies exactly the denoted volume; `symDiffOK == false` for every other case (open, curved/mixed, placed, or certificate-welded) — the tetrahedron sum there proves only SIGNED volume, never the occupied-volume symmetric-difference bound this row requires before a boolean may consume it |
| `sweepPayload` | one-span reduction or composite shared-station grid (below) | reduction bound plus join movement | max per-face | reduction slack plus join area movement | span `volSymDiff` plus join swept volume; sheets publish none |
| `helicalsweep.Payload` | audited shared rings and terminal fans | finite upper displacement for all span and cap cells | largest interpolation and coordinate departure | cell cross-product error | oriented boundary homotopy, as specified in [Helical path](sweep-design.md#18-helical-path) |
| `twistedSweepPayload` | §17.1's one Loft or §17.3's sewn Loft cells; triangles map to one live Sweep Face per source wall | true-to-facet departure plus Loft vertex movement | max per-face source bound | mixed straight-path walls: local absolute area-density gaps; caps: positive source-plus-held charges | horizontal-section tube, axial station movement and Loft occupied-volume bounds, summed per cell for §17.3; `symDiffOK == true`; the plane-local terms of every column take the placed basis's charge (`agent-docs/sweep-design.md` §17.5) |
| `compositeTwistedSweepPayload` | §17.2's line and cardinal quarter arc, held by one line Loft and eight arc Lofts; every triangle maps to its merged live Sweep Face | per-cell true wall-to-facet departure plus Loft's held-vertex bound | maximum per-face source bound | exact held triangle area interval against the true straight and curved wall area interval | per-cell boundary-homotopy swept volume plus each Loft's ideal-to-held allowance; the total must stay below true volume, with `symDiffOK == true`; the plane-local terms of every column take the placed basis's charge (`agent-docs/sweep-design.md` §17.5) |
| `mitredSweepPayload` | the held triangles of `agent-docs/sweep-design.md` Table BM, two per planar wall quad plus both caps, attributed by each triangle's recorded face; a tolerance below `delta` is `ErrUnsupported` (§7's rule) | the largest `vertexBound` over that face's own triangles, where each vertex's `vertexBound` is its own gap to its exact rational, rounded up (sweep §16.3); zero for a face whose every corner rounds exactly | `delta`, the largest `vertexBound` | `perturbedTriangleAreaAllow` at `delta` per triangle, summed through `absSumUpper` | `sweptVolumeAllow(delta, perturbedAreaUpper)`, `symDiffOK == true`, which admits it to the mesh boolean (sweep Table DM row DM3) |
| `coilPayload` | the held triangles of `agent-docs/helix-design.md` §5, walls attributed to their segment's `side(i, j)` face and caps to `capStart`/`capEnd`; a tolerance below `delta` is `ErrUnsupported` (§7's rule) | the largest `vertexBound` over that face's own triangles, each vertex's `vertexBound` its `β` (helix §5.4, the shifted correspondence's departure plus the cell's largest station rounding) | `delta`, the largest `β` | helix §8.1: per wall cell `cellTwistAreaProjectedAllow` on the held corners, the held-to-true-corner bilinear term at the largest station rounding, and the closed-form bilinear-to-true density term; `perturbedTriangleAreaAllow` at `delta` per cap triangle | helix §8.2: `sweptVolumeAllow` at the largest station rounding over `perturbedAreaUpper`, plus the wall homotopy's per-cell sweep under helix §5.4's shifted correspondence, `symDiffOK == true` |
| `stitchPayload` (curved source) | copy a complete source sheet's attributed mesh when Stitch makes no weld; §10.2 also accepts a proven revolve sibling weld | source face bound with placement stretch and rounding | max mapped per-face bound | the stitched body's certified area interval against the exact held-triangle area sum | no occupied-volume proof; `symDiffOK == false` for closed and open results |
| `bodyPatchPayload` (all-planar) | triangulate each live `Plane`/`Line3` face over one shared vertex table; orient new fills against the source facets; reverse the set under a reflected placement | largest bound of vertices used by that face, plus its `AxialDelta`; every face requires zero `normalBound` | max per-face source bound | sum of per-triangle `perturbedTriangleAreaAllow` at the triangle's largest vertex bound plus its face's `AxialDelta` | no occupied-volume proof; `symDiffOK == false` for every `BodySheet` result |
| `bodyPatchPayload` (circular prism source) | replay the one-circle source prism's wall chording; fill one or both end rings with triangles over the same station indices; map all facets to live faces | source wall's proven bound, or the filled rim's sagitta under the source frame's stretch plus the source coordinate and axial bounds; later rigid placement adds its linear stretch and point rounding | max per-face source bound | compare exact held-triangle area intervals with each live face's certified area, summing the nonnegative gaps | no occupied-volume proof; `symDiffOK == false` for every `BodySheet` result |
| `chainPayload` | read straight off each wall's own `Face` -> `Loop` -> `CoEdge` -> `Vertex`, an exact planar quad per `LineSeg` segment (`agent-docs/surface-design.md` §13.4 Table G); curved walks use certified stations with section and axial displacements (`internal/chainrecord/tessellate.go`) | for planar walls, the largest corner `Vertex.Bound()` plus `sectionDelta`; for curved walls, certified sagitta plus station storage and section displacement | max per-face source bound | the per-triangle perturbation each vertex bound admits, plus the free-form wall chording allowance or `sectionDelta`'s wall-length term | no occupied-volume proof, `symDiffOK == false`, permanently (`agent-docs/surface-design.md` §10); a `chainSweepPayload`'s one-span straight reduction wraps this row unchanged (`internal/sweeprecord`'s `FinishChain`) |
| `chainSweepPayload` (one arc) | certified meridian and shared junction rings of an off-axis line and circular chain, at the denoted angular sequence (sweep §15.9) | meridian and angular chord sagitta with frame stretch, plus bounded true-source-to-stored station displacement | max per-face source bound | non-cancelling Revolve `CellSlack` and path-axis/source/angle Jacobian difference per angular cell, plus `CoordinateAreaAllow` | no occupied-volume proof; `symDiffOK == false` for this sheet |

A chain-fed sheet chords its straight, circular and free-form walks with `tessellation.SampleLoop`
and its existing certified stations.
Both rims reuse the same stations; the four endpoint vertices are the source wall's held vertices.
Neighbouring walls reuse their held junction vertices. The mesh charges each interior station's plane
and placement rounding, the certified sagitta, and
the per-facet coordinate movement. It reverses its winding after a reflection and runs the sheet
mesh audit. Chording contributes its certified wall-area allowance. The chord budget excludes the
section displacement. Each station carries its own axial level
displacement, and the area allowance includes the section displacement over the bounded height.


A chain Revolve with one straight meridian strictly clear of its axis uses the chain arc Sweep
mesh's two endpoint rings and certified angular stations. Full-turn rings wrap without a seam;
partial turns retain both angular ends. Source-axis and placement bounds, chord sagitta and area
allowance follow the same proofs as that Sweep. A straight meridian may end on the axis when the
source and held-axis enclosures both prove
the radius exactly zero. That endpoint uses one pole vertex shared by its fan; near-axis snaps
remain unsupported. A chain of straight off-axis meridian walks shares each junction ring between
its adjacent walls. One angular count covers every wall, and each wall carries its own source and area
allowances. An exact pole is admitted only at a free end. A chain of circular and straight meridians
with positive certified axis clearance uses certified meridian chords and shared angular rings.
Each station is checked against the recorded axis and placement bounds. The source face area interval
bounds its difference from the exact facet-area sum. One circular meridian can also use a single exact free pole when the whole meridian is proven
non-negative. Its pole uses one shared vertex and a triangle fan. Free-form
meridians, axis-line walks and uncertain snapped poles remain unsupported. Multiple off-axis straight and circular chains can carry cut displacement: certified meridian stations
include the recorded displacement, all chains share one angular sequence, and exact facet-area
intervals are compared with their source faces. The
open-sheet audit and facet contact audit run before a verified mesh is returned.

### 2.1 Where the volume error lies

A mesh may also say where its volume error lies (`topo.LocatedError`, held in
`Mesh.Located`). It is a list of cells, each a box and the most error volume in
it, and a `Rest` that may lie anywhere. Together they cover
`TrueBody △ MeshSolid`. `Within` adds `Rest` and every cell that meets one of the
boxes it is given, and never exceeds `volSymDiff`. An operation that changes a
body in one region reads there only the error of that region.

- **Key.** The record is keyed to the mesh's vertex and triangle arrays and its
  `volSymDiff`. `Of` drops it for any other mesh or total, so a stale one is
  never read. A mesh without one is read as one cell, its whole error in its box.
- **Prism walls** (`internal/prismtess`). Each circular chord's sliver has one
  section over the whole height, so it is cut into 16 equal lengths. A loop with
  a free-form walk states no record.
- **Stacked walls** (`internal/stackedrecord`). Each circular chord of a column is cut the same way over the column's
  height. Every other term of the stacked proof joins `Rest`. A lifted stack states no record. These cells serve only
  the Boolean that reads the stacked body (`LocatedError.Here`): its result records that operand as one cell, so that a
  later sum of many rounded-up cells never exceeds the figure it stood for.
- **BRep walls** (`brepwallmesh.WallMesh.ErrorCells`). A circular wall's sliver
  is cut into 8 equal lengths. Every other wall's error joins `Rest`.
- **Revolves** (`internal/revolvetess`). One angular step maps the ideal mesh and
  the body onto themselves, so each meridian chord's error lies in equal shares
  in its angular intervals. A straight wall of constant radius is also cut into 8
  equal lengths. A free-form generator's error joins `Rest`.
- **Coil walls** (`internal/coilshell`). Each wall cell is one cell of the record (`agent-docs/helix-design.md`
  §8.2), and the held-to-true corner move is one more cell, the coil's box. A coil with a cap triple that may turn over
  states no record (§8.1).
- **Composite sweeps** (`internal/compositemesh`). The composite keeps each span's cells on the spans' own record, and
  the volume its station welds swept joins `Rest`. A span whose mesher states no record is one cell. Like a
  stack's, these cells serve only the Boolean that reads the sweep (`LocatedError.Here`). A placement that restates the
  kept mesh maps the cells (`LocatedError.Image`) through the inverse of the old placement and then the new one. `r3`
  inverts by the transpose, so each box also grows by the two placements' orthonormality defect times its reach.
- **Chamfer cutters** (`topo.AppendTubes`). A cutter's facets each lie within the cutter's bound of the true surface
  they stand for, and moving each true piece straight onto its facet stays within that distance of the facet. So the
  error lies in the points within the bound `β` of the facets. Each facet has one cell, with the volume of its tube,
  `2Aβ + (π/2)Pβ² + (4/3)πβ³` for area `A` and perimeter `P`. This is not the product §11 forbids: the tube holds
  both senses of the error. `β` includes how far the
  corners are off by rounding and by the shortcut at tangent junctions (`MeshRims.Place`). A facet that stands for a part
  of a plane (`MeshRims.Flat`: the bevel along a line, the cutter's caps) moves within that plane first, so its tube has
  only the radius `Place`. A cutter of lines alone is its own true solid and has no such error.
- **Exact run chamfers** (`internal/runchamfer/located.go`). Each chord column of the bevel is one cell, and the error
  of its straight part is cut into 16 equal heights. The swept and rounding volume joins `Rest`.
- **Bores past both ends** (`internal/revolveboretess/located.go`). A `revolvebore` record whose tool runs past both
  ends keeps the cells of the parts it places; a part that states none is one cell, and the projection volume joins
  `Rest`.
- **Boxes.** A cell is the box of the chord's held corners, grown by the sagittas
  that bound the sliver and by the coordinate displacement.
- **Rounding.** The coordinate, section and placement stages sweep the whole
  boundary, so their volume joins `Rest`.
- **Size.** At most 16,384 cells are kept. A longer list joins its neighbours in
  pairs until it fits.
- **Maps.** A placement and a uniform scale map each box and grow it by the
  map's rounding (`LocatedError.Image`). A gap shift, a view and a blend keep the
  cells and add the volume they moved to `Rest` (`LocatedError.Moved`).

### Composite sweep shared grid

A composite Sweep plans one chord count per recorded line or circular profile
segment before it meshes any span. The count is the largest minimum its prism
and Revolve reductions require at the requested tolerance. Both reductions
recompute their sagitta, area and occupied-volume terms at the chosen count.
They may use different angular counts along different arc path spans; each
span uses one angular sequence across all its profile walks.

The composite mesh maps each span's endpoint ring by the profile segment's
station index. A join uses the preceding span's stored vertex. The next
span's exact dyadic distance to it must fit within both spans' source bounds;
that distance is then charged as coordinate movement to every affected
source face, to per-triangle area slack and to the span mesh solid's swept
volume. Internal cap triangles are omitted from the final boundary. Their
two triangulations tile the same planar polygon because they use the same
ordered station vertices. The final mesh uses only the outer two caps for a
solid and no caps for a sheet.

Each span runs its own positive-area and facet-contact audits. The combined
mesh runs the closed-boundary or sheet-boundary audit, vertex-link audit,
positive-area audit and cross-span facet-contact audit. The cross-span audit
charges construction and placement coordinate movement, including join
movement. It reads its pairs from the revolve audit's box sweep over the facets
whose box comes within the margin of another span's box. The sweep lists
every pair the box-gap test keeps and every pair sharing a vertex. It audits
them in the all-pairs walk's order, so it returns the same first refusal. Chording is covered by each span's own proof and by the analytic
composite separation audit. For a solid, the occupied-volume symmetric
difference is at most the nonnegative sum of each span's bound and its
join-movement swept-volume allowance. No generic `Bound × Area` replacement
is used. A sheet publishes no occupied-volume proof.

The current adapter chords `FitSplineSeg` profile walks at the smallest
meridian target across its spans. It refuses other free-form profile kinds and
meridian poles. It also refuses a span whose resolved walk order or station
count differs from the shared plan, and a shared section whose coordinate gap
exceeds the two-sided source bounds. All such refusals are `ErrUnsupported`.

### `loftPayload` exact restatement

A `loftPayload` already holds the cap triangles from its polygon-with-holes
triangulation and the wall triangles loft §5.1's Table C gives every cell of
every loop, over the chord-cell sequence loft §7 counts. Its
construction normalizes the complete triangle shell to a positive signed
tetrahedron sum (loft §5), and the crossing audit proves it free of
non-adjacent contact. A solid copies the complete set. A sheet copies the
recorded wall range and omits both cap ranges; its free boundary attributes to
the body's recorded free `Edge`s through each wall triangle's live source face.
`Tessellate` MUST NOT chord, retriangulate, move, round, weld, or otherwise
alter a loft facet.

**The restatement is exact; the BOUNDS are the payload's own.** The mesh is the
held triangle boundary itself for a solid, and the held wall boundary for a
sheet. Tessellation introduces no displacement of its own. `sourceBound(face)`
and `Bound` are the payload's own facet departure
`absSumUpper(matchedDelta, maxTwistOffsetUpper)` (loft §5.2 — the
payload's `Bounds.Bound` remains `absSumUpper(delta, sectionDelta)` and is NOT
this one),
`areaSlack` is the per-triangle perturbation sum loft §8's own `Area` bound
composes. For a solid, `volSymDiff` composes `sweptVolumeAllow(delta, areaUpper)` with
loft §8.1's per-cell `wallLeg`, its `skirtLeg` and the unsigned
`twistVolumeUpper`, which the mesh needs because it holds the uncorrected
triangles. A solid publishes that occupied-volume
proof with `symDiffOK == true`. A sheet publishes none and keeps
`symDiffOK == false`. Its retained nonnegative cap-area allowances
conservatively bound its wall-only area gap without subtracting any proof
term. **A CHORDED loft's `areaSlack` carries the two further terms its own
`Area` bound composes**: the wall's
three-leg area gap — `cellTwistAreaAllow` for the held-to-bilinear leg,
`cellChordCurveAreaAllow` for the bilinear-to-ruled leg, and
`cellStationShiftAreaAllow` for the held-corner-to-denoted-station leg the
first two stop short of — beside the two
caps' `capAreaAllow`, each owned by loft §5.2's table or §8.1's wall
paragraph, which carry every derivation and refusal this restatement spends. A
loft whose published `matchedDelta` and `maxTwistOffsetUpper` are both exactly
zero under loft §5.2's conditions is admitted
to the mesh boolean as an all-planar zero-bound operand; every other loft's
mesh is admitted as an ordinary positive-bound all-planar operand instead,
through the same per-pair rim composition every other nonzero-bound operand
already uses (§11 step 7). Loft §5.2 owns when each published term is zero; admission
follows those two values for a solid. A sheet runs §1.2's two audits in the
closed-mesh and signed-volume audits' place; the source-face audit applies to
both kinds.

## 3. Shared curve chording

Prism, cup, and revolve tessellators read the evaluator's payload, NEVER live
sketch input. They use the same recorded-walk normalization:

1. Convert every `CurveSegment` to the evaluator's line/circle walk.
2. Coalesce consecutive pieces that the analytic body already merged into one
   face. Preserve all source segment indices on that walk.
3. Sample each coalesced walk exactly once.
4. Reuse those samples at every incident face.

A line contributes its start point; its end is the next walk's start. A circular
walk of radius `r` and parameter span `theta` uses `n` equal subarcs. Station `k`
sits at angle `th0 + k·theta/n` and point `(cu + r cos th, cv + r sin th)`, every
product rounded before its sum (`tessellation.CircularStation`, and the cap-ring
stations of a cap blend): arm64 would otherwise fuse those multiply-adds, which
amd64 never does, and a held station, the mesh and every exported file built on
it would carry different bits per architecture. A subarc's
TRUE sagitta is `2 r sin²(abs(theta) / (4 n))`, and the sagitta the tessellation
publishes and decides on is the proven upper bound:

```text
s(r, theta, n) = r theta² / (8 n²)
```

That bound follows from `sin x <= x` at `x = abs(theta) / (4 n)`: the inequality
holds on the whole nonnegative axis and is elementary, so `s` needs no trig call
and rests on no accuracy contract for one. That is why the true closed form is
not the published sagitta — Go states no ulp bound for `math.Sin`, so a formula
that calls it cannot carry the word PROVEN, and its result also moves with
FMA contraction between architectures. `s` is evaluated with its numerator
outward-rounded, its denominator `8 n²` left exact (every admitted `n` keeps
`8 n²` inside float64's exact-integer range, and outward-rounding a DIVISOR
would tighten the quotient — the wrong direction for an upper bound), and the
single quotient outward-rounded once. Outward rounding cannot rescue an
UNDERFLOW, though, and both the `theta²` product and the final quotient can
reach zero from operands that are each positive; `s` is therefore never
published as ZERO for a positive `r`, `theta` and `n`. A float evaluation that
lands on zero falls back to the same quotient taken over the rationals — `r` and
`theta` are float64 and hence exact, and `8 n²` is an exact integer — rounded
outward to the smallest positive float64. `s` exceeds the true sagitta by the
factor `(x / sin x)²`, which is `pi²/9` at the coarsest chording a closed walk
reaches (`n = 3` over a full circle) and falls toward 1 as the chording refines.

Choose the smallest `n` whose `s` fits its positive budget `b`. Let `nMin` be
the walk minimum. First evaluate `s(r, theta, nMin)`; when it is at most `b`,
choose `nMin` without evaluating an inverse. Otherwise clamp `q = b/(2r)` to
`[0, 1]`, compute `dTheta = 4 asin(sqrt(q))`, and seed the checked search with
`ceil(abs(theta)/dTheta)`, clamped to `nMin`. That inverse solves the TRUE
sagitta, so it is a seed only and never a decision: every accept/reject below it
compares `s` itself against `b`. Decrement while `n-1` remains at least `nMin`
and its `s` fits, then increment while `n` does not fit. This downward-then-upward
correction applies to every section, meridian, and global angular inverse. If a
positive `b` makes `q` or `dTheta` underflow to zero, the quotient is
non-finite, the checked ceiling cannot be represented, or the resulting count
exceeds its fixed cap, refuse with `ErrUnsupported` before integer conversion or
allocation. Deciding on `s` rather than on the true sagitta is what makes that
last refusal reachable at a budget the true sagitta would have met: the walk-up
runs out of chords by the same `(x / sin x)² - 1` margin, evaluated at the cap.
Refusing there is the conservative direction — a coarser mesh is never built
silently, and the refusal is typed. `Body.Tessellate`'s own doc comment states
both consequences in the caller's terms. A whole closed circle uses at least
three chords. A circular revolve generator whose two ends are on the axis uses
at least two meridian chords (§9).

Each walk's start sample is the junction it shares with the previous walk, and
both walks' chords end there. Its stored point is the next walk's held start,
and its gap (§5's `deltaStore`) reaches the points BOTH neighbours' records
denote there (`boundarywalk.JunctionStartBound`, `agent-docs/evaluator-design.md`
§3–§4): in each component, the larger of the next walk's start bound and the
gap between the two held ends plus the previous walk's end bound, or the
smaller where both ends provably name one point of one circle. Each end bound
is measured against the point its record denotes. At an arc's natural `t = 1`
end the record holds `End` verbatim while the arc denotes Start's radius at
End's angle, so that end adds the arc's radial residual
(`circularbounds.ArcRadialResidualUpper`). A junction of two natural line ends,
or of a line end and an arc's `t = 0` Start, at one recorded coordinate stays
zero. The prism, cup and stacked-prism rings (`tessellation.SampleLoop`), a
cap-loop chamfer's side ring (`tessellation.SampleCapBlend`) and a revolve's
meridian junctions (§8) all charge it. A brep face's open wall
(`agent-docs/prism-boolean-design.md` Part G §4.4) is one walk with no neighbour in its
own chording: each of its two end samples charges its own record's denoted
end bound, and every other use placing a vertex there adds its own.

One curve may use at most `freeform.MaxChordsPerWalk` (`1 << 14`) chords. The global revolve angular
sequence has the same cap. The complete call also has these fixed ceilings
(`internal/revolveproof/budget.go`, `proofbound.MaxFacetPairTestsPerCall`):

```text
maxFacetsPerMesh                    = 65_536
maxFacetWorkPerCall                 = 262_144
proofbound.MaxFacetPairTestsPerCall = 8_000_000
```

`maxFacetWorkPerCall` counts every facet assembled across the initial attempt
and every refinement retry. `MaxFacetPairTestsPerCall` counts each revolve
candidate-sweep visit and reserves one step for every candidate pair it may
test across refinement attempts. Neither counter resets during refinement.
A composite sweep's cross-span audit charges the same ceiling the same way:
its sweep visits plus the cross-span candidate pairs it keeps
(`agent-docs/sweep-design.md` §10).

Before building any slice, derive the candidate facet count from every walk's
chord count and the global angular count with checked integer arithmetic. Refuse
if that attempt exceeds `maxFacetsPerMesh` (a proven full turn
of a direct read excepted, below), or if adding it would exceed
`maxFacetWorkPerCall`. The revolve contact audit is a held check of the finished mesh
(`tessaudit.Leave`). A mesh asked for by `Body.Tessellate` at `VerifyBoundary` or above runs it at once and
returns its refusal. A mesh built inside a modeling operation records it unrun, and the result carries it to
`Document.Verify`. A composite sweep's cross-span pair tests are a held check of the same kind.
The pair ceiling is not left to the check: every build at `VerifyBoundary` or above, save a direct
read of a proven turn (below), scans for the candidate pairs, counts them against the ceiling and refuses past it,
because that refusal is what chords a
boolean operand coarser. A cached mesh keeps its unrun checks and settles them again on every hit. A contact never
starts a finer attempt. The audit
indexes their boxes in a balanced spatial tree and builds only pairs that can still touch
under the charged displacement. Each tree-node visit and candidate pair consumes
the cumulative `MaxFacetPairTestsPerCall` budget. The count at build time charges the visits of a search run
once per box, but answers boxes that lie together as one group and refuses a sweep from its sorted starts alone.
The build first adds up cheap upper bounds of the counts: two charges for each sweep visit, or the walk of each tree
leaf's box in place of its members'. While their sum fits the ceiling no attempt of the call can be refused, so the
exact counts are put off. A bound that does not fit makes the call count the attempts it put off exactly, in order,
and then the new one. That last count stops as soon as the work left cannot pass the ceiling. The call therefore
refuses exactly where the counts do (`revolvemesh.PairWork`). Finding bounds has limits of its own: one call spends at
most `MaxFacetPairTestsPerCall` steps on it, and the walk of one tree at most a quarter of that. A walk also stops once
its bound passes twice the ceiling. Past any of these limits the unfinished bound is dropped and the attempt is counted
exactly, so a bound never refuses. That count runs on the tree the bound built, where it built one, and reads the
narrower displacement on the same walk. The whole candidate list and
its exact-test allowance fit that budget before any exact pair predicate starts;
exceeding it refuses before the next scan or predicate. The exact audit uses
the same predicates and required-contact rules as before. Overflow or a finer
request than any cap admits → `ErrUnsupported`.

A full turn whose section meets the axis only in whole edges skips the pair search when the section alone proves the
facets apart (`revolvemesh.TurnApart`). An edge on the axis sweeps nothing, so it cuts its loop into chains: each is an
open line from one pole to another, and a loop with no such edge is one closed chain. A closed shell of half a ball has
one loop of two chains, its outer wall and its cavity. Two points of one chain's exact mesh at distance `d` are joined
by a path on it: along the chain at one angle, then around the smaller of the two rings. The path is at most `reach * d`
long. `reach` follows from the chain's sharpest corner, its length over twice the least gap between edges that share no
corner, and the number of angular steps. An open chain's whole length counts in place of half. The bound on the ring
holds at any radius, down to zero at a pole. The displacement of the vertices is linear on each facet and changes by at
most three times its largest value over the least facet height per unit length. While that rate times `reach` is below
one, two points of one chain's mesh never meet, at any admitted displacement, neighbouring facets included. Two chains
need a gap above twice the displacement. The displacement counts the charged one twice, plus the rounding of the section
samples, with a factor that covers a frame and a placement within r3's tolerance. The proof needs equal angular steps,
so a sweep whose recorded ends are not exactly one turn apart takes the pair search. So does any section the proof does not cover.

A solid sweep of at most half a turn takes the same proof where every loop lies clear of the axis
(`revolvemesh.PartTurnApart`). Its walls are the walls above with a step of the sweep over the number of steps. Its two
caps are the section's triangulation, placed at the two end angles. Every cap triangle must turn counter-clockwise in
the section with a proven height (`tessellation.LeastHeight`). The boundary loops are simple, so such triangles cover
the section once each. The proof then needs a path of at most `reach * d` between any two points at distance `d`:

- Two points of walls take the path above, and walls of two loops are held apart by their gap.
- For a point on a cap and a point on a wall, the wall point goes round its ring to the cap's half plane. The path from
  the cap point to it is the straight segment in that plane, with every stretch that leaves the section replaced by the
  way round the one loop it left. The section distance is at most `d / cos` of half a step, and each replaced stretch is
  at most `reach` times the chord it replaces, so the whole path is no longer than a wall path.
- Two points of one cap take that segment path.
- Two points on different caps lie in different half planes. The facet heights that admit a displacement already keep
  them apart: no ring's height exceeds its radius times the sine of one step, and the sweep is at most half a turn.

The rate condition reads the least of the ring heights and the cap heights. A sweep past half a turn, a sheet, and a
section that meets the axis take the pair search. So does a partial turn built under a carried work budget
(`proofbound.WithWork`), which the section reading would spend. The proof is read wherever the full turn's is, so a mesh it covers is
also admitted where the pair search would refuse it, at its work ceiling or under a loose allowance.

**A direct read** is a mesh asked for by `Body.Tessellate`, outside every modeling operation
(`topo.WithDirectRead`). It reads the section proof before the two ceilings it replaces:

- At `VerifyBoundary` or above, a mesh the proof covers is neither counted nor charged against
  `MaxFacetPairTestsPerCall`. A full turn reads the proof at the room
  displacement, then at the mesh's own. A partial turn reads it at the room displacement.
- A full turn of more than `maxFacetsPerMesh` facets is admitted up to `maxFacetWorkPerCall`, at every level, where the
  proof holds at the coordinate allowance reserved before allocation (`revolveproof.FacetWork.Proven`). The cumulative
  ceiling stays.

Where the section proves nothing for a partial turn and the pair search of a direct read refuses it at
`MaxFacetPairTestsPerCall`, the mesh is counted again by the unordered pair search (`revolvemesh.RevolveFacetAudit.Unordered`), at the room
displacement, then at the mesh's own. It walks the box tree against itself, so it visits each pair of nodes once where
the other searches query the tree once for each facet. It lists the same candidate pairs, the ceiling and the pair
predicates are the same, and it charges less. A mesh it admits goes to direct reads alone (`topo.Mesh.DirectOnly`).

A modeling operation and a verification keep both ceilings, because their refusals are what chord an operand coarser.
A cached mesh and a kept mesh hold to the same rule. A mesh past `maxFacetsPerMesh` goes to direct reads alone
(`topo.Mesh.DirectOnly`). A mesh whose pairs were not counted goes to another reader only after that count admits it
(`topo.Mesh.Admit`), and a mesh built from such meshes goes to direct reads alone.

A closed revolve mesh that surrounds a point skips the pair search (`revolvemesh.RevolveFacetAudit.SurroundsPoint`).
The point is the middle of the mesh's box. An outward-rounded interval must show that every facet sees it on the inner
side wherever the charged displacement moves the corners. Projected from the point onto a sphere, the facets then cover
every direction equally often, at every such displacement. A ray that provably crosses one facet and misses all others
makes that number one, so the projected facets tile the sphere and two facets meet only at the corners or the edge they
share. A mesh that fails any step, a sheet included, takes the pair search. The proof also accepts clean meshes that the pair
search refuses because its allowance is loose, such as a slender cylinder far from the origin. The work ceiling at build time still counts
the pairs of every mesh it covers.

The ordinary contact-audit tree holds the coordinate-wise union of its descendants' facet boxes. A
node excluded by the same downward-rounded box-gap predicate excludes every
descendant. Leaves check individual boxes. A separate incidence walk includes
every shared-vertex pair regardless of its boxes. Sort and deduplicate the resulting rows by
facet index before the exact audit, preserving the first failing pair. Charge
tree construction and node visits to the cumulative work budget. The tree
applies to finite facet boxes at every verification level that runs the ordinary audit. The
composite-sweep caller retains its one-visit-per-pair sweep, and separately bounded replay keeps its own traversal.

**`MaxFacetPairTestsPerCall` is charged only when the audit it bounds will
run.** A level that declines the contact audit does no pair work and is charged
none. `maxFacetsPerMesh`
and `maxFacetWorkPerCall` bound allocation instead and are charged at every
level. A contact audit that exceeds the candidate-work ceiling still refuses
even when the mesh itself fits the facet and allocation limits.

A requested tolerance is an upper bound on chording, not on the complete mesh
bound or a density request. A boolean may request a revolve operand, or a sweep
operand with an arc span, at up to eight times its pair tolerance after a work
ceiling refuses the pair tolerance
(`agent-docs/revolve-loft-design.md`, Operand coarsening §2); that is the boolean's own
operand request, and `Body.Tessellate` never coarsens. The tessellator may refine beyond the first
admissible `n` to prove topology, non-intersection, or a finite private bound.
It may NEVER coarsen. Refinement is deterministic:
refine the first failing meridian walk in payload order; an angular failure
increments the one global angular count; rebuild and re-audit. A prism, sweep,
stacked prism, cup, planar patch, tapered extrude, prism with a chamfered or
rounded cap loop, prism with turned holes, turned part with straight holes or
analytic B-rep whose chords cannot prove its section loops simple and apart is
rebuilt with finer chords, at most twelve times (`internal/tessdispatch`):

- A prism, a sweep, a stacked prism and a cup are rebuilt with a tolerance for each loop (`refineLoops`). The
  refusal lists every failing pair of loops (`tessellation.LoopLimits`), and only
  those loops become finer. A circle round another circle takes at once the
  tolerance the space between them needs (`nestedLimit`); any other loop takes
  half its own. A loop two pairs name takes the smaller, so the order of the
  pairs does not matter. No retry reads the mesh or bound of an earlier one.
- The key of a tolerance is the loop that is chorded ONCE: a profile loop, a
  stacked prism's column, a cup's ring. A composite sweep's profile loop holds one
  count for all its spans. Every face at the loop reads that one chording.
- The others are rebuilt as a whole at half the chord (`refineChord`).
- When twelve such retries prove nothing, `refineChord` decides.

Loops that touch fail at every chord, and the first refusal is returned. Straight walls carry no sagitta, so a
clearance refusal between two of them ends the retries at once. Whether two
chords cross is read from exact orientation signs (`proof.Orient2Sign`), because
rounded signs are noise on chords along nearly one line. Any other error of a retry is
returned unchanged.

## 4. Source faces and orientation

Build one `role -> *Face` map from the body's live topology. Revolve keys the
map by roles minted by the body's producer. An inherited origin may use the
same role text for a different surface. A coalesced wall may carry several
`side(i,j)` origins from its producer. All must resolve to the same face.
A Loft wall cell normally has two distinct faces, `side(i,j,0)` and
`side(i,j,1)`, even when its two triangles are coplanar — evaluator §3 owns the
provenance-role mechanism and loft §7 owns what a loft's `i`, `j` and `k`
index. No ordinary Loft wall triangle coalesces with one in another cell, so
a flat split rung keeps its two source faces. A certified whole-circle
through-Cut or direct Loft is the exception: all held triangles on its hole
wall map to one curved face carrying their original roles. Direct Loft admits
a cylinder, cone or rational ruled surface only after loft §18's exact frame
and circle-center proof. An unproved pair keeps separate faceted source faces.
Missing or conflicting roles are an evaluator invariant failure and no mesh
is returned.

Assign sources by patch:

| Facet patch | `SourceFaces` entry |
|---|---|
| prism/cup side cell | face carrying that walk's `side(i,j)` / `shellSide(i,j)` role |
| Loft wall triangle `k` | face carrying that cell's `side(i,j,k)` role |
| revolve wall cell or pole fan | face carrying that generator's `side(i,j)` role |
| start/end cap | `capStart` / `capEnd` face |
| cup kept cap, pocket floor, rim band | the corresponding `capStart`, `shellCap`, or `rim(i)` face |
| faceted restatement | faceted body face recorded by the payload's facet group |
| stitched-solid triangle | the payload's own recorded per-triangle live face (`stitchPayload.TriFaces`), or T10's source-to-live pairing; never a role lookup |

Every row above but the last names a ROLE this evaluator's own build stamped
on the face it created, unique per body by construction. A stitched body's
faces carry no such guarantee: `stitchrecord`'s `rebuildTopology` copies each welded
operand face's own `origins` verbatim, so two independently welded operands
can carry the identical role string, and a `byRole` map keyed on it would
collide silently. `stitchPayload` records the live face directly for an
all-planar triangle. T10 pairs each original source face with its live
copy before reattributing the source mesh, so it never looks up a role.

Walk order carries material on its left. Emit wall triangles from that order,
the sweep sense, and the source face's `reversed` bit. Start caps point against
the sweep; end caps point with it. A reflected placement reverses every final
triangle once. Run the signed-volume orientation audit after the directed-edge
closure audit; every non-void shell must be positive and every void shell
negative under the evaluator's convention. That audit runs at every
verification level: it is linear in the facets, and it decides the winding rather
than the embedding. A bare float comparison would be an admission gate, which
`CLAUDE.md`'s reject-only rule forbids. So the sum is read in floats together with a
bound on its whole rounding, which decides the sign only where the sum is larger than
that bound, and the exact sum decides everywhere else (`tessellation.SixfoldVolume`).
The same reading gives a lower bound on the enclosed volume.

Each payload's tessellator reads the whole mesh's sign. A body whose lumps
hold two or more closed shells also takes the per-shell reading
(`topobuild.RequireShellWinding`, `internal/tessellation/shell_winding.go`),
which `Body.Tessellate` runs on every mesh before caching it: each facet
belongs to the closed shell holding its source face, and each shell's own
facet set sums to an exact dyadic sign. An outer shell must be positive and a
void shell negative; either wound against its kind is a
`tessellation.ShellWindingError` (`ErrUnsupported`), the proof that the body's
lump reading disagrees with its facets (a cavity read as a second, inside-out
lump). The reading only falsifies: a shell whose facets do not close on their
own, an open shell, and a facet of no closed shell decide nothing and are
left out. `Document.Verify` skips a cavity record (`prism-boolean-design.md` Part N), whose two shells are proven by
admission. It takes it of any other solid of two or more closed shells
(`verifyrun.shellWindingDisproved`), at `VerifyNone` (`verifiedmesh.DraftMesher`),
since the reading needs no boundary or occupied-volume proof:

1. The first look is a mesh at 100 times the body's single-body chord
   (`meshbool.PairChordFrom` over the body alone). It ends the audit when every
   closed shell's facets close, wind the right way, and enclose more volume than
   their area times twice the two chords. An audit that only falsifies has nothing
   to prove here, so a clear look is no evidence that the body is valid.
2. Any other look, a refusal included, leaves the audit to the mesh at the
   single-body chord. Its `ShellWindingError` reads as `DiagInvalidBody`
   (`agent-docs/verification-design.md`), and any other outcome leaves the
   structural verdict standing.

So only the mesh at the single-body chord calls a body invalid.

**Below `VerifyBoundary`, "outward" is the construction's own convention and
not a geometric reading.** The audits above prove the winding consistent across
every shared edge and the signed tetrahedron sum positive, and both hold at
every level. Neither proves the surface embedded, and "seen from outside the
body" presupposes an embedding, so §1's Embedding row is what carries that word
(§9).

## 5. Prism

For the inward rectangular tube of modify §10, straight interpolation
between matched endpoints keeps every cavity sample within the larger
endpoint error. Include the maximum stretched corner error in the cavity
samples' store bounds. The face, facet, area and swept-volume calculations
read these bounds once.

Chord each section loop once. For every 2D sample allocate one vertex at `z0`
and one at `z1`. One section chord sweeps to a planar quad; split it along the
fixed `(bottom-start, top-end)` diagonal into two outward triangles. Both caps
use the same chorded polygon-with-holes and the same vertex indices. The start
cap reverses the shared 2D triangulation; the end cap does not.

Where a vertex's placement write rounds, every vertex must still be stored at its
own point; two stored at one leave facets without area and `Tessellate` returns
`ErrUnsupported`. A placement that rounds this coarsely is far out or a feature
far thinner than its distance from the origin.

Before cap triangulation, prove:

- every chorded loop is simple;
- the outer loop contains every hole;
- holes are pairwise exterior;
- every non-adjacent walk pair, within one loop or across loops, clears by more
  than its summed sagitta bounds plus the scale-anchored float floor.

A loop that is one whole circle can clear another loop without the full sagitta
sum (`tessellation.RequireShapesClear`). Its arcs and chords stay in its disc, so
any one of these proves the pair apart:

- both are circles, and their centers lie farther apart than the sum of the radii;
- the other is a circle round this one, and every chord of it on whose inner side
  this disc's center lies is farther from that center than this radius: the arcs
  of the outer circle bulge away from the disc;
- every other chord is farther from the center than this radius plus the sagitta
  of that chord alone.

Each comparison adds the float floor and, for both loops, the largest store bound
of their vertices and the section displacement. A pair these do not decide is
held to the sagitta sum above plus the same three terms. No retry reduces them.

Failure triggers refinement. Exhausted refinement → `ErrUnsupported`.

For a chorded planar region `P`, define `deltaTrim(P)` as the maximum sagitta
of every curved walk on every loop that trims that patch. The §5 proof makes
the straight-line homotopy from each analytic trim to its chord disjoint from
all non-adjacent trims, so every point gained or lost by the planar patch lies
within `deltaTrim(P)` of the other patch. Let `deltaStore(face)` be the proven
three-dimensional displacement from coordinate construction and any placement
write for that face, evaluated with directed-rounding intervals over the same
coordinate pipeline. An unproved or non-finite allowance refuses. Each cap has,
before the section-displacement and axial terms below extend it into the
complete `sourceBound(face)`:

```text
sourceBound(cap) = upRound(deltaTrim(cap) + deltaStore(cap))
```

Each wall uses its own walk sagitta plus `deltaStore(wall)`. A cap bound is zero
only when every trim is straight/exact and every held coordinate is proved
exact; being planar is not enough. `Mesh.Bound()` remains the maximum of these
complete face bounds.

`tol` selects the section chord counts. `deltaStore(face)` is inherited payload
displacement, so it is added to each source bound without reducing the chording
budget; the complete `Bound` can therefore exceed `tol`. If any `deltaStore` is
nonzero, certify the affine ideal-to-stored vertex homotopy with the
positive-area/contact rules of §9. Charge its area per triangle with §10.2's
`Rarea_triangle(deltaStore)` and its occupied-volume sweep with §11's
`sweptVolumeAllow` over a perturbed-area upper bound. A source bound alone does
not discharge either proof.

A prism the analytic prism boolean assembled carries a third term, the **section
displacement** `deltaSection` (`agent-docs/prism-boolean-design.md` §7): the proven
bound on how far every recorded boundary coordinate sits from the section the
payload's construction denotes. It displaces the analytic boundary the mesh
approximates, not a coordinate the tessellation stored, so it is its own term
and never rides in `deltaStore`. It is zero for every payload a caller draws.
An `Extrude` of a bounded `Body.Section` also carries this term: its
certified rounded Sketch loop lies within `deltaSection` of the exact source
plane cut, in both local and world coordinates (`agent-docs/section-design.md`).

A fourth term, the **per-face axial displacement** `deltaAxial(face)`
(`agent-docs/evaluator-design.md` §5), is the payload's own per-end `z0Delta`/
`z1Delta`: the start cap takes `z0Delta`, the end cap takes `z1Delta`, and a
wall, which meets both levels, takes the larger of the two. It moves the
analytic boundary along the normal rather than in the plane, so like
`deltaSection` it is its own term and never rides in `deltaStore`. Every face
bound takes it beside the three terms above:

```text
sourceBound(face) = upRound(deltaTrim(face) + deltaStore(face) + deltaSection + deltaAxial(face))
```

Reserve `deltaSection` from `tol` the same way and at the same point, and refuse
a non-positive remainder — a tolerance at or below the displacement admits no
mesh at all, exactly as §7's faceted restatement refuses a tolerance below the
bound it holds. Chording plus `deltaSection` therefore stays within `tol` for
every prism, displaced or not. The reservation covers those two terms and no
others: `deltaStore` and `deltaAxial(face)` are still added on top without
reducing the chording budget, so a prism carrying either can publish a complete
`Bound` above `tol`, exactly as §1's Tolerance row states.

The published `Bound` is a proven upper bound of the maximum of these face
bounds, not always their exact maximum: rather than pairing each face with its
own end, the tessellation adds the payload-wide axial maximum
`max(z0Delta, z1Delta)` to the largest chording sagitta, which can only
overstate a face's own `deltaAxial(face)`, never understate it — a conservative
composition in the same spirit as §11's fallback to a global maximum in place
of a tighter per-face figure. This keeps §2's statement that `Mesh.Bound()` is
the maximum `sourceBound` over the body from reading as an equality the
published `Bound` contradicts.

`areaSlack` charges the same displacement as an area: the tube about the
recorded boundary once per cap, plus that boundary's own length displacement over
the sweep height — the composition evaluator §5's own area reading makes, one
dimension at a time. The occupied-volume allowance a boolean composes from the
operand reads `Bound`, which carries the displacement already.

For a circular subarc `c`, let `S_c` be the planar circular segment between the
arc and its chord and let `a_c = area(S_c)` (absolute). Then:

```text
Mprism_analytic = abs(z1-z0) * sum_c a_c
```

The sum is an upper bound even when two local slivers overlap. The topology
audit prevents a sliver from changing loop nesting.

`areaSlack` sums:

- `abs(arcLength - chordLength) * abs(z1-z0)` for every circular wall strip;
- `a_c` for each occurrence of that chord on a cap (twice on a prism).

Add the coordinate-movement area allowance from above after these analytic
terms. With upward-rounded coordinate swept allowance `Mstore`, use
`volSymDiff_prism = upRound(Mprism_analytic + Mstore + arithmeticSlack)`;
signed volume cancellation is not admissible.

Straight-only prisms with exact held coordinates and no section displacement
therefore have zero boundary bound, zero area slack, and zero analytic
symmetric-difference allowance. Otherwise the relevant coordinate-construction,
placement and section-displacement allowances remain.

### 5.1 Planar Patch sheet

`PatchProfile` uses its recorded profile as a single planar face. The mesh
chords each outer and hole loop with §3's station bounds, proves the same
cross-loop clearance as a prism cap, then triangulates that polygon with
holes. Each planar triangle points to the patch's one live face. The
triangulator's counter-clockwise winding follows the sketch-plane normal;
a reflected placement reverses each triangle so winding follows the
reflected face normal. §1.2's free-boundary and vertex-link audits and §9's
positive-area check run at every verification level. The facet-contact audit
runs at `VerifyBoundary` and above, so `BoundaryVerified()` is false at
`VerifyNone` for this payload.

The straight trim-to-chord homotopy and loop-clearance proof in §5 enclose
both directions between the analytic planar region and its triangulation
within the largest loop sagitta. Each lifted station also carries its own
recorded-coordinate, frame-lift and placement rounding allowance. The
single face's `sourceBound` is the upward-rounded sum of its largest
sagitta and the largest allowance at a triangle corner. A straight,
unplaced axis-aligned profile has zero bound. `VerifyAll` sums one cap
segment-area allowance per curved walk and the per-triangle coordinate
movement allowance. A Patch sheet has no occupied-volume proof.

A `capblend.DisplacedPayload` reserves its largest `LoopDelta` the same way (`capblend.TessellateDisplacedMesh`):
a tolerance at or below it refuses with `ErrUnsupported`, and the chord budget is
`DownRound(DownRound(chord − max LoopDelta))`.

## 6. Cup

A cup is the outer prism `O` minus the cavity prism `C` over their own
intervals (modify §9). Chord every loop of `O` once and every reversed loop of
`C` once. Reuse each ring across its wall, floor, and half of its rim band.

The kept outer cap triangulates `O`; the pocket floor triangulates `C`; rim
`i` triangulates the band between loop `i` of `O` and loop `i` of `C`. The
polygon-with-holes triangulator receives the loop order appropriate to that
planar face, but it MUST index the already allocated ring vertices.

Run the §5 simplicity/nesting/clearance proof over all outer and cavity loops
together before triangulating a floor or rim. This includes tunnels and posts.
For every kept cap, pocket floor, and individual rim band, compute
`deltaTrim(patch)` from every curved outer or hole trim that bounds that patch
and add its `deltaStore(patch)`. A rim is planar but is exact only when both of
its held trim sides equal their analytic trims and its stored coordinates are
exact. Wall bounds use their own sagitta plus `deltaStore(wall)`.

Let `E(P)` be the sum of absolute circular-segment areas for a chorded section
`P`, and `hO`, `hC` the outer and cavity interval lengths. The symmetric-
difference inequality for set subtraction gives:

```text
Mcup_analytic = hO * E(O) + hC * E(C)
```

Compute `areaSlack` patch by patch: wall arc/chord differences on each wall's
own height, plus absolute circular-segment deficits on the kept cap, pocket
floor, and every rim band. A segment appearing on two planar patches is charged
twice. Reserve the cup's maximum `deltaStore` from the chord budget and apply
§5's coordinate homotopy, area, and swept-volume rules over the complete cup
mesh. Add those allowances after the analytic patch and outer/cavity-prism
terms, and set
`volSymDiff_cup = upRound(Mcup_analytic + Mstore + arithmeticSlack)`.

## 7. Faceted restatement

A `facetedPayload` restates its held vertices and polygons; it NEVER fits or
refines them. Ordinary mesh booleans have lost analytic identity. A producer
with a proved source surface, such as the three-section smooth loft, may keep
that identity in its face groups and attach a boundary certificate.

- First populate every face's `sourceBound` from the complete inherited
  certificate, using global `Delta` for each missing or incompletely composed
  face, then set `facetedBound = max(sourceBound(face))`.
- Requested `tol < facetedBound` → `ErrUnsupported`. The boolean never
  reaches this refusal: it asks a restating operand for its mesh at the
  pair's chord tolerance raised to the payload's held floor (`MeshBound`, or
  a mitred sweep's, coil's, or twisted sweep's `delta`), and compares the
  bounds of the facets the pair touches after classification instead (§11 step 5,
  `agent-docs/faceted-vertex-bounds-design.md` §5).
- Otherwise return the held connectivity and `facetedBound`. Retain the
  certificate's global `Delta` privately for fallback and later composition;
  it is not a second public `Bound` rule.
- Map every facet group to the corresponding live faceted face.
- NEVER set `sourceBound` to zero merely because no new chording ran; zero
  requires a certificate that the true patch equals its held polygons.
- Copy `areaSlack` and `volSymDiff`; do not recompute either from the held mesh.
- Run no facet-contact audit. A placement checks every facet that its rounding
  moved with exact predicates. A Boolean leaves that check unrun on the body
  (`facetedrecord.Payload.HeldChecks`), and `Verify` runs it
  (`agent-docs/evaluator-design.md` §9). Restatement changes no coordinate, so
  the answer stands at every verification level. `BoundaryVerified()` is false
  while such a check is unrun.

The copied `sourceBound`, `Bound`, and `volSymDiff` remain relative to the true
boolean result the payload stands for. Restating held polygons does not erase
the boundary displacement or occupied-volume proof.

## 8. Revolve sampling

Read `revolvePayload` directly: `profile`, `frame`, oriented axis frame, sweep
interval `[phi0, phi1]`, `full`, and accumulated rigid transform. Convert the
recorded profile into axis coordinates `(z, rho)`, with `rho >= 0`, and use:

```text
X(z, rho, phi) = axisOrigin + z*w + rho*(cos(phi)*e0 + sin(phi)*e1)
```

The formula defines the ideal unplaced samples. The implementation evaluates
and stores an unplaced binary64 mesh, then applies the accumulated rigid
placement once after assembly. Both coordinate stages need separate proofs:

- `deltaC` bounds the displacement from every ideal unplaced sample to its
  stored unplaced vertex;
- `deltaR` bounds the displacement from the exact rigid image of each stored
  unplaced vertex to the final stored vertex.

An identity placement that performs no second coordinate operation may have
`deltaR = 0`; it does not make `deltaC` zero.

Compute `rhoMax` and `zAbsMax` from the payload's line/arc walks using
endpoints and circular cardinal points. A Tier A free-form walk uses its
recorded Bézier control hull as a conservative coordinate envelope. Both
are global across outer and hole loops. Non-positive or
non-finite `rhoMax`, or non-finite `zAbsMax`, is an invariant failure; no
revolved solid exists entirely on the axis.

A free-form meridian is admitted only when the bounded radial minimum of the
profile's free-form segments is strictly positive (`revolveaxis.Frame.FreeformLower`);
the other segments may reach the axis. Its exact rational dyadic station chain comes
from spline §6.2.1. The same stations define the wall, cap trim, section
clearance audit and mesh proof. The chain's measured sagitta must stay below
that proven minimum, so its chord tube cannot reach the axis. A
free-form section carrying inherited section displacement is refused until
its displaced wall area has a proof.

Before choosing chord counts, compute an upward-rounded `coordMax` for every
ideal unplaced analytic-boundary coordinate:

```text
coordMax = max_j upRound(
    abs(axisOrigin_j) + zAbsMax*abs(w_j) +
    rhoMax*(abs(e0_j) + abs(e1_j)))
```

Compute `deltaC` with directed-rounding enclosures over the complete path from
the payload floats to a stored unplaced vertex: profile-to-axis meridian
evaluation (a meridian junction enclosed from its held plane point under §3's
junction bound, so it covers both neighbours' denoted ends), axis-basis construction, angular `sin`/`cos`, every scale/product
and vector addition in `X`, axis-origin addition, and the final binary64 write.
Transcendental and square-root operations require certified enclosures; an
undocumented library error assumption is not a proof. Take the upward-rounded
maximum three-dimensional displacement over every emitted vertex. A constant
or otherwise exactly representable special case may prove a tighter value,
including zero, but identity placement alone may not.

One coordinate of a ring can reuse its construction error at every angle
when both stored radial basis vectors and both ideal radial intervals are
exactly zero in that coordinate. This also holds for the all-angle pole
enclosure. The stored vertex still uses the usual floating expression and
placement. For identity placement, equality of the finite unplaced and
placed vectors proves zero placement error.

Let `translationMax` be the maximum absolute component of the accumulated
placement's translation. Use the evaluator's proven
`RigidRoundAllow(coordMax + deltaC, translationMax)` as `deltaR`; it covers the
final rotation/addition/write from the already stored unplaced coordinates.
An identity placement that performs no coordinate operation has `deltaR = 0`.
Non-finite `coordMax`, `translationMax`, `deltaC`, or `deltaR`, or failure to
isolate any construction enclosure → `ErrUnsupported`.

Split the tolerance in this order:

1. Compute `available = tol - deltaC - deltaR`, rounding downward;
   non-positive `available` refuses with `ErrUnsupported`.
2. Give meridian curves `available/2` as their initial budget.
3. Chord every coalesced meridian walk and record the largest sagitta those
   choices prove, `deltaM` — §3's `s`, not the tight closed form under it.
4. Give angular chording `available - deltaM`; this is positive because
   `deltaM <= available/2`.
5. Choose one global angular count from `rhoMax` and that remaining budget.

For maximum angular step `dphi`, a point at radius `rhoMax` moves by
`2 * rhoMax * sin²(dphi / 4)`, and the published angular displacement is §3's
proven bound on it, the same `s` with `theta / n` at `dphi`:

```text
deltaPhi = rhoMax * dphi² / 8
```

Apply §3's downward-then-upward correction to the angular inverse until the
upward-rounded `deltaM + deltaPhi + deltaC + deltaR <= tol`, choosing the
smallest valid angular count. `Mesh.Bound()` is that complete sum, not any
individual budget.

A partial sweep has `nPhi + 1` angular samples and includes `phi0` and `phi1`
exactly. A full revolution has `nPhi` samples, uses cyclic indices, and does
not duplicate the seam ring. A full revolution uses at least three angular
steps. Every off-axis latitude in every loop uses this same angular sequence.

The global sequence is load-bearing:

- adjacent generator faces share their complete latitude edge;
- a full turn closes without a tolerance seam;
- partial caps use the exact wall vertices at `phi0` / `phi1`;
- one cell proof applies uniformly across all radii.

## 9. Revolve cells, poles, and caps

Before forming any three-dimensional cell, prove the meridian section for every
full and partial sweep. Run §5's endpoint checks over all chorded outer and hole
loops: each loop is simple, the outer loop contains every hole, and holes are
pairwise exterior. Then certify the complete analytic-to-chord homotopy. For a
circular walk use its matched arc/chord parameterization

```text
Hm(lambda, t) = (1-lambda)*gamma(t) + lambda*chord(t)
```

and use the identity map for a line. Each moving point stays inside its walk's
upward-rounded sagitta tube. Exact section predicates MUST prove that every
non-adjacent pair of walks, including pairs from one loop, clears the two tubes
plus the scale-anchored float floor. Together with the endpoint containment
classification, these disjoint tubes prove simplicity, outer/hole containment,
pairwise hole exteriority, and component count throughout `Hm`. A static
chorded-loop test alone is insufficient. Refine the first failing walk in
deterministic walk order and rerun the whole section proof; an undecidable
predicate or exhausted refinement/work budget → `ErrUnsupported`.

Also run evaluator §6's exact axis-incidence audit on the recorded walks before
sampling. At each exact on-axis loop point, collect every incident walk end
across all loops. A manifold pole has exactly one off-axis walk end and one
on-axis `LineSeg` end from the same loop. The outer loop of a solid's partial
turn may instead have two off-axis walk ends there (evaluator §6): both walls
and both caps use the point's one vertex. Any other second off-axis sector, repeated
loop incidence, isolated endpoint tangency, or missing on-axis continuation is
`ErrDegenerate`. In particular, splitting a circle tangent to the axis into two
arcs does not turn its shared tangent endpoint into an admissible pole.
A point where two on-axis `LineSeg` walks meet and run the same way lies inside
the axis stretch. No wall stands there, so it needs no pole. The two lines stay
separate walks where their ends round differently, as the axis lines of two
joined Revolves can.

First form the intermediate surface obtained by revolving every meridian chord
exactly. Every chord is a straight generator and classifies as one of:

| Generator | Intermediate surface |
|---|---|
| constant `rho` | cylinder |
| constant `z` | plane |
| other off-axis line | cone whose extension meets the axis |
| line on the axis | no face |

For one angular interval, the four corners of a cylinder, plane, or cone cell
are coplanar. The two fixed-diagonal triangles therefore equal the angularly
chorded intermediate patch; the diagonal adds no displacement. This fact is
what makes §8's analytic chording term `deltaM + deltaPhi`, rather than an
unproved diagonal or twist term. Coordinate terms remain `deltaC + deltaR`.

Represent one meridian sample as a ring:

- `rho > 0` → one vertex per angular sample;
- `rho == 0` → exactly one vertex, interned by its exact axis coordinate
  `(z, 0)` across every incident walk and both partial caps.

Never allocate an angular sequence at a pole/apex. For one cell:

| End rings | Facets |
|---|---|
| both off axis | one planar quad, two triangles per angular interval |
| exactly one on axis | one fan triangle per angular interval |
| both on axis | no wall only when the source walk is an axis line; otherwise refuse an erased generator |

A circular generator whose endpoints both lie on the axis (a sphere meridian)
MUST have at least two meridian chords and at least one proven off-axis interior
sample. More generally, a circular generator with positive interior `rho`
cannot chord to an axis-only polyline. Refine it; budget exhaustion →
`ErrUnsupported`.

Detect numerical ring collapse both before and after final placement. A payload
sample with `rho > 0` whose angular vertices coincide, whose radius is not
representable, or whose fan has zero area is not an axis sample. Refuse it as
`ErrUnsupported`; NEVER merge it into a pole.

Partial caps use the §5 polygon-with-holes triangulation in the `(z, rho)`
plane, mapped at `phi0` and `phi1`. They reuse all meridian samples and all
pole vertices. An on-axis line emits no wall, but its one geometric edge is
shared by both caps. Full revolutions emit no caps.

**Every facet is positive-area under the coordinate displacement this mesh
carries, at every verification level.** That is §1's Geometry row, it is linear
in the facets, and a zero-area facet has no normal at all — so the check stands
on its own, outside the facet-contact audit below and never inside it. It
compares each facet's exact held area, bracketed from below, against the most a
displacement of `deltaC + deltaR` at each corner can take from it (§10.2's own
per-triangle area allowance, read as a gate rather than as a slack term).

For revolve meshes that also need contact verification, first try an
outward-rounded interval enclosure of the facet cross product. The largest
proven component magnitude bounds the held norm below, and the sums of
absolute component bounds on the two legs bound their lengths above.
Accept a finite enclosure that clears the same displacement allowance.
Check every other facet with the existing dyadic area gate. Area verification
still runs in facet order and charges one step per facet.

The facet-contact audit runs at `VerifyBoundary` and above. After unplaced
assembly, preflight §3's facet allocation budget, then build its bounded spatial
candidate list under the cumulative pair-work budget. Audit each candidate at
the final stored coordinates with the combined displacement `deltaC + deltaR`.
The combined margin carries the same contact result through the ideal and
stored endpoints and both construction and placement homotopies. Adjacent
facet interiors meet only on their shared vertex/edge paths; every
non-adjacent pair is disjoint. Shared vertices and shared edges are the only
admitted contacts.

A pole's fan holds one facet per angular sample, so its vertex-sharing pairs
grow with the square of the sample count. `certifiedRevolveFans` proves such a
fan as a whole. The facets around the vertex must form one closed ring, and
every facet normal must read strictly positive on one fixed direction past the
displacement's allowance. Each facet then projects one to one onto a sector, and
the sectors turn one way round the vertex. Their number of turns is an integer
that cannot change under the displacement, so the exact count at the stored
vertices, which must be one, holds for the whole family. The pairs of a proven
fan that share only its vertex need no test of their own. An unproven fan
refuses nothing: the pair tests decide it. The pairs of a proven fan still
charge the work budget.

The revolve candidate search chooses between a one-axis sweep and a spatial
tree. Both retain every pair whose boxes cannot be separated, and every pair
sharing a vertex. A histogram estimates the sweep's visits before choosing it;
the estimate affects only the work strategy, never a contact verdict. The
histogram and the chosen search charge the same cumulative work budget. The
sweep is chosen only when its estimated visits leave 600,000 of the fixed
ceiling for shared-vertex and exact-pair work; otherwise the tree is used.
Either search may still refuse when its complete audit exceeds the budget.

The ordinary candidate builder records an incident partner once per row.
It marks the partners already found by the spatial search and charges each
shared-vertex visit before checking that mark. Repeated corners and pairs
keep their original visits and charges. Both strategies sort and compact the
completed rows before the audit. Bounded replay uses its own candidate builder.

The candidate scan takes its boxes from the same final stored vertices.
Read the facets for the pair tests only after candidate discovery and pair
preflight fit the budget. A pair is first tested on float intervals
(`revolvePairFloat`), on the axes the exact test uses. Each interval encloses the
exact reading and each length is an upper bound, so a pair they prove apart is
proven, and one they do not decide goes to the exact test on dyadic records built
for that pair. The verdict and its error are those of the exact test. Only a
vertex with enough facets for the fan proof has the dyadic records of its facets
built ahead. Caching box centers and charging consecutive
leaf visits together preserves traversal order, the successful charge count,
and the first failed charge. For a finite nonnegative margin below the
largest float, compare a rounded box gap with the margin's successor.
This is equivalent to comparing the predecessor of a positive finite gap
with the original margin. Use the original comparison at the other margins.

The root document can reuse a completed ordinary Revolve contact audit.
Tessellation lends the memo to its call. A lookup requires the body's
document node to match. The certificate key matches every stored coordinate
bit and every ordered triangle
index, the requested chord, the coordinate displacement and the starting
pair-work debit. The boxes are derived from those same vertices and indices.
The memo keeps at most 16 successful keys, each at most 128 KiB, and evicts
the oldest insertion when full. It stores scan and total charges with each key.
A hit polls and charges the scan before replaying the reserved pair work.
An unmatched, oversized or unowned audit takes the original path, as do
custom and replay meters. A canceled or refused audit stores no certificate.
Area, topology, orientation and mesh proof publication run for each mesh using
its own source faces. The memo owns no geometry handles or document history.

The revolve audit reads each exact sign and separating-axis gap through a
float pre-test first (`internal/revolvemesh/tessellate_revolve_filter.go`). The pre-test encloses
the same expression over the same stored floats in an interval rounded outward
at every operation. When the interval lies wholly past the reading's threshold,
or wholly inside it, the exact reading must give that same answer, so the
audit takes it. Otherwise the exact arithmetic runs. The audit returns the same
verdict and names the same refused pair with or without the pre-test.

Every pre-test interval has one reference form: an interval product takes the
`math.Min` and `math.Max` of its four end products, and every end steps outward
by `proof.NextDown` or `proof.NextUp`. The pre-test may compute an interval
faster only when the shortcut gives the same two ends, bit for bit, for every
input, NaN and infinite ends included. Its shortcuts are these:

- An interval product takes the builtin `min` and `max` unless a product is
  NaN, and then `math.Min` and `math.Max` themselves. The two agree on every
  non-NaN operand, signed zeros included. They differ only when a NaN meets an
  infinity.
- A product with a zero-width interval, a stored corner coordinate, takes its
  two distinct end products. The other two are copies, and `math.Min(m, m)` is
  `m` for every `m`.
- In the race build, the outward step inlines `x ± x·(1 + 2^-52)·2^-53` for an
  `x` stepping away from zero with `|x| ≥ 2^-969`. The product rounds to between
  half an ulp and one and a half ulps of `x`, so the sum rounds to `x`'s
  neighbour, as `proof`'s own step does. Every other `x` calls `proof`. The
  plain build calls `proof`'s bit step for every `x`, which inlines there.
- A triangle's projection onto its own normal enclosure depends only on that
  triangle. `NewRevolveAuditTri` computes it once and stores it, and the
  separating-axis pre-test reads the stored ends for every pair.

Differential tests check each shortcut against the reference form bit for bit.
A shortcut cannot change an interval, so it cannot change what the pre-test
settles.

A mesh built at `VerifyNone` declines this audit and states no embedding: it
sets `BoundaryVerified()` false, publishes no `areaSlack` and no `volSymDiff`,
and no boolean composes it. It keeps every other row of §1 — the section
proof, the ring-collapse detection, the closed-mesh or manifold-with-boundary
audit, the vertex-link audit, the positive-area check above, the signed-volume
orientation audit, `Bound` and its per-face composition — because none of those
reads a facet pair.

The audit uses exact predicates over the final binary64 coordinates. Its
separating-axis and shared-feature margins account for the combined
displacement, so every intermediate boundary stays within the proved contact
class throughout construction and rigid placement. Sampling or checking only
endpoints is never a proof. Together with the meridian proof, this preserves
loop nesting, shell and component topology, and contact relations through
every construction stage.

Before return, at every verification level, build the combinatorial link of
every stored mesh vertex: each
incident triangle contributes the edge between its other two vertices. Every
link vertex MUST have degree two and the complete link MUST be one connected
cycle. More than one cycle at an interned pole is a pinched vertex even when the
directed-edge audit passes. A failed link audit is `ErrUnsupported`; it is the
construction safety net behind the profile-level `ErrDegenerate` refusal.

## 10. Revolve boundary proofs

### 10.1 Two-sided displacement

Let `S` be one true placed wall patch, `S_M` the same patch with only its
meridian curve replaced by chords, `T_E` the ideal-coordinate angularly chorded
triangles after exact rigid placement, `T_C` the exact rigid image of the stored
unplaced triangles, and `T` the final stored triangles.

- Rotating a meridian chord is an isometry at each `phi`, so
  `Hausdorff(S, S_M) <= deltaM`.
- Angular chording moves a point at radius `rho` by at most
  `2 rho sin²(dphi/4) <= deltaPhi`.
- §9 proves the angularly chorded `S_M` cell is exactly `T_E`.
- Construction rounding and exact placement give
  `Hausdorff(T_E, T_C) <= deltaC`.
- Final placement rounding gives `Hausdorff(T_C, T) <= deltaR`.

Triangle inequality gives both directions:

```text
Hausdorff(S, T) <= deltaM + deltaPhi + deltaC + deltaR
```

For a partial cap, angular error is zero and its curved-trim displacement is at
most `deltaM`, so the bound is `deltaM + deltaC + deltaR`. A planar cap with
only exact line trims has source bound `deltaC + deltaR`, which is zero only
when both coordinate stages prove zero. Take the maximum complete source-face
bound for `Mesh.Bound()`.

### 10.2 Area slack

Compute a cut-stable area allowance per wall cell. If true generator subwalk
`gamma` spans one angular interval of width `hPhi`, its completed true patch
area is:

```text
Atrue = hPhi * integral_gamma rho ds
```

The integral is closed form for line and circular walks; evaluator §6 already
uses it for analytic revolve face area. That completed integral is a check, not
the cell allowance, because local positive and negative errors can cancel.

Instead split the cell's common parameter domain `D` along the fixed triangle
diagonal. On each half let `Ftrue` parameterize the analytic meridian/angular
patch and let `Fheld` parameterize the corresponding ideal-coordinate triangle.
Define their non-negative area densities:

```text
Jtrue = length(dFtrue/dt cross dFtrue/du)
Jheld = length(dFheld/dt cross dFheld/du)
Ecell >= integral_D abs(Jtrue - Jheld) d(t,u)
```

Prove `Ecell` upward. For line and circular generators, isolate every zero of `Jtrue - Jheld` with exact sign
tests over the payload floats and certified enclosures for the required
algebraic/transcendental values, then integrate each sign-fixed region in closed
form; certified interval subdivision is allowed where sign isolation does not
yield a closed form. Every accepted interval contributes an outward-rounded
absolute integral bound. Sampling is not a proof, and exhausting the shared
fixed certified-interval proof budget → `ErrUnsupported`. Pole fans use the
triangular parameter domains. Because the absolute value is inside the
integral, any corresponding subset retained by a later boolean is bounded by
the whole cell's `Ecell`; rim movement from the new boolean trim remains a
separate allowance.

A solid revolve mesh records that for each circular cell (`topo.SlackRuns`): one
group per angular interval, holding the interval's facets and `Ecell`. An area
reading of a part of the mesh subtracts from the mesh's slack only the shares of
groups it reads no facet of. Line and free-form cells, partial caps, both
coordinate stages and the section allowance are in no group, so every part owes
them in full. A mesh placed from kept parts records the same groups.

A composite sweep records its spans' groups on its own facets. A group that loses a facet to a dropped internal cap
is left out, so its share is owed in full. A placement that restates the kept mesh keeps the groups.

A prism or stacked mesh records one group per circular chord: its wall's two facets and the area between that wall and
its arc's, rounded down. The arc's wall and the chord's differ by the same area at every height, so the group states
that its share lies evenly over the wall's height (`SlackRun.Along`), and a part between two levels owes only that
fraction. The levels a box reaches are read from all four held corners of the wall: each corner is rounded alone, so no
held edge shows the true direction of the height. A point of a facet at the fraction `s` of the height is a mean of the
corners in which the two at the top weigh `s` together. Its product with any fixed vector thus lies between bounds that
are linear in `s`, and the products of the box bound `s` from both sides (`heightFraction`). A wall too short for its
rounding owes its whole share. Caps, coordinate stages and the section allowance are in no group. A lifted stack and a loop with a
free-form walk record no group for those walls.

For a free-form cell strictly clear of the axis, bound the true patch area by
`hPhi * arcLengthUpper * rhoUpper`, using the cell's proven arc-length upper
bound and the walk's radial upper bound. Bound the held triangle areas from
their exact coordinate intervals. The sum of these non-negative upper bounds
encloses their absolute difference without assuming cancellation. It is
conservative, especially for a small angular interval.

For each partial cap, add the absolute circular-segment area between every
meridian arc and its chords. For each free-form cell, add the area of the
sagitta tube around its curve and chord, bounded by
`2 * sagitta * arcLengthUpper + pi * sagitta^2`. Add each term to both caps;
hole and outer-loop terms cannot cancel. Cap triangulation is exact for the chorded planar
region. Then charge both coordinate stages per triangle. If its two edge
vectors before one movement stage are `a` and `b`, moving each vertex by at
most `delta` changes its area by at most:

```text
Rarea_triangle(delta) = delta*(length(a) + length(b)) + 2*delta^2
```

Apply `Rarea_triangle(deltaC)` to every ideal-coordinate wall/cap triangle and
`Rarea_triangle(deltaR)` to every stored-unplaced wall/cap triangle, summing
each stage upward. Add proven arithmetic slack for every length, product, and
sum. Add these construction/placement allowances after the `Ecell` and cap
bounds; NEVER rely on signed cancellation within or between cells, faces, or
loops.

`PerturbedTriangleAreaAllow` rounds each absolute held-coordinate difference
upward. For the largest component `m` and the others `p,q`, it bounds the edge
length by `m + k*(p+q)`, with `k = 0.41421356237309515`. This constant exceeds
`sqrt(2)-1`. The norm minus `k*(p+q)` is convex, so its maximum for `p,q` in
`[0,m]` occurs at a corner. The four corners satisfy the bound. Products and
sums round upward. Non-finite coordinates or an invalid displacement return infinity; zero
displacement returns zero. The published result is the maximum of that bound
and the same expression evaluated in ordinary floating-point arithmetic.

## 11. Symmetric-difference proof and booleans

`Mesh.Bound * held mesh area` is NOT the revolve operand bound. A two-sided
Hausdorff bound alone does not prove that product bounds occupied-volume
difference: a torus's inner and outer walls move in opposite material senses,
and a doubly-curved chord cell can gain material while another loses it. The
signed volume error may cancel while the symmetric difference does not.

The revolve mesh MUST carry construction and placement homotopy proofs. Define:

- `B0`: the analytic revolved body after exact rigid placement;
- `BM`: the body obtained by replacing each circular or free-form meridian
  subwalk with its chords, then revolving that chorded section and placing it
  exactly;
- `BH`: the ideal-coordinate angularly chorded closed polyhedron after exact
  rigid placement;
- `BC`: the exact rigid image of the stored unplaced closed polyhedron after
  coordinate-construction rounding;
- `BR`: the returned closed polyhedron after placement-coordinate rounding.

Use the set triangle inequality:

```text
volume(B0 △ BR) <= volume(B0 △ BM) + volume(BM △ BH)
    + volume(BH △ BC) + volume(BC △ BR)
```

The meridian term has a closed-form upper bound for each circular-segment
sliver `S_c` between one meridian arc and chord:

```text
Mmeridian = sweepAngle * sum_c abs(integral_S_c rho dA)
```

`rho >= 0`; the first moment of a circular segment about the axis is closed
form. Summing absolute local moments forbids cancellation across outer and hole
loops. For a free-form cell, its curve-to-chord sagitta and certified arc
length bound enclose the planar sliver in a tube. Multiply that tube area by
the cell's radial upper bound plus sagitta, then by the sweep-angle upper
bound. Sum this non-negative term over every cell, outer loop and hole.

The angular term is the remaining proof obligation. For each straight-
generator cell, use the explicit homotopy from the rotated patch to its chord
plane:

```text
H(lambda, t, u) = axisOrigin + z(t)*w + rho(t) * (
    (1-lambda)*e(phi0 + u*dphi) +
    lambda*((1-u)*e(phi0) + u*e(phi1)))
```

where `z(t)` and `rho(t)` are linear along the meridian chord. Prove a finite
upper bound on the absolute swept volume:

```text
Icell >= integral_[0,1]^3 abs(
    dH/dlambda dot (dH/dt cross dH/du)
) d(lambda,t,u)
```

The implementation may use a closed form when the triple product has fixed
sign or certified interval subdivision otherwise. Sampling is not a proof.
Every payload float enters the coefficients exactly; every derived
algebraic/transcendental value uses a certified enclosure. An exhausted shared
fixed certified-interval proof budget leaves the cell unsupported.

The meridian simplicity/nesting/homotopy proof and the three-dimensional
contact audits in §9 are antecedents: they prove these homotopies do not
silently change loop nesting or erase a component. Assemble `H` over every wall
cell with the same parameterization on shared edges; partial caps stay fixed
because both angular endpoints stay fixed. Every intermediate boundary is
therefore a closed 2-cycle. Any point whose inside/outside membership changes
is crossed by that boundary, so the area formula counts it at least once; the
sum of absolute swept volumes bounds the angular-construction symmetric
difference.

The two coordinate homotopies in §9 also keep every intermediate boundary a
closed 2-cycle. Bound construction rounding with
`sweptVolumeAllow(deltaC, perturbedAreaUpper(BH, deltaC))`; call the
upward-rounded result `Mconstruct`. Bound final placement rounding with
`sweptVolumeAllow(deltaR, perturbedAreaUpper(BC, deltaR))`; call it `Mround`.
Each area argument covers its input surface and every surface on that stage's
path, including a facet that would otherwise flatten. Then:

```text
volSymDiff_revolve = upRound(
    Mmeridian + sum_cells Icell + Mconstruct + Mround + arithmeticSlack)
```

Every cell carries this finite proof, so a revolve mesh is a boolean operand.
A payload class whose own occupied-volume proof has not landed may still serve
export, but the mesh boolean MUST reject that operand with `ErrUnsupported`. It
MUST NOT fall back to `Mesh.Bound * held area`, for any payload class.

**A mesh built below `VerifyAll` is never a boolean operand**, on the same
terms: it published no `volSymDiff` at all, so the same gate refuses it with no
arm of its own. A mesh built below `VerifyBoundary` refuses one step earlier and
with its own message, naming the declined facet-contact audit rather than
blaming a missing volume proof on the payload class — §9's audits are
antecedents to every homotopy above, so an unaudited operand fails for a reason
the payload-class message would misstate. The boolean tessellates both operands
at `VerifyAll` itself (step 1), so a caller reaches neither refusal through
`Union`, `Cut` or `Intersect`; they hold the invariant for any other path to
the same composition.

Boolean composition then stays evaluator §9's:

1. Tessellate both operands at the evaluator's internal tolerance `tol` and
   at `VerifyAll`, passed explicitly rather than taken from the default; `tol`
   already sits at or above a coil's, mitred sweep's, or twisted sweep's held
   `delta`, or a
   certified `LoftFaces` result's held `MeshBound`
   (`agent-docs/faceted-vertex-bounds-design.md` §5). An
   operand that restates a held mesh (a boolean result, coil, mitred sweep,
   or twisted sweep) is
   asked at `max(tol, heldFloor)`, `heldFloor` its payload's `MeshBound` or
   `delta`, which its restatement always meets (§7); a chorded analytic
   operand is asked at `tol`.
2. Require a complete `volSymDiff` proof from each mesh.
3. Use `sourceBound(face)` for the hidden-tangency pre-pass. For a faceted
   operand this is its inherited certified face displacement, or its global
   composed `Delta`, never an automatic zero for restated polygons.
4. For each face pair, upward-round `b = deltaA + deltaB`. When `b > 0`, admit a
   held-facet meet only when the facet sets interpenetrate by a signed depth
   strictly greater than `b` — then A's true surface (within deltaA of its
   facets) and B's (within deltaB of its) still cross even after each is pulled
   inward by its own bound, so the true crossing is proven. A pair whose held
   facets merely touch, overlap by at most `b`, or stay apart within `b` is
   undecidable — the chord error alone could open such a shallow meet from truly
   disjoint surfaces — so return `ErrUnsupported`. The penetration depth is the
   maximum signed penetration of the two facet sets under the exact predicates;
   evaluator §9 states the witness that proves it and where the gate looks for
   one. A tangency without crossing has no positive-bound certificate and stays
   refused. Only a zero-bound pair may pass directly to held-facet predicates as
   exact geometry.
5. Run the exact-predicate mesh boolean. After its contact classification
   and before any facet is cut, refuse with `ErrUnsupported` when a facet of
   a restating operand that meets the other operand, or that step 4 finds
   within its slack, carries `δ(t) > tol`; the refusal names the operand, the
   touched bound and `tol` (`agent-docs/faceted-vertex-bounds-design.md` §5, core §8
   "The chain depth"). The gate compares two proven numbers and admits
   nothing. An operation leaves this gate and step 4 to `Verify` and builds on
   (`agent-docs/evaluator-design.md` §9, "Who runs the pre-pass"). A chorded analytic operand is not gated.
6. Bound the result volume by `volSymDiffA + volSymDiffB` plus final weld
   rounding.
7. Bound each new rim vertex by `(δ(t_A) + δ(t_B))/sin θ` of the facet pair
   whose contact segment ends there, `δ(t)` the largest per-vertex bound over
   that facet's corners and `θ` that pair's own crossing angle
   (`agent-docs/faceted-vertex-bounds-design.md` §3.2); this remains separate from
   volume error. Step 5's gate holds a restating operand's `δ(t)` at most
   `tol`, so a rim between two facets within `tol` carries at most
   `2·tol/sin θ` before its weld. A rim bound that is not finite, or reaches the pair diameter,
   refuses the operation.
8. Measure the final weld displacement from every exact stitched result vertex
   to its stored binary64 vertex and upward-round its addition to that
   vertex's own pre-weld bound (§3.4 there).
9. Compose `areaSlackA + areaSlackB` plus area dropped by the final weld.

A faceted operand contributes its payload's already composed `VolSymDiff`.
Prism, cup, loft, and revolve operands contribute their mesh proofs. No
analytic operand is admitted through a generic `delta * area` shortcut.

The hidden-tangency and occupied-volume proofs answer different questions.
`volSymDiff` bounds changed occupied volume; it does not prove that a displaced
true faceted patch cannot touch another operand. Every boolean generation MUST
therefore preserve both the faceted boundary certificate used by `sourceBound`
and the composed `volSymDiff`.

When building the result `facetedPayload`, assign each result vertex its
pre-weld bound (`agent-docs/faceted-vertex-bounds-design.md` §3): a surviving operand
vertex keeps its operand's per-vertex bound (§2.1 there, derived from
`sourceBound` when the operand mesh publishes no record), a rim vertex takes
step 7's bound, and a vertex the cutter or the conforming pass places on an
operand facet takes that facet's bound. Add each vertex's own weld (step 8);
zero is allowed only when its coordinates are exact. The payload records the
result per vertex, and its global `MeshBound` is the largest facet bound, the
largest of each facet's corners. `MeshBound` may exceed the next pair's
chord tolerance: the result is still an operand, and only step 5's gate on
the facets that pair touches can refuse it. Thus every faceted operand's
per-vertex bound or `sourceBound`, and every final weld displacement, flows
into the next result's bounds. This makes the next boolean's hidden-tangency
pre-pass sound without reconstructing analytic identity.

## 12. Refusals

Refuse before returning any partial mesh:

| Condition | Result |
|---|---|
| invalid tolerance | core §12's kind/finite/sign sentinel; zero is `ErrDegenerate` |
| canceled `Tessellate` | `ctx.Err()` unchanged; no partial mesh |
| payload class not implemented | `ErrUnsupported` |
| free-form section chording past the record's exact-rational work budget (`agent-docs/spline-design.md` R7) or past one curve's chord cap (R8) | `ErrUnsupported`, before the station chain is emitted |
| faceted request finer than the certified maximum face bound | `ErrUnsupported` |
| prism request whose tolerance the payload's section displacement exhausts | `ErrUnsupported` |
| a `Verification` naming no level of §1 | `ErrUnsupported`, before any chording |
| meridian/angular, per-mesh facet, cumulative facet-work, cumulative pair-test, or certified-interval proof budget exceeded; integer size overflow | `ErrUnsupported`, before the refused allocation/audit starts. The cumulative pair-test budget is charged, and so can refuse, only at a level that runs the facet-contact audit (§3) |
| non-finite `rhoMax`, `deltaC`, `deltaR`, sagitta, area slack, source bound, construction/placement allowance, or symmetric-difference allowance | `ErrUnsupported` unless it proves an impossible payload invariant |
| positive chording budget whose inverse underflows, cannot produce a represented checked count, or exceeds the owning chord cap | `ErrUnsupported` before integer conversion or allocation |
| recorded on-axis incidence is not exactly one off-axis walk end plus one on-axis line end from the same loop | `ErrDegenerate` |
| positive-radius ring numerically collapses; circular generator is erased | `ErrUnsupported` |
| chording cannot prove loop simplicity/nesting/clearance or preserve it through the analytic-to-chord meridian homotopy after refinement | `ErrUnsupported` |
| non-adjacent facets intersect after refinement | `ErrUnsupported` |
| coordinate construction or placement rounding cannot prove positive facets and unchanged contact/component topology over its affine homotopy | `ErrUnsupported` |
| directed-edge audit fails, a vertex link is not one connected cycle, or a triangle has zero area | `ErrUnsupported`; a missing/conflicting source role is `ErrDegenerate` because the body topology contradicts its payload |
| a curved stitched body outside `agent-docs/surface-design.md` §10.1's complete one-source revolve-sheet gate and §10.2's sibling-weld gate; refusal names a source surface kind | `ErrUnsupported` |
| a mesh has no finite construction/placement-homotopy allowance when used by a boolean | boolean call returns `ErrUnsupported`; export remains available when the payload's own boundary proofs pass |

NEVER snap, weld, drop a facet, round a near-axis ring onto the axis, or perturb a
sample to make an analytic mesh close. Refine or refuse.

## 13. Increments

Every increment below has shipped. Each "Stays staged" entry names work that increment left out; an entry that no
later row lands is not implemented.

| Increment | Lands | Stays staged |
|---|---|---|
| **T1** | common proof record + audits; prism/cup/faceted paths expressed by §§2–7 without changing their public API | revolve |
| **T2** | revolve line generators: cylinder/cone/plane cells, smallest-count correction, global angular sequence, partial caps, full-turn cycles, poles/apexes, axis-incidence + vertex-link manifold audits, meridian nesting/homotopy audit, construction/placement rounding proofs, two-sided bound, cut-stable area slack, STL/OBJ | circular generators; the occupied-volume proof |
| **T3** | circular meridian generators: sphere/torus cells, axis-to-axis minimum, circular meridian nesting/homotopy audit, non-adjacent-intersection refinement, cut-stable circular-cell area proof | the occupied-volume proof |
| **T4** | meridian first-moment allowance + certified per-cell angular homotopy integral; finite `volSymDiff`; revolve admitted to booleans | density improvements |
| **T5** | deterministic local meridian refinement and global angular density improvements | tighter free-form Revolve chording; current Tier A uses §8's dyadic stations and §10–§11's conservative proofs |
| **T6** | `loftPayload` exact restatement: source-face-preserving wall/cap triangle copy, a proof record carrying the payload's own facet departure `absSumUpper(matchedDelta, maxTwistOffsetUpper)` (zero only when both published terms are zero under loft §5.2's conditions), and mesh-boolean admission | loft surveys and analytic pair clearance |
| **T7** | `capBlendPayload` tessellation: `agent-docs/tessellation-reach-design.md` §7 owns its cells, proof-record row and refusals; mesh-boolean admission for a band of line-line miters, exactly G1 joins, whole turns and a prism chamfer's line-arc miters and reflex corners | mesh-boolean admission for two circular walls at a genuine miter |
| **T8** | `stitchPayload` exact restatement, all-planar case only, CLOSED or OPEN: source-face-preserving triangle copy attributed by the payload's own recorded per-triangle face, a proof record carrying the largest per-face vertex bound and its per-triangle area-slack term, the closed-mesh audit plus its own vertex-link safety net on a CLOSED body, and §1.2's manifold-with-boundary audit on an OPEN one; a zero occupied-volume proof and mesh-boolean admission for a CLOSED body whose every vertex bound is exactly zero | a curved or mixed stitched body's own mesh; mesh-boolean admission for a stitched body carrying any nonzero vertex bound, placed or certificate-welded |

| **T9** | `Verification` and `WithVerification`: the three levels of §1, the cache key that carries the level (§1.1), the facet-contact audit and the two volume-class proofs gated on it, `BoundaryVerified`/`VolumeVerified`, and `STL`/`OBJ` defaulting to `VerifyNone` | a per-audit selection finer than the three levels |
| **T10** | One complete revolve-sheet source copied through a curved or mixed `Stitch`: reuse the source mesher's shared stations, map source faces to live stitched faces, carry its face and area bounds, and run the closed or sheet audits; `BoundaryVerified` follows the source contact audit | new welds or vertex merges, other source payloads, non-identity stitch placement, and a chorded stitch occupied-volume proof |
| **T11** | An OPEN stitched result made from all `Unstitch` siblings of one revolve sheet: restore original edge and vertex identity through copied loop positions, admit only welds that rejoin the identical original edge, and reuse T10's source mesh and proofs | independently generated seams and placed siblings |

Each increment ships its computed geometry tests with it. §§8–10 prove the
revolve mesh itself, which is what T2/T3 export; T4's occupied-volume proof is
what lets it enter the boolean. `agent-docs/tessellation-reach-design.md` owns the
implementation plan and order for T2–T4, T6, T7 and the P5 chording, and the
completion of §2's proof record on `Mesh` they all publish into.

## 14. Test obligations

For T10, `agent-docs/surface-design.md` §15 T83–T89 names the curved stitched
fixtures, computed geometry, refusal cases and two shown-to-fail proof legs.
The source revolve sheet's own mesh and the stitched mesh must share every
vertex coordinate and triangle index at the same tolerance; only winding
and live-face attribution may change. A curved seam made by a new weld
must refuse until both faces can reuse one chord station sequence.

For T11, `agent-docs/surface-design.md` §15 T101–T102 checks a real welded
curved seam and the placed-sibling refusal. The original source mesh is
the producer and the re-stitched sheet mesh is its consumer; their shared
edge must reuse the same vertex indices, not merely equal coordinates.

- Assert directed-edge closure, positive triangle area, outward winding, and
  `len(SourceFaces) == len(Triangles)` on every payload class.
- Assert byte-identical repeated STL/OBJ output.
- Assert the chording component is `<= tol` and the smallest valid count at
  threshold tolerances on both sides of every chord-count change. Include a
  payload-displacement fixture whose complete `Bound` exceeds `tol`, and each
  closed-walk/axis-to-axis minimum. For radius 1,
  cover budgets equal to and above `2r`, including 5 mm: choose the minimum
  count without evaluating an out-of-domain inverse. Exercise inverse
  underflow, unrepresentable ceiling, and cap overflow; each MUST refuse before
  conversion or allocation.
- Tessellate a prism carrying a nonzero section displacement: assert the
  displacement is charged to `Bound` and to `areaSlack`, that `Bound <= tol`
  where no unreserved displacement rides beside it, and that a tolerance at or
  below the displacement refuses. Assert an undisplaced prism at the same
  tolerance chords against the whole of it — the same count and the same bound
  a reservation would have cost it.
- Tessellate a prism carrying an unreserved axial displacement at a tolerance
  below it and assert the published `Bound` exceeds that tolerance, both with
  no section displacement beside it and with a nonzero one the reservation does
  pay for.
- At large coordinate magnitudes under identity placement, assert `deltaC` is
  nonzero when required and is charged to each source bound, `Bound`,
  `areaSlack`, and `volSymDiff`. Repeat under a nonidentity transform and charge
  `deltaR` separately. Refuse when their downward-rounded subtraction leaves no
  positive chording budget.
- Sample true line/cylinder/cone/plane/sphere/torus patches densely only as a
  falsifier: any observed distance above `Bound` fails; passing samples never
  replace the proof.
- Cover a full cylinder, partial cone, planar annulus, full sphere, spherical
  band, ring torus, concave torus wall, reflected placement, holes, and several
  shells.
- Cover poles/apexes at each end and both ends; assert one interned vertex,
  fan triangles only, no degenerate quad, and one connected link cycle. Encode a
  disk tangent to the axis as two semicircular `ArcSeg` walks sharing the
  tangent endpoint; over a full turn `Revolve` MUST reject the two-sector horn
  as `ErrDegenerate` before tessellation.
- Cover a partial on-axis line; assert both caps share one axis edge.
- Verify every wall/cap/rim triangle maps to the expected live source face,
  including a coalesced face with several origins.
- Give prism/cup caps, floors, and rims circular trims; prove each planar
  `sourceBound` covers its trim sagitta and make a boolean contact lie strictly
  inside the omitted circular segment. Keep a zero-bound case whose planar
  polygon and stored coordinates are both proved exact.
- For full and partial revolves, put a hole in a narrow outer-loop bulge. Cover
  clearances below and above the summed sagitta tubes; assert deterministic
  refinement or refusal before any mesh/proof is returned, and acceptance only
  when simplicity, nesting, and the whole meridian homotopy are certified.
- Check `areaSlack` against high-precision local area differences for every
  surface class. Include an inner-torus cell whose Jacobian error changes sign
  and a downstream boolean retaining one sign lobe; the certified `Ecell` MUST
  bound the retained error without whole-cell cancellation.
- Check prism/cup `volSymDiff` against exact circular-segment examples.
- Cover an admitted `loftPayload`: every wall/cap triangle and source face is
  copied unchanged; for an unplaced `LineSeg`-only loft whose every station is
  PINNED (loft §5.2) `sourceBound`, `Bound`, `areaSlack`, and `volSymDiff` are
  zero and a loft/prism boolean succeeds through the all-planar zero-bound
  path. Cover a CHORDED exact degree-1 Tier A free-form loft whose published
  `matchedDelta` and `maxTwistOffsetUpper` are both zero under loft §5.2's
  conditions; it MUST enter that same zero-bound path. For one under a
  non-identity motion, for an identity-motion CHORDED one with positive
  `matchedDelta`, and for an identity-motion one holding a station loft §5.2's
  table does not pin, each of those four proof values equals the term §2's own
  payload row states, and the same boolean succeeds. The positive
  `matchedDelta` case MUST use the positive-bound path; zero-bound admission
  still requires both facet-departure terms to be zero by value under loft
  §5.2's conditions.
- Cover a surface-result loft: copy only recorded wall triangles, match its
  free section rims to recorded free edges, and keep `VolumeVerified()` false.
  Replacing one wall triangle with one held cap triangle MUST fail §1.2's audit.
- Prove the T4 interval integrator encloses analytic fixed-sign cells and
  adversarial sign-changing cells; budget exhaustion MUST refuse.
- Exercise revolve×prism and revolve×revolve booleans after T4, including a
  hidden tangency refusal and a shallow crossing whose rim amplification
  refuses.
- Exercise a second-generation faceted boolean whose held facets miss a contact
  inside inherited nonzero `Delta`; the hidden-tangency pre-pass MUST refuse.
- Place a body inside the curved hole of a larger annular operand, with a true
  positive gap smaller than the hole wall's `sourceBound`, so chording the
  concave wall inward makes the two held facet sets meet while the true bodies
  stay disjoint. The pre-pass MUST refuse that positive-bound pair; a held meet
  within `b` is never read as a true meet, and no union may return one held lump
  for the true two-lump result.
- Boolean two exact all-planar operands whose rational intersection vertices
  round inexactly at the final weld. Assert the affected face bounds and
  `boundaryCert.Delta` include the upward-rounded coordinate displacement, then
  use that result in a second boolean with contact inside the inherited weld
  allowance; the hidden-tangency pre-pass MUST refuse.
- Exercise a certificate-zero all-planar faceted operand; inherited
  `sourceBound == 0` MUST remain admissible.
- Fuzz valid revolve payloads across tolerance scales; a result is either a
  mesh satisfying every invariant or `ErrUnsupported`, never a cracked mesh.
- Hit each fixed facet/work ceiling exactly and one unit beyond it. Assert the
  over-budget facet request refuses before allocation, the contact audit
  refuses before its next scan or exact predicate, and retries never reset
  either cumulative counter.
- Tessellate one body at one tolerance at `VerifyNone` and at `VerifyAll`;
  assert the two meshes are vertex- and index-identical and their `Bound` and
  source faces agree, while `BoundaryVerified` and `VolumeVerified` differ.
- Assert a dense revolve whose conservative all-pairs estimate exceeds the
  ceiling succeeds when its bounded spatial audit fits, with both boundary and
  volume proofs published.
- Assert the per-facet positive-area check still refuses at `VerifyNone`, shown
  to fail by deleting the hoisted check.
- Assert the one-entry cache never answers one level's request with another
  level's mesh, in both directions, at one tolerance.
- Assert `Union`, `Cut` and `Intersect` refuse an operand mesh built below
  `VerifyBoundary` with a message naming the declined audit, and one built at
  `VerifyBoundary` but below `VerifyAll` with the missing-volume-proof message.
- Assert `STL` and `OBJ` write a dense body at a stated tolerance under
  `VerifyAll`. Assert the bytes are identical wherever multiple levels
  succeed.

## 15. Open implementation choice

§10.2's absolute Jacobian-difference integral and §11's absolute triple integral use complete sign
decomposition where it exists in closed form and certified interval subdivision otherwise. Either path is
admissible only when it proves the same outward-rounded `Ecell` or `Icell` under the shared fixed subdivision
budget; heuristic quadrature is not. The paths below are the ones implemented.

**T2's `Ecell` is complete sign decomposition, in closed form.** For a STRAIGHT
generator both densities collapse and the decomposition needs no root isolation
at all. Over the cell's common domain `(t, u)` in `[0,1]²`, with `t` along the
meridian chord and `u` across one angular interval, `z(t)` and `rho(t)` are
affine, so
`dFtrue/dt x dFtrue/du = rho(t) * dphi * (rho' * w - z' * e)`, and `w` and `e`
are orthogonal unit vectors:

```text
Jtrue(t, u) = L * dphi * rho(t),   L = sqrt(z'^2 + rho'^2)
```

which does not depend on `u`. The held facet is flat, so its own
parameterization is affine and `Jheld` is the constant twice-area on each half
of the domain the fixed diagonal cuts. Their difference is therefore LINEAR in
`t` on each half. With `a` and `b` its values at the two ends, and `s = abs(a)/(abs(a)+abs(b))` where they
differ in sign, each sign-fixed piece integrates in closed form (`absLinearMoment`):

```text
integral abs(f)*t = (abs(a) + 2*abs(b))/6                              (one sign)
integral abs(f)*t = abs(a)*s^2/6 + abs(b)*(1-s)*(s/2 + (1-s)/3)        (sign change at s)
```

Every term is non-negative and grows with each factor, so rounding each float step up bounds the sum. The width of an
enclosed end is charged as a second line of radii. A pole fan is
the same statement with the domain's pole edge collapsed: `Jtrue` and `Jheld`
are both linear in `t` through the origin there. `cos dphi` and `sin dphi` enter
only through the ideal triangle's own enclosed area, never inside a root
isolation, so no widening can lose a sign on a thin cell. One evaluation answers for every angular
interval of a cell, because interval `l`'s ideal samples are the exact rotation
of interval 0's about the axis and a rotation is an isometry.

The two ideal triangles need one cross product (`CellFrame.TwiceAreas`). With `A = dz*w + drho*e(phi0)` and
`C = e(phi1) - e(phi0)`, the triangle edges are `A`, `A + rho1*C` and `rho0*C`, so twice their areas are
`rho1*length(A x C)` and `rho0*length(A x C)`. This holds for any basis vectors, and the axis position does not enter.
`w`, `e(phi0)` and `C` are enclosed once for a mesh. `Ecell` is computed from there in float intervals rounded outward at
every step (`RevIv`), for straight and circular generators alike.

A cell clear of the axis takes the smaller of that integral and a second bound
(`revolvemesh.RevolveTrapezoidAreaSlack`). The integral pairs points by `(t, u)`,
so on a slanted or flat ring cell a triangle's constant density faces a true
density that grows with the radius, and the result does not shrink with the step.
The second bound pairs each true point with the point at the same angle and the same
`t` in the flat trapezoid of the cell's four ideal corners. Both held triangles lie in
that plane, so the diagonal does not matter. Let `h` be half the step, `phi` the
angle from the chord's middle and `H = sqrt(z'^2 + rho'^2 * cos(h)^2)`:

```text
held density = H * rho(t) * cos(h) / cos(phi)^2
true density = L * rho(t)
cos(h)^2 <= held / true <= 1 / cos(h)        (L * cos(h) <= H <= L, abs(phi) <= h)
abs(held - true) <= h^2 * true               (h <= 1)
Ecell <= step^3 / 8 * (rho0 + rho1) * L
```

The last step but one uses `sin(h)^2 <= h^2` and `cos(h) >= 1 - h^2/2 >= 1/(1 + h^2)`.
The gap is bounded at every point, so a kept subset is covered as above. Paired points lie on one radial ray at most
the sagitta apart. A step above 2 rad keeps the integral alone.

**T3's `Ecell` is certified interval subdivision.** A CIRCULAR generator has no
closed-form sign decomposition. Matching the arc to its chord by the shared parameter gives
the arc a CONSTANT speed `r*abs(dTheta)`, so `Jtrue` keeps the straight case's
independence from `u`:

```text
Jtrue(t, u) = r*abs(dTheta) * dphi * rho(t),
rho(t)      = cV + r*sin(theta0 + t*dTheta)
```

`Jheld` is still the flat facet's constant twice-area on each half of the
domain the fixed diagonal cuts (a pole fan's is linear in `t` through the
origin, as in T2). Their difference is therefore a sinusoid against a constant,
whose zeros are arcsines rather than rational quotients: isolating them exactly
is not available, and every closed form for the sign-fixed pieces would have to
call a trig function this package refuses to trust for a published bound.

So the meridian direction of each half-domain is cut into a fixed number of
equal pieces. Every NODE of that subdivision encloses `rho` through the
certified radian sine enclosure, which never compares against pi. One piece is
then charged the larger of its two nodes' magnitudes for `Jtrue - Jheld`, plus
the proven second-order allowance `max(abs(f''))*h^2/8` that bounds how far a
twice-differentiable integrand departs from the chord through its own
endpoints, times the exact integral of its half's weight over the piece.
Because the absolute value is taken inside each piece, nothing cancels between
pieces and the sum is an upper bound at any depth: depth buys tightness, never
soundness, which is what makes a fixed budget admissible here. The sine is enclosed at the start angle and for one step;
the addition identities carry it from node to node in outward-rounded float intervals. An inner-torus cell whose Jacobian
error changes sign is charged the sum of both lobes rather than their
difference, so a later boolean retaining one lobe is still bounded.

The model the subdivision integrates is the payload's own AXIS-coordinate
circle, the same reading T2 takes when it measures a straight cell's meridian
length from the held samples. Its departure from the exact axis image of the
recorded curve is a coordinate-construction displacement bounded by `deltaC`;
the `rho` enclosure is widened by it, and §10.2's per-triangle coordinate-stage
allowance charges it again.

**T4's `Icell` is certified interval subdivision, over one shared factor.** The
triple integral separates exactly before any budget is spent, which is what
makes the choice cheap. In the axis basis, with `e(phi)` the unit radial
direction, `A(u) = e(phi0 + u*dphi)` the rotated point and `C(u)` the chord
point between `e(phi0)` and `e(phi1)`, `dH/dlambda` and `dH/du` both lie in the
`(e0, e1)` plane while `dH/dt = z'*w + rho'*E`, so the `rho'` term of the cross
product points along `w` and the `dH/dlambda` dot kills it. What survives is

```text
dH/dlambda . (dH/dt x dH/du) = z' * rho(t)^2 * (Eu ^ (C - A))
```

with `^` the in-plane scalar cross product. `z` and `rho` are affine along the
meridian chord, so the `t` direction integrates in closed form as
`abs(z1 - z0) * (rho0^2 + rho0*rho1 + rho1^2)/3`, read in floats that round up at
every step from the largest `abs(rho)` of each end, and the remaining
factor depends on `dphi` ALONE. A rotation about the axis is an isometry, so one
reading of that factor answers for every cell of the mesh and for every angular
interval of each of them — it is proven ONCE per mesh rather than once per cell,
and a deeper cut costs nothing per facet.

Inside that factor the `lambda` direction is closed form and exact: the
integrand is a convex combination `(1-lambda)*P(u) + lambda*Q(u)`, so the
triangle inequality gives `(abs(P) + abs(Q))/2` after integrating `lambda` out.
The `u` direction has no closed form — `P` and `Q` are sinusoids against
constants, whose zeros are arcsines — so it takes the same certified
subdivision T3 does, with the same node-plus-second-order-allowance shape:
every node encloses `P` and `Q` through the certified radian sine enclosure,
which never compares against pi, and one piece is charged the larger of its two
nodes' magnitudes plus a proven `max(abs(f''))*h^2/8` term. Reading the NODES
rather than enclosing a whole piece is not an optimisation here but a
correctness requirement: `P` is of order `dphi^3` while a piece-wide enclosure
widens by the piece's own width, of order `dphi/N`, so a whole-piece reading
stops converging.

Because the absolute value is taken inside every piece, nothing cancels and the
sum is an upper bound at any depth. `Mmeridian` is closed form beside it: the
sliver between each meridian arc and its chord is charged its own proven total
area times a proven upper bound on `rho` over it, and `revolvemesh.ChordSegmentArea` already
states the first without a trig call.

### Explicit aligned-circle STL

Only export.STLAlignedCircles may select a private alternative to a fresh VerifyAll mesh.
Capture live eager native XY extrusions and single eager axis mirrors under the document lock.
Reject step and union journal contexts for the captured document, and active runs.
Reject deferred placements before reading geometry. Require sealed bounded history and one immutable
source at capture time. A matching cached baseline carries no sample trace and stays unchanged.
The candidate never enters ordinary dispatch, the body cache, measurement or Boolean consumers.

For whole reversed circular holes only, pair turn 1-k/n with (n-k) mod n in the forward walk.
Require the actual joined start bound, exact parameter range, unchanged indexing and exact vertical
correspondence. Use the original vertex reach plus twice the maximum held world move as a common
endpoint envelope. Require strict supporting half-planes throughout this envelope. Separate each
expanded disk from the other loops including both sagittae, reaches and a clearance floor.
The requested tolerance must cover the baseline bound plus the maximum vertex movement.
The same convex coefficients in corresponding triangles prove this distance in both directions.

Decad checks its own held mesh here because Sketch does not own the triangulation or rounded vertices.
Require simple disjoint oriented projected loops with exactly one exterior. Both caps must use only
their rim vertices and match under vertical projection with opposite winding. Check positive projected
triangles, exact directed edge cancellation and a single fan at every rim vertex. The winding sum
then equals one in material and zero outside. Overlapping interiors would give at least two.
At any interior point of a paired edge the two triangles fill a neighborhood on opposite sides.
An additional edge or vertex touching that open edge would put a third triangle into this neighborhood.
Paired vertical quads close the shell. This certificate applies separately to both endpoint meshes.

One bounded observer owns all optional storage and work including both geometry audits. Exhaustion
disables the candidate permanently without affecting the verified baseline. Cancellation and baseline
errors propagate. Select once before the first write. Never retry partial output.
The optional budget covers proof visits and storage. After exhaustion the ordinary builder may still
invoke constant-time inactive callbacks. The ordinary builder retains its own limits.
