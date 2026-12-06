# Exact chained Cut over line prisms

## Status and dependency

The public `Cut` tries this fallback after an unsupported contact refusal. It uses the authenticated source,
sealed Sketch graph and exact shell contracts in [the exact-position union design](exact-position-union-design.md)
to build a private two-prism union. This document specifies the result of cutting that union from the original
stock. The public many-body Union route has separate publication and reader requirements.

The module boundary gate in `module-boundary.md` applies to this design and every implementation PR. Geometry,
not a consumer name or a near-contact threshold, selects the route.

## Inputs and set to compute

After the normal `Cut` and existing regroup routes refuse, recognize the public expression `(A − B) − C` through
authenticated history. `A` is a live-source-derived solid with a certified exact rational triangular boundary;
initially admit only an untransformed, zero-displacement faceted solid whose complete audited mesh denotes that
solid. Both `B` and `C` are direct, co-directional, hole-free whole-line Extrudes, with zero unknown section and
axial displacement. Admit only finite, invertible, exactly authenticated placements and exact ordered levels.
The history must identify the actual stock and the actual tools consumed by the two public calls. Do not replay a
different source, recover a source from a close mesh, or admit a curved, uncertain, modified or stale source.

Build `U = B ∪ C` by the exact-position union dependency. Compute the regularized difference
`R = closure(interior(A \ U))`. Exact rational values remain distinct when their binary64 roundings coincide.
The first implementation may refuse nonmanifold results, unsupported touching arrangements, empty solids and
unrepresentable held embeddings under existing Boolean error conventions. It must admit the real consumer case
and independent members of this geometry class before public dispatch is enabled. A refused probe returns the
original refusal unless cancellation or an actual invariant failure requires the existing error path.

## Source handoff and Sketch

The union dependency owns the frozen source snapshot: document and immutable producer identities, revisions,
ordered directed loops and their closing paths, frame, placement, exact extent levels and displacement evidence.
Derive the common frame and each source-to-frame affine map exactly from the recorded finite numbers; prove
invertibility and the common axis and plane relations. A float endpoint is its exact dyadic value; an inverse frame
may yield non-dyadic rationals. Compare the complete multiset of directed source edges and endpoints, including
their IDs and closures, with the sealed Sketch snapshot by rational equality. Reject missing, extra, reversed,
changed or unaccounted edges and any unknown displacement. Repeat live-input and source-revision checks at commit.

Sketch owns the rational line-scene API, independently designed and reviewed in Sketch. It
copies canonical numerator and positive denominator values and directed source IDs into an immutable snapshot.
Its sealed graph binds IDs to that snapshot and supplies complete intersection and overlap subdivision, oriented
incidences with multiplicity, cyclic vertex order, face walks, adjacency, exterior and per-source membership.
It certifies completeness and its fill rule; an unsupported degeneracy refuses. Decad selects graph cells by
membership and exact slab levels, never mints the seal or rebuilds a rounded scene. Stale IDs and changed source
bytes refuse. The independent review covers ownership, size limits, cancellation and the consumer's exact source
comparison. The existing Sketch rational snapshot alone does not provide the arrangement certificate.

On each intersected triangle plane, Decad feeds directed triangle outlines and intersection events into the
Sketch arrangement. The sealed subdivision preserves directed source incidence and membership. Decad verifies
the directed handoff against the exact submitted source data, and splits a selected cell at an isolated contact
point before auditing coverage. Decad owns 3D triangle-plane intersections and spatial classification.
For each rational plane, drop a coordinate whose exact normal component is nonzero. The remaining two rational
coordinates and the exact plane equation
give an invertible projection and lift; its orientation sign fixes directed incidence on the plane.

## Exact Cut and contact dispatch

Keep two distinct immutable capabilities: (1) a held facet really denotes its held triangle, as the existing
`BoolMesh.Exact` contract states; (2) an authenticated rational shell denotes the true boundary, with an
exact vertex and triangle for every shell facet. The second never sets the first merely because its held mesh
is close. Prepare rational vertices, exact normals, exact per-facet boxes, adjacency and source IDs per call.
Use exact interval boxes for broad phase, including the bounds of both rational and dyadic inputs. Any float
filter must enclose the actual rational coordinates and prove its sign or exclusion; otherwise use exact
arithmetic. A held-coordinate zero, a held box exclusion or a float expansion proved only for dyadic lifts
cannot decide a rational relation.

Route all contact and classification reads of a rational operand through this capability, including live and
replay variants. Audit `triTriSpan` and triangle-plane signs, `facetPlane.side` and its `carrierFace`, `seatSkip`
and `flushVerdict` callers, coplanar clipping and face boxes, edge-side and grazing, contact memo keys,
`pairExact`, anchors, ray/parity projections and boundary point ties. Disable a shortcut unless it is proved for
the actual rational data. Preserve the held embedding audit as a separate held-coordinate operation; it cannot
prove true contact. A proximity gate may accept a face pair only after the exact classification and all required
source-bound premises are established. Unknown relation returns the existing unsupported-contact refusal.

For each exact triangle pair whose exact boxes overlap, compute the exact 3D intersection: empty, point, segment,
or coplanar overlap. Use the sealed planar arrangement for overlapping coplanar triangles and for the complete
set of cuts on each source triangle. All cuts, original triangle boundaries and shared intersection endpoints
must have stable exact identities across both operands. Insert every crossing and overlap endpoint before
triangulation. A face cell's interior is classified by exact point-in-solid parity against the other sealed
shell, with a ray direction proved to avoid vertices and edges; retry another exact direction or refuse. On a
coincident patch, use the incident oriented material sides of *both* solids, not a parity sample on the boundary.
Evaluate `inside(A) && !inside(U)` on both incident sides; keep a patch exactly when these values differ and
orient it from material to exterior. Classify lower-dimensional contacts through their incident sectors; reject an ambiguous sector or a
nonmanifold result. Independent exact directed-edge pairing, vertex links, orientation, shell nesting and
nonadjacent intersection checks must establish a closed embedded boundary with the same occupied set `R`.
Paired edges and volume equality by themselves do not establish this invariant.

## Rewrites and bounds

Carry an immutable exact boundary and its source-cell provenance through the Cut, including every newly created
intersection point. Each operation must preserve the oriented boundary as a geometric chain:

| Stage | Required evidence before continuing |
|---|---|
| Subdivision and triangulation | Every exact cell is covered once, with consistent orientation; shared edges use identical exact points. |
| Conforming | Each inserted point lies exactly on the split edge; replacement triangles cover the original oriented triangle and carry its source and bound. |
| Planar simplification and needle/fold flips | Exact coplanarity, convexity, same covered region and orientation, and valid source mapping. Otherwise skip the rewrite or refuse. |
| Rounding, embedding and weld | Keep the pre-round triangle-to-held-vertex map even for collapsed triangles. Each exact corner maps to its final held position, with an outward-rounded displacement. Audit held closure, embedding, vertex links and nesting. Refuse a lost component or any unproved component correspondence; a closed held mesh alone is insufficient. |

For each exact pre-round triangle, affine barycentric interpolation gives a two-sided surface-distance bound by
the largest of its three final vertex displacements, including triangles collapsed by welding. Use the existing
`mesh_stitch.go` pre-round area and dropped-area machinery only after proving its inputs enclose these rational
triangles, including moved vertices, all collapsed facets and any flips. An oriented linear homotopy from every
exact triangle to its held image bounds the volume swept by that triangle. Outward-sum the individual swept
volumes, including collapsed triangles and arithmetic rounding. Prove both endpoints are embedded oriented
boundaries of the corresponding solids; then the winding change bounds occupied symmetric difference by that
sum. Refuse if this correspondence, component survival or a finite bound cannot be established. Surface area
and component count need their own proofs; neither follows from volume or maximum displacement.

For later extension to bounded stock or tools, first prove bounds `eA` and `eU` on occupied symmetric differences
for the actual accepted inputs. Since `(A − U) △ (A' − U')` is contained in `(A △ A') ∪ (U △ U')`, add `eA`,
`eU`, the separately proved Boolean/rounding allowance and every arithmetic charge with outward rounding. The
initial exact input class has zero inherited set error. A held signed-volume sum alone is never a true-volume
proof; report `Approximate` whenever the resulting bound is nonzero.

## Readers and ownership

The immutable result certificate owns copies of the exact shell, final held correspondence, source lineage,
membership and bounds. It contains no mutable caller slices, scratch globals, context, document or borrowed
Sketch scene. Source retirement does not erase the frozen source records. The exact-position union reader
inventory applies to this result, with these explicit Cut gates:

| Consumer | Published claim |
|---|---|
| Retained planes, normals, face/edge roles, selectors, upstream and diagnostics | Clear analytic tags and source adjacency unless their own exact trim and correspondence proof passes. Diagnostics describe the actual accepted route and warnings; no cleared evidence becomes a success claim. |
| Volume, area, centroid, mass, inertia and bounds | Volume uses the proven symmetric-difference and arithmetic allowances. Other quantities need their own enclosure, including removed facets and placement, or refuse. |
| Tessellate, VerifyAll and STL | Publish the audited held mesh and its proved bounds under their existing tolerance and verification contracts. VerifyAll does not independently establish the original-source Cut. STL carries no certificate. |
| STEP and body wire | STEP may export faceted geometry under its held-mesh contract; it must not emit unproved analytic faces. Body wire carries only bounds its format and receiver validate. Neither import recreates a private source seal. |
| Section, point location, contacts, clearance, surveys, motion and later Booleans | Use a separately proved consumer for the exact certificate and all operands, or return the existing unsupported or undecided result. Never silently treat the held mesh as an exact source. |
| Copy, transforms, patterns, serialization and refinement | Transfer the certificate only when the operation proves its exact map and all bound charges; otherwise invalidate the certificate and refuse any dependent claim. Do not preserve source identities through a lossy export/import. |

An unlisted reader must refuse an unsupported claim before publication. If its public API cannot report refusal,
the Boolean itself refuses until that reader's contract is proved. The implementation must inventory
indirect dispatches, including replay, cached results and public topology construction, before enabling the route.

`exactcut.ResultPayload` keeps the audited boundary separate from `facetedrecord.Payload` so that later
operations cannot treat a restated triangle as an exact source. The public face, edge, vertex and selector
handles describe the held boundary. A held face represents the preimages of its surviving triangles.
The builder uses each held plane group's triangle orientation to order and label the outside loop and holes.
Assign each collapsed triangle to one held face containing its image, which is an incident edge or vertex.
The barycentric bound also covers these images, and each face's area allowance covers every dropped triangle's
area. Edge endpoints are held positions with bounded exact witnesses. A held edge carries no exact trim identity,
normal or true length. Length and endpoint selectors on these handles compare the stored geometry.

Point and mass queries use verified tessellation with the boundary and occupied-volume bounds, respectively.
The planar-pose fallback reads the mesh displacement and widens contact or motion claims with it. Analytic
clearance and survey readers lack a carrier for this payload and leave overlapping cases undecided. Bounds can
still decide separation. `SectionOutline` cuts only the verified held mesh and carries its displacement.
`Section`, refinement, placement, and mesh Boolean admission refuse the payload. STEP and body wire send
faceted geometry, and body wire records the sender's boundary bound for the receiver. Tessellation caches
retain that bound and the audited face map. The digest includes the immutable payload and its producer IDs.

## Atomic publication and internal owners

Evaluate in call-local state after the ordinary refusal. Stage the result, proof, public history, IDs and
retirements without modifying the document. Under the same publication and live-body locks as the existing
Boolean commit, recheck document and container ownership, both public live operands, their identities and
revisions, the actual history source records, and cancellation. Publish the new body and the single public second
Cut history record atomically, and retire the two public inputs exactly as an ordinary Cut does. The private
union is neither a public body nor a history operation. A failure, cancellation or concurrent mutation publishes
no partial body, history, IDs or retirement. Use the existing lock order and error mapping.

`internal/exactunion` owns source reconstruction and slab selection; `internal/exactcut` owns exact triangle
intersection, classification, boundary certification and correspondence. It reuses the held-mesh stitch and
faceted body builder. Sketch owns planar arrangements. The root adapter in `boolean_regroup.go` reads private
`Document.producers`, actual body handles and revisions, and the document's publication/retirement state.
It passes immutable plain records to
the internal packages. It also maps existing Boolean errors. The algorithms do not take root `Body`, `Face`,
`Mesh` or `Document` pointers. Recheck this ownership against actual code at each implementation PR.

## Acceptance and cost

First exercise the real source producers and original two public Cuts through the actual sealed graph and Cut
consumer, without injected graphs, false held-exact flags, operand moves or contact bypasses. An independently
reviewed rational or interval integration must use the original stock and tool descriptions, not the Cut mesh
or its membership calculation. Its true-volume interval must be contained in the published outward interval and
meet the precision rule in the exact-position union design. Also check source-to-held surface bounds, component
correspondence, diagnostics, VerifyAll, STL and faceted STEP. A successful held export or held-volume sum does
not pass the true-source gate.

Use small varied producer-to-consumer tests for actual crossings, coincident patches, edge and point touches,
tiny positive gaps, opposite signs of the real-level separation, distinct levels with the same float, overlaps,
different tool shapes and both operand orders where meaningful. Include curved and uncertain sources that
refuse, stale graph/source IDs, altered directed edges, unsupported placement and lost edges. Test cancellation
at staging and locked publication, concurrent mutation, simultaneous calls, lifecycle and every reader/refusal.
Tests must not manufacture a certificate to stand in for the actual producer.

Initially cap the source stock at 100,000 triangles, the union graph at 4,096 edges, each exact numerator and
denominator at 4,096 bits, and the Cut subdivision at 500,000 triangles. Check the subdivision cap before
appending; overflow or an exceeded cap returns the existing unsupported result. These are implementation limits,
not geometry tolerances. Apply normal context cancellation, including long loops and the last locked check.
Do not add a new accounting system solely for this route. Place expensive setup after existing refusals and
measure ns/op and allocs/op on real unaffected Boolean producers before and after. If a shared path adds
counting, its uncounted path must add no allocations and as close to zero time as possible; report the measured
remainder. Implement in independently reviewed increments: Sketch snapshot/graph and triangle arrangement,
authenticated union, exact-contact Cut, rewrite and reader certificates, then public dispatch and the real
consumer acceptance. A prerequisite is not accepted until its real producer feeds its real consumer.
