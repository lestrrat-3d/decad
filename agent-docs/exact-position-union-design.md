# Exact-position union design

## Status and acceptance

This is a proposed, unimplemented route. It admits a reusable class of unions of
co-directional straight prisms with closed, whole-line polygonal sections, including
holes and multiple components only where the proofs below establish them. It preserves
the actual accepted operands' denoted sets. It does not merge near lines, levels, cells
or vertices. The public many-body `Union` returns an ordinary body only after all
publication and reader gates below pass. The actual cap producer is an integration
case, not an admission predicate or a repository test fixture.

Acceptance requires the actual five source Extrudes, their public `Union`, the real
cap stock and public `Cut`, and the requested readers to pass in the consumer
repository. A separate certified calculation must enclose the true curved-stock Cut
volume and intersect the published interval. A comparison with the held mesh alone
does not meet this gate. The independently reviewed design and each implementation
increment must pass the module boundary gate in `module-boundary.md`.

The 2026-12-05 scratch experiment built all five intervals and ran the real Cut,
VerifyAll and faceted STEP. It did not authenticate the input graph or prove general
shell validity, true Cut volume, or source-face adjacency. The observed final volume
was 2771.1825438577293 ± 67.68828208093039 mm³; it is not a certified result of
this design. STEP did not transmit the source-distance bound.

## Source and lifetime authentication

- Admit live direct prism producers only when their recorded closed whole-line loops,
  frame, extent and actual denotation can be authenticated. Reject non-finite or
  degenerate data, uncertified fragments, unknown displacement, unsupported curves,
  invalid loops and unsupported placement. Typed nil is a caller bug.
- Bind each source to its document, immutable producer identity and revision, actual
  ordered loops, segment directions, extents, placement, existing displacement and
  exact level denotations. Derive the common invertible frame and each source's exact
  affine map from recorded finite values with exact arithmetic. Prove the actual
  section planes and axes agree; approximate frame equality is insufficient.
- Require zero section and axial denotation uncertainty for the initial route. A
  shifted operand is admitted only if its actual accepted denotation and exact shift
  are authenticated; never replay an earlier unshifted leaf. A source with only a
  displacement bound is a miss until a separate set-relation proof supports it.
- Bind the Sketch scene to every source edge and its directed exact endpoints, including
  any actual junction closing paths. Require exact equality of the complete multiset
  and orientation of scene edges and the authenticated loops. Extra, missing, reversed
  or altered lines, unknown closure paths and lost source-to-scene identity refuse.
  A separately rebuilt scene or a small coordinate residual is not authentication.
- Freeze the scene before callbacks or mutation can alter it. The snapshot owns its
  source data and revision; graph IDs and selections belong to that snapshot only.
  Keep its certificate private and immutable with the body, never forgeable through
  an ordinary rounded Sketch, serialization, or a borrowed mutable slice.
- Stage the result, history, IDs and retirements privately. Under the publication lock,
  revalidate all original live inputs, document/container ownership, revisions and
  cancellation, then publish once. Failure, exhaustion, cancellation or concurrent
  mutation publishes no body, history or retirement. Preserve required public history
  and identity semantics; do not substitute a new shortened fold history.

## Shared exact graph in sketch

`lestrrat-3d/sketch` owns the exact arrangement and its own design, API, implementation
and tests. Decad supplies authenticated finite line loops and consumes Sketch's sealed
result; it must not implement an independent 2D arrangement or use a residual to bless
a Sketch answer. The design and API in Sketch must be independently reviewed before
the Decad production route is enabled.

Represent held source coordinates as exact dyadic rationals. Split segments at exact
rational crossings and at every endpoint of coincident overlap. Preserve distinct
points even when their float representations coincide. Give each exact point and
atomic segment one stable ID in one snapshot. Each directed segment carries all
source loop and edge incidences, including direction and multiplicity. Return bounded
cells, unbounded exterior, boundary cycles, adjacency and a membership vector per
source, all bound to that same snapshot. Membership must follow the actual declared
loop fill rule, including holes and nesting; an ambiguous or unsupported degeneracy
is an explicit refusal, never a guessed parity.

Sketch must establish complete intersection enumeration, overlap subdivision,
cyclic order around every vertex, closed face walks and unbounded face, correct
membership transitions across each directed edge, and consistency across components.
Reject isolated point contacts or nonmanifold arrangements until their meaning and
3D shell admission are proved. Selected cell IDs reference the frozen graph; do not
reconstruct a second graph or round selected loops through `Profiles`. Tests include
crossings, shared carriers in both directions, duplicate and partial overlaps, nested
holes, disconnected components, touching points, near-coincident nonidentical lines,
large rationals, stale selections and cancellation. Independent rational geometry
checks falsify mistakes; they do not replace Sketch's own certificate.

## Levels, slabs and exact shell

Derive each endpoint from each actual prism extent and exact common-frame transform.
Order and deduplicate only equal rational denotations. Evaluate the active source set
on each open interval; take the union of the graph cells whose membership intersects
that set. A level where the source set changes remains even if its held float equals
an adjacent level. The real experiment has six distinct levels and five intervals;
its shortest interval is about 2.00649e-16 mm. Those numbers are observations, not
thresholds.

Use graph point ID plus exact level ID as a single vertex identity throughout all
intervals. On each level triangulate shared exact graph cells once. Emit only the
oriented difference between selected cells immediately below and above; shared
material has no interface face. Emit walls along selected/unselected graph edges in
each interval, splitting at every level and graph vertex. Preserve holes, components,
orientations and consistent diagonal choices. Each emitted triangle must have exact
nonzero area. Prove the triangles cover exactly the boundary of the union, with no
duplicate or omitted pieces. Check directed edge pairing, vertex links, shell nesting,
orientation and all prohibited nonadjacent contacts with exact predicates. Refuse
nonmanifold, touching-only or self-intersecting outputs that cannot be proved solid.
Directed edge counts or equal volume sums alone do not prove these properties.

The union's exact volume is the outward-rounded rational sum of selected exact cell
areas times exact interval heights and absolute frame determinant. Independently
compare it with the exact signed tetrahedron sum of the constructed shell. Both use
the same graph and do not independently prove source membership. Retain source
lineage and exact graph/level correspondence only while their seal remains valid.

## Held embedding and claims

Lift exact vertices into world coordinates by the authenticated affine frame using
exact arithmetic. Round to finite binary64 candidates; a bounded deterministic
float-box search may separate collisions without changing exact IDs. Measure each
exact-to-held displacement with outward rounding. After the last move, audit distinct
held vertex positions, nondegenerate facets, held closure, manifold vertex links,
orientation, shell nesting and all prohibited facet contacts. Use the existing solid
builder's independent audits as well. If a candidate cannot pass within the budget,
refuse; do not collapse a cell or increase a tolerance to manufacture success.

Corresponding triangle vertices define a barycentric correspondence: its two-sided
distance is at most the largest of the three vertex displacements. Together with
separate proofs that both exact and held boundaries enclose their stated solids, the
existing outward swept-volume bound covers their symmetric difference, including
homotopies with intermediate folds. Check its assumptions and charge numerical
rounding. A positive normal dot product is not required for this positional and volume
claim. Conversely, this correspondence does not prove exact normals, source face
identity, edge or rim adjacency, feature selectors, area, point classification or
contact. Those require their own certificates. The scratch full shell had 341
nonpositive normal dots, despite a passing held contact audit; no normal claim follows.

Clear analytic source surface tags on this payload and its descendants unless their
own producer proves them. Retain the exact shell and its seal separately from the held
mesh for the body's lifetime. A mesh-only copy, import, serialization or operation
that loses the seal must not claim exact shell identity or transfer its private proof.
The held mesh's valid topology is not proof that the true Cut has matching topology.

## Readers and later operations

Every entry point dispatching on the payload, including indirect calls, must be
inventoried and tested before public enablement. The default for an unlisted or
uncertified reader is an explicit unsupported result, not a held value presented as a
true-body answer. Existing error and report conventions apply; do not return a zero
measurement or a success-shaped empty result for a refused claim.

| Reader or operation | Permitted claim and refusal |
|---|---|
| Body lifetime, Copy, Transform, patterns, history and digest | Preserve and authenticate exact data and transform/bound it with a proof; otherwise refuse the operation or retire the exact certificate without claiming it survived. Preserve public history and retirement semantics. |
| Body faces, edges, vertices, selectors and upstream provenance | Publish only explicitly identified held features whose API contract permits them. Do not expose a held edge as an exact source rim or adjacency. Refuse selectors, normals and provenance requiring unproved correspondence. |
| Volume | Publish the exact-shell calculation with outward arithmetic and source/frame charges. For a held or later Boolean result use its separately proved symmetric-difference allowance. A bound is not Exact merely because the held arithmetic is exact. |
| Area, bounds, centroid, mass and inertia | Each needs its own outward enclosure, including placement and representation charges. Use a proved conservative method or refuse; the volume or distance bound alone is insufficient. |
| Tessellate and VerifyAll | Permit only the audited held mesh with the proven positional and volume bounds and the ordinary requested-tolerance gates. Verify reports only the properties each check proves; it does not establish literal face adjacency or true Cut volume independently. |
| Section, SectionOutline and profile reconstruction | Return a true-body section only from an authenticated exact intersection and representable output with the required bound and lineage. Otherwise refuse; do not round a graph loop into an ordinary Sketch and claim exactness. |
| Point containment, distance, clearance, contact, interference, surveys, motion and linkage | Use only algorithms with separately proved set, boundary and threshold bounds for this payload and all inputs. Return the existing undecided/refusal result when the bound cannot decide; held mesh contact alone is not exact contact. |
| Union, Cut, Intersect, Modify, Refine and feature continuation | Admit only a route with explicit true-set and output certificates, including topology and every reader it publishes. A mesh Cut can use symmetric-difference volume bounds only after its own audited Boolean proof; it cannot infer rim or source-face identity. Refuse unsupported continuation. |
| Mesh exports, including STL, OBJ, 3MF and glTF | Export only an audited held mesh under the format's ordinary contract. These formats do not carry the producer's exact identity or bound; do not claim a round trip retains either. |
| STEP, body wire and their readbacks | Emit faceted STEP only under its existing held-mesh contract; do not emit unproved analytic surfaces. STEP readback has no sender distance bound. Body wire may transmit a sender bound only when its actual DCS2 contract and receiver validation preserve it; test that independently. Never recreate the private source seal on import. |
| Surface queries and mesh print readings | Surface geometry and normal readers refuse unproved analytic claims. A mesh-facet print reading describes the held facets under its own contract, not the true-body reading. |

## Cut volume and inherited stock bound

Let the true stock and tool be A and B, and their authenticated held approximations
be A' and B'. The set identity `(A − B) △ (A' − B') ⊆ (A △ A') ∪ (B △ B')`
allows the sum of separately certified occupied-volume differences to bound the
true Cut against the exact Boolean of the held operands. Add the independently proved
mesh-Boolean output error and outward arithmetic; do not assume a successful mesh
Cut proves that last term or its source-face adjacency. Inherited source bounds must
describe the actual accepted operands and survive each actual Copy, Intersect and Cut.
If any proof is missing, the Cut's true-volume claim refuses.

The scratch stock already carried approximately ±67.68828208092444 mm³. Its final
Cut bound is dominated by that allowance. A small tool bound cannot remove it. A
tighter result requires either a narrower certified stock volume/set-difference
bound propagated through the actual stock construction, or an independent direct
enclosure of the actual curved stock minus the selected tool. Refine or source-volume
subtraction helps only if the needed occupancy, containment and rounding proofs apply;
the reports do not establish them for this stock and Cut. Preserve the wider bound
until such a proof exists. A tighter held-mesh tetrahedron sum is not a tighter
true-volume bound.

For acceptance, build an independent interval or exact integration over the real
curved stock and exact tool, including their intersection, placement and rounding.
It must not reuse the production Cut mesh, its volume certificate, or the same
unverified membership calculation. Document the independent method's source inputs,
error terms, termination, and any shared trusted primitives. Check that its interval
intersects the published Cut interval and contains known independent special cases.
If no finite independent enclosure is obtained, the true-volume acceptance gate
remains open even when VerifyAll and export pass.

## Work, memory and cancellation

One call-owned context and shared meter span source authentication, scene freeze,
Sketch graph, all exact predicates and arithmetic, sorting, selections, triangulation,
shell audits, embedding search and publication. A later public Cut has its own
call-owned context and shared meter for its complete proof and publication. Charge actual
work and reserve memory before work or allocation, including rational numerator and
denominator growth, temporary buffers, candidate retries, retained certificates and
concurrent workers. Checked arithmetic prevents meter overflow. Bound worker count and
peak live bytes as well as cumulative work; a sum of allocations is not peak memory.
Cancellation is polled inside long loops and arithmetic, before callbacks, after waits
and in the final locked publication. Exhaustion returns the established budget error;
cancellation returns `ctx.Err()`. Neither publishes a partial result or starts an
unmetered fallback after the shared budget is exhausted.

Choose concrete default and caller ceilings only after measuring the real producer and
independent adversarial-size cases. Record counts, peak aggregate memory and latency,
then specify and test exact limits before enabling the public route. The scratch run's
104.94 seconds and 1,423,564 KiB single-process RSS are observations, not ceilings or
an aggregate memory measurement. The prototype has no production meter.

Where a path also runs without counting, keep the uncounted path free of added
allocations and as close to zero added cost as possible. Per PR benchmark real
producers before and after in ns/op and allocs/op; do sizing only for counted calls.
Report measured remaining cost, including any cost required for correctness.

## Relation to parallel work

The following PR descriptions were inspected on 2026-12-05; their state can change.
Reuse a merged, reviewed result only after checking its actual contract.

| Work | Relationship |
|---|---|
| Sketch #339, bounded profile snapshots | Useful snapshot, lifetime and meter work, but its declared-loop refusal and bounded profile union do not provide this exact rational graph or source memberships. Sketch owns the necessary extension and any larger input limits. |
| Decad #3611, certified circle seam fillets | Separate curved-fillet and seam work; it does not authenticate this whole-line graph. The cited review found an actual closing-path gate problem and a post-fillet Section gap. Do not treat it as this route's proof. |
| Decad #3614, mesh facet print readings | Reads held facets; it is not a true-body volume or exact source certificate. Audit its new reader against the table before enabling this payload. |
| Decad #3615, outward triangle area allowances | May supply a corrected ingredient for swept-volume bounds after review and merge. It does not establish graph membership or Cut correctness. Measure correctness cost and uncounted-path overhead. |
| Atomic many-body fold | Independent publication/history defect. Reuse its reviewed atomic transaction if its contract covers this route; do not wait for or bypass the proof of its concurrency, cancellation and history behavior. Its last local handoff reported incomplete work and an OOM-killed test. |
| General mesh Boolean adjacency repair | Independent existing defect. A guard that rejects impossible adjacency is containment, not a repair or proof that the real cap Cut succeeds. The Cut needs a correct certified route. |

## Ordered increments and real producer gates

Each row is a separate small PR or a further split when review requires it. The
listed producer check uses the actual consumer model at the boundary delivered by
that PR; it does not require later unavailable components or replace focused tests.
Keep unfinished public dispatch disabled. Run the smallest real producer through the
real delivered consumer first. On failure stop expansion and report the blocker and
repair scope. Put full consumer models in their owning repository.

1. **Sketch: freeze and account.** Design and implement immutable, declared-loop
   source snapshots with shared bounded accounting and stale-input refusal, reusing
   #339 where its actual contract permits. Feed the actual five-Extrude line producer
   into the real snapshot consumer; check every directed source edge, revision and
   meter exhaustion. No hand-written graph fixture substitutes for that boundary.
2. **Sketch: exact graph.** Add rational subdivision, incidence, cells and source
   membership under the same snapshot and meter. Feed the real snapshot into the real
   graph consumer; independently check exact crossings, no unrecorded contacts, cell
   memberships and area sums. Exercise overlaps, holes and mutations in small tests.
3. **Decad: authenticate sources and levels.** Consume the actual source payloads and
   sealed graph, prove frame/loop identity, derive and order exact levels, and produce
   a private selected-interval record. Check the real five sources, six levels and
   each active set against an independent exact calculation; alter one source and
   require refusal. No public body is published yet.
4. **Decad: exact shell.** Turn the real interval record and shared graph into the
   exact interface/wall shell. Run the real producer through that consumer and check
   complete incidence, manifoldness, nonintersection and independently computed
   source-cell area times level height against tetrahedron volume. This is a private
   diagnostic until the held and reader gates land.
5. **Decad: held body and bounded readers.** Feed the real exact shell through the
   actual bounded embedding and solid builder. Check correspondence, independent
   exact volume enclosure, collision and exhaustion refusals, then VerifyAll,
   tessellation and faceted STEP under their specified claims. Audit all reader table
   entries, including refusal tests, before enabling public Union. Split reader families
   into independently reviewable PRs if needed, each consuming this real body.
6. **Decad: certified Cut and independent volume.** Feed the actual public Union and
   real cap stock through the real public Cut. Prove true-set and output bounds, audit
   adjacency and readers, and compare with the independent true curved-stock Cut
   enclosure. If the current mesh path cannot prove this, stop and design its repair
   separately. The cap is not accepted on a held-volume comparison.
7. **Consumer integration.** Build the real cap with only public APIs, inspect route
   and warning evidence, check both bounded readings and independent true-volume
   enclosure, run VerifyAll and faceted STEP, and test the stated reader refusals. Record
   stock and final error budgets and resource measurements. A route fallback must not
   masquerade as the exact-graph success.

The independent atomic-fold, seam, print-reading and triangle-area changes may land
in parallel. They are not substitutes for any of these gates. Each production PR also
needs small varied CAD cases, cancellation, allocation, mutation and boundary tests,
plus an independent review and the applicable private-test and CI checks.
