# Gap tolerance

Companion to `agent-docs/api-design.md` §2.1 and §6, `agent-docs/evaluator-design.md` §9 and
`agent-docs/faceted-vertex-bounds-design.md`. Owner of the document's gap tolerance: what it permits, what it
never permits, how every use is charged or, for the one uncharged use (§5.4), stated, and which operations read it.

## Router

| Question | Section |
|---|---|
| What does the option do? | §1 |
| What is the default and why? | §2 |
| What is the tolerance never allowed to do? | §3 |
| How is a use of it charged? | §4 |
| Which operations read it? | §5 |
| How does a Boolean use it on a coplanar contact? | §5.2 |
| How does `Stitch` use it? | §5.3 |
| How does a partial `Chamfer` use it at a concave corner? | §5.4 |
| Which refusals does it leave in place? | §6 |

This router is navigation, not authority.

## 1. The option

A `Document` carries one gap tolerance, a length in millimetres. `decad.New` takes it as a `DocumentOption`:

- `decad.WithGapTolerance(tol units.Value)` sets it to `tol`.
- `decad.ExactOnly()` sets it to zero. `WithGapTolerance` of a zero length is the same thing.
- With no option the tolerance is `gaptol.Default`, 0.01 mm (§2).
- Several gap options in one `New` call: the last one wins.

The tolerance is the **reach** of one repair, run only after the exact path has refused, and the budget of
one construction choice made up front, the partial chamfer's corner relief (§5.4):

- The shifted Boolean retry (§5.2): the second operand is moved or grown by up to the reach.
- The partial chamfer's corner relief (§5.4): a chamfer run on a prism or a faceted receiver that ends at a concave
  corner stops 0.004 mm short of it when the reach is at least that.

With reach zero none runs, and the refusal is the one the exact path gives.

`New` returns no error, so every operation that reads the tolerance reports an invalid option:

| Option value | Error |
|---|---|
| Not a length | `ErrUnitKind` |
| Not finite | `ErrNotFinite` |
| Negative | `ErrNegativeMagnitude` |
| A nil option | `ErrDegenerate` |

A refused call leaves the document unchanged, as every refusal does (`agent-docs/api-design.md` §6).

The tolerance rides on the `context.Context` an operation passes down (`internal/gaptol`). Evaluator code that no root
operation called reads zero, so it is exact-only.

## 2. The default

0.01 mm is one tenth of the smallest feature the unaided eye resolves at reading distance (about 0.1 mm), so a
move within it changes nothing a viewer can see. The renderer in `solidlens` uses the same stance: a facet narrower
than half a pixel at the model's distance draws no line. A caller that proves a part against a stricter standard
than the eye chooses `ExactOnly` or a smaller value.

## 3. What the tolerance never permits

- **It never widens a predicate.** Every embedding, contact and coincidence decision stays exact over the held
  binary64 values the evaluator ends with. The tolerance chooses where a held vertex, or a whole operand, sits, and
  the decision is then made exactly about that position: two facets count as meeting only where exact arithmetic
  says they meet.
- **It never admits an answer an upstream package called approximate.** A fragment `sketch` reports uncertified
  (`BoundaryEdge.TExact` false) is still rejected (`agent-docs/sketch-seam-design.md`). The tolerance moves decad's
  own held vertices, and only vertices that stand for exactly one exact point.
- **It never welds.** A position another held vertex occupies is skipped, as in the float-box stage. A vertex that
  stands for several exact points never moves.
- **It never moves a vertex beyond the reach.** Every candidate lies within the reach of the exact point, and the
  caller charges the distance the search actually left.

`agent-docs/api-design.md` §2.1 rejects a kernel's "tolerant topology" because it hides a geometry that does not
meet. This design keeps topology exact and states the displacement: the moved vertex is part of the result's bound
(§4), so `Verify` judges it like any other bound. The chamfer's corner relief (§5.4) is the one exception. It moves no
held vertex, so there is nothing to charge. It changes the solid the chamfer states, by the amount §5.4 gives.

## 4. How a use is charged

The repairs of §5.1 to §5.3 are charged as below. The corner relief of §5.4 is not charged: it is stated.

After the search, the distance from every exact point to the float that finally holds it is MEASURED, exactly. Every
consumer composes the maximum as the rounding bound (`StitchedMesh.Round`, the placement's `VertexBound`, the
similarity image's `VertexBound`). The three sites that run the search charge the final position and no estimate, so
a reach move needs no new term: its distance is larger than an ulp, and the same measured gap carries it into the
swept-volume and perturbed-area terms.

A result whose search used the second stage therefore reads `Approximate`, with a vertex `Bound` that covers the
moved vertices. The shifted Boolean retry charges its move by widening the bounds of the moved operand's copy that
the result's composition reads (§5.2). `Verify` compares those bounds with the caller's `WithTolerance`, so a
result the gap tolerance kept can still read `Suspect`.

## 5. Where the tolerance runs

The root reads the tolerance in `placePayload`, `booleanBodyWith`, `performUnionMany`, `ScaledAt` and
`Document.Verify`, and puts it on the context.

- `Verify` hands it to the read-only boolean that measures each pair's overlap, so a pair the exact predicates could
  not classify reads the overlap it has, with a bound that covers the shift, instead of
  `DiagUnsupportedPairContact`.
- `Chamfer` reads it through `brepmodify.Hooks.GapReach` for the partial chamfer's corner relief (§5.4).
- Every other operation, such as `Fillet`, `Shell` and `Loft`, reads no tolerance of its own.

These evaluator sites read it:

| Site | Operations that reach it |
|---|---|
| `booleaneval.Evaluate`'s shifted retry | `Union`, `Cut`, `Intersect`, the same inner booleans, and the pair readings of `Verify` |
| `orthoshell` source grid publication | Rectangular source-grid Cuts and Unions (orthogonal-design, Boolean §2–3) |

### 5.1 The search

A placement of a faceted mesh reads no tolerance: it rounds to nearest and leaves the fold check to `Verify`
(`agent-docs/evaluator-design.md` §9).

The orthogonal source grid also preserves the order of exact coordinates. If a held level exceeds the upper
float enclosing its source level, the grid checks its complete boundary displacement bound against the reach.
The result reports that bound with `EmbeddingReachApplied` when it uses any level outside the float enclosure.

### 5.2 The shifted Boolean retry

A mesh Boolean refuses four contacts the exact predicates cannot classify:

- **Coplanar overlap.** Two operand facets overlap in one plane, so no side of the other operand is proven for the
  shared region. The exact facets of two zero-bound faces are classified without a retry
  (`agent-docs/coplanar-contact-design.md`), and so are the faces of a flush pair (`agent-docs/flush-contact-design.md`)
  and of a separated cap pair (`agent-docs/coplanar-contact-design.md` §19), so this retry meets a coplanar overlap
  only on a face with a positive bound outside those pairs, or when the exact classification leaves an operand meeting
  itself along an edge or at a vertex. The refusal it returns is then the one the retry reads.
- **Graze.** An edge of one operand grazes along a facet of the other.
- **Point touch.** The operands touch at an isolated point.
- **Proximity.** Facets of a curved face of one operand come within the chord tolerance of the other operand's
  facets without provably crossing deeper than it (the proximity gate, `meshbool.RefuseUndecidableProximity`).

`meshbool.TouchContactError` carries the first 64 such contacts it met, and for a coplanar overlap the first contact
of every further face pair (`meshbool` `coplanarFacePairs`), so a finely held cap cannot hide the opposite one: a shift
chosen without it leaves a skin over that cap. Each contact is given as the first operand's outward unit normal
at the contact, whether it is Decisive, a Slack, and the second operand's facet it meets:

- A coplanar pair is Decisive when the second operand's facet faces the opposite way, which puts the operands on
  opposite sides of the plane (a face-on-face touch).
- A graze and a point touch are always Decisive.
- A gate contact is Decisive when the first operand's face is curved. Its Slack is the sum of the largest facet bound
  among the close facets of each face (never more than the faces' own bounds, which cover their worst facet). A
  moved operand's facet bounds carry its shift and the faces' own bounds do not, so the Slack never grows with the
  shift that has to clear it.
- A gate contact between two flat faces, where the first operand's face ends at the second operand's and the second
  operand's face runs through its plane on both sides, is read along the second face's outward normal
  (`meshbool` `endAcross`). A wall whose end is flush with a plate's side meets the plate's top this way, and a move
  along the top's own normal would slide the two past each other without opening the contact.
- Any other contact has Slack zero in the pair readings of `Verify`.

An operation meets only the first two: it leaves the proximity gate to `Verify`
(`agent-docs/evaluator-design.md` §9, "Who runs the pre-pass"), so no gate has read the contact's chord error. The
Slack of such a contact is the sum of its two facets' own slab distances (`meshbool` `leftSlack`), which is zero
between exact planes. The shift then clears the chord error of the facets it moves apart and no other facet's bound.
When no shift within the reach clears that Slack, `booleaneval.retryLeft` searches once more without it, and the check
that the result carries decides whether the shift was long enough. That check compares the source planes of the moved
operand, moved with it, so a shift far shorter than a face's chord bound still opens two flat faces
(`agent-docs/evaluator-design.md` §9, "Source planes a small gap apart"). The pair readings of `Verify` meet all four.

An operation that cannot construct a result this way (a rim whose bound passes the pair's diameter, a boundary that does
not close, a contact no shift opens) evaluates the pair once more with the gates on (`booleaneval.contactRetry`). The
proximity contacts then say where to move the second operand. Two flats that differ only by the rounding of a rotation
meet at an angle no rim bound survives, and only the gate names that contact. An operation that builds never runs it.
The gate of the second evaluation ends as soon as the contacts of the unmoved pair leave no move
(`booleaneval.moveSearch`): a piece of the second operand has a contact whose Slack passes the reach, or two Decisive
contacts whose normals lie too far apart for one direction to open both by `shiftSignMargin` and past their Slack within
the reach. Further contacts cannot bring a direction back. The gate reads every face pair where a chain-depth refusal
would start a trial of its own (`booleaneval.coarseTrial`), and so do the pair readings of `Verify`.
A Union is refused for its rim bound by the pair pass itself, before the corners of the rim are bounded
(`meshbool.BoolMesh.RimLimit`), unless a contact it holds could still refuse the pair and start a move.
When the second evaluation refuses too, the operation returns its first refusal. An operand that cannot be meshed at the
pair's chord is refused before any contact is read, so that refusal is returned without a second evaluation.
All attempts of one evaluation share the exact lift of the two operand meshes read last (`booleaneval.preparedMesh`).
Each attempt still sets its own bounds and gates.

A Union whose contacts are all flush curved walls with that Slack is first shrunk (`booleaneval.shrinkFlush`, item 6), by
steps no shorter than the shrink that moves every contact facet along its own normal past its Slack with the 5% margin
(`shrinkNeed`). A translation there would leave a sliver along a shared bore, which a later modify operation cannot
bevel.

A moved Union whose contacts carry Slack and whose largest vertex bound passes the gap tolerance is built once more by
another move, and the result with the smaller vertex bound is kept (`booleaneval.tightenUnion`). The angle at which the
moved operand crosses the first sets how far a rim's bound grows, and the shortest shift that clears the Slack does not
always cross steeply. Contacts that are all flush faces take the shrink of item 6, no shorter than `shrinkNeed`. Point
touches take the shortest shift without their Slack, because the operands cross at an angle there. Faces that rest on
each other get no second build: a shift shorter than their Slack leaves them too close for the proximity gate, so
`Verify` could no longer decide the result. A larger shrink can widen the volume bound while it tightens the vertices.
This compares proven bounds and runs no check. The Union does it because `Refine` and the measurements read the result
alone.

A moved Cut whose largest vertex bound passes the gap tolerance is built once more with each translation reversed
through every Decisive contact without Slack that it moved outward through (`booleaneval.tightenCut`). Where the target
turns away from a flat tool face along a curve, as a rounded corner that meets a slot wall does, the outward move
crosses the curve at almost no angle. The reversed result is kept only when its largest vertex bound is smaller and its
volume bound, area slack and count of bare source groups are no larger. A volume bound that passes the first by no more
than the float rounding that either bound charges (the stitched vertices' sweep and the published volume) counts as no
larger (`booleaneval.volumeNoWider`). A grown piece is never reversed. The second
Boolean runs for those Cuts alone. It is skipped where, after the reversed move, a contact plane still cuts a facet of
the target beside the worst vertex at an angle shallow enough to hold the rim coarser than the gap tolerance
(`booleaneval.stillGrazes`). That read compares held floats and only declines the build.

**Faces flush within rounding.** Two flat faces drawn on one plane whose axes are not the coordinate axes hold corners
that round apart, so the exact predicates read slivers between them instead of a coplanar overlap. A modeling
operation therefore looks for such a pair before it cuts (`meshbool.NearFlushContact`,
`booleaneval.refuseNearFlush`) and starts this retry with a coplanar contact for each. A pair of facets counts when:

- both belong to flat faces, and at least one is not exact (`meshbool.BoolMesh.Exact`): between two exact faces the
  tiny gap or crossing is the true one, and the exact predicates decide it;
- one facet's corners lie within `2^-44` of the largest coordinate from the other facet's plane, and the facets overlap
  by more than that across every edge of both, so faces that only share an edge do not count;
- the two do not lie in exactly one plane, which the exact predicates find themselves;
- no gap between the source planes of the two faces separates them (`meshbool.separatedSourcePlanes`,
  `agent-docs/evaluator-design.md` §9, "Source planes a small gap apart"). `Verify` decides such faces where they
  stand, so nothing moves. A gap read from a face whose true position is unknown (`topo.TruePlane.Unproven`, such as
  a wall a seated `Union` passed by rounding) separates nothing.

The contact has Slack zero whatever bound the faces carry, and the retry tries moves and growths of one smallest step
only (`booleaneval.pastSmallestStep`): it never takes a longer one. The check the result carries then compares the
source planes. Only the source-plane test above is exact: the rest reads held corners in float64, and an answer only
starts the retry.

The move must not undo a real overlap, however thin, such as a tool that is flush with a wall and sinks 1e-7 mm into the
top. The way two meshes cross changes under a motion only where a corner reaches a facet or an edge reaches an edge. So
the search moves nothing when a corner and a facet, or two edges, start farther apart than rounding and within the step
(`meshbool.MoveKeepsCrossings`), nor when the step itself is not well above rounding. Crossings that start within
rounding, such as those along the flush faces, are the ones the move decides.

**A diagonal of a flat face.** The check above reads facets, so it also counts the edges the mesh cuts a flat face
into triangles with. Where the strict build leaves a corner no proof bounds, and that check declined the move, the
Boolean is built once more with a check that passes over every edge whose two facets lie in exactly one plane and face
the same way (`meshbool.MoveKeepsCrossingsByFaces`). Such an edge is not an edge of the surface. The two meshes'
surfaces are unions of flat regions, so the way they cross changes under a motion only where a corner reaches a facet or
an edge of a region's boundary reaches one: an edge that moves through a region's interior either ends in it, which the
corner test reads, or leaves it across its boundary, which the edge test reads. The build is kept only when every corner
in it is proven, and otherwise the strict result stands. It is a result of the retry, so what it states is the list under
"What a result of the retry states": no corner loses its place and no bound is read from the unmoved Boolean. A proven
result is never replaced, and only a body that would be left undecided pays for the second build.

When the retry gives no body, the Boolean runs once more without the search, so the search refuses nothing and calls
nothing empty. It does not run for an Intersect, under `ExactOnly`, for a separated cap pair, for a cap or cone
certificate, or in the pair readings of `Verify`.

`Verify` still leaves a Cut undecided when the tool is flush with two walls of the target that meet at an edge and one
of them carries a curved cut (§6).

`booleaneval.Evaluate` reads the error and runs the Boolean again with the second operand moved:

1. Directions come from the contacts (`shiftDirections`). Every contact must open: the shift's component along each
   contact's normal is at least 0.02 in magnitude. A Decisive contact also fixes the sense. A Union moves the second
   operand inward along the first operand's normal, so bodies that touch join into one, along a face, an edge or at a
   corner. A Cut and an Intersect move it outward, so a touching Cut leaves its target whole and a touching Intersect
   is empty.

   With no Decisive contact, each contact is a flush wall or a gate contact on a flat face, and a gate contact
   cannot tell a body resting on the face from one flush beneath it. A Cut and an Intersect still need every such
   contact to open outward, so a tool flush with its target's wall pokes through it and leaves no skin, and a tool
   resting on it stays apart. A Union needs only that they open (`weightedBase`). Each contact that is not wanted
   pulls in the sense the pull so far leans along its normal. A contact the pull does not lean along takes the tie
   sense: inward when the Union has no Decisive contact, outward otherwise. The lean is the float dot product of the
   pull and the normal, so only an exactly zero product is a tie, and a nearly orthogonal normal follows the sign
   rounding gives it.

   With no Decisive contact nothing else brings the operands into overlap, so a body resting on a flat face sinks
   into it and joins into one solid, and a body flush beneath it sinks inside, where an outward pull would leave the
   resting body as a second lump above the face. A Decisive contact already moves the operands into overlap, so the
   contacts beside it, such as the flush top and bottom caps of two ribs whose curved and flat walls touch, only
   open, and they open outward on a tie. An inward tie there gains no connection, and on the ribs of
   `TestR051bb18699cd47a5` it leaves a mesh bound that the next Union of the chain refuses at the
   chain-depth gate (`RefuseCoarseHeldContact`). A pair of contacts that no direction opens in the needed sense, such as a tool flush with both walls of a slot, is opened by growth (item 5).

   The rule follows from the tolerant reading `A∘(B+s)` with `s·n` the shift along a contact's outward normal `n`.
   `A∘(B+s)` is the solid the result states, never `A∘B` (see "What a result of the retry states" below).

   | Operation | `s·n < 0` | `s·n > 0` |
   |---|---|---|
   | Union | Overlaps a resting B by `\|s·n\|`; leaves a flush B inside A. | Leaves a gap under a resting B and a sliver of a flush B outside A. |
   | Cut | Notches A under a resting tool; leaves a skin over a flush pocket. | Leaves A whole under a resting tool; opens a flush tool's pocket. |
   | Intersect | Leaves a sliver solid for a resting B. | Empty for a resting B; B less a sliver for a flush B. |

   A Union that also holds a Decisive contact overlaps B there whichever way another contact opens, so that
   contact's sense decides only which side of its face a sliver or gap of the shift's length lies. So Union with no
   Decisive contact pulls inward, and Cut and Intersect push outward: every contact is wanted for them when none is
   Decisive, and a tie beside a Decisive contact opens outward.
2. Each direction is the contacts' unit direction, each contact pulling in proportion to its Slack, plus a generic
   part of weight 0.2 that is parallel to no coordinate plane, so a shift also opens the walls that two bodies
   sharing a footprint leave coplanar.
3. Steps of 1/4096, 1/512, 1/64, 1/16, 1/4 and 1 of the reach are tried in order, three directions each. A step's
   length is the larger of that fraction of the reach and the least shift that clears every contact's Slack (the
   Slack over the component along its normal, with a margin of 5%). A length above the reach is skipped. Each
   component of the shift `s` is then truncated toward zero onto the grid `2^(⌊log₂|s|⌋−24)` (`snapShift`): the
   shift never lengthens, and its length changes by under `2^-23` of itself, inside the 5% margin.

   Every component of `s` is a multiple of the grid, so for a tag coordinate `o ≠ 0` the sum `o + s` is a multiple of
   `q`, the smaller of the grid and the lowest set bit of `o`, and it is a float, so `o` moves exactly, whenever
   `|o + s| ≤ 2^53·q`. Two cases follow. A coordinate whose last-place unit is no larger than the grid moves exactly
   unless `|o + s|` exceeds the power of two just above `|o|`. A coordinate that is a multiple of the grid moves
   exactly while `|o + s| ≤ 2^53·grid`, which is at least `2^28·|s|`. A tag whose coordinates all move exactly
   carries no rounding (the tag paragraph below).

   The first outcome that is not a contact refusal is the result, whether it is a body or another error, such as an
   empty Intersect. When a shifted attempt meets a contact the unmoved pair did not reach, the contacts are merged
   and the search starts again, up to four times. When every attempt refuses, the original refusal is returned.
4. Each connected piece of the second operand (the teeth of a gear tool, for one) is moved on its own, along the
   directions and by the length its own contacts ask for, and a piece no contact names stays where it is. Each
   piece's displacement is charged to its own vertices and faces, the mesh bound takes the largest, and the swept
   volume sums the pieces, so a piece is never charged for another's move.
5. When every translation has refused, and the exact predicates alone refused the pair with coplanar facet overlaps
   (`meshbool.TouchCoplanar`, every contact with zero Slack), each piece is grown about the mean of its vertices
   (`growShifted`, `pieceShift.Grow`): its farthest vertex moves by the step times the reach, outward for a Union and a
   Cut, inward for an Intersect, and every face moves by its distance from the centre. A tool flush with both walls of
   a slot, whose two faces need to move opposite ways, then pokes through both; a Union overlaps what only touched,
   and an Intersect leaves a gap where it only touched. The growth is charged as any displacement is, its length
   being the farthest vertex's. An edge graze or a point touch is not grown across, because the sign of the growth
   would decide a tangency that stays refused. A tool that only touches a Cut target, grown, notches the target by
   the growth, which the bound covers.
   A Cut whose contacts carry Slack (an operation's, read by no gate) takes `growOffWalls` first. A round tool through
   a plate is flush with both caps and can also touch a side wall, a hole wall or a curved wall at one point, and
   growth alone would pierce that wall. Each piece is grown by at least `shrinkNeed`, so its flush faces pass their
   Slack, and moved off every wall it touches (`touchedWalls`), past the wall's chord error, the 5% margin and the
   growth. Only walls square to every flush face of the piece count, so the move leaves the flush faces' opening
   alone. The tool then opens both caps and leaves the touched wall whole, with a skin of the move's length at the
   touch. The growth and the move are both charged. The search reads the held meshes in float64 and only chooses
   the direction: a tangent circle's held vertices can miss the wall by their rounding, which gives the exact
   predicates no contact to report. When no wall is touched, two walls ask for opposite moves, or the growth and the
   move together exceed the reach, the plain growth above runs.
   A growth of a Cut's tool, with or without a move, is declined when it would take stock that should stay
   (`growthGuard`): a leg under the plate the tool ends flush with, a wall the tool only touches, or a second wall
   closer than the move. The test is that no facet of the grown and moved piece meets, or comes within the two faces'
   chord error of, a target facet that the same piece shrunk by the growth does not meet. Facets on the piece's own
   flush faces do not count. Nor may a facet clear of that boundary lie inside the grown piece and outside the
   shrunk one, such as a detached island under the plate. When every growth is declined, the search runs without the
   guard on the first 64 contacts alone (`TouchContactError.FirstContacts`). When those name one cap only, the tool
   moves out through that cap and leaves a skin over the other.
6. A Union whose contacts are all flush faces (none Decisive, none with Slack, the exact predicates' coplanar
   refusal) is tried first by shrinking the second operand about its centre (`growShifted` with `shrink`), steps from
   the least up. The second operand then lies strictly inside the first, so the union is the first operand's own
   faces and leaves no sliver for the next Boolean of a chain to meet, where a translation protrudes by the shift at
   one end. A held curved operand needs the shrink to pass its own chord bound, so the steps climb to it. When no
   shrink stands, the translations of items 1 to 4 run as before. The first step of a chain (`Union` of a mesh
   plate, a round pin and its `PatternCopies`) then keeps the plate's six faces and volume.
   A shrunk face keeps no tag (below). When the shrunk result holds a facet of a face whose surface it does not
   publish, the translations run too. Their result answers instead only when it publishes the surface of every moved
   face it holds and holds no facet of a source face the shrunk result does not; otherwise the shrunk result
   stands.
7. A mesh Boolean whose own stitched result rounds into a fold is not retried. `Verify` reports the fold
   (evaluator-design §9).
8. In an Intersect, a contact the proximity gate refuses between a curved face of the first operand and a flat face of
   the second is read along the flat face's inward normal (`meshbool.flatAcross`), not the curved face's normals at
   its near facets. A bore wall whose rim meets a bolt's bearing face has near facets whose normals fan round the
   whole rim, so no one translation opens them all and item 1 finds no direction; the bearing face states the one direction the
   contact opens in, moving the second operand off the first. With the operands the other way round the contact
   already read the bearing face's normal, so the reading no longer depends on which operand comes first. A Union
   keeps the curved face's normals: its resting and tangent contacts close along them.
9. An Intersect the retry still refuses is tried again with the operands swapped (`swappedEmpty`), moving the first
   operand: a second operand whose held mesh would fold under any move (`meshbool.HasHeldFold`, a sliver its rounding
   flips) declines every shift of a pair that `Verify` reads, though the opposite move of the first operand is the same relative move. Intersect is
   commutative, so the swapped pair's empty result, charged as item 3's is, is this pair's within the same reach. Only
   an empty result is taken: any other swapped outcome is dropped and the first refusal returned, so no result body
   ever comes from the swap with the operand roles reversed. A pair with a cap or cone certificate is not swapped,
   because the certificates name each operand's role.

A separated cap pair (`agent-docs/coplanar-contact-design.md` §19) is decided on the unshifted attempt and reaches this
retry only when that attempt refuses for another reason, such as a stitch fold. Its certificate states that each
operand lies in one closed half-space of the caps' plane, which a move into overlap breaks, so no retried attempt reads
it: cap sides are attached to the unshifted live attempt alone, and every retried attempt runs the full gate and the
coplanar admission of the moved operand (coplanar-contact §19.7).

The moved operand is the solid the Boolean decides about, so the proximity gate and the exact predicates read it
(`boolshift` `decisionMesh`). Its true solid is the exact move of the true operand, each piece translated by `s` and,
when grown, scaled about its float centre by its float factor `k`. A held vertex is the rounded image of that move,
so the decision copy keeps `m`'s bounds and adds, per vertex, an upper bound on the distance of the stored image
`fl(v + s)` (or the grown image) from the exact `v + s`, computed from the exact rounding error of each coordinate
(`boolshift.MoveRounding`). A face bound takes the largest addition among its corners, and the mesh bound the largest
overall. A grown piece's bounds also stretch by `1 + |k|`. A held vertex need not be a multiple of the grid, so only
the first case of item 3 makes its sum exact: the addition is zero for a coordinate whose last-place unit is no
larger than the grid (below about `2^28·|s|`) unless the sum passes the power of two above it, and a larger
coordinate generally rounds.

The chain-depth gate (`RefuseCoarseHeldContact`) admits a mesh bound coarser than the chord tolerance by the shift
the retry applied (the charged copy's mesh bound less the unmoved operand's), because the result's bounds already
carry it. The composition of the result's bounds reads a copy that is wider by the shift
(`boolshift.ShiftOperandMesh`). A Union rebuilt from the sources of earlier shifted Unions adds their displacement to
the same copy and to the warning (`agent-docs/prism-boolean-design.md` Part R, "Shifted-Union rebuild"):

- The vertex and face bounds of a moved piece grow by its displacement, and the mesh bound by the largest.
- The symmetric-difference volume grows by what each move sweeps over its piece's boundary.
- The area allowance grows by the rounding of the new coordinates.

A shift that translates the whole second operand keeps its planar record (tessellation §2, `boolshift` `carryPlanar`):
the chords move with it, and every bound of the record grows by the largest coordinate rounding on the copy the gate
reads and by the largest displacement on the copy the composition reads. A growth, a shift of some pieces only, a
bounded replay and the charged copy of a rebuilt Union carry none.

The ordinary trim amplification then charges the shift at every crossing. Any pair that uses a spiral-join
certificate is declined. An operation does not scan the moved mesh for a fold
(`boolshift.ShiftOperandMeshUnscanned`): its result's held check moves the operand again with the scan, and `Verify`
reports a fold as validity undecided. The pair readings of `Verify` and the bounded replay decline a moved mesh that
folds.

The scan costs as much as the contact gate, and the gate refuses most attempts. A live retry therefore scans only
after the gate has passed (`booleaneval.foldLast`), and before it reports any refusal but a contact. A contact
refusal carries the scan with it. The search runs that scan before it takes a new contact from the refusal
(`settleFold`), because a folded mesh's contacts name nothing to open. Otherwise the search moves on whether the
mesh folds or not, so leaving the scan out changes no outcome. The order belongs to that one attempt: a gate the
attempt leaves to `Verify` scans first, so its refusal still names the fold.

A growth attempt of a pair reading stops the contact gate at its first contact (`meshbool.WithFirstContactOnly`),
because the search tries the next growth whatever the contacts are. The gate still reads every face pair when a facet
of either operand is bounded coarser than the chain-depth gate allows, since a later pair could then end the search
with that refusal.

The moved operand's retained tags (`agent-docs/faceted-source-retention-design.md` §3.1) follow the move
(`MovedGroup`, `internal/boolshift/moved_tag.go`). A face of a piece translated by `s` lies on its tag translated
by `s`, never on the unmoved tag, which misses the true face by `|s·n|` for a plane, `|s − (s·â)â|` for a cylinder
and `|s|` for a sphere. The group carries the translated tag `T+s` (`surfaceplace.TransformSurface`), charged as a
placement by the translation (`facetedrecord.PlacedTagDeparture`, retention §3.4). Every position parameter of `T+s`
is compared with the exact rational sum `o + s`: where the float equals it, the charge is zero and the tag reads as
exact (retained-edge-blend §2), and otherwise the charge is the measured rounding of the moved origin, which the
placement path already charges soundly, and the tag states that departure. No residual against the held mesh admits
the tag. The plane's `CapRecord` is dropped, because it records the unmoved plane. The group keeps no tag for a face
of a grown piece, a face whose facets lie in several pieces, a tag that is not retained, a denoted patch and a `Cone`.
A face of a piece no shift names keeps its tag unchanged.

What a result of the retry states, and what it does not:

- Its true solid is `A∘(B+s)`, the Boolean with the second operand moved by the exact shift. Its retained tags,
  its edge curves and every operation built on it describe that solid.
- Its volume reads `Approximate`, and the bound covers the distance to the volume of the unmoved Boolean. The
  charge widens each moved piece's bounds by its whole displacement, so the bound covers `A∘(B+s)` as well.
- Its vertices lie within their bounds of the features of the unmoved Boolean that the move leaves in place.
- A later blend or Boolean states its bounds against `A∘(B+s)`. They need not cover the distance to the unmoved
  `A∘B`, from which the moved faces lie up to `|s|`, at most the reach.
- The Boolean it computes is the tolerant kernel's reading of a coincident contact, not the exact reading. A feature
  whose existence depends on a gap below the tolerance can be present or absent. A tool that stops one ulp short of a
  wall opens a through hole, because a flush Cut pokes through, and the wall's face area reads the pierced wall. A
  caller that needs the literal reading uses `ExactOnly` or a smaller tolerance.

### 5.3 Stitch

`Stitch` reads the tolerance in `stitchrecord.BuildTolerantPlan`. The exact plan (`agent-docs/surface-design.md`
Table J) is built first. With a positive reach, `mergeNear` then clusters the vertices of planar, straight-edged faces:

- A vertex takes part when its held bound is zero and every edge it meets is a `Line3` on a `Plane` face with no
  normal bound. A vertex on a curved edge or face, or with a bound, stays alone.
- Vertices are taken in walk order, and each joins the first earlier representative within reach, so a class holds
  no chain: the farthest member is within reach of the first.
- The class holds the first member's position. Its bound is the farthest member's distance, taken as a proven upper
  bound, and it is replayed by every placement.
- The merge is made only if no edge collapses and no face loop repeats a vertex the exact table did not repeat.
  Otherwise the stitch runs on the exact table.

The bounds that follow from a bounded class are the ones the shared-denotation weld already charges
(`agent-docs/surface-design.md` Table J amendment J4′): every vertex bound, the volume and centroid through
`massDelta`, and the box. A moved edge's length bound grows by the distances at its two ends. A moved face's area
bound grows by `d·P + n·d²` for its perimeter `P` and `n` vertices. `Verify`'s reference diameter is the largest
distance between held corners less twice the widest corner bound (`stitchrecord.Payload.CornerBound`), rounded down. It
is a lower bound on the true body's diameter. It is unavailable where that difference is not above zero or a value is
not finite, and no relative tolerance is judged against it then. The corner bound takes the widest class bound times one
plus the orthonormality defect of the placement's held basis, and adds the placement's rounding. The volume is never
`Exact`. A face that no merge touched keeps its own bounds. A stitch with no vertex within reach of another, and an
`ExactOnly` stitch, are the exact stitch.

### 5.4 Chamfer corner relief

A partial cap-loop chamfer (`agent-docs/modify-design.md` Part R §8.3) ends a run at a concave corner by stopping the
bevel on the next wall's plane. Its cutter, clipped there, lies flush with the next wall along the corner's vertical
edge, and the Cut refuses that touch and takes §5.2's shift. On a faceted receiver whose next wall carries a facet
bound, beside a turn of 5.6 degrees, the shifted retry is refused as well. On a prism or a faceted receiver whose
document tolerance is at least 0.004 mm, the clip instead also removes a polygon inscribed in the circle of radius
0.004 mm about the corner (`partialCornerRelief`), so the cutter clears the next wall and the Cut needs no shift.

What a relieved result states, and what it does not:

- Its true solid is the relieved chamfer. Its bounds, retained tags, edge curves and every operation built on it
  describe that solid. Unlike the shifted Boolean of §5.2, whose bounds still cover the unmoved Boolean, no charge is
  added for the relief, so the bounds do not cover the chamfer without it. The precedent is the free-form rim chamfer
  (`agent-docs/modify-design.md` Part R §8.5), exact for what it is and departing from the ideal bevel by a stated
  amount.
- It differs from the chamfer without the relief only within 0.004 mm of each concave corner's vertical edge: it
  keeps material there, at most `0.004^2 turn dc / 2` mm3 per corner (`turn` in radians, `dc` the setback), 6.3e-6
  mm3 at a right angle and 0.5 mm, for a line run or an arc that curves toward the material; an arc of radius `R` that
  curves away from it keeps up to `0.004^3 dc / (6 R)` more. The edge where the run's wall meets the next wall runs up
  to the cap instead of stopping at the bevel, and the relief adds faces and edges about `dc` tall and at most
  0.004 mm wide. Face areas move with it: the run's wall gains up to `0.004 dc`, the cap up to `0.004^2 turn / 2`,
  and the bevel loses about as much.
- The relief is a construction choice within the reach, not a move of a decided geometry: no predicate is widened and
  nothing is welded (§3).

A document whose tolerance is under 0.004 mm, an `ExactOnly` one included, takes no relief, and its Cut takes §5.2's
shift where the tolerance allows it.

## 6. What stays refused

The tolerance repairs a Boolean whose stitched result folds and a shift of the second operand clears (§5.2).
Everything else keeps its refusal:

- `Stitch` of a curved edge, of a vertex that carries a bound, and of any pair under `ExactOnly`: the edges stay free
  (§5.3).
- Branching intersection curves, and a facet or subdivision region that touches the other operand's boundary. They
  carry no contact normal.
- A curved near contact no shift within the reach clears. The gate asks whether chorded surfaces touch, and it is
  decided only when the shift exceeds the contact's Slack, which is the chord error of the facets that meet there.
- A coplanar overlap, graze or point touch whose contacts no shift opens in the sense the operation needs (§5.2), and
  one on a pair that uses a spiral-join certificate.
- An uncertified `sketch` fragment (§3).

A Cut whose tool is flush with two walls of the target that meet at an edge, one of which carries a curved cut, builds
with the smallest step, and `Verify` leaves its validity undecided. After the move the tool's side at the second wall
lies about 2e-6 mm past the end of the first. That side stands square to the first wall, so no source plane separates
the two, and the gate charges the first wall the chord error of its curved cut, which is far larger. This holds for a
target on the coordinate axes and for a turned one.

Each is a separate decision. Extending the tolerance to one of them changes this document and the document that
owns that refusal in the same change.

## 7. Tests

| Test | What it shows |
|---|---|
| `meshbool.TestR49008c58773e5cee` | The fixture the float box refuses is cleared at the nearest step, within the reach, with no fold left. |
| `meshbool.TestR84fd0c19e238a85c` | A mesh the float box clears moves identically with a reach set. |
| `meshbool.TestR421139ecd3672ed8` | A welded vertex stays and the fold is still refused. |
| `meshbool.TestR37ba7eef615148ed` | A tip vertex whose one facet has a coplanar partner touching other corners, poking 2^-20 into a coplanar facet, takes the in-plane move back; a lone facet takes the normal move, which is tried first. Red leg: drop step 3a and the flat case takes the normal move. `TestR49008c58773e5cee` keeps its normal move, since no in-plane move clears its coplanar overlap. |
| `meshbool.TestRff4d8e3f8a447d6b` | Which directions step 3a keeps: none limited at a lone facet, the in-plane ones for one plane, the crossing line for two planes and for three planes through one line, none for three independent planes, and no limit from a region of facets too thin for a float unit normal, alone or beside a plane. |
| `meshbool.TestRcf5ffa0e6c22b48c` | 56 held facets of a real bore cut in the gallery's seven-segment cradle plate, cropped around the vertex where the bore, a passage wall and the top face meet: with no reach the fold is refused, and with the cut's reach the vertex moves along the face and the wall and keeps z = 124 exactly. Red leg: drop step 3a and the vertex drops below the face. |
| `meshbool.TestR607c661445e18d67` | A tip 2^-15 deep in a coplanar facet, which backing off along the region clears only at the 1/16 step and the region normal clears at 1/64, takes the 1/64 normal move and charges less than the 1/16 move. Red leg: run the in-region ladder to its end first and the vertex takes the 1/16 in-region move. |
| `apitest.TestRb2aa08f2aa15dce3` | The option set, its last-wins rule and each invalid value's error. |
| `meshbool.TestR9b345251ef6100c7` | Which facet pairs count as flush within rounding: a gap of a few last places does; a wider gap, a shared edge, a tilt, an exactly coplanar pair, two exact facets, source planes a gap apart and a curved face do not. A contact has zero Slack and is Decisive when the faces look at each other. |
| `meshbool.TestR480fa9ac204e8b8e` | A corner or an edge that starts within the move of the other mesh stops it; one within rounding or past the move does not; a move no longer than rounding is never made. |
| `booleaneval.TestR0fea6ac04366da29` | The search is off for an Intersect, under `ExactOnly` and outside a modeling operation, and a retry that fails or comes out empty after it runs the Boolean again without it. |
| `booleaneval.TestR16941acc6aafe0a3` | A move, a growth, or both together, longer than one smallest step is past it. |
| `apitest.TestRd9329f4e7b204a0a` | A tool flush with a turned wall that sinks 1e-7 mm into the top: Intersect in both orders reads the overlap's volume, and Cut and Union keep it, with no move. Red leg: drop `MoveKeepsCrossings` and Cut and Union move; search an Intersect too and it reads empty. |
| `apitest.TestR49aa28cf95a9984b` | Over tolerances from 1e-2 to 1e-13 mm the move is at most 1/4096 of the tolerance plus rounding, and none where that step is lost in rounding. |
| `apitest.TestR2c972897890d2022`, `apitest.TestRbcd1a5b636fd86d0` | A block with a round cut in one wall, turned about two axes, and a tool flush with that wall: the volume bound covers the hand volume, the move is at most the smallest step, and `Verify` reads the body valid. Red leg: drop the search and the bodies read undecided or do not build. |
| `apitest.TestR5b7684be23bb0799` | The Cut of §6 at two walls builds, its volume bound covers the hand volume, and its move is at most the smallest step. |
| `apitest.TestRf837571f6fa60174` | Three panels on a slanted frame, refused under `ExactOnly` because their walls cross at a tiny angle, join with the smallest step, and the volume bound covers the hand volume. |
| `booleaneval.TestRef5ef53486d2d7e7` | The least shift that clears a contact's Slack, along a normal and along a slanted direction. |
| `booleaneval.TestRa880c28304c9ae88` | Two separate pieces: only the moved piece moves and is charged. |
| `booleaneval.TestRc054806648111591` | A tetrahedron at `2^30` mm moved by a snapped shift whose sums round: each decision vertex bound, its face bound and the mesh bound cover the exact distance of the stored vertex from `v + s`; a tetrahedron at 50 mm moves exactly and keeps zero bounds; a grown piece's bounds stretch by `1 + k`. Red legs: drop the addition, the face widening, the mesh-bound widening or the stretch. |
| `booleaneval.TestR1554d8f28cde91a3` | The rounding bound of a translated and of a grown vertex covers the exact distance from its exact image, an exact sum adds nothing, and a non-finite image answers `+Inf`. Red leg: a grown vertex answers 0. |
| `booleaneval.TestRa102c20047634fdf` | A snapped shift never lengthens, keeps each component's sign, changes by under `2^-23` of its length, and moves whole and dyadic coordinates such as 50 exactly. |
| `booleaneval.TestR15cbc1bf8d281775` | A translated piece's Cylinder and Plane tags move by the exact shift with a zero bound and the plane's `CapRecord` dropped; an unmoved piece keeps its tag; a grown piece, a face spanning pieces, a face with no facet, a denoted patch, an unretained tag and a Cone keep none. |
| `booleaneval.TestRcb5f1dc142999861` | A face whose facets lie in two pieces is marked as spanning them. |
| `facetedrecord.TestRe7fb73d0be2d0c51` | An exact translation of a Plane, Cylinder, Sphere or Torus tag states zero departure, and an inexact one of a Cylinder at x = 0.1 states a positive one. |
| `meshbool.TestR8c2e92af1d2c36b4` | A pair the faces' bounds cannot decide is decided by its close facets' own bounds, and a refusal names its contacts with their Slack. |
| `booleaneval.TestRa63407d2634c96ef` | Which sense each operation wants for each kind of contact, a Union's inward pull on contacts that are not Decisive when none is, the outward tie beside a Decisive contact, and when no direction exists. |
| `apitest.TestRa296b3779ee2f7a8` | A box rounded by two turns about the body diagonal keeps the retry and its `ExactOnly` refusal; exact boxes are classified without it. |
| `apitest.TestRf27e978b6973693b` | Union, Cut and Intersect of rounded boxes that touch or sit flush: the result, the bound that covers the true volume, a tighter bound from a smaller tolerance, and the refusals `ExactOnly` and a slot keep. |
| `apitest.TestRb4cc7f76b1b894e5` | A shared corner, a knife edge inside a wider wedge and two crossing edges: Union, Cut and Intersect, the volume bound, and the `ExactOnly` refusal. |
| `apitest.TestR71a87bcf839d1488` | A `Transform`ed boss on a plate that carries a short boss unions into one lump whose volume bound covers `60000 + 432π`, its top below z = 18; `Verify` reads `Sound`. |
| `apitest.TestR147de629757e8a63` | A second boss on a plate and boss joins through the retry: the moved wall is a radius-6 `Cylinder` about the axis moved by `s`, the top a `Plane` at `18 + s.z`, root and rim `Circle3` edges. |
| `apitest.TestR5adc0bb5b0796e4b` | A radius-1 `Fillet` of every root and rim of the same bodies builds one `Torus` per edge, its volume bound covers the hand volume `60000 + n·(288π + 4π·A·d)` and the moved solid's, smaller by `36π·|s.z|`, and `Verify` reads `Sound`. |
| `apitest.TestR135a16032db49ef4` | A tangent cylinder on a plate stays refused under `ExactOnly`. |
| `apitest.TestR807e0a8755e46069` | `Verify` reads a rounded flush pair's overlap with a covering bound, leaves it staged under `ExactOnly`, and reports an invalid tolerance. |
| `examples.Example_xa79d527ba044df64` | The documented use. |
| `TestR3a20ce5cac594a86` | A concave chamfer end under a 0.01 mm tolerance takes the relief and no shift, and its volume is the chamfer's without the relief plus at most the stated amount; under 0.003 mm it takes the shift. |
| `TestR25e19f124206bd44` | A tongue's run between two concave ends turned 5.625 degrees, on a prism and on a mesh Boolean result whose faces carry a bound, takes the relief and no shift, and its volume is the chamfer's without the relief plus at most the stated amount. |
| `TestR9f80c0d990155535` | An arc run into a 10 degree concave end takes no shift, and its box bound stays under 0.01 mm. |
| `brepmodify.TestR0a29d7560238604a` | The relieved end clip is a simple, closed ring for turns from 1e-7 to 90 degrees in both senses and clip radii under and over the relief. |
| `brepmodify.TestR55b94074cc36ced6` | Beside a line the end clip keeps within the cutter's reach of the line: its ring holds that edge as a straight side, and a tongue's top and other side inside its sector stay out of it. |
| `brepmodify.TestR42fd679c562e2b39` | A smooth stretch that bends deeper into the sector within the taper's length widens the clip to hold its band. |
| `brepmodify.TestRdd669852c09f411f` | `inClip` claims a point outside the sector only within the relief polygon's inradius, and none without a relief. |
