# Evaluator Design (v1)

How the v1 evaluator turns validated feature inputs into a `Body` — the
topology it builds, the measurements it computes and the bounds it proves, how
selectors resolve against it, how the tessellation-backed boolean works, and
how `Verify`'s checks are implemented. Companion to `agent-docs/api-design.md` (the
core contract this evaluator implements — references of the form "core §N"),
`agent-docs/sketch-seam-design.md` (the profile records it consumes),
`agent-docs/verification-design.md` (how its answers are judged). Nothing here
changes those contracts. `agent-docs/tessellation-design.md` owns the tessellation
contract and the private operand proofs the boolean consumes. The
payload-specific proofs and implementation order live in
`agent-docs/payload-verification-design.md`. `agent-docs/interference-design.md` owns the
read-only use of this evaluator's intersection volume inside `Verify`. Where
this document stages a capability, the staging is explicit and rejected loudly,
never silently approximated.

## 1. One-way feature evaluation

**The evaluator consumes structural profile records, never live sketch geometry.**
A feature call gates its live inputs (core §7), converts the profile and plane
to internal `momentinput.Profile` and `sectionrecord.PlaneRecord` values, and
evaluates from those values. The live `*sketch.Profile` is never read after
conversion.

The one thing the evaluator reads from the live profile, at feature-call time
only, is a **falsifier input**: `Profile.Area` (sketch's own area answer) is
compared against the area the evaluator computes from the records (§4). A
large mismatch rejects the call — the record and the profile disagree, which
is a bug somewhere — and a small one proves nothing and admits nothing, the
same one-sided shape as the seam's range falsifier.

## 2. What v1 is, and is not

Per core §2: **v1 uses analytic construction for features, and tessellation for
every boolean outside the analytic reduction's admitted class.** Feature bodies
carry analytic faces, as does a `Union`/`Cut`/`Intersect` result that reduction admits (§9).
Every measurement carries its own proof: exactly representable results are
`Exact`; float/transcendental closed forms and tessellated results are
`Approximate` with proven bounds.

`Exactness` on a boolean's measurement is decided by that measurement's own
proven bound, never by the fact that a boolean produced it (core §5.3: a zero
bound IS the claim that the value is exactly representable). A nonzero bound
reads `Approximate` and a **zero** bound reads `Exact`, on either path. Which
measurements can reach zero depends on the path that built the result.

**On the ordinary mesh path (§9), only VOLUME can reach it:** an all-planar pair
whose contact points round exactly is integrated in exact rational arithmetic
over the held mesh, with a genuinely zero volume bound. Other ordinary mesh
measurements, including its centroid, have nonzero bounds because their float
integrals charge rounding (§9, `internal/proofbound/bounds.go`). A contained
mesh Cut may also publish an Exact centroid when its strict-containment
certificate permits a source-derived first-moment calculation whose own bound
is zero. That centroid is Exact only from its own zero bound; the mesh proof
still supplies closure, topology and the ordinary fallback.

**On the analytic reduction (§9), the result is a swept payload and reads by §4
like any other one**, so a volume, an area, a centroid and a `Box` can all reach
a zero bound. `agent-docs/prism-boolean-design.md` §7 owns when each of them does; this
document does not restate its rule.

**Staging is explicit.** An intent this evaluator cannot build (§11) is
**rejected at the call** with the sentinel `ErrUnsupported` (core §12), never
built approximately or silently narrowed.

## 3. The topology model

Concrete structs with unexported fields; the accessors of core §6/§6.1 are the
whole public surface. Identity is the pointer, scoped to one body — never an
index (core §3 invariant #3).

Each topology type keeps its name, methods and godoc in the root package and
holds its data by value in an `internal/topo` node (`Vertex` holds a
`topo.Vertex`, `Edge` a `topo.Edge`, `CoEdge` a `topo.CoEdge`, `Face` a
`topo.Face`, `Loop` a `topo.Loop`, `FaceShell` a `topo.FaceShell`, `Lump` a
`topo.Lump`, `Document` a `topo.Document`,
`Mesh` a `topo.Mesh`, `Body` a `topo.Body`), so
internal packages can read and build it. The handle's pointer is still the
identity; no other rule of this section changes.

A node links to the nodes it shares by node pointer: an `Edge` node holds its
`Start` and `End` vertex nodes and its adjacent `Faces` face nodes, a `Loop`
node holds its `CoEdges` by value, each a `topo.CoEdge` with its `Edge` node and
walk sense, a `Face` node holds its `Loops` loop nodes (the outer loop first)
and its `Body` node, a `FaceShell` node holds its `Faces`, a `Lump` node its
`Shells` (the outer shell first), a `Body` node its `Lumps`, its `Doc`
document node and its cached tessellation (`Tess`, a `topo.TessEntry` holding
the `Mesh` node), a `Document` node its `LiveSet` of live body nodes (§8), and
a `Mesh` node the `Source` face node of each facet and its per-face
`FaceBound` record keyed by face node. A node another node links to carries
`Owner`, the handle that holds it, set once when the handle is born
(`bornVertex`, `bornBody`, `bornFace`, `bornEdge`, `bornLoop`,
`bornFaceShell`, `bornLump`, `bornDocument` and `bornMesh` in
`topology_handles.go`; every root `Vertex`, `Body`, `Face`, `Edge`, `Loop`,
`FaceShell`, `Lump`, `Document` and `Mesh` is born through them, and
`TestR1ce5a421a8898c99` fails on any other construction). A `CoEdge` is a
value that nothing links to, so it has no `Owner`: the public `CoEdge` holds
its node by value and `Loop.CoEdges` wraps each stored use. Root maps a linked
node back to its handle through `Owner` only where a handle leaves the code
(`Edge.Start`, `Edge.End`, `Edge.Faces`, `CoEdge.Edge`, `CoEdge.Start`,
`CoEdge.End`, `Loop.Edges`, `Face.Loops`, `Face.Edges`, `FaceShell.Faces`,
`Lump.Shells`, `Body.Lumps`, `Body.Shells`, `Body.Faces`, `Body.Edges`,
`Body.Vertices`, `Body.Document`, `Document.Bodies`, `Mesh.SourceFaces`, the
cached mesh `Body.Tessellate` returns, and the body, face, edge, loop, shell,
lump or document a root function needs as a handle); reads of node data go node to node, and
a linked node compared with a handle compares nodes. Node and handle pointers pair one to one,
so identity, `==` and map keys are unchanged. A handle is never copied by
value: it holds a `noCopy` marker that `go vet`'s copylocks check enforces.

| Type | Holds |
|---|---|
| `Body` | owning `*Document` (the document node in the node, which `Body.Document()` maps to its handle), origin (a `provenance.Ref` in the node; `Body.Origin()` converts it to `FeatureRef`), `BodyKind` (a `topo.BodyKind` in the node; `Body.Kind()` converts it), `[]*Lump` (lump nodes in the node, which `Body.Lumps()` maps to their handles), cached measurements (computed at build, immutable after; `measurement.Measurement`, `VecMeasurement` and `Box` in the node, which `Volume`, `Area`, `Centroid` and `Bounds` convert), the payload it was built from (a `topo.Payload` in the node, §8), the last tessellation (`Tess` in the node, `agent-docs/tessellation-design.md` §1.1) |
| `Lump` | `[]*FaceShell` (shell nodes in its `topo.Lump`, which `Lump.Shells()` maps to their handles) — a connected piece of a body, solid or sheet; a sheet lump holds exactly one shell (`agent-docs/surface-design.md` §2.2) |
| `FaceShell` | `[]*Face` (face nodes in the node, which `FaceShell.Faces()` maps to their handles), `void bool`, `open bool` — `open` is true when the shell has a free edge (`agent-docs/surface-design.md` §2.2) |
| `Face` | tagged `Surface` (the `surfacegeom` variant in the node; `Face.Surface()` converts to the public one), `[]*Loop` (first outer; loop nodes in the node, which `Face.Loops()` maps to their handles), origin roles (≥1 `provenance.Ref`s in the node, exposed as `FeatureRef`s by `Face.Origins()` — a canonicalization merge UNIONS the merged faces' roles, and `FaceCreatedBy` matches on ANY of them, so provenance survives the merge), upstream roles (`Upstream` in the node: the operand roles an analytic Boolean proved the face lies inside, prism-boolean §11; `Face.Origins()` appends them and the selectors match them, while builders and tessellators read `Origins` alone), back-ref to its body (the `Body` node in the `Face` node; root maps it to the handle through `Owner`) |
| `Loop` | ordered `[]CoEdge` (directed edge uses in boundary-walk order; `topo.CoEdge` values in the node, which `Loop.CoEdges()` wraps), `outer bool` |
| `CoEdge` | shared `*Edge` plus walk sense (the edge node and `Forward` in its `topo.CoEdge`); public `Edge`/`Start`/`End`/`IsForward` accessors map the edge and its vertices to their handles |
| `Edge` | tagged `Curve` (the `surfacegeom` variant in the node; `Edge.Curve()` converts to the public one), `Start`/`End` (vertex nodes in the node; `Edge.Start()`/`End()` map them to their handles), ALL adjacent faces (face nodes in the node; `Edge.Faces()` maps them to their handles; exactly 2 on a closed manifold body; `Edge.Faces()` reports the actual count, which is precisely how `len != 2` surfaces non-manifold topology — core §6.1; exactly 1 is a FREE edge on a sheet body, `agent-docs/surface-design.md` §2.2), `convex bool` |
| `Vertex` | position (mm), the proven bound on it |

Rules:

- **A `Body` is immutable after construction.** Every operation builds a new
  body; concurrency safety (core §12) falls out.
- **`BodyKind` is stamped by the operation that built the body, never inferred
  from the boundary afterwards.** A feature that closes its wall set into a
  solid stamps `BodySolid`; a surface-result feature, a patch, and a stitch
  that left a free edge stamp `BodySheet`. A closed boundary is not by itself a
  solid: a full revolution built as a surface closes and is still a sheet, and
  `Stitch` is the one operation that makes the material claim.
  `agent-docs/surface-design.md` §2.1 owns the kind and §6 owns that claim.
- **Provenance is structural.** `FeatureRef` identifies a private document-local
  producer plus a stable role within it; the topology nodes hold the same two
  values as `provenance.Ref`, and `FeatureRef` is its public form — `side(i, j)` (loop `i`, segment
  `j`) for a swept wall; `side(i, j, k)` for a Loft wall triangle;
  `capStart`, `capEnd`, and the revolve/boolean analogs. This bullet owns the
  role MECHANISM, not every grammar it carries: `agent-docs/loft-design.md` §7 owns
  what `i`, `j` and `k` index for a Loft, and the `side(i, j)` gloss above is
  the swept-wall grammar alone, which no Loft role reads. Roles derive from
  the evaluated feature, and the provenance predicates — `CreatedBy`
  for edges, `FaceCreatedBy` for faces (core §9) — select the same entities
  under every run. An analytic Boolean's planar face also carries, in
  `topo.Face.Upstream`, the roles of the one operand face exact plane identity
  proves it lies inside (prism-boolean §11); the predicates match those too.
- **Canonicalize at build.** Adjacent side faces merge where their two
  recorded segments lie on one exact line: parallel chords over the
  rationals that meet at one point, with no junction bound reaching off the
  line (`internal/boundarywalk`). A near-collinear kink keeps both faces, so
  no merge drops a vertex the record has. Ordinary Loft wall triangles do not
  merge with another face. A certified whole-circle through-Cut or direct Loft
  replaces only its hole-wall triangles with one curved face that retains their
  roles. Direct Loft admits a cylinder, cone or rational ruled surface under
  loft §18's exact axis and center proof, source and area gates. A pair whose
  frame lifts agree only after rounding keeps its separate faceted walls.
  This keeps
  `side(i,j,0)`/`side(i,j,1)` distinct within a cell and preserves every
  cross-cell rung between coplanar Loft triangles. A full cylinder is one
  face with two circular-edge loops and no seam edge. v1 counts already match
  the analytic answer, so vN does not churn them (core §3). The mesh Boolean also merges adjacent, exactly coplanar,
  same-facing planar faces of different operands into one face that carries every merged role
  (`agent-docs/union-face-merge-design.md`). Two coplanar faces of one operand, Loft rungs included, join only
  through faces of the other operand: one adjacent to both, or a chain of such joins.
- **Every vertex carries its bound.** Exactness is decided by what the
  coordinate was READ FROM, never by which builder placed it. A coordinate the
  record states is exact (bound zero); every computed one carries its own
  computation's proven displacement. A swept vertex is read from two
  independent coordinates and carries both: its plane-local pair from the
  section — displaced where the payload carries a section displacement (§9,
  prism-boolean §7) — and its sweep level from the extent, displaced where the
  level was computed rather than stated (a `ToFace`/`ThroughAll` stop resolved
  in float, a magnitude rescaled from a non-base unit, a chamfered end's
  setback). A Boolean result that takes §9's mesh path carries the tessellation
  chord bound. A Boolean result that analytic reduction admits carries its
  payload's own bound instead, as `agent-docs/prism-boolean-design.md` §7 owns. A
  cap-loop chamfer's cap-level feet the offset solve's displacement
  (modify-reach §8.4). A loft's vertices carry the payload's own `delta`, the
  placement term `placeAllow` composed with the computed station's
  `stationRound`, and every consumer conditions on `delta > 0` rather than on
  the body having been placed. A loft is NOT swept, so its section
  displacement `sectionDelta` is not a vertex term at all.
  **`agent-docs/loft-design.md` §5.2's table owns every loft term, its condition
  and its refusal; this bullet names them and restates none.** The
  verification gate reads these (verification §4).
  A rim vertex where two recorded walks meet — a prism's, patch's or
  chain `Extrude`'s junction, and the point a revolve's junction vertex is
  measured against — is bounded against the points BOTH neighbours denote
  there (`boundarywalk.JunctionVertex`). It sits at the next walk's held
  start. That walk's own end bound reaches its denoted start, and the
  previous walk's end bound plus the distance between the two held ends
  reaches the previous walk's denoted end. The vertex takes the larger of
  the two in each component. An end bound is the walk's own: a trimmed
  line's lerp rounding, a circle's or trimmed arc's trig enclosure, a
  free-form chain's control-point rounding, and an arc's natural `t = 1`
  radial residual (§4). A chain's free end carries its one walk end's
  bound. Where both neighbours denote one point, at a circle's own seam,
  either distance alone reaches it. The vertex then takes the smaller and
  sits at whichever held end is the closer proven one, which places a
  clockwise hole's seam on its exact `t = 0` point. So a vertex where
  natural line ends meet at one recorded coordinate, or the seam of a circle
  whose centre plus radius is representable, is `Exact`. A cut junction, a
  trimmed line end, and a seam whose sum rounds carry a bound.
  A brep body's vertex (`agent-docs/prism-boolean-design.md` Part G §4.2) takes the
  largest bound over every face use meeting it. Each use charges the bound
  from its held walk end to the point its recorded segment denotes there
  (`brepgeom.Use`'s `StartBound` and `EndBound`, which call
  `boundarywalk.DenotedStartBound` and `DenotedEndBound`). Every such use
  holds the same reference coordinates, so the largest of them reaches both
  neighbours' denoted ends, an arc's natural `t = 1` end included.
  `PatchEdges` admits a rim with such a vertex only through its level-token
  arm, which a straight prism build stamps (`agent-docs/surface-design.md` §5.2,
  Table R row R6).
- **Every loop exposes its stored direction.** `Loop.CoEdges()` returns copied
  `CoEdge` values in boundary-walk order. Each use's `Start`/`End` follows that
  walk and `IsForward` states whether it matches the shared `Edge` orientation.
  `Loop.Edges()` returns the same edge identities and order without direction
  for compatibility.
- **`convex` is the walked boundary, decided at build** (core §6.1). The
  profile walk carries the material on its left — outer loop counter-clockwise,
  every hole clockwise (§4) — and every edge reads that walk, never a 3D
  dihedral measured after the fact. A junction edge — a prism's vertical edge,
  and a revolve's swept junction, which is a partial sweep's arc and a full
  revolution's latitude circle alike — takes the sign of the cross product of
  the incoming and outgoing walk tangents: a left turn is convex. A tangent
  junction, whose tangents run the same way within a sine of 1e-9
  (`survey2d.LeftTurn`), turns neither way: it is not convex, and no convexity
  selector picks it. The walk's
  tangents carry rounding, so the sign of a smaller turn would give mirror
  junctions of one profile different answers. A rim edge (a
  wall's own copy in a cap plane) takes the sense of the wall it runs along —
  a circular wall by its own turn, counter-clockwise convex and clockwise
  concave, which is the same test that decides whether the wall's material lies
  outside its cylinder; a straight wall, having no turn, by the role of its loop
  (outer convex, hole concave). A free-form wall's own curvature can turn sign
  inside one span, so it reads neither test — `agent-docs/spline-design.md` §6.5 owns
  its proof, its straight-walk case, and the edge that stays undecided where the
  curve's own curvature sign is not proven. The on-axis edge shared by both caps of a
  partial revolve is convex when the sweep is under π. Consequence, and it is
  the intended one: a hole's rim edges are concave, and so are the rims of a
  concave round on the outer loop.
- **The material wedge is read on demand, never stored** (core §6.1).
  `Edge.Wedge` and the `Reflex`/`Salient` predicates call
  `internal/edgewedge.Of` on the edge node, which reads the faces' outward
  normals through `topobuild.NormalAt` and the planar loops' signed areas; no
  builder stamps it and no copier carries it. `edgewedge.View` adds the reading
  to `selectorquery.EdgeNode` for selector resolution, because `topobuild`
  imports `selectorquery`.

## 4. Mass properties — decad's own, on decad's own records

The faceted `MassProperties` query can consume immutable V/P/Q evidence from
the admitted strictly contained Cut of a rectangular prism by a whole circular
prism. It checks the source tuple against the independently audited mesh tuple
before selecting it. A direct exact-rotation Copy of that original Cut
transports its frozen moments through the exact map and repeats the same mesh
comparison. The transfer does not support chains or ordinary placements; see
`agent-docs/contained-cut-moments-design.md` "Exact rotation copy".

The hard rule "Ask `sketch` for 2D answers by default" forbids re-deciding what
sketch has decided: closure, validity, cuts, intersections, projections. It does
**not** put the recorded region's *mass properties* out of reach — once
recorded, the region is decad's own geometry, and volumes, centroids and
areas of the bodies built from it are decad's 3D job. The boundary is:

- **sketch decides topology and admissibility** — what closes, what is valid,
  where curves cross, what a trim is. decad consumes.
- **decad integrates its own records** — area, first moments, the second and
  mixed moments (`∫u² dA`, `∫uv dA` — what a revolve centroid needs, §6),
  arc length, and extremes of the recorded loops, by closed form per segment
  kind: shoelace-family boundary integrals over segment chords plus the
  exact circular-segment corrections for `CircleSeg`/`ArcSeg` fragments (the
  same correction family geom uses; independent code on decad's own data,
  asserted against sketch's answer by the §1 falsifier at every feature
  call).

Internally built and decoded records carry no live sketch answer.
`momentinput.Profile` mass-property methods MUST validate before integration:
finite supported fields/ranges first, then region topology through a private
`sketch` reconstruction that exactly matches the recorded walks. Whole-circle
regions use direct disk containment/separation, preserving valid thin annuli
below sketch's general arrangement threshold. Reject malformed or overflowing
input; NEVER return a non-finite `Exact` result.

An `ArcSeg` denotes the circle of **Start's** radius about `Center`, swept from
Start's angle to End's angle — geom's own arc reading
(`agent-docs/sketch-seam-design.md` §2). The recorded `End` need not sit on that
circle exactly: a fillet or shell rewrite rounds each coordinate at its own
magnitude, and a solver-placed sketch arc carries the solver's residual, so the
two pinned radii generally differ by rounding of the *coordinates*, not of the
radius. The preflight refuses, as malformed input, an End whose radius differs
from Start's by more than 1024 ulps of the largest magnitude the record states
(its six coordinates and its two radii). A small arc beside the sketch origin
states small numbers only, while the rewrite that made it read the walls beside
it. So where its own numbers leave the radii apart, the magnitude is the largest
its loop states, a circular wall's radius included. That check is reject-only: passing it
certifies nothing. Every circular bracket encloses the denoted arc — Start's
radius, End's angle — by reading End's radial ratio `ρ = r / |End − Center|`
as the `ratSqrtDown`/`ratSqrtUp` bracket of the exact rational
`r² / |End − Center|²` and substituting `ρ·(End − Center)` for End's
coordinate differences. Equal radii give a point `ρ = 1` and lose nothing;
unequal radii have the difference charged into the published bound, never
trusted and never dropped to the magnitude envelope.

An `ArcSeg` recorded over a narrowed range — a cut fragment of a sketch arc,
a `Split` piece's meridian — keeps its parent's `Start`, `End` and `Center`
and walks `θ(t) = a0 + t·sweep` on Start's radius `r` from `t = TStart` to
`t = TEnd`, in the record's order (`agent-docs/sketch-seam-design.md` §2). `a0` and
the sweep are the `Atan2Interval` enclosures of Start's and End's angles,
under the same `+2π` branch correction a whole arc takes, and `t` is the
recorded float read as an exact rational. With `X = r·cos θ`, `Y = r·sin θ`
the walk's offsets from `Center`, `(cU, cV)` the centre about the walk
anchor, `Δθ = (TEnd − TStart)·sweep` signed and
`[g] = g(θ(TEnd)) − g(θ(TStart))`, Green's theorem gives every region
integral as a polynomial in the two ends' `(X, Y)`, the exact `r²` and `Δθ`:

- area `½∮(u dv − v du) = ½(r²·Δθ + cU·[Y] − cV·[X])`, from `u = cU + X`,
  `dv = X dθ`, `du = −Y dθ`;
- the first, second and third moments `(1/(p+1))∮u^(p+1)·v^q dv`, expanded
  binomially about the centre into `∫X^a·Y^b dθ`, which the trig-power
  reduction `J(a,b) = [X^(a−1)·Y^(b+1)]/(a+b) + (a−1)·r²·J(a−2,b)/(a+b)`
  (and its `b ≥ 2` mirror) brings down to `[·]` of end products and the one
  term `J(0,0) = Δθ`;
- the axial moment `∫ρ ds` a revolve's wall area reads, `ds = r·|dθ|`,
  walked over the ascending range from `θ(min(TStart, TEnd))`: about an axis
  anchored at `(aU, aV)`, with the recorded centre `(cU, cV)` and the ends
  `lo`/`hi` in ascending order, `∫(u − aU) ds = r·((cU − aU)·|Δθ| + Y_hi −
  Y_lo)` and `∫(v − aV) ds = r·((cV − aV)·|Δθ| + X_lo − X_hi)`, combined
  through the axis's outward normal.

Only the ends' offsets differ from a whole arc's. At `t = 0` the offset is
Start's recorded difference, at `t = 1` it is `ρ·(End − Center)`, and at a cut
`t` the record states no point, so the offset is `r·(cos θ(t), sin θ(t))`:
`r` the `ratSqrtDown`/`ratSqrtUp` bracket of the exact `r²`, the sine and
cosine `radSinCosSpan`'s enclosure over the enclosed angle. Every factor is an
exact rational or a proven enclosure, so the interval encloses the integral
the record denotes. A whole arc's region integrals read its two recorded ends,
so they carry no trig-bracket width there. A cut end adds about one ulp of `r`
of width. A `Split` piece's cut-displacement band
(`agent-docs/surface-intersection-design.md` §7.2) and the junction charge below are
added to it. The interval encloses the DENOTED walk at the recorded `t`; whether that
`t` is the true crossing is `sketch`'s `TExact` claim, which this bracket
neither tests nor widens.

**A loop's region is closed at every junction.** Each segment
denotes its own entity at its own recorded parameter, so at a cut bound the
walk ending there and the walk starting there denote two different points:
neither recorded `t` is the exact crossing, and a float `t` places a point on
its entity no closer than about `ulp(t)·|entity|`. A 137000 mm line cut by a
7.3 mm circle leaves a 4e-12 mm gap, and a whole arc's natural end leaves the
radial residual above. The seam admits such a junction on `sketch`'s shared
node, never on the two denoted points (`agent-docs/sketch-seam-design.md` §1). The
region a loop denotes is the one its segments bound with each gap closed
between the two denoted ends. Where both neighbours are `LineSeg`s, the gap
closes through the corner: the exact crossing of the two supporting lines,
each through its segment's recorded `Start` and `End`, computed over exact
rationals (`lineCorner`). The closing path runs from one denoted end along
its own support to the corner and on along the other support to the other
end, so a polygon of crossing lines closes at exactly the crossings `sketch`
arranged. A T-junction, one line ending naturally on another, closes the same
way: its end need not lie on the other support, and the corner is the
supports' crossing, not that end. The corner closes the junction only when it
is provably near: the two legs together measure at most 1024 times the
straight chord between the two ends, each leg rounded up and the chord
rounded down. That ratio grows past 1024 only where the supports meet at well
under a degree, and there, as where the supports are parallel, the straight
chord closes the gap. Every other junction closes with the straight chord. A
sum of segment integrals alone omits the closing path, which moves a field by
up to `length·reach` about the walk anchor. `internal/momentinput/junctions.go` charges every junction whose
two ends are not provably one point. It bounds the gap from the two walk ends
and their own bounds (`survey2d.SegmentWalk`'s `StartBound`/`EndBound`, an
arc's `t = 1` end widened by the radial residual), and widens each held field
whose boundary form has degree `k` by `gap·reach^k`. Every field's form has an
integrand coefficient of at most 1, so the widening covers the chord in any
direction (`momentregion.State.ChargeJunction`); a corner path is charged leg
by leg, each with its own length. Where both ends are exact rationals — a
line's lerp, a free-form chain's end control point — the rational sum adds
the closing path's exact integral instead, so a line-only region stays
`Exact` and equals the crossing polygon: an oblique triangle of three
2e6 mm lines reads the crossing polygon's area rounded once. Two natural line
ends at one coordinate, and two fragments of one circle meeting at its seam,
are one point and charge nothing. A chord-closed junction differs from the
exact crossing geometry by a sliver of order `gap²`. A region with a circular
segment holds its fields widened by `gap·reach^k`, far above that sliver; a
region kept `Exact` through a chord — two nearly parallel lines, a free-form
chain's end — publishes the chord-closed region itself.

The closed forms above cover `LineSeg`/`CircleSeg`/`ArcSeg`.
`agent-docs/spline-design.md` owns the free-form kinds entirely: Table F there assigns
each an exactness tier and what a measurement over it may claim, §5 gives the
construction, Table R owns every refusal and its sentinel — the permanent and the
upstream-blocked ones among them — and §10 owns the landing order. This section
restates none of it; read it there.

## 5. Extrude

Input: the recorded profile + plane, a linear `Extent`, options. The sweep
direction is the plane normal `U × V` for `Along` (core §8.1).

A bounded `Body.Section` profile carries an opaque Sketch attachment.
`Extrude` admits it only while its marked reference boundary, profile, revision
and plane frame still match the source certificate. It uses the certified frame
directly and passes the source displacement into `prismPayload.SectionDelta`.
Only a straight solid sweep with an independent `Distance` extent consumes this
bound; other options and profile consumers refuse it. See section design.

**Start offset.** `StartOffset(d)` moves the start of a linear extent from the sketch plane to the level `d` along the
plane normal (`internal/extent/start.go`). The section and frame do not change; only the interval does.

- A caller-stated distance (`Distance`, `Symmetric`, `DistanceSide`) runs from `d`. Its level is the exact rational sum
  of `d` and the distance: the payload holds the nearest float, records the sum as the denoted level, and charges the
  difference as that end's axial displacement. A sum the float holds charges zero.
- A `ToFace` or `ThroughAll` stop keeps the level it resolves to without an offset. Its side, travel sense and reach are
  read from the start plane: a face on that plane is `ErrDegenerate`, and `ThroughAll` meets only material beyond it.
- The end no extent states sits on `d`, with `d`'s own conversion displacement.
- A taper leans the walls from `d`, and a sweep on both sides of `d` drafts as two slabs joined there.
- An interval that rounds to one float is `ErrDegenerate`.
- A start plane past the float range, or a stop read from one, is `ErrNotFinite`.
- A zero `d` is the sketch plane.
- The slanted and tilted `ToFace` cuts (`agent-docs/orthogonal-design.md` B19, B22) start on `d`: their rules about the
  sketch plane hold for that plane.
- A bounded `Body.Section` profile takes an offset with its `Distance` extent. The section, frame and section
  displacement do not change.

Faces, per recorded loop segment (roles in parentheses):

| Segment | Side face |
|---|---|
| `LineSeg` | `Plane` (`side(i,j)`) |
| `CircleSeg` (whole) | full `Cylinder`, no seam edge |
| `CircleSeg` (fragment) / `ArcSeg` | `Cylinder` patch bounded by two line edges + two arc edges |
| free-form kinds | `NURBSSurface` — `agent-docs/spline-design.md` §7 owns the variant and its exactness, Table C the extrude reach, Table F the per-kind tier, Table R the refusals |

Caps: one planar face per end (`capStart`/`capEnd`), the outer loop plus one
loop per hole, holes wound opposite.

Measurements (untapered, line/circle/arc kinds): closed form with outward numerical
bounds; only proved exactly representable results are **Exact**. The
extent resolves to a signed sweep interval `[z0, z1]` along the plane normal
(`Along` positive; `Against`, `Symmetric` and `TwoSided` sides place `z0`/`z1`
on their own senses), and every formula reads the interval: `Volume = A·h`
with `h = |z1−z0|` (`A` the recorded region's area per §4 — measures are
magnitudes, so an `Against` sweep never reads negative), `Centroid` the
region centroid lifted `(z0+z1)/2` along the normal — the SIGNED midpoint,
`h/2` only in the one-sided `Along` case — `Bounds` from per-segment analytic
extremes swept over the signed `[z0, z1]`, beside the frame and placement's own
rounding: `xform.Apply`/`xform.ApplyDir` are isometries only in EXACT
arithmetic, so a frame that is not axis-aligned or a placement that is not the
identity rounds, and `Bounds` (a `capBlendPayload` result's included) charges
that rounding rather than reading the placed extreme as an exact leaf. Every
rim and side vertex `prismrecord.BuildLoopSidesAs` places charges its OWN frame/placement
lift rounding, measured exactly for that vertex (`prismPayload.LiftedVertex`,
`internal/proofbound/bounds.go`'s `ExactFrameLiftRound`: the held point
against the same origin + u·U + v·V + z·N chain and placement over dyadic
rationals) and folded into the vertex's own section/axial displacement rather
than into `Bounds` alone. The frame ORIGIN is a leaf of that chain, so an
axis-aligned sketch plane whose origin the plane-local coordinate does not add
to exactly (origin x = 10⁶ + 0.1, or 0.1) charges the rounding of that sum,
and a body built far away and placed back keeps the far lift's rounding. A
lift exact for the coordinates at hand — an integer origin and integer
coordinates under the identity placement, for one — charges zero. A cap-loop
chamfer's own cap-level vertices take the same per-vertex charge in
`capblend.BuildBand` (`capVertexAt`), beside their own contour
displacement, never inside the value an edge's own length bound still reads
unwidened; chain `Extrude`'s rim posts, a brep record's vertices and a patch's
rim vertices take it too. The cost is one exact dyadic evaluation per vertex.
`apitest/vertex_frame_origin_test.go` checks every payload kind at a
non-dyadic and a far origin against the exact rational lift, and
`apitest/clearance_test.go` the clearance carriers. Beside
it, the same reading charges the rounding its own FINAL SUMMATION of those
terms into one published coordinate commits. That is a separate mechanism, not
a consequence of the first: a placement can leave every coefficient exactly
right and still round when they are added, which is exactly what a pure
translation does, so a reading charging only the coefficients publishes a
translated box as `Exact` with a zero bound. Both terms are zero for an
unplaced, axis-aligned payload, which keeps the ordinary prism's box `Exact`
as before, and a placed one is `Exact` only where its own endpoint sum is
representable too. `Area` from cap areas + side areas
(`segment length · h`; arc length `rθ` carries its evaluation bound). Each END
of the interval carries its own proven **axial displacement** — how far the
level recorded there sits from the level the extent denotes. A level the caller
stated denotes itself and carries zero; a level the resolution computed carries
that computation's own rounding (a `ToFace`/`ThroughAll` stop resolved in float
against another body's face, a magnitude rescaled from a non-base unit, a
chamfered end's setback). A rescaled magnitude, and a `ToFace` or `ThroughAll`
stop on a prism cap that records its own denoted level, also record the exact
level they denote (agent-docs/prism-boolean-design.md Part S §2.1). It is the axial twin of the section displacement:
the two are tracked apart and neither stands in for the other — one moves a
coordinate IN the plane, the other moves a level ALONG the normal — while a
reading both displace, a side vertex or `Bounds`, sums them. The per-end pair
is spelled `prismPayload.Z0Delta`/`Z1Delta`; `cupPayload`'s `ZOpenDelta`,
`ZOuterDelta` and `ZCavDelta` are the cup's own spelling of it, and `capBlendPayload` preserves the pair and composes a
selected end's setback rounding into it. Every
level-derived reading takes it: `h` and the
volume, wall area and centroid built on it, `Bounds`, the mesh bound, the side
vertices and the vertical edge lengths. `Distance`, `Symmetric`, and `TwoSided` of distance
sides have an interval the step's own quantities determine. `ThroughAll` and
`ThroughAllSide` have no finite stop geometry of their own (they stop at the
far side of every body the sweep meets), so they are body-relative exactly
like `ToFace`: the stop is an intersection of the sweep direction with
analytic target surfaces, in closed form, found through selectors (§7). A through-all payload must provide a
directional extent BESIDE the proven displacement that reading's own ends
carry, and the stop consumes both: the level it resolves takes that
displacement as its own axial displacement, so a far side a bracket holds — a
revolved solid's partial-sweep extreme, or a boundary extreme riding a computed
arc radius or a walked endpoint the record does not state (§6) — never publishes
itself as the level it denotes. The in-path
test is decided OUTSIDE that displacement: material beyond the sketch plane by
more than it is met, material short of the plane by more than it is not, and an
interval the displacement straddles the plane with is `ErrUnsupported` rather
than a guessed dependency (`agent-docs/spline-design.md` §6.4). For a prism
or stacked prism with a nonzero section displacement, the stop requires an
exact dual sweep axis. The held sweep frame must satisfy `N·U = N·V = 0`
and `N·N = 1` exactly, or the stop returns `ErrUnsupported`. The extent
projects the section and cap displacements along the sweep direction
(`agent-docs/prism-boolean-design.md` §12). A through-all
dependency is ambient at the CALL but never in the RECORD: core §6.2's depends-on rule covers this
case explicitly — the feature call resolves which live bodies actually bound
the stops from live bodies without consuming them. (`ToFaceAngular` is the
revolve analog, §6.) `extent.ToFaceStop` admits the
selected face and computes the level; `extent.ToFaceAngularStop` admits an
angular stop face and computes its angle. `Extrude` to a face tilted from the
sweep is `agent-docs/orthogonal-design.md` B19 and B22. Any other `ToFace` stop face must be an
analytic Plane whose held normal is exactly parallel to the sweep normal, by a
rational cross product of zero and not a tolerance, whose face states no
normal departure (`NormalBound` 0). A cap carries its producer's
`topo.CapRecord` and an axial displacement. The record is the plane
the cap denotes: the plane-local level `z` carried through the payload frame
`(O, U, V, N)` and the placement `(B, t)`, every held value read as an exact
rational. The plane it denotes is `m·(x − P) = 0` with `m = (B·U) × (B·V)` and
`P = B(O + z·N) + t`, not the held tag, whose origin is a rounded lift and whose
normal is a rounded cross product. It must be an exact level set of the sweep
frame `(O', U', V', N')`: `m·U' = m·V' = 0` in rationals. The stop is then the
single exact level `c = m·(P − O') / (m·N')` (`extent.PlaneStop`), and the cap
this evaluator builds, perpendicular to the sweep at one level, charges no
footprint-dependent departure. The published displacement is the sum of three
terms: the exact distance from the held stop to `c + travel·offset`
(`extent.StopLevelError`, so a rounded tag origin or a non-unit held normal is
charged and never trusted), the offset's conversion bound, and `k` times the
face's `AxialDelta`, with `k = max(|m·(B·N)|, |m|) / |m·N'|` rounded up, which is
exactly 1 when the frames and the placement are exactly orthonormal. A planar
Revolve wall can instead use its `Denoted` record. Every straight meridian end
must have the same exact axial coordinate, and both radial basis vectors must
span one exact level set of the sweep. `extent.RevolvedPlaneStop` computes that
level from the record. An angular Revolve cap can use its `Denoted` record when
the placed axis origin `A`, basis `(E0, E1, W)`, and angular direction
`d = (d0, d1)` are exact interval points. Its plane passes through `A` and is
spanned by `W` and `R = d0·E1 − d1·E0`; hence `m = W × R`. Require
`m·U' = m·V' = 0` and `m·N' ≠ 0`, then take
`c = m·(A − O') / (m·N')`. `StopLevelError` charges the held plane tag's
distance from either denoted level; neither record has a remaining axial
displacement. Any other face is
`ErrUnsupported`, however small its tilt, because nothing would charge
it. That includes a stop body whose placement rounds its normal, a revolve
wall with an uncertain axis or nonconstant meridian level, an angular revolve
cap with an uncertain axis or angle, a cap-loop chamfer band patch, a stop plane
that is not an exact level set
of the sweep, a face of a faceted boolean (a mirrored-loft union, a loft or
cylinder union), a copied cap placed by a non-identity transform
(`CapRecord.Under` keeps the record only under the identity placement), and a
sweep, mitred-sweep, twist or coil end cap and a `Body.Patch` chain patch. A
`Distance` extent reaches them. A nonzero
`Taper` builds a draft body over `Distance`, `ToFace`, `ThroughAll`,
`Symmetric`, or `TwoSided`. `agent-docs/modify-design.md` Part D owns the tapered extrude:
its sharp offset family, its one- and two-slab payloads, its refusals and its
staging.

### 5.1 The denoted map

Every prism-family build integrates its readings in plane coordinates, while
the record denotes the plane-coordinate body carried through the linear map
L = B·[U V N]: the frame's held U, V and N and the placement's held basis B,
read as exact rationals (`massmoment.PrismRotation`), the leaves
`proofbound.ExactFrameLiftRound` compares every lifted vertex against. r3
keeps those vectors orthonormal only to a few ulps: `r3.NewFrame` and
`r3.FromBasis` normalize in float64, `IsValid` admits a departure up to 1e-9,
and N is the float cross product of U and V. The plane spanned by (1, 1, 0)
and (−1, 1, 1) reads a nonzero det L − 1. `massmoment.MapCharge` reads two
numbers off L exactly, each rounded up: ||det L| − 1|, and the orthonormality
defect e, the entrywise absolute sum of LᵀL − I. Every eigenvalue of LᵀL lies
in [1 − e, 1 + e], so L scales an area, and for e ≤ 1 a length, by a factor in
that range, and a volume by exactly |det L|. `prismrecord.ChargeMap` keeps every held
value and widens the bounds: `Volume` by ||det L| − 1|·(|V| + bound), the
body's and every face's `Area` and every edge's `Length` by e·(|x| + bound)
(`proofbound.BoundedStretch`). The prism, the chain extrude, the planar patch,
the draft, the cap blend, the stacked prism (and the cup built on it) and the
class-B brep take it as their last step; a brep's face frames are signed
permutations of its first, so the first face's map stands for all. A faceted
loft integrates its walls from placed vertices and only its two caps in plane
coordinates, so each cap takes its own section map's area charge and the
body's `Area` the larger of the two (`agent-docs/loft-design.md` §8). A face copy
(`Unstitch`, `PatchEdges`) carries its source's readings through its
placement alone and takes the placement's own charge; a `PatchEdges` face
fitted to a rim takes its fitted frame's, and one fitted to a straight-edged
rim instead bounds its area directly against the polygon its own vertices
denote (`patchchain.PolygonAreaBound`), and one with a circular edge edge by edge
through that edge's curve bound (`agent-docs/surface-design.md` §5.2), which also
charges the rim's float re-expression into the fitted frame. A prism-family
cap rim's circle or arc carries that curve bound (`prismrecord.Payload.CircleCurveBound`): its
centre's exact lift rounding, `massmoment.CircleImageGap`'s tilt and stretch
terms, and the level and section displacements carried through L. L and its charge depend on the frame's
axes and the placement alone, so `breprecord.Build` reads them once per distinct frame
(`prismrecord.FrameLifts`); two frames share a reading only where every float of their axes has the same
bits. `MassProperties` reads the exact image
under the same map (`agent-docs/multibody-dynamics-design.md` §8.1). A ball's closed formula
(`massmoment.SourceSphere`) knows no map, so it takes the charge of its placement's basis: its mass by
||det B| − 1|, its inertia by that and by e. The centroid takes no charge: an
affine map carries a body's centroid to its image's centroid. The box takes
none either: each reading is the extreme of the linear functional g·L over
the plane-coordinate body, which is exact for any linear map, and the
coefficients (L's columns)·g carry their own rounding charge. A frame and
placement whose bases are exactly orthonormal, every axis-aligned sketch plane
under the identity among them, read det L = 1 and e = 0, and every reading is
then unchanged bit for bit; `Transform` under a general rotation keeps each value
and may widen its bound. A defect at or above 1/2 refuses `ErrUnsupported`.
The twisted sweep reads its volume, area and boundary allowances from
plane-local closed forms on the world XY sketch plane, so it takes the charge
of its placement's held basis B alone (`agent-docs/sweep-design.md` §17.5).
The loft, the mitred sweep, the faceted boolean and the stitch compute their
readings from world coordinates their own vertex bounds already cover, and
take no charge.

### 5.2 The seam point of a recorded circle

A circular walk's end carries the distance from its held point `(hu, hv)` to the point the record denotes
(`survey2d.SegmentWalk`'s `StartBound` and `EndBound`). For a `CircleSeg` with centre `(cu, cv)` and
radius `r` in millimetres that point is `(cu + r·cos 2πt, cv + r·sin 2πt)`. At `t = 0` and `t = 1` the
quarter-turn cosine and sine are exactly 1 and 0, so `boundarywalk.circleSeamBound` reads `(cu + r, cv)`
in dyadic arithmetic. Every other parameter and segment reads the rational enclosure
(`circularbounds.EndpointInterval`). The two publish the same floats at the seam:

- **The exact number is the same.** The rational reading adds the point intervals `cu` and `1·r`, and `cv`
  and `0·r`, without rounding, and its two ends coincide. For `r = 0` it answers `(cu, cv)`, which is
  `(cu + r, cv)`. The sign of `r` enters neither reading. Both lift a float exactly, and both lift `−0`
  to the number 0, so a negative zero in any of `cu`, `cv`, `r`, `hu`, `hv` changes neither answer.
- **The refusals are the same.** A radius that is not a length, or a NaN or infinite `cu`, `cv` or `r`,
  makes both components `+Inf` in either reading. A NaN or infinite `hu` or `hv` makes its own component
  `+Inf`.
- **The rounding is the same.** Write `S = |cu + r − hu|`, or `|cv − hv|`. Both readings round `S` to the
  nearest float, ties to even, and step to the next float above when that was not exact. Every finite float
  is an integer multiple of `2^−1074`, and so is `S`. Hence `S = 0`, where both answer 0; or
  `S ≥ 2^−1074`, so neither rounds a nonzero `S` to 0. An `S` below `2^−1022` is itself a float and both
  publish it unchanged.
- **Overflow is the same.** `S` is below `3·2^1024`, a number either arithmetic holds exactly. Where it
  rounds past the largest float both conversions answer `+Inf`, whose next float is `+Inf`.

## 6. Revolve

Same recording shape; the axis must be validated non-degenerate and coplanar
with the profile plane, and the axis must not pass through the region's
INTERIOR: the region lies in one closed half-plane of the axis. Boundary
contact is allowed only through an exact axis-incidence audit. At each on-axis
point across all recorded loops, the incident walk ends MUST be exactly one
off-axis walk end and one `LineSeg` end lying ALONG the axis, from the same
loop. The off-axis walk sweeps to one pole/apex fan; the on-axis line sweeps
nothing. A second off-axis sector at that point, repeated loop incidence,
isolated endpoint tangency, missing on-axis continuation, interior curve
tangency, or crossing segment is `ErrDegenerate`, as is a region with interior
on both sides. Thus a circle kissing the axis remains a rejected self-touching
horn over a full turn when it is segmented into arcs whose shared tangent point
is a walk endpoint; segmentation cannot turn the same geometric incidence into
a pole.
**A split line on the axis.** Two on-axis `LineSeg` walks may meet at an axis
point where both run the same way. The point lies inside the axis stretch, no
wall stands there, and it needs no pole.
**A corner on the axis.** In a solid's partial turn the outer loop may also have
two off-axis walk ends at an axis point. The region's sector there keeps off the
axis line, and over less than a turn it sweeps one disc of directions about the
point, bounded by the two walls and the two caps: an ordinary corner. Over a full
turn the disc closes to a ring, the caps are gone and the two walls meet in the
point alone, and in a sheet they do so at any angle. A hole that touches the
axis touches the outer loop there. Those three pinch. A corner within the axis
frame's `SnapTol` counts as on the axis, also where it is proven clear, since the
build and the mesh read it there.
`Revolve` refuses to build them from a drawn section
(`revolveplan.Payload.RefusePinch`). A Boolean whose turned result pinches keeps
the body and its readings, and `Verify` reads it as `Suspect` with
`DiagUnprovenConnection` (`Payload.PinchedOnAxis`,
`agent-docs/verification-design.md`).
`revolvesampling.RequireAxisIncidence` runs the whole audit before a mesh and
refuses it.
A whole circle that touches the axis has no recorded corner there, so `Revolve`
cuts its record at the touching point (`revolveplan.ResolveDrawnProfile`) once the
axis audit refuses the whole circle. A circle that the audit takes stays whole. Both pieces
keep the circle's own center and radius, so they denote the drawn circle
wherever the cut parameter is rounded to: the cut states no geometry, which is
why decad picks it without a `sketch` scene.
This audit is what keeps §10's valid-by-construction claim true.
Faces: a `LineSeg` lying ON the axis emits no face at all — it sweeps a
zero-area set, and the neighboring segments' faces close the solid there;
parallel to the axis (off it) → `Cylinder`; inclined → `Cone` (an
endpoint on the axis is its apex); perpendicular → planar annulus (a disk
when it reaches the axis); `ArcSeg`/`CircleSeg` → `Torus`, or `Sphere` when
the arc's center lies on the axis — an endpoint ON the axis closes at a pole,
and an endpoint off it leaves a latitude-circle edge (a spherical band when
neither endpoint reaches the axis). The free-form segment kinds emit
`NURBSSurface` faces; `agent-docs/spline-design.md` §7 owns the variant and its
exactness, Table C the revolve reach, Table R the refusals, and §10 the revolve
increment.
Shells: a partial sweep's two caps join every wall into one shell. A full turn
has no caps, and an on-axis junction sweeps a point, never an edge, so each
RUN of a loop — its walks between two consecutive on-axis walks, or the whole
loop when it meets the axis along fewer than two — sweeps its own closed
surface and gets its own shell. A hole loop's run bounds a toroidal void. A
loop meeting the axis along k ≥ 2 walks gives k shells: the run whose two axis
ends bracket every other on-axis junction of the loop is the outer one, and
the others are voids (a hollow cylinder's meridian sweeps its skin and its
cavity wall). A surface result marks no shell void (`agent-docs/surface-design.md`
§2.2).
Each END of the sweep interval carries its own proven **angular
displacement** — how far the angle held there sits from the angle the
recorded `AngularExtent` denotes — the angular twin of the axial displacement
§5 states for extrude's swept levels. An angle the caller stated in radians
denotes itself exactly and carries zero; one stated in degrees denotes an
exact fraction of a turn, never the float `math.Pi/180` recovers, since
`units.Degree`'s own factor is a rounded approximation of that fraction; a
`FullRevolution` denotes exactly one turn. A stated sweep within `1e-12` rad of
a full turn is built closed, with no cap, so it is recorded as one turn from its
stated start (`resolveAngularExtent`). Recording the stated end instead
would describe a slit the body does not have, and readings taken from the slit
and from the closed body would not agree. And a `ToFaceAngular` stop's resolved angle has
no better claim than itself, since the record names a target face rather
than an angle, so its displacement is unbounded and every reading it feeds
keeps the magnitude envelope it always has. The pair is spelled
`revolvePayload.Phi0`/`Phi1` beside `Den`, their `revolveangle.Angle` twin
(`internal/revolveangle/denotation.go`), and the per-end displacement is
`phi0Delta`/`phi1Delta` (`AngularDelta` for whichever a reading cannot
attribute to one end). Every reading that folds a held sweep angle into a
published measurement takes it: `Bounds`, the partial-sweep cap vertices and
cap-copy seam vertices, the cap faces' own `Plane` normal, the mesh's angular
sampling, the wall survey's cap wedge, and the tolerance gate's reference
diameter. The clearance kernel reads it as one term of its per-body
displacement (`bodyGeom.delta`, `agent-docs/clearance-design.md` §2), as it reads
the prism's axial displacement.
Every junction, seam and cap vertex `buildRevolveLoop` and the chain `Revolve`
build place is bounded by ONE exact comparison per sweep end
(`revolvePayload.sweptVertex`, `revolvemesh.RevolveLift.SweptPointGap`). The
vertex is PLACED from its walk's float axis coordinates (z, ρ), which
`axisFrame.walk` re-expresses from the plane-local point in float and snaps
onto the axis inside the contact tolerance. The comparison instead starts
from the recorded plane-local point (u, v) the vertex denotes, widened by the
bound that reaches both neighbouring walks' denoted ends there (§3's rim
vertex rule; a free end's own walk-end bound), re-expresses
it about the axis anchor and direction widened by `axisInPlane`'s four
bounds, rotates it by that end's certified sine and cosine
(`revolveangle.Angle.SinCosFor`), and lifts it through the frame and the
placement, all over rational intervals with the frame and the placement as
exact leaves. The held point's distance from that enclosure therefore covers
the re-expression's rounding, a snapped radius, the axis's own anchor and
direction error at any angle, the angular displacement and the
trigonometric evaluation, and the frame lift and placement rounding. The
on-axis vertex a partial sweep shares between its two caps denotes the
recorded point at both ends and takes the larger of the two comparisons. An
end with no denotation (a `ToFaceAngular` stop) bounds its vertices at +Inf.
Every interval is a single point for an exactly resolved axis, recorded
coordinates and an exactly stated end, so an integer profile about a
coordinate axis keeps its φ = 0 cap and seam vertices `Exact`. A trimmed
chain `Revolve`'s section displacement (`sectionDelta`) is not in the vertex
bound: `Area`, `Bounds` and the tolerance gate charge it, as they do for the
prism's chain. A whole-section displacement — an offset construction's, which
`sectionWhole` marks — is: the recorded point is widened by it per component
before the comparison (`agent-docs/surface-intersection-design.md` §7.2).
The swept edges' curves are held floats with no bound of their own: a
junction `Circle3`/`Arc3` takes its centre and radius from the walk's (z, ρ)
(`revolveplan.Payload.JunctionCircle`) and a cap `Arc3` its centre from the walk's (cU, cV).
`internal/brepmodify/revolve_blend.go` matches a selected edge against `JunctionCircle` by
float identity over the same payload, so it reads the same numbers and needs
no bound. The clearance kernel reads them through `newCEdge`, and its revolve
carriers read the same walk values, so the displacement it charges for the
carriers (`clearance.RevolveCarrierResult`'s `AxisGap`,
`agent-docs/clearance-design.md` §2) is the one those edges share; they add only
the float evaluation of the centre. STEP export,
`internal/extent/angular_stop.go`'s boundary probes and `internal/stitchrecord/flux.go`'s
circle rims read the held curves as they stand.
A planar wall or cap of a straight prism's own build is proven against its record the same way
(`prismrecord.Payload.ExactFaceNormal`), since its tag frame is rounded from that record: the recorded line, exactly,
mapped through the frame and the placement and crossed with the frame's held N, and for a cap the cross of the two
mapped in-plane axes. An axis direction is read as that axis, so ordinary axis walls stay `Exact`; a frame can round a
tilted record to an exact axis, and that wall is `Approximate`. The face is found by its `PrismConstruction` token.
A wall tag takes its direction from the recorded line, not from the rounded ends of a cut
(`prismrecord.Payload.RecordedWallTag`); the BRep face view keeps that line for each wall whose ends it moves
(`breprecord.Face.WallLine`), whole lines included, and its pull survey reads the line too. A straight wall of a displaced section adds
`4e/L` to its bound (`RecordedFaceNormal`): two points of the denoted line lie within `e` of two points of the recorded
one a length `L` apart. `e` is the wall's carrier-record entry (`agent-docs/prism-boolean-design.md` Part K §3, CR2)
with `L` the recorded line, or the section displacement with `L` the wall, whichever gives less. An entry of zero adds
nothing.
Every flat or round side wall the prism, stacked prism, chain and BRep builders make also carries a
`topo.Face.NormalRecord` (`prismrecord.WallRecord`): its recorded segments, the lift and the section displacement. Its
charge is worked out when `NormalAt` asks, and no other reader sees it, so a charge refuses nothing. It covers the
rounding of the tag against the exact image of the record, and what the displacement allows. A plane takes `4e/L` as
above. A cylinder's axis may be off by `d`, which turns the normal at a point `ρ` from the axis by at most `2d/ρ`.
There `d` is the entry `e` of a carrier record, or the displacement `e` for a whole circle, or `1.5·K·e` for an arc of
sweep `s`, with `K² = 1/sin²(s/2) + 1/sin⁴(s/4)` and a sweep above a half turn read as a half turn
(`Payload.centreShift` proves it). A lift whose orthonormality defect is `e` also turns the normal by at most `e/(1−e)`.
A displacement that moves only a wall's ends charges nothing. That holds for a loop listed in
`prismrecord.Payload.ExactCarriers`, and for a BRep face that states how far its carrier is off
(`breprecord.Face.CarrierKnown`, `CarrierDelta`): zero where its source had no displacement, and the carrier record's
entry on a prism whose whole rims are blended (`breprecord.Payload.KeepCarriers`). A class-B cut and a stacked build of
undisplaced operands only cut their round walls short, so those faces state it too (`breprecord.Face.KeepCentre`). A
slanted wall of such a stack states the whole line that its operand recorded (`stackedbrep.FaceRecord.Line`), walked as
the operand's segment records it. Its direction is read from that line and never from the cut ends. A step that moves
the walls themselves, such as the erosion of a shell's cavity, drops the statement. A mesh Boolean carries the record with the
tag it keeps, a similarity scales `d`, and a merged face takes the widest charge of its members.
The outline a corner blend writes is the section its body denotes, so its section displacement does not hold the blend's
own float rounding. `Payload.Rounded` (`prismrecord.Rounding`) holds it: per line and per arc centre, how far the exact
one may be, and the same per junction (`brepmodify.blendRounding`). `e` and `d` above grow by that entry. The next blend
starts from the record. `NormalAt` alone reads it otherwise. A blend face on a BRep body or along a cap edge takes the
record of the end-face corner it is swept from (`brepEdgeRoute.cornerRounding`, in `breprecord.Face.Rounded`). A blend
whose corner has no proven rounding still builds and keeps only its receiver's record.

Every step that states a recorded wall again hands the record on:

| Step | What the restated wall takes |
|---|---|
| A line between other ends | the entry `e` of each recorded line it shares a stretch with, as `e·(1 + 2d/S)` where it reaches `d` past that line's length `S` |
| Another frame with a parallel sweep | the source curve is mapped into the frame and found there by its place, within the slack of the two maps' rounding |
| Another frame with any other sweep | every curve takes the source's largest entry, and a line `2e/S` times its own length on top |
| Union, Cut, Intersect, a union of many bodies, a split (`internal/boolupstream.CarryRounding`) | the records of all operands, each from its own frame |
| Pattern copies and joined patterns, mirror joins | the record of the source at each instance's or image's own placement |
| A shell's or a cup's offset walls (`CarryOffsetRounding`) | a line the entry of each recorded line it is parallel to, scaled to its length; an arc round a source corner `4e/sin(sweep)`; an offset arc that of its centre |
| A draft wall (`prismrecord.NewLeaningRecord`) | the turn of the line or the move of the centre it leans from |
| Copies of faces (`Stitch`, `Unstitch`, `PatchEdges`) and faces a mesh Boolean keeps | the face's own `NormalRecord` |

The flat ends of a coil, of a loft and of a mitred sweep carry a `NormalRecord` too (`topobuild.FlatEnd`). Their tag is a
plane through three rounded corners, which on a part far from the origin turns by much more than its own arithmetic. The
charge is the distance from the tag's normal to that of the plane the record puts the end in:

| End | Its recorded plane |
|---|---|
| A coil's (`coilshell.endRecord`) | the half-plane about the axis at the end's recorded turn |
| A loft's (`topobuild.PlacedFlatEnd`) | the section's frame under the placement, each held number read as it stands |
| A mitred sweep's (`sweepmitre.endRecord`) | the plane through the exact corners of one of the end's triangles |

The record also says which of that plane's two normals faces out, from how the end is built: a coil's profile moves out
of its far end, a loft's solid lies towards its other section, along a rung whose two ends are read exactly from the frames, and a mitred sweep's exact triangle is wound to face out.
The held corners never choose it, because rounding can turn them the other way round. Where the side cannot be told the
charge is 2, the distance between opposite normals. The end of a stopped thread keeps the coil's through the cut.

Every other planar face is judged by its tag alone, and its bound does not cover the step from a record to the tag: a cap
of a displaced section, a rim band of a blended cap loop and a replaced payload. A native face whose recorded direction
has no provable length is judged by its tag too.

A wall's `Face.NormalAt` bound is proven against the surface its record
DENOTES, never against its `Surface` tag. The tag is a float re-expression:
its origin and centre are placed from the walk's (z, ρ), a centre within the
contact tolerance is snapped onto the axis (a `Sphere`), a segment within the
classifier's 1e-9 slope of parallel or perpendicular is tagged a `Cylinder` or
a `Plane`, and a `Cone`'s half angle is a float `atan2` of rounded runs. The
build stores the denoted surface beside the tag (`topo.Face.Denoted`,
`surfacenormal.Revolved`, built by
`revolveaxis.DenotationInput.WallDenotation` through
`revolvemesh.RevolveLift.StraightWallNormal`/`CircularWallNormal`): a
straight wall's recorded segments, each as its exact run (dz, dρ), and a
circular wall's recorded centre, re-expressed about the axis anchor and
direction widened by `axisInPlane`'s four bounds, with the axis frame lifted
through the frame and the placement as exact leaves — the swept-vertex
comparison's leaves. `NormalAt` keeps the arm's float direction and bounds its
distance from the enclosed outward unit normal of that surface at p. A
straight wall's normal is dρ·ẑ − dz·r̂ in the axis frame, the worst over the
recorded segments a coalesced wall covers. A circular wall's normal runs from
the rotated circle's centre at p's azimuth to p. Either is carried to the
world through the cofactor matrix of the placed basis, since that basis is not
exactly orthonormal. The bound therefore covers the re-expression, the snap,
the classification, the angle and every placement rounding at once, and the
tag's own arithmetic proof is not run. It is zero where every leaf is exact and
the unit normal is a coordinate axis, so an integer profile about a coordinate
axis keeps those wall normals `Exact`. Under a whole-section displacement each
recorded leaf is widened by it per component first, so the bound holds the
surface the displaced record denotes. A plain float `atan2` was not seen to
break the tag's own bound on its own; the snapped centre, a near-parallel or
near-perpendicular segment, and a far or tilted axis do
(`apitest/revolve_normal_bound_test.go`). A partial sweep's cap carries its
denoted plane the same way (`revolveaxis.DenotationInput.CapDenotation`,
`revolvemesh.RevolveLift.CapNormal`): the plane through the recorded axis at
the angle its end's record states, with outward normal (−sin φ, cos φ) on
(E0, E1) at the end cap and its negation at the start cap, sin φ and cos φ
the denotation's own certified enclosures. Its tag is spanned from the float
axis direction through the frame's float lift, at the float sine and cosine of
the held angle, and placed in float, and its `normalBound` charges only the
angle; a tilted axis on a tilted plane, a rotation and a reflection each left
a cap farther off its record's normal than that bound. `NormalAt` proves a cap
carrying the plane against it in place of the tag arm and `normalBound`,
which then stays the figure the gates that refuse a departed face read. An
end with no denotation (a `ToFaceAngular` stop) carries none and keeps the tag
arm composed with its `normalBound`. The start cap at the exact angle zero of
an integer profile about a coordinate axis stays `Exact`. The departure is NOT
a `normalBound`: no one dimensionless figure states it for every p. `Stitch`'s
flux arms integrate the tag, so they admit a revolve face only where its tag
is exactly its denoted surface, and charge a cone's float apex
(`agent-docs/surface-design.md` §6.4).

Partial sweeps get two planar cap faces. Volume by Pappus on the §4 first moments; the solid centroid from the §4
second and mixed moments (`∫u² dA`, `∫uv dA`) — a full revolution's centroid
lies on the axis with its axial position from the mixed moment, and a partial
sweep's is closed form in the sweep angle. The centroid is lifted as
A3 + W·axial (+ the partial sweep's in-plane term), and beside the axial
coordinate's own bound and the lift's rounding at the centroid's magnitude it
charges what that lift owes the axis basis (`centroidLift.charge` in `internal/revolvemass/centroid.go`):
the anchor A3's exact frame-lift rounding, which rounds at the frame origin's
and the anchor's magnitudes rather than A3's own, and the axis's proven anchor
and direction displacement carried through A3, W, E0 and E1 at the axial and
in-plane magnitudes. Each is zero for an exactly lifted anchor and an axis
with no bound. `Area` by Pappus's first theorem
per side face — swept arc length × the sweep angle × the segment CURVE's
centroidal radius about the axis, a boundary first moment with closed forms
for `LineSeg`/`ArcSeg`/`CircleSeg` — plus the §4 region area for each partial-
sweep cap.
Every one of those readings integrates the RECORDED region while every face is
built from the SNAPPED one — `axisFrame.walk` assigns an endpoint within the
contact tolerance exactly 0 — so each carries the SNAP's own charge, and each
carries it where the reading is taken. A wall's own area takes it on the wall
LENGTH, because moving an endpoint onto the axis moves the wall's two ends apart
by at most the sum of the two discarded radial magnitudes. `Volume`, the cap
area and the centroid take it on the region integrals themselves
(`regionSnapAllow`): the snapped and recorded boundaries bound a ribbon of
radial width the discarded magnitude along each walk, so each integral moves by
at most that ribbon's area times the integrand's own proven envelope — nothing
for `∫dA`, the walk's radial envelope for `∫ρ dA`, and a radial beside an axial
one for `∫zρ dA`, all read in AXIS coordinates so a profile far down the axis
pays its large `|z|` only where `z` appears. Every one of those charges is
exactly zero for a profile whose on-axis endpoints already sit on the axis,
which is what leaves an ordinary axis-incident revolve as `Exact` as before.
A payload whose record sits within a proven `sectionDelta` of the meridian it
denotes charges that distance beside the snap, into the same three readings
and the region's own area (`agent-docs/surface-intersection-design.md` §7.2).
Every one of those readings is taken in plane coordinates and takes §5.1's
frame charge (`revolvePayload.frameCharge`), over the map L = B·[U V U×V]: the
third column is the exact cross product, because the sweep's own E1 = W × E0
is one and the swept-vertex comparison reads it so. Every wall's and cap's
area, in `Revolve` over a profile and over a chain alike, and every latitude, junction-arc
and cap-edge length widen by e, and `Volume` by ||det L| − 1|. The centroid
lift A3 + W·axial (+ the in-plane term) is L applied to the plane-coordinate
centroid, so it takes no charge. The tilted plane of §5.1 reads
a nonzero det L − 1 here. `MassProperties` reads the exact image under the
same L (`agent-docs/multibody-dynamics-design.md` §8.6).
`Bounds` from per-face analytic extremes: each face's radial
extreme about the axis (a cylinder's radius, a cone's two end radii, a
torus/sphere's center distance ± minor/radius) and axial range, with a
partial sweep's angular interval deciding which cardinal directions are
reached — the same extreme analysis extrude uses, in cylindrical coordinates.
`Bounds` is `Exact` only where every one of those extremes is proven exactly
representable; a sweep amplitude no `float64` holds, a boundary extreme a
computed arc radius or a computed walk endpoint carries, the boundary scan's own
`gu·u + gv·v` arithmetic, the axis frame or
the placement's own rounding, or the reading's own summation of those terms
into a published endpoint, publishes the proven bound its own arithmetic
derives instead. The scan's arithmetic is charged apart from the extremes it
reads, at the SECTION's own coordinate envelope: a placement makes both
coefficients non-trivial, so multiplying them by a section coordinate rounds
even where every candidate position is a value the record states verbatim and
the extremes' own term is zero. No other term in the reading scales with that
magnitude, and it is zero wherever one coefficient is zero and the other is `0`
or `±1`, which is the axis-aligned unplaced case. The axis frame contributes
four terms. The first is its
resolved direction and anchor's own proven displacement (`axisInPlane`'s
`dUBound`/`dVBound`/`aUBound`/`aVBound`, already folded into the region's
moments by `revolvemass.AxisMoments`, and now into `Bounds` and the meridian
minimum-radius survey the same way), and each of those four is the ROUNDING
its own evaluation committed, proven over the rationals — never a magnitude
envelope over the value it bounds, which for an anchor would grow with the
axis's distance from the frame origin while the projection's own error stayed
zero. The second is, like the placement, the rounding `xform.Apply`/
`xform.ApplyDir` commit whenever the frame is not axis-aligned or the
placement is not the identity. The third is the extreme reading's OWN anchor
shift — the products and the subtraction that carry a plane-local extreme into
axis coordinates — which rounds at the anchor's magnitude rather than the
section's, so a far-offset axis rounds here even where the boundary scan
reports zero. The fourth is the float sweep basis itself: the coefficients
are read off the held A3, W, E0 and E1 (`RevolveLift.Basis`), while the record
denotes the basis built from the exact frame and axis leaves with E1 the exact
cross product, so `RevolveLift.BasisRound`'s four exact L1 gaps are charged at
the rates the coefficients move the extreme (`revolveaxis.FrameRoundAllow`).
The frame's departure from orthonormal enters the box through these
coefficients alone (§5.1). The endpoint summation is charged separately from all four,
since a pure translation leaves all four coefficients exactly right and rounds
only when they are added. Every one of these terms is zero for an axis-aligned,
unplaced revolve whose anchor projects and shifts exactly, which keeps the
ordinary revolve's box Exact as before.
A walk endpoint is a computed one
wherever the record does not state it: a trimmed line's or arc's own bound, and
every circle's, is evaluated rather than read, and the bound it carries is the
per-component gap from a certified enclosure of the point the record denotes.
That bound belongs to the directional extent reading itself,
not to the box, because a body-relative stop reads the same extent (§5) and
must see the same uncertainty rather than an exact coordinate. All mass results
carry the §4 numerical bounds.

## 7. Selectors

Resolution is a filter pipeline over the live body's topology: gather
(`Body.Edges()`/`Faces()`), apply each predicate as a pure function of the
analytic data (`Edge.IsConvex`, `Curve`/`Surface` variants, lengths, normals),
then enforce cardinality (`Exactly`/`AtLeast`; `ErrCardinality` at zero when
asserted, else `ErrNoMatch` — core §12 precedence). Predicates on a `Faceted`
body read the facet data the body holds; a predicate that needs analytic
identity a faceted face no longer has (e.g. `Cylindrical()`) simply does not
match it — matching is decided on what the face IS, never guessed from what
it approximates. Queries and predicates are recordable values (core §6.2);
resolution happens at feature-call time and at re-evaluation identically,
because provenance roles are stable (§3).

## 8. Document state and re-evaluation

`Document` owns the live body set, a private monotonic producer identity used for topology provenance, and successful public operation records. Its node (`topo.Document`) holds the live set and counters; root publishes records under the same membership lock. Builders mint level and curve identities through it (`MintLevel`, `MintCurve`). Every feature call validates live inputs, evaluates geometry without mutation, and commits only after success. Commit retires consumed bodies, registers the result, advances the producer identity and publishes its operation record atomically. Cancellation and every other failure leave the live body set, producer identity and operation history unchanged. A failed build may have advanced the level and curve counters; they only increase, so no identity is reused, and an identity a failed build minted appears on no committed body.

The mesh-built `Cut` may also carry a strict-containment Volume certificate. When
the source-derived subtraction agrees with the ordinary mesh interval and has a
strictly smaller bound, `Body.Volume` and `Verify` use the source reading. The
certificate retains bounded source readings and proof values, not topology or
document handles. It does not change the mesh, its bounds, closure, orientation,
or occupied-volume proof. See `agent-docs/operation-history-design.md` for its
admission and interval rules.

`Remove` is commit's retire step with no feature around it: it gates the body exactly as
`requireLive` does, retires it, and registers nothing, so the producer identity does not advance.
The live body set (the node's `LiveSet`) sits behind the document node's own lock (`LiveMu`).
`commitOperation*` helpers and `Remove` change it under that lock, and every reader —
`Bodies`, `Verify`, `VerifyMotion`, the `ThroughAll` stop scan and the liveness gates, all through
the node's `IsLive` and `Live` — reads it under the same lock, and a reader that walks the set walks
its own snapshot. Only root writes the set and the producer counter, and only root takes the write
lock: `TestR7fef5b3fe386f656` fails on an internal package that writes `LiveSet`,
`NextProducer`, `NextLevel` or `NextCurve` or locks `LiveMu` for writing, and the counters' own
increments live in `MintLevel` and `MintCurve`. That is what lets a `Remove` run beside a `Verify`. The lock guards the set alone: the identity counters and a
feature's check-then-commit are still unguarded, which is why the document as a whole stays unsafe
for concurrent mutation (core §12).

The root uses `bodyIdentityNode` for registration, containers and liveness. The geometry adapter,
`bodyNode`, checks that the instance's shape is complete before a geometry reader receives it.
Both adapters return the same node for an eagerly built body. The root reads `Payload` and
`Lumps` through `ReadPayload` and `ReadLumps`. `TestRf32c15e940f4f82e/root_readers` checks
those field reads in source.

Every payload implements `topo.Payload`, and the body node holds it
(`Payload`). `Placed` takes the builder environment `topo.Env` (the document
node, which mints level and curve identities and owns the result, the
producer the result's roles are minted under, and the node allocator `Alloc`)
and returns a body node; it never commits. `Transform`, `Copy`, a pattern
instance and a motion check reach it through `placePayload`
(`topology_handles.go`), which builds the environment (`envOf`) and maps the
node back to its handle (`bodyResult`); the caller commits. A builder in an
internal package links nodes only and allocates every node through
`env.Alloc`: root's `handleAlloc` returns the node of a freshly born handle,
so each node's `Owner` is set before the builder stores a pointer to it, and
internal unit tests allocate bare nodes (`topotest.Alloc`). `prismPayload` is
an alias of `prismrecord.Payload`: its `Placed` sets `Xform` on its own value
copy and runs `prismrecord.Build`, which every other root caller of the prism
builder calls through `envOf` too. `stackedPrismPayload` is an alias of
`stackedrecord.Payload` in the same way: its `Placed` runs `stackedrecord.Build`
under the payload's own plan. `cupPayload` is an alias of `cupwall.Payload`:
its `Placed` runs `cupwall.Build`, which builds through `stackedrecord.Build`
under the cup's own `stackedrecord.Plan`. `chainPayload` is an alias of `chainrecord.Payload`
likewise: its `Placed` runs `chainrecord.Build`. `patchPayload` and `bodyPatchPayload`
are aliases of `patchchain.Payload` and `patchchain.BodyPayload`: their `Placed` runs
`patchchain.Build` and `patchchain.BuildBody`. `revolvePayload` and
`chainRevolvePayload` are aliases of `revolveplan.Payload` and
`revolveplan.ChainPayload`: their `Placed` runs `revolveplan.Build` and
`revolveplan.BuildChain`. `mitredSweepPayload` is an alias of
`sweepmitre.Payload`: its `Placed` runs `sweepmitre.Build`. `coilPayload` is an alias of
`coilshell.Payload`: its `Placed` runs `coilshell.BuildBody`. `loftPayload` and
`chainLoftPayload` are aliases of `loftrecord.Payload` and `loftrecord.ChainPayload`:
their `Placed` runs `loftrecord.Build` and `loftrecord.BuildChain`. `capBlendPayload` is an alias of
`capblend.Payload`: its `Placed` runs `capblend.Build`. `brepPayload` is an
alias of `breprecord.Payload`: its `Placed` runs `breprecord.Build`. `twistedSweepPayload` and
`compositeTwistedSweepPayload` are aliases of `twistsweep.Payload` and `twistsweep.CompositePayload`:
their `Placed` runs `twistsweep.Eval`. `draftPayload` and `twoSidedDraftPayload` are aliases of
`draftrecord.Payload` and `draftrecord.TwoSidedPayload`: their `Placed` runs `draftrecord.Build` and
`draftrecord.BuildTwoSided`. `sweepPayload` and `chainSweepPayload` are aliases of `sweeprecord.Payload` and
`sweeprecord.ChainPayload`: their `Placed` rebuilds the one-span reduction and runs a `sweeprecord` finishing
step; a profile composite replays its spans and a chain composite refuses. `stitchPayload` and
`unstitchPayload` are aliases of `stitchrecord.Payload` and `stitchrecord.UnstitchPayload`: their `Placed`
runs `stitchrecord.Build` and `stitchrecord.BuildUnstitchFace`. `facetedPayload` is an alias of
`facetedrecord.Payload` (`facetGroup` of `facetedrecord.Group`, and each faceted source record of its
`facetedrecord` type): its `Placed` runs `PlacedWith`, which places the held mesh and runs
`facetedrecord.Build`. `facetedrecord.BuildWithProof` runs `facetedrecord.AssembleBody` over the held mesh
and its source groups, then stores the payload with the returned diameter and facet-to-face map on the
body. Every root payload name is such an alias; no payload type is declared in the root package.

`Transform` and `Copy` pass the caller's context through payload re-evaluation.
Faceted placement polls that context while transforming vertices, auditing and
rebuilding topology, and recomputing measurements.
An ordinary `Transform` can use its source body's published facet-to-face
map as source-patch labels when placement keeps the identical immutable
triangle and source-group arrays. Assembly creates one face per connected
source patch, so the map preserves patch membership at each triangle ordinal
even when the published face numbers differ from the patch numbers. Assembly
charges the original patch walk and constructs fresh faces and shells after
the placed mesh's audit. Copies, reflections, and placements without matching
arrays discover patches with the original walk.
For a faceted payload, the stored binary64 placement basis is read as an
exact rational map. Its certified length stretch multiplies every old vertex
bound; its determinant charge multiplies the old occupied-volume gap. The
placed held vertices' coordinate-box diagonal plus twice their new boundary
bound supplies the centroid's diameter after vertex rounding. Area
slack gains the old slack's stretch, twice the held mesh area's stretch to
cover different true and held tangent planes, and each rounded facet's area
allowance. Each held vertex starts at the nearest float to its exact rational
image under that map, before the embedding check can move it to another
corner of the image's float box. Vertex rounding and a swept-volume allowance
are added after the exact map. A non-finite bound refuses the placement.
A faceted copy made with `CopyRotation` instead denotes an exactly
orthogonal rational rotation `Q` with translation `t`, recorded at Copy time.
The evaluator first places held vertices by the same float basis. Each vertex pays
`|Q - D|` times its largest coordinate plus `|t - t_D|` in place of the length
stretch and determinant charge, because `Q` keeps length, area and volume.
If this rounded mesh folds, the evaluator rounds the exact images `Q*v + t`
directly and checks embedding again. Each vertex then pays its measured
rounding and any embedding correction against that exact image. The
group centroids are re-derived as `Q*c + t` in rational arithmetic with no
stretch charge. Every record that describes the float placement instead of `Q`
is dropped: every group denoted patch, every non-retained group surface tag,
every `CapRecord` but a fixed plane's, `PointSection`,
`PointPlane`, `PointSimilarity`, the point-plane cap displacement,
`RevolveLoftSector` and `LoftMirrorCopy`. The cap-role provenance of a loft
mirror join is a separate record, so each exact copy still mints both outer-cap
roles under its own identity. A retained group tag stays as a float image with a
charged bound; a retained plane with a zero `NormalBound` that `Q` maps onto
itself keeps its tag, `CapRecord` and axial bound exactly (mirror-pattern §4.4). The zero-bound exact source mesh survives only an
exactly identity record. The copy lineage keeps the rotation only for a copy
made directly from the source's own payload; `Transform` and a copy of a copy
record none. A direct exact-rotation Copy of an admitted contained Cut also
attaches `ExactCopyMoments`, which the faceted mass reader transports and
compares against the audited mesh. Later placements and rewrites drop it.
Every exact placement sets the payload's `ExactPlaced` mark, and
every later placement, `Copy`, `Transform` and `ScaledAt` keeps it. The motion
checks (`VerifyMotion`, `VerifyLinkage`) refuse to re-place a marked mover with
`ErrUnsupported`, because their pose deviation model does not describe a
re-placed `Q*S + t`.
When a zero-bound faceted Boolean undergoes translation-only placement, its
payload also carries the original exact mesh beside the rebuilt held mesh.
The contact reader may use that source to prove an exact support plane after
checking the placed vertices against their published displacement bound.
A rotated placement and a Boolean with inherited positive error carry no such
source certificate.

`Transform` maps analytic geometry exactly in EXACT arithmetic — every
v1 surface variant maps to itself under an isometry (plane→plane,
cylinder→cylinder, …), with `IsReflection` flipping face orientation handling
— but the FLOAT evaluation of the frame lift and the isometry rounds wherever
the frame is not axis-aligned, the placement is not the identity, or the
frame origin and a coordinate do not add exactly. The held placement basis
is itself orthonormal only to rounding, so a placed body's volume, area and
length readings also take §5.1's map charge. Every reading built from
`xform.Apply`/`xform.ApplyDir` therefore carries that rounding as its own
proven displacement rather than reading the placed coordinate as an exact
leaf: `prismPayload`/`capBlendPayload`'s `Bounds` (§5) and
`revolvePayload`'s (§6) each charge it, composed outward with whatever other
displacement the same reading already carries — and beside it each charges the
rounding of its OWN recombination of the placed terms into a published
coordinate, which a pure translation commits even where the isometry's float
evaluation rounded nothing. `Vertex.Position` takes the identical charge for
every rim, junction and cap-level vertex `prismPayload`, `revolvePayload` and
`capBlendPayload` place, measured exactly per vertex (`ExactFrameLiftRound`,
`RevolveLift.SweptPointGap`; §5, §6): a vertex sits at a plane-local
coordinate lifted through the payload's own frame and then its placement, the
same two-step map `Bounds` reads, so a tilted frame or an origin the
coordinate does not add to exactly rounds it under the identity placement
exactly as it rounds a box extreme — the one difference from `Bounds` being
that a vertex takes no separate final-summation charge, since its exact
measurement already includes the placement's own sums. The clearance kernel's
carriers take the same per-point measurement for every recorded anchor they
lift (`clearance.CFace.LiftRound`, folded into `bodyGeom.delta`).
A DIRECTION carries no origin and no translation, so the directions every
`dir`-style construction builds keep `proofbound.DirRoundAllow`'s magnitude
charge, zero exactly for an axis-aligned frame under the identity placement.

A placement changes the MOTION and nothing else, so a prism's re-evaluation
reuses the plane-local walk resolution the original build published rather than
resolving the same section again. `prismPayload` carries a private
`*momentinput.ProfileWalks` (`Walks`) for its own record; `prismrecord.Build` publishes the set it
resolved onto the body it just built, and `Placed` — the one path that carries a
payload forward unchanged but for `Xform` — hands it back to the next build.
What makes it sound is that a walk holds nothing placement-dependent: `walkOf`
answers in the section's own (u, v), and the frame, the placement and the
reflection's orientation and winding corrections are all applied by consumers
DOWNSTREAM of it. So a reflected copy still runs every correction it always ran;
the arc-length bracketing and completed plane-local moment integration are reused.

`ProfileWalks` also owns the successful integration at its recorded moment order
and a deep copy of the source record as that result's identity key. A matching
record and order return owned copies of all rational fields; a changed record,
different order, or absent result integrates normally. A read of a record whose
walks charged work runs the original field validation and charges first. A record
of lines, arcs and circles charges nothing and passed that validation when it was
integrated, so its read runs no second one. Publishing a result creates
a new snapshot; existing walk caches are never mutated. This preserves concurrent
placement reads, work-limit failures and their metadata, and source-array edits
cannot silently change the cached result's key.

Extrude and Revolve integrate a line, circle and arc record once. The recorded-area check
(`momentinput.Profile.FalsifyRecordedAreaKeeping`) integrates to the order the build reads and hands the result over
in a `ProfileWalks`. It refuses what the area check alone refuses: a higher moment that overflows is not its concern.
A free-form record keeps two integrations, because each one's work charge counts against the ceiling.
A path Sweep with a straight span (`sweepbuild.Profile`) integrates to first order in the same check and hands every
straight span that result, so a run of spans integrates one outline once.

A tessellation reads the same published set. `tessellateContext`'s prism arm
chords the very loops the build resolved, so it replays the recorded charge onto
its own counter and hands the walks to `tessellation.ChordLoop`, which reads them exactly as
`prismrecord.BuildLoopSidesAs` does. It is where the resolution dominates: chording a
free-form section would otherwise spend almost all of its time in the
arc-length bracket under `walkOf`, while the chording itself — `chainStations`
over the Bézier chain the walk already holds — is cheap.

Reuse is decided by the record, never by the caller. `momentinput.ProfileWalks.Reusable`
admits a set only when it was resolved from a bit-identical `ProfileRecord`
(`Matches`, compared by float BITS) and measured its own work charge, and every
other payload — a plain extrude, a modify op's rewritten section, a boolean
result, a cup's derived region — carries none and resolves as before. A record
that changed in any way, including a rescale or a gained hole, is a different
record and resolves afresh. The reader is still CHARGED what the resolution
cost (`agent-docs/spline-design.md` §5.2), so the free-form work ceiling refuses the
same records it always refused, with the same error.

A stacked record, a cup's included, keeps each region's first-order integrals and each patch loop's area from its
build (`internal/stackedrecord`), so a placed copy reads them instead of integrating again. A reading is found by the
float bits of every segment it came from, so a changed section integrates its own. Only loops of lines, arcs and
circles are kept, which charge no free-form work. A blind replay build keeps and reads nothing.

Feature tests cover every example model and operation. Repeated construction
preserves live-body order and provenance roles. Later evaluators may build a
different topology split but must preserve role/query meaning.

### Positive uniform scale of a prism, stack, solid Revolve, or faceted solid

#### Exact record

`ScaledAt` first tries the image as a record of the source's own kind, with no
mesh (`internal/exactscale`, `exact_scale.go`). The source is a solid
`prismPayload`, `brepPayload` or `revolvePayload` that holds one shape. The map is
`x -> anchor + s*(x - anchor)`: each frame origin takes the whole map, and each
plane-local coordinate and level is multiplied by `s`. Every one of these
operations must be exact in floats. One inexact number refuses the whole record,
and the faceted image below answers. A placed source keeps its rotation: each
frame origin is multiplied by `s`, and the translation `t` becomes
`anchor + s*(t - anchor)`.

| Source | Admitted |
|---|---|
| prism | no section or level displacement, no blend or carrier record, whole lines, circles and arcs with at least one circle or arc |
| BRep | no displacement, carrier, blend face, loop band, shell record, stack or slab record, with at least one curved wall or curved face boundary |
| Revolve | complete or partial, no section displacement or carrier record, whole lines, circles and arcs, an axis with no bound, snap or allowance |

A Revolve's axis is resolved again on the scaled section, because the distance
within which an end counts as on the axis does not scale with it. The record is
refused where the side, the axis, a wall kind, or whether an end or a circle's
centre lies on the axis differs.

A section or BRep of lines alone takes the faceted image: its held vertices can
carry no bound, and `Stretch`, `MoveFace`, `Offset` and the orthogonal Shell
accept such a mesh and refuse a record.

Each face of the image carries the roles of the source face it is the image of,
as `Upstream` roles keyed by its own role names, so a source role selects it and
a later `Transform` or `Copy` keeps it. The volume, the centroid and the surface area
are the source's, carried through the map, where they are tighter (`heldmass.ScaledFrom`).

##### Kept mesh

The image of a Revolve, and of a placed prism or BRep, keeps the recipe of the
faceted image below beside its record (`Body.spare`, `cutShape.booleans`). It is
built at the first operation that reads it, and it follows `Transform` and `Copy`.

| Reader | Shape read |
|---|---|
| `Union`, `Cut`, `Intersect`, `IntersectionVolume` | mesh |
| `Verify`'s pair work | mesh |
| `PatternCopies`, `Patterned`, `MirroredJoin` | mesh, by the run on meshes (prism-boolean Part G §3) |
| a `ScaledAt` that cannot stay exact | mesh |
| a command the record refuses as `ErrUnsupported` | mesh, by the run on meshes |
| every other reader | record |

Where a command refuses the record and then the mesh, the mesh's refusal is
returned. A second exact scale scales the kept mesh. A placed prism or BRep that
already holds a mesh recipe of another route takes the faceted image.

The image of an unplaced prism or BRep keeps no mesh. It answers as a body built at its size does. Two answers therefore differ
from a faceted image of the same source. A `Cut` of the image by a solid that
coincides with it is `ErrBooleanFailed`, because the result is empty.
`IntersectionVolume` of the image and a solid that only touches one of its flat
faces is `ErrBooleanFailed`, because the two share no material. This holds for a
prism image and for a BRep image, such as a scaled box with a side bore.

#### Faceted image

`ScaledAt` admits a solid `prismPayload` whose outer and hole loops contain
only whole `LineSeg`, `CircleSeg`, and `ArcSeg` records and whose section
carries zero displacement. A `CircleSeg` fills its loop alone.
Rigid placement of such a prism is admitted. The source prism's
`Tessellate(VerifyAll)` result must report both boundary and occupied-volume
proofs. A prism with a displaced section and a valid carrier record is admitted too, trimmed segments included. It
is held as a displaced BRep is (`roundScaleSource`), whose mesh charges the displacement. A sheet, other curve kind,
any other trimmed segment or displaced section, and an incomplete source proof return
`ErrUnsupported`.

An end level may carry a displacement, as on a copy that `PatternCopies` turns on a tilted frame. The source mesh
charges it in its face, vertex and occupied-volume bounds, which the similarity scales. Each cap group gives up its
cap record and states the displacement times the factor (`facetedrecord.KeepLevelCharges`), so no scaled cap reads as
an exact plane.

An all-line source uses a 0.1 mm tessellation chord. A source with a circle or
arc uses `nextafter(0.001/max(1, factor), 0)` mm. Where the source mesh refuses
that chord as `ErrUnsupported`, as a body too large for the per-walk chord limit
does, it uses `nextafter(0.05/max(1, factor), 0)` mm instead. Both targets leave
room for source chording after scale and held-vertex rounding; an unrepresentable
target refuses. A later scale of the faceted result does not rechord it, so a
caller may need a tolerance above the accumulated `Mesh.Bound()`.

The verified source mesh already has shared-edge, closed and embedded topology.
A positive similarity preserves its exact topology. `facetedrecord.ScaleImage`
admits the source and builds the image payload; it calls `facetproof.ScaleMesh`,
which maps every held vertex through an exact rational similarity, audits the rounded
image for embedding, multiplies each source vertex displacement by the scale
(including each circular face's chord departure derived from its source bound),
and adds the image's rounding. It multiplies the source area allowance by the
scale squared and the occupied-volume difference by the scale cubed, then
charges the rounded boundary's area and swept volume. `facetedrecord.Build`
audits the image's topology and rebuilds bounded volume and area readings.
The centroid's diameter allowance takes the larger of the scaled source
diameter and the rounded image's held coordinate-box diagonal plus twice
its mesh displacement. This includes any vertex movement in the image.
The source-face groups keep their origin roles; each planar frame's origin is
scaled around the caller's anchor. Every source class of this section keeps the
surface of each face: `certifiedScaleSource` gives its group the tag and the
charges a mesh Boolean copies from that face (`booleaneval.FaceGroups`), and the
similarity maps the tag (`agent-docs/modify-design.md` Part M §7). The result is
not a new `prismPayload`.

A solid `revolvePayload`, complete or partial, takes the same transfer after
its own `Tessellate(VerifyAll)` proves boundary and occupied volume. A nonzero
`SectionDelta` is inside that proof: the mesher takes it out of the chord budget
and adds it to every face bound, and adds `SectionAreaAllow` to the area slack
and `SectionVolumeAllow` to the occupied-volume bound. That tessellation's
facet-pair contact audit supplies the
embedding evidence for the held mesh. The source mesh's occupied-volume bound
already covers the partial sweep, and the image multiplies it by the factor
cubed. A meridian of straight lines with no displacement tries
`nextafter(0.001/max(1, factor), 0)` mm
first, so the area bound of its image stays within `Verify`'s default tolerance
at ordinary sizes. It does so only where the rounding of the moved coordinates,
`2⁻⁵¹` of their size, is at most `2⁻¹⁰` of the scaled chord: past that the
rounding could fold facets the coarser mesh keeps apart. If the source mesh or
the image refuses the finer chord, `ScaledAt` takes the one every other meridian
takes, `nextafter(0.05/max(1, factor), 0)` mm. `Verify` runs the crossing check
of either image. A meridian with an arc takes that chord alone: the fine one asks
for far more facets there and still leaves the area bound beyond that tolerance. The mesh
keeps each source face's origin roles and its surface, including the one face of
a whole ball or ring, which has no edge or loop. The faceted topology builder admits a face without a loop only where its
facets are one closed, edge-connected patch that no plane carries. A body may
hold several, beside faces with edges: a ball joined to a box it does not touch
stays one face. `Verify` accepts such a face on any faceted record; whether
faces meet or cross is read by the crossing check. That face has zero rim perimeter;
the source mesh's proved `areaSlack`, scaled by the factor squared, covers its
curved area difference without a rim term. A sheet Revolve, and any
source without complete mesh proofs, refuses
without retiring the source.

The tessellator of a solid stack or BRep may join three corners of one line in a
cap, and far from the origin their rounding folds that facet. Such a source with
a round wall or a displacement splits that facet away before it is scaled
(`facetedrecord.SplitFlat`), moves no corner and charges the split to the vertex
bounds, the area and the volume.

The faceted payload marks this source class so a later `Transform`, `Copy` or
`ScaledAt` can repeat the proof from its held mesh and bounds.
Booleans and modify rewrites do not inherit that source marker. A failed
embedding, non-finite bound or canceled context returns without retiring the
receiver.

A solid `brepPayload` with a round wall or a displaced corner, and no blend face,
loop band or shell band (`breprecord.Payload.ScaleSource`), takes the same
transfer. So does a solid `stackedPrismPayload` with a round wall or a displacement
(`stackedrecord.Payload.StraightAndExact`). Its `Tessellate(VerifyAll)` charges the
displacement and each chord in the face bounds. The chord is one quarter of the
one a Boolean of the body with itself would use, no finer than the body's own
floor. The volume and centroid do not depend on it, and a later Boolean charges the chords near its cut
alone, so it serves the area and the wall readings. A refusal at that chord is the operation's refusal, with no second
try. The operation runs no crossing audit on the held mesh: the image carries it as an unrun check, and `Verify` runs
it (`agent-docs/command-api-design.md` §3.1). The image keeps where the source mesh's volume error lies (`agent-
docs/tessellation-design.md` §2.1).

Any `brepPayload` source also publishes a volume: the image denotes the similar set, so its volume is the
source's volume times the factor cubed. `heldmass.ScaledFrom` takes that reading
where it is tighter than the mesh's, and refuses where the two disagree (§9,
"Mass from the operands"). It takes the surface area the same way, times the
factor squared: value and bound are multiplied exactly and the bound is rounded up.

An exact line-only `stackedPrismPayload`, or an A1 `brepPayload` that keeps its
stack, takes this transfer when it is a solid with zero section and level
displacements. This BRep also needs line-only planar and swept faces, no blend or
shell band, and zero side-line split displacement. The source's own
`Tessellate(VerifyAll)` must supply the complete boundary and occupied-volume
proof at 0.1 mm. An exact facet-pair audit checks the held mesh for contact
before `facetproof.ScaleMesh` maps its vertices. The image keeps each source
face's origin roles and tag. It becomes `facetedPayload`, so later
structural stack and BRep operations do not read its old, unscaled records.
The source remains live if any authentication, mesh proof or similarity fails.

The generic mesh `Union`, `Cut`, and `Intersect` also mark their faceted result
after the exact-predicate topology audit and occupied-volume reading succeed.
Their payload stores the stitched triangles, per-vertex boundary bounds,
occupied-volume difference, area slack, source-group ids and original face
roles. Before scale, `facetedrecord.CertifiedFacetedSimilaritySource` requires
a solid result, finite nonnegative proof terms, one bound per vertex, one valid
source group and built face id per triangle, and a mesh bound at least as large
as every facet's vertex bound. It refuses a source group without an origin
role. `facetproof.ScaleMesh` then applies the same rational similarity,
embedding audit and area/volume charges to the Boolean mesh. A retained
`Plane`, `Cylinder`, `Cone`, `Sphere` or `Torus` tag keeps its similar image
(`agent-docs/modify-design.md` Part M §7), with the surface it denotes. An
unretained curved tag reads `Faceted`: it has no
similarity image here, and `Faceted` claims less than the source tag did. The scaled
result carries source-face roles and its plane tags, but drops
structural Boolean records whose original coordinates would no longer name
the scaled body. A rigid placement and another positive scale can repeat this
proof; a failed source gate, embedding audit or build leaves the receiver live.

Every other faceted solid has no similarity mark: a `LoftSections` or
`LoftFromPoint` result, `LoftFaces`, a structural join, a `Fillet` or `Chamfer`
of a mesh Boolean result that keeps its retained tags (`internal/retainedblend`),
any other modify rewrite that rebuilds a faceted record, and the images of
these under placement or scale. `ScaledAt` certifies such a
source when it is called. It runs the same `CertifiedFacetedSimilaritySource`
field checks, then `massmoment.AuditMesh` over the held mesh: shell closure and
orientation, vertex links, and the exact facet-pair crossing audit
(`loftmesh.LoftCrossingAudit`) unless the producer recorded `ContactAudited`.
These checks only refuse. The proof terms they read are the ones every
faceted reading already trusts: `Restate` publishes them as a complete
boundary and occupied-volume proof, and a Boolean takes them as an operand
proof. The audit supplies the embedded source mesh that `ScaleMesh` assumes.
The image then takes the transfer above. Plane tags and retained `Cylinder`,
`Cone`, `Sphere` and `Torus` tags scale to their similar images, so a retained
blend's cylinders and tori keep their kind with scaled radii. An
unretained curved tag reads `Faceted`.
Every structural source record is dropped, including a point loft's
`PointSection` and any point-plane record that is not a Split slab's. A sheet
has no faceted record, so it does not reach this path. A failed shell,
orientation or vertex-link audit refuses. When the producer did not record
`ContactAudited`, the crossing audit also refuses a mesh above
`loftmesh.MaxLoftAuditTriangles` (65,528) triangles or above its pair-test
ceiling, so those ceilings bound its work. A failed field check or audit
leaves the receiver live.

## 9. The boolean — where exactness dies, and how

Internal bounded pair-chord reading accepts prism and faceted payloads on one shared trial meter.
It refuses other payloads until a metered resolver exists.

`agent-docs/prism-boolean-design.md` owns the analytic reduction
`performBoolean` dispatches, ahead of the tessellation path below, for
co-directional prism pairs on one plane or on shared-axis offset planes:
`Union`'s select-all/merge/chain path and
`Cut`/`Intersect`'s clean-nesting structural match. `Verify`'s own interference
evaluation (below) dispatches that same reduction for intersection through
`booleandispatch.AnalyticIntersect`, a read-only twin that builds the admitted payload
and never commits, so it consumes neither operand. `evaluateBoolean` remains
this section's mesh path: a pair neither dispatch admits falls back to it
unchanged, as does every other operation.

**Interference evaluation MUST be read-only; committing a public boolean stays
a wrapper.** One internal `evaluateBoolean(ctx, op, a, b)` runs tessellation, exact-predicate
classification, cutting, stitching, bound composition, and the rational volume
integral. It never advances provenance, retires an operand, or registers a body.
`Union` / `Cut` / `Intersect`
gate their operands, pass the caller context through evaluation and faceted-body
construction, then commit the step atomically. `Verify`
passes its own context to the read-only analytic intersection twin first, and
to this same mesh evaluator for a pair that twin does not admit; it consumes
only a bounded intersection volume from whichever path answers, never calls
public `Intersect`, and never builds a transient document body
(`agent-docs/interference-design.md` §5, §5.2).

Expected geometric non-results — empty held intersection, an undecidable
contact arrangement, and `ErrUnsupported` staging — are private typed outcomes:
the public wrapper maps them to its existing errors, while `Verify` maps them to
an undecided pair. An invariant failure in source mapping, closure, orientation,
or exact classification remains an error from `Verify`; it is never hidden as
`Suspect`. The shared evaluator checks `ctx` at phase boundaries and at bounded
work intervals inside quadratic/refinement loops, as interference §7 specifies.

- **Tessellate both operands** with an evaluator-internal chord tolerance —
  a documented default derived from the pair's own diameter, raised past either
  operand's own section displacement, which no mesh of that operand can go
  below (`agent-docs/prism-boolean-design.md` §7, tessellation §5), and past a coil's,
  mitred sweep's, or twisted sweep's held `delta`, or a certified
  `LoftFaces` result's held `MeshBound`, which coarsens the partner's mesh but
  leaves its published bounds proven (`agent-docs/faceted-vertex-bounds-design.md`
  §5). An operand that
  restates a held mesh (a boolean result, coil, mitred sweep, or twisted sweep)
  is asked at that
  tolerance raised to its own held floor, which its restatement always meets,
  so the request never refuses; which of its facets the pair may cut is the
  rim bullet's gate below (`agent-docs/faceted-vertex-bounds-design.md` §5). A pair the gate
  refuses is retried from the source bodies of its chain when the chain regroup applies, and a refused
  `Union` is then rebuilt from its recorded `Union` history with rim splitting on
  (`agent-docs/prism-boolean-design.md` Part R, "Rim-split rebuild"). A route that moves accepted geometry
  MUST record an `opdiagnostic.Record` with a `Change` mechanism, because the regroup
  reads that field to tell a result that denotes its operation exactly from one that does not.
  `Verify`'s read-only intersection instead meshes each other body once per
  call, at the least tolerance any of its candidate pairs derives
  (`agent-docs/interference-design.md` §5.3). The booleans of core §8 expose no
  tolerance parameter, on purpose. What IS caller-visible
  is the proven bound the output carries: the tolerance's whole effect
  surfaces as `Bound`/`Exactness`, judged by the caller's `WithTolerance` at
  Verify. The machinery and its payload staging are
  `agent-docs/tessellation-design.md`'s: every mesh carries a two-sided boundary
  bound, source faces, and area slack. A boolean-admissible mesh additionally
  carries a proven occupied-volume symmetric-difference allowance. Export
  needs the boundary proof; a boolean rejects an operand that does not carry
  the occupied-volume proof. `internal/booloperand/` reads these per-operand
  answers from the operand's own record: its share of the pair tolerance, its
  held floor, and the payload-class precheck that refuses an operand with no
  occupied-volume proof before it is meshed.
- **Seam stations.** In a `Union` whose first operand is a prism and whose second
  holds a mesh, the held vertices on one of the prism's full circles at a cap
  level give the number of chords the held wall has there. The prism is then
  meshed at the chord tolerance that gives its circle that number, where it is
  finer than the pair's and no finer than a quarter of it
  (`internal/booleaneval/seam_stations.go`). Two walls meeting on a circle with
  different chord counts cross in slivers along the whole seam. Reading the held
  vertices only chooses a tolerance, so it proves nothing and admits nothing.
  Where the evaluation with the finer tolerance refuses, it runs again with the
  pair's own, so the reading adds no refusal.
  With the held mesh first the pair keeps its own tolerance: the near-flush
  search moves the second operand, which there is the prism, off the seam.
- **Robust mesh boolean in-repo, stdlib-only.** The curated-dependency rule
  stands: no third-party mesh kernel. The algorithm is the exact-predicate
  route: triangle/triangle intersection and point classification decided by
  adaptive-precision sign tests that fall back to exact rational arithmetic
  exactly at the boundary cases — a sign decided exactly is a topology
  decision that cannot flip (core §2.1's whole fear), so the output is
  watertight **by construction** on the tessellated geometry. The general
  exact fallback is carried as homogeneous integer coordinates — an integer
  numerator triple over one shared positive denominator — rather than
  `math/big.Rat`: every predicate is a homogeneous form of fixed degree in the
  differences, so its sign is invariant under scaling by a positive
  denominator, and the exactness guarantee is unchanged. A point is reduced to
  its canonical form only at vertex emission, because welding is by exact
  identity and a homogeneous point has many spellings. Retriangulation along
  intersection curves, classification by exact winding tests, stitching by
  shared exact vertices.

  An uncertain binary64 orientation first tries an exact floating expansion
  when its coordinate differences are exactly representable and within
  `proof.OrientSignExpansion`'s bounds. Product remainders split the
  determinant into 24 floats with an exact sum. A compensated sum (Sum2)
  decides the sign when it clears its proven error bound. Otherwise
  error-free sums build the exact expansion, whose leading component gives
  the sign. The bound proof is on `orientSignSum2`. Rounded differences and
  out-of-range inputs use the general integer fallback. Rational source points use their integer
  planes directly; an expansion of rounded source coordinates cannot decide them.
- **Subdivide cut facets in bounded batches.** Each facet owns its cutter and
  cancellation budget. Independent subdivisions run concurrently; region
  classification, point-key caching and facet emission run on the caller in
  facet order. Keep each subdivision error in its facet's result until that
  result is consumed, so a later subdivision error cannot replace an earlier
  classification error. Join every worker before returning, including on
  cancellation. `internal/meshbool/boolean_cut_batch.go` owns worker selection;
  `keepSide` owns the batch bound. `cutProjectionScratch` defines reusable
  cutter-storage ownership and retention limits. Worker-private projections
  defer canonical 2D rationals until a reader requires them; exact homogeneous
  coordinates decide predicates and correctly rounded float caches decide
  conservative filters. `materializeXP2` owns their cache state and lifetime.
- **Allocate the kept pieces once.** `meshBooleanStats` makes room for the
  facets of both operands plus two pieces per rim point. That is only a size
  hint: a Boolean that keeps more still grows the list.
- **Intern cut vertices by exact identity.** A cutter vertex is its two
  projected coordinates, compared as their `RatString` texts are, and a
  segment endpoint whose homogeneous integers equal an interned one's is that
  vertex. Hashes only choose which vertices to compare, and exact integer
  comparison confirms every hit, so a collision never merges two vertices.
  Worker-private projections hash rounded coordinates first; dense rounded
  buckets promote to canonical integer hashes. Manual non-reduced rational
  inputs keep their distinct textual identities.
  `internal/meshbool/cut_vertex_index.go` owns both tables.
- **Reduce a cut point once, not once per facet.** The two facets on an edge
  each compute the point where it crosses a third facet, in the same four
  integers. The key memo of one mesh Boolean (`newKeyMemo`,
  `internal/meshbool/boolean_mesh.go`) finds such a point by its integers'
  lowest words, and only equal integers share a key. Any other spelling takes
  its own GCD, so every key is the one `Xpt.Key` gives. One entry per set of
  words keeps a lookup to one comparison.
- **Hash edges with a random number, except where slots are charged.**
  `internal/edgetable` maps a directed edge to an `int` for operand
  preparation, stitching, planar simplification, the faceted topology builder,
  the cuts of `internal/meshslice` and STEP export. Each table draws one odd number when it is made. Its hash
  multiplies the packed edge by that number, folds the high half into the low
  half and multiplies by a fixed odd constant. The random number makes the
  vertex numbers of a fixed file unlikely to hit the slow case in a given run.
  It does not remove every slow input, and there is no bound on the slots a
  call visits. One multiplication alone is not enough: an ordinary mesh has
  many edges in equal steps, and some numbers then pile them up.
  A loop over a mesh fills a table with `SetFacets`, one block of up to 256
  facets after each cancellation check, and reads it through a `View`. Both keep
  the table's fields in locals, which `Set` and `Get` read again for every edge.
  For the same answers of the context, the results, errors, cancellation checks
  and charged steps are the same in every run, because a table has no iteration
  and no caller checks or charges for the slots a call visits. Only the time
  between two checks can differ, so a deadline can fall at another check.
  The replay tables charge every slot they visit, so they keep a fixed
  hash and the same charge on every run: `replayEdgeTable` and
  `replayHalfedgeOwners` in `internal/facetedtopology`, `replayEdgeTable` in
  `internal/facetproof` and `replayTable` in `internal/meshbool`. Their budget
  bounds the work. NEVER give one of them a random hash.
- **Derive contact boundary records from exact span comparisons.** The
  non-coplanar classifier intersects each triangle with the other plane and
  overlaps the two exact intervals. Read each endpoint's membership in both
  triangle boundaries from those comparisons, including equality. When two
  corners have zero exact plane-side signs, their edge contains the whole
  interval. `contactSpanBoundary` in `internal/meshbool/triangle_contact.go`
  owns the proof that these records equal the closed edge predicates. No
  additional edge planes are constructed for this classification.
  The pair's interval ends use one changing exact coordinate along the common
  line, with its direction accounted for (`commonLineAxis`). `sin²θ` stays an
  unreduced fraction: its reader `RimBound` needs only the nearest float64,
  which depends on the value alone (`proof.FracFloat64`).
- **Share extra workers across independent core loops.** `orderedwork.ReserveWorkers`
  owns worker reservations for subdivision, `orderedwork.Each` loops and Loft
  pair classification. Keep caller polling and join workers before releasing
  a reservation. Independent jobs must complete without waiting for another
  job to start; a saturated call may receive one worker.
- **One symmetric classifier per facet pair.** Two closed triangles are convex
  sets, so their intersection is empty, a point, a segment, or a 2-D region —
  and the pair pass computes exactly *which*, never "how many of A's vertices
  sit on B's plane, and whose geometry do I look on". A 2-D region is a
  coplanar face-on-face contact. When both facets are exact it is classified
  exactly: the pair pass inserts each operand's patch-boundary edges clipped
  to the other facet, and the side pass keeps or drops each covered region by
  the facing of the coincident normals (`agent-docs/coplanar-contact-design.md`
  §3; `agent-docs/interference-design.md` §5.2). A pair holding an inexact
  facet is refused. A point is
  carried and refused unless some crossing chain owns it as an endpoint; a
  segment is a rim. When the operands name valid solids, an unlanded 2-D
  region and an unowned point are contacts this evaluator refuses, so the
  boolean surfaces them as
  `BooleanUnsupportedContact` (wrapping `ErrUnsupported`; `agent-docs/api-design.md`
  §8 / H2), never `ErrDegenerate` — which stays reserved for a genuinely
  malformed region, a zero-area or self-crossing one. The classifier still
  DETECTS the region-or-point shape; only the public error a valid such contact
  yields is decided against H2. Each endpoint's boundary membership is decided
  for both triangles by the exact span comparisons above; an endpoint equal
  to both interval ends belongs to both boundaries. The classification is
  direction-free by construction, which keeps it from disagreeing with itself.
- **Graze versus crossing is not a property of a facet pair.** When a contact
  segment runs ALONG a facet edge, the pair cannot tell whether the operand's
  boundary touches the other's plane and comes back (a graze — a tangency no
  side classification can be proven for, which surfaces on a valid model as
  `BooleanUnsupportedContact` / `ErrUnsupported`, `agent-docs/api-design.md` §8 / H2,
  never `ErrDegenerate`) or genuinely passes
  through it (an ordinary crossing, and a real rim). Only the edge's TWO
  adjacent facets can: their apex vertices strictly on one side is a graze,
  straddling is a crossing. So the pair pass only reports the in-plane edge,
  and the mesh pass makes the call once, with the adjacency in hand. A crossing
  edge subdivides the facet it passes through (never the facet it runs along —
  a segment on a facet's own boundary cuts nothing off it) and its regions
  classify by exact parity, because the other operand's boundary there is a
  DIHEDRAL and one plane of a dihedral decides nothing.
- **Contact curves that branch or cross on a facet are refused.** Two facets
  of a non-self-intersecting operand meet a facet's plane in curves that touch
  only at that operand's edges and vertices, where the chains share a vertex.
  A chain vertex of degree three or more, or two contact edges that cross at a
  point interior to both, means the other operand's held surface folds through
  itself there, as two near-coincident facets can, and no region split along
  both curves is consistent. The cutter refuses either before it splits
  (`TriCutter.refuseCrossingEdges`, the crossing decided exactly over a float
  box sweep) as `BooleanUnsupportedContact`, so Verify reports the pair as
  undecided rather than failing the call.
- **Exact parity tries oblique rays after the axis rays.** A parity query
  casts the six axis rays first (`internal/meshbool/parity_mesh.go`); a ray
  whose projection meets a facet's projected edge or vertex is ambiguous and
  the next is tried. A query on a mesh's symmetry lines, such as a torus's
  equator plane and a meridian, is ambiguous along all six, so the scan then
  casts five fixed integer directions off every coordinate plane
  (`obliqueParity`). Along d the line through p crosses a facet's interior
  when the three volumes ((a−p)×(b−p))·d share one nonzero sign, the crossing
  lies on the ray when (a−p)·n and d·n share a sign, and p lies on the facet
  when (a−p)·n is zero; every sign is exact. A float box test only skips
  facets the ray provably misses, by a margin far past its rounding. A query
  every ray meets at an edge or a vertex, such as a mesh vertex, is still
  refused.
- **A tangency the held facets cannot see is refused, never assumed away.** A
  chord polygon can miss a touch on its analytic patch, and an inherited
  faceted boundary certificate can place the true patch away from its held
  polygon. A pre-pass therefore proves, per current operand FACE pair, that no
  touch can be hiding: if the true patches touch, that point is within δ_A of
  A's facets and δ_B of B's, so the facet sets come within δ_A + δ_B of each
  other. An analytic face's δ is its complete `sourceBound`, including curved
  trim displacement and every coordinate-construction/final-placement rounding
  allowance. A faceted face's δ is the largest facet bound over that face's
  own facets, each the largest of its corners' per-vertex bounds
  (`agent-docs/faceted-vertex-bounds-design.md` §4.4).
  Mesh facets carry this value as internal `sourceBound` (`topo.Mesh.FaceBound`)
  beside their current operand face node (`topo.Mesh.Source`); grouping facets
  for the pre-pass takes the maximum bound for that face. NEVER derive zero
  from `KindFaceted` alone. The pre-pass is `meshbool.RefuseUndecidableProximity`
  (`internal/meshbool/tangency_gate.go`).

  **Who runs the pre-pass.** An operation does not run it or the chain-depth
  gate (`agent-docs/command-api-design.md` §3.1). Its result keeps one unrun
  held check (`internal/booleaneval/held_gate.go`), and every body built from it
  inherits the check. A result whose second operand the gap tolerance moved
  keeps the check too, because the operation does not scan the moved operand
  for a fold (`agent-docs/gap-tolerance-design.md` §5.2). The check stores the attempt's operands, shifts and
  tolerances, not its meshes. A `Verify` call runs the attempt again up to the
  pre-pass, then answers with the chain-depth refusal the mesh pass kept, if
  any. A moved operand that folds is refused there. A coarse contact first gets the source-record trials of
  `coarseTrial`. A refusal reads as validity undecided. The pair readings of
  `Verify` and the bounded replay have no body to carry the check, so they run
  both gates where the text below says that a pair is refused. An operation
  still refuses what the exact predicates of the mesh pass cannot classify,
  because it has no result to build.

  **Source planes a small gap apart.** Two faces drawn flush in two sketches can
  lie a rounding apart, and then the exact predicates find no contact and the
  operation moves nothing. The pre-pass that `Verify` runs for the built result
  reads whether the planes themselves decide such a pair
  (`meshbool.separatedSourcePlanes`, set by `BoolMesh.SourcePlanes`). It uses the
  plane a retained `Plane` tag names (faceted-source-retention §11), else the
  plane that the face's `TruePlane` or its own corners fix
  (faceted-source-retention §3.7, `booleaneval.sourcePlanes`), or an exact
  facet's own plane. A displaced wall, a chorded loft wall and a face that states
  a departure from its plane name none. For a facet with bound `β` whose corners lie within `h` of
  its plane `S`, whose true piece lies within `δ` of `S`, and `φ` the angle
  between `S` and the other face's plane `T`, true and held points differ in
  their distance from `T` by at most `h + δ + β·sin φ`. When every near corner of
  one face lies on one side of `T`, farther than that plus the other face's own
  reach from `T`, neither the true nor the held faces meet, and the pair is
  decided. The planes of both faces are tried as `T`: a wall that ends short of a
  face lies on one side of that face's plane, while the face runs through the
  wall's. `β` is the smaller of the face's own bound and its corners' bounds
  (`booleaneval.pieceBounds`), since a corner on a curved face's rim takes that
  face's bound. The gate reads the corner bounds for the first pair that needs
  them, and an operation never does.

  When the operation moved its second operand (gap-tolerance §5.2), the result
  states the solid of the moved operand, so that operand names the exact image of
  each plane under its piece's move (`boolshift.MovedPlanes`) and its `β` leaves
  the move out. The image of a plane keeps its normal, and a growth by the factor
  `k` stretches `δ` to at most `δ·(1 + |k|)`. A pair of bodies read without a
  built result keeps the refusal, because it starts the shifted retry.

  Upward-round `b = δ_A + δ_B`. When `b > 0`, a held-facet meet is decidable
  exactly when the facet sets INTERPENETRATE — cross with a signed penetration
  depth strictly GREATER than `b`. Then the true patches provably cross: A's
  true surface lies within δ_A of A's facets and B's within δ_B of B's, so even
  in the worst case — each true surface pulled back toward its own interior by
  its own bound — the two true surfaces still overlap. The chord error alone,
  bounded by `b`, cannot open a penetration deeper than `b`, so a depth past `b`
  is a proof of true crossing and the pair is ADMITTED. Every other close pair
  is undecidable and refused (`ErrUnsupported`): a pair whose held facets merely
  touch, a pair that overlaps by AT MOST `b`, and a pair whose facets stay apart
  but within `b`. A displacement within the bounds can pull such surfaces apart
  — chording a concave hole wall inward, for one, adds held material into the
  hole and makes truly disjoint surfaces meet — so a held meet at distance 0 or
  a shallow penetration ≤ `b` proves nothing when `b > 0`. The interpenetration
  depth is the maximum signed penetration of the two facet sets, decided by the
  exact predicates. A depth past `b` is proven by a WITNESS: an exact point of one
  operand's held facets that exact ray parity places strictly inside the other
  operand, at a certified lower-bound distance greater than `b` from that
  operand's facets. The gate looks for one at each contacting facet's corners,
  edge midpoints and centroid, then at points walked from each contact
  segment's midpoint toward the corners of the segment's two facets, halving
  the step each time. The walk is needed: a long facet can cross the other
  operand deeply while all seven of its fixed points lie outside it. Last,
  for each pair of near facets, one of each face, whose boxes come within `b`,
  the gate looks at the point of each facet nearest each of the other facet's
  seven sample points (`meshbool.NearestWitness`). The walk can miss where a
  long facet runs deep into a part of the other operand that is thin along
  the facet: a cylinder's chord facet beside a flat face touches it along the
  tangent line, and its depth lies across the facet, which the walk toward the
  facet's far corners leaves the thin part before reaching. The nearest point
  to a sample of the other face lies across the facet inside that face's
  extent. It is found in floats and rebuilt as an exact convex combination of
  the facet's exact corners, so it lies on the facet whatever the rounding,
  and it is certified as every other candidate is. At most
  `MaxDepthWitnessPairs` pairs are probed. A pair
  with no witness is refused. Reject-only in the undecidable band: it may
  refuse a valid model whose operands genuinely pass that close, and that is
  the accepted price.
- **A witness clears every facet's own bound.** `b` covers the two faces the gate
  asks about, and the local slack only their near facets, while another face of
  the entered operand may be held within a larger bound and lie nearer the
  witness. So `meshbool.witnessClears` also requires a witness on facet `i` to
  lie farther from every facet `j` of the other operand than the sum of the two
  facets' bounds. Move the held boundary to the true one, each facet's piece by
  at most its bound: it never passes the true point the witness stands for, so
  that point lies strictly inside the true solid whichever face comes nearest.
  A facet's bound is the smaller of its face's gate bound and its whole facet
  bound, or its planar bound where the witness stays clear of its face's chords
  (`ChordClear`). Distances are `depthCertificate` lower bounds and sums round
  up. The scan runs only for a point already proven deeper than `b`, and only
  when some bound of the two operands is too large for `b` to cover. A sample can
  be inside and deeper than `b` yet miss this margin because its facet ends
  there, as beside the line where a fillet's cutter leaves a face smoothly. The
  samples of the facets that share a corner with it on the same source face are
  then tried (`meshbool.aroundWitness`), at most `MaxDepthWitnessFacets` of
  them, and one must meet every condition itself: deeper than `b`, clear of every
  facet's bound, and strictly inside. The local
  slack still decides alone which facet pairs are near enough to hide a contact.
- **The witness depth scan stops once a candidate is settled as no deeper than
  `b`.** `meshbool.CertifiedInteriorDepth` defines the certified lower-bound
  distance. `F` is the float minimum of `depthFacetDistance` over a box-pruned
  scan of the other operand's facets. That distance takes the perpendicular
  foot along the facet's depth normal when the foot reads inside the facet,
  and the nearest closed edge otherwise. The depth normal is the exact normal
  of the facet's float corners, scaled by a power of two that puts its
  largest component in (1, 4) and rounded to nearest per component; the
  float cross product of the edges is not used, because its direction errs
  by about `u/sin` of the facet's smallest angle (`u = 2^-53`). Let `M` be
  the largest coordinate magnitude of the rounded query point and of the
  mesh's vertices. The value is `0` when `F <= 0`, `F` is not finite or `M`
  exceeds `2^500`, and `fl(fl(fl(F·c) − R) − E)` otherwise, with
  `c = 1 − 1e-12`, `R = PointRoundBound ∈ [0, +Inf]` and
  `E = ProvenUpRound(2^-45·M + 2^-500)`. `F` is at most `(1+12u)` times the
  exact distance from the rounded point plus `132u·M`. That error is fixed by
  the coordinates' magnitude, not by the distance, so a relative factor alone
  cannot cover it at a small depth: `E` charges it at `256u·M`, the `2^-500`
  floor covers underflow, and `c` covers the relative errors. The proof is on
  `depthCertificate` (`internal/meshbool/depth_certificate.go`). A witness
  needs the value `> b`.
  `meshbool.depthBeyond` (`internal/meshbool/boolean.go`) gives the same answer
  for every input and stops early on a shallow candidate. Any `M' >= F` with
  `fl(M'·c) <= b` settles "not deeper than `b`": `M'` is a distance, so
  `b >= 0` and `0 <= b`, and the value is at most `fl(F·c) <= fl(M'·c) <= b`,
  because rounding is monotone and `R, E >= 0`. Two values of `M'` are
  available before the scan ends:
  - The running minimum at any step bounds `F`, because the scan only lowers
    it. The scan keeps the definition's facet order and prune, so it stops on
    the first step whose minimum settles the answer. It passes over a run of
    consecutive facets at once when a depth block covering them
    (`internal/meshbool/depth_blocks.go`) reads a `PointBoxDist` at or past
    the running minimum. A block's box is the coordinate-wise union of the
    boxes it covers, or the box of all space when one of them is unordered
    (a NaN coordinate, or a low corner past the high one). `PointBoxDist`
    takes only steps that never decrease when a box grows: per-axis gaps from
    comparisons and one rounded subtraction, then rounded squares, sums and a
    square root of non-negative values. It is `//go:noinline`, so both
    readings run the same code, and a block reads no more than any facet box
    it covers. The prune would skip each of those facets without moving the
    minimum, so the scan takes the same facet distances in the same order and
    ends with the same minimum and the same settling facet.
  - A hint facet `h` bounds `F` by `max(PointBoxDist, depthFacetDistance)` at
    `h`. The full scan reaches `h` with running minimum `B`. It either skips
    `h` because `PointBoxDist >= B`, so `F <= B <= PointBoxDist`, or it takes
    the minimum with `depthFacetDistance`, so `F <= depthFacetDistance`. Both
    functions are `//go:noinline` and read the same depth normal, so the hint
    reading runs the code the scan runs and returns the same bits. The hint
    is the facet that settled the previous candidate of the same search.
  Both shortcuts only answer "not deeper", so they cannot make a witness. A NaN
  `b` fails every shortcut comparison. A candidate the shortcuts do not settle
  finishes the definition's own scan and pays `PointRoundBound`, unless the
  threshold prune of the next item proves it deeper first. Exact parity
  still runs only for a candidate past `b`, so the witness verdicts and the
  context polls are those of the definition.
  A TANGENCY — facets that touch without crossing — has no positive-bound contact
  certificate in this evaluator and stays refused; deciding such a
  pair for real is the clearance kernel's job (`agent-docs/clearance-design.md`), not
  a held facet's. A planar face still carries
  every curved-trim, coordinate-construction, and placement displacement in its
  `sourceBound`; it has zero error only when its held trimmed polygon and stored
  coordinates are both proved exact. A faceted face has zero
  error only when its inherited boundary certificate proves that its true patch
  equals the held polygons (`agent-docs/tessellation-design.md` §2/§7, payload
  verification §5).
- **The depth tables are built on the first depth search.** The normals, blocks
  and `κ` bounds the scan reads depend only on the tessellation, and most
  operands are never searched. `BoolMesh.prepareDepth`
  (`internal/meshbool/depth_blocks.go`) fills them when a search starts and
  shares them with every `BoolMesh` of the same preparation. A scan without them
  reads the facets alone and gives the same answers, so a canceled caller stops
  building, or waiting for another search that builds, and goes on without them.
  Only complete tables are shared.
- **A depth proven once is not scanned for again.** One run of the tangency gate
  asks `depthBeyond` about the same facet sample point many times: a corner
  comes back with every near facet around it, a midpoint with both facets of
  its edge, and each face pair and slack asks again. `meshbool.provenDepths`
  (`internal/meshbool/depth_proven.go`) keeps the largest bound each point was
  proven deeper than, named by its vertex, edge or facet. `depthBeyond`
  answers `!(D <= b)`, where `D` is fixed by the exact point and the other
  mesh, so an answer at one bound holds at every bound no larger. The bounds
  are compared as the floats `depthBeyond` received, with no arithmetic on
  them. Only "deeper" answers are kept: they leave the hint alone, and
  `depthBeyond` makes no context poll or work charge. The same entry keeps the
  answer of the exact ray parity once a search has asked for it: inside, or no
  witness for outside, boundary and ambiguous rays. That answer is fixed by the
  point and the other mesh, so it holds for every source facet and bound. The
  facet's own clearance (`witnessClears`) is asked each time and is never kept,
  and a kept answer still polls the context. The points of neighbouring facets,
  contact segments and nearest-point probes run parity every time. The record is
  local to one `refuseProximity` call, which changes neither mesh, with one map
  for each direction of the pair.
- **The wider contact set is searched without the facets that already failed.**
  Where the first searches find no witness, the gate searches the facets out to
  twice the slack at the same depth. `meshbool.triedBy`
  (`internal/meshbool/depth_tried.go`) names the facets, contact segments and
  facet pairs the search before it examined within its caps, and the wider
  search passes over them: the answer for each is fixed by the two meshes and
  the bound, and both are the same. It still counts them against its caps, so it
  examines the same candidates and gives the same answer. The earlier search
  reports whether its pair cap left any pair out, so no box is tested again.
- **The witness depth scan passes over blocks that cannot settle a
  candidate.** `meshbool.depthBeyond` runs the block scan with a threshold
  prune (`internal/meshbool/depth_prune.go`, which derives each constant
  below). The threshold is `t = fl(fl(fl(b + E) + R̄)·(1 + 2^-38))`, where
  `R̄ = Radius3D(ProvenUpRound(g))`, `g` the largest gap from a coordinate
  magnitude of the rounded point to the next float above it. Each coordinate
  of the exact point lies within `g/2` of its nearest float, so `R̄` bounds
  `PointRoundBound` from above without exact arithmetic. The prune runs only
  when `b` is finite and non-negative, `M <= 2^500` and
  `fl(fl(fl(t·c) − R̄) − E)` is above `b`. That certificate never decreases
  as its minimum grows and never increases as its rounding term grows, so any
  minimum at or above `t` certifies the candidate deeper than `b` with the
  true `PointRoundBound`. The scan computes `t` the first time a box reading
  and the running minimum both lie above `b`.
  - The lower bound. Take a facet with float corners, exact normal `N`, every
    edge at least `2^-499.5` long, longest edge `L` and `κ >= L²/|N|`, and let
    `d*` be the exact distance to it from the rounded point. Then
    `depthFacetDistance` reads `D >= (1 − 20u)·d* − S`, with
    `S = 2σκ + 20u·M + 2^-1000` and `σ = 83u·M + 2^-568`. A facet with
    `N = 0` always reads its edges and has `S = 9u·M + 2^-1000`. An edge
    reading clamps its parameter into `[0, 1]`, so it measures to a point of
    the closed edge, moved by at most `8.74u·M` of rounding. A foot reading is
    at least `(1 − 20u)` times the plane distance less `20u·M`. But
    `PointInTriangle` can accept a foot outside the facet: each edge test
    errs by at most `|e||N'|·σ`, so an accepted exact foot lies within `σ` of
    every edge's inner half-plane. Those points form the facet grown by `σ`
    about its incentre, whose corners lie `σ/sin(α/2) <= 2σκ` from the
    facet's corners (`α` the corner's angle). So the plane distance is at
    least `d* − 2σκ`. A sliver's `κ` is large, and the misreading is real:
    the tests hold a sliver at 1 mm scale whose foot reads about `6e-4` below
    its box distance.
  - The box. Building the per-facet `κ` table checks that each facet box
    holds its corners, and gives `κ = +Inf` when it does not or when an edge
    is too short. A block holds the boxes it covers and takes the largest `κ`
    among them. `PointBoxDist` reads `P` at most `(1 + 3.6u)` times the exact
    box distance plus `2^-536`, and the exact box distance is at most `d*` for
    every facet inside. The scan passes over a box when
    `fl(fl(P·(1 − 2^-46)) − s) > t`, with `s = fl(fl(κ·a1) + a2)`,
    `a1 = fl(2^-44·M + 2^-490)` and `a2 = fl(2^-47·M + 2^-490)`. Every facet
    inside then reads `D > t`.
  - The same answer and the same hint. Both depend on the order in which the
    block scan lowers its running minimum, so the pruned scan keeps that
    order. Let `B` be the pruned scan's minimum and `B'` the minimum the scan
    without the prune holds at the same point of the traversal. Until the scan
    passes over a box, `B' = B`. It passes over a box only while `B > t` and
    the box reads above `t`, and only when the box test above proves the box,
    or, once a box has been passed over, when a facet box's own facet reads
    above `t`. From then on `B'` is `B` lowered only by readings above `t`.
    Both scans skip a box reading at or past `B`. Both enter a box reading at
    most `t`, and any box while nothing has been passed over. For any other
    box, the unpruned scan may or may not enter it, so the scan starts over
    without the prune. Outside the boxes passed over, both scans read the
    same facets in the same order. A settling facet has
    `fl(D·c) <= b < fl(t·c)`, so it reads below `t` and is never passed over,
    and both scans settle on the same facet. Once `B` drops to `t` or below,
    `B' = B` again. A scan that ends after passing over a box has `B' > t`,
    so the answer is "deeper"; otherwise `B' = B` and the certificate decides
    as before.
  - The cost. Let `U` be the number of readings (box distances and facet
    distances) the unpruned scan makes. Until it starts over, the pruned scan
    enters a box only when the unpruned scan does, so it reads no box
    distance the unpruned scan does not, plus at most one facet reading per
    facet box the unpruned scan reads. A scan that starts over has done at
    most that much and then runs the unpruned scan, so its total is at most
    `2·U` plus one facet reading per facet box the unpruned scan reads. The
    bound covers all readings together; `depthFacetDistance` calls alone can
    exceed twice the unpruned scan's on a small scan. The prune never
    computes `PointRoundBound`.
  The budgeted scan (`scanDepthShared`, `internal/meshbool/depth_shared.go`)
  charges one budget step for each block and facet it visits, so it runs
  without the prune and its charges stay those of the unpruned scan.
- **A near-miss facet pair is far only when a proof says so.**
  `GatherNearContacts` drops a `ContactNone` pair only when
  `meshbool.TriTriDistanceExceeds` (`internal/meshbool/triangle_distance.go`)
  answers true. The float distance `TriTriDistance` only shortcuts "near": a
  reading at or below the slack keeps the pair. Its candidates carry an
  absolute float error that its relative nudge does not cover, larger for two
  edges near parallel and for a sliver facet, so a reading above the slack
  proves nothing. A far answer needs the reading above the slack and one of
  two proofs that the exact distance between the float triangles exceeds the
  slack: a gap along one of eighteen axes (the facet normals, the nine
  edge-edge cross products, each edge crossed with its own facet's normal,
  and the offset between the float closest points of the nearest edge pair),
  read in floats with their rounding charged, or the exact distance proof
  behind `DisjointTriDistanceAbove` (`triDistanceExactAbove`), which at slack
  zero proves the facets disjoint.
  Any direction bounds the distance below by the gap of the projections over
  its length, so an axis needs no exactness of its own; the nearest-edge
  offset and the facet normals are the separating directions of a pair whose
  nearest points lie on edges or inside a facet, which keeps the exact path
  to pairs near the slack or with poorly placed float closest points. A caller
  testing pairs in turn makes one more attempt, and only after both facet
  normals fail: it tries the hint, the last direction that succeeded in its
  loop, then the fifteen edge axes (the edge-edge and edge-normal ones),
  before the full distance. When one clears, the foot candidates that apply
  still decide the float reading. The attempt needs both float normals to
  prove nonzero facet area, and the answer is the same as without it. A pair
  cleared by a facet normal leaves the hint in place. Bounded replay makes no
  such attempt and keeps its own charged path. A gap
  along a facet normal also lets the float reading skip the candidates it
  bounds. The answer never turns from false to true as the slack grows,
  which `meshbool.narrowNearContacts` relies on. The tangency gate, the bounded
  replay gather and the partial-chamfer cutter clearance
  (`internal/brepmodify/partial_loop_clear.go`) all read this answer. The
  function's comment holds the error bounds.
  In the ordinary near-contact batch, two operands prepared as exact lifts of
  finite, noncollapsed held facets may use the same float distance proof before
  classifying contact. With finite nonnegative slack, a proven far pair is
  strictly disjoint and fills the usual empty contact slot. An undecided pair
  goes through contact classification, and exact distance still requires
  `ContactNone`. The batch consumes slots in the original order.
- **A tighter depth check may reuse a bounded broad contact set.**
  `RefuseUndecidableProximity` derives local slack from contacts gathered at the
  face-pair slack, then gathers tight contacts when that slack is smaller.
  Every tight contact is also in the broad set, so `meshbool.narrowNearContacts`
  reads the tight gather's answer from the broad gather's pairs, in their order
  and with the same context polls, instead of scanning again. `ProvenDepthExceeds` may use the
  broad set at the tighter threshold when its facet and span counts fit
  `MaxDepthWitnessFacets` and `MaxDepthWitnessSpans`: extra broad facets can
  nominate additional points, but `DeepWitnessAt` still proves strict
  interpenetration deeper than the tighter threshold, and every broad span is
  an exact intersection segment. If any cap is exceeded, the evaluator keeps
  the original broad depth check and the separate tight-contact depth check.
  The caps matter because the witness search stops after its fixed facet limit;
  an unbounded broad set could otherwise crowd out a tight contact and lose a
  witness. A broad set under the facet caps can still reach the nearest-point
  search's pair cap, which can only lose a witness and refuse.
- **The depth search looks past the slack before it refuses.** A point deeper than the threshold lies farther than the
  threshold from the other face, so the facets gathered within it hold such a point only by their size. Before the gate
  refuses a face pair it gathers out to twice the threshold and searches again for the same depth.
- **A strict held-triangle gap uses exact distance when projection gaps are too
  small.** `meshbool.DisjointTriDistanceAbove` first proves the two closed
  triangles disjoint with exact separating axes, including in-plane axes for
  coplanar pairs. It then compares the exact squared distances of all
  vertex-to-face and edge-to-edge candidates with the squared, exact dyadic
  input bound. It returns false for touching, intersecting, degenerate, or
  too-close triangles. A caller still supplies a certified source-surface
  departure bound; distance between held triangles alone does not establish
  clearance between their source surfaces.
- **An operand facet that collapsed is refused, never skipped.** A rigid
  placement's own rounding can flatten a facet of an already-faceted body to
  zero area. Such a facet has no plane and no interior, so every contact
  predicate here is blind to it — a point or tangent contact the other operand
  makes there would be classified by nothing at all — and it must not ride
  through the boolean on its component's verdict. The operand is refused
  (`ErrUnsupported`) rather than examined in part.
- **An operand without positive signed volume is refused.** Operand preparation reads no direction: an uncut part is
  classified by crossing parity, and a cut region by the direction of the partner facet. With an inward operand and every
  facet cut, the stitch and the result audit pass a closed, positive and wrong body (an inward first operand under
  Intersect gives `B − A`). `meshbool.RequireOutwardOperand` reads each prepared mesh's signed volume
  (`tessellation.OrientationSignContext`) and refuses a sign of zero or less with `ErrUnsupported`. It reads the total
  sign only: one inward shell of a multi-shell operand is left to `topobuild.RequireShellWinding`.
- **The final rounding to float64 welds, and what the weld takes it must
  answer for.** Two exact result vertices closer than an ulp round to one held
  vertex, and the facets they span collapse. A collapsed facet is a zero-area
  triangle: it moves neither the volume integral nor the area sum of the held
  mesh, and its two real directed edges cancel, so closure survives it. But the
  facet it stood for was not zero-area *before* the weld, and two things it
  carried have to be accounted for, in two different ways:
  - **The volume and the area it carried are BOUNDED.** The rounding's volume
    error is what its vertex displacement sweeps out over the surface the
    displacement acted ON — the stitched surface *before* any facet was
    dropped from it. Charging it against the mesh that survived would leave the
    dropped facets' own swept volume out of the bound entirely. So the swept
    volume is charged against the pre-round surface, and the area the weld
    dropped — which the held mesh can no longer report — joins the operands'
    chord deficit in the area bound (`internal/proofbound/bounds.go`: `SweptVolumeAllow`,
    `PerturbedAreaUpper`).
  - **A component welded out of existence is REFUSED.** When *every* facet of a
    connected component collapses, that whole shell disappears — a lump gone
    from the body, with its volume, its place in `Lumps()` and its reach in the
    bounds box. No bound answers for that: the loss is topological, and the
    closure audit does not catch it, because the components that remain still
    close. It is refused (`ErrUnsupported`). Every other collapse is an edge
    contraction inside a component that survives, and the two bounds above
    cover its volume and area.
  - **A spike or fin the weld flattens is reported by `Verify`.** Where the
    corners at the foot of a spike become one held vertex, all its facets
    collapse, and its tip may be any distance from the surface that is left. No
    displacement bound states that. The operation keeps what it held of the
    dropped facets and of its splits, and the held check below reads them.
  - If rounding makes the boundary fail its directed-edge audit, the ordinary
    stitch retries once with distinct available corners of the exact vertices'
    float boxes. Unchanged roundings reserve their positions. The retry runs the
    same embedding and closure audits and charges each actual displacement to
    the vertex, area and volume bounds. If it still fails, the stitch refuses.
    This applies to exact stitched meshes independently of their source solids.
  - Conforming operands whose corners differ by less than their rounding can
    leave two facets on one set of corners with opposite windings, which puts
    four uses on an edge. When the exact directed-edge audit fails, the stitch
    drops every such pair and audits once more. A pair bounds no volume, so the
    drop changes no volume and needs no charge.
  - The first ordinary rounding can reuse the exact directed-edge audit of the
    same triangle list after needle flips. Equal vertex counts prove that the
    ordered remap assigned a fresh index to every exact vertex. Equal triangle
    counts prove that the rounding kept every oriented triangle in order.
    Welds, dropped triangles, rounding retries and bounded replay run the
    rounded directed-edge audit.
- **The final rounding to float64 can fold the held mesh, and `Verify` checks it.** The exact
  stitched mesh is embedded: its operands are, and exact subdivision and
  stitching meet facets only along shared exact vertices and edges. Rounding
  can break that. A result vertex closer than an ulp to an edge or facet it does
  not touch — a new rim vertex beside a line of earlier rim vertices is the
  common case — can round to the far side of it, turning a sliver facet inside
  out or pushing its neighbours through another facet. The fold is ulp-sized,
  but a later boolean whose contact crosses it sees a self-crossing contact
  chain and cannot subdivide the facet.
  The stitch rounds each exact vertex to its nearest float and moves none
  afterwards. When a held vertex differs from an exact vertex it stands for, it
  records one unrun held check (`StitchedMesh.Held`, verification-design "Unrun
  held checks"). The check is the exact scan below over every facet around such
  a vertex. `Verify` runs it and reports a fold (`meshbool.HeldFoldError`) as
  validity undecided. The check also requires the kept facets to cover each
  dropped one (`internal/meshbool/dropped_facets.go`). A dropped facet is held as
  a segment or a point, and every exact point of it lies within its corners'
  bounds of that. Where a split divides such a segment, the check reads its two
  parts instead (`meshbool.followSplits`, run by the check), since the split corner's bound
  takes the lift. A dropped facet is covered when kept facets hold the whole segment or point,
  on their edges or across their interiors, and each states a bound no smaller
  than those corners'. Every body built from the result inherits the check, so an
  `Intersect` that keeps only a region away from the spike reports it too.
  `Verify` reports an uncovered facet (`meshbool.DroppedFacetError`) as
  validity undecided. The Boolean itself succeeds, and its mesh states no
  boundary proof until the check has run (`agent-docs/command-api-design.md` §3.1).
  Before rounding, the stitch flips the longest edge of
  each needle, a facet whose apex lies within 64 float steps of that edge, when
  the facet across it has the same source and the exact predicates show the
  two facets coplanar and strictly convex as a quadrilateral, and neither new
  facet is a needle (`internal/meshbool/mesh_needle.go`). The flip keeps the
  exact surface and every vertex. It removes the fold that no float-box move
  can clear, where a needle thinner than one float step lies along an edge
  next to a fan of facets.

  A facet whose three distinct corners round onto one line has no plane, and a
  later Boolean cannot read its mesh as an operand. The middle corner lies on
  the facet's longest edge, so the stitch splits the facet across that edge
  there and drops the flat one (`internal/meshbool/mesh_collapse.go`). The
  held surface stays the same point set, no vertex moves, and both halves keep
  their facet's source. The middle corner's bound rises to the largest bound of
  the split facet's corners, so neither half reads less. The split reads one facet and its neighbour at a time
  and does not test whether the held mesh folds.

  A second pass treats a facet whose middle corner sits within two float steps of
  its longest edge, clear of both ends, the same way, but only where the rounding
  accounts for it: that distance must be no more than the corner and the edge were
  measured to move between their exact points and their floats. The rounding then
  chose the side of the line that corner fell on, so such a facet can cross its
  neighbour. A facet as thin whose corners moved less is intended geometry and
  stays, unless it lies across the longest edge of one that goes: no split of the
  first ends while it stands. Two facets to remove that share their longest edge
  first swap that edge for the shorter one between their middle corners. Each
  swap shortens an edge, so a row of flat facets clears in finitely many passes.
  A split moves the held surface by at most the flatness of the facets it
  removes, which the middle corner's bound takes. The area bound takes the removed facet's area plus
  the change in the split one's, and the volume bound takes the volume between the
  two pairs of facets. A placement's rebuild charges its `AreaSlack` and
  `VolSymDiff` the same way.

  Two corners joined by an edge and rounded at most eight float steps of their
  largest coordinate apart become one held vertex (`meshbool.roundedHosts`), as
  corners that round to one float do. One corner that several facet pairs each
  computed can land that far apart. The facets between them are too thin for
  the held floats to state a plane. A corner that takes a neighbour's position
  is measured from there, so its bound, the rounding volume and the dropped area
  all cover the move. The corners that short edges join take the position of the
  lowest vertex among them, and only when each lies within its own limit of that
  vertex. Two rim chords that cross at a small angle can put a corner much further
  off along them. A facet at most four steps high therefore welds its edges up to
  1024 steps long, and that weld is tried before the one at eight steps
  (`meshbool.needleHosts`). Where these welds would leave an edge unpaired, join
  two fans of facets at one vertex or remove a whole component, the stitch welds at two float steps
  instead, and then rounds without a weld. It does the same where a facet the weld
  drops is not covered by a kept one (`meshbool.weldUncovers`). A weld past two
  steps can also push a facet into one of another shell. Where the two welds
  differ, the stitch reads the facets around the corners only the wider one moves,
  and takes the narrower weld when one of them meets a facet it should not
  (`meshbool.weldFolds`). That read picks the weld; a mesh with no such corner
  runs none, and the held check stays with `Verify`.
  A dropped facet is held as a segment or a point, and its exact points lie within
  the rounding bound of it, so that segment must be a kept facet's edge, or that
  point a kept facet's corner. A spike or fin a few float steps thick, however tall,
  fails this and keeps its corners.

  A rigid or uniform placement of a held mesh (`Transform`, `Copy`, `ScaledAt`)
  rounds each exact image to its nearest float and records the same scan as one
  unrun held check (`internal/facetproof/faceted.go`). `Verify` runs it and
  reports a fold as validity undecided; the placement moves no vertex to clear
  one. A facet the rounding collapses would leave a mesh no later Boolean can
  read, so the placement welds vertices rounded onto one position, drops the
  facets left with a repeated corner and splits a facet whose three corners
  round onto one line, charging the moved corners as above
  (`meshbool.RebuildRounded`). It also welds a mesh edge no longer than half the
  rounding allowance of the vertex it moves: such corners are often one exact
  point a Boolean rounded twice, and the sliver between them folds when rounded
  again. Vertices joined by short edges take the position of the lowest one only
  when each lies within half its own allowance of it, so no chain of short edges
  carries a vertex further, and the published bounds, which already
  charge the allowance, cover the move. The check then also reads the facets a
  weld dropped, as the stitch's does. Where a weld would leave an edge unpaired, join two
  fans of facets at one vertex or drop a whole component, the rounded mesh is kept as it is.
  A short-edge weld that drops an uncovered facet is not made either. The scan reads as follows
  (`internal/meshbool/held_embedding.go`):
  - **Round to nearest, then check.** Each exact vertex rounds to its nearest
    float, and coincident roundings weld as above. A held vertex is MOVED when
    it differs from an exact vertex it stands for, and only a facet with a
    moved vertex can meet anything differently from the exact mesh. Each such
    facet is checked against every held facet whose box overlaps it. For at
    least 4096 query facets, the read-only first scan uses a tree of unchanged
    facet boxes. Smaller checks scan once on the calling goroutine: a mesh of
    more than 32 facets that a placement turned uses the same tree along its own
    axes, where the boxes of long thin facets are narrow, and any other mesh uses
    a tree of world boxes.
    The first scan fills each facet's projections, box and openness, and for
    a scan of every facet its corner cones, on several goroutines before its
    workers share them read-only, while a tree on alternate axes builds
    beside them. Each cache holds a pure function of its facet's held
    positions, so the scan answers as a serial one does.
    The tree splits each node at the median facet count, on the axis whose two
    halves have the smaller total box surface area, ordering facets by box
    centre. Long thin facets whose boxes overlap while the facets do not
    leave a lower-corner split with sibling nodes that overlap; the area rule
    keeps them apart, so a scan of every facet reaches fewer node and facet
    pairs (5.5 times fewer leaf-pair iterations and 16 times fewer node pairs
    on the 92,544-facet union meshes). The tree holds the same facets and every
    node box contains the boxes below it, so the scan still decides every
    box-overlapping facet pair exactly once, whatever the split. Only the
    order in which pairs are decided differs, so a mesh with a failing pair
    refuses either way, and a poll or budget stop falls at a different pair.
    Both scans use exact predicates over the held binary64 values: no shared
    vertex means no contact, one shared vertex means contact only there, one
    shared edge means contact only along it.
    The check of a moved operand (`meshbool.HasHeldFold`) stops at its first
    fold, so every pair of a facet it has finished is embedded. It skips such
    a pair after counting its step and keeps no pair memo.
  The bounds stay honest without new terms, because the rounding displacement
  is MEASURED: the per-coordinate distance from every exact vertex to the float
  that finally holds it is taken exactly, and that maximum is the rounding bound
  every consumer composes (`StitchedMesh.Round`, then the swept-volume and
  perturbed-area terms above).

  A rigid placement of a faceted body (`Transform`) rounds the same way. The exact
  image of an embedded mesh under the motion's float matrix and translation is
  embedded, each held vertex is the nearest float to its exact image, and the
  measured displacement joins the motion's own rounding allowance.
- **Ordinary mesh output**: faces are `Faceted`, one per CONNECTED PATCH of a current operand
  face, except that a patch joins the patches of the other operand that are adjacent, exactly coplanar and
  same-facing (`agent-docs/union-face-merge-design.md`). Each patch keeps that face's origins, and its inherited Boolean roles
  apart as `Upstream` (prism-boolean §11), so provenance (`FaceCreatedBy`)
  and face-level selection survive the boolean — but the operand face is not the
  face. A boolean can cut one operand face into pieces that no longer touch (a blind
  trench crosses a cap and leaves two separate strips of it standing), and each
  piece is its own face, bounded from outside by its own loop. Grouping by
  operand face alone would hand both strips to one face, which then has two outer
  boundaries and can call only one of them outer — reporting the other as a
  *hole* in a patch it is not part of, a wrong topology answer on the surface
  agents traverse. So the key is the patch: facets of one operand face reachable
  from each other across shared edges. Within a patch, which loop bounds it from
  outside is decided, not guessed: on a planar patch the boundary is walked with
  the material on its left, so about the patch's own outward normal the outer
  loop turns positive and every genuine hole turns negative, and the outer
  loop's area vector — the patch's area plus its holes' — is the largest. Never
  the longest perimeter: a serpentine slot can out-measure the boundary it is cut
  into. A curved patch has no such plane and no loop of it is a hole in another
  (a hole wall's two rims bound a tube), so there the longest boundary stands as
  the deterministic bookkeeping choice; validity never reads it. Measurements
  integrate the mesh exactly and report the verification-design
  bound shapes (volume composes the operands' own proven mesh
  symmetric-difference allowances by the set identity; the rim never enters
  that allowance) — `Approximate`, except the §2
  Exact-volume case: an all-planar pair whose contacts round exactly leaves the
  exact volume integral with a genuinely zero bound.
  A structural Loft/cylinder `Union` and its centered bore `Cut` instead tag
  their audited planar cap patches `Plane` and mint result cap roles; their
  other patches use the held facet groups.
  Each patch's group also carries `Group.Source`, an immutable `SourcePatch` (producer, operand, face ordinal,
  parent) that traces origin only and admits nothing; the patch's face holds the same pointer. A retained
  blend's new group carries its own record (modify producer, edge ordinal).
- **The rim is NOT bounded by δ_t.** A vertex an operand's tessellation
  contributed lies on that operand's surface; a vertex the BOOLEAN creates does
  not lie on either. It is the crossing of two chord PLANES, and the true
  intersection curve is anywhere within δ_A of the one and δ_B of the other —
  a tube of half-width **(δ_A + δ_B)/sin θ** about it, θ the crossing angle,
  with δ_A and δ_B the bounds of the two facets whose contact segment ends at
  the vertex and θ THAT pair's crossing angle
  (`agent-docs/faceted-vertex-bounds-design.md` §3.2). So a rim vertex's pre-weld
  bound is that trim-amplified displacement, computed from a proven lower
  bound on sin θ taken exactly from the two facet normals, and a surviving
  operand vertex keeps its operand's own bound. Each vertex then adds, with
  upward rounding, its own displacement from the exact stitched point to its
  stored welded binary64 coordinate (§3.4 there); the global boundary
  certificate takes the largest facet bound, each the largest of its corners'
  complete vertex bounds. Each boundary measurement reads the bounds of the
  geometry it measures (§4.2 there): `Vertex.Position` its own vertex bound,
  `Faceted.Bound` the largest facet bound over its face, `FacetedCurve.Bound`
  the largest vertex bound along its chain, `Box` each extreme's own reach,
  and every area bound the smaller of its face's bound times its perimeter and
  the sum of its facets' perturbations at their own bounds. The bound has no
  finite ceiling as the operands approach tangency: when the inflated bound
  reaches the pair's own diameter it has stopped bounding anything, and the
  operation is refused (`ErrUnsupported`) rather than reported with a number
  nobody can use — per rim vertex, at its own bound. Its ceiling in `δ` is
  certified per pair by the local chain-depth gate
  (`agent-docs/faceted-vertex-bounds-design.md` §5, core §8 "The chain depth"):
  after the contact classification and before any facet is cut, every facet
  of a restating operand that meets the other operand, or comes within the
  hidden-tangency pre-pass's slack of it, must carry `δ(t) ≤ tol`, the pair's
  chord tolerance; otherwise the gate refuses with a plain
  `ErrUnsupported` (`meshbool.BooleanExpectedStaging`) naming the operand, the
  touched bound and `tol`. A `Verify` call reports that refusal for a body an
  operation built. So in a body that passes, a restating operand contributes at most `tol`
  to any rim, as a freshly chorded operand does, and a rim between two such
  facets carries at most `2·tol/sin θ` of its own facet pair before its weld.
  Held geometry the pair does not touch keeps whatever bound it already
  published and never causes a refusal. A chorded analytic operand is not
  gated: its `sourceBound` may exceed `tol` by tessellation §1's Tolerance row. The gate is reject-only: it compares two proven numbers
  and admits nothing. Every bound has exactly one owner
  (`internal/proofbound/bounds.go`); no measurement site computes one inline.
- Rejected alternatives: a third-party kernel (dependency rule; also the
  supply-chain surface); float-only BSP classification (the flipped-sign
  nonsense solid of core §2.1); snapping/welding heuristics that move geometry
  by distance and charge nothing for it (decad never repairs). A placement's
  welds above are not: they join corners at one position, or an edge inside the
  rounding allowance the bounds already charge.

### Candidate facet pairs

The mesh pass and the proximity gate classify a facet of one operand against a
facet of the other only when the two can come within the slack in force, which is
zero in the mesh pass (`internal/meshbool/facet_cover.go`).

- **Input class.** Any two prepared operand meshes. The search reads the facets'
  float corners, which are their true corners.
- **Cover.** A facet's bounding box is a poor bound for a long thin facet that
  runs across the axes: the box of a 30 mm strip of a turned bore reaches every
  wall facet of the shaft it crosses. Such a facet is covered by up to 16 slabs
  of its box across the box's longest axis. Each slab is the box of the convex
  piece of the facet between two planes, widened past the float rounding of the
  points where the facet's edges cross those planes. A facet that fills a fair
  part of its box, or whose slabs have no finite bound, keeps the one box.
- **Search.** Two points within the slack of each other lie in one cover box of
  each facet, and the first box widened by the slack holds the second point. So
  a pair whose widened cover boxes all miss is farther apart than the slack.
- **Mesh pass.** Its slack is zero and its test is exact: a pair the search
  leaves out shares no point, classifies as no contact and adds nothing. The
  pass reads the pairs the search finds, in ascending order.
- **Gate.** The gate calls a pair far only when its float distance reads above
  the slack too (`TriTriDistanceExceeds`), and that reading can fall below the
  true distance. So the gather still lists the pairs whose bounding boxes come
  within the slack, in the same order, and skips one only when both hold. Its
  covers miss at a slack widened past the rounding of the readings between
  edges and corners (`coverGatherSlack`). And the six readings along the facet
  normals exceed the slack, which a plane test settles for most pairs and the
  float distance itself for the rest (`farBeyondCovers`). A skipped pair is one
  the gather classified as no contact and far, and read no more of. Corners or
  a slack past 2^200 skip nothing.
  The gather searches the covers only for a facet with twelve or more box-near
  candidates and a slack within a quarter of its box's longest side
  (`coverReachMin`, `coverReachPays`). Elsewhere the search costs more than the
  readings it saves, and every candidate is read.
- **Few facets.** Against few facets the gather reads the other face's boxes in
  a line, which costs less than the box tree and the index. The scan makes the
  tree's box test in ascending order, so the candidates and their order are the
  same. The trees take over once the boxes read in a line reach 128 for each facet
  of the indexed mesh (`scanPays`). A scan builds the index only when the
  candidates it left reach a fourth of the mesh's facets (`coverPays`).
- **Scope.** The unmetered mesh pass and the gate's broad gather search covers.
  The replayed and budgeted passes search bounding boxes, so their charges are
  the ones their budgets were sized for.
- **Work.** The index build, each search, the ordering of what it finds and
  the gather's loops poll the context. Two callers that find no cover index
  both build one, so neither waits on the other, and one index per prepared
  tessellation then serves both passes. The index and the gate's box tree
  split each run of boxes about a middle box found by a few partitions
  (`newPolledBoxTree`), which polls once for every 4096 boxes read. A gate's box tree and its table of
  gathered facets belong to that gate alone, and a cancelled gather drops them.

### Mass from the operands

A mesh Boolean can read its volume and centroid from the ones its operands state
(`internal/heldmass`, `booleaneval.locatedPair`). A hole drilled across a plate
then costs the chording of the hole, and not that of every other round face.

- **Sum.** The volume of a `Cut` is the target's less what the operands share, and
  that of a `Union` is both operands' less what they share. The held solids obey
  the same sum. So the true volume is the held result's plus, over the kept
  operands, the true volume less the held one. Facets the result keeps from an
  operand cancel in that sum, so only the others are integrated. Float corners
  are dyadic numbers, so the sums run in dyadic arithmetic and turn rational once.
- **Error.** The two shared volumes differ by at most the error of each operand
  inside the other one's box (`topo.LocatedError.Within`, tessellation §2.1). The
  bound adds the kept operands' own volume bounds and the volume the result's
  rounding swept. An `Intersect` keeps no operand, so its bound is the shared
  volume's alone.
- **Centroid.** First moments about a point near the centroid obey the same sum,
  with each error volume at most as far from the point as the farthest corner of
  the box of both operands.
- **When.** The route runs on a plain pair and on one gap shift. A replay, a fixed
  operand, a shared cap or cone reading and a moved operand keep the mesh's
  reading.
- **Publishing.** `heldmass.Tighter` replaces the volume and the centroid, each on
  its own, only where the new bound is under 63/64 of the mesh's. Two readings
  that no value satisfies are a refusal, because one of them is wrong. A gain
  below that keeps the mesh's value: readings may differ by both bounds, and the
  change from one body to the next would show the difference.
- **Union box.** The box of a union of two non-empty solids is the hull of their boxes. A `Union` that reads its
  operands' mass and shifts neither states that hull where its bound is smaller than the mesh box's.
- **Later steps.** The result keeps both operands' cells, so the next cut reads
  its own region too. A placement and a uniform scale carry the source's volume
  and centroid through the exact map, and so does a copy that denotes an exact
  rotation or lift translation of its source (`facetedrecord.ExactCopyMass`). `Refine` keeps the same solid and mesh, so
  its result takes the source's volume, centroid, area and box where they are tighter. A placement carries the source's
  surface area the same way (`heldmass.MappedArea`), which matters where a closed
  form gave it (prism-boolean Part T).

### A contained operand

Where one operand of an `Intersect` lies wholly inside the other, the true result is that operand
(`booleaneval.containedOperand`). Two facts show it on the held meshes:

- `meshbool.CloseArea` is zero, so every facet of both operands lies on the side of the other true body that its held
  mesh shows ("Area from the operands", unclear parts).
- The held result is that operand's mesh, facet for facet with equal corners, and its rounding moved nothing. Its
  boundary is then inside the other operand, and no part of the other's boundary is inside it.

The result takes the operand's volume, centroid, area and box, each where it is tighter. Its record takes the
operand's volume error, area slack and located error, so a later Boolean does not pay for the other operand again. The
step runs only where the volume errors are located and no work budget is carried. A work limit leaves the ordinary
reading.

### Facts carried to the next cut

A cut changes the facets near its contact and copies the rest. The result keeps a record of what its stitch left
unchanged (`topo.Settled`), and the next Boolean on that result reads the record instead of proving the same facts
again.

- **Record.** `StitchedMesh.settle` writes it. A vertex is `Exact` when the rounding neither moved nor welded it. A
  facet is settled when its three corners are `Exact` and the edge scan and the needle flip left it as it was. A weld,
  a dropped facet and a split facet unmark only what they changed.
- **Identity.** The record names the vertex and facet slices it was written for by their address and length
  (`Settled.Of`). A mesh that was copied, moved, scaled or rebuilt has other slices and so no record. Nothing is read
  for a facet the record was not written for.
- **Edge scan.** A stitch ends with no vertex inside a facet edge. An uncut facet of an operand keeps its corners, so
  an edge of a settled facet can only hold a vertex the record does not cover: one of the operand's own that is not
  `Exact`, one of the other operand, or a new cut point. `wholeWeld.settledEdges` boxes those vertices and skips an edge
  whose search box, the one the scan itself uses, meets none of the boxes. A stitch with a record keeps
  skipping after a round splits a facet: the next round asks only about the facets the split made, because a facet the
  round left alone has the same edges and corners over the same vertices. A stitch without a record asks about every
  facet in every round.
- **Values.** The area term, the vertex key, the exact vertex, the facet determinant and the corner poke of a facet
  are functions of its corners' bits. A result facet with the corners of an operand facet, bit for bit and in order,
  takes the operand's value (`stitchFrom`, `Settled.SameOf`). Sums run over the facets in the same order, so the totals
  are the same to the last bit.
- **Mass.** `heldmass.change` pairs such a facet with its operand facet through the record, and matches the others by
  their bits as before.
- **Work.** A skipped edge walk and a value taken over charge the budget nothing, so a cut that reads a record never
  uses more of its budget than one that does not.

### Area from the operands

A `Cut` and a `Union` read their area the same way (`heldmass.BooleanArea`). A hole
drilled into a flat face of an exact plate then charges the rim of the hole, and
not the chording of the plate's own round edges.

Write `P` for the part of the first operand's boundary inside the second, and `Q`
for the part of the second's inside the first. Without a coplanar contact `P` and
`Q` are the two operands' patches and share only the rim. "Area beside a coplanar
contact" covers the other case.

- **Sum.** The boundary of a `Cut` is the target's less `P` plus `Q`. That of a
  `Union` is both operands' less `P` and `Q`. The held meshes obey the same sums,
  so the true area is the stated area of each kept operand, plus the held
  result's area, less the held area of each kept operand's mesh.
- **Unclear parts.** The held meshes sort each point of an operand's facet as
  inside or outside the other operand. Its true point may lie on the other side.
  Move both held boundaries to the true ones along straight lines: a point of
  facet `i` changes sides only when it meets the other boundary on the way, so it
  starts within `δ(i) + δ(j)` of some facet `j` of the other operand.
  `meshbool.CloseArea` sums the area of those parts over both operands, for each
  pair of facets, and no facet counts with more than its own area. It reads no
  held crossing, so it also covers an opening that the held facets do not show.
  Two faces that cross at an angle `θ` owe `2·(δ(i) + δ(j))/sin θ` for each unit
  of the rim's length on each side. Two that run side by side within their
  bounds owe the whole strip, and the reading is then not the tighter one.
  A pair of exact facets (`BoolMesh.Exact`) counts nothing: each is its own true
  piece, so neither moves and no point of one meets the other on its way.
- **Corner bounds.** A facet's `δ` is the largest vertex bound of its three corners. Where its true piece is the
  triangle on its corners' true points, the point with weights `λ` on the held corners moves to the point with the same
  weights on the true ones, at most `Σλ β` away. Such a facet counts only the points within the other facet's `δ` plus
  its own `Σλ β`, never more than with `δ`. This holds for a facet on a planar face that is clear of every chord of the
  face's curved trims (`topo.PlanarRecord`), of an operand whose rims are settled (`Payload.RimsSettled`, or one that
  is no faceted mesh), with no surface patch raising a bound. An edge shared with a facet off a planar face may stand
  for an arc, so both its ends keep the larger of their two bounds (`meshbool` `cornerDrop`, `Shifted.CornerA` and
  `CornerB`). A shifted call and one beside a coplanar contact read no corner bounds.
- **Weights.** A caller that reads another integral over the skin than its area gives each facet a weight
  (`Shifted.WeightA`, `WeightB`). A facet of weight zero counts nothing and still moves the boundary of its solid. The
  parts are parts of the held facets, so a weight proves nothing about the area of a true face. The partial cap chamfer
  reads its area so (modify-design §8.3.2).
- **Shifted second mesh.** A Boolean that shifts its second mesh makes no area
  reading and states the held area of the Boolean with the shifted mesh. That
  mesh stands for the moved operand (gap-tolerance §5.2), and the stated area
  promises one thing more, as the volume does: with its bound it also holds the
  area of the Boolean of the operands as given. Where two walls lie on one true
  surface, the shifted result keeps strips of both walls which that Boolean
  lacks. The unclear parts are therefore charged to its area slack too
  (`booleaneval.closeParts`, `meshbool.CloseAreaShifted`). A facet of the second
  mesh counts with its bound plus the shift, a flat one moves off its plane on
  record by the shift more, and two source planes prove a pair apart only with a
  gap wider by the shift. A piece that the retry grew by the factor `k` changes
  every area by `(1+k)²`, far from the other body too, so the moved mesh's own
  area slack holds `|(1+k)² − 1|` times the piece's held area and times the
  slack it came with (`boolshift` `shiftOperandMeshCore`).
- **Parallel flat sheets.** Under a shift two flat facets in parallel planes may
  pass through one another. A union and a common part keep exactly one of two
  sheets that face the same way, whichever is in front, and a cut keeps exactly
  one of two that face opposite ways (`meshbool` `keepsOneSheet`). The kept area
  then does not change at the meeting, and the pair counts only the parts within
  the reach of an edge where the other facet's flat sheet ends (`edgeParts`).
  The other three kinds keep both sheets or none, depending on the side, so
  they count in full, unless the operand's own plane shows that the move changed nothing (`staysOnItsSide`): the sheet
  lay strictly on the same side before the move, or exactly in the other sheet's plane and the held one lies on the
  side that keeps neither. The three held corners must lie on that side; the move rounds them, so they need not lie in
  the plane on record. The rule reads the facing from the exact normals. A plane on record does not say which side of
  it is outside, so its normal is turned by the winding of a facet wider than twice the largest vertex bound of its
  corners, the facet itself or another of its face in the same plane (`sheetReader.outward`). How far the piece lies from
  the facet or the face proves no corner. With no such facet the pair counts in full. The rule applies only where the
  second mesh names the exact images of its operand's planes (`boolshift.MovedPlanes`), since those keep every normal.
  A sheet is a facet whose true piece lies in a named plane (`flatSheet`): the
  plane on record with no distance, or the one `BoolMesh.SheetOf` names for the
  whole face: a plane parallel to its tag for a flat face that states a departure
  along its normal only, and otherwise the plane through three of its corners
  (`facetedrecord.ClosestFacePlane`), with a bound on how far the true plane is
  turned from it. The held corners need not lie in it. The kinds that keep one
  sheet also read two sheets whose planes differ by a sine of at most
  `sheetTilt`, with twice the stated turn of each added: over one piece
  of ground the two differ in area by less than that sine, which the pair
  counts on top of the edge parts, and the kept parts meet along the line
  where the planes cross with no wall between. The side-dependent kinds need
  exactly parallel planes and held corners that lie in them. A sheet goes on
  across an edge to a facet of the same face or one whose named plane is its
  own; at every other edge it ends and the edge part counts.
- **Error of a face.** What remains is the difference between the true and the
  held area of the faces of `P` and `Q`. Faceted-vertex-bounds §4.2 bounds it by
  the area the face's boundary sweeps when it moves, plus the chord deficit of
  its facets. The rim is settled by the unclear parts. An edge between two faces
  of one operand moves by at most the larger bound of its two facets and sweeps
  at most that times its length. It borders two faces and counts twice. The edge
  counts with its held length and its length bound
  (`proofbound.ChainLengthBound`).
- **Which facets.** A true point of `P` lies in the box of the second operand's
  true body, and the facet that stands for it lies within its own bound of that
  point. So only a facet whose box, grown by its bound, meets the other
  operand's box is read. That box is first grown by twice the largest bounds of
  both operands, so that it holds every unclear part and what it lies close to.
- **Chord deficit.** Tessellation §2 makes an operand's `areaSlack` hold for any
  part of its surface, so a patch owes at most the whole of it. Where the mesh
  says which facets hold which part of the slack (`topo.SlackRuns`, tessellation
  §10.2), a patch owes the whole less the shares of the groups with no facet
  read, and less the part of an along-line share that lies outside the other
  operand's grown box. A facet of a
  planar face owes none of it where the part read is clear of every chord of the
  face's curved trims by the planar record's reach: there the true face is the
  triangle on the true points of the facet's corners. Such a facet counts with
  its planar bound, and adds what that bound can move its own area
  (`proofbound.PerturbedTriangleAreaAllow`).
- **Rounding.** The sums hold for the exact Boolean of the held meshes, and the
  result holds its corners as floats. The bound adds the area the result's weld
  dropped or a split changed (`StitchedMesh.RoundingAreaBound`). It adds how far
  the move of a corner from its exact point to its float, a weld included,
  changes the area of each facet that stays (`StitchedMesh.MoveArea`). It also
  adds each kept operand's own area bound and the rounding of the float sums.
- **Openings the mesh does not hold.** The mesh's own area bound moves the edges
  the mesh holds. Where a round tool runs just under a face, the true tool may
  break through it while the held one does not. The true result then lacks a
  strip of the face and a strip of the tool's wall, and no held edge shows it.
  So all the unclear parts are added to the payload's `AreaSlack`, for a `Cut`,
  a `Union` and an `Intersect`. The body, each of its faces, a copy and a later
  Boolean read that slack. The parts beside a held crossing are added too: a
  crossing does not show that the facets hide no second opening near it.
- **Pairs proven apart.** A pair of facets charges nothing where their source
  planes prove the held and the true pieces apart on opposite sides of one plane
  (`separatedSourcePlanes`). Each held point then moves to its true one inside
  its own half-space, so the two pieces never meet on the way. A foot that stands
  1e-13 mm off a block's face owes nothing for that face.
- **Touching walls.** A flat face and a round wall that at most touches it charge nothing (`besideWall`). Three facts
  are read in exact arithmetic. The flat facet lies in its plane, both held and true. The whole cylinder of the wall lies
  on one closed side of that plane, tangent to it at most. The wall facet's held corners lie on that side too, and not all
  of them in the plane.
  - Plane and cylinder must be the true ones to the last bit (`BoolMesh.ExactSurfaceOf`, `booleaneval.exactSurfaces`). A
    tag with no stated departure does not prove that, because a build rounds the lift of its origin: a wall that passes
    a flat face by `h` leaves an opening `2·sqrt(2·r·h)` wide. A flat face needs an exact `TruePlane`. A wall needs an
    operand that is a prism, and a rim about the tag's origin whose `CurveBound` is zero, which covers the lift, the
    axis, the radius and the section's displacement. Any other wall is charged. So is a face that chords a curve or may
    denote another surface (`ChordAllow`, `DenotationMayDiffer`), such as the flat wall of a chamfered curved loft.
    Where the wall's operand is no prism (`BoolMesh.NoExactCylinder`), no surface of the pair is read.
  - A point of the flat facet then stays in the plane on its whole way.
  - A point of the wall facet starts strictly on that side, apart from a corner or an edge in the plane. It ends on the
    same closed side, so it stays strictly there until the end of its way. The points of such an edge have no area, and
    the rod beside them stays on its side, so where they slide over the flat face no point of it enters the rod. The
    facet across the edge is read, and charged, on its own.
  - So the two never meet before the end. A meeting at the end is a contact of the two true boundaries, along a line
    or a piece of one, and it moves no area from one side to the other.
- **Flat faces.** A facet whose true piece lies in a plane on record (`truePlane`) moves along that plane, apart from
  the little its corners and its true piece lie off it. A
  held point and its true point differ along the plane's normal by no more than the corners and the true piece lie
  off the plane, and across it by the facet's bound. Two points that meet on the way differ, along the normal of
  either held facet, by at most both moves along that normal. So the slab about a facet's plane is that wide, and
  not the whole reach (`facetMove`). An exact tool face that crosses a planar face square owes nothing, and the
  planar face owes a strip twice its own bound wide.
- **Cylinder walls.** A facet whose true piece lies on a cylinder on record has its held points inside that cylinder
  and its true points on it. The distance from the axis is convex, so a held point moves away from the axis, apart
  from what its corners lie outside the cylinder and what the facet's normal turns from the direction away from the
  axis. The slab about such a facet's plane keeps its width on the outer side and is that narrow on the inner side
  (`closeRegion.cylinderSide`). An exact face that crosses the wall owes a strip one bound wide, not two.
- **Gaps of a wall.** A point of such a facet that lies a gap `g` inside its cylinder moves at least `g` away from the
  axis, less what that direction turns on the way. Of its bound `b` only `sqrt(b² - g²)` is left square to that
  direction. Along a direction at cosine `c` to it the move has at most `b` where `b·c` reaches `g`, and
  `g·c + sqrt(b² - g²)·sin` otherwise; the least is the same for the opposite direction, negated. The facet is read
  in eight strips along the axis, each with its smallest gap and its largest cosine (`closeRegion.cutStrips`,
  `gapStrip.along`). The gap is highest in the middle of a facet, where the facet's bound is the gap itself.
- **Rounding of a clip.** `closeRegion` clips a facet to the half-spaces about another one in floats. Write `u` for
  2⁻⁵³, `s` for the largest sine of the triangle that names the half-spaces, and `L` for `size`, the sum of its two
  edge lengths there and of the largest corner read. Write `W` for the edge lengths of the facet a strip of a wall is
  cut from, 0 for a whole facet. Only a reach below `2L` cuts anything, because every reading is at most `L`.
  - Any float vector `n` bounds the points near a triangle by the largest `n·p` over its corners plus the reach, so
    only that largest value matters, not whether `n` is the true normal. The cross product of the edges is off by
    `3u` of the product of their lengths and is `s` of it long, so the corners read at most `10u·L/s` past the plane.
  - The reach along `n` rounds by `8u·L`, the sum of the limit by `4u·L`, and a dot product by `4u·L`.
  - A clipped corner is found from two corners read `4u·L` off, by a ratio that is off by `4u` of itself. It lies within
    `5u·L` of a point of the edge, whose reading is within `20u·L` of the limit. After the first difference and seven
    clips a corner is off by at most `36u·L`. A strip's corners come from two more clips at the scale `W`, so
    they are off by `11u·W` more.
  - These add up to `(82u·L + 11u·W)/s`. The reach is widened by `256u·(L + W)/s` (`clipRound`), so no point within the
    reach is cut off.
  - Corners that each move by `36u·L + 11u·W` change the area by at most that times the outline, which is at most `2π·L`
    long: `227u·L² + 70u·L·W`. The area is widened by `256u·L² + 128u·L·W`.
  - A clip with corner bounds starts again from the whole facet and carries at each corner its drop, `δ - Σλ β`
    (`clipDropped`). A clipped corner takes its place and its drop from one ratio, so both stand for the same weights
    `λ`, however narrow the facet or far the other one. No slope of the drop is computed. A reach below `2L + δ` cuts
    here, so the terms above grow by the same counts of `u·δ`: `8u·δ` for the reach, `4u·δ` for the limit, `4u·δ` for
    the sum with the drop and `4u·δ` for the ratio. A carried drop is off by at most `3u·δ` a clip, `21u·δ` after
    seven. Each corner's drop is `2⁻⁴⁰·δ`, or `8192u·δ`, below its exact value, which covers them.
- **Limit.** The result still does not hold such an opening as a face. Where the
  wider bound stays within the tolerance `Verify` reads the body as `Sound`,
  although a narrow opening within the held bounds may be missing. The body's
  four readings and the areas of its faces cover it.
- **When.** It runs where the volume route does, on an unshifted pair, and also
  beside a coplanar contact for a `Cut` and a `Union`.
- **Common part.** The boundary of an `Intersect` is `P` plus `Q` and nothing
  else, and the held result is the held `P` plus the held `Q`. So its true area
  is the held result's area, within the unclear parts and the error of the faces
  of `P` and `Q` (`heldmass.CommonArea`). No operand's stated or held area
  enters.
- **Publishing.** `heldmass.TighterArea` follows the volume's rule: the new area
  replaces the mesh's only under 63/64 of its bound, and two readings that no
  value satisfies are a refusal. Face areas keep their own bounds.

#### Area beside a coplanar contact

Two operands whose faces share a patch of one plane, such as a boss that stands
on a plate, have no located volume errors. A `Cut` and a `Union` still read
their area from the operands.

- **Sum.** Each boundary also loses the patch: both copies where the faces point
  opposite ways, one where they point the same way. The held Boolean drops the
  held patch by the same rule. So the sum above holds with `P` and `Q` taken to
  be everything the result drops from each operand.
- **Unclear parts in one plane.** Take facets `i` and `j` of the two operands
  whose true pieces and held corners all lie in one plane (`meshbool.onePlane`).
  Both faces lie in that plane, held and true, so the held and the true patch
  differ only beside an edge where a flat sheet ends. A sheet does not end across
  an edge to a facet in the same plane that faces the same way
  (`sheetReader.edgeParts`). Such an edge lies within its move `m` of the true
  one: the largest bound of the facet, of the facets across its edges and of its
  corners (`BoolMesh.edgeMove`, faceted-vertex-bounds §4.2). So the pair owes
  only the part of `i` within `δ(i) + m(j)` of the ending edges of `j`, and the
  like for `j`. The part of the true patch outside both held facets lies in the
  strips the edges sweep, which the face error charges. A side wall that rises
  from such an edge is read as its own pair. Where neither edge states a move,
  nothing says where the true trim runs, and the pair counts in full, as do
  facets in planes that are not proven one. Only this reading applies the rule
  (`meshbool.Shifted.OnePlane`).
- **Publishing.** The reading is published alone (`topo.Body.ReadArea`), and
  only where it is tighter and its interval meets the body's own. The body's own
  area and the payload's `AreaSlack` are what they are without the reading, so
  faces, copies, later operations and every other verdict read the same values.
  A later reading beside a coplanar contact takes an operand's published area as
  that operand's stated one.
- **Never a refusal.** The `Boolean` stands without this reading. A reading that
  fails or disagrees is dropped, cancellation aside, and no reading is made
  under a carried work budget, whose steps a later pass may need.

A cut that crosses a round wall still owes that operand's whole area slack. A
tighter bound there needs each mesher to say where its area error lies.

### Area of a chamfered prism

Cutting a cone ring off the corners of a flat-sided prism, as on a hex nut or a bolt head, leaves a mesh whose area
bound stacks the chording of both operands, once for each cut. The true area has a closed form in the two source
records, so such a `Cut` states that instead (`internal/chamferarea`). Only the body's area changes.

**Input class.** Every test is exact on the recorded floats, with no tolerance. Anything else keeps the mesh's reading.

- The target is a solid prism that no transform or operation rounded: identity placement, no section or level
  displacement, a frame whose axes are signed coordinate axes. Its outer loop is whole line segments and each hole a
  whole circle. Or the target is the result of one such `Cut`, still carrying this reading's record.
- The tool is a revolution that denotes exactly one turn (`revolveangle.Sweep.OneTurn`), placed the same way, of a triangle of whole line segments about an axis that is a
  signed coordinate direction along the prism's sweep.
- In axis coordinates `(ρ, w)`, `w` the depth from an end face of the prism into it, two corners `P0`, `P1` of the
  triangle have `w < 0` and one, `P2`, has `w > 0`. The side `P0 P2` meets `w = 0` at `ρ = b > 0` and rises by `t > 0`
  per unit of `ρ`. `P0.ρ` is below `b`, and `P1.ρ` and `P2.ρ` are at least `R`, the distance from the axis to the
  farthest corner of the outline.
- The axis lies inside the outline, every outline line is at least `b` from it, and every hole lies strictly inside
  radius `b`.
- The cut's depth `h = t·(R − b)` is below the prism's height `H`. A second cut is at the other face, and the two
  depths together are below `H`.
- The `Cut` shifted no operand.

**Removed set.** For `0 ≤ w ≤ P2.w` the triangle's section runs in `ρ` from the side `P0 P2` to the side `P1 P2`.
`P1 P2` has `ρ ≥ R` at both ends, so up to `ρ = R` the tool is `ρ ≥ b + w/t`. No point of the prism has `ρ > R`, and
`h ≤ P2.w`. So the tool takes from the prism exactly the points with `0 ≤ w ≤ t·(ρ − b)`. Nothing of the tool at
`w < 0` is in the prism.

**Area.** Let `O` be the outline, `P` its area and `D` the disk of radius `b` about the axis. `D` lies in `O` and holds
every hole, so the set taken away stands over `O − D`, a region of area `P − πb²`.

- The end face at `w = 0` keeps only `D` less the holes. It loses `P − πb²`.
- The cone is the graph `w = t·(ρ − b)` over `O − D`. It adds `(P − πb²)·√(1+t²)`.
- Each outline side loses a strip of height `t·(ρ − b)`, which is not negative as its line is at least `b` from the
  axis.
- No hole, no other face and not the other end face is touched, since `h < H`. Two cuts at opposite faces with
  `h1 + h2 < H` take away sets that do not meet, so their changes add.

For a side from `q0` to `q1` write `e = q1 − q0`, `L = |e|`, `v = q − c` from the axis point `c`, `k = |v0 × e|`,
`d = v·e` and `r = |v|`. The distance of the side's line from the axis is `p = k/L`, the position along it from the foot
of the perpendicular is `x = d/L`, and `ρ = √(p² + x²) = r`. Then

```
∫ (ρ − b) dx = d1·r1/(2L) − d0·r0/(2L) + k²/(2L²)·(asinh(d1/k) − asinh(d0/k)) − b·L
```

The uncut prism's area is the interval of the value and bound its body states, and each cut adds
`(P − πb²)·(√(1+t²) − 1) − t·Σ∫`. `P`, `b`, `t`, `c`, `d`, `k` and `L²` are rationals. The square roots, `π` and
`asinh` are enclosed (`proofbound.SqrtInterval`, `AsinhInterval`), so the sum is an interval that holds the true area.
The body states a float in it with the farthest distance to either end as the bound. The same reading is carried to the
next cut as the interval, not as the float.

**Publishing.** The reading replaces the mesh's only where it is tighter (`heldmass.TighterArea`). Where the two do
not meet, the mesh's reading stays and no record is kept: the reading never refuses a `Cut`. The record names the body
it was read for, so a copy or a placed image ignores it. A placement keeps the area itself (`heldmass.MappedArea`).
The body still publishes what its open surface checks add to any stated area (`topo.Body.PublishedArea`).

### Area of coaxial rounded prisms

A bead around a rounded plate, or a rib around a rounded post, is a `Union` whose true area has a closed form in the two
source records. `chamferarea.ApplyUnion` states it. Only the body's area changes.

**Input class.** Every test is exact on the recorded floats, with no tolerance. Anything else keeps the mesh's reading.

- Each operand is a solid prism that no transform or operation rounded, as for a chamfered prism above, with no hole. Its
  whole outline may be chamfered at either end (`capblend.Payload.PlainChamfer`), with exact setbacks.
- An outline is whole arcs and whole lines in turn, at least three of each. Each arc turns left by less than a half turn.
  Each line is square to the radius at both its ends and equals the step between the two arcs' centres. The next arc then
  starts at the same offset from its centre as the last one ended, so all arcs have one radius `r`, a rational. The outline
  is the convex polygon of the centres, the core, grown by `r`.
- Both frames have the same section axes, and both cores have the same corners in the same order.
- The `Union` shifted and seated no operand, and no gap along the sweep parts the two.

**Section.** A chamfer takes the outline in by an amount linear in the height, about the same centres. So an operand's
section at height `z` is the core grown by a radius `r(z) > 0`, linear between a few heights. Of two such sections the one
with the larger radius holds the other, so the section of the `Union` is the core grown by the larger radius.

**Area.** Let `A` and `L` be the core's area and perimeter. The core grown by `r` has the area `A + L·r + π·r²` and the
perimeter `L + 2π·r`.

- A stretch over which the radius goes linearly from `r` to `q` while the height rises by `h` has the area
  `(L + π·(r + q))·√(h² + (q − r)²)`: a flat strip along each side and a part of one cone or cylinder about each corner.
- A step from `r` to `q` at one height is a flat ledge of the area `(L + π·(r + q))·|q − r|`, the same form with `h = 0`.
- The two end faces are such steps from the radius 0, plus `A` each.

The heights are those of both records, and those where the two radii cross. They are rationals, as `A` is. `L`, `π` and the
roots are enclosed, so the sum is an interval that holds the true area. It is published as above, only where it is tighter.

### 9.1 A `Cut` that lost a point of its true boundary

`facetedrecord.Payload.MeshBound` states that every point of the true boundary lies within it of a facet. A flat side of one
operand can pass between the tip of the other's round wall and the held chord there: the arrangement then keeps no facet near
a part of the solid that is there. `booleaneval.LostCutPoint` refuses such a result. It proves one point `p` of the true
boundary of `Cut(R, F)` and refuses when every facet is proven farther from `p` than `MeshBound`. An attempt on the operands'
own places that kept no facet at all is refused in place of the empty result once `p` is proven.

**It may only refuse.** Where it proves no such point, the `Cut` keeps the answer it had, and that says nothing about other
slivers. A part of the true result can still be missing where

- the operation is a `Union` or an `Intersect`, or the round body is the tool of the `Cut`;
- an operand was moved, grown or seated, or the result comes from a replay or another route;
- `R` is no straight prism, its section is displaced or holds a curve other than a whole line, arc or circle, or a level of it
  has no known denoted value;
- the side of `F` is not exactly parallel to `R`'s axis, or it is neither a wall of a straight prism that the whole section lies
  behind, nor a cap of a straight prism, of a plain loft or of a mesh result that carries one for its whole body. The caps of a
  revolve are not asked, since their reading (`meshbool.RevolveCapSides`) has no work limit;
- the tip lies past the side by eight chord tolerances of the pair or more;
- the tip is not proven to stand alone between the ends of its arc, two neighbouring segments record different points where
  they meet, or the work ends.

**When.** `booleandispatch.meshBody` asks at its end, after the merge, the build and the last context check, so every older
refusal comes first, and only for a `Cut` without `Evaluation.Shift`. An empty result leaves `meshBody` before that: there it
asks on a `BooleanExpectedEmpty` without `AppliedShift`, and keeps that error unless the point is proven or the context ends.
`BodyScaled` treats the refusal as any other of `meshBody`: an attempt at a preferred chord is followed by one at the pair's,
and the side notch may still build the result exactly.

**The point.** All steps are exact rationals but two square roots, which are outward intervals.

1. `F` lies in a half-space `n·(x − o) <= 0`. Either it is a cap side that speaks of the whole body, or it is a wall: the wall's
   line gives the linear function, the inverse transpose of the map of §5.1 carries it to the world, `supportedSection`
   proves the outer loop behind the line and MUST return that very segment among its supporting walls, and the construction
   token binds the segment to the built face. A wall is proven last.
2. `sectionSupport` pulls the plane back to `f = u·x + v·y + d` on `R`'s section. The tip is
   `p = c ± (u, v)·sqrt(r² / (u² + v²))` with `r² = |Start − c|²`, or the circle's radius. Its ray lies strictly inside the open
   natural counterclockwise span from Start to End, a span past a half turn included; an arc whose end rays coincide is left out.
3. `f(p) > 0`, so `p` is strictly outside `F`, and `p` is off every other segment of every loop and off every junction path of
   §4. Consecutive segments must share one recorded point `J`. The path there is the chord between the two denoted ends, so it
   lies within `||End − c| − r|` of `J`, and `p` must be farther from `J` than that. Near `p` the true result is then bounded
   by this one wall.
4. The height is one half, one quarter or three quarters of the way between `R`'s denoted levels, tried one after another. The
   exact map gives a box. `q` is its rounded middle; `ρ` takes the distance from `q` to the farther end on each axis and adds
   them up outward as a root of squares, since `q` need not lie in the middle.

**The distance.** The limit is `MeshBound + ρ`, rounded up. A facet is far when its largest gap to `q` along one axis, rounded
down, passes the limit, or else when the exact squared distance to the closed triangle passes the limit's exact square.
Equality, a facet that cannot be read and an unusable bound all keep the result.

**Work.** A search filter in floats, with slack for its own rounding, leaves over the tips past the side by less than eight
chord tolerances of the pair, which it reads from the two bounds boxes alone. It proves nothing. One work budget polls the
context every 256 steps and is charged at each face, carried cap side and facet that the reading of the cap sides visits, and
before each side, arc, tip, height, loop, segment, junction, supporting wall and facet of the result. A loop is charged at every
visit, also where it is one whole circle and has no junction. Its own limit ends in the `Cut`'s answer. A cancelled context that a poll, or
the one check at the end, sees returns its error. The refusal is `BooleanExpectedContact` without contact data, so no move
follows it.

### 9.2 An empty result is proven of the solids

Facets lie off their solids, so a mesh evaluation that keeps no facet says nothing of an overlap, or of a skin left by a
`Cut`, thinner than that. `booleaneval` marks such an empty result with `BooleanExpectedError.Missed`: the two meshes'
symmetric-difference volumes together, since a point in which the true result and the held one differ lies where one mesh
differs from its solid. The result of an exact route carries no mark and stands.

`verifyrun.ConfirmEmpty` keeps a marked empty result only with a proof, asked with the checks a modeling operation leaves to
`Verify` switched on, because an empty result has no body that `Verify` could check:

- **`Intersect`:** the widened boxes share no inside, or `Verify`'s pair proof ends with no overlap, no diagnostic and nothing
  undecided. A touch is such a proof only where it is exact.
- **`Cut`:** the target's widened box lies in an exact box tool, the history or the pair proof puts the target inside the tool,
  or an unmoved `Cut` that passed the proximity gate keeps no facet. `agent-docs/interference-design.md` §6.1 holds for the
  target and the outside of the tool.

An `Intersect` that the facets refuse as a contact, before any facet is kept, asks the history certificate alone
(`historySeparated`, `agent-docs/interference-design.md` §3.2). It compares records in exact numbers and runs no second
mesh evaluation of the pair. Its box test reads `StatedBounds`, which can settle an operand's pending surface checks and
rebuild held operands for them. Where it proves the interiors apart the result is empty, and otherwise the refusal stands.

Without a proof an empty result is `BooleanExpectedUnprovenEmpty`, published as `BooleanUnsupportedContact`. Its message states the
most volume in question: `Missed`, and for an `Intersect` no more than the widened boxes share. `IntersectionVolume` returns 0
with that bound. A crossing is never dropped on doubt.

## 10. Verify — how each answer is computed

- **Feature-built bodies** are valid **by construction, and the proof is the
  construction**: a prism/revolve over a sketch-proven-closed, decad-recorded
  region is watertight and manifold structurally (every edge bounds exactly
  two faces by the build tables of §5/§6), and cannot self-intersect when the
  revolve side condition holds. `Verify` still runs the structural audit (an
  invariant check, cheap) but its verdict is decided, not sampled. All
  quantities Exact → the tolerance gate passes them at any `rel`.
- **Faceted bodies** are judged per verification §6 and payload verification
  §5/§6: exact held-mesh facts plus an internal source certificate, with a BVH
  proving every remote triangle/triangle and nonadjacent trim-edge distance.
  A clean complete certificate whose remote feature scale exceeds twice its
  boundary displacement proves validity; a shallow defect remains `Suspect`.
  The tolerance gate is then applied to every bounded result the report
  carries; `Approximate` alone never assigns `Suspect`. The body's gate
  diameter is cached from the greatest distance between any two vertices in
  the complete held faceted payload, not from the smaller set exposed as B-rep
  boundary-loop vertices, and is published through verification §3's shared
  reader, which rounds that distance toward zero. A placement rebuild recomputes the diameter after
  transforming the payload vertices and polls its context through the
  quadratic scan. The area floor sums each unique topological edge's held
  length once, never its two coedge uses.
- **Pairs**: use the four-way relation and proof order of
  `agent-docs/interference-design.md`. Bounds separation or the analytic clearance
  kernel proves disjoint/touching; nesting and admitted crossings remain
  explicitly `boundaryaudit.PairOverlapping`, never folded into undecided. A strict
  full-containment or analytic equality certificate reuses an operand's
  volume. Every other candidate overlap runs the read-only `OpIntersect`
  evaluator and emits a row
  only when the volume interval proves positivity (`Value - Bound > 0`). Empty,
  contact, unsupported, or coarse results remain undecided and read `Suspect`;
  internal failures return from `Verify`. The proofs are box
  disjointness, analytic clearance and read-only transversal intersection
  volume; the interference design lists the pairs still undecided.
- **Wall thickness / undercuts / min radius**: the analytic surveys of
  verification §6, answered outright on this evaluator's own payloads
  (`internal/verifyrun/survey.go`, `internal/survey2d/`, `internal/revolvesurvey/`): prism/revolve wall reduces exactly to the 2D
  spanning-disk problem (a prism's profile with the height as the vertical
  fit; a revolve's meridian section, mirrored for a full turn, where an arc
  centred exactly on the axis and its mirror read as one circle). `Verify`
  passes one shared work counter through the prism/revolve survey; candidate
  generation streams each disk directly into validation, and generation,
  validation, containment, and boundary scans all poll that counter. A
  canceled context therefore aborts the survey and returns its error from
  `Verify`. Undercuts are per-face exact normal-range membership, and the min
  radius is the tightest concave principal radius. A cup uses its exact morphology theorem:
  exact zero for an allowance-qualified pinch, otherwise its shell thickness
  carrying that thickness's own millimetre-conversion displacement as the
  reading's bound (payload verification §4.1). The prism, revolve and cup wall
  readings are each charged what the map that places the record can stretch them
  (`proofbound.PlacementDefect`), so a wall of a turned body or of a tilted sketch
  plane does not read exact. The same map may move an angle. A corner, a pair of contacts or a cap wedge that lies
  that close to the draft allowance leaves the wall undecided. A solid Sweep along lines and
  arcs reads the least radius over the prism or Revolve of each run, the runs
  joining tangentially; a path that misses the given one and a run a later Cut
  rebuilt stay undecided. A straight prism with turned holes
  (`revolveinset.Payload`) reads the least of the section's concave arcs and of
  each hole's one curved wall, a cylinder about the hole's axis or a sphere
  centered on it; a turned host, a boss and any other wall shape stay undecided.
  The tool's walls are classified from their recorded coordinates about an exact
  plane-direction axis (`revolveaxis.Frame.Recorded`), never from rounded axis
  coordinates. Every radius read from a recorded section (a prism, Revolve, cup,
  cap blend, BRep face or band, and each Sweep run or turned hole) is charged the
  defect of its own placement (`proofbound.PlacementDefect`), so a turned body
  does not read exact; a placement too far from rigid leaves it undecided.
  A faceted body uses certified source-normal/curvature patches and bounded
  medial candidates. A payload or certificate the surveys cannot decide leaves
  the asked question undecided → `Suspect`, never a silent pass (payload
  verification §4/§8–§10).

`Verify` MUST run requested surveys before the total numeric gate, then apply
verification §3's field table to every present body reading. The gate compares
base-unit magnitudes and uses the inclusive `Bound <= rel × Ref` rule. One
shared scalar-gate path handles body scalar readings, `Clearance.Gap`, and
`Interference.Volume`; a gap-only shortcut MUST NOT become a second contract.
The wall interval verdict and undercut predicate verdict remain separate inputs
to status aggregation, as verification §6 specifies.

## 11. Increments

The evaluator implements every row of the table. An intent it cannot BUILD (a feature call, an
extent, a segment kind) is `ErrUnsupported` at the call (§2). A `Verify` question it cannot yet ANSWER
is accepted and reads `Suspect` (§10): an asked-but-undecided answer, never an error and never a
silent pass.

| # | Implemented |
|---|---|
| 1 | topology model, `Document` and private provenance wiring, `Extrude` for line/circle/arc profiles with `Distance`/`Symmetric`/`TwoSided`-of-distance-sides extents, mass properties (§4), `Transform`, structural `Verify` (validity by construction, quantities, tolerance gate; every pair undecided → `Suspect` unless box-proven disjoint) |
| 2 | `Revolve` (angular extents), selector vocabulary + resolution, the body-relative stops (`ToFace`/`ToFaceAngular`/`EdgeAxis`, `ThroughAll`/`ThroughAllSide`) |
| 3 | analytic clearance proofs and `WithClearances` (box-disjointness proofs already run from row 1, §10) |
| 4 | tessellation per `agent-docs/tessellation-design.md` + the exact-predicate mesh boolean, `Faceted` bodies, faceted `Verify`, `Tessellate`/`STL`/`OBJ`; supplies the geometry and bounds shared by public booleans and read-only interference evaluation |
| 5 | fillet/chamfer on analytic prism edges, shell |
| 6 | broader evaluator coverage, property tests, and fuzz tests for structural record validation |
| 7 | tapered extrude and `Draft`, per `agent-docs/modify-design.md` Part D |

Each later family owns its delivery table. Its rows have no evaluator increment number. What a family
has not implemented returns `ErrUnsupported` at the build, or reads `Suspect` for a verification question.

| Family | Delivery table | Not implemented |
|---|---|---|
| Free-form segments | `agent-docs/spline-design.md` §10 | spline Table R |
| Loft | `agent-docs/loft-design.md` §12 | N-section and guide-rail/centerline lofts; a loft case in the analytic clearance kernel; a non-constant-section wall survey |
| Sweep | `agent-docs/sweep-design.md` §12 | sweep Table D states |
| Coil | `agent-docs/helix-design.md` §11 | `CoilChain`, `SurfaceResult` and modify on a coil |
| Sheet bodies and surface operations | `agent-docs/surface-design.md` §14 | surface Table R |
| Payload verification (cup adapter, faceted validity, clearance, surveys) | `agent-docs/payload-verification-design.md` §13 | the stages that file marks design only |

Sweep reduces line spans to Extrude and circular spans to Revolve, then joins composite tangent paths
when exact frame transport and the conservative contact audit close.

## 12. Open questions

- **Free-form reach is decided.** `agent-docs/spline-design.md` owns it: the
  whole-entities-only scope, the exactness tiers, the refusals, and the upstream
  ask that retires `EllipticalArcSeg` (§9 there). `FitSplineSeg` is Tier A
  (Table F), and its own build-path refusal (R6) is retired (§10 P4b), not
  through any upstream ask.
- **Tapered extrude is decided.** `agent-docs/modify-design.md` Part D owns it: the sharp
  offset family, the admitted profile class, the audit that refuses a
  self-intersecting or collapsed far section, and `Draft`.
- **Modify reach is decided.** `agent-docs/modify-design.md` Part R extends increment
  5's modify ops with staged sub-items (RX/SX/BX/DX), including exact admitted
  cases and permanent `ErrUnsupported` boundaries; these stages do not consume a
  global evaluator increment number.
