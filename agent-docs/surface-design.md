# Surface Design

The sheet body and the operations that build, fill and close one: decad's
answer to Fusion's Surface workspace. A sheet body is a `Body` that encloses
no material region — a boundary on its own — and this document owns what one
is, which operations produce one, what every reading and every `Verify`
question says about one, and which Fusion surface commands this design
deliberately does not admit.

Companion contracts stay authoritative for their own areas:

- `agent-docs/api-design.md` owns the public model, the forward-compatibility
  invariants, and the sketch-profile seam;
- `agent-docs/evaluator-design.md` owns topology construction, atomic commits, and
  payload dispatch;
- `agent-docs/verification-design.md` owns what a report means and how every reading
  is gated;
- `agent-docs/tessellation-design.md` owns the mesh contract and boolean admission;
- `agent-docs/interference-design.md` owns the pair relation and its proof paths;
- `agent-docs/loft-design.md` §6 owns the exact crossing audit §6.4 below reuses;
- `agent-docs/sketch-seam-design.md` owns profile authentication and recording;
- `agent-docs/surface-intersection-design.md` owns `Trim`, `Extend` and `Split` over a
  pair whose two sweeps share one generator — the class §1.1's own bullet names.

Ten tables are normative:

| Table | States | Section |
|---|---|---|
| **K** | the body kind, and what each `Kind()`/`IsSolid()` pairing means | §2.1 |
| **W** | what each surface-result feature builds, omits and orients | §4.2 |
| **J** | when two free edges join | §6.2 |
| **C** | what a stitch returns | §6.3 |
| **R** | refusals and their sentinels | §7 |
| **V** | what `Verify` says about a sheet body | §9.1 |
| **X** | which existing operations admit a sheet | §11 |
| **A** | the contract amendments this design forces | §12 |
| **G** | what a chain-fed feature builds, mints and orients | §13.4 |
| **D** | delivery, and what each increment lands | §14 |

## 1. Scope

### 1.1 What this design admits

- a **sheet body** — a `Body` whose boundary encloses no material region (§2);
- **`SurfaceResult`** on `Extrude`, `Revolve`, `Sweep` and `Loft`: the
  feature builds its wall set and omits the faces that exist only to close the
  solid (§4);
- **`PatchProfile` / `PatchEdges`** — a planar face from a recorded profile, or a planar fill of a
  closed chain of a body's free edges (§5);
- **`Stitch` / `Unstitch`** — joining sheets along free edges that are proven
  coincident, and splitting a body back into one sheet per face (§6);
- **`Thicken`** — building a solid from an admitted sheet's recorded generator
  and a stated wall thickness (§16);
- **`Offset`** — a second sheet at a stated normal distance from an admitted
  sheet, the source left live (§17);
- **`Extrude` / `Revolve` over a chain** — a ribbon from one open sketch
  curve, and an uncapped shell from an open chain revolved (§13);
- **`Sweep` over a chain / `LoftChain`** — a ribbon from one open chain swept along a
  straight path or a §15.8 line/arc composite path, and a ribbon ruled between
  two open chains on exactly-parallel planes (`agent-docs/sweep-design.md` §15,
  `agent-docs/loft-design.md` §16);
- **`Trim` / `Extend` / `Split`** — cutting a sheet against a body, lengthening
  a ribbon to one, and cutting a solid into one body per piece with a sheet,
  over a pair whose two sweeps share one generator: two prisms along one
  direction, or two revolves about one axis. Such a pair meets along the sweep
  of a 2D crossing `sketch` certifies, so its topology is decided by a flag and
  nothing is fitted (`agent-docs/surface-intersection-design.md` §2);
- what every reading, every `Verify` question and every export says about a
  sheet body (§8, §9, §10).

### 1.2 What this design names and stages

Each command below builds part of its reach and refuses the rest. The second
column names what a caller reaches and §1.1 lists; the third names the refusal
a caller reads for the rest.

| Command | What builds | What is still staged |
|---|---|---|
| `Thicken` | §16.1's admitted sheet families build | Holed or placed composite sweeps, chain sweeps outside §16.8's classes, loft, stitched, `PatchEdges` and `Unstitch` sheets refuse under R24; §16.8 names their missing proofs |
| `Trim`, `Extend` | `Trim` over a receiver whose section is one closed loop and `Extend` over a chain ribbon, in the prism family and the revolve family alike (`agent-docs/surface-intersection-design.md` §2.2) | That document's §4 states shapes outside the admitted class, and `agent-docs/api-design.md` §2.1 explains the refusal of a pair sharing no generator |
| `Split` | the prism family and the revolve family alike: one solid target, a sheet tool, and one solid body per arranged piece out (`agent-docs/surface-intersection-design.md` §8). A revolve piece charges its cut ends through that document's §7.2 | nothing is staged. That document's §4 states every shape outside the admitted class |
| `Sweep` over a chain | one straight span, one arc through the chain Revolve gates, or a §15.8 composite of tangent lines and exact coordinate-axis quarter and half turns that starts with a line, over a line-only source walk | Other composite paths refuse R34. Only §15.8's radial line/half-circle composite has a sheet mesh. A single-arc sheet meshes off-axis line and circular source chains with shared junction rings. `agent-docs/sweep-design.md` §15 states the reductions. Table D row 13 |
| `LoftChain` | a `LineSeg`-only correspondence between two exactly-parallel walks whose to-plane origin lies strictly on the from-plane's positive side (`agent-docs/loft-design.md` §16.6's PR L1) | a curved correspondence, R36, until §5.1's station generator there states each COMPUTED station's own side against the from-plane (that document's §16.2, §16.6's PR L2). A non-parallel plane pair refuses at R35, which §7 reads as a reach boundary rather than a queued build: the ribbon between two non-parallel open walks exists, and what this evaluator lacks is a stated positive side for it |

### 1.3 What this design refuses permanently

**A tolerant topology.** Fusion stitches surfaces within a tolerance and produces
tolerant topology — `BRepEdge.isTolerant` is that kernel admitting in public
that its geometry does not meet (`agent-docs/api-design.md` §2.1). decad joins two
free edges where coincidence is **proven** (Table J) and, under the document's
gap tolerance, where straight edges on planar faces miss by no more than it
(§6.2's gap-tolerance amendment). The second case records no tolerant topology:
the joined vertex holds one position, every vertex and face that moved carries
the distance as its own bound, and the result's volume, area and box state it.
Every other edge stays free, and a caller reads the residual free edges to see
what did not join. `ExactOnly` returns Table J to proof alone. There is no
per-call gap parameter.

**A fitted surface through a boundary — Fusion's Ruled and Boundary Fill.**
Both name a face whose interior no recorded entity generates. A boundary states
where a face ends and says nothing about what lies between, so the surface
through it is a choice of blending function — a fit — and
`agent-docs/api-design.md` §2.1 is why that is refused rather than staged: every
topology decision over a fitted surface is a floating-point sign test on an
approximation, and a flipped sign gives a nonsensical answer rather than a
slightly wrong one.

**The rule decad builds by is not "mint no geometry".** It mints a section
offset's lines and arcs (§16.2, §17.2) and a cap blend's cone patches
(`agent-docs/modify-design.md` Part R §8.3). The rule is a conjunction, and BOTH halves
must hold: every generated coordinate has a closed form it is proven equal to,
**and** every reading taken over it has a closed form too. A geometry meeting
one half and not the other is refused, so passing the first half is never the
admission.

A boundary-interpolating patch fails both. Its coordinates come from a blend
nobody stated, and its area integrand is the square root of a quartic even in
the simplest ruled case — the patch between two straight edges that are not
coplanar — so §8's rule that a sheet's `Area` is its faces' areas from the
engine that already computes each one has no engine to name. A ruled patch's area is
reachable only by a numerical integral swept at increasing resolutions until it
settles, and a quantity the repository can reach no other way has no closed
form here.
`agent-docs/spline-design.md` cannot state the missing rule either: its §2 admits
whole recorded entities alone and mints no curve, and its §7 fixes both
free-form surface variants as the exact extrusion or revolution of a recorded
curve — a one-parameter rigid motion that GENERATES the surface. A boundary
names no such motion (`agent-docs/spline-design.md` §7.1).

**Two intents a caller can already reach** without the fitted patch: a closed PLANAR boundary is `PatchProfile` or `PatchEdges`
(§5); a ruled wall between two recorded closed sections is `Loft` under
`SurfaceResult` (Table W), whose wall is flat triangles between proven
stations rather than a fitted surface; the same between two open chains is
`LoftChain`, whose pairing rule `agent-docs/loft-design.md` §16 states and whose
build Table D row 14 takes up; and extending a sheet from its own rim is `Extend`
(`agent-docs/surface-intersection-design.md`). What remains under the two Fusion
names once those are subtracted is exactly the fitted non-planar patch, which
is what this paragraph refuses. `PatchEdges`'s own non-planar chain is the same
refusal reached from the other side, and R6 carries it.

**What would have to exist:** a surface the
boundary DETERMINES rather than one a blend picks, with closed forms for its
coordinates, its normal, its area and its self-intersection test.

**This is not an upstream ask.** Every ask in `agent-docs/spline-design.md` §9 is an ask to `sketch`, and `sketch` is a
2D constraint engine that publishes no surface at all — no change to it reaches
either command. The change that would unblock these two is a new exact surface
kernel inside decad, which is a different engine rather than an increment of
this one.

### 1.4 Reverse Normal — named, and staged for no increment

**No shipped operation's result depends on which side of a sheet the caller
meant while leaving the caller no way to say so.** Reversing a sheet's
published normals and co-edge senses therefore closes no gap, and nothing is queued for it. Every operation that could read a side either reads none, or takes
the side as an argument:

- `Thicken` takes `ThickenSide` and changes no source face (§16.1). §16.4 owns
  why the side option and the result skin's outward normal are different
  questions.
- `Trim` takes `TrimSide`, which names which pieces of the receiver survive the
  tool's cut rather than a side of the receiver's normal; `Extend` names the
  end to extend through the edge-selector vocabulary; `Split` returns every
  piece and reads no side at all (`agent-docs/surface-intersection-design.md` §8).
- `Stitch` derives orientation combinatorially across welded edges and then
  fixes the sign of each connected piece from its own signed volume, or of a
  curved assembly from its flux, so it
  accepts no side and needs none (§6.3, §6.4). `Unstitch` carries each face's
  orientation forward unchanged (§6.5).
- `Union`, `Cut` and `Intersect` refuse a sheet because it claims no material
  to combine, which is a statement about volume and not about orientation
  (Table X).
- The undercut survey and `Face.NormalAt` read the orientation §2.3 decides at
  build, and that orientation is a determined consequence of the profile
  winding and sweep direction the caller already chose (§4.2).
- A sheet-against-solid `Clearance` row states the distance to the solid's
  boundary without asserting which side the sheet is on (§9.3), so no side a
  caller might mean changes the published answer.
- `STL` and `OBJ` write the facet winding the build decided, which §10's audits
  read; neither format's options carry a side.

**What would make it necessary**: an operation whose result depends on the
sheet's side and that cannot take that side as an argument. `Cut(solid, sheet)`
keeping the piece on the sheet's negative side would be one, and
`agent-docs/surface-intersection-design.md` §10 rejects it for exactly that reason,
giving the Split Body intent to `Split` instead. Until such an
operation is proposed, this entry names an operation rather than a gap. §16.4
states what a Reverse Normal would have to do if one ever is.

## 2. The sheet body

### 2.1 `BodyKind` — what the body is, beside whether it is sound

```go
// BodyKind states what a body IS: whether its boundary encloses a material
// region. It is decided by the operation that built the body, never inferred
// from the boundary afterwards.
type BodyKind int

const (
    // BodySolid — the body encloses a material region. Its region quantities
    // are the question; Volume and Centroid answer once validity proves the
    // boundary closed.
    BodySolid BodyKind = iota
    // BodySheet — the body encloses no material region. It is a boundary on
    // its own, and Volume and Centroid are ErrNotSolid for every sheet,
    // proven sound or not.
    BodySheet
)

func (b *Body) Kind() BodyKind
```

`Kind()` is a **decided** answer, so it is a bare enum and carries no
`Exactness`: `agent-docs/api-design.md` §6 exempts exactly the predicates the
evaluator decides — `IsSolid`, `IsConvex`, `IsOuter`, `IsVoid`, and §2.2's
`IsOpen` and `IsFree` — and this joins them. It is not a measurement of
anything.

**`Kind()` exists because `IsSolid() == false` already means two different
things, and conflating them is the confidently-wrong failure the whole project
is built against.** Table K is the whole of it:

**Table K — body kind against solidity**

| `Kind()` | `IsSolid()` | What the body is | What the caller does |
|---|---|---|---|
| `BodySolid` | `true` | a body built as a solid, whose boundary the evaluator proved closed | use its region quantities |
| `BodySolid` | `false` | a body built as a solid whose boundary did **not** prove closed | a defect: read `Verify`'s `Validity` diagnostics and change the model |
| `BodySheet` | `false` | a sheet, by construction — no defect is implied | read its boundary quantities; `Stitch` or `Thicken` it to reach a solid (§6, §16) |
| `BodySheet` | `true` | never produced | — |

The fourth row is structural, not a convention: a sheet encloses no region, so
no evaluator may prove one a solid.

**Closure is a property of the boundary; solidity is a claim about material.**
For an existing closed sheet, §6's `Stitch` makes that claim. So a **closed
sheet** is an ordinary state, not a contradiction: a full revolution built
as a surface closes and stays `BodySheet` (§4.1), because nothing has yet claimed material
inside it. `Stitch` is what makes the claim — a welded all-planar boundary that
closes returns `BodySolid` (Table C) — and a closed sheet that `Stitch` has not
run on, or that it refused to promote (R8), keeps its kind.

A chain extrusion can be tessellated with the certified curve stations in
`agent-docs/tessellation-design.md`; its mesh is a sheet and makes no occupied-volume claim.

### 2.2 Topology

A sheet body uses `agent-docs/api-design.md` §6.1's chain unchanged —
`Body` → `Lump` → `FaceShell` → `Face` → `Loop` → `CoEdge` → `Edge` → `Vertex`.
Three things it holds differently, and nothing else changes:

- **A `Lump` is a connected piece of a body, not a connected *solid* piece.**
  A sheet lump holds one shell, one per CONNECTED piece of boundary — never
  the whole face set regardless of whether it is actually connected. A holed
  profile built as a surface loses the caps that would otherwise join its
  outer wall tube to its hole wall tube, so the two become genuinely separate
  pieces and the body reports one lump per piece, exactly as a disconnected
  solid does. `Body.Lumps()` returning more than one still means the body is
  disconnected, on a sheet exactly as on a solid. The alternative — hanging a
  sheet's shells off the body directly — would give `Body.Shells()` two
  traversal paths and break the 1:1 map onto Fusion's own `BRepBody.lumps`
  that `agent-docs/api-design.md` §4 keeps deliberately.
- **A shell may be open**, and says so:

  ```go
  func (s *FaceShell) IsOpen() bool // true when the shell has at least one free edge
  ```

  `IsVoid()` is `false` on every sheet shell: a sheet bounds no cavity.
  This includes a closed sheet built by a full surface-result revolution or
  by patching its last free rim; closure alone makes no material claim.
  `IsOpen()` and `IsVoid()` are independent questions and neither implies the
  other.
- **An edge may be free**, and says so:

  ```go
  func (e *Edge) IsFree() bool // true when exactly one face is adjacent
  ```

  `Edge.Faces()` reports the actual adjacent-face count on every body, as it
  already does. What `len(Faces())` MEANS is now stated per kind:
  `1` is a free edge on a sheet and **non-manifold** on a solid; `2` is an
  interior edge on either; `3` or more is non-manifold on either.

A `Stitch`ed **solid** with more than one lump denotes the disjoint union of
the volume each lump encloses, never a shared or nested one: `FaceShell.void` is
hardcoded `false`, so a cavity — a void shell in the SAME lump as its outer
shell — is not a fact this evaluator records at all, and `Stitch` refuses a
boundary that would need one rather than publish a volume that double-counts
it (Table C, §6.4).

`Edge.IsConvex` needs no new rule. A surface-result feature's free edges are
exactly the rim edges `agent-docs/evaluator-design.md` §3 already decides — a wall's
own copy in the plane the omitted cap would have occupied — and they keep the
sense that rule gives them. A patch's free edges are its own boundary walk,
read the same way. An edge between two faces of a stitched body follows §6.4: one that
`Stitch` welded, or whose sheet it turned, reads the material angle where that is decided.

### 2.3 Orientation — which side is positive

**A sheet shell carries one consistent orientation, decided at build, and
`Face.NormalAt` answers on it.** Every face of a shell agrees across every
interior edge: two faces sharing an edge traverse it in opposite senses
through their co-edges, exactly as two faces of a closed solid do.

Where the positive side comes from is per-operation, and Table W states it for
each surface-result feature. Two rules cover the rest:

- a surface-result feature's sheet takes the orientation the **solid** would
  have had — the outward normal on each wall. Nothing new is derived, and the
  sheet of a body and the body agree face for face.
- a patch takes the sense of the boundary walk it was built from (§5).

A sheet whose faces cannot be brought into agreement is **non-orientable** and
is refused wherever it would arise, which is `Stitch` alone (Table R, R7).
No feature builds one.

## 3. Public API

```go
// Body kind and the two new decided predicates.
func (b *Body) Kind() BodyKind
func (s *FaceShell) IsOpen() bool
func (e *Edge) IsFree() bool

// A surface result from a feature that would otherwise build a solid: each of
// the four commands declares its own one-line method.
func (c *ExtrudeCommand) SurfaceResult() *ExtrudeCommand
func (c *RevolveCommand) SurfaceResult() *RevolveCommand
func (c *SweepCommand) SurfaceResult() *SweepCommand
func (c *LoftCommand) SurfaceResult() *LoftCommand

// A planar face on its own.
func PatchProfile(d *Document, s *sketch.Sketch, p *sketch.Profile) *PatchProfileCommand

// A planar fill of a closed chain of a body's free edges.
func PatchEdges(b *Body, sel EdgeSelector) *PatchEdgesCommand
func (c *PatchEdgesCommand) Do(ctx context.Context) (*Body, error)

// Joining sheets, and taking a body apart.
func Stitch(bodies ...*Body) *StitchCommand
func (c *StitchCommand) Do(ctx context.Context) (*Body, error)
func Unstitch(b *Body) *UnstitchCommand
func (c *UnstitchCommand) Do(ctx context.Context) ([]*Body, error)

// Turn an admitted sheet into a solid (§16).
func Thicken(b *Body, thickness units.Value) *ThickenCommand
func (c *ThickenCommand) Side(side ThickenSide) *ThickenCommand
func (c *ThickenCommand) Do(ctx context.Context) (*Body, error)

// A second sheet at a stated normal distance from an admitted sheet (§17).
func Offset(b *Body, distance units.Value) *OffsetCommand
func (c *OffsetCommand) Side(side OffsetSide) *OffsetCommand
func (c *OffsetCommand) Do(ctx context.Context) (*Body, error)

// A sheet from one open sketch curve. §13 owns all four; Extrude, Sweep and
// Revolve take the chain through Section (§13.2).
func LoftChain(d *Document, s0 *sketch.Sketch, c0 *sketch.Chain, s1 *sketch.Sketch, c1 *sketch.Chain) *LoftChainCommand

// The free-edge selector predicate.
func Free() EdgePredicate
```

Every one of these that takes a context bounds cancellation in its own
construction and audit paths, returns `ctx.Err()` unchanged before commit, and
leaves the document and every operand unchanged, exactly as
`agent-docs/api-design.md` §8 states for every other operation. `Extrude` and
`Revolve` over a chain take a `ctx` on the same terms: each checks it at entry,
between the record, extent and build steps, and inside the chain evaluator, and
a canceled call returns `ctx.Err()` before commit (§13.2).

`Stitch` and `Unstitch` consume their operands and register their results, on
`agent-docs/api-design.md` §6's uniform terms: `Stitch` retires every body handed
to it, `Unstitch` retires its operand, and a retired body stays readable. No
`*Document` appears in `Stitch`'s signature because a `*Body` carries its
owning document, which is what lets `Union` take the same shape.

`PatchEdges` retires its receiver and registers the filled body.
`PatchProfile` consumes nothing — it builds from a sketch profile, as
`Extrude` does. `Offset` consumes nothing either: it registers its result
and leaves its receiver LIVE, on the non-consuming terms `Copy` already
takes, because the offset sheet and the sheet it came from
are what a caller measures, stitches or thickens together (§17.1).

Worked, end to end — a closed box from three sheets:

```go
walls, err := decad.Extrude(doc, s, prof,
    decad.Distance{D: units.Millimeters(10), Dir: decad.Along}).
    SurfaceResult().Do(ctx)                   // 4 walls, 8 free edges
bottom, err := decad.PatchProfile(doc, s, prof).Do(ctx)  // 1 face at z = 0
// topSketch draws the same profile on the z = 10 plane.
top, err := decad.PatchProfile(doc, topSketch, topProf).Do(ctx)  // 1 face at z = 10

box, err := decad.Stitch(walls, bottom, top).Do(ctx) // Kind() == BodySolid
vol, err := box.Volume()                          // 60000 mm³, Exact
```

Each intermediate is a live body of the document until `Stitch` retires it, so
a caller can measure and verify the walls before closing them.

**That stitch closes because every coordinate in it is stated rather than
computed.** The walls' two rim levels come from the sketch plane and a stated
`Distance`, the patches' from their own sketch planes, and every plane-local
coordinate from the same recorded profile — so each rim edge and its matching
patch edge hold the same `float64` values with a zero bound, which is exactly
what Table J admits. A box built with a `ToFace` stop instead of a stated
distance does not close, because the stop's level is
computed and carries a bound (§6.2).

### 3.1 `Free()` — the free-edge predicate

`Free()` is an `EdgePredicate` and composes with every other clause:
`Edges(Free(), Circular())` picks the circular free edges,
`Edges(Free()).Exactly(8)` asserts the count a surface extrude of a rectangle
produces. It matches exactly the edges `Edge.IsFree()` reports.

It renders `free` in `agent-docs/api-design.md` §9's stable query rendering, so
`Edges(Free()).Exactly(8)` reads `edges(free).exactly(8)`, and a
`SelectionError` or a verification `Diagnostic` naming that query prints it
the same way.

On a body with no free edge — every solid, and a closed sheet — the clause
matches nothing, which is an ordinary `ErrNoMatch` at resolve, or
`ErrCardinality` under an assertion. It is never an error in itself.

## 4. Surface-result features

### 4.1 What the option does

**`SurfaceResult` builds the feature's wall set and omits every face
that exists only to close the solid.** It changes no wall, no measurement of a
wall, and no role: a wall face of the sheet is the same face, with the same
`side(i, j)` role and the same surface, that the solid would have carried.

That is the whole of the evaluator work, and it is deliberately small. Every
builder this option reaches already constructs its walls and its closing faces
separately — `internal/prismrecord/build.go`'s `prismrecord.BuildLoopSidesAs` walk beside its two caps,
`internal/revolveplan/build.go`'s swept walls beside its caps and seams — so the option
selects among faces the evaluator already has rather than asking it for new
geometry. No new surface is derived, so no new bound is derived either.

**A feature whose build mints no closing face returns a closed sheet, and that
is not a refusal.** A full revolution's wall set already closes — there is no
cap to omit — so `SurfaceResult` there changes no face and yields
`Kind() == BodySheet` with no free edge. §2.1's closed-sheet rule already
separates the two questions: the boundary is closed, and no material claim has
been made about it. §6 is where that claim is made, and `Stitch` on that one
body is how a caller reaches it.

### 4.2 Table W — per feature

**Table W — what a surface-result feature builds**

| Feature | Sheet faces | Faces omitted | Positive side | Free edges |
|---|---|---|---|---|
| `Extrude` | every `side(i, j)` wall | `capStart`, `capEnd` | the solid's outward normal on each wall | both rims of every loop |
| `Revolve`, partial sweep, profile clear of the axis | every swept wall | `capStart`, `capEnd` | the solid's outward normal on each wall | both cap-plane rims |
| `Revolve`, partial sweep, profile meeting the axis | every swept wall | `capStart`, `capEnd` | the solid's outward normal on each wall | both cap-plane rims; the on-axis edge belonged to the two omitted caps and goes with them |
| `Revolve`, full revolution, profile clear of the axis | every swept wall | none — the walls already close | the solid's outward normal | none; the result is a closed sheet |
| `Revolve`, full revolution, profile meeting the axis | every swept wall | none | the solid's outward normal | none; the result is a closed sheet |
| `Sweep` | every transported wall | the start and end section caps | the solid's outward normal on each wall | both section-plane rims |
| `Loft` | every `side(i, j, k)` wall triangle | both section caps | the solid's outward normal on each triangle | both section-plane rims |

A surface-result body's payload is the feature's own payload plus the flag
that its closing faces are omitted. `Transform` and `Copy`
re-evaluate it exactly as they re-evaluate the solid's (`agent-docs/api-design.md`
§8), and a copy carries the source's roles under its own producer identity by
the same copy-provenance rule.

`CapStart(b)` and `CapEnd(b)` on a surface-result body return well-formed
`FeatureRef` values that match nothing — the producer mints the roles, and the
faces that carried them are gone. That is the ordinary "the helper matches
nothing" outcome `agent-docs/api-design.md` §9 already describes for a full
revolution, and it needs no new rule.

### 4.3 What the option does NOT change

**`Bounds` is the solid's box, unchanged.** Dropping the caps cannot move a
box face. Every cap is a compact region whose boundary lies in the wall set,
and a box extreme over a compact region is attained on its boundary, so no
cap interior point reaches past the walls in any axis direction. The
evaluator reuses the existing per-payload extent readings (`internal/prismrecord/extent.go`,
`internal/revolveplan/extent.go`) verbatim, including their bounds.

**`Area` is the solid's area minus the omitted caps' areas.** Each cap area is
already computed and already carries its own bound
(`internal/prismrecord/build.go` stamps `capStart.areaBound`), so the sheet's area is a
subtraction of two quantities the builder holds, and its bound is their sum.
No area is re-integrated.

**Every wall's own readings are the solid's**, face for face: surface,
normal, area, edge lengths, vertex positions and every bound on them.

## 5. Patch

### 5.1 `PatchProfile` — a planar face from a profile

`PatchProfile(doc, s, p)` records `p` through the seam exactly as `Extrude` does
— the same authentication, staleness, foreign-entity and `TExact` admission
gates of `agent-docs/api-design.md` §7 and `agent-docs/sketch-seam-design.md`, with no
relaxation — and builds a **single planar face** on `s.Plane().Frame()`,
carrying the profile's outer loop and every hole loop.

The result is a one-face sheet body: `Kind() == BodySheet`, one lump, one open
shell, and one free edge per coalesced boundary walk — `coalesceWalksContext`
merges adjacent collinear line segments, so a rectangle drawn as eight
collinear halves yields four edges, matching what `Extrude` already does for
its rims.

Its positive side is the sketch plane's normal, which is the sense
`Direction.Along` names for that plane (`agent-docs/api-design.md` §7). The outer
loop walks counter-clockwise in the plane frame and every hole clockwise, so a
patch's walk is the profile's own, and `Edge.IsConvex` reads it by
`agent-docs/evaluator-design.md` §3's rim rule: a hole's edges are concave.

**Its `Area` is the profile's own region area from `internal/momentregion`**, net of
holes, with that engine's own exactness and bound — `Exact` for a line/arc
boundary, and the free-form tiers of `agent-docs/spline-design.md` §5 where the
boundary carries them. Nothing is integrated twice and nothing new is proven.
`Bounds` is the recorded boundary's box, lifted through the plane frame.

### 5.2 `PatchEdges` — a planar fill of one or more free-edge chains

`PatchEdges(b, sel).Do(ctx)` resolves `sel` against `b`, requires the result to be a set of
**free** edges of `b` that partitions into one or more closed chains, proves
each chain planar and simple **independently**, and returns a new body
carrying `b`'s faces plus one new planar face per chain. `b` is retired.

**The selection must partition into one or more closed chains, each proven planar
and simple on its own, rather than being exactly one closed chain.** A
one-chain rule makes the operation nearly unreachable on the sheets it was
written for: a surface-extruded plate's eight free edges are two congruent
rims, and no edge predicate separates them — `Free`, `Convex`, `Concave`,
`LongerThan` and `ParallelTo` match both identically, and `CreatedBy` keys on
the wall a rim bounds and so returns that wall's bottom and top edge together
— so `Edges(Free())` always resolves to both rims, and a one-chain rule
always refuses it, leaving capping a tube impossible even though that is
what the operation is for. There is no soundness cost to admitting more than
one chain: every chain is proven exactly as one would have been, on its own
edges alone, with no chain's proof reading another's.

Four gates, in this order, and each is reject-only:

1. **Every selected edge is free.** A shared or absent edge is `ErrDegenerate`
   (Table R, R4).
2. **The selection partitions into one or more closed chains.** Decided by
   vertex degree, counted over every selected edge's own use of it (an edge
   whose two ends coincide, a whole `Circle3`, uses its one vertex TWICE):
   every vertex the selection reaches must have degree exactly 2. A
   2-regular (multi)graph is a disjoint union of cycles, so this single
   condition is what proves the partition exists, not merely a necessary
   symptom of it. It admits two shapes a "shared with exactly two other selected edges" reading would refuse: a single CLOSED edge is a complete chain on its own (a whole circle shares its vertex with no OTHER selected edge at all), and a two-edge chain of two arcs over one vertex pair gives each of the two vertices ONE other edge. Any vertex at a degree other than 2 is `ErrDegenerate` (R5).
3. **Each chain is planar, proven exactly.** Every chain vertex lies on one
   plane, decided over the exact rational lift of `internal/proof/dyadic.go` — a zero
   determinant, never a residual against a fitted plane. Three or more chain
   vertices that are not all collinear give the plane a determinant to take
   directly; under three independent vertices — a lone closed circular edge
   has exactly one, a two-edge chain of two arcs has exactly two — there is
   no such determinant, and the plane instead comes from a curved edge's own
   carrier plane (its `Center` and `Axis`), which is the only plane its whole
   curve, not just its two endpoints, can lie in. A curved edge is planar
   only when its own carrier plane is the chain's, which its recorded
   surface states. A vertex or a curve carrying a **nonzero bound** is not
   proven planar by this arm and falls to the second arm below. A chain
   proven **non-planar** is `ErrUnsupported` (R6) outright: a non-planar
   patch needs a fitted free-form surface, which §1.3 refuses permanently, and
   no later arm admits it.

   **A second arm — the LEVEL half of the shared-denotation certificate — is
   tried only when this first, exact arm refuses on a nonzero bound**, and its
   ADMISSION decision never reads a coordinate, a residual or a bound
   magnitude. It requires every chain vertex, and every chain edge, to carry
   a `levelToken` (`internal/denotation/token.go`) with the SAME non-zero id: a minted
   identity a straight prism build (`internal/prismrecord/build.go`) stamps once per swept
   end, only when its own record is drawn straight from the profile
   (`sectionDelta == 0`) and its frame axes are RECORDED rather than
   computed, so the only displacement in play is axial. A shared id proves
   the chain's true vertices lie on ONE plane — `frame.Origin + u·U + v·V +
   L·N` for one denoted level `L` — whatever bound each one's own held
   coordinate carries, because every one of them was stamped by the SAME
   evaluator call over the SAME recorded frame and level: a coplanarity
   proof by shared construction, never by comparison. Two independently
   built prisms whose bounded rims happen to hold bit-identical coordinates
   and bit-identical bounds still refuse — their level tokens were minted by
   two separate calls and are never equal, and nothing about admission ever
   compares the coordinates or the bounds themselves. A revolve's own seam
   is excluded on purpose: its half-plane's normal is itself bounded, not
   merely its offset, so `internal/revolveplan/build.go` mints no level token, and a
   revolve seam chain stays on the first (exact) arm alone — still
   `ErrUnsupported` (R6). A chain admitted by neither arm is `ErrUnsupported`
   (R6): decad's reject-only rule treats "not proven planar by either arm"
   the same whether the failure was a proven non-planar chain or an
   undecided bounded one.

   **The published plane itself, once a chain is admitted this way, comes
   from the token — never from fitting one to the chain's own held vertex
   coordinates.** Held vertices at one recorded level are only
   APPROXIMATELY coplanar in float64: `frame.ToWorldUV(u, v)` rounds
   differently for each distinct `(u, v)`, so two vertices sharing one level
   generally do not land on bit-identical planes even though their true
   (unrounded) positions do — trivially zero for an axis-aligned sketch
   plane, where every cross term is an exact multiplication by 0 or 1, but
   not in general. A normal FITTED to that data (`orientedNormal`'s
   Newell sum, which the exact arm's own admitted chains use safely, because
   gate 3 there already proved those SAME coordinates bit-for-bit coplanar)
   would tilt the published plane away from the true one by that same
   rounding, with no term in `AxialDelta` to cover a TILT — `AxialDelta` only
   ever states an OFFSET along an already-exact normal, on the same terms a
   prism cap's own `AxialDelta` does. So a chain the level arm admits instead
   takes its plane's origin and normal from the token directly (`origin`,
   `normal`, transformed by this evaluation's own placement) — the same
   frame-derived construction `prismrecord.Payload.CapFrame` already uses
   for a solid prism's caps, needing no fitting argument at all.
   `orientedNormal`'s fit still runs for such a chain, but only to
   settle which of the token's two normal directions matches the chain's own
   walk sense (`LevelNormal`): its magnitude, and any tilt fitting
   approximately-coplanar data would carry, are discarded, never published.
   `buildFace` (`internal/patchchain/body.go`) then sets the new face's `AxialDelta`/`hasAxialDelta`
   from the token's own bound (folded with any placement rounding), the same
   fields `internal/prismrecord/build.go` already sets on a prism's own caps (no new field
   on `Face`). A chain the first, exact arm admits keeps its existing plane
   (fitted from its own proven-exact vertices) and a zero `AxialDelta`,
   unchanged.
4. **Each chain is simple in that plane.** The plane-local walk does not cross
   or touch itself, decided by `internal/sectionaudit`'s §5 section audit —
   the same orientation, self-consuming-trim, crossing and nesting checks a
   modify op's rewritten section passes. That audit's own refusal is
   `ErrUnsupported` (an evaluator-reach reading, §5's own convention), which
   is remapped to `ErrDegenerate` at this gate's own boundary
   (`remapCrossingError`, `internal/patchchain/body.go`): a self-crossing chain is bad
   input this evaluator will never admit under a finer tolerance, not a
   capability this evaluator merely has not reached yet. `ErrDegenerate` (R5).

Each new face's orientation is the one that agrees with the face already
adjacent to its chain's edges: each selected edge is traversed by its one
adjacent face in some sense, and the patch traverses it in the opposite
sense. That is a combinatorial choice with one answer, and it needs no
geometry beyond deciding which of the two possible plane frames makes the
resulting loop read as its own outer (counter-clockwise) boundary
(`patchchain.orientedNormal`, `internal/patchchain/orientation.go`). The whole
walk decides that: a straight rim's Newell sum states the side itself, and a rim
with a circular edge takes that edge's axis on the side of the area vector of
all its edges (`walkSide`). An axis alone does not state the side, because an
arc that cuts into the rim turns the other way than the rim does. That area is a
float sum over held geometry, so it turns the axis only where it stands clear of
an allowance (`walkArea`) for its rounding and for the bounds of the vertices and
curves. An arc whose ends lie in one direction from its centre to within
that allowance can be a point or a whole turn, and adds a whole turn to the
allowance. A rim with a coordinate past 2⁴⁰⁰ decides nothing, and neither does
one with an edge bound above a 32nd of an arc's radius, with a full circle among
other edges, or with arcs about different axes. The scan stops at the first such
edge, so the axis can be kept before all edges are read. Any circular edge in a
chain of several edges starts the scan, whether or not a placement reflects. A rim
of one full circle starts none, because its axis states the side. The edges it reads
count towards the polls of `PatchEdges` (§6.7). Listing the rim's edges, once from the
source and once from the copy, and looking for the first circular edge do not.

A curve bound does not say which way round an arc runs: the rest of its circle is
as near and has the same ends. So the area counts only where every circular edge
of the rim carries `topo.Edge.CurveDirected`. One builder sets it: that of a whole
straight prism (`prismrecord.Build`), on the arcs of its cap rims, where the
section is recorded without a displacement and the held axis has the sense that
the order of the segment's recorded parameters states (`markDirectedArcs`, called for
each wall as it is built). A rim that joins several segments into one edge gets no
mark. The
corners' bounds cover both neighbours' recorded ends, and the curve bound covers
the shift of the centre. `Unstitch`, `PatchEdges` and `Stitch` carry the mark,
except where a weld moves the edge, and a placement stretches the corners' bounds
with its own charge.

No other builder sets the mark, so a rim with one of its circular edges keeps the
axis of its first one. These are the walls of a re-expressed prism (`breprecord`,
its bands included), of a draft (`draftrecord`), of an open profile's sheet
(`chainrecord`), under a cap's chamfer or fillet (`capblend`), of a stacked prism
(`stackedrecord`) and of a bore (`revolvebore`, `loftrecord`), every arc of a
`Revolve`, a `Coil` or `PatchProfile`, and every circular edge without a curve
bound.

Where the area does not decide, the axis stays as it is. The walk is
never turned round to fit, so a dropped reversal gives the opposite normal and
stays visible. Where a
chain's own adjacent faces do not agree among themselves on that sense — an
assembly `Stitch`'s own orientation derivation refuses as non-orientable
before it is ever assembled (R7), and so a shape no builder in this package
can hand `PatchEdges` — that disagreement is `ErrDegenerate` (R18).

The faces of a sheet whose own placement reflects can run against their normals
(§6.7), all of them or none. `PatchEdges` runs the loops of their
copies back (`copyFacesUnder`, `internal/patchchain/body.go`) and reads each chain
edge from the walk run back, so the new face points outward. A replay under a
placement does the same from the same source faces.

**The new face's area is bounded against the rim it denotes.** The moments
engine integrates the chain re-expressed into the fitted frame by float
`ToLocal`, so its own bound covers that recorded loop and nothing about how
far the loop sits from the rim. A rim of lines bounds its area directly
against the polygon its own vertices denote (`patchchain.PolygonAreaBound`). A rim
with a circular edge is bounded edge by edge (`patchchain.CurvedAreaCharge`): both
it and the lifted recorded loop are closed planar curves, so with a
continuous correspondence keeping them within κ of each other their areas
differ by at most Σ κ·(1.5·len_lifted + 0.5·len_denoted). A line's κ is its
larger end gap (the held vertex's bound plus its exact distance from the
lifted record point). A circular edge's κ runs through its held circle: the
edge's own curve bound (`topo.Edge.CurveBound`), the lifted record circle's
centre gap and `massmoment.CircleImageGap`, and twice the larger end gap. A
prism-family build stamps that curve bound on its cap rims and a cap
blend on its whole, trimmed and apex arcs (`prismPayload.CircleCurveBound`,
the apex arc's centre widened by its corner's own end bounds). A revolve
stamps it on every latitude circle and junction arc
(`revolvemesh.RevolveLift.LatitudeGap`) and on every cap copy of a recorded
circle (`revolvemesh.RevolveLift.CapArcGap`): each reads the recorded point
or circle, the axis's own anchor and direction bounds, the end angle's
certified sine and cosine and the placement as exact leaves, and
`revolvemesh.CircleGap` bounds the whole image circle against the held one.
A coil stamps it on both cap rims of every arc and circle
(`rimCurveBound`, `internal/coilshell/rim.go`; `agent-docs/helix-design.md` Table CB): the recorded circle
carried through the screw motion at the cap's turn and the exact denoted
map, its centre, its two in-plane axes and its radius as exact leaves. A
coil's rim vertices carry their station bound `β`, so `PatchEdges` refuses
a coil sheet's rim at R6 before it reads the curve bound.
Every copier carries the bound through its placement (`surfaceplace.PlacedCurveBound`).
A circular rim edge whose bound cannot be proven — a cap copy at an end with
no denotation, or a bound not below half the radius — leaves the face with
no proven area, and `PatchEdges` refuses with `ErrUnsupported` (R46). At an
end with no denotation R6 refuses first, since that end's vertices carry no
finite bound.

**Filling a HOLE loop is one of this operation's own cases, and it keeps the
holed face's normal rather than negating it.** A hole loop is walked
clockwise (internal/momentregion's own "outer counter-clockwise, holes clockwise"
convention), so the opposite sense the patch takes reads counter-clockwise —
the same rotation an outer boundary's own fill reads — and the right-hand
rule sends that back to the SAME side the hole already faced. Filling a
face's own OUTER boundary instead (T15, §15 — doubling a flat sheet into a
two-sided plate) reverses an already-counter-clockwise loop into a clockwise
walk instead, landing on the opposite side. T19 (§15) is the hole-loop case.

`PatchEdges` admits a sheet or a solid receiver, and admits it only when this
evaluator built it (`b`'s own evaluator payload is not `nil`): a body reads
its topology regardless of payload, but this operation's own re-evaluation
contract — a placed copy re-derives each chain's orientation and re-runs its
simplicity audit rather than re-proving its planarity, on the same terms
every other rebuilding operation (`Transform`, `Copy`)
already states — needs the payload every one of those already requires. A
receiver with no payload is `ErrUnsupported` (R19). On a solid every edge is
shared, so gate 1 refuses every selection, which is the correct answer: a
solid has no hole to fill.

**The rebuild, never a mutation.** The result is built by rebuilding the
receiver from its own face set, never by attaching the new face to the
receiver's own topology in place: a retired body stays readable, and a
caller may still hold it, so mutating its edges would corrupt what they
read. This is `internal/stitchrecord/unstitch.go`'s own held-B-rep-under-a-rigid-motion mechanism
— record the receiver's own faces, never a built topology, and replay under
a composed motion — widened from one face to a whole face set, plus the
faces the patch mints on top of it; gate 3's own proof is never replayed,
for the same reason `Stitch`'s Table J admission never is (§6.4): a rigid
motion preserves planarity exactly, so re-proving it would only make a
placement refuse for no soundness gain. `Kind`, lumps and shells come from
the existing `topobuild.SheetLumps`, run only after every face — the receiver's own
copies and every new one — is attached. A patch that closes a sheet's last
free edge leaves a **closed sheet** reporting `BodySheet` with `IsSolid()`
`false`: `Stitch` alone makes the material claim (§2.1). `Bounds` is the
rebuilt receiver's own box (`stitchbounds.UnstitchBounds`, reused verbatim): each new
face's boundary is already receiver geometry, and a bounded planar region
lies inside its own boundary's box, so the receiver's own box already
bounds the patched result too. `Area` is the receiver's own faces' area plus
each new face's, composed through `boundedAdd` — the same sum `Stitch`
already runs over its own constituent faces (§6.4/§8), reused here for one
operand's own face set plus the faces this call adds to it.

## 6. Stitch and Unstitch

### 6.1 What `Stitch` is for

**`Stitch` turns an existing closed face assembly into a solid.** A caller who
builds a part face by face reaches a solid here. `Thicken` instead generates a
second skin and rim faces from one admitted sheet (§16).

`Stitch(bodies...)` welds every free-edge pair it can prove coincident across
the whole operand set, assembles the result, and returns one body. One operand
is meaningful: it re-audits that body's own boundary, which is how a closed
sheet (§2.1, §4.1) becomes a solid.

**Every operand must be a `BodySheet`.** A `BodySolid` operand is
`ErrUnsupported` (R17): it has no free edge, so stitching cannot change it, and
a caller combining two solids means `Union`. The refusal is permanent rather
than staged — there is no later proof that makes stitch the right operation
for two solids.

### 6.2 Table J — when two free edges join

**A free edge of one operand joins a free edge of another when, and only when,
both denote the same curve over the same range, proven from the records, or
the document's gap tolerance admits the pair (the amendment below).** Every row must hold. A pair failing any row
does not join, and both edges stay free. That is not an error (§6.3).

**Table J — free-edge join admission**

| # | Requirement | Decided by |
|---|---|---|
| J1 | Both edges are free (`Edge.IsFree()`). | topology |
| J2 | Both edges' `Curve` variants are the same type. | the sealed variant |
| J3 | The variants' parameters are **bit-identical** held `float64` values, up to the one sign freedom each variant allows: a `Line3`'s endpoint pair unordered; a `Circle3`/`Arc3`'s axis up to sign with its angular range reflected to match. | exact comparison of held coordinates |
| J4 | Both endpoint vertices' positions are bit-identical held `float64` coordinates, matched as an unordered pair. | exact comparison |
| J5 | Every one of those held values carries a **zero bound**. | `Vertex`'s own bound and the edge's `Curve` |

**Table J amendment — J5 for a `Line3`, and for a `Circle3` or `Arc3` with a
proven curve bound.** A `Line3` answers J5 **vacuously**: a straight edge's
whole geometry lives in its two vertices, which J4 already compares, so J3 has
nothing further to prove about the variant. J5's vertex half is what the merge rule of
`stitchrecord.VertexTable` enforces (`internal/stitchrecord/plan.go`): two vertices merge into one table class
only when both carry a zero bound, so a shared class proves J4 and J5's vertex half together.

`Circle3` and `Arc3` carry `Center`, `Axis` and `Radius` with no bound field, but
the edge carries one: `Edge.CurveBounded` and `Edge.CurveBound` bound how far the
denoted curve lies from the held circle (`internal/topo/edge.go`), and builders such
as the prism, patch-disk and revolve builders set it. Two such edges join when all of these hold:

- both edges are `CurveBounded` with `CurveBound == 0`, and all four end vertices
  carry a zero bound, so the held circle is the true curve;
- the two edges' end vertices fall in the same two table classes;
- both variants are `Circle3`, or both are `Arc3`, of positive radius, with
  bit-identical `Center` and `Radius`. Two `Circle3` edges need equal axes: a whole
  circle has no endpoints to fix its sense, and the weld derives coedge
  directions from the vertex classes alone, so opposite axes would leave the two
  faces with inconsistent normals. An opposite-axis zero-bound `Circle3` pair is
  declined and both rims stay free; when the two seam vertices coincide the
  unwelded rims pinch there and `Verify` reports it (R7, as T78).
  Two `Arc3` edges need an axis equal up to sign, as the next paragraph states.

An `Arc3` has no range field. Its range is its start and end vertex, swept
counter-clockwise about `Axis`, so two arcs of one circle between the same two
vertices can be complementary. Edges that meet start to start join only with equal
axes, and edges that meet start to end join only with opposite axes. An arc whose
two end positions are equal declines. A zero bound makes held equality true
coincidence, so this admits by proof and never by a residual. A `Circle3` or `Arc3`
of positive radius claims weld keys apart from every other edge; every other edge,
straight or curved, claims together, so a spline or faceted claim still counts
against a straight pair.

Any other curved edge (`Ellipse3`, `FilletMiter3`, spline, faceted), and a
`Circle3` or `Arc3` that lacks a zero curve bound and shares no curve token,
declines at J5 and stays free — Table C's first row, and never an error.

**Table J amendment — the gap tolerance (J4′).** A document whose gap tolerance
is positive (`agent-docs/gap-tolerance-design.md` §5.3) replaces J4's
bit-identical comparison with a distance for one kind of vertex: a zero-bound
vertex every edge of which is a `Line3` on a `Plane` face with no normal bound.
Such a vertex joins the class of an earlier such vertex within the tolerance, in
walk order and never farther from the class's first member than the tolerance, so
a class has no chain. The class holds the first member's position, and its bound
is the farthest member's distance. J2, J3 and J5 are unchanged: a curved edge and a
vertex that carries a bound join only by proof. A curve certificate is not
consulted for a vertex all of whose edges are straight, since a certificate
speaks of a curve. A merge that would collapse an edge, or repeat a vertex in a face's
loop that the exact table did not repeat, is not made, and the whole stitch then
runs on the exact table. The class bounds widen the result as a bounded weld
already does: every vertex's own bound, each moved edge's length bound by its
endpoints' distances, each moved face's area bound by `d·P + n·d²` for its
perimeter `P` and `n` vertices, the body box, and the volume and centroid
(`massDelta`), which is never `Exact`. The merge is recorded in the plan and
replayed by every placement.
`Body.Area` of a sheet of `Loft` pieces is the sum of the retained faces' own
areas, with multiplicity; a merge widens their bounds and keeps their values
(`loft-design.md` §8). This is not the area of a union of surfaces. An all-planar `Stitch` meshes through
`stitchtess.Restate`, whose area allowance under full verification is the larger
of the vertex allowance and the distance from the triangles' certified area to
`Body.Area`'s interval, so it covers a cap's curve where the triangles chord it.
Full verification therefore takes one more budget step per triangle there, before
the topology checks.

**A face that chords a curve states how far it may lie from the true face.** A
curved `Loft` records on each such face the departure its wall mesh is proved to
(`topo.Face.ChordAllow`, millimetres, rounded up; past `math.MaxFloat32` it is
infinite and every reader refuses). Every point of the held face is within it of
the true face and the reverse, and vertex bounds come on top.

For a wall triangle that is `loftmesh.MeshProof.FacetDeparture`, stepped one
float32 up for the stretch of the frames and placement
(`topo.ChordAllowFor`). For a cap it follows from the same number. The cap is
triangulated in section coordinates on the station points, loop by loop, outer
and holes. That fill, lifted exactly, is an ideal cap in the cap plane, and each
held triangle is the same triangle with its vertices moved by the frame and
placement rounding `r`; so each of the two is within `r` of the other, point for
point in barycentric coordinates. Each loop of the ideal cap takes its stations
from the matched cells of the true loop: a true rim point is within the chord
sagitta plus the station rounding of its chord point. Move every ideal loop to
its true loop along straight segments. A point farther than that from every
segment keeps its winding number, so it lies in both regions or in neither; a
point on the swept strip is within that distance of both rims. So the ideal and
true caps are within sagitta plus station rounding of each other, and held and
true within that plus `r`. `FacetDeparture` is the sagitta plus the station
rounding and `r` together, so it covers the sum.

**The allowance holds for the source's own triangles, moved.** A face with three
corners is its one triangle in any mesh. A weld moves its corners, by at most the
bound `d` each then carries, point for point in barycentric coordinates, so its
mesh states the allowance plus `d` (`topo.ChordedFaceBound`). An unstitched cap
of a `Loft` takes the `Loft`'s own triangles, moved by the piece's placement
(`stitchtess.UnstitchPlanar`), and states the same. A `Stitch` of planar faces
keeps them too, for a cap piece that is a direct operand and no corner of which
the weld moves. Both match the triangles to the face by its directed boundary
edges (`stitchrecord.LoftTriangles`) and wind them along the face's live walk,
as the clipper's triangles run; two corners at one position match nothing. A
mirrored piece runs its loops back (§6.7), so its corners are followed by the same
rule and its triangles wind with its outward normal. A
placed `Stitch` follows each corner by its weld class. The
mesh's area allowance reaches from the kept triangles' area to the recorded area
on both routes. Every other face of more than
three corners has new triangles, chosen in the plane of its tag, which one held
triangle can tilt by any amount, and no proof covers them: in a `Stitch` whose
weld moves a corner, a `Stitch` of an earlier `Stitch`, a `PatchEdges`, or an
`Unstitch` of any body that is not the `Loft`. It carries
`topo.ChordAllowUnproven`.

`Unstitch`, `Stitch` and `PatchEdges` copy the allowance, one float step up
under a placement. A piece's box keeps its vertex ends and adds it to `Bound`:
its extrema lie on rims or rulings within the allowance of the held vertices. A
stitched or patched box keeps its ends too (§6.5), so no allowance rounds away
against a large coordinate.
STEP writes such a sheet as facets.

A sheet-to-solid check widens the gap by the allowance. The sheet is one lump and
one shell, connected through its held vertices. Where the gap, less the allowance
and the vertex bounds, is above the tolerance, the tube of that radius round the
held sheet misses the solid's boundary, so the whole true sheet lies on the side
of the one held witness, whether or not the boxes meet. Held faces that cross
prove nothing about the true ones: the pair is undecided, never a crossing.
The check reads each face as a region of its tag's plane, which is not the
surface of the triangles of a chorded face with more than three corners, so a
sheet holding one is undecided too.

**An unproven face** is one of a cap `Chamfer` of a curved `Loft`, which offsets
the held polygon, or one triangulated again as above. A sheet holding one refuses
`Bounds`, `Tessellate`, `DistanceToPoint` and `ClosestPoint` with
`ErrUnsupported`, and with them every export and body file. The document gives
its box an infinite `Bound` when it publishes it (`topo.UnboundUnprovenBox`), and
the payload keeps the finite one (`topo.BoxBoundHolder`), which a proven face split
out of the sheet takes over with the box (`topo.HeldBox`). So
no box proof separates it from anything: not `Verify`, `SweptBox`, motion or
linkage. `Verify`'s body report is `Suspect`, with
`DiagMeasurementBeyondTolerance` on that box, or
`DiagToleranceReferenceUnavailable` where the sheet has no diameter. `Area` and
the faces' tag normals still read the held faces. The chamfered solid itself is
unchanged: it charges the curve to its body readings.

A twisted `Sweep` adds its proven departure to every vertex bound, so its faces
state no allowance, and its pieces' box and distance readings cover the wall
through those bounds.

**An unstitched piece's reference diameter comes from its own vertices** where
every corner of the face it was split from is exact and no `Stitch` built that
face: the widest distance between two held vertices less twice the largest
vertex bound, a lower bound on the piece's diameter. Each of those bounds is then
the copy's own rounding. No diameter is claimed for a piece of a face with a rounded
corner or of a face that `Stitch` built, nor for one with fewer than two distinct
vertices: a charged reading of it is `DiagToleranceReferenceUnavailable`.

**A weld key claimed by three or more free edges joins none of them.** Table
J's admission is pairwise, but a caller can hand `Stitch` more than two
sheets whose free edges share one weld key (the same unordered pair of
vertex-table classes). Welding an arbitrary two of three would be a silent
choice among equally-claimed edges, and welding all three is non-manifold
(three faces on one edge, Table R row R7). So every edge in a group of three
or more stays free, and the result's own residual free edges name the
ambiguity exactly as they name any other unjoined pair (§6.3).

Orientation is **not** a join condition for a straight edge or an arc. J1–J5
decide the welding, and the consistent orientation is derived afterwards over the
welded graph (§6.3); a set that admits no consistent choice is refused there as a
whole (R7) rather than leaving individual pairs unjoined. A whole `Circle3` is the
exception: its zero-bound arm needs equal axes, so an opposite-axis pair stays
unjoined, because the weld derives coedge directions from vertex classes alone.

**J5 is what makes the join sound rather than merely strict.** Bit-identical held coordinates prove the two edges' *held*
data equal; they prove nothing about the two *true* curves when each is only
known within its own bound. Two edges each bounded by 1e-6 mm may hold the
same coordinate and lie 2e-6 mm apart, and welding them would claim a meeting
that was never proven — tolerant topology reached by a different road. A zero
bound closes the gap: the held value **is** the true value, so held equality
is true coincidence. This is `CLAUDE.md`'s reject-only rule applied to
coincidence: a small separation proves nothing, so only an exactly-zero one
admits.

**J5 is lifted by the CURVE half of the shared-denotation certificate — a
separate proof from §5.2 gate 3's LEVEL half, over a separate code path.**
Coplanarity and coincidence do not follow from one another: a chain can be
provably coplanar with no two of its edges coincident, and two edges can be
provably coincident on a chain that is not planar. The LEVEL token proves the
first; the CURVE token below proves the second, and neither discharges the
other.

A `curveToken` (`internal/denotation/token.go`) is minted once per denoted curve or point by
the evaluator that first builds it: a straight prism's own rim edge
and rim vertex (`internal/prismrecord/build.go`, minted fresh per edge and per vertex, with
no `sectionDelta == 0` precondition: unlike coplanarity, an identity claims
nothing about the section itself) and a revolve's own internal junction edge
and its shared vertex (`internal/revolveplan/build.go`; a revolve's SEAM — its boundary
copy at `phi0`/`phi1` — mints none, since it never has a partner to weld
against) — and propagated unchanged, composing the rigid motion it is applied
under, by every copier that reproduces the same geometry:
`stitchrecord`'s `rebuildTopology` (`internal/stitchrecord/build.go`), `stitchrecord`'s `copyFaceUnder` (`internal/stitchrecord/unstitch.go`)
and `copyFacesUnder` (`internal/patchchain/body.go`). Two edges (or two vertices)
admit under the certificate when both carry a non-zero token, the ids are
equal, AND the motions they are stated under are equal
(`denotation.SameCurve`) — a placement breaks the certificate: two edges that shared a
denotation before one body moved no longer denote the same curve **at the
same place**, so the motion is part of the comparison, not merely the
identity. Two independently built bodies never share a token, whatever their
held coordinates or bounds say: two separate `Extrude` calls building the
identical profile at the identical extent each mint their own fresh ids from
the same document-local counter, which never repeats and never resets.

**The certificate admits; J3/J4's bit-identical comparison stays a
reject-only guard layered on top of it, and bit-identity alone never
admits.** `stitchrecord.VertexTable.classOf` (`internal/stitchrecord/plan.go`) has a SECOND merge
route beside the zero-bound one: two vertices with the bit-identical
held key that also carry an equal non-zero token merge into one class too,
whatever bound either carries — narrowed by the same bit-identical key the
zero-bound route already requires, so a token match at a DIFFERENT held
coordinate never merges. `stitchrecord.BuildPlan`'s own edge gate admits a `Line3`, an edge with a
non-zero token, or a zero-bound circular edge: a `Line3` pair still joins
vacuously (J3 states nothing beyond what the shared vertex class already
proves), while any other pair — a revolve's own `Circle3`/`Arc3` junction —
joins through the zero-bound arm above, or through an
equal non-zero token AND `sameCurveVariant`'s own bit-identical guard
(`Center`/`Radius` bit-identical, `Axis` up to sign). Dropping this guard
would let a token match alone admit a pair whose HELD geometry disagrees,
which is exactly the tolerant admission this design refuses (`CLAUDE.md`'s
reject-only rule; `TestStitchNonzeroBoundRimStaysFreeAgainstExactPatch` is
the permanent proof that bit-identity alone never admits, and it stays green
with the certificate in place).

A rebuild from a record — `Transform`/`Copy` re-evaluating a
straight prism or a revolve from `prismrecord.Build`/`revolveplan.Build`
— mints fresh ids every time, which is safe because a fresh id only ever
declines: two builds of the identical profile at the identical extent, one
placed and one not, never share a token regardless. A copy path — Unstitch
then Stitch, or a stitched/patched rebuild under a placement — instead
propagates the SAME id, composing the applied motion, which is what lets
that round trip re-admit exactly the pairs the original build already
proved coincident (§6.5, §15's T42).

### 6.3 Table C — what a stitch returns

After welding every admitted pair, the evaluator assembles the surviving faces
into shells and lumps, derives one consistent orientation across every welded
edge and decides the
result. The vertex-link audit, lump separation (R20), the crossing audit (R9, R10) and Rule S (R8) are checks
`Stitch` leaves to `Verify` (`agent-docs/command-api-design.md` §3.1): the call builds the body, and `Verify` reads
it invalid on a proven self-contact and undecided on any other of these failures. The errors in Table C's rows for
them are what `Verify`'s diagnostic states.

**Table C — stitch outcome**

| Assembled boundary | Result | Reason |
|---|---|---|
| some vertex's meeting faces do not form one connected fan (interior) or path (rim), open or closed alike | `ErrDegenerate` (R7) | the vertex-link audit runs before any row below is even considered; a pinch fails verification regardless of whether the boundary would otherwise close (§6.4) |
| at least one free edge remains | a `BodySheet`, open | the boundary is not closed; the residual free edges name exactly what did not join; an open multi-component assembly earns no lump-separation check either — it publishes no volume for a nested or interlocking pair of components to double-count |
| every edge welded, more than one connected component, and some pair's own axis-aligned bounding box (held vertex coordinates, each widened on both sides by that vertex's own proven bound) is not proven separate in any axis | `ErrUnsupported` (R20) | runs right after the vertex-link audit and the open check, before the two remaining rows below: a nested or interlocking pair of lumps would otherwise double-count, since neither the tetrahedron sum nor the per-surface flux integral carries any notion of which lump a triangle or face belongs to (§6.4) |
| every edge welded, all faces planar and straight-edged under §6.4 | a `BodySolid` | the audited triangles give volume and centroid within their bounds |
| every edge welded, some face not planar-and-straight-edged, every face admits a landed flux arm (`Plane`/`Cylinder`/`Cone`/`Sphere`, zero `normalBound`, a revolve face's tag exactly its record, §6.4) and the single source body proves the boundary simple by construction | a `BodySolid` | closure and the per-surface flux integral together prove volume and centroid; manifoldness rests on the vertex-link audit alone, since the reused crossing audit has no triangle set to run on (§6.4) |
| every edge welded, some face curved, and the set above does not admit | `ErrUnsupported` (R8) | closure is proven but this evaluator has no closed-form flux integral for the boundary as given — the surface kind, the face's own trim, or the construction proof is outside what has landed |
| the welded set cannot be consistently oriented | `ErrDegenerate` (R7) | a non-orientable assembly bounds nothing; no later proof makes it a solid |
| the crossing audit proves a self-contact or self-intersection | `ErrDegenerate` (R9) | the faces overlap, so the assembly is no solid's boundary |
| every edge welded, all faces planar and straight-edged, and the kept triangles of some piece enclose a negative volume after its faces were turned | `ErrUnsupported` (R47) | the orientation sum cannot tell the inside from the outside; the audit has passed by then (§6.4) |
| every edge welded, all faces planar and straight-edged, and some directed edge of the kept triangles has no reverse | `ErrUnsupported` (R48) | the triangles of a face do not follow its boundary walk, so their sum is no enclosed volume; the audit has passed by then (§6.4) |
| the crossing audit exhausts its facet-pair ceiling | `ErrUnsupported` (R10) | undecided, not disproven; `agent-docs/loft-design.md` §6's own S8 outcome |

**A residual free edge is never an error.** A caller who expected a solid
reads `Kind()`, and a caller who wants to know what is missing resolves
`Edges(Free())` against the result. That is a better diagnosis than any error
message: the unjoined edges are handed back as selectable topology, with their
own curves and endpoints, so an agent can measure the gap it left and repair
the model. It is also why `Stitch` takes no per-call tolerance and no
must-close option — there is nothing an option could say that the result does
not already say better. **A pinched vertex link is not a residual free
edge, and this rule does not cover it.** An open sheet can still weld
cleanly at every edge it touches and yet pinch at one vertex — the same
shared-vertex-table mechanism that welds two coincident corners merges them
whether or not any edge joins the faces around them — so the vertex-link
audit above refuses it outright, `ErrDegenerate` (R7), even though it also
carries free edges of its own.

### 6.4 The closure audit, and the volume it earns

**The reused audit is `agent-docs/loft-design.md` §6's crossing audit alone, and it
does not by itself prove the assembled set manifold or watertight.** That
audit decides CONTACT between triangle pairs — the collapsed-triangle leg,
the fixed facet-pair ceiling, and the pairwise contact classification against
each pair's own expected shared entity — and nothing else. Three triangles
sharing one edge pass every pairwise test it runs: each pair sees the edge it
expects and nothing more, so the audit alone would admit a self-touching,
non-manifold assembly. For a loft, closure is a property of the construction
itself (`agent-docs/loft-design.md` §5's own paired-station walk can never leave a
gap or a triple junction), so the loft audit's own doc comment never needed
to claim more than contact. `Stitch` builds its triangle set by welding
independently-authored faces, where closure is exactly the open question, so
it runs its own explicit **directed-edge parity leg** (`internal/stitchrecord/build.go`'s
`CheckClosure`) beside the reused audit: every edge must be adjacent to
one or two faces, and a two-face edge must be traversed by exactly one
forward and one backward coedge, with a coedge-use count that disagrees with
the edge's own adjacent-face count also a violation (`ErrDegenerate`, Table
R row R7). One adjacent face is an open boundary — Table C's first row, and
never an error. Together the two legs are what proves the assembled set
manifold, watertight (when closed) and free of self-intersection:

- every face is planar and every welded vertex carries a zero bound (J5), so
  triangulating each face by `triangulate.go`'s existing cap triangulator
  introduces no coordinate that is not already held;
- welding on proven-coincident vertices (J4, J5) gives two faces sharing a
  vertex the same **index** in the shared table — the exact, free fact the
  reused audit's contact classification is built on;
- the directed-edge parity leg is what proves adjacency itself is correct —
  never more than two faces per edge, and a consistent forward/backward use
  at every two-face edge — which the reused audit's own contact test does
  not ask.

**`Area` is the sum of the constituent faces' own `area`/`areaBound`, through
`boundedAdd` — never a triangle-sum reading.** A general planar triangle's
own area is a square root of a rational and is therefore never `Exact` the
way `internal/freeform/spline_length.go`'s outward brackets state for `agent-docs/loft-design.md`
§8's wall reading; each stitched face's own area, by contrast, already comes
from the closed-form region integral (`internal/momentregion`) or the surface-result
subtraction (§4.3) that built it, and is `Exact` wherever that integral is.
Summing those already-proven readings is what §8 already prescribes for a
sheet, and `Stitch` reuses it unchanged for a solid: the box worked example
sums to 15200 mm² at a zero bound, the four walls' 3200 mm² (T1) plus the two
patches' 6000 mm² apiece (T2).

**The volume is `loftmesh.MassAccumulator`'s exact-rational tetrahedron sum over the
assembled triangle set**, and its bound is zero only when every held vertex
is exact AND that exact rational is itself representable in `units.Value`'s
`float64` magnitude — never unconditionally. Every held vertex is exact
whenever every welded vertex CLASS carries a zero bound, which is every case
this evaluator admits without the CURVE certificate (§6.2's amendment): the
one rounding `Volume` then ever carries is the single publication step,
`Exact` exactly when the published number IS the sum (the box's 60000 mm³, a
small integer, always is), `Approximate` with a proven bound otherwise (a
body a third of a millimetre wide, whose exact volume is rarely
representable in cubic millimetres to the last bit).

**The side is chosen before the crossing audit, and the audit reads the
triangles the body keeps.** Welded edges tie the faces of one connected piece
together and say nothing about another piece, whose sense follows from its own
first sheet. So `stitchrecord.Build` sums every piece on its own, exactly. A negative sum
says that the faces of that piece look inwards. Build turns those faces and
triangulates again, and a face walked backwards may take other diagonals, while a
face that was not turned keeps its triangles. A vertex merged within the gap
tolerance can leave its face's plane, and on such a face two diagonals are two
different surfaces, so a verdict on the first set says nothing about the second.
One audit therefore runs, on the kept triangles of all pieces, and the volume is summed over them.
A set past the audit's triangle ceiling is not summed, since the audit refuses
it. A turned piece's sum over the kept set may still be negative: two faces over the same bent
corners can enclose a negative volume in both orientations, and then no side is proven
to be the outward one (`ErrUnsupported`, R47). An open sheet has no side to choose,
and its audit reads the only set there is. The first sum runs without a poll, between
the last poll of the triangulation and the audit's entry poll, over at most
`loftmesh.MaxLoftAuditTriangles` triangles.

**The kept triangles must use every directed edge as often as its reverse before a
sum over them is believed.** `CheckClosure` proves that of the faces' boundary walks. The
triangles of a face follow its polygon as the face's own plane shows it, and a
corner that a join moves across a thin face turns that polygon round, while the
face's walk stays. Those triangles then meet their neighbours in the same
direction, they bound no solid, and nothing makes their sum independent of the anchor. So after
the audit every directed edge must be met by its reverse, the same number of
times, or `Stitch` refuses (`ErrUnsupported`, R48). The test compares use counts. It is
no proof of a manifold: two triangles may use an edge each way, and no triangle edge is
matched to its face's own walk. It can refuse and change nothing else, so a body
whose counts match keeps its triangles, their order and its readings. The order of the sheets
can decide between the two. The corner of the first sheet stays and later ones
move to it, so a thin facet given first keeps its drawn shape, its neighbours
move, and the body answers. Pieces share no corner (R20), so one count serves them all.
Equal counts are enough to make a piece's sum independent of the anchor. The sum is the enclosed volume where
the kept triangles form the oriented boundary of the piece: no crossing, each edge used once each way, and one fan at
each corner. The link audit here reads the faces, and the crossing audit lets two triangles touch along an edge they share, so
the last two are asked of the triangles only by the mesh's own audit. The pieces are asked in their order: a negative
sum is R47, and a zero sum beside other pieces is refused like a whole body that sums to
zero (`ErrDegenerate`).

The counts, the last sums and the edge flags run without a poll after the audit. The triangle ceiling bounds the
counts and the sums. `settleConvexity` costs one walk of each planar face that is asked and a fixed amount for each
edge. `fixWeldedEdgeConvexity` looks each welded edge up from the first coedge of both its faces. On a flat face with W
welded edges and N coedges that is O(W×N) work at worst, so one weld alone can scan a long outline, and the worst case
grows with the square of the outline. A closed body of flat faces has passed the ceiling before either runs. An open one
has not: the audit's refusal there is no error, so above the ceiling it still pays this work. A body with a curved face
meets no such ceiling, open or closed. `Stitch` asks the context once more before it returns the body.

**The curved arm turns all its faces by one flux sum.** Its gate, Rule S, proves
that the boundary of the one source body is simple. It proves nothing about the sides
of separate pieces. That these agree rests on the builders, which give every face of
a body its side from one walked section (§2.3). No second body can join them in that
arm, so `Stitch` adds no disagreement of its own.

**`IsConvex` follows the side the body keeps.** The flag of an edge between two
faces is copied from its source, and the source's flag speaks of the source's side.
Two kinds of edges are read anew, after the last face has its side
(`settleConvexity`): an edge `Stitch` welded, whose copied flag is the first sheet's
rim flag, and an edge a source sheet already held between two faces when that sheet
came out with its other side outwards. A side is compared through the two outward
normals under the placement, so a mirrored copy is asked the same question.
A body whose every face is a straight-edged plane with `NormalBound == 0` reads its welded edges from the sign of the two held
normals' turn along the edge, with no bound on it (`fixWeldedEdgeConvexity`). There a turn of zero, as between two
equal held normals, makes the edge concave, whatever its rim flag was. Every other edge
read anew takes `internal/edgewedge`'s reading of the material angle, which answers only past its bounds.
One `edgewedge.Reader` serves these edges, so each planar face is walked and each loop measured once for them.
Where that reading decides nothing, a welded edge keeps its copied flag, so a smooth
joint can keep the rim flag of the first sheet. A line whose sheet turned is convex
only if it was concave before and the two normals are proven not parallel; a curved edge keeps its
flag. Every other edge keeps its flag too: an edge of a sheet that kept its side, with a smooth
joint inside that sheet, and a free edge. So a pocket lined with one sheet of
walls has concave corners, whichever sheet came first, and an open tray
reads the side its first sheet gave it.

**A weld the certificate admits changes what the triangle set's own vertices
are held to be, and `Volume`/`Centroid` charge exactly that.** A welded class
the certificate proves coincident by identity, rather than by a proven-zero
bound, is not zero-bound itself, so the triangle set the tetrahedron sum
runs over is only within that class's own bound of the body's true vertices,
never `Exact`, whatever the exact-rational sum over the HELD
vertices rounds to. `stitchrecord.Build` charges this as
`massDelta`, `sweptVolumeAllow(massDelta, areaUpper)` widening the same term
a PLACEMENT's own rounding already widens (`delta`) rather than a second,
parallel proof: `massDelta` is `delta` further widened by the largest bound
any vertex class in the shared table carries
(the per-class `Bounds` of `internal/stitchweld/weld.go`'s `Table`), zero exactly when every class is, which
recovers the unwidened case unchanged. A placement first widens that class
bound by the stretch of its held basis (below). `Area` needs no equivalent charge — it
sums each already-built face's own `area`/`areaBound` through `boundedAdd`
(this section, above), and each face's own bound already covers a bounded
weld on its own boundary. `Centroid` and `Bounds` follow the identical rule
over their own publication rounding, `Bounds` needing nothing further since
`stitchrecord`'s `bounds` already adds the widest operand's own `Bound` and the weld's largest move.

**A curved face's flux term is not a tetrahedron sum**, and a per-surface
closed-form flux integral over an arbitrary trimmed analytic patch exists only for
`Plane`, `Cylinder`, `Cone`, `Sphere` and `Torus`. Together they give a second admission rule beside the
tetrahedron sum's: **every face is either a `Plane` bounded entirely by
`Line3` edges (the tetrahedron path, unchanged), or a variant with a landed
flux arm, and every face carries a zero `normalBound`, and every revolve
face's tag is exactly its record.** `internal/stitchrecord/flux.go` owns the flux arms and
the tag gate (below), and `stitchrecord.RuleSAdmits` owns Rule S (below).

**The `Cone` arm needs no general trimmed-boundary contour sum**, for the
identical reason `Plane` and `Cylinder` do not: this evaluator's own scope
restriction admits a `Cone` face only when it is bounded by exactly two full
`Circle3` rims at two distinct positions along the cone's own growth axis —
never a partial arc, never a generatrix edge — because that is the only
shape a reachable fixture (a frustum shell from a full-turn revolve of a
profile whose two non-radial sides both lean off the axis) exercises. A
`Cone`'s own vector-area integral, unlike a full-circumference `Cylinder`'s,
is NOT the zero vector — two full circles of DIFFERENT radii do not cancel
over a full turn the way two equal ones do — but it is still closed-form
without any contour-sum machinery: it reduces to the standard cone-shadow
identity `S_F = π(R_lo² − R_hi²)·Axis`, `R_lo`/`R_hi` the two rims' own
radii ordered by which sits nearer the apex, read through the identical
`stitchflux.CircleRadius` this file's other arms already use. `flux_F = (apex −
anchor)·S_F` — `K_F = 0`, since the vector from the apex to any surface
point runs along a ruling and is therefore normal-orthogonal by the same
argument `NormalAt`'s own `Cone` case already encodes (`n = cosβ·radial −
sinβ·Axis`, orthogonal to any ruling direction). The apex itself is Origin
when `Radius` is exactly `0` — the ONLY case this evaluator admits, and
every reachable construction site (`internal/revolveplan/build.go`, `internal/capblend/band.go`)
sets `Radius` to that literal constant (`Origin` already IS the apex), so
this costs no reachable face. The general formula, `Origin −
Axis·(Radius/tan(HalfAngle))`, is never evaluated: charging that division
would need a proven bound on `tan(HalfAngle)`'s own rounding, which this
evaluator has no sound way to produce — Go gives `Sin`/`Cos`/`Atan2`/`Hypot`
(and so `Tan`) no public ulp contract, a limit this codebase states
independently in at least four other places, and composing tan from
`boundedSin`/`boundedCos` through `boundedQuotient` — the natural-looking
fix — fails `boundedQuotient`'s own clearance check unconditionally, for
every angle, not only the degenerate ones, because `conservativeValueError`'s
structural bound on a `Sin`/`Cos` result is wider than the result itself.
So a nonzero `Radius` refuses (`ErrUnsupported`, R8) rather than publish an
apex this evaluator cannot bound, exercised at a hand-built internal
fixture. `stitchflux.ConeApex` separately refuses a degenerate `HalfAngle` (`0`, or a
non-finite one caught one layer up by `units.Value.In`) regardless of
`Radius`, since no real `wallCone` ever carries one. The first-moment
sibling needs `tan²β` too, but reads it from the two rims' own radii and
axial positions (`(R_hi−R_lo)/(z_hi−z_lo)`) rather than from `HalfAngle`,
so no arm here ever needs `tan(HalfAngle)`'s VALUE, only its sign as a
validity check.

**The `Sphere` arm is scoped to a face with NO boundary loop at all** — a
complete, closed spherical shell — rather than to any trimmed shape: this
evaluator's only reachable `Sphere` fixture is a half-disc revolved a full
turn about its own diameter (§15's T50), and `fullRevLoops` mints a latitude
circle only for a junction OFF the revolve axis, while both of a
diameter-revolved semicircle's own junctions are poles ON it. So the face
carries zero loops and zero edges, and — since `Body.Vertices()` derives
from `Body.Edges()` — the whole stitched body carries zero vertices too. A
spherical zone or cap bounded by one or two rim circles would need the
general vector-area contour sum this file still does not build (this
section's own `Cone` paragraph), so any `Sphere` face carrying a boundary
loop refuses (`ErrUnsupported`, R8) rather than being guessed at.

Anchored at the sphere's own `Center`, `p − Center` is parallel to `n` at
every surface point, so `(p − Center)·n` is identically `σ·Radius` — the
same identity the `Cylinder` arm uses, with `Center` standing in for a point
on the cylinder's axis — giving `K_F = σ·Radius·f.n.Area`, the identical shape
`Cylinder`'s own `K_F` takes. `Sphere` carries `Radius` as a bare
`units.Value` with no bound field, exactly like `Cylinder` and `Cone`, but
this arm cannot read `stitchflux.CircleRadius`'s edge-length route the way they
do: a zero-loop face has no rim edge to read a circumference from at all.
Instead `stitchflux.SphereRadius` inverts the face's own already-proven
`area`/`areaBound` (`Area = 4πR²`, so `R = √(Area/4π)`) through
`boundedQuotient` and `boundedSqrt` — a reuse of an already-published
reading, on the same terms `Cylinder`'s own `K_F` reuses `f.n.Area` rather
than integrating anything fresh, never a fresh trust of the bare `Radius`
field. `boundedSqrt`'s own exact checks make the inversion itself sound:
its rational bracket (`ratSqrtDown`/`ratSqrtUp`), or, for a zero-bound
operand, `exactFloatSquare`'s FMA residual proving the float root exact. Go's
`math.Sqrt` carries no accuracy contract this file would otherwise have to
lean on either.

Because a zero-loop face has no boundary to sum `½∮p×dr` over, `S_F` is
exactly the zero vector by construction — no trig integral to collapse,
unlike `Cylinder`'s full-circumference argument — so the `(Center −
anchor)·S_F` cross term vanishes for EVERY anchor, and `flux_F` is exactly
`K_F` regardless of which anchor `stitchrecord.CurvedMass` is handed. That is what
makes this arm safe to reach with the zero anchor `stitchrecord.Build`
substitutes when the shared vertex table is empty (internal/stitchrecord/build.go's own doc
comment at that substitution, written against exactly this fixture before
this arm landed). The first moment follows the general shift-of-origin
identity for a region of volume `V` centred at `Ĉ`: `∫_Ω(x_i−a_i)dV =
V·(Ĉ_i−a_i)`, valid here because a zero-loop `Sphere` face is never one of
several faces sharing a boundary with others — it IS the whole closed
boundary of the ball it bounds, on its own — so `M_i = (flux_F/3)·(Center_i
− anchor_i)`, `flux_F/3` being this face's own signed volume by the same
normalization `stitchrecord.CurvedMass`'s own `vol := fluxSum/3` uses for the
total.

A zero-loop `Sphere` face also means `stitchrecord.CheckClosure`'s directed-edge
parity leg and the vertex-link audit (`stitchrecord.AuditVertexLinks`) both
walk an empty edge set and pass VACUOUSLY — neither proves anything about
this fixture's manifoldness, and closure and non-self-intersection rest
entirely on Rule S's own construction proof (the revolve axis argument,
above). A mathematical sphere built this way has no pinch point to catch in
the first place — both of the generating semicircle's own axis contacts are
its two poles, the ordinary way a sphere closes, never the two-isolated-
interior-point lens shape this section's vertex-link paragraph names — but
the vacuous pass is recorded here rather than left to read as a proof it is
not.

**The `Torus` arm is scoped to the ONE window shape this evaluator can
integrate without an unbounded trig call**, and admits nothing wider — this
evaluator's only reachable `Torus` fixture is `offAxisSemicircleSketch`'s
own full-revolution sheet (§15's T53), a straight chord at the tube's own
equatorial radius (revolving into the face's own `Cylinder` sibling)
alongside a semicircular arc bulging outward from that radius to
`Major+Minor` and back, sweeping exactly the tube's own OUTER quarter-to-
quarter window, `φ ∈ [−π/2, π/2]`, measuring `φ` from the plane through the
tube's own centre circle. A torus zone's `K_F = ∫∫ (Major·cosφ + Minor) dA`
integral is not constant the way `Cylinder`'s and `Sphere`'s are, so
integrating it needs the window's own endpoints as raw angles — and its
antiderivative carries a term LINEAR in that raw angle (`∫cos²φ dφ =
φ/2 + sin2φ/4`), not reducible to `sinφ`/`cosφ` alone, so recovering it from
a rim's own proven radius and axial position would need an inverse trig
function of computed data, which this evaluator has no sound bound for (the
`Cone` arm's own apex paragraph, above, states the identical limit at
length). Nor can `Major`, `Minor` and the window be recovered algebraically
without one: two rims of the SAME radius at axial offsets `±e` from
`Center` satisfy `(ρ−Major)²+e² = Minor²` for infinitely many `(Major,
Minor)` pairs — `Major=10, Minor=5` (window `±90°`) and `Major=8,
Minor=√29≈5.385` (window `≈±68.2°`) both put a full circle of radius 10 at
axial offset `±5` from the SAME centre — a genuine ambiguity, checked by
hand, not a derivation this evaluator merely has not found. So the ONLY
window this arm can integrate without an unbounded trig call is one whose
endpoints are KNOWN constants rather than recovered ones, and `±π/2` is the
sole such window any reachable fixture in this tree ever presents (a
complete, zero-loop torus is the other, `Δφ = 2π`, the `Sphere` arm's own
shape taken one variant over — no reachable fixture ever builds one).

Trusting `Major` and `Minor` off the tag at all needs its own gate first,
for a reason neither `Cylinder`, `Cone` nor `Sphere` shares: unlike a rim's
own circumference or a face's own area, a torus's two rims and its own
proven area do not determine `Major` and `Minor` independently even
together — the identical ambiguity above. So this arm reads
`Torus.Major`/`Torus.Minor` from the tag directly, gated on
`stitchflux.AxisIsCoordinateAligned` (the axis is exactly a signed coordinate
vector, and `Center` sits exactly on it through the world origin) — the one
condition under which that read carries the identical zero bound
`stitchflux.CircleRadius`'s own doc comment names for the other radius fields'
axis-dependent rounding. Given that gate, the two rims' own axial offsets
from `Center` (`boundedDot`, EXACT under an axis-aligned `Axis`) are checked
against `±Minor` EXACTLY — never a tolerance, since a small residual proves
nothing (CLAUDE.md's own rule) — which is what proves `sinφ = ∓1` and so
`cosφ = 0`, `φ = ±π/2` EXACTLY, a pure algebraic consequence of the check
rather than a measurement of an angle. `stitchflux.TorusFaceFluxAndMoment`'s own doc
comment carries the closed forms this gate makes reachable,

	K_F = 3·π²·Major·Minor² + 4·π·Minor·(Major² + Minor²)
	M_i = π·Minor·(Center_i − anchor_i)·(2·Major²·(1−Axis_i²) + π·Major·Minor + (4/3)·Minor²)

verified against independent numeric double integration before landing.
`K_F` needs no cross term: the window's two rims share the SAME radius
(`Major`, by the check above), so — exactly as `Cylinder`'s own
full-circumference argument shows for two equal-radius circles — the face's
own vector area is the zero vector, and `flux_F` is exactly `K_F` for every
anchor.

Require zero `NormalBound` for flux and for the ordinary tetrahedron sum.
See “Closed rectangular tube after Unstitch” for the sole exception to the sum.
A cap-blend band's ruled patch can depart from its tag. Closing that patch
after `Unstitch` returns `ErrUnsupported` (§15, T38).

**A revolve face is admitted only where its tag IS the surface its record
denotes, decided exactly; the Cone arm's apex is the one departure it charges
instead.** A revolve wall's departure from its tag is not a `normalBound`:
the wall carries the surface its record denotes beside the tag (`topo.Face.Denoted`,
`agent-docs/evaluator-design.md` §6). The tag departs from it wherever the build
re-expresses the record in float: a side within the classifier's 1e-9 slope of
parallel or perpendicular is tagged a `Cylinder` or a `Plane`, a centre within
the contact tolerance of the axis is snapped onto it, and every axial
coordinate a far or tilted axis carries is rounded. The flux arms integrate
the tag and charge none of that, and no per-face term could: each arm reads its
own numbers off its own tag, so a departed tag leaves the modelled boundary open
by an amount whose flux depends on the anchor. A side climbing 5e-10 over a
unit run, tagged a `Cylinder`, published a volume 2.1e-9 mm³ off its record's
under a 7.0e-15 bound. So `internal/stitchrecord/build.go` runs `internal/stitchrecord/flux.go`'s
`fluxTagsDenoted` over the unplaced operand faces, after Rule S and
before any arm: every face carrying a denoted surface must have every leaf of
it a point and its basis exactly orthonormal, and then its tag must equal it
in exact rationals in the terms its arm reads — a `Cylinder`'s every recorded
end at its radius, its origin on the axis line and its axis ±W; a `Plane`'s
every recorded end at one z, its frame perpendicular to W and its origin at
that z; a `Cone`'s every recorded segment meeting the axis at one point and
its axis ±W; a `Sphere`'s recorded centre on the axis at its centre; a
`Torus`'s centre, axis, major and minor radii. A straight wall's `Circle3`
rims must each sit at one of its recorded ends too. Any other face refuses
`ErrUnsupported` (R8, §15's T211): the near-parallel and near-perpendicular
sides above, the snapped sphere, and every wall of a sheet revolved about an
axis whose direction rounds (a tilted sketch line) or whose anchor makes an
axial coordinate round. An axis-aligned axis anchored on representable
coordinates re-expresses exactly, so T31's, T46's, T50's and T53's sheets
admit unchanged. The `Cone`'s apex is the walk's float `z − ρ·Δz/Δρ`, which
an integer frustum already rounds (T46's inner wall meets its axis at a
third), so the arm compares everything else and charges the apex instead:
`stitchflux.ConeApexDeparture` reads the face's denotation, placed or not,
takes the record's
apex `o + W·z_a` from its denoted surface and widens every apex coordinate
`stitchflux.ConeApex` returns by the largest coordinate of the tag's
`Origin` minus it, which the arm's bounded arithmetic carries into the flux
and the moment (§15's T212). A stitch's own placement is still `delta`.

**The split is "`Plane` bounded entirely by `Line3`" versus everything
else, never "planar versus curved".** A `Plane` face bounded by a
`Circle3`/`Arc3` edge triangulates, under the tetrahedron path's own
polygon-from-coedge-start-vertices construction, to a boundary that drops
the arc's own bulge. No construction reaching `Stitch` puts such a
face through that path without ALSO putting a genuinely curved surface
elsewhere in the same closed set, so no fixture reaches the shape.
`stitchrecord.FaceIsTetrahedronEligible`'s own edge-kind check
(`internal/stitchrecord/flux.go`) refuses it regardless.

**Rule S — the construction-proof gate a curved closed set needs, since the
reused crossing audit cannot run on one.** That audit (this section's own
opening paragraph) consumes a triangulated face set, which a curved
boundary has none of, and chording curved faces into one just to run it
would be an admission gate resting on an approximation — CLAUDE.md's
reject-only rule forbids exactly this, and `internal/topo`'s
`SimpleProver` doc comment already states the two ways such a chord
mesh can be wrong in both directions. So a curved closed set's only
available proof of non-self-intersection is the one its own SOURCE
feature's construction already carries: `internal/topo`'s `ProvesSimple`,
built for `Verify`'s own Table V leg 4 and reused here unchanged. Before the
flux arms ever run, `stitchrecord.RuleSAdmits` requires every operand face to
descend from exactly ONE source body (`topobuild.OperandBodies`), whose own
payload `topo.ProvesSimple` admits. A full-turn `revolvePayload` clear of
the axis (an annular revolve sheet) admits; a `bodyPatchPayload` admits only
under Rule P below — on its own, an unqualified `PatchEdges` chain proves
nothing about the whole assembled boundary. A stitch of curved sheets from
two different features also refuses: Rule S's single-source restriction has
no way to compare two features' own proofs against each other.

**Rule P — the construction-proof gate a `PatchEdges`-capped boundary earns
from its own receiver**, closing §6.1's own motivating "walls, then cap,
then stitch" story for the one receiver shape it was written against. A
`bodyPatchPayload` proves its own boundary does not self-intersect, and so
admits Rule S, when all three hold, decided by `internal/patchchain`'s
`patchchain.BodyPayload.ProvesSimple`:

1. its receiver — the body `PatchEdges` was called on — itself admits under
   Rule S, decided by the identical `topo.ProvesSimple` predicate, never a
   reimplementation of it;
2. every new face's chain is a COMPLETE free-edge chain of that receiver's
   own end, not a proper subset of one;
3. every new face's plane is exactly one of the receiver feature's own end
   planes.

Under those three the patched assembly IS the receiver feature's own solid
boundary — every chain vertex and edge `PatchEdges` selected is the SAME
object the receiver's own build stamped, never a copy or a fit — so the
receiver's own construction proof carries onto the patched body unchanged.
Any chain this cannot decide keeps the payload undecided, reject-only exactly
as every other Rule S arm.

Conditions 2 and 3 are both decided through the LEVEL half of the
shared-denotation certificate (`internal/denotation/token.go`, §5.2), never by a coordinate
or a residual: a straight prism build (`internal/prismrecord/build.go`'s
`prismrecord.Build`) stamps every rim vertex and edge at one end with the
SAME level token, minted fresh per build and per end whenever the build's
own section is drawn straight from its record (`sectionDelta == 0`) —
regardless of whether that end's own coordinate ends up zero-bound or not,
so the mechanism covers a plain `Distance` extrude exactly as it would a
computed one. Condition 3 asks whether a chain's own edges and vertices all
carry one shared, non-zero level id, proving the new face's plane IS that
recorded level's plane by identity — the same token §5.2's own gate 3 level
arm already reads for the identical reason, read here regardless of which of
gate 3's two arms actually admitted the chain's planarity. Condition 2 asks
whether that id's FULL set of the receiver's own free edges is exactly the
chain's own edge set, never a proper subset of it: a receiver whose end
holds more than one disjoint free-edge loop — an annular profile's inner and
outer rims at one level — proves nothing about the WHOLE end's
non-self-intersection from patching only one of them, so admitting on a
subset would be unsound. Only `prismPayload` mints level tokens, so
Rule P admits a `PatchEdges`-capped surface-extruded tube's rims and nothing
wider: a loft, sweep or revolve receiver's own `PatchEdges`-capped sheet
stays undecided, as does a chain a SECOND `PatchEdges` call selects from an already-patched
body — `patchchain.copyFacesUnder` does not propagate a level token onto the
copies it mints, so nothing but the receiver's OWN first-hand rim ever
carries one.

**The vertex-link audit — manifoldness's own remaining gap, reject-only on
every arm.** Rule S proves non-self-intersection; it says nothing about
whether the faces and edges meeting at one VERTEX stay in one connected
piece, which `stitchrecord.CheckClosure`'s own directed-edge parity leg does not
ask either (a profile that touches its
revolve axis at more than one isolated point can pinch a revolved boundary
at those points, non-manifold there even though the parity leg and Rule S
both pass; two otherwise-unconnected stitched bodies that share exactly one
welded vertex-table entry, with no edge joining them, pinch the identical
way through the all-planar path). The composite sweep's own
`compositesweep.AuditVertexLinks` (`internal/compositesweep/boundary.go`),
which takes no body because a vertex-count leg against one would prove
nothing about its own two inputs, is the existing reject-only mechanism for
exactly this, and `Stitch` runs it unconditionally, immediately after
`stitchrecord.CheckClosure` proves the directed-edge parity leg and before Table
C's own closure/curvature branches decide anything at all — on every build
arm, all-planar or curved, open or closed alike, never the curved-closed
arm alone. The all-planar arm has a reachable public fixture that trips it:
two boxes sharing one corner vertex with no shared edge (§15's T76)
weld cleanly under Table J, and both `stitchrecord.CheckClosure` and the reused
crossing audit admit the result, since neither one asks whether the faces
meeting at the shared vertex stay in one connected piece — the vertex-link
audit is the only leg standing between that shape and a falsely published
solid. The curved arm's own reachable fixtures still cannot trip it, for
two different reasons depending on the surface kind. Every admitted
`Plane`/`Cylinder`/`Cone`/`Torus` shape reachable today
stays strictly clear of the revolve axis — a `Cone` wall's own scope
restriction (the paragraph above) admits only two full-circle rims at two
distinct, provably positive radii, never a rim collapsed onto the axis, and
the `Torus` arm's own `±π/2` window (this section's own `Torus` paragraph
above) is bounded by two full circles at the tube's own equatorial radius,
`Major`, itself strictly positive whenever the arm admits at all. The
`Sphere` arm's own reachable fixture DOES touch the axis, at its
generating semicircle's own two poles — but a full-turn revolve's
`wallAxis` classification mints no face, edge or vertex at all for a
boundary stretch lying ON the axis, so a `Sphere` face's two poles carry no
topology for the audit to even examine (this section's own `Sphere`
paragraph above); the audit runs on an empty edge set and passes
vacuously, which is a different reason than "clear of the axis" but stays
just as safe, since a sphere closing at two ordinary poles has no pinch to
catch in the first place. A boundary pinch at an isolated INTERIOR point,
which needs a generatrix that touches the axis at a point other than its
own endpoint to produce, stays out of reach on the curved arm regardless
of surface kind. The leg is a backstop for a curved
fixture whose generatrix touches the axis at an interior point. No curved
test observes it firing; the all-planar T76 fixture above does.

**What is proven, and what is not, for a curved closed set.** Closure (the
directed-edge parity leg) and manifoldness at every vertex (the hoisted
audit) are proven directly. Non-self-intersection rests entirely on Rule
S's construction proof, never on a geometric test this evaluator runs
itself — a strictly different, and for a `PatchEdges`-capped flow strictly
narrower, standing than the tetrahedron path's own crossing audit gives an
all-planar solid. §9.1's own leg 4 for `Verify` is the identical proof,
reused rather than re-derived.

**This audit governs the all-planar STITCH closure alone.** It is not §9.1's
sheet validity audit: a stitched solid's triangulated, exactly welded face set
is exactly this audit's input, but a surface-extruded sheet's curved walls
are not, and §9.1 reads their recorded topology directly rather than
chording them into one. §9.1 admits leg 4 for one stitch case: a
`stitchPayload` whose own crossing audit ran and passed — closed or open
alike — admits leg 4 the same way a proven-simple surface-result prism does
(the open-case decision in the next paragraph).

**The crossing audit runs on the OPEN case too, not on the closed case
alone.** A clean stitched sheet — every welded edge proven contact-clean —
can then read `ValidityValid` under §9.1's audit instead of being
permanently `Suspect`, the same way a surface-result prism's own leg 4 is
proven rather than assumed. The two outcomes stay asymmetric on purpose:
closed plus a refusing audit is `ErrDegenerate` (R9) — a caller asked for a
solid and the geometry cannot be one — while open plus a refusing audit
stays a sheet with leg 4 undecided and **no error**, preserving §6.3's rule
that a residual free edge is never an error. `Stitch` never re-wraps the
reused audit's own sentinel for the closed case: R9 and R10 are its
`ErrDegenerate`/`ErrUnsupported` surfaced unchanged.

**Placing a stitched body replays the recorded weld; it never re-derives
it.** `stitchPayload` records the operand faces and Table J's own admission
(`internal/stitchrecord/plan.go`'s `Plan`) — never a built topology — and
`Transform`/`Copy` re-evaluate from those same two values
under the composed transform; a curved solid also records its volume and
centroid at rest (below). A rigid motion rounds every coordinate, so
re-running Table J against the PLACED, rounded values would admit nothing —
a placed box would come back a sheet with 24 free edges, since no two placed
corners are bit-identical any more. So the motion is applied ONCE, to the
single held shared vertex table, never per operand, and every downstream
step — the fresh topology rebuild, the derived orientation, the closure
leg — replays over that one placed table exactly as it does unplaced. The
rounding itself is charged as `internal/proofbound/bounds.go`'s `RigidRoundAllow`, folded into a
`delta` exactly as a placed loft's is (`agent-docs/loft-design.md` §5/§12): zero
only when the transform is the identity, an exact struct comparison. Two
things ARE re-decided fresh on every placement, never replayed, because a
rigid motion can change either one: the crossing audit runs again on the
placed table, since rounding can bring two placed triangles into contact
that the unplaced ones were proven clear of; and the orientation sign of
each connected piece is re-decided from the placed triangles' own signed
volume, since an improper motion (a reflection) flips it. A placed stitched
solid therefore publishes `Approximate` — `Volume`, `Area`, `Bounds` and
`Centroid` all carry `delta`, on the same terms `agent-docs/loft-design.md` §8
states for a placed loft.

**A placed body also charges the stretch of the held basis, which is
orthonormal only to rounding.** The body denotes the exact image of the body
at rest under the held numbers (`agent-docs/evaluator-design.md` §5.1), while
the faces and edges keep the areas and lengths they have at rest.
`stitchrecord.Build` therefore widens these bounds by the basis'
`massmoment.MapCharge`:

| Reading | Charge |
|---|---|
| each face's area, each edge's length, the body's area | `prismrecord.ChargeBodyAreas`, as a turned prism |
| each vertex, `massDelta`, the part of a curve bound that a merge added | the class bound times one plus the stretch |
| volume and centroid of a curved solid | the distance to the image of the reading at rest, below |

An all-planar volume is summed over the placed corners, so `massDelta` covers
it. The flux integral of a curved solid mixes placed axis points with radii at
rest, and its value has taken a part of the stretch that the determinant does
not tell: a basis can stretch a cylinder along its axis, shrink it across and
keep its volume, while the integral grows. So the payload keeps the volume
`V0 ± b0` and the centroid `c0 ± r0` of the build at rest. With the placement
`x ↦ L·x + t`, the volume bound is at least `|V − |det L|·V0| + |det L|·b0` and
the centroid bound at least `|c − (L·c0 + t)| + (1 + e)·r0`, with `e` the
stretch. The first is computed in rationals and rounded up once. Of the second,
the distance is computed in rationals and its root rounded up, while the radius
and the sum are float operations rounded outward. No published value changes.
The two are compared even where the basis is exact. A translation or an exact
turn still rounds the tag of each face by itself, and the allowance the flux
integral adds for `delta` uses the area at rest, which is no proof for the area on
the way. The planes of a mirrored solid are given right-handed frames again.
Nothing but the comparison ties the value to the image.

**A stitched circular prism also compares its centroid with its record.** The
flux integral reads the held faces, whose rim centres are rounded world points,
and its bound does not cover that rounding. The comparison runs in every build,
at rest and placed, where all of these hold: every face of one `PatchEdges`
body is an operand exactly once; that body's receiver is a surface-result prism
with zero section displacement; and the section is one whole circle with no
hole. Rule P then puts both level caps in the set, so the set bounds that prism.
Its centre is the circle's centre at the middle level, carried through the
record's, the patch's and the stitch's placements over the held numbers in
rationals. A level that is only bounded adds half the two level displacements
along the image of the frame's `N`. The centroid bound is the larger of the
published bound and the outward distance from the published centroid to that
enclosure, so it can grow where the true centre already lay inside but the
enclosure reaches beyond. No value changes. The rest record takes the covered
bound.

The comparison says nothing about any other source. A revolve keeps only its
exact-rim-centre gate, a straight sweep gets no new certificate, and a section
with a hole never closes through `PatchEdges` (R8): each of its caps is two
one-edge chains, which Rule P does not admit. The volume is not compared; the
recorded radius feeds it directly. The flux centroid also adds its anchor
vertex to the offset from it, and that addition's rounding is in the bound for
every curved stitched solid, so a bound outside this comparison can grow too.

**The clearance kernel's own carrier model (`agent-docs/clearance-design.md` §2)
admits a stitched body only when the recorded triangle set exists AND
every vertex of the body carries a proven bound of exactly zero**, on
`clearance.BuildPrismBodyCarriers`' own `SectionDelta != 0` reasoning
(`internal/clearance/body_carriers.go`): the
kernel's certificates are exact statements about the carriers it reads, so a
body whose vertices are only within a bound of their true position is a body
it cannot model. The second condition subsumes a nonzero placement `delta`,
since a placement widens every vertex bound; it also subsumes a CURVE
certificate's own class bound (this section's own `massDelta` paragraph
above). A pair holding a body the gate refuses reads undecided rather than a
falsely precise gap — reject-only, never an approximation dressed as an
answer.

#### Closed rectangular tube after Unstitch

Require this proof whenever a closed `Stitch` includes an inset wall, even
when the angular error is zero. Copy its tag unchanged at identity. Apply the ordinary
face rule to individual sheets and patches.

- Require all ten unmoved faces of one inward rectangular tube at its recorded
  placement. Check the source inset against its snapshot in `prismrecord`.
  Only marked cavity walls may have a nonzero normal bound.
- Match every source face once, every pair of edge uses to its own weld and
  each of the sixteen corners to one unchanged class. Require the class
  bound to cover the source vertex bound.
- Keep the orientation, crossing and winding audits. Check the directed
  triangle boundary against each face's walk, including both cap holes.
- Reject a volume interval that reaches zero.

Moving each class to its exact corner preserves the shared edges. At those
corners each wall and cap is planar, so its signed sum depends only on its
boundary. The existing `massDelta` sweep covers the movement of the triangles
in both volume and first moment. Use the bounded turn test in `settleConvexity`
for welded edges. A displaced wall still cannot supply an exact plane.

### 6.5 `Unstitch`

`Unstitch(b).Do(ctx)` returns one single-face sheet body per face of `b`, in
`b.Faces()` order, retiring `b`. Each result carries that face's own surface,
loops and readings; every edge of every result is free.

**The flat faces of an admitted solid run their loops with its outside in the
results.** An outer loop runs counter-clockwise seen from outside and a hole
clockwise. A builder may walk a loop the other way: a prism's start cap does, and
a Boolean or modify result carries such faces too. `Stitch` turns a whole face
over to make walks agree, so a sheet with a wrong walk gives a wrong volume.

**Admission is by builder** (`internal/stitchrecord/unstitch_walk.go`). The proof
needs this premise: each vertex node is the lift of one denoted corner, within
its `Bound` of the held position; each straight edge joins exactly those two
corners; each face is the flat polygon of its loops; and the faces are the
body's boundary once. `Solid` and `Vertex.Bound` do not give it (a tolerance
weld keeps two points under one vertex), so the body's record must name one of
these builders.

- A straight prism (`prismrecord.Payload`; `internal/prismrecord/build.go`), by
  extrude, placement, copy, mirror, pattern, Boolean or modify.
  `buildLoopSidesAs` makes one vertex per junction and level, and its bound
  takes the section's displacement, the level's and the lift's (`rimVertex`).
  The vertical edge joins a junction's two vertices, and each wall's rim edges
  join neighbouring junctions (`buildWallGeometry`). A wall is the quad over
  those four, flat because its rims are parallel, and each cap's loops are the
  walls' own rim edges at one level (`build`). The walls and the two caps are the
  whole shell.
- A stacked prism (`stackedrecord.Payload`; `internal/stackedrecord/build.go`).
  Each wall column is one prism loop built by `BuildLoopSidesAs` from its first
  level to its last, so its corners and edges are as above. An end cap and a
  level patch take the columns' own `Bottom` and `Top` uses. The record holds the
  two sides of an interface at equal held levels and bounds, and that alone is
  no one level: two displaced levels can share both. The proof therefore asks
  that both sides record a known and equal denoted level
  (`Slab.DenotedZ0`/`DenotedZ1`); a group of separate prisms has no interface.
  The columns' walls, the two end caps and the exposed patches are the boundary.
- A cap blend (`capblend.Payload`; `internal/capblend/build.go`, `band.go`), of a prism section or of a loft
  section whose `LoftSource` states no departure: `FacetDeparture`, `AreaSlack` and `VolSymDiff` are each exactly
  zero. That holds only for straight sides whose two sections are drawn on the X and Y directions about an origin on
  the Z axis (`loftmesh.FrameLiftRoundAllow`); any other frame states a lift allowance. A loft's departure is charged
  to the body's readings and not to its corners, so a source that states one is not admitted. Its walls are prism loops between the
  two set-back levels. `capVertexAt` makes one vertex per cap corner, bounded by
  the contour's displacement, the cap level's and the lift's, and `SlantEdge`
  joins it to the wall's own junction. A straight wall's bevel is flat where
  its cap side stays parallel to the wall. The builder offsets one carrier per
  coalesced walk, read between the walk's two ends, and a trimmed end can tilt
  it off the recorded segments. Every segment of a chamfered loop must therefore
  be a whole line record (parameters 0 and 1, either way round), and the
  segments of one walk must run in one exact direction. A trimmed side on a loop
  selected for a chamfer leaves the whole body as it walked. The corner rule alone does not keep two walks
  parallel either: walls that turn by less than its tolerance take the G1 join,
  whose point lies on the leaving wall's offset only. The proof asks the
  builder's joins at the builder's setback (`Payload.OffsetJoins`): each corner
  of a chamfered loop must be a miter, or a G1 join of two walls of one exact
  direction. The cap face takes the bevels' own cap edges. A corner that mints a cone patch has an arc edge and
  declines.

**Every record is asked for one corner at each junction.** A recorded junction
may name two points: two segments cut short of, or past, their crossing hold
separate ends. The proof takes only line segments and asks each adjacent pair
for the point the region evaluator closes the junction through
(`momentinput.LineJunction`): the common denoted end, or the crossing it takes.
Where the evaluator closes with the straight chord, the body has a side the
topology does not, so the pair is admitted only where the chord stays on the one
line both record. A stacked prism's slabs and a cap blend's section are asked
the same. The builder holds `JunctionVertex`'s point, so the denoted corner may
lie off it in the plane; twice the largest such distance joins the corner bound
the proof charges everywhere. Twice covers the lift of that offset.

**A merged wall records one line.** A builder gives collinear adjacent sides one
flat wall and keeps no corner where they join (`boundarywalk.CoalesceWalks*`,
judged on held points). A junction the record denotes off that wall would leave a
strip no charge covers. For every loop of a prism, stacked or cap-blend section
the proof therefore asks that both recorded ends of every side of a merged wall
lie exactly on the line of its first side (`momentinput.OneLine`), with no
tolerance. Every corner above lies on both its sides' recorded lines, so the
denoted endpoints of the wall's retained chord lie on that line too. The held
points may be off it within their charged bounds. A chamfered loop asks whole lines
besides.

**The builder's corner bounds are read in the world.** Each sums plane-local
displacements (section, level, offset enclosure) with the rounding of the lifted
point, and the held frame and placement may stretch a displacement. The proof
multiplies the largest bound by the record's lift factor (`Payload.LiftFactor`:
one plus the orthonormality defect of the held map, exactly one for an exactly
orthonormal map), and admits nothing where the factor has no bound. No published
bound changes.

A stitched, patched, gap-welded, faceted, draft, coil, sweep, loft or boundary
record is not admitted, and neither is a displaced cap blend or one over a loft
section that states a departure.

The proof then applies where the body is solid, every face is a plane with one
outer loop, and every edge is a line of nonzero held length with two faces, used
once by a loop of each. It reads no face normal, tests no loop for simplicity and
no face for flatness, and decides the whole body once, or nothing.

- **Shared edges.** After turning, the two uses of an edge run opposite ways.
- **Holes.** A face's outer loop and each hole run opposite ways: each loop's
  area about the axis the outer loop's is largest on has a proven sign, the
  corners' motion charged (`proofbound.PerturbedTriangleAreaAllow`).
- A connected surface then has exactly two solutions, mutual opposites. **The
  sign of the volume it encloses picks the outward one.** The volume is that of
  a fan from each loop's first corner. Over the denoted corners those fans give
  the denoted volume exactly, so a held face's warp needs no term of its own;
  held and denoted differ by at most `SweptVolumeAllow(d, area)`, with `d` the
  largest corner bound. The volume must be further from zero than that.
- **Several surfaces** must have boxes, widened by `d`, strictly apart. None
  then lies inside another. A cavity's box lies inside its outer box, so it
  turns nothing.
- The surfaces' volumes must also be able to add up to the body's published one.

A float sum decides a sign where it clears its own rounding and the charge, and
exact dyadic arithmetic otherwise. A sign left open turns nothing. A float
decides only where every component of the difference vectors is zero or between
2^-300 and 2^300, so that no product of two or three of them leaves the normal
range. A surface read exactly enters the volume comparison by its exact value
rounded up, the gap to the value rounded down added to the slack, and admits
nothing where six times its volume is below 2^-900. A difference or allowance
that is not finite admits nothing.

The proof reads at most 2^20 slabs, regions, loops and segments of the record,
2^20 loop uses and 2^20 pairs of surfaces, and past any of these nothing turns;
the pairs are counted before any surface is read exactly. Its work is linear in
the record's reads and the uses, apart from the pairs and the hops up a group of
tied loops, which are logarithmic in its size. The faces are copied into the
proof only for an admitted record. The context
is asked when the proof begins and ends and after every 256 charged steps, and
after every 256 uses swapped or turned in a sheet. Each sheet's payload carries
the loops it turned, and a replay under a placement runs them back without a
proof, polling the same way. A turned copy lists its edges and vertices in
another order, and its mesh and STEP bytes can differ from the source face's.

**Every face of a mirrored sheet that runs against its normal (§6.7) runs its
loops with it in the results**, flat or round (`MirroredWalls`, same file). The
builder fixes the answer, so the section needs no proof.

Every other face keeps its source's walk: every face of a solid with a curved
face or edge, of any other sheet, and of a body the proof does not carry. Where such a
source holds two faces that use a shared edge in the same sense, a closed `Stitch`
of its `Unstitch` pieces refuses with R48. An open one keeps its first face and
turns the others to fit it. The start cap of an `Extrude` is such a face. In an
open `Stitch` of the pieces of a drilled block the bottom points into the block
where a wall comes first, and the walls do where the bottom comes first.

It admits an analytic body, solid or sheet — the asymmetry with `Stitch`, which
takes sheets only (R17), is deliberate: `Unstitch` is how a caller gets sheets
to work with in the first place. A `Faceted` body — a mesh
boolean's result — is `ErrUnsupported` (R11): its faces are chord polygons
with no analytic identity, and returning thousands of facet sheets would be a
shape no caller asked for.

**`Unstitch` inverts `Stitch` exactly where `Stitch` reaches.** Every edge
`Unstitch` frees was welded from a proven-coincident pair, so Table J
re-admits every one of them and re-stitching the results reproduces the body
— for a BOUNDED weld as well as an exact one, because
`stitchrecord`'s `copyFaceUnder` propagates the CURVE half of the shared-denotation
certificate (composing the applied motion) rather than dropping it, so the
second `Stitch`'s own certificate route re-admits exactly the pair the
original build already proved coincident (§6.2's amendment, §15's T42).

**A revolve's own internal junction weld round-trips too, closing back
to what the never-unstitched sheet itself already published — its own
free-edge shape, not the whole boundary.** `internal/revolveplan/build.go` mints a curve
token for a junction edge and its shared vertex (the boundary an internal
`Circle3`/`Arc3` shares between two adjacent side faces before Unstitch ever
splits them), so `Unstitch` then `Stitch` re-admits that pair on the
certificate route (`sameCurveVariant`'s own bit-identical guard) exactly as
it does for a straight prism's own `Line3` rim. A revolve's SEAM —
its boundary copy at `phi0`/`phi1`, a partial revolve's own free rim — mints
no token and never had a partner to weld against, before or after the round
trip, so it stays free either way: the round trip closes what was welded
before Unstitch, and leaves free what was already free, reproducing the
original sheet's own shape rather than losing it to every edge going free.

**`unstitchPayload` (`internal/stitchrecord/payload.go`) is the held-B-rep-under-a-rigid-motion
mechanism restricted to one face**, `stitchPayload`'s own idea narrowed from a
whole welded set to a single held `*topo.Face`: it records that face and the
retiring receiver's own already-proven `Bounds`, never a built topology, and
`Placed()` deep-copies fresh surface, loop, edge and vertex geometry under the
composed transform every time, exactly as `stitchPayload.Placed` replays
`stitchrecord.Build`. Nothing in either result aliases the receiver's own
`*Face`, `*Edge` or `*Vertex`, so a retired receiver stays readable and
unmodified for any caller still holding it.

Copy `AxialDelta`, `HasAxialDelta` and `NormalBound` at identity (§15, T209 and T210).
On a later placement, add the placement displacement to `AxialDelta` with
`AbsSumUpper`. Refuse a nonidentity placement with `ErrUnsupported` when
the source already has nonzero `NormalBound`. The displacement bounds a
length and cannot bound an angle.

For an inset plane with zero angular error, use `surfaceplace.CopySurface`
in `Unstitch`, `Stitch` and `PatchEdges`. Keep the original frame at identity.
Under a placement multiply its exact unit normal by the cofactor of the
held basis. Bound the rebuilt tag against that direction with
`surfacenormal.DirectionAllow`. A reflection flips the outward sign of both
directions through `MirrorSide`.

**A revolve wall's or cap's copy also carries the surface its record
denotes** (`topo.Face.Denoted`, `agent-docs/evaluator-design.md` §6), which `NormalAt`
proves the face's normal against in place of its tag. Unlike `normalBound`, it composes
with any placement: it is an exact enclosure, so a placed copy holds its exact
image under the placement's held basis and translation (`topo.Face.DenotedUnder`),
never a re-reading of the copy's rounded tag. `stitchrecord`'s `copyFaceUnder`,
`stitchrecord`'s `rebuildTopology` and `PatchEdges`'s `copyFacesUnder` (`internal/patchchain/body.go`) all carry it.

**A planar cap's copy carries its source's `CapRecord` under the identity
placement and none under any other.** The record is the plane the cap denotes,
the exact input of a `ToFace` stop (`agent-docs/evaluator-design.md` §5). A copy under
the identity placement denotes the same plane, so it holds the same record
(`CapRecord.Under`). A copy under any other placement denotes the exact image
of that plane, and a held composition of the record with the placement is not
that image, so the copy holds no record and is not a `ToFace` stop.

**Each result's own `Bounds` is a tight box exactly when its face is bounded
entirely by straight (`Line3`) edges on a `Plane` surface, and the sound
whole-receiver box otherwise.** A straight-edged planar face's enclosed
region is the polygon its own held vertices describe: the extreme along any
world axis is always attained at a vertex, so `faceBounds`
(`internal/stitchrecord/unstitch.go`) reads that box directly off the already-placed copy's own
vertex coordinates — no integration, no new proof, the same vertex-derived
reading every other planar measurement already publishes. A box's T3 worked
example is exactly this case: each of the six unstitched sheets reports its
own flat slab (the bottom `(0,0,0)`–`(100,60,0)`, the top
`(0,0,10)`–`(100,60,10)`, each wall its own thin rectangle) rather than the
whole box, and the six boxes' union still spans the original.

Every other face falls back to the receiver's own whole box
(`unstitchBounds`, `internal/stitchrecord/unstitch.go`) — sound, because a face's extent is always
a subset of the body it came from, but not proven tight. This covers a
CURVED surface (a cylinder wall bulges past the two seam vertices its own
loop holds) and, less obviously, a PLANAR surface with any non-`Line3` edge:
a disk's circular cap is flat, but its rim bulges past the single vertex a
full circle's own loop holds, exactly as a curved surface's rim does. `Box`
has no field that distinguishes "sound, not proven tight" from "proven
exactly representable" — `Exactness`/`Bound` state only whether further
NUMERICAL rounding remains, not whether the published extent is the
tightest one this evaluator could in principle prove. So an unplaced curved
face's box still reads `Exact` with a zero bound whenever the unplaced
receiver's own box did: that claims no further widening is needed to stay
sound, never that the box is this one face's tightest possible reading. A
receiver's box with a bound keeps its ends. `Stitch`, `Unstitch` and
`PatchEdges` publish the placed corners of their operands' boxes as they are
(`stitchbounds.PlacedBox`) and add to `Bound` the widest operand bound and the
weld's largest move, carried through the placement: a turned corner reaches up to
√3 times as far along an axis (`stitchbounds.TurnedWidening`). The rounding of
the placement itself is read at the box's corners, which can lie far past every
vertex of a curved face. A
statement of "sound but not tight" would need a new `Box` field. This is the one place in this design where `Exact`
does not imply tight, and it is a limit of `Box`'s own shape, not of this
evaluator.

### 6.6 Faces whose denoted surface may differ

A wall triangle of a curved `Loft` or of a twisted `Sweep`, and each cap of a `Loft` with such a wall, denotes a
surface that may differ from the polygon it holds, whatever departure is stored. The build that makes the face marks it,
and every face copy keeps the mark. Only that build bounds the difference, so welding never closes a set holding a
marked face.

A cap `Chamfer` of a `Loft` with a curved side is a different case. The chamfer denotes the offset of the held polygon,
and states the source's bow as an allowance against that `Loft` (`loft-design.md` §18). `Stitch` of its flat pieces
would drop that allowance, so the chamfer marks its walls and bands, and no welded set holding them closes. This is a
restriction on `Stitch`, not a statement about what those faces denote. The two caps stay unmarked, as the flat polygons
they are: every closing of the chamfer's own pieces holds walls or bands. The mark follows the source's marked walls, not
every positive allowance: a line-to-line wall whose chord does not leave its curve carries none, whatever its stations
carry.

**The full set.** `Stitch` returns the source `Loft` built again at its own placement, as `Copy` builds it, when:

- every operand is `Unstitch`'s own unmoved copy of one face of that body, or a `Copy` of one;
- every face of the body is named exactly once;
- the weld plan merges no corner, its vertex classes are the source's vertices one to one, and its welded edge groups
  are the two copies of each edge the source shares between two faces.

The `Loft` must then build again, with faces that agree with the source's: role, walk, both ends of every edge bit for
bit, and edges and corner nodes shared the same way. A build that fails returns its own error, and faces that do not
agree are `ErrUnsupported`.

The result's faces take the operand faces' provenance. Its producer is the `Stitch`, so a route that needs the
`Loft`'s own producer declines it. `Stitch` publishes no face successor map.

**Every other closed set** holding a marked face is `ErrUnsupported`. The refusal follows the orientation, closure
and vertex-link checks, so their errors keep their place. A moved piece keeps a rounding bound on its corners. Where
the weld plan finds no eligible weld, `Stitch` succeeds and returns a sheet with free edges, not a solid. The tested
moved pieces of a curved `Loft`, of a moved rejoin and of a moved `Loft` do so.

Neither Boolean gate takes the stitched mesh of a marked face as a proof of exact volume.

### 6.7 Mirrored copies

`Unstitch`, `PatchEdges` and `Stitch` copy their source faces under their own
placement. A reflecting placement applies one rule to each copy
(`surfaceplace.MirrorSide` for the face, `surfaceplace.MirrorUse` for each use
as the copy takes it over), reading nothing about the source face but its
geometry:

- The copy states the mirrored outward normal. A mirrored plane frame's U × V is
  the negation of that normal, so a plane takes the opposite `Reversed`, its
  denoted cap direction with it. A round surface keeps both.
- Every loop keeps the way it runs about that normal. It is run back from the
  same first use, except that a full circle keeps its direction and its axis,
  which already traverse the image the other way. An arc takes the negated axis.

A new patch face is fitted and given its origin from its source's walk, so a
mirrored replay picks the edge and the point the source's build picks. Its
finished walk is then placed by the same rule (`mirrorChain`,
`internal/patchchain/body.go`). In `PatchEdges` a loop placed under a mirror or
run back asks the context at every 256th use.

The full-circle rule reads the held carrier, not the record. `boundarywalk.WalkOf`
closes a circle whose recorded sweep is within 1e-12 of a whole turn, so a record that
stops a last digit short of its seam is held as a `Circle3` too. A copy then treats it
as a full circle, and so does a new patch face. No proof covers the missing piece.

The copy is the mirror image of what the same build gives in place, faults
included: a face whose loops run against its normal there still does, and a new
patch face fitted to such a rim points inward.

**A sheet whose own placement reflects** is built anew from its record and not
copied. Its builder walks each face along the recorded curve, round or up with
the sweep, back and down, and states the normal that the curve's direction
crossed with the sweep's gives. A reflection changes the side of that product, so
the builder negates it and keeps the walk: every loop then runs against its
normal. The record says so itself (`topo.SheetWalker`, read through
`topo.RunsAgainst`), without reading geometry, and `Unstitch` (§6.5),
`PatchEdges` (§5.2) and `Stitch` run the loops of their copies back.

| Sheet | Its record answers for a reflected placement |
|---|---|
| surface `Extrude`, and `Extrude` of an open run | yes |
| `PatchProfile`, whose loops follow the profile about the plane's normal | yes |
| `Revolve` through less than a full turn, of a profile or an open run | yes |
| `Revolve` through a full turn | no: its walls have only their two circles, which run the other way, against the normal as built and with it once mirrored |
| `Sweep` of a profile or an open run, along one line or arc | as the prism or `Revolve` it is built from |
| `Sweep` of a profile along several spans | yes; no where a span is a full turn, or was rebuilt as one by a coaxial `Cut` |
| `Sweep` of an open run along several spans | no claim, and it has no placement |
| Any other sheet | no claim |

All faces of a sheet turn or none, so neighbours still use a shared edge in
opposite senses. `Stitch` needs the same answer from every builder: it turns a
face until it fits its neighbour, so one sheet run back beside one left as it was
would put one of the two faces on the wrong side.

**Which side an open result shows is the first face's.** `Stitch` keeps the first
face of each connected set of the result, in the order of its operands, and turns
the others to fit it (`internal/stitchweld/topology.go` `Orientation`). So the
repair above holds for a tube given before its ends. An end that points into the
tube and is given first turns the walls inward, mirrored or not. A closed set of
flat faces takes its side from its exact signed volume instead (§6.4), and the
order does not matter there.

**A full turn keeps the sense of its circles.** As built they run against the
wall's normal, so `PatchEdges` on the free circles of a full turn of an open run
gives ends that lie on the other side than the wall. On its mirrored copy the
ends lie on the wall's side. `PatchEdges` takes such circles only where their
corner is exact. It is not where the run lies to the right of the axis, seen along
it in the sketch plane: the turn then starts at the rounded -2π, whose sine is not
zero, and Table R row R6 refuses.

A free-form wall states no
normal. It turns with its neighbours, `NormalAt` still refuses on it, and
`PatchEdges` still refuses its rim curve.

A mirrored copy agrees with the build in place mirrored within the stated bounds, not bit for bit. Running its
loops back can change the order of `Vertices()`, a flat face's diagonals, the STEP records and the number of
context polls. A closed flat-faced `Stitch` of mirrored pieces can still need the second orientation pass. An arc
of a copy takes the negated axis, so it can weld to an arc of a records-built body where it did not before, or the
reverse. The full-circle rule holds for each edge use, also inside a loop of several edges.

## 7. Table R — refusals and their sentinels

Every refusal is at the call, before any commit; the document and every
operand are unchanged. Each row uses a sentinel from `agent-docs/api-design.md` §12.
The caller acts on its distinction: `ErrDegenerate` is input with no usable
geometry, `ErrUnsupported` is this evaluator's reach.

**Table R — refusals**

| # | Condition | Sentinel |
|---|---|---|
| R1 | `SurfaceResult` on a feature this evaluator cannot yet build as a surface (Table D), and on a chain `Extrude`, `Sweep` or `Revolve`, whose result is always a sheet (§13.2) | `ErrUnsupported` |
| R2 | `PatchProfile` handed a profile that fails `agent-docs/api-design.md` §7's seam gates | as the seam states: `ErrForeignProfile` / `ErrStaleProfile` / `ErrInvalidProfile` / `ErrUnrecordableProfile` |
| R3 | `PatchProfile` handed a profile whose recorded boundary carries a free-form segment this evaluator cannot integrate | `ErrUnsupported` |
| R4 | `PatchEdges` selection holds an edge that is not free | `ErrDegenerate` |
| R5 | `PatchEdges` selection does not partition into closed chains, or a chain's plane-local walk crosses or touches itself | `ErrDegenerate` |
| R6 | `PatchEdges` chain is proven non-planar, or carries a nonzero bound so planarity is not proven | `ErrUnsupported` |
| R7 | `Stitch`'s welded set cannot be consistently oriented, fails the directed-edge parity leg, or has a vertex whose meeting faces are not one connected fan or path | `ErrDegenerate` |
| R8 | `Stitch` closes a boundary holding a face this evaluator has no closed-form flux integral for | `ErrUnsupported` |
| R9 | `Stitch`'s crossing audit proves a self-contact or self-intersection | `ErrDegenerate` |
| R10 | `Stitch`'s crossing audit exhausts its facet-pair ceiling | `ErrUnsupported` |
| R11 | `Unstitch` on a `Faceted` body | `ErrUnsupported` |
| R12 | `Stitch` handed no body, or `Unstitch` on a body with no evaluator payload | `ErrDegenerate` |
| R13 | `Stitch` handed bodies owned by different documents | `ErrForeignBody` |
| R14 | `Stitch` or `Unstitch` handed a retired body | `ErrRetiredBody` |
| R15 | a sheet handed to an operation Table X refuses | `ErrUnsupported` |
| R16 | `PatchEdges`'s selector resolves to nothing, or fails its own cardinality assertion | `SelectionError` wrapping `ErrNoMatch` / `ErrCardinality`, unchanged |
| R17 | `Stitch` handed a `BodySolid` operand | `ErrUnsupported` |
| R18 | `PatchEdges` chain's adjacent faces cannot be brought into agreement on the new face's orientation | `ErrDegenerate` |
| R19 | `PatchEdges` handed a receiver with no evaluator payload | `ErrUnsupported` |
| R20 | `Stitch`'s assembled lumps are not proven mutually separate by axis-aligned bounding box | `ErrUnsupported` |
| R21 | `Extrude` or `Revolve` handed a chain that fails one of §13.3's gates | as the seam states: `ErrForeignProfile` / `ErrStaleProfile` / `ErrInvalidProfile` / `ErrUnrecordableProfile` |
| R22 | `Revolve` handed a chain with both free ends on the resolved axis, or an on-axis free end whose incident walk lies along the axis | `ErrUnsupported` |
| R34 | `Sweep` over a chain along a composite path outside `agent-docs/sweep-design.md` §15.8's class (Table SC row SC7) | `ErrUnsupported` |
| R35 | `LoftChain` whose two recorded planes are not exactly parallel, or whose to-plane origin does not lie strictly on the from-plane's positive side (`agent-docs/loft-design.md` §16.2, Table SL row SL5) | `ErrUnsupported` |
| R36 | `LoftChain` over a curved correspondence, because no side is yet stated for each computed station (`agent-docs/loft-design.md` Table SL row SL7) | `ErrUnsupported` |
| R24 | `Thicken` outside §16.1's seven sheet families, on a solid or unrecorded sheet, or on a receiver outside its admitted section class | `ErrUnsupported` |
| R25 | `Thicken` with a wrong-kind, non-finite, negative or zero thickness | `ErrUnitKind` / `ErrNotFinite` / `ErrNegativeMagnitude` / `ErrDegenerate`, respectively |
| R26 | `Thicken`'s offset or assembled section drops a feature, cannot close a join, crosses or touches itself or the source boundary, fails strict nesting, or has an undecided offset audit | `ErrUnsupported` |
| R27 | `Thicken`'s offset or assembly cannot prove the generated plane-local geometry and millimetre thickness exact; a receiver's own interval cannot prove positive height | `ErrUnsupported` |
| R28 | `Thicken` on a retired receiver | `ErrRetiredBody` |
| R29 | `Trim`, `Extend` or `Split` handed a pair `agent-docs/surface-intersection-design.md` §2's entry gate refuses, or a resolution its §6 cannot complete | as that table states: `ErrUnsupported` / `ErrUnrecordableProfile` |
| R30 | `Trim` whose tool separates no fragment of the receiver, or `Split` whose tool separates no part of the target | `ErrDegenerate` |
| R32 | a curved stitched mesh lacks §10.1's one-source route or §10.2's proven sibling-weld route, has an unsupported surface kind, or has a non-identity stitch placement | `ErrUnsupported`, naming a source surface kind |
| R33 | `Revolve` over a chain with an interior on-axis junction lacking one swept-wall end and one axis-line end, or with repeated on-axis junctions at one axial coordinate | `ErrDegenerate` |
| R37 | `Offset` on a live body other than §17.1's admitted `patchPayload` or profile-fed `prismPayload` sheet — a solid, a sheet with no evaluator payload, or a prism sheet whose section is outside §17.1's admitted shapes | `ErrUnsupported` |
| R38 | `Offset`'s prism offset drops a feature, cannot close a join, crosses or touches itself, or has an undecided offset audit or interval proof | `ErrUnsupported` |
| R39 | `Offset` cannot prove the prism arm's generated plane-local geometry and millimetre distance exact, or cannot carry the patch arm's translation | `ErrUnsupported` |
| R40 | `Offset` with a wrong-kind, non-finite, negative or zero distance | `ErrUnitKind` / `ErrNotFinite` / `ErrNegativeMagnitude` / `ErrDegenerate`, respectively |
| R41 | `Offset` on a retired receiver | `ErrRetiredBody` |
| R43 | `Thicken` on a revolve sheet or a chain revolve shell whose axis is not stated exactly along a recorded plane axis, whose swept offset has no proven strictly positive radius from that axis over the whole interval, or whose assembled section leaves the axis side undecided (§16.5, §16.7) | `ErrUnsupported` |
| R44 | `Thicken` on a chain-fed sheet holding more than one recorded walk, carrying a nonzero section displacement, or holding a walk outside §16.6's axis-parallel right-angle class | `ErrUnsupported` |
| R45 | A chain prism ribbon requests a chord tolerance at or below its own section displacement | `ErrUnsupported` |
| R46 | `PatchEdges` chain holding a circular edge whose curve bound could not be proven (a cap copy at a sweep end with no denotation, a bound not below half the radius), so the new face has no proven area (§5.2) | `ErrUnsupported` |
| R47 | `Stitch`'s closed, all-planar boundary whose triangles enclose a negative volume in both orientations (§6.4) | `ErrUnsupported` |
| R48 | `Stitch`'s closed, all-planar boundary whose triangles do not walk every edge both ways, since a joined corner turned a face's polygon round in its plane (§6.4) | `ErrUnsupported` |

R6, R8, R10 and R20 are `ErrUnsupported` rather than `ErrDegenerate` on
`agent-docs/api-design.md` §8's own distinction: the input names real geometry and
the refusal is this evaluator's reach, not a zero or self-crossing region. R5,
R7 and R9 are `ErrDegenerate` because the geometry itself is the problem and
no later evaluator admits it. R11, R15 and R17 are `ErrUnsupported` for
permanent boundaries rather than staged ones, which is the same use
`agent-docs/modify-design.md` Part R already makes of the sentinel: the caller's move
is a different operation, not a later version. R18 joins R5, R7 and R9 for the
same reason: an inconsistent assembly is the problem, not this evaluator's
reach. R19 joins R11, R15 and R17: a body this evaluator did not build is a
different operation's receiver, not a later version of this one.

R21 reuses the four seam sentinels. Each names a CAUSE — a foreign source, a
stale snapshot, a failed authentication, a range this seam cannot record
exactly — and the caller's repair is the same whether a profile or a chain
carried it (§12 widens each sentinel's stated cause to name both).
R29 is `ErrUnsupported`; its pair-sharing-no-generator case is permanent
(`agent-docs/surface-intersection-design.md` §4). R30 joins R5, R7 and R9 as
`ErrDegenerate` when a tool separates nothing.

R22, R34 and R36 are `ErrUnsupported` and STAGED: each names real
geometry, and each waits on a topology build rather than on a different
operation. R43 and R44 are `ErrUnsupported` and NOT staged in that sense:
each names a receiver whose own geometry the proof cannot decide — an axis
whose re-expression rounds, a swept offset that reaches the axis, a section
displacement no exact-generation gate can hold — so the caller's move is to
change the model (§16.5 to §16.7).
R35 is `ErrUnsupported` and NOT staged in the same sense: the ribbon
between two non-parallel open walks exists, and what this evaluator lacks is a
stated positive side for it (`agent-docs/loft-design.md` §16.2), a reach
boundary its own §16.6 names. The one
refusal in §13 that is permanent has no Table R row at all, because the
compiler carries it: `PatchProfile` takes a `*sketch.Profile`, and
`LoftChainCommand` has no `SurfaceResult` method
(§13.2, §13.5). A chain `Extrude`, `Sweep` or `Revolve` is the exception: its
command type is shared with the profile form, so
`SurfaceResult` compiles and returns `ErrUnsupported` at run time
(§13.2).

R32's own naming is not uniform across its causes, and the row's wording
states the weaker claim true of all of them. `stitchtess.Curved`'s
surface-kind switch (`internal/stitchtess/stitch.go`) walks `sp.Faces` in order and
returns at the first one its switch does not recognize, so that cause names
the actual offending face's surface kind. Every other cause the row
covers — an incomplete or duplicated face pairing, a non-identity stitch
placement, a broken sibling ancestry check — returns through one shared
`refuse` closure that always names `sp.Faces[0]`'s surface kind instead, no
matter which face the cause itself points to, because most of those causes
(a mismatched weld group, an omitted original face) name no single face at
all. "Naming a source surface kind" is true of every cause for that reason;
only the unsupported-surface-kind cause additionally names the one at fault.

R37, R38 and R39 take `ErrUnsupported` for the reasons R24, R26 and R27 take
it: a receiver family this evaluator holds no recorded generator for, a
construction it cannot prove, and a value it cannot generate exactly are each
this evaluator's reach rather than geometry with
no usable shape. R40 and R41 restate R25 and R28 for `Offset`,
so a caller reads both entry points the same way.

## 8. Measurements

| Reading | Sheet body |
|---|---|
| `Area` | the sum of its faces' areas, each from the engine that already computes it, with the composed bound (§4.3, §5.1) |
| `Bounds` | the face set's box, from the existing per-payload extent readings |
| `Volume` | `ErrNotSolid`, for every sheet — closed or open, proven sound or not |
| `Centroid` | `ErrNotSolid`, on the same terms |

**`Volume` and `Centroid` refuse a sheet by kind, not by soundness.** On a
solid, `ErrNotSolid` reports a defect (`IsSolid()` false on a `BodySolid`
body); on a sheet it reports a category. `Kind()` distinguishes them
(§2.1), and `agent-docs/api-design.md` §6's rule that
`volume == 0` must never mean both "empty" and "not a solid" is what makes
the error the right shape in both cases.

**A sheet has no area centroid in this design.** The centroid of a region and
the centroid of a surface are different quantities, and adding a second
`Centroid` meaning on the same method would be exactly the overloaded
answer §4 of the core rejects. No separate reading exists.

Every reading a sheet carries is judged by the tolerance gate exactly as a
solid's is (`agent-docs/verification-design.md` §2, §5). That gate's reference
diameter is proven per payload by `internal/clearance/pairkernel/gate.go`, and every sheet payload
supplies one from geometry it already holds: a surface-result body's is its
solid's, from the same extent readings §4.3 reuses; a patch's is its recorded
boundary's own two farthest points; a stitched sheet's is its face set's. No
sheet payload withholds the gate.

## 9. Verification

### 9.1 Table V — what `Verify` says about a sheet

**Table V — a sheet body's report**

| `BodyReport` field | Sheet body |
|---|---|
| `Validity.Outcome` | `ValidityValid` when the sheet audit's three structural legs hold and non-self-intersection is admitted by construction; `ValidityInvalid` on a proven structural violation; `ValidityUndecided` otherwise |
| `Topology.Lumps` | the connected-piece count, as on a solid |
| `Topology.Voids` | `0` — a sheet bounds no cavity |
| `Area`, `Bounds` | present and gated, as on every body |
| `Region` | **nil, always** |
| `Wall` | `ScalarNotRequested` when omitted; `ScalarUnavailable` with a `DiagSurveyPrerequisite` when requested |
| `Undercut` | `CoverageNotRequested` when omitted; when requested, **only a surface-extruded prism sheet answers**: `CoverageComplete` / `CoveragePartial` / `CoverageUndecided` exactly as a solid's own three-valued reading (§9.1 below); every other sheet family — loft, stitch, one-span sweep, revolve, arc/composite sweep, `Patch`, `Unstitch`, or a prism/loft sheet with a nonzero section displacement — reads `CoverageUnavailable`, with `DiagUnsupportedSurveyPayload` when its payload class is one the survey dispatch does not name, or `DiagSurveyPrerequisite` when its own validity is not `ValidityValid` |
| `ConcaveRadius` | `ScalarNotRequested` when omitted; `ScalarUnavailable` with a `DiagSurveyPrerequisite` when requested |
| pair rows | §9.3 |

**The sheet validity audit reads the recorded topology directly; it is not
§6.4's closure audit with closure dropped.** `loftCrossingAudit` proves its
three properties over a triangulated, all-planar face set sharing one exact
vertex table (§6.4) — an input a surface-extruded wall cannot supply. Its
`Plane`, `Cylinder` or `NURBSSurface` geometry, rimmed by `Arc3`, `Circle3` or
`NURBSCurve` segments, would first have to be chorded into triangles, and
admitting a sheet because its CHORD MESH audits clean is an admission gate
resting on an approximation — the very thing `CLAUDE.md`'s reject-only rule
forbids. No chording, and no reuse of `loftCrossingAudit`, reaches a curved
wall soundly.

The sheet audit instead runs three structural legs over the held
`Body`→`Lump`→`FaceShell`→`Face`→`Loop`→`CoEdge`→`Edge` chain — every face has at
least one loop of at least one coedge; every edge is adjacent to one or two
faces (three or more is non-manifold); and every two-face edge is traversed by
exactly one forward and one backward coedge, with a coedge-use count that
disagrees with the edge's own adjacent-face count also a violation — plus a
fourth leg, non-self-intersection, admitted by construction alone and never by
a residual or a chord test. A surface-extruded sheet earns the fourth leg
because `sketch` already proved the recorded section a simple closed planar
region, `prismrecord.Build` already refuses a non-positive sweep height, a
simple planar region crossed with a positive interval cannot self-intersect,
and the rigid placement that follows preserves that. A surface-result loft
earns it on a STRONGER argument: the evaluator cannot return a loft body at
all unless `agent-docs/loft-design.md` §6's crossing audit already passed over the
COMPLETE held triangle set — walls and both caps together — so
non-self-intersection of the walls alone, the sheet's own published faces
once the caps are omitted, follows from non-self-intersection of that
superset with no further proof needed. A positive section displacement (that
loft's own `sectionDelta`) means the body denotes a curved surface the held
chords are only within that displacement of, so simplicity of the chord mesh
does not transfer to the surface it stands for, and the fourth leg is
undecided rather than violated there too. A loft holding a CHORDED cell
(`agent-docs/loft-design.md` §5.2) at zero `sectionDelta`, a degree-1 free-form
pair, is undecided on the same reading: each wall cell denotes a bilinear
ruled patch, and the audit cleared the triangle pair instead. A revolve sheet earns the fourth
leg on a different argument, since its own build runs no crossing audit over
a triangle set at all: it admits when the sweep is exactly one full turn
(`full == true`) AND the recorded profile's radial minimum about the resolved
axis is proven non-negative. Every boundary stretch lying on the axis is
classified `wallAxis` and emits no face, so the face set is the revolution of
the boundary's off-axis part alone; two distinct off-axis generating points
map to the same 3D point only by sharing the same radius and axial position,
which a simple closed planar region's boundary — `sketch`'s own proof — does
not repeat, so that face set is injective off the axis, and `full` makes the
angular fibre traverse it exactly once, so no off-axis point is covered
twice. The radial condition is deliberately stricter than `revolveplan.ResolveAxisSide`'s
own build-time gate, which admits down to a `-tol` band rather than proving
the minimum clear of zero — an admission gate resting on a tolerance is what
CLAUDE.md's reject-only rule forbids. For a direct Revolve on the positive
axis side, `revolveplan.ResolveAxisSide` also records a strict zero-threshold proof from
its profile scan when one exists. `revolveplan.Payload.ProvesSimple` reuses that
proof only while the profile and axis are unchanged; otherwise it scans the
recorded profile again at zero. A revolve build calls
`revolveplan.ResolveAxisSide`, whose `revolveaxis.AuditProfileAxisContact`
refuses a free-form segment when `Frame.RadialLower` is not positive, so this leg adds no free-form gate of its own. A partial-turn revolve sheet, or one whose radial minimum is not proven
clear of the axis, earns no such proof: the fourth leg is undecided, not a violation. A one-span straight sweep, a chain-fed prism ribbon, a one-span straight chain
sweep and a chain loft ribbon earn it likewise (`sweeprecord.Payload.ProvesSimple`,
`chainrecord.Payload.ProvesSimple`, `sweeprecord.ChainPayload.ProvesSimple`,
`loftrecord.ChainPayload.ProvesSimple`). Any other construction earns no
proof either, for the same reason, EXCEPT a `bodyPatchPayload` that admits
under §6.4's Rule P: the identical `topo.ProvesSimple` predicate serves
both `Stitch` and `Verify`, so a `PatchEdges`-capped sheet that closes its
receiver's own rim by identity earns the fourth leg here too, whether or not
it is ever stitched into a solid. A free edge, which on a closed body would
be the watertightness failure, is the expected shape here and is counted by
the structural legs rather than faulted.

**`Region` is nil for a sheet even when `Validity.Outcome` is
`ValidityValid`.** `agent-docs/verification-design.md` §1 currently states the
biconditional over validity alone; §12 amends it to validity **and** kind. A
sound sheet is a sound *boundary*, which is the whole of what the caller
asked to be true about it.

**The wall and concave-radius surveys need a solid**, and say so. Each asks a
question about material — how thin a wall is, how tight a concave feature is
— and a sheet has none. `DiagSurveyPrerequisite` is the existing code for "a
requested survey needs a proven solid"; §12 widens its stated cause to
include a sheet asking either one, so a caller branching on it already
handles this. The undercut survey is different: draft analysis on an
oriented sheet is a real question — Fusion answers it — and §14 Table D row 3
answers it over a surface-extruded prism sheet's positive side, the one
sheet family whose walls carry every input the existing reader needs
(Table V's `Undercut` row). A sheet whose family the survey cannot yet
answer reads `CoverageUnavailable` through `DiagUnsupportedSurveyPayload`
rather than `DiagSurveyPrerequisite` — it is not blocked on having no
material, it is blocked on this evaluator not yet proving one over that
family's geometry.

### 9.2 What a sound sheet costs

**This holds only for a family whose construction proves §9.1's fourth
leg** — the families §9.1 lists, each at a zero displacement
(`sectionDelta` for a loft). **A document holding only
sheets from such a family verifies fully and reads `Sound`, provided no survey
was requested.** Nothing about a PROVEN sheet makes a report `Suspect` on its
own: its boundary quantities are gated like any other, its validity is decided
in `Verify` — exactly where every other body kind's is, so a sheet's audit is
not a special build-time step — and an omitted survey reads its
`NotRequested` outcome as everywhere.

Two things do cost a PROVEN sheet a `Suspect`, and both are the caller asking a
question a sheet cannot answer: a **requested** wall or concave-radius
survey, which reads `Unavailable` with a `DiagSurveyPrerequisite` (§9.1); and
§9.3's pair rule, where a sheet's box meets a solid's. Neither fires on a
model that only holds proven sheets and only asks the core questions. A
**requested undercut survey is not one of these two** on a surface-extruded
prism sheet at a zero section displacement: it answers over the sheet's own
positive side (§9.1) exactly as it would on the equivalent solid, so a
document holding only such a sheet and asking `WithPullDirection` can still
read `Sound` when every wall provenly clears.

**A sheet whose family has no such proof reads `Suspect` regardless of what
the caller asks.** A PARTIAL-turn revolve sheet's fourth leg is undecided —
its own build runs no crossing audit over its triangle set at all, and §9.1's
construction argument needs a full turn — so a document holding one, even
alone and with no survey requested, already reads `Suspect` through
`Validity.Outcome == ValidityUndecided` and its `DiagUndecidedValidity`
diagnostic. A full-turn revolve sheet whose radial minimum is proven clear of
the axis instead earns the fourth leg by construction (§9.1) and can read
`ValidityValid`. An arc-reduced or composite sweep sheet has the
same undecided leg for the same reason: neither construction has a
crossing-audit proof, nor §9.1's full-turn argument, for `Verify`'s switch to read.

### 9.3 Pairs

**A stitched `BodySolid` takes the solid-solid path (`pairkernel.Pair`), never
this section's own `pairkernel.SheetSolid`** — §6.3's Table C already decided it is
a solid, not a sheet, so this section's box rule and diagnostics do not
govern it; `agent-docs/clearance-design.md` §2/§8 own its own carrier-model gate
and the diagnostics a pair holding one reads.

`agent-docs/interference-design.md` §2 keeps **only proven solids** for its own four
relations (§1 there), so a pair with a sheet operand needs a different
question answered. Silence is the wrong answer: a caller whose sheet passes
straight through a solid would get no row and a `Sound` report, which is the
confidently-wrong outcome the project exists to prevent.

**The rule turns on box separation, which §3.1 of that design already runs:**

- **bounds-inflated boxes separated** → nothing is emitted under the default
  call. A sheet-sheet pair stays silent regardless of `WithClearances()`,
  since neither operand offers a closed boundary to measure a gap against. A
  sheet-against-solid pair honors `WithClearances()` exactly as a solid-solid
  pair does (`agent-docs/interference-design.md` §3.1: box separation does not
  measure the true gap, and the analytic kernel still runs when a gap is
  asked for): the decision procedure below still runs, with the box
  separation already excluding crossing and containment, and reports the
  measured gap like any other pair.
- **boxes meet** → the decision procedure below always runs, whether or not a
  gap was asked for — a crossing must be checked either way.

A model with a sheet parked away from every solid verifies clean; a sheet that
might be cutting through one is decided.

**A sheet whose own validity is undecided or invalid does not take this box
rule.** It inherits the existing filter that only a proven-valid body enters
pair work at all (`agent-docs/interference-design.md` §2), so it never reaches
either bullet above. No report reads falsely `Sound` for it: such a sheet
already contributes its own `Suspect` or `Unsound` through `Validity`, with no
help needed from the pair rule.

**A sheet-sheet pair takes none of the decision procedure below.** Neither
operand offers a closed boundary to cast the other against — the procedure's
last step needs a solid's boundary to cast a witness through — so a
sheet-sheet pair whose boxes meet goes straight to `DiagUnsupportedPairSheet`,
`Suspect`.

**The decision procedure, for a sheet operand against a proven solid whose
boxes meet OR whose separated boxes were asked for a gap
(`pairkernel.SheetSolid`, `internal/clearance/pairkernel/kernel.go`):**

1. Build the clearance kernel's own carrier model (`agent-docs/clearance-design.md`
   §2) for both operands. Either one missing — a revolve sheet is refused a
   model outright, or an operand is multi-lump or faceted — leaves the pair
   **undecided**.
2. Run the existing candidate enumeration (§3 of that design) over the two
   models UNCHANGED, with one omission: the §6 coplanar contact certificate is
   never run. That certificate proves each body's material lies wholly on its
   own side of a shared plane, which is a claim about material a sheet does
   not have, so it could never fire honestly here.
3. An admitted transversal crossing between a sheet face and a solid face
   proves the sheet **crosses** the solid's boundary. Box separation already
   excludes this outcome — a box that does not even meet the solid's own box
   cannot admit a crossing — so this step never fires when the boxes were
   separated.
4. Absent a crossing, an unsure candidate, an infinite proven upper bound, or
   a proven lower bound at or below the tolerance leaves the pair
   **undecided** — the same standard the solid-solid path already holds a
   small residual to.
5. A proven POSITIVE lower bound means the sheet's boundary misses the
   solid's boundary entirely. **When the boxes were already proven
   separated, that alone decides outside** — a box that does not meet the
   solid's own box cannot admit containment either, so the witness cast below
   would only confirm a settled answer, and is skipped, exactly as
   `pairkernel.Pair`'s own `nestingExcluded` parameter skips its
   two-directional cast for a box-proven solid pair. Otherwise, one
   deterministic sheet vertex — the same witness `agent-docs/clearance-design.md`
   §2's per-shell casts already use — is cast through the solid's existing
   three-outcome containment cast (`bodyGeom.pointInBody`,
   `internal/clearance/pairkernel/geom.go`): inside proves the sheet **contained**, outside
   proves it **outside** with the measured gap, and a failed cast leaves the
   pair undecided.

**Why one witness decides the whole sheet.** Once the boundary distance is
proven positive, the sheet's boundary misses the solid's boundary entirely.
Being one connected shell, the sheet then lies wholly within one connected
component of space minus that boundary, so one point's membership answers for
the whole shell. The premise is asserted, not assumed: §2.2 gives a sheet lump
exactly one shell, and the clearance kernel already refuses any body with more
than one lump a model at all, so a sheet that reaches this step always has
exactly one witness to cast. The two-directional cast the solid-solid path
runs (`agent-docs/clearance-design.md` §2) exists for a different reason — an inner
body's several shells can be cut apart by the outer body's void shells, so the
outer's own witnesses must be checked too — and a one-shell sheet has no void
shells of its own for anything to cut apart, so the reverse cast is not merely
skipped as an optimization: it has nothing left to prove.

**The report each outcome produces:**

- **Crossing** → the pair reads `Interfering` and carries exactly one
  diagnostic, `DiagSheetSolidCrossing` — stable token
  `"sheet_solid_crossing"`, `Reading` `ReadingNone`, every `Observed*`,
  `Required` and `Body` nil, `Pair` set. No `Interference` row is emitted: a
  sheet encloses no region, so there is no overlap volume to report, and that
  absent row is **not** a proven non-overlap here — it is the ordinary shape
  of a sheet pair report, crossing or not.
- **Contained**, or **outside** → the pair reads `Sound`, no diagnostic.
  Under `WithClearances()` it carries a `Clearance` row with the SAME proven
  gap interval either way: `agent-docs/api-design.md` §6.2 states the consequence
  that follows.
- **Undecided** (missing model, unsure candidate, or a failed witness cast)
  while the boxes MEET → the pair keeps `DiagUnsupportedPairSheet`,
  `Suspect`. Its message names the kernel's own failure to settle the
  pair, not an unsupported sheet operand — a sheet body is fully supported;
  some of its pairs are not yet decidable. The same undecided answer while
  the boxes are SEPARATED is `DiagUndecidedClearance` instead, `Suspect`: box
  separation already proves the sheet outside the solid, so only the
  requested gap itself is unmeasured — the same code and the same reasoning
  a box-proven solid-solid pair uses when its own kernel cannot measure the
  gap (`agent-docs/verification-design.md` §1.1).

**`DiagUnsupportedPairSheet` is the existing code in the
`DiagUnsupportedPair*` family**, stable token `"unsupported_pair_sheet"`,
`Reading` `ReadingNone`, every `Observed*` and `Required` nil, `Pair` set,
contributing `Suspect`. `DiagSheetSolidCrossing` is its sibling code for the
decision procedure's crossing outcome. §12 records both.

A sheet face that chords a curve widens the gap, and turns a crossing of the held faces into undecided (§6.2).

## 10. Tessellation and export

**A sheet body tessellates, with the closed-mesh audit replaced by the
manifold-with-boundary audit.** `agent-docs/tessellation-design.md` §1.2 owns that
audit's three requirements, the fact that every other row of its §1 contract
binds a sheet mesh unchanged, why a sheet mesh reaches no boolean, and what
`STL` and `OBJ` write. §12 records the amendment.

A surface-result **prism** (`Extrude`) sheet tessellates and exports: its
walls chord exactly as the solid the same record would build, both caps are
omitted from the mesh exactly as they are from the body, and the
manifold-with-boundary audit runs in the closed-mesh audit's place.

A `PatchProfile` sheet chords its recorded outer and hole loops once, then
triangulates the planar region with every facet assigned to its single live
face. Its free mesh edges follow the recorded free rims, and the same sheet
audit checks them. Its positive winding follows the sketch-plane normal,
including after a reflected placement. The patch mesh checks facet area at
every level and facet contact at `VerifyBoundary` or above. It carries a
two-sided trim and coordinate bound, and no occupied-volume proof.

A surface-result **revolve** sheet tessellates and exports the same way: its
walls chord exactly as the solid's, a partial sweep omits both caps from the
mesh — and, where the profile meets the axis, the on-axis edge only the caps
carried — and a full revolution mints no cap in either kind, so its sheet
mesh is bit-identical to the solid's and carries no free edge at all. With no
free edge to tell them apart, the manifold-with-boundary audit agrees with
the closed-mesh audit that a full-turn sheet would otherwise run, which is
where a CLOSED sheet's mesh is settled (§14). The signed-volume orientation
check (`agent-docs/tessellation-design.md` §1.2) runs only when the mesh is
closed — a solid, or a full-turn sheet — and never on an open partial-sweep
sheet, where that sum is anchor-dependent and decides nothing.

A surface-result **loft** sheet tessellates and exports its recorded wall
triangles. The payload holds walls before both cap ranges, so `loftrecord.Tessellate`
copies only `tris[:walls]` and attributes each triangle to its live
`side(i,j,k)` face (§4.2). `internal/loftmesh.RestateLoft` hands the mesh and the per-face chain counts
of the body's recorded free edges (`topobuild.FreeChainCountsByFace`) to
`internal/tessellation.RequireSheetBoundary`, which matches the exposed section rims
to them, and `internal/tessellation.RequireSheetVertexLinks` checks the
open boundary vertices. The complete held set still supplies the build-time
crossing and whole-shell orientation proofs; the open mesh does not run the
signed-volume audit, whose sum depends on the anchor when caps are absent.
The sheet mesh carries no occupied-volume proof.

An all-planar `PatchEdges` result tessellates when every face has a zero-bound
normal and only `Line3` edges. `internal/patchmesh.Planar` triangulates the live
faces over one shared vertex table. Each new fill's triangles use the
opposite direction from the source face's triangles along their shared rim;
the whole set reverses under a later reflected placement. A filled open rim
therefore has no mesh free edge, and an unfilled rim remains a mesh free edge.
The sheet audit checks both cases. Each face bound includes its largest
vertex bound and its `AxialDelta`; the area proof charges those terms per
triangle. `VerifyBoundary` and `VerifyAll` also check facet contact. A
`PatchEdges` result whose source is one complete circular surface extrusion
also tessellates when it fills one or both whole-circle rims in the same call.
The source prism mesh supplies one station grid for the cylindrical wall and
the new planar fills. Each fill reuses its wall ring's vertex indices, and
every triangle names a live face of the patched body. The source wall bound,
circle sagitta under the source frame's stretch, source coordinate bound,
axial displacement, and any later rigid placement give each face a two-sided
bound. At `VerifyAll`, exact
held-triangle area intervals are compared with each face's certified area.
The sheet and facet-contact audits run on the completed mesh. A later
`PatchEdges` call on that result, or another curved source outside this prism
route, still refuses tessellation. No `PatchEdges` sheet publishes an
occupied-volume proof.

**A stitched `BodySolid` is a different case from every sheet above, and its
own mesh follows §14 Table D row 5.** A
stitched solid is not a sheet — Table X's whole subject — so nothing above
governs it. A closed stitched body with recorded triangles (including
“Closed rectangular tube after Unstitch”) restates the triangle set `Stitch` already
assembled and audited (`internal/stitchtess/stitch.go`), the same shape
`agent-docs/tessellation-design.md` §2's `loftPayload` row restates a loft's: no
chording, no retriangulation, no moved coordinate, and so no chord tolerance
to take. Its per-face bound is the largest `Vertex.Bound()` over the vertices
that face's own triangles touch, zero exactly when every one of them is —
the box worked example's own case.

**An OPEN, all-planar stitched body IS a sheet** (`Kind() == BodySheet`,
Table X's `Tessellate`/`STL`/`OBJ` row), and its mesh is the identical
restatement of the same triangle set `Stitch`'s own build already assembled —
the one it triangulated to check its own perturbed area sum (§6.4). It runs
`agent-docs/tessellation-design.md` §1.2's manifold-with-boundary audit in the
closed-mesh audit's place, exactly as a surface-result prism or revolve
sheet's own mesh does above: `topobuild.RequireSheetMesh` has
`internal/tessellation.RequireSheetBoundary` prove every free directed
edge attributes, face by face and chain count by chain count, to the body's
own recorded free `Edge`s, and `internal/tessellation.RequireSheetVertexLinks` is its own
vertex-link safety net for an open boundary vertex's path-shaped link.
Attribution holds with no role lookup at all —
`agent-docs/tessellation-design.md` §4's own point about a stitched body's
non-unique roles — because `stitchPayload.TriFaces` and `Body.Edges()`'s own
`Faces()` both name the identical LIVE face pointer `stitchrecord`'s `rebuildTopology`
built, so the mesh side and the body side of the audit agree by construction,
never by coincidence or by a second geometric test.

A stitched body holding a face that is not a `Plane` bounded entirely by
`Line3` edges follows the revolve-backed route below when its source qualifies.
The mesh publishes a zero occupied-volume proof
(`symDiffOK == true`) only for a CLOSED, all-planar body whose every vertex
carries a proven bound of exactly zero (`stitchbounds.ZeroBound`, the same
gate `agent-docs/clearance-design.md` §2's stitch arm applies): every held vertex
is then the true boundary vertex, every triangulated polygon is that face's
own exact `Line3` boundary, and ear clipping tiles it exactly, so the held
triangle set occupies exactly the denoted volume, and `Union`, `Cut` and
`Intersect` admit it like any other zero-bound operand. Every other stitched
body — open, curved/mixed, placed, or certificate-welded — publishes
`symDiffOK == false`, so a boolean keeps refusing it: an open one on the
identical reasoning Table X's boolean row states for any sheet, a closed one
on the `booloperand.RequireVolumeProof` arm — whatever the exact
tetrahedron sum itself already proves about signed volume.

Two consequences hold. A sheet mesh is never a boolean operand, which Table X's
boolean row rests on. An open body's STL is not a solid file, and `export.STL`'s
doc comment says so.

### 10.1 Curved stitched mesh from one revolve sheet

Table D row 9 admits a curved or mixed stitched body only when every source
face came from one `revolvePayload` sheet, the source face set is complete,
`Stitch` made no new edge weld or vertex-class merge, and the stitch
placement is the identity.
The source mesh is built through `revolvetess.TessellateRevolve` at the requested chord
tolerance and verification level. Its faces may be `Plane`, `Cylinder`,
`Cone`, `Sphere` or `Torus`, the same surface kinds the flux integral admits.
Any other surface kind, incomplete source face set, new weld or vertex merge, or
unsupported source payload returns `ErrUnsupported` naming a source
surface kind (Table R, R32). This restriction is on the source
construction proof, not on a surface tag by itself. Re-chording a tagged
surface independently was rejected: `Surface` does not record the generating
walk, the shared angular count, or the source mesher's certified rounding.

The source revolve mesh uses one global angular sequence and shared meridian
stations across every source face. `Stitch` copies each source face to one
live face without moving a coordinate under this gate. Reattribute each
triangle through that source-to-live pairing, and reverse its winding when
the live face's `reversed` bit differs from the source face's. The copied
vertex and triangle arrays are fresh; neither the source mesh nor the
stitched body aliases a returned array. A newly welded curved edge from
separate source meshes is refused because their chord stations can differ.
That refusal is necessary even when the two analytic edges share a CURVE
certificate: the certificate proves equal curves, not equal mesh samples.

Each live face inherits its source mesh face bound. That bound already
composes the meridian sagitta, angular sagitta, construction rounding and
source placement rounding through `agent-docs/tessellation-design.md` §8. The
stitch gate proves zero extra placement and zero new weld displacement, so
the copied mesh adds no term. Its `areaSlack` is the source mesh's proved
non-cancelling area allowance. A chorded mesh never claims a zero bound
merely because the source has no recorded triangles. A closed chorded body
publishes no occupied-volume proof (`VolumeVerified() == false`); its signed
volume and its boundary displacement do not bound symmetric difference.
At `VerifyNone`, the source revolve contact audit is skipped and
`BoundaryVerified()` is false. It is true after `VerifyBoundary` or
`VerifyAll` passes that audit. An open sheet also keeps
`VolumeVerified() == false` at every level.

A closed result runs `internal/tessellation.RequireClosedMesh` and `tessellation.RequireVertexLinks` on the
reattributed set. An open result runs `topobuild.RequireSheetMesh` and
`internal/tessellation.RequireSheetVertexLinks` instead. A curved free `Edge` can contribute
several free directed mesh edges: `topobuild.RequireSheetMesh` compares connected
boundary chains per live face, not edge counts. Both sides use the same
live `*Face` pointer, and a source rim's consecutive chord segments stay
one chain. The rejected alternative was matching one mesh segment to one
recorded curved `Edge`; that would reject every sufficiently chorded rim.

### 10.2 Curved welds among one revolve sheet's unstitched faces

An OPEN stitched body also reuses the source revolve mesh when its inputs
are the complete set of single-face sheets made by `Unstitch` on one
revolve sheet, with no placement on the pieces or on the stitch. Every
`unstitchPayload.Face` must belong to that same original sheet, and each
original face must appear once. The original may be retired: its payload
and faces remain readable, and `revolvetess.TessellateRevolve` works from that immutable
record. This route admits a new weld only when each welded pair of copied
`Edge`s maps back to the SAME original `*Edge` and every vertex class maps
back to ONE original `*Vertex`. It also requires every original two-face
edge to be re-welded in the stitched body. A failed ancestry check is R32.
The rejected alternative was accepting equal edge coordinates or a CURVE
certificate alone: either can weld analytic curves while two independently
chosen mesh chord sequences still differ.

`Unstitch` copies each face's loops, coedges and vertices in order. The
stitch gate pairs a copied edge and vertex with its original by those
recorded loop positions, then checks the weld plan against original pointer
identity. The source revolve mesh already gives the two original faces
identical chord stations at their shared edge through its global angular
sequence. Reattributing all its triangles through original face → live
stitched face therefore restores the same seam after the real weld. No
coordinate is snapped, interpolated or moved by this mesh path. Each face
inherits its original mesh bound, including meridian/angular chording and
construction/placement rounding; the identity copy and pointer-proven weld
add zero displacement. The source mesh's area allowance and the sheet
audits of §10.1 apply unchanged. This route publishes
`BoundaryVerified()` after the source contact audit and never publishes
`VolumeVerified()` for the open sheet.

## 11. Table X — which existing operations admit a sheet

**Table X — a sheet as receiver or operand**

| Operation | With a sheet | Why |
|---|---|---|
| `Union` / `Cut` / `Intersect` | `ErrUnsupported`, permanently | each owes its caller ONE body and a sheet claims no material to combine, while the mesh path needs an occupied-volume proof a sheet has none of (§10). The Split Body intent has its own entry point instead, `Split` (§1.1, `agent-docs/surface-intersection-design.md` §8) |
| `Fillet` / `Chamfer` | `ErrUnsupported` | `agent-docs/modify-design.md`'s reduction rewrites a prism's **section**; a sheet's free boundary is not a section, and blending to a free edge is its own design |
| `Shell` | `ErrUnsupported` | removes faces from a solid and offsets its material section; a prism sheet does carry a section, but it has no material or caps to remove. `Thicken` uses that section under §16's separate contract |
| `Thicken` | §16.1's seven admitted families build; the others are R24 | builds a new solid from a sheet's recorded generator and retires the sheet |
| `Offset` | §17's patch and profile-fed prism families build; the other families are R37 | builds a second sheet at a stated normal distance from the receiver's own faces, over the same recorded generator `Thicken` reads, and leaves the receiver live |
| `Transform` / `Copy` | admitted, unchanged | a rigid motion of a payload; nothing in it reads solidity |
| `Tessellate` / `STL` / `OBJ` | a `PatchProfile`, all-planar `PatchEdges`, prism, revolve, loft, all-planar stitched or §10.1–§10.2 revolve-backed stitched sheet tessellates and exports; other curved stitched sheets are R32 | each supported sheet path runs the manifold-with-boundary audit §10 describes |
| `ToFace` / `ToFaceAngular` naming a **planar** face of a live sheet | admitted | the stop reads the face's plane and nothing about material, so `stops.go`'s resolution is unchanged |
| `ToFace` naming a curved face of a sheet | as for a solid | this design changes no curved-stop reach |
| `EdgeAxis` naming a linear edge of a live sheet | admitted | the axis reads the edge's line; `agent-docs/api-design.md` §6.2's exactly-one and liveness rules apply unchanged |
| `ThroughAll` / `ThroughAllSide` resolving its stops over a document holding a sheet | the sheet is skipped, not refused | a sheet encloses no material to stop against, and refusing would stop any document holding one sheet from using `ThroughAll` at all |
| `Body.Faces` / `Edges` / `Vertices` / `Lumps` / `Shells` | admitted, unchanged | traversal and inspection, as on every body |
| every selector predicate | admitted, unchanged | a sheet's faces and edges answer `Planar()`, `Convex()`, `CreatedBy()` and the rest on the same terms |

A sheet is a first-class body everywhere it is admitted: it is registered in
the document, it appears in `Document.Bodies()`, `Verify` reports on it, and
it retires and copies on `agent-docs/api-design.md` §6's uniform terms.

A stitched body that closes to a `BodySolid` is not a sheet at all, so no row
above governs its mesh or its boolean reach: §10's own stitched-solid
paragraph and `agent-docs/tessellation-design.md` §2's `stitchPayload` row state
its mesh, and the boolean row's own reasoning above — no occupied-volume
proof, so no boolean admits it — is exactly what a stitched solid's mesh
restates unchanged.

## 12. Table A — the contract amendments this design forces

Each row changes a decision an existing design document states, and changing a
decision means changing the doc (`CLAUDE.md`). Each is an extension, and none
reverses a decision already taken.

**Table A — amendments**

| Document | What changes |
|---|---|
| `agent-docs/api-design.md` §6 | `Body` gains `Kind()`; `Volume`/`Centroid`'s `ErrNotSolid` gains the by-kind reading (§8); `Lump`'s gloss becomes "a connected piece of a body"; `FaceShell` gains `IsOpen`; `Edge` gains `IsFree` |
| `agent-docs/api-design.md` §6.1 | `Edge.Faces()`'s `len != 2` gloss gains the per-kind reading (§2.2) |
| `agent-docs/api-design.md` §8 | the v1 feature vocabulary gains `Patch`, `Stitch`, `Unstitch` and `SurfaceResult`; the signatures land beside the existing ones |
| `agent-docs/api-design.md` §8 | `Thicken`, `ThickenSide` and `Side` add §16's sheet-to-solid path under §6's consuming-body rule |
| `agent-docs/api-design.md` §8 | `Offset`, `OffsetSide` and `Side` add §17's sheet-to-sheet path under §6's NON-consuming rule, the one `Copy` already takes |
| `agent-docs/api-design.md` §9 | the predicate list gains `Free()`, and the rendering table gains its `free` token |
| `agent-docs/api-design.md` §13 | the v1 non-goal list keeps sheet-metal, and names §1.2's staged commands, §1.3's permanent refusals and §1.4's unstaged one, so the list stays the whole of what is out |
| `agent-docs/evaluator-design.md` §3 | the `Lump` row states "connected piece"; the topology-model rules gain the free-edge reading |
| `agent-docs/evaluator-design.md` §11 | the increment table gains Table D's rows |
| `agent-docs/verification-design.md` §1 | `Region`'s biconditional becomes validity **and** `Kind() == BodySolid` (§9.1) |
| `agent-docs/verification-design.md` §1.1 | `DiagUnsupportedPairSheet` is added, with its stable token, and its stated cause widens to the decision procedure's own undecided leg (§9.3); `DiagSheetSolidCrossing` is added, with its stable token; `DiagSurveyPrerequisite`'s stated cause widens to include a sheet; the `ScalarUnavailable` prose states that a sheet is a solid prerequisite failure by category |
| `agent-docs/verification-design.md` §5 | the flat-body paragraph is scoped to a body built as a **solid**, so its `Unsound` verdict does not read as covering a sheet |
| `agent-docs/verification-design.md` §6 | `aggregateStatus` gains the volume-less `Interfering` rung: a diagnostic whose own `Status` is `Interfering` (`DiagSheetSolidCrossing`) makes the report `Interfering` with no `Interference` row at all (§9.3) |
| `agent-docs/interference-design.md` §1 | the four-relation table is scoped to a pair of proven solids; a sheet operand takes §9.3's decision procedure instead |
| `agent-docs/interference-design.md` §2 | the report walk states §9.3's decision procedure for a pair holding a sheet, in place of the box rule alone |
| `agent-docs/clearance-design.md` §2 | states that `pairkernel.SheetSolid` reuses the carrier model and candidate enumeration, skipping the §6 coplanar certificate, which a sheet's missing material could never satisfy |
| `agent-docs/clearance-design.md` §3 | states that a sheet-against-solid pair settles a proven positive lower bound with ONE witness cast, never the two-directional nesting relation a solid pair needs, and why (§9.3) |
| `agent-docs/api-design.md` §6.2 | `Clearance`'s doc comment states the one consequence: for a sheet-solid pair the row states the distance to the solid's boundary without asserting which side the sheet is on; a solid-solid row's meaning is unchanged |
| `agent-docs/tessellation-design.md` §1 | the Geometry row and the mandatory closed-mesh audit become kind-conditional (§10) |
| `agent-docs/api-design.md` §7 | the internal seam records an open chain through `sketchrecord.RecordChain` beside `momentinput.RecordProfile`, under the foreign, stale, snapshot-match and `TExact` gates (§13.3) |
| `agent-docs/api-design.md` §8 | the v1 feature vocabulary gains `LoftChain`, and `Extrude`, `Sweep` and `Revolve` take a `Section`; the signatures land beside the existing surface block |
| `agent-docs/api-design.md` §12 | `ErrForeignProfile`, `ErrStaleProfile`, `ErrInvalidProfile` and `ErrUnrecordableProfile` each state that their cause is a profile OR an open chain (§7 there, §13.3 here) |
| `agent-docs/sketch-seam-design.md` §2 | the recording IR gains `ChainRecord` and `RecordChain`, over the same ten `CurveSegment` variants; §2.1's admission list gains the chain's own interior-junction reading (§13.3) |
| `agent-docs/api-design.md` §2.1 | the admitted-class sentence names the shared-generator predicate and both owning documents, in place of a single named class |
| `agent-docs/api-design.md` §8 | the v1 feature vocabulary gains `Trim`, `Extend` and `Split`, with `TrimSide`; the signatures land beside the existing surface block (`agent-docs/surface-intersection-design.md` §8) |
| `agent-docs/prism-boolean-design.md` §3.4 | states that the same three displacement causes REFUSE rather than reroute wherever no mesh path exists, which is every sheet-involving pair (`agent-docs/surface-intersection-design.md` §2.1 S7, §5) |
| `agent-docs/layout/` | a row for this document and one for `agent-docs/surface-intersection-design.md`, and one per `.go` file each increment adds; the chain increment adds no file, so `record.go`'s and `seam.go`'s own rows name the chain instead |
| `CLAUDE.md` | a "Read before you write" row pointing here for sheet-body, surface-feature, patch and stitch code, and one pointing at `agent-docs/surface-intersection-design.md` for trim, extend and split code |

## 13. The open sketch chain — a ribbon and an uncapped shell

**Fusion's commonest surface extrude starts from an open sketch curve, and this
section is where decad builds from one.** `sketch.Profile` is a closed planar
region, so `SurfaceResult` only ever builds a wall set around a region: a
rectangle gives a four-walled tube, and a single line gives nothing at all.
`sketch.Chain` is that region's open counterpart — an ordered run of boundary
edges whose two ends are free — and `Extrude` sweeps one into a ribbon
while `Revolve` spins one into a shell with no cap.

### 13.1 What `sketch` publishes, and what decad reads

`Sketch.Chains()` returns the sketch's open connected runs: every edge of the
same single arrangement that no region boundary used, so no edge is reported by
both `Profiles()` and `Chains()`. Three things a chain carries are what let the
existing seam govern it with no new rule.

- **The ordered walk.** `Chain.Edges` is `[]BoundaryEdge` — the same struct a
  profile's `Outer` and `Holes` hold, filled by the same `mapBoundaryEdge`
  conversion — so `Partial`, `Reversed`, `TStart`, `TEnd` and `TExact` mean on a
  chain edge exactly what `agent-docs/sketch-seam-design.md` §1 states they mean on a
  region boundary edge. `Chain.Entities` is the de-duplicated entity set in walk
  order, `Profile.Entities`'s counterpart.
- **Authentication and staleness.** `Chain.Sketch()` returns the source sketch,
  `Chain.Revision()` the `Sketch.Revision()` value the chain was built at, and
  `Chain.IsStale()` compares the two. One arrangement pass stamps every chain
  and every profile from one `Sketch.Revision()` read, so a chain's staleness
  answer is the answer a profile's is.
- **The arrangement's own self-intersection verdict.** `Chain.SelfIntersecting`
  marks a walk that crosses or touches itself; `Chain.Valid` is false for that,
  for an unresolvable degeneracy reaching the chain's own curves, and for a
  zero-length walk. Validity is scoped as `Profile.Valid` is: an attributable
  condition on curves this chain does not use leaves it valid, and an
  unattributable one invalidates every chain and every profile at once.

decad assembles no chain of its own: which entities form a run, and in what
order, is a 2D arrangement question `sketch` answers (`CLAUDE.md`). decad never
reads `Chain.Length` as a measurement. §13.3 states why and what decad does with it.

**`sketch` cuts the walk wherever it cannot continue unambiguously, so one
curve a caller drew is not always one chain.** The cut points are a vertex where
three or more edges meet and the crossing point of two curves, so three lines
meeting at a point publish three chains, and a curve another curve crosses
publishes its pieces separately. Two consequences a caller acts on, stated here
rather than left to be found later:

- **One ribbon per chain.** An L drawn as two lines meeting at a plain corner is
  one chain, and `Extrude` builds one two-face ribbon from it. A T is three
  chains, so the caller extrudes each and may `Stitch` the three ribbons
  afterwards. No option asks `Extrude` to span a cut vertex: spanning one
  means choosing which two of three edges continue the walk, which is the
  arrangement decision `sketch` declined to make and decad never re-derives.
- **A chain's index is not a handle.** The published order consults entity and
  point names, and `Sketch.Revision()` hashes none of them, so renaming an
  entity re-ranks `Chains()` while every held chain stays fresh. A caller picks
  a chain by what it holds, and §13.3's authentication gate matches by content
  against the whole fresh set rather than at one index.

### 13.2 The entry points

**`Extrude`, `Sweep` and `Revolve` take a profile or a chain through one
generic entry point each; `LoftChain` keeps its own entry point.**

```go
type Section interface{ *sketch.Profile | *sketch.Chain }

func Extrude[S Section](d *Document, s *sketch.Sketch, sec S, e Extent) *ExtrudeCommand
func Sweep[S Section](d *Document, s *sketch.Sketch, sec S, path *Path) *SweepCommand
func Revolve[S Section](d *Document, s *sketch.Sketch, sec S, axis Axis, a AngularExtent) *RevolveCommand
```

`Section` is declared once (`section.go`) as the sketch geometry a
section-fed operation consumes. A caller passes a `*sketch.Profile` or a
`*sketch.Chain` and the compiler infers `S`; no call site writes the type
argument. A `Section`-typed parameter rejects every other pointer type at
compile time, and a typed-nil section of either kind returns `ErrDegenerate`.

Every entry point takes the sketch beside the section, for the reason `Extrude`
does: a section's geometry is plane-local and the plane is the sketch's
(`agent-docs/api-design.md` §7). A chain `Extrude` resolves its extent through the
same vocabulary a profile `Extrude` uses, and each command's `Do` takes a
context.

**`Extrude` keeps two payloads behind its one signature.** It type-switches
on the section and calls the profile build (`extrudeProfile`) or the chain
build (`extrudeChain`). The profile build records a `prismPayload`, or a
`draftPayload` under a nonzero `Taper`, and the chain build records a
`chainPayload`, which a one-span chain `Sweep` also records. A chain
`Extrude`'s `chainPayload` also records the exact level each sweep end
denotes (`Z0Denoted`, `Z1Denoted`), as `prismPayload` does
(`agent-docs/prism-boolean-design.md` Part S §2.1); a sweep's one-span payload and a
trimmed ribbon record none. Each build keeps its own refusal order. A profile section runs the seam gates, the
recorded-area falsifier, the stored method faults, the taper checks, then the extent
gate. A chain section runs the seam gates of §13.3, the
method refusal below, then the extent gate. Both builds check `ctx` at entry,
between recording the section, resolving the extent and building the body, and
inside the evaluators, which include the draft build under a nonzero
`Taper` and the recorded-area falsifier; a nil `ctx` is `ErrDegenerate`
and a canceled one returns `ctx.Err()` before commit.

**`Sweep` keeps two payloads behind its one signature.** It type-switches on
the section and calls the profile build or the chain build. The profile build
records a `sweepPayload` and the chain build records a `chainSweepPayload`;
the two stay distinct so that a downstream consumer dispatches on the payload
type, and one whose proof has not landed for a chain refuses instead of
reading a profile proof as its own (`agent-docs/sweep-design.md` §10). Each build
keeps its own refusal order: a chain section runs the seam gates of §13.3 before
any path geometry (Table SC), a profile section runs the profile gates of
`agent-docs/sweep-design.md` Table S.

**`Revolve` keeps two payloads behind its one signature too.** It
type-switches on the section and calls the profile build (`revolveProfile`) or
the chain build (`revolveChain`). The profile build records a `revolvePayload`
and the chain build records a `chainRevolvePayload`, for the reason `Sweep`
keeps its two. Each build keeps its own refusal order. A profile section runs
the seam gates and the recorded-area falsifier, then the axis and extent gates.
A chain section runs the seam gates of §13.3, the method refusal below, then
the axis and extent gates. Both
builds check `ctx` at entry, between recording the section, resolving the axis
and extent and building the body, and inside the evaluators; a nil `ctx` is
`ErrDegenerate` and a canceled one returns `ctx.Err()` before commit.

**A chain result is always a sheet, so `SurfaceResult` returns
`ErrUnsupported` when the section is a chain.** An open walk encloses no
region, so there is no closing face to omit and no solid to ask for, and
accepting the method as a no-op would give it two meanings: omit the caps for a
profile, state nothing for a chain. `Twist` returns `ErrUnsupported`
on a chain `Sweep` too, because a nonzero twist is Table S row S11 for a
profile-fed sweep and the chain build stages no second spelling of it.
`MitredJoins` and `SectionScale`, which build solids from a profile,
return `ErrUnsupported` on a chain `Sweep` as well. `Taper` builds a draft
body from a profile and a chain `Extrude` has no draft build, so a chain
`Extrude` returns `ErrUnsupported` for `Taper` at any angle, zero included.
`RevolveCommand` has no method but `SurfaceResult` today; a chain
`Revolve` refuses it with `ErrUnsupported`. Every one of
these refusals runs after the chain's seam gates and before extent resolution
(`Extrude`), every path-geometry gate (`Sweep`) or axis gate (`Revolve`),
commits nothing, and leaves the document unchanged. A chain `Extrude` method
refusal therefore sits after `recordChain` and before
`normalizeExtent`. `agent-docs/sweep-design.md` §15.3 states the `Sweep` point.

**`ExtrudeCommand` serves both section kinds.** A chain section
accepts none of its methods, so each returns `ErrUnsupported` at run time and
Table R row R1 carries the `SurfaceResult` case. `LoftChainCommand` is the
only chain command type: `LoftChain` keeps its own entry point and has no
`SurfaceResult` method, so `SurfaceResult` does not compile
against `LoftChain`. The command has no method yet; it exists so a later
chain-only method has a type to land on, without redefining
the command.

### 13.3 `ChainRecord` — the record, and its gates

decad records a chain before building it, exactly as it records a profile:

```go
// ChainRecord is momentinput.Profile's open counterpart: one directed OPEN walk,
// structural and plane-local, over the same sealed CurveSegment variants. The
// first segment's walk start and the last segment's walk end are FREE — they
// meet nothing, and nothing closes onto them.
type ChainRecord struct {
    Segments []CurveSegment
}

// RecordChain is momentinput.RecordProfile's sibling: it admits, authenticates
// and records an open chain under the identical gates, returning structural values.
// In package sketchrecord:
func RecordChain(s *sketch.Sketch, ch *sketch.Chain) (sectionrecord.ChainRecord, sectionrecord.PlaneRecord, error)
```

**What it shares with `momentinput.Profile` is everything the seam already owns.** The
ten sealed `CurveSegment` variants record a chain edge exactly as they record a
region boundary edge — the entity's own defining fields verbatim, plus `sketch`'s
normalized range, with `Reversed` baked in as the order of that range
(`agent-docs/sketch-seam-design.md` §2). The `PlaneRecord` beside it is the same value,
read through `s.Plane().Frame()`. The chain and profile admission gates live in
`internal/sketchrecord`. `internal/sectionrecord/record.go` defines `ChainRecord`,
`internal/sketchrecord/assembly.go` records chains, and
`internal/momentinput/from_sketch.go` records profiles. The private wrappers in
`seam.go` call those recorders.

**What it cannot share is `LoopRecord`.** A `LoopRecord` states that its last
segment's walk closes onto its first, and every consumer downstream reads one as
the boundary of a closed region — `internal/momentregion`'s region integrals,
`internal/triangulation/triangulate.go`'s cap tiling and the segment walks
(`internal/boundarywalk/segment_walk.go`). A chain states
the opposite at its two ends, so recording one as a `LoopRecord` carrying a flag
would hand each of those consumers a closure that is not there. Two further
things fall away with the loop: a `ChainRecord` holds no `Holes`, since an open
walk has no interior to put one in, and no walk-level winding, since "outer
counter-clockwise, holes clockwise" names a side an open walk does not have. A
closed-kind segment's own `CCW` survives, because it still records the walk
sense — but it survives only on a FRAGMENT, since a whole `*Circle`, `*Ellipse`
or `*ClosedSpline` edge is a closed run `sketch` publishes as a `Profile` or
publishes nowhere, and so never reaches a chain. Nor does a `ChainRecord` feed
any region reading: `internal/momentregion` integrates `Area`, `Centroid` and
`SecondMoments` over a region, and a chain bounds none. Its only 2D reading is
per-segment arc length, through `internal/boundarywalk/segment_walk.go` and, for a
free-form segment, `internal/freeform/spline_length.go`'s proven bracket.

**The gates are the existing ones, in the existing order, and every sentinel is
reused unchanged.**

| Condition | Handling | Sentinel |
|---|---|---|
| `ch.Sketch() != s`, or a `ch.Edges[i].Entity` that is nil or absent from `s.Entities()` | refused before anything is read off the chain, so no foreign plane-local coordinate is ever lifted through `s`'s frame | `ErrForeignProfile` |
| `ch.IsStale()` | refused: the walk describes the sketch's earlier geometry, and sweeping it builds the wrong shape silently | `ErrStaleProfile` |
| the snapshot matches no member of a fresh `s.Chains()` result | refused: every exported field — `Entities`, `Edges`, `Length`, `Valid`, `SelfIntersecting` — must match one fresh chain exactly, and the fresh match is what records | `ErrInvalidProfile` |
| `ch.Valid == false` | refused: `sketch`'s own verdict, never one decad recomputes | `ErrInvalidProfile` |
| `ch.SelfIntersecting == true` | refused on the same row; `Valid` is already false for it, so this is a reject-only redundancy rather than a second gate | `ErrInvalidProfile` |
| a `Partial` edge whose `TExact` is false | refused: an uncertified range is never recorded as an exact trim, never widened to the whole entity, and never repaired | `ErrUnrecordableProfile` |
| a certified range the reject-only falsifier disproves | refused, and the discrepancy reported upstream as a `sketch` bug | `ErrUnrecordableProfile` |
| an INTERIOR junction whose two coordinates contradict | refused by the same source-aware rule: bit-equal for two same-source coordinates, the range falsifier's relative threshold for a record endpoint against a certified cut node | `ErrUnrecordableProfile` |

Three readings of that table carry this increment's soundness argument, and each
follows from a rule already stated rather than adding one.

**The match is by content over the whole fresh set, never at one index.**
§13.1's renaming case is why: a held chain can be fresh and correct while
sitting at a different index, so an index comparison would reject a chain
nothing is wrong with. Matching every exported field against some fresh member
is what `agent-docs/api-design.md` §7 already prescribes for a profile, which is
freshly allocated on every call for the same reason.

**Only the walk's INTERIOR junctions are checked.** A `LoopRecord`'s closure
check runs at every junction including the one that closes the loop; a chain has
no such junction, and asserting one would reject every chain there is. The two
free ends state no junction to check, exactly as a whole closed curve states
none (`agent-docs/sketch-seam-design.md` §1).

**`Chain.Length` is compared and never consumed.** It is a bare `float64`,
published whatever `TExact` reports, and exact only for a `*Line`, `*Arc` or
`*Circle` fragment — for every other entity it is a sampling-convergent
UNDERESTIMATE, the chord sum of the entity's own curve over the reported range,
with no bound stated for the gap. A measurement decad published from it would be
confidently short by an unstated amount, which is the failure this engine exists
to prevent, and `agent-docs/api-design.md` §5.1's rule that a scalar quantity is a
`units.Value` refuses the bare float besides. So the field enters the snapshot
comparison as an integrity check — equality against the fresh chain's own value,
the use `Profile.Area` already gets at the same seam — and nothing else reads
it. Every length decad publishes about a ribbon is computed from the recorded
segments, by the engines that already prove their own bounds.

A chain `Revolve` passes the recorded walk through
`revolveplan.ResolveAxisSide`. `axisFrame.walk`
snaps an endpoint within `snapTol` to exactly zero and charges the discarded
radial distance to `startVBound` or `endVBound`. The pole test reads that snapped
zero exactly; it does not admit a near-zero radius through a new tolerance.

**Exactly one free end may be a pole.** Its incident walk must leave the axis;
the other free end must be off-axis. The off-axis walk sweeps a wall ending at
one point rather than a latitude circle, so a full revolution has one free rim
and a partial sweep has two free meridian copies meeting at the pole plus the
other end's sweep arc. This admits a dome or hemisphere shell capped at its
pole. Both free ends on the axis remain R22: the resulting closed sheet has no
free rim and needs a separate no-boundary topology audit. An on-axis free end
whose incident walk lies along the axis also remains R22: that walk emits no
wall, so its free endpoint cannot be the proposed wall's pole.

The chain build reads its two free ends without wraparound. A free pole has one
incident off-axis walk end and needs no partner `LineSeg`; an interior on-axis
junction still needs the one off-axis/one on-axis-line pair of
`agent-docs/evaluator-design.md` §6. The closed-profile revolve keeps its existing
axis-incidence audit and build unchanged. Reusing its wraparound rule at a
chain free end would reject the pole for a missing partner.

### 13.4 Table G — what a chain-fed feature builds

A chain-fed feature mints no face to close anything: the record states no loop,
so there is no cap, no seam face and nothing for a later option to omit. Table G
is therefore three columns rather than Table W's four.

**Table G — a chain-fed feature's faces, orientation and free edges**

| Feature | Sheet faces | Positive side | Free edges |
|---|---|---|---|
| `Extrude` over a chain | one wall per recorded segment, by `agent-docs/evaluator-design.md` §5's own per-kind table: a `LineSeg` a `Plane`, a `CircleSeg`/`ArcSeg` fragment a `Cylinder` patch, a free-form segment a `NURBSSurface` | `T × N` at each wall point, `T` the walk tangent and `N` the plane normal — the walk's right-hand side, the identical construction a profile-fed wall's outward normal already takes | both rims of the walk, plus the one sweep edge at each of its two free ends |
| `Revolve` over a chain, partial sweep | one swept wall per off-axis recorded segment | the same sense, transported through the sweep by `internal/revolveplan/build.go` unchanged | the walk's own copy at each of `phi0` and `phi1`, plus the arc each off-axis free end sweeps; a free pole mints no arc |
| `Revolve` over a chain, full revolution | one swept wall per off-axis recorded segment, the walls closing angularly | the same | the circle each off-axis free end sweeps; a free pole mints no circle |

Three readings of Table G are worth stating outright.

**Face count is segment count.** A single-line chain extruded is ONE face, the
ribbon this section opened on. `Extrude`'s own rim coalescing
(`coalesceWalksContext`) still merges adjacent collinear segments into one rim
edge, exactly as it does for a profile, so a line drawn as two collinear halves
gives one wall and one rim edge per end.

**A full revolution of an admitted open chain is an OPEN sheet.** Two off-axis
free ends sweep two free circles; one free pole and one off-axis end leave one
free circle. No face fills either circle. `PatchEdges` can fill one on §5.2's
terms. A pole is a shared `Vertex` at the meeting point of the two meridian
copies in a partial sweep. In a full revolution the pole is the face's singular
point, represented without a zero-length edge or a separately reachable
`Vertex`, exactly as `fullRevLoops` represents a closed-profile revolve's pole.
Creating a zero-length topological edge would give `Edges(Free())` a rim that
has no geometric extent. Both-ends-on-axis remains R22 rather than being
called a closed sheet by an empty free-edge set.

**The positive side derives nothing new.** `T × N` is the vector a profile-fed
wall already publishes as its outward normal — for a plane whose normal is `+Z`
and a walk running `+X` it is `−Y`, the side away from the material a closed
walk would carry on its left — so a chain-fed wall and a profile-fed wall over
the same recorded segment publish the same normal, face for face. The rejected
alternative is a caller-stated side option, which would add an input the profile
path does not have and give one built surface two admissible orientations.

**What the body publishes**, and where each answer's exactness comes from:

| Reading | A chain-fed body |
|---|---|
| `Kind()` | `BodySheet`, always and by construction — a decided enum carrying no bound (§2.1) |
| `IsSolid()` | `false`, always: Table K's fourth row is structural |
| `Volume()`, `Centroid()` | `ErrNotSolid`, by KIND rather than by soundness (§8) |
| faces | one per recorded segment, Table G |
| `Edges(Free())` | Table G's own count: a full-turn chain with one pole has one free rim; a partial turn with one pole and one segment has two free meridian edges plus one off-axis sweep arc |
| `Area` | the sum of each wall's own area through `boundedAdd`: `segment length · h` for an extrude, `boundedMul(walkAxisMoment, sweep)` for a revolve. A pole adds zero area. `walkAxisMoment` charges the snapped radial endpoint's bound and the segment-length bound, and that length bound itself carries what the snap discarded: moving an endpoint onto the axis moves the wall's two ends APART as well as inward, by at most the sum of the two discarded radial magnitudes, and the recorded length is the unsnapped one (`axisFrame.walk`). Charging only the radial endpoint would leave a nearly RADIAL wall short — a disk spends the whole discarded radius on its length where a steep cone spends a fraction of it. The sweep carries its angle-denotation bound; `boundedMul` charges the product and `boundedAdd` charges the wall sum. A circular wall also carries its proven integral enclosure, and a free-form wall carries `internal/freeform/spline_length.go`'s proven bracket |
| `Bounds` | the recorded walk's per-segment analytic extremes swept over the signed interval, from `internal/prismrecord/extent.go` and `internal/revolveplan/extent.go` verbatim, charging the frame and placement rounding those readings already charge |

No bound in that table is new, because no geometry is: every wall is built by
the identical per-segment construction — `prismrecord.BuildLoopSidesAs` for a prism,
`internal/revolveplan/build.go`'s wall walk for a revolve — so its surface, its area and its
bound are the ones that construction already proves. The tolerance gate's
reference diameter comes from the same extent readings a profile-fed payload
supplies it from, so §8's "no sheet payload withholds the gate" holds here
unchanged.

**§9.1's fourth validity leg is earned by construction, on the profile argument
with one word changed.** A chain-fed prism earns it because `sketch` already
proved the recorded walk a simple planar curve — `Valid` true means the walk
neither crosses nor touches itself, and a walk whose two ends met would be a
closed run `sketch` publishes as a `Profile` instead — `prismrecord.Build`
already refuses a non-positive sweep height, and a simple planar curve crossed
with a positive interval cannot self-intersect. A chain-fed revolve earns it on
the full-turn argument §9.1 already carries: away from a free pole, two distinct
generating points map to one 3D point only by sharing both
radius and axial position, which inside one closed half-plane makes them the
same 2D point. At a free pole every angular fibre collapses to that one point;
the simple walk has no second incidence there. A partial-turn chain revolve
earns no such proof and reads `ValidityUndecided`, exactly as a partial-turn
profile revolve does (§9.2).

**Everything else a sheet already does, a ribbon does unchanged.** Table X
governs it row for row: a boolean, `Fillet`, `Chamfer` and `Shell` refuse it,
`Transform`/`Copy` admit it, a planar wall answers `ToFace`, and
every selector predicate reads its faces and edges. A chain-fed prism ribbon
built from `LineSeg` segments alone tessellates and exports through §10's
manifold-with-boundary audit. Planar walls retain their exact quads; circular and free-form
walls use certified stations with their boundary and displacement bounds. A
chain revolve with straight meridians uses certified endpoint and junction rings, including an
exactly proven pole at a free end. A chain of circular and straight meridians also uses certified
stations when the source clears its axis. One circular meridian with proven non-negative radius may also end at an exact free pole. Free-form meridians, axis-line walks, and uncertain snapped poles remain unsupported. Trimmed straight and circular chain revolutions can carry cut displacement and multiple separate chains
through the same mesh and STEP path. A `LoftChain` ribbon restates its audited
triangular faces and shared vertices for tessellation and STEP export. A one-line chain `Sweep` over a
single arc instead uses §15.9's limited open-wall mesh. A ribbon is an
ordinary `Stitch` operand: a
straight walk's free edges are all `Line3`, so Table J's J5 answers vacuously
for them and two ribbons meeting at a proven-coincident end weld. `PatchEdges`
reads a ribbon's free edges as one closed chain and admits or refuses it on
§5.2's four gates with no new rule — planar for a straight walk, `ErrUnsupported`
(R6) for an L.

### 13.5 What refuses a chain

- **`PatchProfile` has no chain-fed form, permanently.** A planar fill needs a
  region to fill and an open walk encloses none; a walk whose ends met would be
  a `Profile`, so no chain a patch could take exists. The refusal is the type —
  `PatchProfile` takes a `*sketch.Profile` — and the caller's move is to close
  the curve in the sketch. This is §1.3's shape of permanent refusal: no later
  proof changes it.
- **A chain `Sweep` and `LoftChain` each build part of their reach and refuse the
  rest with `ErrUnsupported`**, on §14's own staging rule — the signature lands
  so a caller's intent has somewhere to go and a refusal to read, and each
  remaining build lands with its own increment. A chain `Sweep` sweeps one straight
  path span, one arc, or a §15.8 composite, refusing other composite paths at
  R34; `LoftChain`
  rules a `LineSeg`-only correspondence, refusing a curved one at R36 and a
  non-parallel plane pair at R35. Each
  pairing rule is stated in the document that owns the operation, never here:
  `agent-docs/sweep-design.md` §15.1 for the composite join, and
  `agent-docs/loft-design.md` §16.1 for Table P over two open walks, with its §16.2
  carrying the positive side a closed shell supplied and two open walks do not.
  `LoftChainCommand` has no `SurfaceResult` method for §13.2's reason, so
  the call does not compile.
- **`Stitch` and `Unstitch` never see a chain.** Both take bodies, so there is
  nothing to refuse: a ribbon reaches them as the sheet it is, on §6's terms.
- **`SurfaceResult` never builds a chain-fed sheet differently.** On
  `LoftChain` it is a compile error, because `LoftChainCommand` has no such method (§13.2). On a chain
  `Extrude`, `Sweep` or `Revolve` it returns `ErrUnsupported` at run time (R1).

## 14. Table D — delivery

Each increment is a set of changes behind this contract. Staging surfaces exactly
as `agent-docs/evaluator-design.md` §11 states it: an intent the evaluator cannot
BUILD is `ErrUnsupported` at the call, and a `Verify` question it cannot
ANSWER is accepted and reads `Suspect`.

**Table D — increments**

| # | Lands |
|---|---|
| 1 | `BodyKind` and `Kind()`, `FaceShell.IsOpen`, `Edge.IsFree`, `Free()`; `SurfaceResult` on `Extrude` and `Revolve`; `PatchProfile`; the sheet validity audit; `DiagUnsupportedPairSheet` and §9.3's box rule; every Table A amendment; prism sheet tessellation and export with the manifold-with-boundary audit. A profile-fed revolve sheet's mesh is increment 4 (§10) |
| 2 | `Stitch` over exact all-planar boundaries (Table J with J5, Table C's first two rows), including its own directed-edge parity leg, derived orientation, and the recorded-weld replay a placement reuses; `PatchEdges`; the sheet-against-solid containment cast and clearance gap of §9.3, narrowing when `DiagUnsupportedPairSheet` fires. `Unstitch` is a separate follow-up: it needs no new proof this increment does not already carry, but it is its own PR |
| 3 | `SurfaceResult` on `Sweep` and `Loft`; the shared-denotation certificate — two distinct proofs sharing one name, never one lifted "together": a LEVEL token proving N chain vertices coplanar by shared construction, which lifts §5.2 gate 3's bounded-chain half of R6 for a straight prism's own rim; a separate CURVE token proving two edges (or two vertices) denote one curve or point, which lifts Table J's J5 for a straight prism's own rim and a revolve's own internal junction, and does not follow from the level token proving anything — coplanarity and coincidence are different proofs over different code paths; the per-surface flux integral that lifts Table C's curved-closure refusal (R8); the undercut survey over a surface-extruded prism sheet's positive side — the only sheet family this increment opens it on; a loft, stitch or one-span-sweep sheet moves from `DiagSurveyPrerequisite` to `DiagUnsupportedSurveyPayload` for it instead, and stays there until its own proof lands |
| 4 | The revolve sheet mesh (§10): the meridian and angular chordings a surface result keeps, the caps it omits — and, where the profile meets the axis, the on-axis edge between two poles that only the caps carried (Table W) — the cap terms its area slack drops, and the manifold-with-boundary audit in the closed-mesh audit's place. It also settles which audit a CLOSED sheet runs |
| 5 | An all-planar stitched body's own mesh, CLOSED or OPEN: `stitchPayload` records the final wound triangle set `Stitch`'s own build assembled and audited (§6.4), attributed by the live rebuilt face per triangle rather than by role (two welded operands can carry the same role string), and `internal/stitchtess/stitch.go` restates it with no chording. A CLOSED body runs the closed-mesh audit plus its own vertex-link safety net over that restated set; an OPEN body — a sheet — runs `agent-docs/tessellation-design.md` §1.2's manifold-with-boundary audit instead, its free-boundary attribution agreeing with the body's own recorded free `Edge`s by the identical live face pointer on both sides, never a role lookup. Curved or mixed stitched bodies reuse a complete source sheet's mesh when no weld is made, including after placement. Revolve sibling welds also reuse their source mesh (§10.2); other curved welds remain unsupported. The mesh publishes a zero occupied-volume proof (`symDiffOK == true`) for a CLOSED body whose every vertex carries a proven bound of exactly zero, admitting it to a boolean like any other zero-bound operand; every other stitched body keeps `symDiffOK` false, so no boolean admits it — an open one refusing on Table X's own sheet-boolean rule, a bounded or placed closed one on the `booloperand.RequireVolumeProof` arm. `newBodyGeomBudget` (`agent-docs/clearance-design.md` §2) gives every stitched body with a recorded triangle set a carrier model, charging a bounded or placed body its largest vertex bound (`stitchbounds.MaxBound`), which is what lets a stitched solid reach a proven pair relation at all |
| 6 | The open sketch chain (§13): `ChainRecord` and `RecordChain` beside `ProfileRecord` and `RecordProfile`, under the same gates and the same four sentinels; `Extrude` and `Revolve` over a chain, building Table G's wall set with no cap and no closing face; the fourth validity leg for a chain-fed prism and for a full-turn chain revolve clear of the axis; prism ribbon tessellation and export on the identical manifold-with-boundary audit; Table A's four new amendment rows; §15's T130–T141. `LoftChain` and a chain `Sweep` land as signatures refusing with `ErrUnsupported`, and rows 12 and 14 build their first admitted cases; a chain free end ON the revolve axis stays R22 until row 10; the chain-fed revolve mesh remains separate |
| 7 | Patch and profile prism `Thicken`, all sides, interval and crossing audits (T150–T157). Revolve and chain land in rows 16–18, one-span sweep in row 20, chain composite in row 21, composite profile sweep in row 20; other families stay R24 |
| 8 | `Trim`, `Extend` and `Split` over a pair whose two sweeps share one generator, in the five PRs `agent-docs/surface-intersection-design.md` §11 states: its §2 entry gate, `prismcells.BuildScene`'s `ChainRecord` arm, `prismcells.Classify`'s side reading consumed unchanged, the open-walk chaining of its §3.3, `chainPayload`'s and `chainRevolvePayload`'s walk set and section displacement, the one displacement term its §7 derives from `internal/proofbound/bounds.go`'s existing `cutParamUlps`/`cutDisplacementAllow`, and §7.1's fold of that term into the revolve's own axis-coordinate walk. Table A's five new rows; Table R's R29–R31; §15's T170–T186. A pair sharing no generator, a chain ribbon as `Trim`'s receiver, and a second trim of an already-trimmed body each refuse with `ErrUnsupported`, and that document's §4 and §5 own why |
| 9 | §10.1's curved or mixed stitched mesh from one complete revolve sheet, closed or open. Other source constructions and new curved welds remain R32 until they can prove identical seam samples. |
| 10 | One free pole on a chain `Revolve` (§13.3): Table G's pole topology, the wall `Area` and `Bounds` charges, one free rim after a full revolution, and T139 plus T142–T146. Both free ends on the axis stay R22; interior axis pinches are R33. The chain-fed revolve mesh remains a separate increment because its open-walk pole fan and boundary audit need their own proof |
| 11 | §10.2's open stitched mesh from all single-face sheets unstitched from one revolve sheet. Pointer-proven re-welds reuse the source mesh's identical curved seam samples; other curved welds remain R32. |
| 12 | `Sweep` over a chain along a ONE-SPAN straight path (`agent-docs/sweep-design.md` §15, PR C1): `SweepCommand` with the chain refusals of §13.2, Table SC's gate set, the chain prism reduction over the path's own height and composed length bound, and §15's T190–T195. An arc span and every composite path stay R34 |
| 13 | A chain `Sweep`'s composite (`agent-docs/sweep-design.md` §15.8): one real chain span per path span, indexed wall-rim sew per recorded segment, separation and boundary audits, and a certified sheet mesh for the radial line/half-circle class. Other composites stay R34 |
| 14 | `LoftChain` over a `LineSeg`-only correspondence (`agent-docs/loft-design.md` §16, PR L1): the `LoftChainCommand` type with no methods, Table SL's gate set, §16.2's exactly-parallel plane gate and per-wall positive side, the open-walk cell walk with its two free end rungs, and §15's T196–T199 and T208. A curved correspondence stays R36 and a non-parallel plane pair stays R35 |
| 15 | `Offset` for §17's patch and profile-fed prism families, both sides: the patch arm's translation over the existing placement rebuild; the prism arm's `offset2d.OffsetProfile` section reused from §16.2 with its exact-generation gate, its offset audit and its whole-interval certification, and WITHOUT the source-and-offset nesting audit an annulus needs; Table R's R37–R41; Table X's own row; and §15's T200–T207. Other sheet families stay R37 |
| 16 | `Thicken` on a profile-fed revolve sheet (§16.5): the exact axis class, the meridian annulus over §16.2's own offsets, the radial gate over the interval scan's own boxes, the re-resolved axis frame, and §15's T158–T161 |
| 17 | `Thicken` on a chain ribbon (§16.6): the closed-form assembled section, its exact-generation gate and endpoint crossing audit, all three sides, and §15's T162–T164 |
| 18 | `Thicken` on a chain revolve shell (§16.7): §16.6's assembled section under §16.5's sweep and radial gate, and §15's T165–T169. A free end on the axis stays R43 |
| 19 | The chain-fed prism ribbon's `Tessellate`/`STL`/`OBJ` mesh reads planar quads and chords curved or free-form walks with certified bounds (`internal/chainrecord/tessellate.go`). An off-axis straight chain revolve uses the endpoint-ring mesh; its other cases remain staged in row 10. |
| 20 | `Thicken` on one-span straight and arc sweep sheets (§16.8): reuse the prism or revolve offset proof, then publish the new solid as `sweepPayload` with its path and roles. Composite profile sweep sheets re-sweep one generated annulus (§16.8). T213 checks both reductions and replay |
| 21 | Composite chain `Sweep` `Thicken` (§16.8): exact ribbon section and a radial interval per arc span; the solid composite sweep sews caps and proves measurements and mesh (T195c, T195f). Other chain sweeps stay R24 except row 22's one-arc class |
| 22 | One-arc chain `Sweep` `Thicken` (§16.8): §16.7 closes the source walk under its exact-axis gate, and the result uses the solid one-arc Sweep proof and path roles (T214) |

**Increment 7 depends on increment 1's patch and prism sheets and analytic
prism builder, plus `agent-docs/modify-design.md` §5/§8's section offset and audit.**
It depends on none of increments 2–6.

**Increment 15 has increment 7's dependency set exactly, and neither increment
depends on the other**: 7 builds a solid from the offset section and 15 a
sheet, over the same `offset2d.OffsetProfile` construction and the same two gates. Either
may land first.

**Increments 16, 17 and 18 each depend on increment 7 alone**, for the section
offset, the exact-generation gate and the interval scan every one of them
consumes unchanged. Increment 16 also depends on increment 1's revolve sheet and
17 and 18 on increment 6's chain-fed sheets, each for the receiver it thickens
and for nothing else. Increment 18 depends on 16 and 17 together, since it is
their two halves composed; 16 and 17 are independent of each other and either
order is admissible.

**Increment 8 depends on increments 1 and 6**, and on no other: increment 1 for
`BodyKind`, `Edge.IsFree` and §9.1's sheet validity audit, and increment 6 for
`ChainRecord` and the ribbon wall build every trimmed result is assembled by.
None of 2, 3, 4 or 5 is a prerequisite of it, and none of them depends on it.
Trimmed revolve sheets mesh when their resulting chains meet §13.4's mesh gates.

**Increment 6 depends on increment 1 alone**, for `BodyKind` and `Kind()`,
`Edge.IsFree` and `Free()`, §8's sheet measurement rows, §9.1's sheet validity
audit and the prism sheet mesh — every one of which it consumes unchanged, and
none of which it amends. It depends on none of 2, 3, 4 or 5, and none of them
depends on it: a ribbon reaches `Stitch` and `PatchEdges` as an ordinary sheet
operand once increment 2 lands, which is increment 2's own reach rather than a
prerequisite of this one. Any order among 2 through 6 that keeps 1 first
is admissible; 7 comes after 6.

**Increment 4 depends on neither 2 nor 3, and they do not depend on it.**
Increment 5 depends on increment 2 for the triangle set and topology its own
mesh restates, and on increment 3 for identifying — never yet covering — the
curved and flux-integrated stitched solids its own mesh does not reach; any
order among 3, 4 and 5 is admissible.

**A closed sheet is increment 4's own question, and no earlier increment meets
one.** `Extrude` never closes its wall set, so every prism sheet has free
edges, while a full revolution's does close (§4.1, Table W) and carries none.
The two mesh audits agree there — with no free edge, every directed edge has
its reverse, which is exactly what the closed-mesh audit counts — so
`agent-docs/tessellation-design.md` §1.2's manifold-with-boundary audit is the one a
closed sheet runs, and it passes for
the same reason the closed-mesh audit would. Increment 4 states that in
`agent-docs/tessellation-design.md` §1.2 rather than leaving it to coincidence.
An admitted full-turn chain `Revolve` remains an open sheet: its off-axis free
ends sweep one or two circles that nothing fills (§13.4).

§16.8 stages the remaining `Thicken` receiver families at R24 and states what
each is missing; §17.1 refuses every family but its own two at R37, which is a
wider set than §16.1's since an offset publishes a surface where a thicken
publishes a solid. Trim and Extend are increment 8's, over the shared-generator
class alone, and a sheet operand in `Union`/`Cut`/`Intersect` refuses
permanently (Table X) with `Split` carrying that intent instead. Ruled
and Boundary Fill take no increment at all — §1.3 refuses them permanently —
and Reverse Normal takes none either, on §1.4's own reading. Every unlanded
build refuses at the call with `ErrUnsupported`.

## 15. Test obligations

`CLAUDE.md` requires every capability to ship with a test asserting on
computed geometry, never merely that it ran. Each row below names a concrete
assertion, and each bound assertion must first be **shown to fail** — the
proof leg deleted, the test watched to go red — before it is trusted.

An `Unstitch` piece with straight planar edges triangulates its own face. Other pieces can reuse
facets attributed to their original face when the original body can be tessellated, including after
placement. The extracted facets retain their source bound and are checked against the new free
boundary. Nested source replays are cycle-checked and bounded to 64 levels.

The row-9 curved-mesh obligations are:

- T83: Stitch T31's annular full-turn revolve sheet. Tessellate at two
  tolerances; assert every source face is live, all directed edges pair,
  the fine mesh's signed tetrahedron sum is closer to 2000π mm³ than the
  coarse mesh's, and each mesh copies its source sheet's vertices exactly.
- T84: Repeat with T46's two cones, T50's complete sphere and T53's
  cylinder/torus pair. Assert each mesh's surface-kind counts, positive
  facet areas and signed tetrahedron sum against the same-tolerance direct
  revolve mesh, whose independent solid proof encloses analytic volume.
- T85: Stitch one partial-revolution sheet whose two curved faces share an
  internal latitude and whose curved free rims each chord into several
  segments. Assert the mesh's per-face free-boundary chain counts equal
  `Body.Edges()`'s, and every shared seam segment has one reverse.
- T86: T83 at `VerifyNone`, `VerifyBoundary` and `VerifyAll` reports
  `BoundaryVerified()` false, true and true; all three report
  `VolumeVerified()` false. `STL` and `OBJ` export the same geometry at
  the same tolerance.
- T87: A complete cylindrical prism sheet and a placed copy of T83 reuse their
  source meshes. T34's patched prism tube and a hand-built `NURBSSurface` stitch
  still refuse without a reusable source mesh; curved welds without shared
  stations also refuse R32.
- T88: Remove the inherited source-face bound from the T83 mesh, run the
  test, record the failure, and restore it. The asserted relation is that
  every stitched face bound covers its source mesh face bound; a missing
  charge publishes zero where the source bound is positive.
- T89: Remove the source-to-live face remap from T85, run the free-boundary
  attribution test, record its failure, and restore it. This isolates the
  face-identity proof from the chording proof.
- T101: Unstitch T85's partial cylinder/torus sheet into its two faces,
  stitch both pieces, then tessellate. Assert the original and re-stitched
  meshes have identical vertex coordinates and signed facet area, the
  curved shared `Edge` is no longer free, curved free arcs still chord into
  multiple segments, and the mesh/body free-chain counts agree per face.
- T102: Place one T101 piece before stitching. The result may be an open
  sheet, but its mesh is R32 because the original shared stations no longer
  describe the placed copy. A second fixture whose two copied edges map
  to different original `*Edge`s refuses through the ancestry gate.

| # | Fixture | Asserted |
|---|---|---|
| T1 | a 100×60 mm rectangle, surface-extruded 10 mm `Along` | `Kind() == BodySheet`; `IsSolid() == false`; `Volume()` is `ErrNotSolid`; `Area` is exactly 3200 mm² and `Exact`; 4 faces; `Edges(Free()).Exactly(8)` resolves; `Bounds` equals the solid extrude's box, value and bound |
| T2 | the same profile, `PatchProfile` | one face; `Area` exactly 6000 mm² and `Exact`; `Edges(Free()).Exactly(4)` resolves; the positive side is the sketch plane normal |
| T3 | T1's walls plus a patch at each end, stitched | `Kind() == BodySolid`; `IsSolid()`; `Volume` exactly 60000 mm³ with a zero bound; `Area` exactly 15200 mm²; `Edges(Free())` matches nothing; `Verify` reads `Sound` |
| T4 | T3's operands with one patch displaced 1e-9 mm | the stitch returns a **sheet**, not an error; `Edges(Free()).Exactly(8)` resolves — the displaced patch's four edges and the four wall rims they failed to meet — while the other patch's four welded |
| T5 | T3's solid, unstitched then re-stitched | 6 sheets out; the re-stitched body's `Volume` equals T3's to the bit |
| T6 | a half-disc revolved a full turn about its diameter, as a surface | a closed sheet: `Kind() == BodySheet`, `Edges(Free())` matches nothing, `Volume()` is `ErrNotSolid`; stitching it alone closes to a solid from T50 onward |
| T7 | a surface-extruded profile and a solid whose boxes meet, with an admitted transversal crossing between them | `Verify` reads `Interfering` with exactly one `DiagSheetSolidCrossing` naming the pair, and no `Interference` or `Clearance` row; `Passed()` is false |
| T8 | the same pair moved until the boxes separate | `Verify` reads `Sound`, with no diagnostic; under `WithClearances()`, a `Clearance` row carries the measured gap, `Exact` |
| T7a | a sheet frame around a smaller solid, boxes meeting but the frame's material never touching it | `Verify` reads `Sound`; under `WithClearances()` a `Clearance` row carries the closed-form gap, `Exact`, and no diagnostic |
| T7b | a sheet nested wholly inside a solid, boxes meeting | `Verify` reads `Sound`; under `WithClearances()` the SAME shape of `Clearance` row as T7a, `Exact`, and no diagnostic |
| T7c | a sheet whose one free-form wall the clearance kernel cannot model, against a solid whose boxes meet | `Verify` keeps `DiagUnsupportedPairSheet`, `Suspect`, message naming the kernel's failure to settle the pair rather than an unsupported sheet operand |
| T7d | two sheets whose boxes meet, in a fixture that would cross if either were a solid | `Verify` keeps `DiagUnsupportedPairSheet`, `Suspect`: neither operand offers a closed boundary to cast against |
| T7e | T7's fixture with the two bodies created in the opposite order | the `DiagSheetSolidCrossing` diagnostic's `Pair.A`/`Pair.B` follow `Document.Bodies()` order, not "sheet first" |
| T9 | a sheet handed to `Union`, `Fillet`, `Chamfer` and `Shell` | each is `ErrUnsupported`; the receiver and every operand stay live, and `Document.Bodies()` is unchanged |
| T10 | a sheet tessellated | `PatchProfile`, all-planar `PatchEdges`, prism, revolve and loft sheets tessellate and export through the manifold-with-boundary audit (§10; `apitest/tessellate_patch_test.go`, `apitest/patch_body_tessellate_test.go`, `apitest/tessellate_sheet_test.go`, `apitest/tessellate_revolve_sheet_test.go`, `apitest/surface_loft_test.go`); a loft sheet omits both recorded cap ranges and carries no occupied-volume proof |
| T11 | a three-face assembly welded into a Möbius orientation | `Stitch` is `ErrDegenerate` (R7), and the document is unchanged |
| T12 | `PatchEdges` on a non-planar four-edge chain | `ErrUnsupported` (R6); and on a bounded chain that carries no shared level token — a revolve seam, or any other chain no builder stamped one onto — `ErrUnsupported` on the same row. A bounded chain that DOES share one level token is T26's own admission, gate 3's second arm |
| T13 | every Table R row | the stated sentinel, with `errors.Is` holding, and no document change |
| T14 | a wall extruded 5 inches `Along` (a nonzero-bound top rim, `document.go`'s unit-conversion rounding) against a patch built directly at the identical millimetre level (zero bound) | the stitch returns a **sheet**, not an error; `Edges(Free()).Exactly(12)` resolves — none of the four bit-identical rim/patch corner pairs join, because Table J's J5 refuses a nonzero-bound held value even where J4's coordinates match |
| T15 | `PatchEdges` filling a `PatchProfile` sheet's own sole 4-edge boundary | two faces; `Area` doubles to 12000 mm², `Exact`; `Edges(Free())` matches nothing; the new face's normal is the exact negation of the original face's |
| T16 | `PatchEdges` filling a single closed circular rim (a `PatchProfile` circle's own sole free edge) | §5.2 admits it; two faces, `Edges(Free())` matches nothing |
| T17 | `PatchEdges` capping BOTH rims of a surface-extruded tube's `Edges(Free()).Exactly(8)` in one call | this contract's own flagship case; two new 6000 mm² faces, `Exact`; `Edges(Free())` matches nothing |
| T18 | `PatchEdges` closing a stitched-but-still-open sheet's own last free edge | `Kind() == BodySheet` still, `IsSolid() == false`; `Edges(Free())` matches nothing |
| T19 | `PatchEdges` filling a `rectWithHoleSketch` `PatchProfile` sheet's own HOLE loop (`Edges(Free(), Concave())`) | two faces; the hole's own edge now bounds both; the four outer edges stay free; every face's normal equals the holed face's own, unlike T15 — a hole loop is walked clockwise, so the opposite sense the patch takes reads counter-clockwise and lands on the SAME side; `Area` returns to the rectangle's full 6000 mm², `Approximate` |
| T20 | a 100×60 rectangle surface-extruded 10 mm `Along`, verified with `WithPullDirection(r3.NewVec(1, 0, 1))` — the solid counterpart's own tilted-pull fixture | `Coverage == CoverageComplete`; exactly one face listed, and it is the −X wall (`f.NormalAt(p)` equals `r3.NewVec(-1, 0, 0)` exactly, zero `Bound`), never the bottom cap the solid also lists; `Assessment == AssessmentViolated`; `Status == Violating`; exactly one `DiagUndercut` with `Survey == SurveyUndercut`; `Passed() == false`; `Region == nil` and `Volume()` is still `ErrNotSolid` |
| T21 | the same sheet verified with `WithPullDirection(r3.NewVec(0, 0, 1))` — every wall exactly perpendicular | `Coverage == CoverageComplete`; `Faces` non-nil and empty, the proven all-clear; `Assessment == AssessmentMet`; `Status == Sound`; no diagnostics; the whole report `Sound` and `Passed()` |
| T22 | a surface-result `Loft` sheet (`ValidityValid`), any pull requested | `Coverage == CoverageUnavailable`; exactly one `DiagUnsupportedSurveyPayload` naming `SurveyUndercut` and naming `loftPayload` in its message; `Assessment == AssessmentUndecided`; `Status == Suspect` |
| T23 | the same surface-extruded plate as T20/T21, verified with `WithMinWallThickness`, `WithPullDirection(r3.NewVec(0, 0, 1))` and `WithConcaveRadius` together | `Wall.Outcome` and `ConcaveRadius.Outcome` both `ScalarUnavailable`, each with its own `DiagSurveyPrerequisite` naming its own survey and no mention of "pull" in either message; `Undercut` carries no `DiagSurveyPrerequisite` and reads a real `CoverageComplete` with empty `Faces`; `br.Diagnostics` has length 2, not 3; `Status == Suspect` on the wall and radius refusals alone |
| T24 | a surface-result `Revolve` sheet whose fourth leg is undecided (`ValidityUndecided`), any pull requested | `Coverage == CoverageUnavailable` with one `DiagSurveyPrerequisite` whose message names the undecided-validity cause, never a sheet-material cause |
| T25 | `publishUndercutResult` driven directly (internal) on a `BodySheet` body with `ValidityValid` and a populated `undercutOutcome` | the survey outcome is published as given, not replaced by the prerequisite refusal |
| T26 | `PatchEdges` capping BOTH rims of a `Symmetric` (both ends unit-converted, so both bounded) surface-extruded wall in ONE call — the LEVEL certificate's own flagship | no error, where the same chain carried no level token would be R6; `Kind() == BodySheet`; 6 faces; `Edges(Free())` matches nothing; `Area` is `Approximate` with `Bound.Base() > 0` |
| T27 | gate 3's level arm admits a chain whose vertices and edges all carry one shared, non-zero `levelID`, and refuses the same shape carrying no level token at all | direct unit coverage of `patchchain.ProveChainPlane`'s two arms (`internal/patchchain/prove_chain_test.go`), since a real body's own free-edge chain always carries a level token when its build minted one |
| T28 | two vertices whose held coordinates and held bounds are bit-identical, minted under two different `levelID`s | `PatchEdges`'s own public seam cannot construct one chain spanning two independently built bodies — a chain requires two edges to SHARE a vertex pointer, which only one evaluator's own build or a zero-bound weld creates, and Table J refuses a zero-bound weld of a bounded pair — so this is pinned directly against `patchchain.ProveChainPlane`: still `ErrUnsupported`, proving the certificate is an identity check, never a tolerance |
| T29 | `buildFace` (`internal/patchchain/body.go`, `TestBuildFaceCarriesTheLevelBoundOntoTheNewFacesAxialDelta`) over a chain the level arm admitted | the new face's `AxialDelta`/`hasAxialDelta` carry the chain's own proven axial bound, the same fields a prism cap already publishes |
| T30 | `PatchEdges` capping both rims of a `Distance` (one end recorded, one end unit-converted) surface-extruded wall in one call — the single-bounded-end case | no error: the recorded end's chain passes gate 3's first (exact) arm, the computed end's chain passes the second (level) arm, in the same call |
| T31 | `annularSketch` revolved a full turn as a surface, stitched alone | `Kind() == BodySolid`; `Volume` 2000π mm³, `Approximate`, enclosing the analytic value within its own `Bound`; `Area` 800π mm², bit-identical to the equivalent solid revolve's; `Centroid` (5, 0, 0), `Approximate`; `Edges(Free())` matches nothing |
| T32 | the same profile built as a solid `Revolve` with no option, and separately stitched from the surface-result build | the two bodies' `Volume` and `Centroid` agree within the two independently-composed bounds — the independent-producer cross-check, which proves the flux arms against the unrelated revolve engine rather than against its own arithmetic |
| T33 | T31's fixture swept across a family of radii and heights | `\|published − analytic\| <= Bound` on `Volume` and each `Centroid` coordinate for every member |
| T34 | a surface-extruded tube capped on both rims by `PatchEdges` in one call, stitched (`TestStitchPatchCappedTubeClosesToASolid`) | `Kind() == BodySolid`; `Volume` 1000π mm³, `Area` 400π mm², `Centroid` (0, 0, 5), all `Approximate`; `Edges(Free())` matches nothing — Rule P admits: the receiver's own `prismPayload` proves simple under Rule S, and each of the two chains is the receiver's own complete end rim under its own shared level id |
| T35 | a hand-built two-body face set, driven directly at `stitchrecord.RuleSAdmits` (internal — a wall plus two disks welds both rims and does reach `RuleSAdmits`, which refuses it at R8; this hand-built set exercises the gate itself) | `stitchrecord.RuleSAdmits` reports `false` |
| T36 | `offAxisSemicircleSketch` revolved a full turn as a surface, stitched alone | closes to a solid from T53 onward |
| T37 | a hand-built face carrying a `NURBSSurface`, driven directly at `stitchrecord.FaceFluxAndMoment` (internal — `PatchEdges` itself refuses any chain carrying a `NURBSCurve` edge, so a free-form-walled sheet can never be closed through the public seam at all) | `ErrUnsupported` (R8), permanently: `NURBSSurface` exports no control net to integrate |
| T38 | a hand-built face carrying a nonzero `normalBound`, driven directly at `stitchrecord.FaceFluxAndMoment` (internal — a fillet or chamfer's `Unstitch`-then-`Stitch` round trip never re-closes, §6.5's own "no further" limit for any non-all-planar body, so no public fixture reaches this gate) | `ErrUnsupported` (R8) |
| T39 | `annularSketch` revolved a full turn as a surface | `Verify` reads `Validity.Outcome == ValidityValid` with no `Validity.Diagnostics`, admitted by construction: `revolveplan.Payload.ProvesSimple` holds because the sweep is exactly one full turn and the radial minimum is proven clear of the axis |
| T40 | `annularSketch` revolved a quarter turn as a surface | `Verify` stays `Validity.Outcome == ValidityUndecided` with one `DiagUndecidedValidity`: a partial turn earns no construction admission |
| T41 | two INDEPENDENT `Extrude` calls building the identical profile at the identical Symmetric extent, both `SurfaceResult` | first, the premise: a rim vertex of each holds a bit-identical coordinate and an identical non-zero bound; then `Stitch(a, b)`: `Kind() == BodySheet`, and `Edges(Free())` resolves to the full 16 edges, none welded — the proof the CURVE certificate is an identity check, never a tolerance, since each independent build mints its own fresh `curveID` |
| T42 | a Symmetric surface-extruded wall (both rims bounded) on an off-axis, non-origin sketch plane, `PatchEdges`-capped on both rims in one call, then a single-operand `Stitch` | no error; `Kind() == BodySolid`; `Volume` `Approximate` with `Bound.Base() > 0`, and the denoted volume lies inside `[value−bound, value+bound]` — the enclosure assertion a missing `massDelta` charge breaks (§6.4's amendment). Unstitching that solid then re-stitching it closes to a `BodySolid` again, `Volume` matching bit for bit — the CURVE certificate's own copy-path proof, since Table J's J5 could never admit the bounded rim pair on bit-identity alone. Placing ONE of the six unstitched sheets by a motion neither axis-aligned nor centred on the origin, then stitching all six, leaves exactly that sheet's own boundary and its former neighbours' matching copies free (8 of 24 edges), while the remaining five unplaced siblings still weld among themselves — a placement breaks the certificate |
| T43 | a hand-built `bodyPatchPayload` whose receiver's own payload is a `prismPayload` with a nonzero `sectionDelta`, driven directly at `patchchain.BodyPayload.ProvesSimple` (internal — Rule P condition 1: a receiver this evaluator can otherwise prove Rule S-admits, isolated from conditions 2 and 3, which the fixture's chain and receiver otherwise satisfy) | `patchchain.BodyPayload.ProvesSimple` reports `false` |
| T44 | a hand-built `bodyPatchPayload` whose receiver carries two disjoint free-edge loops under the SAME level id and whose one new chain caps only one of them, driven directly at `patchchain.BodyPayload.ProvesSimple` (internal — Rule P condition 2: the receiver's own construction proof does not transfer from a proper subset of its end's own free edges, the annular-rim hazard §6.4 names) | `patchchain.BodyPayload.ProvesSimple` reports `false` |
| T45 | a hand-built `bodyPatchPayload` whose chain's edges all share one level id but one chain VERTEX carries a different one, driven directly at `patchchain.BodyPayload.ProvesSimple` (internal — Rule P condition 3: every vertex, not only every edge, must be proven part of the same recorded plane) | `patchchain.BodyPayload.ProvesSimple` reports `false` |
| T46 | a trapezoid profile clear of the axis (both non-radial sides leaning off it, so revolving sweeps two `Cone` walls of different half-angles, not two `Cylinder` walls), revolved a full turn as a surface, stitched alone | `Kind() == BodySolid`; `Volume` and `Area` match the analytic frustum-shell values, `Approximate`, enclosing the analytic value within `Bound`; `Centroid` matches the analytic value, `Approximate`; `Edges(Free())` matches nothing |
| T47 | the same profile built as a solid `Revolve` with no option, and separately stitched from the surface-result build | the two bodies' `Volume` and `Centroid` agree within the two independently-composed bounds — the independent-producer cross-check, proving the `Cone` arm against the unrelated revolve engine rather than against its own arithmetic |
| T48 | a hand-built `Cone` face whose `Origin` sits away from the apex (`Radius` nonzero), driven directly at the apex derivation (internal — every reachable construction site sets `Radius` literally to `0`, so a nonzero-`Radius` `Cone` never reaches `Stitch` through the public seam) | `ErrUnsupported` (R8): this evaluator has no sound bound for `tan(HalfAngle)`'s own rounding, so it refuses rather than publish an unbounded apex; a literal zero `Radius` still publishes `Origin` as an `Exact` apex |
| T49 | a hand-built `Cone` face whose `HalfAngle` is `0` (an exactly-zero tangent, a degenerate needle) or `NaN` (a non-finite tangent, a malformed value), driven directly at the apex derivation (internal — a reachable `wallCone` always carries a finite `HalfAngle` strictly between `0` and `π/2`, `internal/revolveplan/payload.go` computes it over a wall `revolveaxis.Classify` named a cone) | `ErrUnsupported` (R8): the half-angle's tangent is not a positive, finite float |
| T50 | `semicircleSketch` revolved a full turn as a surface (T6's own fixture), stitched alone | `Kind() == BodySolid`; `Volume` (4/3)π·125 mm³, `Area` 100π mm², `Centroid` (5, 0, 0), all `Approximate`, each enclosing its analytic value within `Bound`; `Edges(Free())` matches nothing (`TestStitchSphereRevolveSheetClosesToABall`) |
| T51 | the same profile built as a solid `Revolve` with no option, and separately stitched from the surface-result build | the two bodies' `Volume` and `Centroid` agree within the two independently-composed bounds — the independent-producer cross-check, proving the `Sphere` arm against the unrelated revolve engine rather than against its own arithmetic |
| T52 | T50's fixture swept across a family of radii and off-origin diameters (the generating semicircle's own centre moved along the axis) | `\|published − analytic\| <= Bound` on `Volume` and each `Centroid` coordinate for every member |
| T53 | `offAxisSemicircleSketch` revolved a full turn as a surface, stitched alone — one `Cylinder` wall and one `Torus` wall spanning exactly the tube's own outer half, `φ ∈ [−π/2, π/2]` | `Kind() == BodySolid`; `Volume` and `Area`, `Approximate`, each enclosing its own hand-derived (Pappus, over the 2D half-disc profile) analytic value within `Bound`; `Centroid` (5, 0, 0), `Approximate`; `Edges(Free())` matches nothing (`TestStitchTorusRevolveSheetClosesToASolid`) |
| T54 | the same profile built as a solid `Revolve` with no option, and separately stitched from the surface-result build | the two bodies' `Volume` agree within the two independently-composed bounds — the independent-producer cross-check, proving the `Torus` arm against the unrelated revolve engine rather than against its own arithmetic. The matching `Centroid` comparison is real but WEAK for this fixture: the direct revolve engine's own centroid bound is several times the 20 mm width of the solid, too wide to be decisive on its own; T53 and T55 carry the tight, decisive centroid proof |
| T55 | T53's fixture swept across a family of `Major`/`Minor` radii and axial centres | `\|published − analytic\| <= Bound` on `Volume` and `Centroid` for every member |
| T56 | a hand-built `Torus` face whose `Axis` is not exactly a signed coordinate vector, or whose `Center` sits off that axis line, driven directly at `stitchrecord.FaceFluxAndMoment` (internal — every public fixture revolves about `uAxis`, coordinate-aligned through the origin, so no public fixture reaches this gate) | `ErrUnsupported` (R8): this evaluator has no sound bound for `Major`/`Minor`'s own rounding off a coordinate-aligned axis |
| T57 | a hand-built `Torus` face whose two rims sit at axial offsets from `Center` other than exactly `±Minor` (a narrower window, a wider one, or both rims on the same side), driven directly at `stitchrecord.FaceFluxAndMoment` (internal — every reachable revolve wall junction in this tree happens to land on the exact half window, so no public fixture reaches this gate) | `ErrUnsupported` (R8): this evaluator has no sound way to recover a narrower angular window without an unbounded trig computation |
| T58 | T3's stitched box (`stitchBoxSheets`), `Tessellate(0.1 mm)` | exactly 12 triangles and 8 vertices; every vertex bit-equal to one of the box's 8 corners; `len(SourceFaces()) == 12` over exactly 6 distinct faces, 2 triangles each; `Bound()` exactly zero; the tetrahedron sum over the mesh equals 60000 mm³ to the bit; every directed edge occurs once with its reverse once |
| T59 | T58's box transformed by a translation far from the origin, then a rotation | `Bound()` is strictly positive and equals the body's own largest `Vertex.Bound()`; 12 triangles unchanged; the mesh's integrated volume encloses 60000 mm³ within the published bound — the placement-delta route to a nonzero per-face bound |
| T60 | T42's bounded-rim stitched solid (`TestStitchClosesABoundedPatchedWallWithChargedVolumeBound`'s fixture: a `Symmetric` surface-extruded wall, `PatchEdges`-capped, welded by the CURVE certificate) at identity, no placement in play | `Bound()` strictly positive and equal to the largest vertex bound; `areaSlack` strictly positive — the independent, class-bound route to a nonzero per-face bound, which T59 alone cannot distinguish from a placement-only charge |
| T61 | T4's displaced-patch stitched sheet (`TestStitchDisplacedPatchStaysASheet`'s fixture, open, all faces planar), `Tessellate(0.1 mm)` | the mesh's free directed edges attribute to exactly the 5 faces the body reports free `Edge`s on (the 4 wall faces and the displaced patch), one boundary chain per face on both sides; `RequireSheetVertexLinks` passes; `Volume()` is still `ErrNotSolid`; `Union` with a plain solid block refuses |
| T62 | each of T46's frustum, T50's ball and T53's torus body, stitched | `Tessellate`, `STL` and `OBJ` succeed through §10.1; each mesh has a positive bound and no occupied-volume proof; the body's analytic `Volume`/`Centroid` read bit-identically before and after export |
| T63 | T58's box tessellated twice at two different tolerances | equal vertex order, triangle order and source-face order; byte-identical STL and byte-identical OBJ; mutating the returned `Vertices()`/`Triangles()` slices changes nothing on a later call |
| T64 | `Union` of T58's box with a plain `Extrude` block | this fixture's own outcome changes from T71 onward, once the occupied-volume proof lifts for a CLOSED, all-planar, zero-vertex-bound stitched solid; a stitched operand this proof does not cover (placed, or certificate-welded) keeps this row's own `ErrUnsupported`, the volume-proof refusal (`operandSymDiff`'s wording, via `booloperand.RequireVolumeProof`'s own `stitchPayload` arm), not the payload-class one — T73, T74 |
| T65 | T58's box and a plain solid block 3 mm beyond its own +X wall, `Verify(WithClearances())` | `Sound`; exactly one `Clearance` row; its proven interval encloses 3 mm; `Exact` (`TestStitchBoxReachesAProvenClearanceGap`) |
| T66 | T58's box and a plain block straddling its own +X wall (a true, non-nesting overlap) | the clearance kernel itself proves `boundaryaudit.PairOverlapping` (no test covers that internal verdict) but the public report still reads `Suspect` with no `Interference` row: this exact fixture's block shares the box's own y-range and z = 0 base plane, so even once the occupied-volume proof lifts (T72), the mesh boolean's own separate, pre-existing coplanar-contact gate refuses it — `DiagUnsupportedPairContact` from T72 onward, no longer `DiagUnsupportedPairPayload` |
| T67 | a small stitched box wholly inside a large plain block, boxes meeting | the solid-solid path's own strict-containment certificate: `Interfering`, exactly one `Interference` row reusing the contained box's own `Volume`, no `Clearance` row — reached through the clearance kernel's own carrier model alone, with neither operand ever tessellated |
| T68 | T42's own certificate-welded stitched solid (nonzero vertex bound at identity) against a plain block with a real box-proven gap, `Verify(WithClearances())` | a carrier model built from the body's own topology; `Sound` with exactly one `Clearance` row, honestly `Approximate` over a positive `Bound` — the body's own largest proven vertex bound (`stitchbounds.MaxBound`) is charged into `bodyGeom.delta` and widens the interval once, rather than the bound refusing a model outright. Shown-to-fail: restoring the zero-vertex-bound gate on the `stitchPayload` arm turns this pair back to `Suspect` with `DiagUndecidedClearance` and no row |
| T69 | T58's box transformed under a non-identity rigid motion, same pairing as T68 | identical outcome, reached by the other route: the placement's own `RigidRoundAllow` widens every vertex bound rather than a certificate weld's own class bound — neither T68 nor T69 alone would be trusted to test that the charge reads the vertex bound itself rather than one particular cause of it |
| T70 | a hand-built stitched face set whose recorded triangle list repeats a directed edge, driven directly at `stitchtess.Restate` (internal — `stitchrecord.CheckClosure` already catches this at build time, so no public fixture reaches this gate) | the audit refuses and no partial mesh is returned |
| T71 | `Union` of T58's box with a plain, disjoint `Extrude` block (`TestStitchSolidUnionComposesTheCorrectVolume`) | succeeds: `Exact` volume, the exact sum of both operands' own volumes, zero bound, two lumps — the mesh-boolean analog of `TestUnionDisjointCubes` over a stitched operand; `booloperand.RequireVolumeProof`'s `stitchPayload` arm no longer refuses a CLOSED, all-planar, zero-vertex-bound stitched operand. Shown-to-fail: reverting `stitchtess.Restate`'s `symDiffOK` publication to always `false` turns this `NoError` red with the volume-proof `ErrUnsupported` again |
| T72 | T58's box and a plain block crossing it cleanly — no operand face landing on the other operand's own face plane, unlike T66's own fixture (`TestStitchOverlappingSolidReportsRealInterference`) | `Interfering`; exactly one `Interference` row whose proven interval encloses the analytic overlap volume; no `Clearance` row |
| T73 | T58's box transformed under a non-identity rigid motion, then `Union`ed with a plain block (`TestStitchPlacedSolidUnionStillRefusesOnTheVolumeProof`) | still `ErrUnsupported`, the volume-proof refusal: a placement's own `RigidRoundAllow` widens every vertex bound, so `stitchbounds.ZeroBound` no longer holds |
| T74 | T42's own certificate-welded stitched solid (nonzero vertex bound at identity), `Union`ed with a plain block (`TestStitchCertificateWeldedSolidUnionStillRefusesOnTheVolumeProof`) | still `ErrUnsupported`, the volume-proof refusal, reached by the CERTIFICATE-WELD route rather than T73's placement route — neither test alone would prove the gate reads the vertex bound itself rather than one particular cause of it |
| T75 | a hand-built planar face bounded by a 10x10 outer square and a 2x2 hole square, driven directly at `stitchrecord.TriangulateFaces` (internal; no test covers this row; every public stitched fixture in this tree happens to be hole-free) | every returned triangle has strictly positive area and attributes to the one face handed in; the triangles' own summed area is bit-exactly the analytic 96 mm² outer-minus-hole region — a gap or an overlap would miss it in one direction or the other. Shown-to-fail: dropping hole-bridging (`triangulate2DContext`'s own `holes` slice) turns the summed area into the outer square's whole 100 mm², missing the assertion |
| T76 | two axis-aligned boxes (T1's box and a second one offset to x∈[100,200], y∈[60,120], z∈[10,20]), each three surface-extruded-wall-plus-two-`PatchEdges`-cap sheets, sharing exactly one corner vertex — (100,60,10) — with no edge joining them, all six sheets `Stitch`ed in one call (`TestVerifyReportsStitchedBoxesPinchedAtOneVertex`) | a `BodySolid` whose validity `Verify` leaves undecided (R7) |
| T77 | the same two boxes as T76 translated apart so no vertex is shared, `Stitch`ed in one call (`TestStitchTwoDisjointBoxesFormATwoLumpSolid`) | `Kind() == BodySolid`; 16 vertices, 2 lumps, `Volume` `Exact` at 120000 mm³ — the narrowing T76 proves is a pinch refusal, not a blanket one |
| T78 | T76's two boxes with both top patches omitted, leaving an open, all-planar assembly that still shares the one pinched corner vertex (`TestVerifyReportsOpenAssemblyPinchedAtOneVertex`) | a `BodySheet` whose validity `Verify` leaves undecided (R7) even though free edges remain — the vertex-link audit reads the open arm exactly as it does the closed one (§6.3's amended Table C, §6.4) |
| T80 | a chamfered rectangular plate's own flat band patch (`normalBound` nonzero under a far placement), unstitched at identity | the unstitched face's `NormalAt` published bound at the patch's own held corner still covers the SOURCE face's own `normalBound` — asserted against that face's own value, never a literal, since the bound is architecture-dependent. Shown-to-fail: reverting `stitchrecord`'s `copyFaceUnder`'s carried `normalBound` to its old zero value turns this red, the published bound falling under the source's own `normalBound` |
| T81 | a pin extruded `ToFace` against a plate's own cap, where the plate's own extrude depth is stated in inches (a genuine unit-conversion rounding, so the cap's own `AxialDelta` is nonzero) — once against the un-unstitched plate, once against that SAME plate unstitched into its six free sheets first | the two pins' own `Bounds` agree exactly, `Exactness` and `Bound` alike — the equality is the assertion, stronger than either number alone. Shown-to-fail: reverting `stitchrecord`'s `copyFaceUnder`'s carried `AxialDelta`/`hasAxialDelta` to their old zero value turns the unstitched-cap pin's own `Bounds` `Exact` at a zero bound while the un-unstitched pin's stays `Approximate`, breaking the equality |
| T82 | the same far-placed chamfered plate's own flat band patch (T80's fixture), unstitched at identity then placed again under a second, non-identity motion | `ErrUnsupported`: `normalBound` is dimensionless and carries no term to absorb a placement's own length-scale rounding, so this evaluator refuses the placed copy rather than invent one. Shown-to-fail: removing `stitchrecord`'s `copyFaceUnder`'s placed-nonzero-`normalBound` refusal turns this `NoError`, publishing a placed copy whose `normalBound` no longer covers the tag's true departure |
| T90 | a hand-built revolve payload for a dipped shaft profile (axis exact, an admitted nonzero radial-minimum interval charged by hand), driven directly at `revolveplan.Build` (internal; no test covers this row) | `Volume` is `Approximate` with a strictly positive `Bound`, and its interval contains the volume the body's own (snapped-topology) cylindrical faces enclose. Shown-to-fail: dropping `revolveAxisAdmitVolumeCharge`'s own charge turns the containment assertion red |
| T91 | the same shape as T90, a quarter sweep instead of a full turn, driven directly at `revolveplan.Build` (internal; no test covers this row) | each of the two cap faces' `Area` is `Approximate` with a strictly positive `Bound`, and its interval contains the area the cap's own snapped loop encloses — the sharper of the two measured consequences, since a cap's loop and its published area come from two different profiles (snapped, unsnapped) whenever the charge is nonzero. Shown-to-fail: dropping the cap `areaBound`'s own charge turns the containment assertion red |
| T92 | `revolveplan.ResolveAxisSide` against an axis-aligned, origin-anchored axis and a profile whose recorded near edge sits exactly on the axis (internal; no test covers this row) | the returned `axisFrame.radialAdmitAllow` is exactly zero, and so are `revolveAxisAdmitBandCharge`/`revolveAxisAdmitVolumeCharge` off it — the charge never widens the common, exact-arithmetic case. Shown-to-fail: charging a spurious nonzero allowance regardless of admission turns this assertion red |
| T93 | `revolveplan.ResolveAxisSide` against the SAME exact axis with the near edge dipped 1e-7 mm below it (internal; no test covers this row) | `ErrDegenerate`, never an admission with a widened bound — the strict half of the repair: an admission gate may not rest on a tolerance once the radial bound is proven zero. Shown-to-fail: removing the strict refusal turns this assertion red |
| T94 | `revolveplan.ResolveAxisSide` against an axis anchored far from the origin (`aV = 1e10`) on a direction whose components are not exactly representable (internal; no test covers this row) | the axis-offset subtraction's own rounding is charged into the bound the "ambiguous side" refusal states, which is never zero. Shown-to-fail: reverting to a bare `rlo -= roff` drops the charge and the fixture wrongly reaches an unrefused, uncharged admission |
| T95 | a real sketch-solver-resolved shaft profile whose near edge sits AT (not below) `tiltedAxis` (`apitest/revolve_bounds_test.go`'s own anchor/direction), built end to end through `Revolve` (internal; no test covers this row) | `axisFrame.radialAdmitAllow` is confirmed positive (the charged path, not the strict one, fires on real geometry — `revolveplan.ResolveAxisSide`'s own `planeDotDecompositionRoundAllow` charge on its scan arithmetic is what makes this reading agree across architectures instead of one proving the same true-zero radial minimum negative); `Volume`'s published interval contains the plain cylinder its snapped topology encloses; rebuilding the SAME payload with `radialAdmitAllow` zeroed publishes a bound smaller by less than one part in a million, establishing rather than assuming that this real fixture's own charge is swamped by the build's other analytic-rounding terms — T90/T91 are what make the charge itself load-bearing, at a magnitude no real sketch-resolved fixture in this tree reaches. Shown-to-fail: moving the near edge off the axis turns the `radialAdmitAllow` positivity assertion red; comparing the no-charge bound against an arbitrary literal instead of the real one turns the relative-magnitude assertion red |
| T96 | a 100×60×40 mm axis-aligned box transformed under a rotation about the normalized (1, 2, 3) composed with a 500 mm translation (`apitest/vertex_placement_test.go`'s `TestVertexPlacedPrismBoundEnclosesDisplacement`) | for each of the eight rim vertices, the L∞ residual between the held value and the corner the record, frame and placement denote — computed entirely over `math/big.Rat` and rounded UP into a float64, never a second float answer — sits inside the published `Vertex.Position()` `Bound`. At least one vertex is genuinely displaced, so it reads `Approximate` over a strictly positive bound; a corner whose lift happens to be exact reads `Exact` with a zero bound and a zero residual. No bound is compared against a literal. Shown-to-fail: deleting the lift term `internal/prismrecord/build.go`'s `rimVertex` charges in `prismrecord.BuildLoopSidesAs` turns every vertex `Exact` at a zero bound and the enclosure assertions go red |
| T97 | the same 100×60 rectangle extruded 40 mm with NO placement, drawn on a tilted, non-origin sketch plane — origin (7, −3, 11), normal the normalized (1, 2, 3) (`TestVertexTiltedPlaneUnplacedBoundEnclosesDisplacement`) | the same reading under the identity transform: lifting a plane-local coordinate through a non-axis-aligned frame rounds with no placement in play, so each rim vertex's bound encloses its exact-rational truth and at least one is `Approximate` over a strictly positive bound. Shown-to-fail: charging the lift only under a non-identity `xform` — the loft/stitch/patch/unstitch pattern, which never has to consider its own frame lift — turns this row red while T100 stays green, so this is the row that isolates the frame lift from the placement |
| T98 | `annularSketch` revolved a quarter turn `Along` about `uAxis`, then transformed under a rotation about the normalized (1, 2, 3) (`TestVertexPlacedRevolveBoundEnclosesDisplacement`) | the four cap vertices at φ = 0 sit inside their own published bounds, and at least one reads `Approximate` over a strictly positive bound. The sweep starts where sine and cosine evaluate to exactly (1, 0), so the row charges the frame lift and the placement alone and not the angular denotation `apitest/revolve_bounds_test.go` already covers. Shown-to-fail: replacing `internal/revolveplan/build.go`'s `sweptVertex` comparison with a zero bound turns the assertions red |
| T99 | a 100×60×20 mm box `Chamfer`ed 5 mm on its complete end-cap loop, then transformed under T96's own motion (`TestVertexPlacedCapBlendBoundEnclosesDisplacement`) | the four cap-level corners sit inside their own published bounds, and at least one reads `Approximate` over a strictly positive bound. A 5 mm chamfer sets each corner back exactly 5 mm along both adjacent edges, so the cap-level corners are the plane-local (5, 5), (95, 5), (95, 55) and (5, 55) at z = 20 by construction and the truth needs no offset-solve reproduction. Shown-to-fail: deleting the lift term `internal/capblend/band.go`'s `capVertexAt` charges in `capblend.BuildBand` turns the assertions red |
| T100 | the same prism, revolve and cap-blend shapes built axis-aligned and unplaced (`TestVertexAxisAlignedUnplacedBoundStaysZero`) | every vertex of all three bodies reads `Exact` with a `Bound` of exactly zero: the charge the four rows above pin must not widen the common, exact-arithmetic case. Shown-to-fail: replacing the exact per-vertex lift measurement with a magnitude charge, nonzero whenever a coordinate is, in `prismPayload.LiftedVertex` turns the prism and cap-blend assertions red, and in `revolvePayload.sweptVertex` the revolve one |
| T110 | `semicircleSketch`'s half-disc (radius 5, centred at u=5) revolved a full turn about its own diameter, `Body.Centroid` (`TestRevolveSemicircleFullTurnCentroidBoundTightens`) | the published bound is a tiny fraction of the body's own 10 mm diameter (never a literal, since `circularSecondMomentInterval`'s bound is architecture-dependent) and still encloses the true (5, 0, 0) centroid. Shown-to-fail: forcing `circularSecondMomentInterval` to answer `ok == false` widens the bound to an envelope wide enough to admit any centroid inside the body and turns the tightness assertion red |
| T111 | `MeasuredProfile.SecondMoments()` on `semicircleSketch`'s own profile record (`TestSecondMomentsSemicircleBoundTightens`) | each of `UU`/`UV`/`VV`'s bound is a tiny fraction of its own value, never hundreds of times it. Shown-to-fail: forcing `circularSecondMomentInterval` to answer `ok == false` widens all three bounds and turns every tightness assertion red |
| T112 | an all-straight-line profile's `SecondMoments` (`TestSecondMomentsRectangle` — a `LineSeg`-only region never reaches `addCircular`) | `Exact` with a zero bound on all three components, the circular-segment arm never touches the exact-rational line path |
| T113 | the 5 mm-radius ball (`semicircleSketch` revolved a full turn), `Body.Volume` (`TestRevolveSemicircleVolumeBoundUnaffected`) | the bound stays a tiny fraction of the volume, independent of `circularSecondMomentInterval`: `Volume` is Pappus's first theorem over the region's first moments alone (`axisMoments`'s `q`), which `circularSecondMomentInterval` never touches. Verified by hand: disabling `circularSecondMomentInterval` (forcing `ok == false`) leaves this reading's value and bound bit-for-bit unchanged while T110/T111's tightness assertions go red |
| T114 | `semicircleSketch`'s half-disc revolved a quarter turn (90°) about its own diameter, `Body.Centroid` (`TestRevolveSemicirclePartialSweepCentroidBoundTightens`) | the published bound is a tiny fraction of the body's own diameter and still encloses the centroid the half-disc's own analytic `q`/`mzr`/`mrr` (independently derived: `q = ⅔r³`, `mzr = ⅔r⁴`, `mrr = πr⁴/8`) predict through the same partial-sweep formula `TestRevolvePartialCentroidBoundTightens` uses . Shown-to-fail: forcing `circularSecondMomentInterval` to answer `ok == false` widens the bound to a far wider envelope and turns the tightness assertion red |
| T120 | an inner box (`stitchBoxSheetsAtOffset`, x∈[20,40], y∈[20,40], z∈[2,3]) wholly inside T1's own outer box, all six sheets `Stitch`ed in one call (`TestVerifyReportsNestedStitchedBoxes`) | a `BodySolid` whose validity `Verify` leaves undecided (R20) — without the separation check this fixture publishes 60400 mm³ `Exact` against a true 60000 mm³, the point-set volume the nesting double-counts |
| T121 | the same shape as T120 with the inner box shrunk 1 mm off every wall of the outer box (x∈[1,99], y∈[1,59], z∈[1,9] inside T1's box), all six sheets `Stitch`ed in one call (`TestVerifyReportsNestedStitchedBoxesWithAGap`) | validity undecided (R20); without the separation check this fixture publishes 105472 mm³ `Exact` against a true 60000 mm³ — wrong by more than three quarters, nowhere near a rounding miss |
| T122 | two hand-built, bit-identical (fully overlapping) zero-bound square faces, each its own single-face lump, driven directly at `stitchtess.Restate` on a hand-built `stitchPayload` — bypassing `Stitch`'s own public seam, since T120's own lump-separation gate refuses this shape before a body ever reaches tessellation (internal; no test covers this row) | `symDiffOK` is `false` even though `stitchbounds.ZeroBound` holds: `stitchtess.Restate`'s own lump-separation reading refuses independently of `stitchrecord.Build`'s, so the zero occupied-volume claim stays sound even if that earlier gate were ever loosened or bypassed |

| T130 | a single 40 mm line, the only non-construction entity in its sketch, chain `Extrude` 10 mm `Along` | `s.Profiles()` is empty and `s.Chains()` has length 1; `Kind() == BodySheet`, `IsSolid() == false`, `Volume()` is `ErrNotSolid`; exactly 1 face; `Area` exactly 400 mm² and `Exact`; `Edges(Free()).Exactly(4)` resolves; `Bounds` is the 40×0×10 slab, `Exact` |
| T131 | an open three-segment walk — line, arc, line, each meeting the next at a shared point | 3 faces; `Edges(Free()).Exactly(8)`, the two junction edges matching nothing under `Free()`; the arc wall's `Area` is `Approximate` over `rθ`'s own bound while both line walls read `Exact`; the body's own `Area` equals the three walls' sum through `boundedAdd`, value and bound |
| T132 | a rectangle with one side erased, chain `Extrude` 10 mm `Along` | 3 faces, not 4 — the erased side mints no wall, which is the ribbon §13 opens on; `Edges(Free()).Exactly(8)`; `Volume()` is `ErrNotSolid` |
| T133 | three lines meeting at one point, chain `Extrude` over each member of `s.Chains()` in turn | `s.Chains()` has length 3; each call returns its own one-face ribbon and the document holds three bodies, never one — the walk-cutting consequence §13.1 states, asserted rather than assumed |
| T134 | an open two-segment walk clear of the axis, `Revolve` over a chain a quarter turn | `Kind() == BodySheet`; 2 faces; `Edges(Free()).Exactly(6)` — the walk's two seam copies plus the arc each free end sweeps; `Area` `Approximate`, its interval enclosing the analytic Pappus value; `Verify` reads `Validity.Outcome == ValidityUndecided`, a partial turn earning no construction proof |
| T135 | the same walk revolved a FULL turn | still open: `Edges(Free()).Exactly(2)`, the two circles the free ends sweep; `Kind() == BodySheet`; `Volume()` is `ErrNotSolid`; `Verify` reads `ValidityValid` with no `Validity.Diagnostics`, the full-turn construction proof of §13.4 |
| T136 | a rectangle-minus-one-side chain in a sketch that also holds an untouched spline, so every edge reads `TExact == false` | `ErrUnrecordableProfile`, the identical seam refusal the equivalent profile earns, and the document is unchanged |
| T137 | a chain held across a `Params().SetValue` plus `Solve`, and separately a chain whose `Valid` is false | `ErrStaleProfile` for the first, `ErrInvalidProfile` for the second; neither call touches `Document.Bodies()` |
| T138 | a held chain re-ranked by RENAMING one of its entities, with no geometry change and no re-solve | `ch.IsStale()` is false and chain `Extrude` succeeds, publishing the same `Area` and `Bounds` as the pre-rename call: the authentication gate matches the held snapshot against the whole fresh `s.Chains()` set by content, never at one index. Shown-to-fail: matching at the held chain's original index turns this `ErrInvalidProfile` |
| T139 | `Sweep` handed a valid chain and a composite path whose arc is not an exact quarter or half turn, and `Revolve` handed a chain with BOTH free ends on the resolved axis | `ErrUnsupported` at each call (R34, R22); `errors.Is` holds; the document and every operand are unchanged. A one-span straight path and a `agent-docs/sweep-design.md` §15.8 composite build instead; `LoftChain`'s own staged refusal is the curved pair (R36) and sits with T199 rather than here |
| T140 | two chain `Extrude` ribbons whose free end edges are a proven-coincident, zero-bound pair, `Stitch`ed | the pair welds under Table J's `Line3` row and the result is a `BodySheet` whose `Edges(Free())` resolves to the remaining 6 edges, not 8 — a ribbon is an ordinary stitch operand, admitted by the existing gates and not by a new one |
| T141 | a chain holding a free-form fragment, chain `Extrude` 10 mm `Along` | `Area` is `Approximate` with a strictly positive `Bound`, and its interval encloses the analytic wall area; `ch.Length · h` sits at or below that interval's lower end, never inside it — the underestimate §13.3 refuses to publish. Shown-to-fail: replacing the per-segment sum with `ch.Length · h` published as `Exact` turns the enclosure assertion red |
| T142 | a single line from (z = 0, r = 0) to (z = 4, r = 3), spun a full turn about r = 0 | `BodySheet`, one cone face, one free circle, `Bounds` exactly (0, -3, -3)–(4, 3, 3) mm, and `Area` enclosing 15π mm²; the pole adds no edge or area. Shown-to-fail: an otherwise identical start radius within the axis snap band must still enclose the snapped cone's 15π mm² area, and a snapped RADIAL wall — a meridian at constant z, which sweeps a disk — must enclose its own; dropping either of `walkAxisMoment`'s two snap terms, the start radius or the wall length, turns one of those enclosures red |
| T143 | T142's line spun a quarter turn | one cone face, one pole `Vertex` shared by the two meridian edges, three free edges, and `Area` enclosing 15π/4 mm². Shown-to-fail: zeroing `revolvePayload.Sweep`'s width bound turns the area enclosure red |
| T144 | a valid half-circle chain from (z = -5, r = 0) to (z = 5, r = 0), spun a full turn | R22 `ErrUnsupported` names BOTH on-axis free ends; no body is committed |
| T145 | a one-pole cone from (z = 0, r = 0) to (z = 10⁶, r = 3), placed under a 30° rotation | its `Area` value and bound equal the unplaced cone's; one free rim remains; its `Bounds` interval encloses the exact dot products at the rotated rim's x and y extremes. Shown-to-fail: zeroing `extentBoundedAlong`'s final composed bound makes the x enclosure red |
| T146 | two off-axis lines meeting at one interior point on the revolve axis | R33 `ErrDegenerate` names the interior axis junction; no pinched shell is committed |
| T150 | 100×60 mm `PatchProfile`, positive 2 mm | `BodySolid`, 6 faces, `Volume` 12000 mm³ Exact, `Area` 12640 mm² Exact, centroid (50,30,1) mm, `Bounds` (0,0,0)–(100,60,2) mm; source retired and readable |
| T151 | T150's patch, negative and centered 2 mm | each volume is 12000 mm³; z bounds are [-2,0] and [-1,1] mm, centroids at z=-1 and z=0 mm; source normals are unchanged |
| T152 | 100×60 mm surface-extruded prism over 10 mm, negative 5 mm | 10 faces, `Volume` 15000 mm³ Exact, `Area` 9000 mm² Exact, centroid (50,30,5) mm; `Bounds` matches the sheet's |
| T153 | radius-10 mm whole-circle prism sheet over 10 mm: positive 2, negative 2, centered 4 mm | 4 faces each; volume intervals enclose 440π, 360π, 800π mm³; positive bounds reach ±12 mm |
| T154 | §16.2's 4 mm-neck axis-parallel prism sheet over 10 mm, negative 3 mm | R26 `ErrUnsupported` with the crossing-audit diagnostic; no result, source still live and document unchanged |
| T155 | 100×60 mm `PatchProfile` with a radius-10 mm hole, positive 2 mm | 7 faces; volume and area intervals enclose `12000-200π` mm³ and `12640-160π` mm²; box (0,0,0)–(100,60,2) mm |
| T156 | internal exact-generation check: U = 2^53 mm axis-parallel edge displaced by 1 mm | R27 `ErrUnsupported`; the held coordinate cannot equal the true derived coordinate |
| T157 | a `Loft` sheet | R24 `ErrUnsupported`; it stays live and `Document.Bodies()` is unchanged |
| T157b | a line-then-quarter-arc composite `Sweep` sheet of a square, thickened on every side; the same sheet at a thickness that touches the arc axis and one that crosses it; a holed profile; a placed sheet | the solid measures the annulus area times `L + πR/2` and verifies Sound with a volume proof; contact and crossing are both R24 `ErrUnsupported` ("reaches the revolve axis"); the holed and placed sheets are R24; each refusal leaves the sheet live |
| T158 | a 10 × 10 mm meridian rectangle at `r ∈ [10, 20]`, `z ∈ [0, 10]` spun a FULL turn as a surface, thickened inward 2 mm | `BodySolid`, 8 faces, one lump whose second shell is the toroidal void the eroded meridian sweeps; `Volume` and `Area` intervals each enclose `1920π` (mm³ and mm²); `Bounds` exactly (−20, 0, −20)–(20, 10, 20) mm; the source sheet is retired and still readable. Shown-to-fail: zeroing `revolvePayload.Sweep`'s width bound publishes `Volume` `Exact` at a zero bound, and its interval then excludes `1920π` |
| T159 | a radius-5 mm circle centred at `r = 20` spun a full turn as a surface — a one-face torus sheet — thickened outward 2 mm, and separately centered 4 mm | 2 faces each; `Volume` intervals enclose `960π²` and `1600π²` mm³; the outward result's `Bounds` reaches ±27 mm radially and ±7 mm axially. Shown-to-fail: deleting the region integral's own first-moment bound publishes `Volume` `Exact` and its interval then excludes `960π²` |
| T160 | T158's meridian swept a QUARTER turn as a surface, thickened inward 2 mm | 10 faces — 8 walls and two annular caps of 64 mm² each; `Volume` encloses `480π mm³` and `Area` encloses `480π + 128 mm²`; the source sheet's own `Volume` was `ErrNotSolid` and the result's is a measurement |
| T161 | a radius-5 mm circle centred at `r = 6` thickened outward 2 mm, and separately T158's sheet about an axis tilted 30° in its own plane | R43 `ErrUnsupported` both ways: the first message names the least radius `−1 mm`, the second the axis that is not along a recorded plane axis. No body is committed and `Document.Bodies()` is unchanged |
| T162 | a 40 mm straight chain `Extrude` ribbon over 10 mm, thickened 2 mm positive, negative and centered | 6 faces each; `Volume` 800 mm³ `Exact` and `Area` 1000 mm² `Exact` in all three; the three boxes are `y ∈ [−2, 0]`, `[0, 2]` and `[−1, 1]` mm with `x ∈ [0, 40]` and `z ∈ [0, 10]` unchanged. Shown-to-fail: emitting the left copy forward rather than backward winds the section clockwise and the build refuses on its own non-positive area |
| T163 | the ribbon `(0,0)–(40,0)–(40,30)` over 10 mm, thickened 2 mm outward and 2 mm inward | outward: 9 faces and a `Volume` interval enclosing `1400 + 10π mm³`, the quarter disc the corner arc adds; inward: 8 faces and `Volume` exactly `1360 mm³`, the mitred quarter square. Shown-to-fail: deleting the region integral's arc bound turns the outward enclosure red and leaves the inward one green, which pins the π term to the arc rather than to the walk |
| T164 | the ribbon `(0,10)–(0,0)–(4,0)–(4,10)` over 10 mm — a 4 mm neck — thickened inward 3 mm and separately 1 mm | R26 `ErrUnsupported` at 3 mm, the message naming a nonadjacent contact inside the interval and no body committed; at 1 mm it builds with 10 faces and `Volume` exactly `220 mm³` |
| T165 | a 40 mm meridian at `r = 10` spun a full turn as a chain `Revolve` shell — a cylinder of area `800π mm²` — thickened 2 mm outward, 2 mm inward and 4 mm centered | 4 faces each; `Volume` intervals enclose `1760π`, `1440π` and `3200π mm³`; the boxes reach ±12, ±10 and ±12 mm radially with the axial interval unchanged |
| T166 | T165's shell thickened inward 11 mm | R43 `ErrUnsupported`, the message naming the least radius `−1 mm`; no body is committed and the shell stays live |
| T167 | the meridian `(10,0)–(10,20)–(20,20)` spun a full turn as a shell, thickened outward 2 mm | 6 faces; `Volume` encloses `1392π mm³`, the mitred outer corner's own first moment; `Bounds` reaches ±20 mm radially over `z ∈ [0, 20]` mm |
| T168 | a ribbon whose walk sits at `u = 2⁵³ mm`, thickened 1 mm | R27 `ErrUnsupported`; the message names the rounded generated coordinate rather than a contact, so the exact-generation gate is what fired |
| T169 | a chain revolve shell whose free end lies ON the resolved axis — a 10 mm radial meridian from `r = 0` — thickened 2 mm | R43 `ErrUnsupported` naming the least radius `0 mm`; no body is committed, and the shell stays live with its own `Area` |
| T200 | 100×60 mm `PatchProfile`, offset positive 2 mm | `Kind() == BodySheet`; one face; `Area` exactly 6000 mm² and `Exact`, equal to the source's value AND its bound; `Bounds` (0,0,2)–(100,60,2) mm; `Edges(Free()).Exactly(4)`; the SOURCE is still live and reports its own `Area` and `Bounds` unchanged |
| T201 | the same patch, offset negative 2 mm | the box is (0,0,-2)–(100,60,-2) mm and every other T200 assertion holds; source, positive result and negative result are three live bodies of one document, and `Document.Bodies()` reports all three |
| T202 | 100×60 mm surface-extruded prism sheet over 10 mm, offset positive 3 mm | 8 wall faces — four straight, four corner arcs; `Edges(Free()).Exactly(16)`; `Area` `Approximate` over an interval enclosing `3200 + 60π` mm²; `Volume()` is `ErrNotSolid`; `Bounds` is (-3,-3,0)–(103,63,10) mm |
| T203 | radius-10 mm whole-circle prism sheet over 10 mm, offset positive 2 mm and negative 2 mm | one wall face each; `Area` intervals enclose 240π and 160π mm²; the boxes reach ±12 and ±8 mm in x and y and keep z ∈ [0,10] mm |
| T204 | §17.2's 4 mm-wide neck axis-parallel prism sheet over 10 mm, offset negative 3 mm | R38 `ErrUnsupported` naming the crossing audit; no result is registered, the source stays live, and `Document.Bodies()` is unchanged |
| T205 | T202's result offset again by 1 mm, and T203's positive result offset again by 1 mm | R37 for the first — its section carries corner arcs and is no longer the axis-parallel line class — and a radius-13 mm sheet for the second, `Area` enclosing 260π mm². Shown-to-fail: remove the arc perimeter's rational π enclosure and the radius-13 reading's remaining bound no longer covers its own float evaluation error, turning the 260π enclosure red. That radius is the group's tightest — T202's and T203's own bounds keep enough slack to survive the same deletion, so this row, not T203, is what isolates the enclosure |
| T206 | a 40 mm chain `Extrude` ribbon, a full-turn chain `Revolve` shell, a `PatchEdges` result, an all-planar stitched sheet and a solid box | R37 `ErrUnsupported` for each; every receiver stays live and readable, and no document body set changes |
| T207 | internal exact-generation check: an axis-parallel edge at U = 2^53 mm offset by 1 mm | R39 `ErrUnsupported`; the held coordinate cannot equal the true generated one. Shown-to-fail: replace the `rationalFloatError` comparison with a small-residual test and the case is admitted, turning the refusal assertion red |

T152's section is the 100×60 outer rectangle less the 90×50 inner
rectangle. Omitting the inner loop makes its 15000 mm³ volume assertion fail
at 60000 mm³. T153's positive volume differs from the sheet-area product
`400π mm³`; deleting the region integral's area bound makes its independently
bracketed `440π mm³` enclosure fail. T155's volume enclosure fails under
the same deletion; its area enclosure fails when the composed area bound is
deleted separately.

T154's ordered polygon vertices are (0,0), (10,0), (10,8), (20,8),
(20,0), (30,0), (30,20), (20,20), (20,12), (10,12), (10,20), (0,20),
in millimetres. `Shell` on the solid prism with both caps
removed and the same 3 mm inward thickness returns `the rewrite crosses
itself`, so the intended offset refusal is reachable. Deleting the crossing
audit changes T154's required crossing diagnostic. At 0.5 mm inward, the
same neck builds 30 faces and its volume interval encloses `640+2.5π` mm³.
At 1.5 mm inward, it still builds 30 faces and its volume interval encloses
`1800+22.5π` mm³; the contact-event proof admits this safe narrow section.
Deleting T156's exact-generation check changes its required rounded-coordinate
diagnostic to the contact-audit refusal. T157 also asserts that the source
bodies remain live and retain their original measurements.

T158's and T160's `1920π` and `480π` are Pappus's second theorem over the
annulus: `∫ρ dA` is `1500` for the outer rectangle and `540` for the eroded
one, and the sweep multiplies their difference. T159's `960π²` is the same
theorem over a circular meridian, `2π · 20 · π(7² − 5²)`, and the outward
result's `Area` carries the identical figure in mm² — the two agree because
this fixture's own radii make them agree, never by a rule. T164's 1 mm result
is the U-shaped band `[0,4] × [0,10]` less `[1,3] × [1,10]`, area 22 mm²,
which is also what pins the assembled section's counter-clockwise winding: the
same walk emitted the other way round would integrate to `−22`. T167's `696`
first moment is the band `[10,12] × [0,18]` plus `[10,20] × [18,20]`, the
shape the outer corner's miter produces; an arc there instead would change the
figure, so the fixture also pins which corner rule the negative-turn corner
took. T161's and T166's least-radius figures are exact rationals the gate
prints, so each assertion reads the number rather than only the sentinel.

| T170 | T1's 100×60 rectangle surface-extruded 10 mm `Along`, `Trim`med `KeepOutside` by a solid extruded from the square (40,−10)–(60,70) over z ∈ [−5, 15] — a tool spanning the sheet axially and cutting its bottom and top walls at x = 40 and x = 60 | `Kind() == BodySheet`; 2 lumps, 3 faces each; `Edges(Free()).Exactly(16)`; `Bounds` equal to the untrimmed sheet's, value and bound, since both surviving runs still reach every extreme; `Volume()` is `ErrNotSolid`; `Area` is `Approximate` with a strictly positive `Bound`, and its interval encloses the exact 2800 mm² taken over `math/big.Rat` from the two operands' own recorded floats, never a second float answer. Shown-to-fail: forcing the result's `sectionDelta` to zero publishes `Exact` at a zero bound and turns both the positive-`Bound` and the enclosure assertions red — the leg that proves `agent-docs/surface-intersection-design.md` §7's `δ_cut` is charged rather than assumed away |
| T171 | T170's pair, `KeepInside` | 2 lumps, 1 face each; `Edges(Free()).Exactly(8)`; `Area` `Approximate` over an interval enclosing the exact 400 mm²; the two surviving walls' own `NormalAt` values equal the untrimmed sheet's at the same points, bit for bit — a trim moves no wall |
| T172 | T170's sheet against a tool whose section lies wholly outside it, and separately against one whose section wholly contains it | `ErrDegenerate` (R30) both ways: the first keeps every fragment under `KeepOutside`, the second none, and neither names a trimmed body. `Document.Bodies()` and both operands are unchanged |
| T173 | T170's trimmed result `Trim`med again by a second tool, and the same second tool applied to the untrimmed sheet | `ErrUnsupported` (R29) for the first, message naming the receiver's own section displacement rather than its payload class; `NoError` for the second — the refusal is the displacement's doing, not the tool's (`agent-docs/surface-intersection-design.md` §2.1 S7, §5) |
| T174 | T170's sheet against a co-directional tool placed by `r3.RotationAround` at several counts from `agent-docs/prism-boolean-design.md` §3.3's inexact set, and separately against a tool whose section sits on a plane parallel to the sheet's 5 mm away | `ErrUnsupported` (R29) in every case, never an admission: S4 reads the stored `r3.Vec` floats with Go `==` and a dot product against the literal `0.0`, so a pair one ulp off co-directional refuses and a parallel-plane pair refuses on S7's identity re-expression. The same model built through a hand-constructed `r3.FromBasis` placement on the sheet's own frame is admitted, which pins the refusal to the comparison rather than to the option |
| T175 | a 100×60 solid block over z ∈ [0, 10], `Split` by a chain `Extrude` ribbon from the single line (−10,30)–(110,30) over z ∈ [−5, 15] | 2 bodies, each `Kind() == BodySolid` and `IsSolid()`; each `Volume` `Approximate` with a strictly positive `Bound`; the two intervals' sum encloses the target's own exact 60000 mm³; the target and the tool are both retired and `Document.Bodies()` holds the two pieces in `sketch`'s own cell order, reproduced across a replay |
| T176 | the same block `Split` by a surface-extruded circle of radius 20 centred at (50,30) over z ∈ [−5, 15] — a closed-section tool | 2 bodies; the disk piece's `Volume` interval encloses 4000π mm³ and the remainder's encloses 60000 − 4000π mm³; the two intervals' sum encloses 60000 mm³ |
| T177 | the same block `Split` by a ribbon from the line (−10,30)–(40,30) — a tool that enters the block's footprint and stops inside it | `ErrDegenerate` (R30); the document and both operands are unchanged. This is the fixture that pins `sketch`'s own pruning: the inside stub bounds no published cell, the target's section is returned whole, and no split exists to return |
| T178 | a sketch holding the line (0,0)–(100,0) and a second line at x = 40 crossing it; the left fragment extruded 10 mm `Along` as a chain — a 400 mm² ribbon — then `Extend`ed on its x = 40 sweep edge against a solid extruded from the square (70,−10)–(90,10) over a spanning interval | no error; `Area` is `Approximate` with a strictly positive `Bound` over an interval enclosing 700 mm²; `Bounds` now reaches x = 70; the ribbon's other recorded bound is byte-identical to its own pre-extend record (`Point2` fields, not just area) — `agent-docs/surface-intersection-design.md` §3.1's full-domain recreation introduces no coordinate of its own. The same call on a CLOSED-footprint sheet is `ErrUnsupported` (RS12), the receiver having no section end to lengthen |
| T179 | T178's fixture with a tool whose section crosses the carrier only beyond x = 100 — past the recorded entity's own natural domain | `ErrUnsupported` (R29, RS4), message naming the carrier's own domain; the document is unchanged. The same tool moved inside the domain succeeds, so the refusal is the domain's doing and not the tool's |
| T180 | the closed rectangle meridian r ∈ [3, 5], z ∈ [0, 20] revolved a full turn under `SurfaceResult` — a closed tube sheet of area 352π mm² — `Trim`med `KeepOutside` by a solid revolve of the rectangle meridian r ∈ [2, 8], z ∈ [5, 10] about the identical axis on the identical frame | `Kind() == BodySheet`; 2 lumps, 3 faces each; `Edges(Free()).Exactly(4)`, the two circles each surviving walk's own free ends sweep (Table G's full-revolution row); `Area` `Approximate` with a strictly positive `Bound` over an interval enclosing 272π mm²; `Volume()` is `ErrNotSolid`; `Tessellate` verifies a mesh of both trimmed chains, including their cut displacement (`apitest/surface_trim_revolve_test.go`). The receiver's section must CLOSE: `agent-docs/surface-intersection-design.md` §2.2 gives `Trim` a closed-loop receiver in both families, and §4's RS3 row refuses a ribbon because `sketch` prunes a dangling spur, publishing an inside stub and an outside stub identically. Shown-to-fail: forcing the result's `sectionDelta` to zero drops the area bound by more than an order of magnitude and turns the measured-floor assertion on it red, and publishes the box `Exact` at a zero bound, turning both of its assertions red. The area ENCLOSURE stays green under that forcing — the noise bound still covers the distance the held sum sits from the analytic answer — so the floor assertion is the leg proving §7.1's fold reaches the revolve's own Pappus moment, and the enclosure is what proves the charge is not covering a wrong answer |
| T181 | the revolve sheet of T180 against a co-directional prism solid sharing its axis direction, and separately a revolve-built cylinder of the same radius against that same prism | `ErrUnsupported` (R29) both ways: S1 reads the two payload families and refuses a mixed pair, and it reads the payload rather than the shape, so a cylinder authored as a revolve refuses where the same cylinder authored as an extruded circle is admitted. The message names the two generators, not the payload class |
| T182 | T180's receiver against three revolve tools in turn: one whose axis anchor differs in the last ulp, one about a PARALLEL axis 2 mm away, and one whose angular span stops inside the receiver's | `ErrUnsupported` (R29) in every case, each read by MESSAGE TEXT and not by `errors.Is` alone, so each is pinned to its own gate: S4 names the axis and S6 names the angular span. The document and every operand are unchanged in all three. Shown-to-fail: loosening S4's stored-float axis comparison to an angle comparison admits BOTH the last-ulp pair and the parallel-axis pair, and no later gate refuses either. The parallel pair then completes a trim publishing the answer for a genuinely CO-AXIAL tool for a tool that is not co-axial at all, so the loosened gate publishes a wrong answer rather than a wider bound. The last-ulp pair alone would not show it, a nudge that small sitting under every bound this fixture publishes, so the parallel case is the leg proving S4's exactness load-bearing rather than shadowed by a later gate |
| T183 | the radius-3 mm cylinder band over the line meridian from (3, 0) to (3, 100) recorded over `t` ∈ [0, 0.4] and spun a FULL turn about the same axis — 240π mm² — `Extend`ed along its own carrier against a co-axial revolve solid of the meridian rectangle r ∈ [2, 8], v ∈ [60, 80] | the nearer of the tool's two crossings wins and the band becomes v ∈ [0, 60] — `Area` `Approximate` over an interval enclosing 360π mm², `Bounds` reaching v = 60, and the UNTOUCHED v = 0 rim's position byte-identical to the pre-extend body's, read by ELIMINATION against the rim that moved. The same receiver and tool spun a quarter turn reach the nearer cut at v = 60; the area interval encloses 90π mm², the bounds reach v = 0 and 60, four edges are free, and the angular endpoints are unchanged. A cap-copy edge or mixed free-edge selection refuses without publishing a body. Three refusals name their gates: crossings inside the covered range are RS4; a parallel axis is S4; and T180's closed tube has no open meridian to lengthen. Shown-to-fail: forcing the result's `sectionDelta` to zero drops the area bound and the box bound by more than an order of magnitude each, turning both measured-floor assertions red |

| T184 | `Split` over the revolve family, each target spun about the sketch plane's v axis and cut by a co-axial chain `Revolve` sheet of one line: the solid cylinder r ∈ [0, 4], v ∈ [0, 10] by the disc at v = 6; the ball of radius 5 by the equatorial disc; the torus of tube radius 3 about r = 10 by the cylinder sheet r = 10; the cylinder a quarter turn, by a quarter-turn disc and separately by a full-turn one; and the torus a half turn | 2 bodies each, `Kind() == BodySolid`; each piece's `Volume` and `Area` intervals enclose the whole closed-form bracket taken over `math/big.Rat` from a 60-digit π: 96π and 64π mm³ for the cylinder, 250π/3 mm³ twice for the ball, 90π² ∓ 36π mm³ for the torus, 24π and 16π mm³ for the quarter cylinder, 45π² ∓ 18π mm³ for the half torus; the full-turn centroids lie within their bounds of the closed-form points; the pieces' summed volume interval encloses the target's closed form and overlaps the target's own reading; every piece tessellates watertight. Shown-to-fail: forcing each piece's `sectionDelta` to zero leaves the line and circle fixtures a volume bound under the 1e-12 mm³ floor, and turns the floor assertion red on each of them while every enclosure stays green. The ball's pieces publish a bound wider than their volume under either setting: their meridian holds a trimmed `ArcSeg`, whose region integral `circularbounds` proves no interval for |
| T185 | T184's cylinder, full turn and quarter turn | the cut disc of each full-turn piece selects as `Faces(Planar(), Facing(±y)).Exactly(1)` with an area interval enclosing 16π mm² and every edge at v = 6, and each piece's single `Cylindrical()` wall encloses 48π or 32π mm²; no quarter-turn piece carries a role its target's faces carried or one the other piece carries, `FaceCreatedBy(CapStart(target))` is `ErrNoMatch` on a piece, and each piece's own `CapStart`/`CapEnd` selects one 4 × h rectangle; the torus split replays to the same piece order and the same volumes |
| T186 | revolve pairs `Split` declines: a tool about a parallel axis 2 mm away, a quarter-turn tool against a full-turn target, a disc at v = 20 that separates nothing, a sheet target, a solid tool, a T184 piece split again, and a straight-sweep ribbon against a revolve target | `ErrUnsupported`, `ErrDegenerate` for the disc that separates nothing; each read by message text, naming the axis, the angular span, the empty separation, the solid target, the sheet tool, the section displacement and the straight-sweep generator in turn; the document and the target's `Area` are unchanged in every case |
| T190 | T130's single 40 mm line chain, `Sweep` along a one-span `LineTo` path from the sketch plane's origin 10 mm along its positive normal | `Kind() == BodySheet`, `IsSolid() == false`, `Volume()` is `ErrNotSolid`; exactly 1 face; `Edges(Free()).Exactly(4)`; `Bounds` is the 40×0×10 slab, `Exact`; and `Area` is bit-identical to T130's own chain `Extrude` reading, value, `Exactness` and `Bound` alike — the equality is the assertion, since the two calls denote one ribbon and reach it by two different height derivations |
| T191 | T131's open line/arc/line walk, swept along the same one-span path | 3 faces; `Edges(Free()).Exactly(8)`, the two junction sweep edges matching nothing under `Free()`; the arc wall's `Area` is `Approximate` while both line walls read `Exact`; the body's `Area` equals the three walls' `boundedAdd` sum, value and bound |
| T192 | T190's chain on a sketch plane whose positive normal is not a signed coordinate vector, swept `7√2` mm along that normal | `Area` is `Approximate` with a strictly positive `Bound` whose interval encloses the analytic `280√2` mm²; each of the walk's two SWEEP edges reads `Length` `Approximate` with a strictly positive `Bound` whose interval encloses the analytic `7√2` mm. Shown-to-fail: dropping `sweepinput.ValidateStraightSweepPath`'s composed height bound — the square root's committed error against the exact rational squared length, and the per-component departure of the held sweep vector from the exact path tangent — turns the two sweep-edge assertions red. The edge reading is what ISOLATES that bound: a wall's area is a `boundedMul` of two scalars and carries the product's own rounding whatever the height bound says, while a sweep edge's length IS the height and carries nothing else |
| T193 | T190's chain against a path whose start lies off the sketch plane, and separately against one whose initial tangent opposes the plane's positive normal | `ErrDegenerate` both ways (`agent-docs/sweep-design.md` Table SC row SC3); `Document.Bodies()` is unchanged |
| T194 | T190's 40 mm chain against a radius-5 two-span tangent line/arc path | `ErrDegenerate` at SC8 for span 1: the 40 mm source crosses the arc axis; the document is unchanged |
| T194a | one Sketch line from `(0,0)` to `(4,0)` and an XZ half-circle path of radius 5 | one-face sheet, four free edges, area enclosing `12π` mm² and box `(0,0,0)`–`(10,0,5)`; 0.1 mm `VerifyAll` proves boundary and area but no volume; Verify reports `ValidityUndecided` |
| T194b | one off-axis line and a noncardinal arc through `(3,4,5)`, then a reflected placement; a second line beyond the axis and a line with one end on it | Both admitted sheets mesh at 0.1 mm with face-aligned triangle normals, including the reflection and opposite axis side. An on-axis endpoint can build analytically but its mesh refuses. |
| T195 | `Sweep` handed a chain held across a `Params().SetValue` plus `Solve`, and separately a chain whose `Valid` is false, each with a path that would otherwise refuse at SC3 | `ErrStaleProfile` for the first and `ErrInvalidProfile` for the second, never the path refusal — the seam gate runs first (`agent-docs/sweep-design.md` Table SC); neither call touches `Document.Bodies()` |
| T195a | Sketch line `(0,0)`–`(4,0)` over +Z 20 then a radius-5 XZ half-circle | Two-face sheet, six free edges; area encloses `80+12π`; box ends at `(10,0,25)`; 0.1 mm `VerifyAll` proves boundary and area, not volume |
| T195b | the same path with a slanted Sketch line `(0,0)`–`(4,1)` | Two-face sheet; area encloses `20√17+3π√17` (Pappus); the sheet mesh refuses `ErrUnsupported`; `Thicken` refuses R44 and the sheet stays live |
| T195d | Sketch line `(0,0)`–`(2,0)`, and an L walk `(0,0)`–`(2,0)`–`(2,2)`, along +Z 10, a radius-5 quarter about +Y, then +X 8; the line along +Z 10, the same quarter, then a radius-5 quarter turning the other way | 3 or 6 walls; 8 or 10 free edges; area encloses each wall's length times its centroid's path (Pappus); box encloses the swept extremes; Verify reports `ValidityUndecided`; the sheet mesh refuses |
| T195e | a path that starts with a quarter turn; T195d's paths with an arc of angle `acos(0.6)` about +Y, a half turn about `(1,−1,0)`, and three quarters that bring the last span back to touch the first | `ErrUnsupported` naming the arc-first path, the non-quarter span, the non-coordinate axis, and spans 0 and 4 without a strict box gap; no body is committed |
| T195f | T195d's one-line sheets thickened 2 mm, so the section is a 2 mm square, and the L-walk sheet thickened 0.5 mm | 14- and 23-face solids; volume encloses the section area times its centroid's path (Pappus); 0.1 mm `VerifyAll` proves boundary and volume; Verify reports `Sound` |
| T195g | Sketch line `(0,0)`–`(2,0)` along +Z 10, a radius-5 quarter about +X (axis at `v = 5`), then +Y 8, thickened negative 5 and 6, negative 2 and positive 6 | the first two refuse at the arc span's radial gate ("reaches the revolve axis") and the sheet stays live; the others build with Pappus volumes. Shown-to-fail: passing no radial axis turns both refusals into other errors |
| T195c | T195a thickened 1 mm on three sides; a second 2/3/10 source | Ten-face solid; bounded volume, area and mass; no free edges; source retires; 0.1 mm `VerifyAll` proves boundary and volume. Zero or rounded thickness and one-span chain refuse |
| T196 | two 40 mm line chains on parallel planes 10 mm apart, the second directly above the first, `LoftChain` | `Kind() == BodySheet`; 2 faces, `side(0,0,0)` and `side(0,0,1)`; `Edges(Free()).Exactly(4)` — the two walk rims and the two end rungs; `Area` 400 mm², `Approximate` by `agent-docs/loft-design.md` §8's constant rule; `Bounds` (0,0,0)–(40,0,10) `Exact` at a zero bound, every station being PINNED under `r3.Identity()`; `Volume()` is `ErrNotSolid`. Every wall's `NormalAt` equals the chain `Extrude` wall's over the SAME recorded segment, which is what pins §16.2's stated `T × N0` side to Table G rather than to this build's own winding |
| T197 | T196's pair with the second chain's plane tilted about the first walk's own direction, and separately with the second plane 10 mm BELOW the first; then the below pair with its two arguments swapped | `ErrUnsupported` (R35) for the first two, the message naming the non-parallel plane pair and the non-positive plane offset respectively; the swap succeeds, which pins the refusal to the argument ORDER rather than to the pair. Shown-to-fail: dropping §16.2's negative-side arm turns the below refusal red, and the ribbon it then builds publishes every wall normal as the NEGATION of the chain prism's over the same recorded segment — measured at (20, 0, −5): (0, 1, 0) against chain `Extrude`'s (0, −1, 0) |
| T198 | an open rectangle walk against its own mirrored walk on a parallel plane — a correspondence whose two long rungs meet at the middle of the ribbon — and separately two three-segment walks whose published directions run OPPOSITE ways | `ErrDegenerate` for the first, the crossing audit naming two triangles that share no recorded vertex yet make contact, which is the proof that audit transfers to an open ribbon with the cap triangles absent; the second BUILDS, twisted but not self-crossing, since an opposed pair is not necessarily a crossing one (`agent-docs/loft-design.md` §16.1). The document is unchanged after the refusal |
| T199 | a three-segment walk pair against a two-segment one, a same-kind `ArcSeg` pair, and the same chain handed as both arguments | `ErrUnsupported` naming the segment-count mismatch (SL3), `ErrUnsupported` naming the `LineSeg`-pair-only reach (SL7, R36), and `ErrDegenerate` naming the shared geometric plane (S5); the document is unchanged. `Alignment` needs no row: it does not implement `ChainLoftOption`, so the compiler refuses it (§16.3) |

T190's equality against T130 is the stronger assertion of the two available:
either reading alone could be right for the wrong reason, while the two agreeing
pins the chain sweep's own height derivation to the extent vocabulary's. T190
also places its ribbon by a translation and asserts the area unmoved and the box
translated, which is the only reading that exercises the chain sweep payload's
own replay. T192 is the only row in this group whose fixture needs a
non-axis-aligned frame, which is what makes its height bound positive at all —
on an axis-aligned frame every term of that bound is exactly zero and T190
asserts the `Exact` reading instead. Its plane is the one whose orthonormalized
`V` carries two bit-identical components, so the plane's own `U × V` is exactly
`(0, −c, c)` and the path direction `(0, −7, 7)` is exactly codirectional with
it over rationals; any other tilt fails the initial-tangent gate before the
bound can be read.

| T208 | a four-station `LoftChain` ribbon over a folded walk pair, then T196's ribbon transformed under a rotation about an axis neither coordinate-aligned nor origin-centred | the multi-cell build has `2n` faces, `Edges(Free()).Exactly(2n+2)`, and exactly `2n−1` interior edges — `n` diagonals plus `n−1` interior rungs — with its `Area` interval enclosing the walk length times the plane gap; the placed copy's `Area` agrees with the unplaced one inside the placed bound, while its `Bounds` turns `Approximate` over a strictly positive `Bound`. The two placed readings together are what show the payload's replay charges its own `delta` rather than reproducing the unplaced build |

T196's normal equality against chain `Extrude` is the stronger of the two
assertions available: either reading alone could be right for the wrong reason,
while the two agreeing pin a chain loft's stated side to the landed Table G
rule. T198's first leg is the only fixture in this group that reaches §6's
audit at all, and it is what establishes the audit's transfer to a capless
triangle set; its second leg is the counterexample that keeps §16.1 from
claiming more than the audit proves. No row in this group pins a bound to a
literal: T196 asserts an exact zero because every station is pinned under the
identity motion, and T208 asserts only that the placed bound is strictly
positive.

The copy and revolve-tag obligations are:

| # | Fixture | Assertion |
|---|---------|-----------|
| T209 | a holed disk's end-cap chamfer, unstitched, each cone band sheet's free rims filled by `PatchEdges` | the copied band's `NormalAt` equals its source's, bound included, and placing the patched sheet is `ErrUnsupported`. Shown-to-fail: `patchchain.copyFacesUnder` without `normalBound` published a smaller bound than the source's and placed the copy |
| T210 | a plate extruded 3 in, unstitched; its end cap and four walls stitched back into an open box whose bottom rim `PatchEdges` fills; a pin `ToFace` the patched cap | the pin's `Bounds` equal those of the same pin stopped at the unstitched cap, `Approximate`. Shown-to-fail: `patchchain.copyFacesUnder` without `AxialDelta` published the stop `Exact` with a zero bound |
| T211 | full-turn revolve sheets of a quadrilateral whose side climbs 5e-10 over a unit run (tagged `Cylinder`), and of one whose side leans 5e-10 off perpendicular (tagged `Plane`) | `Stitch` is `ErrUnsupported` (R8); were it admitted, its volume and centroid would have to enclose the record's exact Pappus readings. Shown-to-fail: without `stitchrecord`'s `fluxTagsDenoted` the volumes sat far outside their published bounds |
| T212 | a decimal trapezoid's full-turn sheet (two `Cylinder`, two `Cone` walls), stitched; and, internally, T46-style cone wall whose tag apex is moved 1e-6 mm along the axis with its record unchanged | the stitched volume and centroid enclose the record's exact Pappus readings; the moved apex's flux and moment bounds enclose the exact-apex readings. Shown-to-fail: dropping `ConeInput.ApexBound`'s widening left the moved flux far outside its published bound |
| T213 | one-span straight and quarter-arc sweep sheets thickened on their admitted sides | the solid keeps `side(0,i,j)` roles and path-order caps, measures the reduced annulus's volume, verifies Sound, tessellates with a volume proof, and replays under placement; a composite sheet is T157b |
| T214 | one real Sketch line swept through a half-circle, then thickened 1 mm | the solid measures 12π mm³ and 30π+8 mm², keeps start/end cap roles in path order, passes 0.1 mm `VerifyAll`, and replays under placement; negative and centered sides retain the same volume and move the Y interval |
| T215 | a 100 mm box of eleven flat sheets with a pocket whose ceiling lies 1/1024 mm under the top, one top corner of two walls drawn 1/256 mm low, each corner in turn, with the bottom first and with a wall first (`TestStitchChecksTheSolidItKeeps`) | `Verify` reads corners 1 and 3 invalid (R9) in both orders and passes corners 0 and 2 in both, and an answered mesh keeps the pocket below the top in exact arithmetic |
| T216 | hand-built faces over the same shape, looking out and looking in (`TestBuildChecksTheTrianglesItKeeps`, internal) | the audit of the recorded triangles is clean, their exact sum is positive and is the published volume; two faces over four bent corners refuse R47 |
| T217 | two and three separate boxes in one `Stitch`, each with its walls first or its bottom first, equal and unequal (`TestStitchTurnsEachPieceByItself`; internally `TestBuildTurnsEachPieceByItself`) | the volume is the sum of the boxes and `Exact`, every normal looks out, `Verify` is `Sound`, the mesh of each box holds its volume before and after a `Cut`, and a `Copy` and a `Transform` read the same |
| T218 | a box of eight flat sheets with a thin facet whose corner the join moves across it, the facet given last or first, alone and beside a cube (`TestStitchRefusesAFaceTurnedRound`); internally a bipyramid whose upper planes point down, with apexes of equal and unequal height, alone and beside a cube (`TestBuildRefusesTrianglesThatDoNotClose`) | the facet given last refuses R48 and leaves its sheets alone, given first it answers and its mesh walks every edge both ways; every bipyramid refuses R48, and with the upper planes pointing up its volume is the drawn one |
| T219 | a box with a blind pocket whose four walls are one sheet, in four orders of the sheets, with a copy, a moved and a mirrored body (`TestStitchReadsAPocketConcave`); a flat and a curved open tray, floor first and walls first (`TestOpenStitchReadsItsOwnSide`); a flat patch welded to a round wall where they are tangent, in both orders (`TestStitchKeepsTheFlagOfASmoothJoint`); a wrong flag planted in a source sheet (`TestBuildKeepsTheFlagOfAnUntouchedEdge`, internal) | the 8 inside edges are concave, the other 16 convex, and `Convex()`/`Concave()` each select 4 upright edges; every inside edge of a tray agrees with the side of its floor, a smooth joint inside the walls keeps their flag while they keep their side and is not convex once they turn, and free edges keep the walls' flags; the welded smooth joint has no decided angle and keeps the first sheet's flag; the planted flag stays while its sheet keeps its side and goes when the side turns |

`.github/test-shards.txt` gains a row for every root-package test each
increment adds, and `.github/test-shards-apitest.txt` one for every `apitest/` test, and
`go test . ./apitest/ -run '^TestCI'` runs before any push that changes a test name.

## 16. Thicken

### 16.1 Entry point, side and receivers

```go
func Thicken(b *Body, thickness units.Value) *ThickenCommand
func (c *ThickenCommand) Side(side ThickenSide) *ThickenCommand
func (c *ThickenCommand) Do(ctx context.Context) (*Body, error)

type ThickenSide int
const (
    ThickenPositive ThickenSide = iota // default: along each source face's positive normal
    ThickenNegative                    // opposite the positive normal
    ThickenCentered                    // half the magnitude on each side
)
```

`thickness` is a strictly positive `units.Value` of kind Length. Its sign never
chooses a side. `Side` is a method, admits exactly one of the
three values above, and the last call wins as `Sense` does. A value outside them is
`ErrDegenerate` naming `Side`, returned by `Do` at the gate that reads the method values.
A nil context given to `Do` is `ErrDegenerate`. A cancelled
context returns `ctx.Err()` unchanged before commit. The default positive
side makes a call without a `Side` call deterministic; the caller can name the
negative or centered side without first reversing a sheet.

The source sheet's positive side is §2.3's built orientation. A
`PatchProfile` sheet's positive side is its sketch plane's normal. A
surface-extruded, profile-fed prism sheet's positive side is the profile region's
exterior on EVERY loop wall, and a profile-fed revolve sheet's is the meridian
region's exterior on every swept wall. A chain-fed sheet's is Table G's
`T × N` — the recorded walk's right-hand side — on the ribbon's wall and on
the chain shell's swept wall alike. The sheet remains readable but is retired on
success; a new `BodySolid` is registered atomically under a new producer
identity (§6). A refusal retires nothing. A `Document.Thicken` alternative
would leave the owning body's liveness and consuming semantics implicit, so
the entry point is on `*Body` as `Shell` is.

Seven payload shapes build (a composite profile sweep reuses `sweepPayload`),
and each one's own subsection states its class,
its construction and its readings:

| Sheet family and payload | Result at the call | Deciding record or missing proof |
|---|---|---|
| `PatchProfile`, `patchPayload` | admitted (§16.2) | one recorded profile accepted by `prismrecord.Build`, including holes; extrude it over §16.2's signed normal interval |
| profile-fed prism sheet, `prismPayload` with `surfaceResult == true` | admitted (§16.2) | one outer loop, no holes; either all `LineSeg` walks parallel to recorded U or V, or one whole `CircleSeg`; `sectionDelta == 0` |
| profile-fed revolve sheet, `revolvePayload` with `surfaceResult == true` | admitted (§16.5) | §16.2's section class again, plus an axis stated exactly along a recorded plane axis and a proven strictly positive radius over the whole offset interval |
| chain ribbon, `chainPayload` | admitted (§16.6) | one recorded open walk of axis-parallel `LineSeg`s with right-angle interior corners; `sectionDelta == 0` |
| chain revolve shell, `chainRevolvePayload` | admitted (§16.7) | §16.6's walk class and §16.5's axis class together |
| one-span straight or arc sweep sheet, `sweepPayload` | admitted (§16.8) | offset the reduced prism or revolve section, then publish the solid with sweep roles and payload |
| hole-free composite profile sweep sheet, `sweepPayload` with two or more spans | admitted (§16.8) | §16.2's section class, `sectionDelta == 0`, identity placement, and each arc span's §16.5 radial gate; the one generated annulus re-sweeps the path, so every span gate and the separation audit rerun |
| holed or placed composite sweep sheet, `sweepPayload` | R24 (§16.8) | the generated annulus is built from the unplaced, hole-free section only |
| `agent-docs/sweep-design.md` §15.8's composite chain-sweep sheet, `chainSweepPayload` | admitted (§16.8) | a source walk in §16.6's axis-parallel right-angle class generates one exact ribbon section, with positive radius about every arc span's axis through the whole offset interval, and the solid composite re-proves every join |
| one-arc chain-sweep sheet, `chainSweepPayload` | admitted (§16.8) | its one chain `Revolve` reduction passes §16.7's offset and exact-axis gates |
| other chain-sweep sheet, `chainSweepPayload` | R24 (§16.8) | its source walk's offset has no certified path-span join |
| loft sheet, `loftPayload` | R24 (§16.8) | paired wall stations have no single constant section, and a curved pairing's own `sectionDelta` is nonzero |
| stitched sheet, `stitchPayload` | R24 (§16.8) | welded faces have no one recorded generator |
| `PatchEdges` or `Unstitch` sheet | R24 (§16.8) | its held face set is not one recorded profile in `patchPayload` |

A `PatchEdges` result, an `Unstitch` result, a stitched sheet, a holed or
placed composite sweep sheet and a loft sheet are R24, even when one face happens to be planar.
Their payloads do not give this arm the same recorded generator and proof, and
§16.8 states what each one is still missing. These cases refuse at the call,
never after publishing a solid. The rejected
alternative is admitting every sheet with a generic surface offset: neither a
surface intersection nor a bounded general offset exists in this evaluator,
and every family this section does admit reaches its result through the
section offset and the closed-form section assembly instead.

### 16.2 Construction and refusal

For a patch, set the signed prism levels to `[0,t]` (positive), `[-t,0]`
(negative), or `[-t/2,t/2]` (centered) in the recorded patch frame. Keep
the patch's profile, frame and accumulated placement. Pass the millimetre
conversion's own bound through the computed level's `z0Delta`/`z1Delta`,
including the division and negation for centered or negative, then run
`prismrecord.Build`. A planar face translated along its fixed normal cannot
self-intersect through the interval; the authenticated simple profile and a
proven positive interval supply that proof. A collapsed or undecidable held
interval is R27. `PatchEdges`'s extra face set is not this construction.

For a profile-fed prism sheet, write `P` for its recorded hole-free section and
`h = z1-z0 > 0` for its recorded sweep. Positive requests `Q+ = P ⊕ t`;
negative requests `Q- = P ⊖ t`; centered requests both `P ⊕ t/2` and
`P ⊖ t/2`. The result's section is the outer region less the inner region:
`Q+ ∖ P`, `P ∖ Q-`, or `Q+ ∖ Q-`, respectively, where the inner loop is
reversed into the hole walk. Its axial interval and both end displacements
are the source prism's unchanged ones. A convex outside corner grows a
radius-`t` arc and a concave inside corner miters, as `agent-docs/modify-design.md`
§8 states. Centered thickness uses radius `t/2` on each side. A face is
never shifted by changing the source prism's axial levels.

`offset2d.OffsetProfile` supplies each requested closed section;
`offset2d.AuditOffsetSectionBudget` checks each one. Its `offset2d.ReverseLoopRecordContext`
and `prismshell.BuildTube` already form and build the one-sided,
hole-free annulus. A centered call forms the analogous annulus from TWO
offsets and uses `prismrecord.Build`. `internal/cupwall/payload.go`'s calls to
`internal/prismrecord/build.go`'s `prismrecord.BuildLoopSidesAs`, its `renameCavityRoles` and bounded region-prism
measurements show how to assemble the skins, but `cupwall.Build` itself
adds a kept cap and a floor at a second axial level: calling it would make a
cup, not this through-height wall. A holed prism sheet would produce one
outer band plus one band per source hole, `1+k` disconnected pieces with no
floor to join them (`agent-docs/modify-design.md` B4). It stays R24 until a
multi-region payload holds those pieces.

The existing offset audit checks an OFFSET section internally. It does not
alone prove that the source and offset loops are disjoint and strictly
nested. Before building an annulus, run the same exact line/arc crossing and
containment primitives over the outer and reversed inner loops together.
Also certify the entire offset interval `0 < τ ≤ t` (or `t/2` on each side):
an endpoint that looks simple cannot prove an earlier offset did not pinch
and change which boundary the per-feature construction denotes. On the
admitted axis-parallel line class, moving line coordinates are affine in
`τ` and inserted corner-circle radii equal `τ`. Exclude the adjacent joins
the offset construction prescribes; isolate every OTHER positive line-line,
line-circle and circle-circle contact parameter and every zero-length
walk parameter with exact rational polynomial comparisons; refuse if one
lies in the requested interval or its order against the endpoint is
undecided. A whole circle has only its radius-zero event, settled by
its exact endpoint radius. Never sample intermediate offsets or infer their
validity from the final section alone.

**This interval scan is stated once and every offset arm runs it**, over its
own ring of moving pieces in loop order: §16.5's meridian annulus, §16.6's
assembled ribbon boundary, §16.7's meridian ribbon and §17.2's offset sheet
all present one closed ring whose pieces are affine in `τ`, so the adjacency
exclusion is "consecutive in the ring" for every one of them and no arm states
a second rule. What each arm adds beyond it, the arm's own subsection states.
Any crossing, tangency, shared boundary point, dropped walk, failed miter,
wrong orientation, lost nesting or undecided comparison is R26. In
particular, a 4 mm-wide neck eroded by 3 mm makes its two offset walls
cross, even though every source segment is valid. A scale-anchored contact
floor may refuse more inputs; a gap above that floor is never the proof of
separation. Only the closed-form segment-pair and nesting decisions on
decad's OWN synthesized section permit construction. No residual or
chorded mesh admits the annulus. A topology-changing offset can still
denote a solid after trimming, so R26 is `ErrUnsupported`, not a claim that
the caller's positive thickness is malformed.

Every arm but the patch has an exact-generation gate before either
offset is admitted. The thickness must convert to millimetres with zero
displacement, every source line endpoint must resolve with zero bound, and
every generated plane-local endpoint, center and radius
must equal its closed-form value as a binary rational. For the axis-parallel
line class, the U/V normal is selected by the nonzero coordinate directly;
the miter is solved over the exact dyadic input, and a convex arc takes the
stated corner and radius. A whole circle takes its stated center and the
exact sum or difference of its radius and thickness. Compare each held
result with that exact value using `dyadic`/`rationalFloatError`; refuse R27
when one is not representable or the required half-thickness vanishes.
Never infer exactness from a small residual or from `math.Hypot`, `Atan2`,
`Sin` or `Cos`: none has an accuracy contract here. This gate keeps
`prismPayload.SectionDelta == 0` truthful, so `prismrecord.Build`'s existing
moment and extent proofs apply, and it is what lets §16.5's and §16.7's
results hold a revolve record whose own section carries no displacement
term at all. Carrying a proven nonzero
generated-section displacement through EVERY downstream reading, instead of
refusing it, is not implemented. The rejected alternative is feeding rounded offset
coordinates to `prismrecord.Build` with a zero `sectionDelta` and publishing
measurements of a more precise wall than the record denotes.

Gate order is fixed: check context, liveness, owned options and magnitude;
select the receiver family; convert and, outside the patch arm, certify
thickness; construct the requested offsets, or assemble the requested closed
ring, and certify the generated values; run `offset2d.AuditOffsetSectionBudget` on each
offset; prove the whole offset interval, the radius where an axis is in play,
and the outer/inner boundary relation; build the prism or the revolve; recheck
liveness and context; commit. A construction refusal is returned unchanged
before any body is registered. This order lets T154 observe the shared
crossing diagnostic before the interval proof could report the same pinch less
specifically.

### 16.3 The patch and prism results, and their downstream readings

The patch and prism arms return a new one-lump, watertight `BodySolid`: `Kind()` is
`BodySolid`, `IsSolid()` is true, and every edge has two adjacent faces.
The patch arm has two planar caps plus one side face per coalesced recorded
boundary segment, across the outer loop and every hole. The prism arm has
one wall face per segment of EACH result loop, plus two planar annular rims:
`N_outer + N_inner + 2` faces. Inserted corner arcs count as segments. The
result uses the new producer's `side(i,j)`, `capStart` and `capEnd` roles,
all indexing the RESULT record; no source face role is inherited. Both arms
hold an ordinary solid `prismPayload`, so its existing placement, tessellation,
surveys, clearance, boolean and stop dispatches read the result by payload
class, under their existing proof gates.

The patch arm's `Volume = A_P·t`, `Area = 2A_P + L_P·t`, and centroid is the
profile centroid lifted to the signed interval midpoint. Its `Bounds` is
the prism's swept profile box. The prism arm's `Volume = (A_outer -
A_inner)·h`; `Area = 2(A_outer - A_inner) + (L_outer + L_inner)·h`;
and its centroid is the annular section's first moment divided by its area,
lifted to the source prism's interval midpoint. `Bounds` is the OUTER
section's prism box, since the inner region is strictly contained. A
circle of radius 10 mm thickened outward by 2 mm over 10 mm height has
volume `440π mm³`, whereas its sheet area times 2 mm is `400π mm³`.

`prismrecord.Build`'s region integrals, segment lengths, `boundedAdd`/
`boundedSub`/`boundedMul`/`boundedQuotient`, point lift and extent readers
publish `Volume`, `Area`, `Centroid` and `Bounds` with their existing
outward bounds, including every source axial displacement and placement
rounding. A reading is `Exact` only when its complete value is exactly
representable with zero bound; an arc or whole circle's π contribution is
`Approximate` with the rational π enclosure, never an unbounded float
evaluation. No raw arithmetic may follow a proven bound without charging
its own rounding. A face's `Area`, `NormalAt`, edge lengths and vertex
positions follow the same prism builder's proof path. The rejected
`sheet Area × thickness` volume formula misses curvature, as the circle
fixture shows.

### 16.4 Reverse Normal and tapered extrude

`ThickenPositive` and `ThickenNegative` refer to the orientation §2.3
already publishes; `ThickenCentered` is independent of that orientation.
The side option names where material grows, not the result skin's outward
normal: the source wall can become the new solid's inner wall, wound in the
opposite sense.
Reverse Normal therefore does not gate this feature. When designed, Reverse
Normal should consume a sheet and rebuild it with every face normal and
loop/coedge traversal reversed, preserving positions, `Area` and `Bounds`
and their bounds; it must leave a solid receiver unsupported. It needs a
payload replay rule for each sheet family and a fresh proof that every
downstream orientation reader sees the reversal. §1.4 records why no increment
takes it up: no shipped operation's result turns on a side its caller cannot
already name.

This fixed-distance section construction is not a tapered extrude.
A taper needs an offset for EVERY axial level and a proof that no two
intermediate sections or their ruled walls cross, including a proof for
computed taper angles and their bounds. Certifying one endpoint section with
`offset2d.OffsetProfile` proves none of those statements. `Thicken` takes no
taper method; `agent-docs/modify-design.md` Part D owns the tapered extrude.

### 16.5 The revolve sheet

**A surface of revolution's own normal lies in its meridian half-plane, so
offsetting the meridian IS offsetting the surface.** There is no second,
three-dimensional offset to state: the revolve of `P ⊕ t` is the outward
offset of the revolve of `P`, point for point, and §16.2's section offset is
the whole of the construction. What the sweep adds is one proof the section
offset cannot see — that the offset family never reaches the axis — and §16.1
names it as the radial-axis half of this arm's missing proof.

**The admitted sub-class**, as an exact predicate. The receiver is a live
`BodySheet` holding a `revolvePayload` with `surfaceResult == true` and no
`profile.Holes`, and every one of the following holds:

- the payload's `axisFrame` carries `aUBound`, `aVBound`, `dUBound` and
  `dVBound` all exactly zero, and `(dU, dV)` is exactly `(1,0)`, `(-1,0)`,
  `(0,1)` or `(0,-1)`;
- the meridian is §16.2's own section class — every coalesced walk a `LineSeg`
  parallel to recorded U or V with right-angle corners and bit-equal adjacent
  joins, or one whole CCW `CircleSeg`;
- the thickness converts to millimetres with zero displacement, and a centered
  call's half-thickness is itself exactly representable;
- every offset the request needs passes §16.2's exact-generation gate, its own
  `offset2d.AuditOffsetSectionBudget`, the crossing and nesting audits over the
  assembled annulus, and §16.2's whole-interval scan;
- the whole swept family's least radius from the axis is proven strictly
  positive.

**The construction** takes §16.2's offsets unchanged: `Q+ = P ⊕ t` positive,
`Q- = P ⊖ t` negative, both at `t/2` centered, and the result's section is
`Q+ ∖ P`, `P ∖ Q-` or `Q+ ∖ Q-` with the inner loop reversed into the hole walk
by `offset2d.ReverseLoopRecordContext` — the identical annulus `prismshell.BuildTube`
assembles for a prism. That section then goes to `revolveplan.Build` under
a `revolvePayload` whose `phi0`, `phi1`, `full`, `den`, `frame` and `xform` are
the sheet's own, unchanged, and whose `surfaceResult` is false. No level, no
angle and no placement moves, so a `Thicken` of a quarter-turn sheet spins
exactly the quarter turn the sheet spun.

**The axis is re-resolved against the annulus rather than inherited.** An
`axisFrame` carries four region integrals (`regionSnapAllow`), a radial
admission charge and an axial envelope, and every one of them is proven over
the region it was resolved for. The region changed, so `revolveplan.ResolveAxisSide` runs
again over the annulus, handed the sheet's own anchor and direction back
unchanged — the axis itself is never re-derived, only its region-dependent
charges. A side it cannot decide is R43; the radial proof below means a
decided side is always the sheet's own.

**The radial proof.** Write `ρ(u, v) = (v − aV)·dU − (u − aU)·dV`, the
identical formula `axisFrame.toAxis` evaluates. On the admitted axis class
every product in it is by `0` or `±1`, so the coordinate the gate decides on is
the coordinate the built wall carries, with no rounding between them. `ρ` is
affine in `(u, v)`, so its minimum over an exact box sits at a corner, and
§16.2's interval scan already builds one exact box per moving piece enclosing
that piece over every `τ` in `[0, t]`. Four exact rational comparisons per box
decide the least radius the whole swept family reaches; refuse R43 unless every
one of them is strictly positive, naming the least radius found. At `τ = 0` the
boxes ARE the source meridian's own walks, so one scan certifies the source
section, the requested offset and every offset between them — the same
whole-interval statement §16.2 makes about contact, over the same pieces, with
no second enumeration.

**Why that settles the fold §16.1 names.** A swept offset folds in exactly two
directions and each has its own proof. In the MERIDIAN direction it folds where
a circular walk's offset radius reaches zero — `offsetRadius` refuses that as a
dropped feature (S11a) — and where two non-adjacent walks meet, which §16.2's
interval scan refuses. In the HOOP direction the principal radius of curvature
at a point is the distance along that point's own normal to the axis, so the
offset folds exactly where the offset reaches `ρ = 0`; the radial proof IS the
hoop curvature proof, stated as a positive-radius comparison rather than as a
curvature. No transcendental enters either half, which is what lets both be
decided rather than measured.

**Refusals, each typed and named.** A receiver outside the sub-class above —
`surfaceResult == false`, a holed meridian, or a meridian outside §16.2's
section class — is R24. A thickness or a generated coordinate that does not
land exactly is R27. A dropped feature, a failed join, a crossing, a contact,
lost nesting or an undecided audit is R26. An axis not stated exactly along a
recorded plane axis, a least radius not proven strictly positive, and an
undecided axis side for the annulus are R43.

**What the result publishes.** `Kind()` is `BodySolid` and `IsSolid()` is true.

| Reading | Value and where its bound comes from |
|---|---|
| faces | one wall per segment of EACH result loop, plus two planar cap faces when the source sweep is partial and none when it is full. An inserted corner arc counts as a segment and sweeps a `Torus`; a line parallel to the axis a `Cylinder` and one perpendicular a `Plane` |
| lumps and shells | one lump. A full revolution puts the hole loop's own closed wall set in a second, VOID shell of that lump — the toroidal cavity the annulus sweeps — while a partial sweep's two caps join both loops into one shell |
| `Volume` | `boundedMul(q, sweep)`, Pappus's second theorem over the annulus's own `∫ρ dA`, plus `revolvemass.AdmitVolumeCharge`. Its bound composes the region integral's own bound, `regionSnapAllow.first`, the sweep's own `sweepDenotation` width, and `boundedMul`'s product charge. The snap term is zero wherever the annulus's least radius clears the re-resolved frame's own `snapTol`, and positive where it does not — the radial gate proves that radius STRICTLY positive, which is a weaker statement than clearing the snap band, so the charge is carried rather than argued away |
| `Area` | `boundedAdd` over each wall's `boundedMul(walkAxisMoment, sweep)`, plus both cap faces' own area and bound for a partial sweep. A circular wall's moment carries `circularAxisMomentTotal`'s rational enclosure and a straight wall's its mean-radius composition |
| `Centroid` | `boundedDiv(mzr, q)` along the axis, plus the in-plane radial term for a partial sweep, `math.Min`-ed against `revolvemass`'s `centroidGeometryBound` and then charged `revolvemass.AdmitBandCharge` |
| `Bounds` | `revolveplan.Bounds` verbatim, charging the frame lift and the accumulated placement the sheet's own extent reading already charged |

No bound in that table is new, because no geometry is: the annulus is an
ordinary recorded section and `revolveplan.Build` builds it by the path it
already proves. The readings that change are `Volume` and `Centroid`, which
answered `ErrNotSolid` on the sheet and answer a measurement here. A 10 mm ×
10 mm meridian rectangle at `r ∈ [10, 20]` spun a full turn as a surface and
thickened inward 2 mm has `Volume` enclosing `1920π mm³`; the same sheet is
T158's fixture.

### 16.6 The chain ribbon

**An open walk has no interior to erode, so a ribbon needs no open-walk
offset.** §16.1 names `offset2d.OffsetProfile`'s closed `momentinput.Profile` contract as what
a ribbon lacks, and the reduction that lands is to stop asking for an offset at
all: what a thickened ribbon sweeps is ONE closed section, assembled in closed
form from pieces the same corner rule already decides. The section is the
walk's right-hand copy walked forward, one cap line at the walk's far end, the
left-hand copy walked backward, and one cap line at its near end.

**The admitted sub-class**, as an exact predicate. The receiver is a live
`BodySheet` holding a `chainPayload` with exactly one `ChainRecord`,
`sectionDelta == 0` and a proven positive sweep height, whose coalesced walks
are every one an axis-parallel `LineSeg` with zero endpoint bounds, whose
interior junctions agree bit for bit, and whose interior corners are all right
angles. The thickness gate is §16.2's, unchanged.

**Which copy is which side.** `ThickenPositive` offsets the RIGHT-hand copy and
leaves the left copy the recorded walk, `ThickenNegative` swaps them, and
`ThickenCentered` offsets both by `t/2`. The right-hand side is Table G's
`T × N`, which is the ribbon's own positive side, so the option means on a
ribbon what it means on every other receiver. That emission order also makes
the assembled loop counter-clockwise by construction rather than by a check:
for a walk running `+U` in a right-handed frame the right copy sits at `−V` and
the left at `+V`, and the four corners in emission order are `(start, −)`,
`(end, −)`, `(end, +)`, `(start, +)`.

**The corner rule is the closed one, per corner.** An interior corner inserts a
radius-`τ` arc about the corner point on the side the walk turns AWAY from and
miters on the side it turns toward — `sign(cross) == −s` of
`agent-docs/modify-design.md` §7, with `s = −1` naming the right copy and `s = +1`
the left. That rule never consulted a loop's closure, so an open walk needs no
restatement of it; what the closed case reads at a wraparound junction, the
open case simply has no junction for.

**The whole-interval proof.** Every coordinate of every assembled piece is a
recorded walk coordinate plus an INTEGER multiple of `τ`: an offset endpoint
takes one axis normal, a miter the sum of two perpendicular ones, a cap's two
ends one normal each, and a corner arc's radius IS `τ`. The ring is therefore
affine in `τ` and §16.2's scan reads it with no change, "adjacent" meaning
consecutive in the ring. One reading of it is specific to a ribbon and is
stated here: at `τ = 0` the ring collapses onto the doubled walk and every
opposite pair coincides, which is a root of the pair's own contact polynomial
AT zero and nowhere else — the scan counts roots in `(0, t]` and tests each
line-line event root for `root > 0`, so the degenerate start is excluded by the
interval the proof is stated over, while any LATER coincidence is a genuine
pinch and refuses. The zero-length leg behaves the same way: a cap's own length
is `(k_R + k_L)·τ` and vanishes only at zero, while a walk the corner joins
consume vanishes inside the interval and refuses there.

**The exact-generation gate.** Each moving point is evaluated at `τ = t` over
`big.Rat` and the held `float64` is required to equal it exactly through
`rationalFloatError`, corner centres included; a coordinate that does not land
exactly is R27, and so is a generated piece of zero length. The gate reads the
construction's OWN output rather than comparing two constructions, because
there is no second construction to compare against — which is also why this arm
runs no `offset2d.AuditOffsetSectionBudget`: that audit compares an offset section to
its source section, and a ribbon has no source section.

**The endpoint audit.** `sectionaudit.Crossing` over the assembled loop's segment
entries refuses a crossing, a tangency or a shared boundary point at the
requested thickness — R26. Nesting is vacuous: the section is one loop.

**The build** is `prismrecord.Build` over a `prismPayload` holding the assembled
section beside the ribbon's own `frame`, `z0`, `z1`, `z0Delta`, `z1Delta` and
`xform`. No level moves, so the solid occupies the ribbon's own interval.

**Refusals, each typed and named.** A `chainPayload` holding more than one
recorded walk, or a nonzero `sectionDelta`, and a walk outside the class above
are R44 — a trimmed ribbon carries a section displacement the exact-generation
gate cannot hold, and a trimmed ribbon is the one `chainPayload` that holds
more than one walk (`agent-docs/surface-intersection-design.md` §3.4). A contact
inside the interval is R26, a rounded generated coordinate R27, a non-positive
sweep height R27.

**What the result publishes.** `Kind()` is `BodySolid`, `IsSolid()` is true,
one lump, and `N + 2` faces for an `N`-segment assembled section: one wall per
segment plus the two planar caps. `Volume = A·h`, `Area = 2A + L·h`, the
centroid is the section centroid lifted to the interval midpoint and `Bounds`
is the swept section box — every one `prismrecord.Build`'s own reading under its
existing bound origins: the region integrals' own bounds, both axial
displacements, the frame lift and the accumulated placement rounding. A section
with no corner arc publishes `Exact` readings; one with a corner arc publishes
`Approximate` carrying the rational π enclosure. A 40 mm straight ribbon over
10 mm thickened 2 mm has `Volume` 800 mm³ `Exact` and `Area` 1000 mm² `Exact`
(T162); the same walk bent into an L and thickened 2 mm on its outside has
`Volume` enclosing `1400 + 10π mm³` and on its inside exactly `1360 mm³`
(T163), the quarter-disc and the mitred quarter-square the two corner rules
produce.

### 16.7 The chain revolve shell

**This arm is §16.6's section under §16.5's sweep**, and it states nothing of
its own beyond the two. The receiver is a live `BodySheet` holding a
`chainRevolvePayload` whose `chain` is §16.6's walk class and whose `ax` is
§16.5's axis class. The construction assembles §16.6's closed ring as the
meridian section, runs §16.5's radial gate over the same moving pieces and the
same boxes, re-resolves the axis against the assembled section, and builds
through `revolveplan.Build` over a `revolvePayload` carrying that section
beside the shell's own `phi0`, `phi1`, `full`, `den`, `frame` and `xform`, with
`surfaceResult` false.

**A free end ON the axis is R43, and that is the one thing this arm refuses
that §13.3 admits.** A pole's incident walk leaves the axis, so the assembled
ring touches the axis at that one point with two off-axis pieces meeting there
— a pinched meridian. `agent-docs/evaluator-design.md` §6 admits an on-axis junction
only where one incident end is a swept wall and the other an axis line, and
that rule is stated for a RECORDED profile rather than for a section this arm
generated. The strict `ρ > 0` requirement therefore refuses the pole, naming
the least radius it found, instead of building a section no axis-incidence
audit has cleared. Admitting it needs that audit restated for a generated
section, which is not implemented.

**What the result publishes** is §16.5's table over ONE loop rather than two:
one wall per assembled section segment, two planar cap faces when the sweep is
partial and none when it is full, one lump with one shell, and the same
Pappus volume, swept-moment area, axial centroid and `revolveplan.Bounds`
box, each under the same bound origins. A 40 mm meridian at `r = 10` spun a
full turn and thickened outward 2 mm has `Volume` enclosing `1760π mm³`
(T165).

### 16.8 What still refuses, and what each family is missing

**A one-span sweep sheet thickens through its analytic reduction.** A straight
span passes its reduced `prismPayload` to §16.2's offset construction; an arc
passes its reduced `revolvePayload` to §16.5's construction and radial gate.
The built solid keeps the new section and the original path in a `sweepPayload`.
`sweeprecord.FinishStraight` or `sweeprecord.FinishArc` prefixes every wall role with
`side(0,...)`; the arc arm also restores path-order cap roles when its axis was
reversed. A placed replay re-evaluates the new section through the same span.
The reduction's own section, offset, axis, measurement and mesh refusals apply
unchanged. A COMPOSITE profile-fed sheet (two or more spans, one authenticated
profile without holes, zero section displacement, identity placement) thickens
through one generated section instead of offsetting the sheet. `SectionOf`
offsets the profile exactly as §16.2 does and forms §16.2's annulus (`Q+ ∖ P`,
`P ∖ Q-` or `Q+ ∖ Q-` by side), which goes through `sweeprecord.BuildComposite`
along the original path. First, §16.5's radial gate runs once per arc span on
that span's plane-local axis: an offset that touches or crosses the axis refuses
with `ErrUnsupported` ("reaches the revolve axis"), exactly as the one-span arc
sheet does. Then each span's own existence gates rerun on the annulus, the
transported frames must still be exact, and `compositesweep`'s separation
audit reruns over the thickened spans. No offset join is trusted: a thickness
at which the section folds at a join fails a span gate or the audit, and the
sheet stays live. A one-sided outward offset rounds a convex corner with an
arc, so the section may carry arc segments; the volume is the annulus area
times the swept length (Pappus on each arc span). A holed profile, a closed or
circle path, a nonzero section displacement and a placed sheet keep R24.

**A composite chain-sweep sheet thickens through one generated section.**
The receiver is `agent-docs/sweep-design.md` §15.8's unplaced composite
`chainSweepPayload` with one authenticated source walk in §16.6's class:
axis-parallel lines with right-angle corners. Any other walk, a slanted line
included, refuses R44 with "the open walk is not axis-parallel". Every span
must have zero section displacement and identity placement, and the path must
pass that section's path gate again. All three thickness sides use §16.2's exact millimetre and
half-thickness gates. §16.6's `RibbonProfile` builds one closed section from
the source walk and checks every generated coordinate, endpoint crossing and
intermediate offset. For every arc span, the span's own exact plane-local
axis feeds §16.5's radial interval gate, which proves a positive least radius
for the whole moving section about that axis. This prevents an offset hoop
from folding. An axis that is not parallel to a recorded plane axis, or that
carries a coordinate bound, refuses.

The ONE generated section goes through `sweeprecord.BuildComposite`, which
builds a prism or partial revolve per span, pairs their join caps by
section-segment index, audits the closed topology and the span separation, and
adds their bounded volume, area, centroid and box. Each span's existence gates
and the separation audit rerun on the thickened section, so no offset join is
trusted without its own proof. A placed replay uses the generated solid
`sweepPayload`; `MassProperties` sums its certified span moments, and its
composite mesh supplies the occupied-volume proof at `VerifyAll`.

For the radial line/half-circle sheet of a source `(0,0)`–`(w,0)`, a +Z line of
length `L` and radius `R`, and thickness `t`, the solid's volume is
`t[wL+π(Rw−w²/2)]`, and its area is
`2wt+2L(w+t)+π[(2R−w)t+2Rw−w²]`. It has two end caps and four walls per
span. In general the volume is the section area times the path length its
centroid travels on each span (Pappus on each arc span). A chain sweep outside
§15.8 and the one-arc class below remains R24; nonrepresentable generated
coordinates remain R27. The source sheet retires only after the whole build
succeeds.

**A one-arc chain-sweep sheet thickens through its chain `Revolve` reduction.**
The receiver has one `ArcThrough` span and one authenticated open chain, with
no composite spans. Pass its reduced `chainRevolvePayload` through §16.7's
`RibbonProfile`, exact radial-axis gate and solid Revolve build. A path-derived
axis with a nonzero coordinate or direction bound keeps §16.7's refusal; a
mesh of the source sheet does not certify an offset axis.

The built solid publishes the closed generated section as a one-arc
`sweepPayload`, because its old open-chain payload cannot denote the new
material region. Its zero-height prism witness uses the built section and
placement. Prefix each wall role with span zero, and restore path-order cap
roles when the reduced sweep occupies a negative-to-zero angle interval.
The solid then uses the existing one-arc Sweep volume, area, placement and
occupied-volume mesh proofs. A refusal leaves the source sheet live.

**A loft sheet is staged behind a variable-section offset.** A loft holds two
recorded sections on two frames and rules a chorded wall between them, so there
is no single section to offset. Offsetting one means an offset at EVERY station
plus a proof that no two intermediate offset sections or their ruled walls
cross — the identical statement §16.4 refuses for `Taper`, and certifying
one endpoint section proves none of it. A curved pairing's own
`loftPayload.SectionDelta` is nonzero besides, so §16.2's exact-generation gate
cannot hold for it at all.

**A stitched sheet, a `PatchEdges` result and an `Unstitch` result are staged
behind the general surface offset.** Each holds a FACE SET, and a stitch a weld
plan; none holds a recorded generator to offset. Thickening one is the generic
surface offset §16.1 rejects, plus a join rule at every weld — a round on a
convex weld and a miter on a concave one, decided in 3D rather than in one
section plane. §17.1's own R37 row names the first; no design in this
tree states the second.

None of the three is permanent. Each names real geometry and each waits on a
capability this tree could state rather than on a different operation, which is
why each is `ErrUnsupported` under Table R's own staged reading rather than
under §1.3's permanent one.

## 17. Offset

### 17.1 Entry point, side and receivers

```go
func Offset(b *Body, distance units.Value) *OffsetCommand
func (c *OffsetCommand) Side(side OffsetSide) *OffsetCommand
func (c *OffsetCommand) Do(ctx context.Context) (*Body, error)

type OffsetSide int
const (
    OffsetPositive OffsetSide = iota // default: along each source face's positive normal
    OffsetNegative                   // opposite the positive normal
)
```

**`Offset` returns a second sheet whose every face lies at the stated normal
distance from the source face it came from.** `distance` is a strictly positive
`units.Value` of kind Length, and its sign never chooses a side, exactly as
`Thicken`'s thickness does not (§16.1). `Side` is a method,
admits exactly the two values above, and the last call wins as
`Thicken`'s `Side` does. There is no centered value: an offset publishes one
surface, and two surfaces are two calls. A value outside the two is
`ErrDegenerate` naming `Side`, as is a nil context given to `Do`; a cancelled context returns `ctx.Err()` unchanged
before commit.

**The receiver stays LIVE.** Offset depends on its source and consumes nothing:
the offset sheet and the sheet it came from are the pair a caller measures a
clearance between, stitches into a closed boundary, or thickens separately, and
retiring the source would put a `Copy` in front of each of those. The
result registers under a new producer identity on the non-consuming terms
`Copy` already takes (`agent-docs/api-design.md` §6). That is
the one contract difference from `Thicken`, which consumes.

The source sheet's positive side is §2.3's built orientation, read exactly as
§16.1 reads it: a `PatchProfile` sheet's is its sketch plane's normal, and a
surface-extruded profile-fed prism sheet's is the profile region's exterior on
EVERY loop wall. So `OffsetPositive` grows a prism sheet's section and
`OffsetNegative` erodes it, and the two never need a reversal of the source to
be named (§1.4).

The admitted receivers are §16.1's two, for §16.1's own reason: an offset needs
one recorded generator and a closed-form rule that carries it a stated distance.

| Sheet family and payload | Result at the call | Deciding record or missing proof |
|---|---|---|
| `PatchProfile`, `patchPayload` | admitted | the offset of a planar face along its own normal is that face translated, so §17.2's patch arm is a rigid motion over the unchanged recorded profile |
| profile-fed prism sheet, `prismPayload` with `surfaceResult == true` | admitted under §17.2's gates | one outer loop, no holes; either all `LineSeg` walks parallel to recorded U or V, or one whole `CircleSeg`; `sectionDelta == 0` |
| every other sheet family — revolve, sweep, loft, stitched, chain ribbon, chain revolve shell, `PatchEdges`, `Unstitch` | R37 | an offset publishes ONE surface at a stated normal distance, and this evaluator has that construction for a closed recorded section alone. §16.6's ribbon reaches its own result by assembling a CLOSED ring rather than by offsetting an open walk, so neither chain-fed family states an offset surface at all; a revolve or sweep meridian's own offset surface is not stated; and §16.8 states what the loft, stitched, `PatchEdges` and `Unstitch` families are missing for either operation |
| a `BodySolid` receiver | R37 | a solid encloses material, so offsetting its skin states nothing about the region; `Shell` is the operation that offsets a solid's section, and `agent-docs/modify-design.md` §8 owns it |

### 17.2 Construction and refusal

**The patch arm is a translation, and it mints no geometry.** The result is the
receiver's `patchPayload` under the composed motion that translates it by
`±d·N` in the recorded patch frame, `N` the frame's own normal — the identical
rebuild `Copy` performs, charging the identical placement rounding. The
recorded profile, its frame axes and every plane-local coordinate are the
source's, unchanged: a planar region carried along its own normal is congruent
to itself, so no boundary is regenerated, no corner is minted and no offset
audit has anything to run on. The millimetre conversion's own displacement is
charged into the translation before the composition, as §16.2 charges it into a
patch's prism levels. A conversion or composition this evaluator cannot carry
is R39.

This arm therefore adds no proof the evaluator does not already run, and a
caller can spell it today as `Copy` under a translation built by hand.
The entry point exists so that the direction comes from the sheet's own
recorded normal rather than from the caller's arithmetic, and so that one
operation covers both admitted families under one refusal set.

**The prism arm is §16.2's offset without the annulus.** Write `P` for the
receiver's recorded hole-free section. `OffsetPositive` requests `Q = P ⊕ d`
and `OffsetNegative` requests `Q = P ⊖ d`. The result is a prism sheet over the
source's own sweep: the same `frame`, the same `z0`/`z1` with the same
`z0Delta`/`z1Delta`, the same accumulated placement, `surfaceResult` true, and
`Q` as the section. A convex outside corner grows a radius-`d` arc and a
concave inside corner miters, as `agent-docs/modify-design.md` §8 states.
`offset2d.OffsetProfile` supplies `Q` and `offset2d.AuditOffsetSectionBudget`
checks it, exactly as §16.2 has them supply and check each of Thicken's
requested sections, and the certification of the whole offset interval
`0 < τ ≤ d` runs unchanged for §16.2's own reason: an endpoint that looks
simple cannot prove an earlier offset did not pinch and change which boundary
the construction denotes.

**Two of Thicken's proofs do not apply, and naming which is the whole of the
difference.** The source-and-offset disjointness-and-nesting audit §16.2 runs
before building an annulus has nothing here to run on — the result holds ONE
region, bounded by `Q` alone, and denotes nothing whatever about `P`, so no
nesting relation is published and none is needed. The result is likewise not an
outer region less an inner one, so `offset2d.ReverseLoopRecordContext` and
`prismshell.BuildTube` are not on this path. Everything else §16.2 states — the
exact-generation gate below, the offset audit, the interval certification and
the refusal set — is this arm's unchanged.

**The exact-generation gate is §16.2's, and it is what keeps
`sectionDelta == 0` truthful.** The distance must convert to millimetres with
zero displacement, every source line endpoint must resolve with zero bound, and
every generated plane-local endpoint, center and radius must equal its
closed-form value as a binary rational, compared with `dyadic`/
`rationalFloatError`. The U/V normal is selected by the nonzero coordinate
directly; a miter is solved over the exact dyadic input; a convex corner takes
the stated corner point and radius `d`; a whole circle takes its stated center
and the exact sum or difference of its radius and `d`. Never infer exactness
from a small residual or from `math.Hypot`, `Atan2`, `Sin` or `Cos`: none has
an accuracy contract here. A generated value that is not representable is R39.
Because the gate holds, the result carries `sectionDelta == 0`, so
`prismrecord.Build`'s existing moment and extent proofs apply to the offset
section as they do to a recorded one, and no reading describes a more precise
wall than the record denotes.

**A dropped feature, a failed miter, a crossing, a tangency, a shared boundary
point, a lost orientation or an undecided comparison is R38**, on §16.2's own
wording: a 4 mm-wide neck eroded by 3 mm crosses its own offset walls although
every source segment is valid, and an erosion at or past the section's inradius
drops a loop outright. A scale-anchored contact floor may refuse more inputs; a
gap above that floor is never the proof of separation. Only the closed-form
segment-pair decisions on decad's OWN synthesized section permit construction.
`internal/offset2d/profile_offset.go`'s header owns that distinction, and it is why a closed-form
decision on the offset is admissible where a residual against a handed-in curve
would not be: `CLAUDE.md`'s reject-only rule governs what `sketch` hands over,
and this section is decad's own construction proven in closed form.

Gate order is fixed: check context, liveness, owned options and magnitude;
select the receiver family; for a prism, convert and certify the distance;
construct the requested offset and certify its generated values; run
`offset2d.AuditOffsetSectionBudget`; prove the whole offset interval; build the sheet;
recheck liveness and context; commit. A construction refusal is returned
unchanged before any body is registered, and the receiver stays live in a
refusal exactly as it does on success.

### 17.3 Result and downstream readings

**Both arms return a `BodySheet`.** The patch arm returns a one-face sheet with
one free edge per coalesced recorded boundary walk — the source's own face and
edge counts. The prism arm returns a prism sheet with one wall face per segment
of `Q` and both rims free, inserted corner arcs counted as segments: `N_Q`
faces and `2·N_Q` free edges for a single loop, and no cap. Roles are the new
producer's `side(i, j)` indexing the RESULT record; no source face role is
inherited (`agent-docs/modify-design.md` §9), so a caller re-selects by geometric
predicate as it already must after a Fillet.

Both arms hold an ordinary payload of a class this evaluator already
dispatches — `patchPayload` and a `surfaceResult` `prismPayload` — so §8's
measurement rows, §9's `Verify` questions, §10's mesh and export, §11's Table X
rows and §16's own `Thicken` admission all read the result by payload class
under their existing gates. No row of any of them is amended.

Where each reading and each bound comes from:

| Reading | Value | Bound |
|---|---|---|
| `Area`, patch arm | the source's, unchanged | the source's, unchanged: the recorded profile and its region integral are the same ones, and a rigid motion moves no area |
| `Bounds`, patch arm | the recorded boundary's box under the composed motion | the frame and placement rounding `prismrecord.Bounds` already charges, as `Copy` charges it |
| `Area`, prism arm | `prismrecord.Build`'s wall sum over `Q`, the omitted caps subtracted as §4.3 states | the perimeter and height terms that builder already composes; the section term is zero by §17.2's gate |
| `Bounds`, prism arm | `internal/prismrecord/extent.go`'s reading over `Q` | the source's `z0Delta`/`z1Delta` unchanged, plus the frame and placement rounding |
| `Volume`, `Centroid` | `ErrNotSolid`, both arms | — §8, by kind, not by soundness |

A zero bound is a positive claim of exactness and is published only where the
complete value is exactly representable. An offset whole circle's perimeter
carries the rational π enclosure and reads `Approximate`, never an unbounded
float evaluation, and no raw arithmetic follows a proven bound without charging
its own rounding.

**A second offset of an offset result is admitted for the whole circle alone.**
The result passes §17.1's family gate — it is a `surfaceResult` prism sheet
with `sectionDelta == 0` and no hole — and then meets the section-shape gate:
an offset circle is again one whole `CircleSeg` and offsets again, while an
offset rectilinear loop carries corner arcs and is no longer the axis-parallel
line class, so it is R37. The identical reading decides `Thicken` on an offset
result, through §16.1's own gate rather than a second rule.
