# Helix Design

`Coil` builds one solid by moving a closed planar profile along a
screw motion about an axis that lies in the profile's own plane: the section
turns about the axis and slides along it at a stated pitch, staying in the
axis plane throughout. A thread cutter, a spring and a coil are this one
build. This document owns the entry point, the screw-motion frame, the
refusals, the construction, the result's topology, the four readings and
their closed forms, downstream coverage, the thread use case and the tests that
pin them.

Companion contracts stay authoritative for their own areas:

- `agent-docs/api-design.md` owns the public model and the sketch-profile seam;
- `agent-docs/evaluator-design.md` §6 owns `Revolve`, whose axis vocabulary,
  in-plane axis resolution and side gate this build reuses;
- `agent-docs/sweep-design.md` owns `Path` and normal-section `Sweep` (§12
  states how the helical operations differ);
- `agent-docs/loft-design.md` §5–§6 own the held-triangle shell model and the
  crossing audit this build reuses;
- `agent-docs/faceted-vertex-bounds-design.md` owns the per-vertex bound model the
  held shell publishes;
- `agent-docs/tessellation-design.md` owns mesh proofs and boolean admission;
- `agent-docs/verification-design.md` owns report meaning and the tolerance gate.

Five tables are normative:

| Table | States | Section |
|---|---|---|
| **CP** | the screw motion and the section frame | §3 |
| **CS** | what refuses a coil, and its sentinel | §4 |
| **CB** | the result's topology, faces and roles | §6 |
| **CM** | the four readings, their closed forms and bounds | §7 |
| **CD** | downstream coverage | §8 |

Question router (navigation, not authority):

| Your question | Section |
|---|---|
| What does `Coil` take, and what do pitch, turns and hand mean | §2 |
| Why the section stays in the axis plane, not normal to the helix | §3 |
| Which inputs refuse, with which sentinel, in which order | §4 |
| How the held shell is built, and what every vertex's bound is | §5 |
| What faces, edges and vertices the body has | §6 |
| What `Volume`, `Area`, `Centroid` and `Bounds` read, and how tight | §7 |
| What `Verify`, `Tessellate`, booleans, `Transform` and STEP do | §8 |
| How to cut an external or internal thread, and what it measures | §9 |
| What `Coil` delivers, layer by layer, and what is not implemented | §11 |
| How Coil differs from a helical Sweep | §12 |

## 1. Scope

The admitted operation has one closed planar profile, one axis in the
profile's plane, a positive pitch and a positive number of turns. The build
admits:

- a profile whose every segment, on the outer loop and on every hole, is a
  whole `LineSeg`, a whole `ArcSeg` or a whole `CircleSeg`, the circle a
  loop on its own;
- an axis stated as `SketchLine`, `ConstructionAxis` or `EdgeAxis`, resolved
  into the sketch plane exactly as `Revolve` resolves it;
- any positive finite pitch and any positive finite turn count, whole or
  fractional;
- a right-hand coil by default, a left-hand coil through `LeftHand()`;
- a solid result only.

The build refuses, with Table CS, a profile that touches or crosses the
axis, a profile wider along the axis than one pitch when the coil makes one
turn or more, a free-form, elliptical or trimmed profile segment,
`SurfaceResult`, and a station count past the fixed cap.

Outside this design, not implemented:

- a section carried normal to the helix, specified for `Sweep` in
  `agent-docs/sweep-design.md` §18;
- a variable pitch, a conical (tapered) helix and a spring's closed or ground
  end: each is a later boolean or a later build, never a parameter of this one;
- a thread's lead-in chamfer, which `Thread` adds (`agent-docs/thread-design.md`), not `Coil`;
- `CoilChain` (an open sketch chain swept into a helicoidal sheet);
- modify operations on a coil.

`Revolve` remains the operation for a zero pitch. `Coil` refuses a zero
pitch (CS4) rather than reducing to it.

## 2. Public API

```go
// Coil moves the closed profile p of sketch s along the screw motion about
// axis: turns full rotations about the axis, right-handed about the axis
// direction, advancing pitch along that direction per rotation. The axis
// MUST lie in the sketch plane, and the profile MUST lie strictly on one
// side of it. The section stays in the axis plane throughout, so a thread
// profile drawn beside the axis cuts the thread it draws.
func Coil(
    doc *Document,
    s *sketch.Sketch,
    p *sketch.Profile,
    axis Axis,
    pitch units.Value,
    turns units.Value,
) *CoilCommand

// Do builds the coil (agent-docs/command-api-design.md §3).
func (c *CoilCommand) Do(ctx context.Context) (*Body, error)

// LeftHand turns the section left-handed about the axis direction while
// it advances along it. The default is right-handed.
func (c *CoilCommand) LeftHand() *CoilCommand
```

| Parameter | Kind | Meaning |
|---|---|---|
| `axis` | `Axis` | `SketchLine`, `ConstructionAxis` or `EdgeAxis` — `Revolve`'s own sealed vocabulary (`revolve.go`), resolved into the sketch plane by `axisInPlane` (`revolve.go`). The axis direction fixes the advance direction |
| `pitch` | `units.Length`, finite, `> 0` | the axial advance per full turn |
| `turns` | `units.Dimensionless` (`units.Scalar`), finite, `> 0` | the number of full turns; the total angle is `Θ = 2π·turns` |
| `CoilCommand.LeftHand()` | method, a repeat is the same as one call | reverses the rotation sense; the advance direction is unchanged |

Stating the extent in turns rather than in height keeps the angular extent
a RATIONAL multiple of a turn: `turns` is a float, so `Θ/2π` is exact, and
the height `pitch·turns` is an exact rational product. A thread of length
`L` at pitch `p` passes `units.Scalar(L/p)`; the body then denotes
`turns` as the float the caller passed, and the height it denotes is
`pitch × that float`, never `L` itself. The executable example states this
in its comment.

A profile beside a `SketchLine` axis is the common thread case: the sketch
holds the V or trapezoid groove profile and a construction line for the
axis. Both pass through the unchanged sketch seam, and the seam's own
sentinel wins before any axis geometry is read.

## 3. Table CP — the screw motion and the section frame

Resolve the axis into the sketch plane as `Revolve` does: `axisInPlane`
gives a plane-local point `a = (aU, aV)` and a unit direction
`d = (dU, dV)`, each with the rounding bound `revolveaxis.AxisInPlane`
proves. Let `n` be the world unit vector along `d` (lifted through the
plane frame), `e_r` the world unit vector along the plane-local normal
`(−dV, dU)` or its negation — the sign that puts the profile on the
POSITIVE side, decided by `revolveaxis.ResolveSide` — and `e_t = n × e_r`.
`e_t` is the plane's own normal or its negation, decided by an exact sign.
Let `C` be the world point of `a`.

Every profile point has plane-local axis coordinates `(ρ, ζ)`: `ρ` its
signed distance from the axis along `e_r`, `ζ` its coordinate along `n`,
each a bounded reading charging the axis frame's own bound exactly as
`Revolve`'s radial and axial readings do.

Write `k = pitch / 2π`, `Θ = 2π·turns`, and `σ = +1` for a right-hand coil
and `−1` under `LeftHand()`. The screw motion is

```text
Φ(ρ, ζ, θ) = C + ρ·(cos θ · e_r + σ·sin θ · e_t) + (ζ + k·θ) · n,   θ ∈ [0, Θ]
```

| CP | Rule |
|---|---|
| **CP1** | The section at angle `θ` is the recorded profile under the rigid motion `Φ(·, ·, θ)`: a rotation by `σθ` about the axis followed by a slide `kθ` along it. It lies in the plane through `C + kθ·n` spanned by `n` and `cos θ·e_r + σ sin θ·e_t`, which CONTAINS the axis. |
| **CP2** | The section at `θ = 0` is the recorded profile in its own plane, exactly: `Φ(ρ, ζ, 0)` is the recorded lift. The start cap is the recorded region. |
| **CP3** | No Frenet and no rotation-minimizing frame is used. The section is never normal to the helix; the helix tangent makes the lead angle `atan(k / ρ)` with the section plane at radius `ρ`. |
| **CP4** | The map `Φ` has Jacobian determinant of magnitude `ρ`, the same as a revolve's. Every closed form in Table CM is a revolve's with `Θ` for the sweep angle plus the slide's own term. |
| **CP5** | `Φ` is injective on `Ω × [0, Θ]` whenever `ρ > 0` on `Ω` and either `turns < 1` or the profile's axial extent `H = max ζ − min ζ` is below `pitch`. Proof: `Φ(ρ,ζ,θ) = Φ(ρ',ζ',θ')` projects onto the plane normal to `n` as `ρ·e(θ) = ρ'·e(θ')` with both radii positive, so `ρ = ρ'` and `θ' = θ + 2πm`; the axial components then give `ζ' = ζ − pitch·m`. For `turns < 1` only `m = 0` fits in `[0, Θ]`. For `turns ≥ 1`, `m ≠ 0` needs two points of `Ω` at one radius whose axial coordinates differ by at least `pitch > H`, which `Ω` has none of. |

**Why the axis plane.** A thread is DEFINED by its axial section: ISO,
UN and trapezoidal thread forms state the groove in the plane through the
axis, and a cutter that holds that section while it screws along the axis
cuts exactly that thread. A section carried normal to the helix would cut a
different groove, tilted by the lead angle, and would have no closed-form
volume or centroid of its own. The axis-plane motion is a revolve with a
slide, so every reading a revolve has, this build has (CP4), and injectivity
is a one-paragraph proof (CP5) rather than a facet audit. A round-wire
spring modelled this way has a wire whose section normal to the helix is
not exactly circular; it is exactly the wire a lathe-wound coil of that
axial section has, and its volume is exact in the same closed form.

## 4. Table CS — what refuses a coil

The existence rule applies: a requested solid that does not exist is
`ErrDegenerate`; a solid that exists but this evaluator cannot build is
`ErrUnsupported`.

| CS | Condition | Sentinel |
|---|---|---|
| **CS1** | nil context, document, sketch, profile or axis | `ErrDegenerate` |
| **CS2** | profile seam rejection | the seam's own sentinel |
| **CS3** | an axis variant this evaluator cannot resolve, or an axis that does not lie in the sketch plane | what `axisInPlane` answers: `ErrUnsupported` for the variant, `revolveaxis.AxisInPlane`'s own sentinel for the placement |
| **CS4** | `pitch` not a length, or `turns` not dimensionless; either non-finite; either at or below zero | `ErrUnitKind`; `ErrNotFinite`; `ErrDegenerate` (a zero pitch names a revolve, a zero turn count names no solid) |
| **CS5** | the profile's near-axis radial extreme is not proven positive: proven at or below zero refuses outright; an interval straddling zero (a tilted axis whose own rounding leaves the sign undecided) refuses as undecided | `ErrDegenerate`; `ErrUnsupported`. Stricter than `Revolve`'s side gate: a point on the axis sweeps to a segment of the axis and pinches the wall, so no contact is admitted |
| **CS6** | `turns ≥ 1` and the upper bound of the profile's axial extent `H` is at or above `pitch` | `ErrUnsupported`: CP5 proves the solid simple only below one pitch; the refusal names `H`, `pitch` and the turn count |
| **CS7** | a profile segment, on any loop, that is not a `LineSeg`, `ArcSeg` or `CircleSeg`; a trimmed segment of any kind, a whole circle sharing its loop, or a loop whose recorded segment ends do not meet exactly, none of which has an exact recorded vertex for station 0 to hold at the junction (none is admitted) | `ErrUnsupported` |
| **CS8** | the station count `N = ⌈turns · coilshell.StationsPerTurn⌉` exceeds `coilshell.MaxStations`, or the wall and cap triangle count exceeds `maxCoilFacets = 1 << 20` | `ErrUnsupported` (a resource ceiling) |
| **CS9** | (run only by the `Verify` family; no operation or other reader runs it, command-api §3.1) the held crossing audit proves two non-adjacent held triangles meet; or its pair budget runs out | `ErrUnsupported` in both arms, which `Verify` reads as validity undecided: CP5 has already proven the TRUE solid simple, so a held crossing is a station artefact (two true turns closer than twice the chord departure), never a defect of the solid |
| **CS10** | a computed station, vertex, reading or bound is non-finite, a held triangle collapses from rounding, or the denoted map's orthonormality defect (§5.3) is at or above `1/2` | `ErrUnsupported` |
| **CS11** | `SurfaceResult` — `CoilCommand` has no such method (command-api-design M11), so this is a compile-time refusal | — |

Gate order is normative:

1. Validate context and nils (CS1).
2. Authenticate and record the planar profile (CS2).
3. Validate pitch and turns (CS4).
4. Resolve the axis into the plane (CS3), read the profile's radial and
   axial extremes, decide the side (CS5) and the pitch clearance (CS6).
5. Check every profile segment's kind (CS7) and preflight the station and
   facet counts (CS8).
6. Build the held shell, round once, orient once (CS10), and record the
   crossing audit (CS9) on the payload, unrun.
7. Compute the four readings and their bounds (Table CM).
8. Commit once.

Every failure leaves document membership and producer numbering unchanged.

## 5. Construction

### 5.1 Axis coordinates

`axisInPlane` and `revolveaxis.ResolveSide` give the axis line and the
profile's side exactly as `Revolve`'s step 4 does, over the same
`SideExtremes` the profile's walk resolves (`revolveaxis.ResolveLoop`).
CS5 reads the near-axis extreme's proven interval, which `ResolveSide`
returns as `SideResult.Near`: lower end above zero admits; upper end at or
below zero is `ErrDegenerate`; anything else is `ErrUnsupported`. CS6 reads
the axial extremes' outer interval. Both are reject-only readings off the
profile's own record.

### 5.2 Stations

The sweep is cut at `N + 1` stations, `N = ⌈turns · coilshell.StationsPerTurn⌉`,
at the exact turn fractions `t_j = turns · j / N`, `j = 0 … N`. Every `t_j`
is a rational, `t_0 = 0` and `t_N = turns` exactly. The angle at station
`j` is `θ_j = 2π t_j`, enclosed through `coil.TurnSinCos(t_j)`: a multiple
of a quarter turn reads its exact sine and cosine, and every other turn reads
`proofbound.TurnSinCosInterval(t_j)`, whose series margin keeps even an
octant boundary a few `2^-200` grid steps wide. The build reads it through one
`proofbound.TurnTrigMemo` per build, so each distinct first-octant residual is
evaluated once and every station reads the same enclosure the direct call
gives. A whole, half or quarter turn is therefore exact. The slide at station `j` is `pitch · t_j`, an exact
rational.

`coilshell.StationsPerTurn` is `256`, a power of two, and `coilshell.MaxStations`
is `1 << 15` (128 turns at that density). Public `Coil` uses that density.
`Thread`, a `Hole` thread with zero margin and a `Boss` thread build their
private coil at 96 stations per turn, or failing that 128, when the radial
profile step is no larger than the inner radius and the §5.4 departure
estimate is at most the smaller of `0.003 mm` and `0.0006·ρ_max`
(`internal/threadplan/stations.go`); otherwise they use 256. The shell records
the selected density and any split steps, and its computed `δ` remains the bound used by
downstream reads and placements.

A derived coil may split some of the `N` steps into `Parts` equal steps each (`coilshell.Payload.Fine`, a list of
`coil.StationRun`). The split stations sit at the exact fractions `turns · (j·Parts + i)/(N·Parts)`, §5.4's departure
and §8's cell terms are read once per step length, and every rebuild and placement repeats the list. The split count
obeys `coilshell.MaxStations`. `agent-docs/thread-design.md` T9 says which steps a thread splits. `Coil` splits none.

At 256 stations per turn the helix sag (§5.4) is
`ρ_max · π²/(2·256²) ≈ 7.5e-5 · ρ_max`. The twist term is first order in
the station step, but §5.4's shifted correspondence moves its tangential
part along the true surface and leaves only the part normal to it: a segment
whose ends sit at radii `ρ_min < ρ_max` carries about
`|Δρ| · (π/256)/2 · (π/256 + k/ρ_min)` while `|Δρ| ≤ ρ_min`. Summed with the
sag and the shift term, the formulas give `δ ≈ 1.04e-3 mm` for a square
profile `ρ ∈ [2, 3]` (the §13 spring) and `δ ≈ 1.95e-3 mm` for a profile
`ρ ∈ [2, 4]`, each inside the default `Verify` tolerance
(`agent-docs/verification-design.md` §2). A line whose radial run exceeds its
inner radius loses part of that gain (§5.4's `c < 1`), and a steep screw
(large `k/ρ_min`) multiplies the twist: held as one chord, the profile
`ρ ∈ [0.5, 3]` gives `δ ≈ 1.4e-2 mm`, and a rectangle `ρ ∈ [3, 11]` rising
`4 mm` over `3.5°` gives `δ ≈ 0.36 mm`. §5.3 cuts such a line into shorter
chords, which brings them to `δ ≈ 1.8e-3 mm` and `δ ≈ 0.002 mm`. Only
`Bounds` and the faceted bounds
carry `δ`; the three other readings are closed forms. The cap admits 128
turns of any profile, and the facet-pair budget
(`proofbound.MaxFacetPairTestsPerCall`) bounds what the audit can run.

### 5.3 Held vertices

**The profile station chain.** The held profile is a chain of stations,
loft §5.1's chord chain read on one section (`coil.Loops`). Every segment
contributes its walk start and the `m − 1` interior stations of its `m`
chords, so a wall cell is chorded along the profile as well as along the
helix. An `ArcSeg` or a whole `CircleSeg` places them at the exact
parameters `t_k = TStart + (k/m)·(TEnd − TStart)`. A `LineSeg`'s walk start
is a recorded point, and its interior stations sit at the exact points of
its walk at the parameters "Line chords" below chooses. An
arc of sweep `Δ` takes `m = ⌈coilshell.ArcChordsPerTurn·Δ/2π⌉` chords, at least
one, and a whole circle takes `coilshell.ArcChordsPerTurn`, both decided from the
held float sweep, which decides a count and nothing else.
`coilshell.ArcChordsPerTurn` is `16`: every chord cell enters §5.5's crossing
audit beside the helix stations, and at 16 a 5-turn round wire holds 40 960
wall triangles, inside the audit's ceiling `loftmesh.MaxLoftAuditTriangles` of 65 528 triangles; at 24 it
holds 61 440, and a sixth turn passes the ceiling. A whole circle at 16
chords reaches the ceiling at 8 turns.

**Line chords.** A line held as one chord makes each wall cell span its
whole radial run, and §5.4's twist term grows with `|Δρ|`, the station step
and `k/ρ_min`. `coil.LinePlan.Cuts` decides where a line is cut from the
held float axis, pitch and station step, which decide the cuts and nothing
else; it evaluates §5.4's `sag + twist + shift` in floats against the target
`max(coil.LineChordTarget, 2·sag)`, with `LineChordTarget = 0.002 mm` and
`sag = ρ_max·h²/2` the line's helix sag, which no profile chord shortens. A
line whose one cell meets the target keeps one chord. Any other line is cut
from its walk start outward, each chord the longest whose radial run stays
within its own inner radius (`c = 1`) and whose cell meets the target, so the
chords grade with the radius as the twist term's `k/ρ_min` does. A line that
would take more than `coil.MaxLineChords = 256` chords aims at the smallest
target that fits the ceiling instead. Each cut is a float walk parameter
`t`, read exactly, and its station is the float nearest the exact point
`start + t·(end − start)`. The float `t` of a cut is what a 60-step bisection
of the fit test returns; `coil.LinePlan.bracket` first confirms a narrow pair
around it by false position, and the bisection asks the test only inside that
pair, which picks the same `t` because the test is monotone in `t`.

At `0.002 mm` a chorded wall sits ten times inside a `0.02 mm` chain
tolerance (`WithChainTolerance`), so the rims later booleans trim across it
stay admitted: a chain of cuts by steep coil tools, with unions of the
results, measured `0.004 mm` too coarse and `0.002 mm` enough. The §13 springs
(`ρ ∈ [2, 3]` and `ρ ∈ [2, 4]`) meet the target with one chord and keep their
stations, triangles and readings. A derived coil that bounds its own
departure through its station density (`Thread`, `Hole` and `Boss` threads)
passes the private `wholeLinesOption` and keeps one chord per line.
`coilshell.Loops` caps each line at
`coilshell.MaxChordedWallTriangles/(2·N·segments)` chords, with
`MaxChordedWallTriangles = 2^14`: chorded cells are thin radially and long
along the helix, so their boxes overlap many neighbours in §5.5's sweep, and
a steep coil over `38°` (28 stations) chorded to 28 800 wall triangles exceeded
the audit's pair ceiling. It also keeps every line at one chord when the
chorded shell would hold more than `loftmesh.MaxLoftAuditTriangles` wall and
cap triangles, so chording never moves a coil past the untiled crossing
audit or the CS8 facet ceiling. Each decision reads the record alone, so a placement
(§5.6) repeats it. A rectangle `ρ ∈ [3, 11]` rising `4 mm` over `32.5°`
takes about 37 chords per radial line at 24 helix stations; over `3.5°` it
reaches the 256-chord ceiling at 3 stations and holds `δ ≈ 0.002 mm`.

Every station carries a plane round `s_v`, the distance from its held point
to the point the record denotes there: zero at a line end and at an arc's
`Start`, which is the denoted start; the radial residual
(`circularbounds.ArcRadialResidualUpper`) at an arc's `End`, which the arc
denotes on `Start`'s radius at `End`'s angle and which the next segment
shares as its walk start; at a generated arc or circle station, the plane
distance from the float nearest the midpoint of
`circularbounds.EndpointInterval`'s enclosure to its far corner; and at a
generated line station, the distance from the float nearest the exact
rational point to that point. A whole circle records no point at all, so even
its walk start is generated. The station's held coordinates `(ρ_v, ζ_v)` lift
the held point exactly; every bound and closed form reads them widened by
`s_v`, which encloses the denoted point.

For profile station `v` with axis coordinates `(ρ_v, ζ_v)` and helix station
`j`:

```text
X(v, j) = C + ρ_v·(cos θ_j·e_r + σ sin θ_j·e_t) + (ζ_v + pitch·t_j)·n
```

The build evaluates it in the plane frame's coordinates as
`p_v + ρ_v·(cos θ_j − 1)·e_r + pitch·t_j·d` in the plane and
`σ·Side·ρ_v·sin θ_j` along the plane normal, since `e_t = Side·N`; the
recorded point `p_v` is exact, so station 0 and every whole turn's station
carry no axis-frame width.

**The denoted map.** The frame's held `U`, `V`, `N` and the placement's held
basis and translation are read as exact rationals, the convention the loft
lift and the mitred placement already follow: the coil denotes the image of
the plane-coordinate screw sweep under the affine map
`x ↦ O + L·x`, `L = B·[U V N]`. r3 does not make `L` exactly orthonormal.
`r3.NewFrame` and `r3.FromBasis` normalize in float64, so each stored axis is
unit and orthogonal only to a few ulps, and `IsValid` admits a departure up
to `1e-9`; `N` is the float cross product `U × V`, the same leaf the prism
family's vertices and readings read (`agent-docs/evaluator-design.md` §5.1). A
revolve reads the exact `U × V` instead, because its sweep's own `E1` is a
cross product (§6 there). Each payload's readings and its held vertices read
the same three columns, so every reading covers the solid its own vertices
denote, and the two conventions differ by `N`'s own rounding. The build
therefore reads
two numbers off `L`'s exact columns: `det L`, exactly, and the orthonormality
defect `e`, the entrywise absolute sum of `LᵀL − I`. Every eigenvalue of
`LᵀL` lies in `[1 − e, 1 + e]`, so `L` scales a length and an area by a
factor in `[1 − e, 1 + e]` and a volume by exactly `|det L|`. Table CM
charges both: `Volume` is `|det L|·Θ·Q`; every area and length closed form
is widened to `[lo·(1 − e), hi·(1 + e)]`; §5.4's analytic legs, derived in
plane coordinates, are multiplied by `1 + e`. The centroid of an affine image
is the image of the centroid, so `Centroid` maps the plane-coordinate closed
form through `L` exactly and needs no charge. An axis-aligned sketch plane
with the identity placement has `det L = 1` and `e = 0` exactly, and every
reading is then the plane-coordinate closed form unchanged. A defect at or
above `1/2` refuses `ErrUnsupported` (CS10); r3's own `1e-9` admission keeps
every real frame far below it.

**The held coordinates.** Each per-vertex term `P_v`, `B_v`, `S_v`, each
station's `cos θ_j − 1`, `sin θ_j` and slide `t_j·D` is an exact interval,
held once as the float nearest its midpoint with the outward distance to its
far end. The station point is then evaluated in float64,
`P_v + (cos θ_j − 1)·B_v + t_j·D + sin θ_j·S_v`, each product and sum rounded
once by an explicit conversion so no step fuses into another, and its bound
charges both operands' bounds and that operation's exact rounding
(`coil.Mul`, `coil.Add`; the exact residual comes from `math.FMA` or TwoSum).
`round(v, j)` is the largest coordinate's bound, turned into a 3D radius by
`proofbound.Radius3D`, plus `(1 + e)·s_v`: `Φ` is a rigid motion of the axis
plane at every `θ`, so the held profile station's image sits `s_v` from the
denoted point's in plane coordinates. Station 0 holds the recorded lift `P_v`
exactly where the lift is exact (CP2): every other term is an exact zero
there, and adding an exact zero rounds nothing.

The held vertex table is station-major: vertex `v` of station `j` is index
`j · stride + v`, with `stride` the profile's station count over every loop,
in `coil.Loops`'s loop-major order.

### 5.4 Chord departure and the per-vertex bound

A wall cell is profile chord `v → w` over stations `j → j + 1`. On a line,
the chord is the piece of the segment between its two denoted stations, the
whole segment when the line holds one chord; because it is straight, `Φ` is
linear along it at every fixed `θ`, so the true cell is a ruled surface whose
rulings are the piece's images and whose two edges are helix arcs of radii `ρ_v` and `ρ_w` over `Δθ = 2π/N`
per turn fraction `Δt = turns / N`. The held cell is the two triangles the
quad splits into along the diagonal `tessellate.go` uses for a prism's
lateral quad.

Write `h = Δθ/2 = π·Δt`, `k = pitch/2π`, `Δρ = ρ_w − ρ_v`,
`ρ_min`/`ρ_max` the smaller/larger of the cell's two radii, and parametrize
the cell by `(λ, s) ∈ [0, 1]²` with `θ(s) = θ_j + 2h·s`. The held point at
`(λ, s)` is the barycentric point of the two held triangles (the diagonal
runs from `(0, 0)` to `(1, 1)`); `Tri(λ, s)` is the same point on the four
TRUE corners, `B(λ, s)` the bilinear patch through them and `S(λ, θ)` the
true surface. On the cell, `Tri − B = m·T` with
`m = min(s(1 − λ), λ(1 − s)) ≤ 1/4` and the true twist vector
`T = Δρ·(e(θ_{j+1}) − e(θ_j)) = 2Δρ·sin h·t̂(θ_mid)`, which is TANGENT to
the helix: the matched-parameter twist `|T|/4 = |Δρ|·sin h/2` is first order
in the step but lies almost entirely along the true surface.

**The shifted correspondence.** Map the held point at `(λ, s)` to
`H(λ, s) = S(λ, θ(s) + ε)` with `ε = c·m·2Δρ·sin h / ρ(λ)`, where
`c = min(1, ρ_min/|Δρ|)` if `h + k/ρ_min < 1` and `c = 0` otherwise. Every
`c` from 0 to `min(1, ρ_min/|Δρ|)` gives a valid correspondence, so the choice
only picks the narrower bound. `ε` vanishes on the cell's boundary, so `H` agrees
across cells and with the matched map on every edge; `c` keeps
`|ε| ≤ 2h·min(s, 1 − s)`, so `θ(s) + ε` stays in the cell's own angular
span and `H` lands on the true cell. The map `(λ, s) ↦ (λ, θ(s) + ε)` is the
identity on the square's boundary up to the affine `θ(s)`, so it has degree
one onto the parameter rectangle and `H` reaches EVERY true point of the
cell: the correspondence is two-sided without any monotonicity argument.
Expanding `S` in `θ` to second order (`∂θS = ρ·t̂ + k·n`, `|∂²θS| = ρ`):

```text
Tri − H = (B − S(λ, θ(s)))
        + m·2Δρ·sin h·[(1 − c)·t̂(θ_mid) + c·(t̂(θ_mid) − t̂(θ(s))) − c·(k/ρ(λ))·n]
        − R₂,          |R₂| ≤ ε²·ρ(λ)/2
```

with `|t̂(θ_mid) − t̂(θ(s))| ≤ h`. The `n` component is what the shift adds
off the helix's own direction: shifting by `ε` along the helix removes the
`t̂` part of the twist and brings in `k/ρ` times as much along `n`. The shift
therefore multiplies the `|Δρ|·h/2` term by `1 − c·(1 − h − k/ρ_min)`, which
exceeds 1 on a steep coil (`h + k/ρ_min ≥ 1`). There `c = 0`: `H` is the
matched map `S(λ, θ(s))`, `R₂ = 0`, and the twist is bounded by
`|Δρ|·h/2`. `coil.LinePlan` still plans its cuts with
`c = min(1, ρ_min/|Δρ|)`, so a steep coil's station chain is not coarser.

| Term | Bounds | Derivation | Rounding |
|---|---|---|---|
| `sag(cell)` | `\|B − S(λ, θ(s))\|` | each helix arc departs from the linear interpolation of its chord at the same `θ` by at most `ρ·(2h)²/8`, since its circular part has curvature vector of length `ρ` (the slide is linear in `θ` and the chord interpolates it exactly), and `S` and `B` are both linear in `λ` between the two arcs; take `ρ_max·h²/2`. The sagitta `ρ·(1 − cos h)` bounds the arc's midpoint only, not the matched departure at every `θ` | up |
| `twist(cell)` | the bracket above, with this `c` | `\|Δρ\|·h/2·((1 − c) + c·(h + k/ρ_min))`, from `m ≤ 1/4` and `sin h ≤ h` | up |
| `shift(cell)` | `\|R₂\|` | `c²·Δρ²·h²/(8·ρ_min)`, from `\|ε\| ≤ c·\|Δρ\|·sin h/(2ρ(λ))` | up |
| `arcSag(cell)` | an arc chord's own departure: `\|A(φ(λ)) − lerp(λ)\|` | the recorded arc departs from the linear interpolation of its chord between its two denoted ends, at the matched parameter, by at most `r·Δφ²/8`, its curvature vector being of length `r·Δφ²` in `λ`; read with the radius's and the sweep's upper ends over `m`. Zero on a line | up |
| `round(v, j)` | the held corner's distance from the point `X(v, j)` denotes | §5.3, with the station's plane round | up |
| `β(v, j)` | the per-vertex bound of `agent-docs/faceted-vertex-bounds-design.md` §2 | the largest `(1 + e)·(sag + twist + shift + arcSag) + maxRound` over the cells that touch the vertex, where `maxRound` is the cell's largest corner `round` (the held triangles lie within it of `Tri`, by convexity) and `1 + e` carries the plane-coordinate legs through `L` (§5.3). It is never below `round(v, j)`; a cap vertex touches cells on one side only | `proofbound.AbsSumUpper` |
| `δ` | the payload's displacement | the largest `β` over the table | max |

**An arc chord.** The true cell of an arc chord is the screw sweep of the
arc piece `A(φ(λ))`, `φ` affine in `λ` between the chord's two stations,
not of the chord through its two denoted ends. The shifted correspondence
carries over: map the held point at `(λ, s)` to
`H_arc(λ, s) = Φ(A(φ(λ)), θ(s) + ε)`, with `ε` the chord's own shift. `Φ`
is a rigid motion of the axis plane at each `θ`, so `|H_arc − H| ≤ arcSag`
pointwise, and `(λ, s) ↦ (φ(λ), θ(s) + ε)` keeps degree one onto the arc
cell's parameter rectangle, so the correspondence stays two-sided. The
chord's own legs read the radii of its two DENOTED ends, the held radii
widened by the stations' plane rounds; the triangles on those denoted
corners lie within `maxRound` of the held ones.

**A line chord.** A line cut into `m` chords (§5.3) is the arc case with
`arcSag = 0`: the denoted piece between two denoted stations is straight, so
each chord's true cell is the ruled surface above, and its legs read the
radii of the chord's own two denoted ends, the held radii widened by the
stations' plane rounds. Each chord's cell therefore carries its own `Δρ` and
`ρ_min`, which is what shortens the twist term. `Build` reads
`rec.Rho[v]` and `rec.Rho[w]` per chord and `MeshProofs` reads
`coil.CellProofUpper` per chord with no sagitta; a line chord adds nothing
to the cap, whose true boundary is the line the held stations lie within
their rounds of.

`coil.CellDepartureFloatUp` evaluates `sag + twist + shift` exactly over the
radii's interval ends, once per chord, adds `arcSag` and rounds the sum up once. The
legs depend on the chord and the station step alone. Every interval end is read on the side
that makes the sum larger, and `c` and its `h + k/ρ_min < 1` choice are computed
from the same ends, so the `c` the bound uses satisfies the range condition
for the true radii too.

`β` folds each facet's own departure into every corner, which is what
`agent-docs/faceted-vertex-bounds-design.md` §2.1 requires of a curved payload
that publishes a per-vertex record: every held point of a cell is within its
cell's departure of a true point under `H`, and every true point of the cell
is `H` of a held point, so the facet bound `max corner β` is two-sided.

§8.2's wall homotopy runs along the same shifted correspondence. §8.1's
area-density legs stay at matched parameters `(λ, s) ↦ S(λ, θ(s))`.

### 5.5 Triangles, orientation and the crossing audit

Walls are emitted ring by ring, `j = 0 … N − 1`, loop by loop, chord by
chord, two triangles per cell in the prism's lateral order; both carry the
role `side(i, j_seg)` of the recorded segment whose chord generated them.
`capStart` is `triangulation.Triangulate`'s triangulation of the station polygon,
reversed by swapping each triangle's second and third vertices; `capEnd` is
the same index triples on station `N`, retained — the identical seeding
loft §5 and sweep §16.3 use. Where a chord stands for an arc, the true cap
adds or removes the circular segment between them, every point of which
lies within `arcSag` of both; the chord's two end stations carry `β` at or
above `(1 + e)·arcSag`, so the cap facet holding the chord covers it. The
whole shell is then oriented once by the sign of the exact tetrahedron sum over the held floats (each a rational), anchored
at `C`; a negative sum reverses every triangle. A collapsed held triangle
is CS10.

The build does not audit the held shell. `Payload.HeldMeshCheck` holds the
audit, and only the `Verify` family runs it, once
(`agent-docs/verification-design.md`, "Unrun held checks").
`loftmesh.LoftCrossingAudit` runs over the complete held set with
`proofbound.MaxFacetPairTestsPerCall` as its pair ceiling (CS9). No
`F·(F−1)/2` preflight runs: the audit's sweep-and-prune charges candidate
pairs, and the facet cap of CS8 bounds the set. The true solid's simplicity
is CP5's; the audit proves the HELD shell embedded, which is what every
mesh consumer (`BoundaryVerified`, the boolean) reads.

**One ring answers for all.** Where the station steps are equal, `HeldMeshCheck` first asks `ringPattern.proves`. Ring `j` is the
wall between the stations `j` and `j + 1`. With `S` the exact screw move of one step about the denoted unit axis, `M = L·S·L⁻¹`
is an affine bijection, so `M^-i` carries the held facets of the rings `i ≤ j` to those of the rings `0` and `j − i` without
changing how they meet. Each held corner lies within `r = MaxRound` of the point it stands for, and the linear part of `M^-i`
stretches a length by at most `κ = (1 + e)/(1 − e)`. The image is therefore a held facet of ring `0` or `j − i` with each corner
moved by at most `(1 + κ)·r`, and a corner that two facets share moves as one. `revolvemesh`'s displacement audit proves over ring
`0` and the rings near it that no such move makes two facets meet outside their shared corners. A ring whose box is further from
that of ring `0` than twice that distance needs no test. Each cap goes through `loftmesh.LoftCrossingAudit` with the rings near it.
Whatever this does not prove goes to the audit of the whole shell, which alone refuses. Each audit gets the facets
of its rings and the corners of those alone. So the cost of a proof does not grow with the turns, apart from one pass over the
corners for the rings' boxes and a few over those boxes.

### 5.6 Placement

A placement re-runs §5.1–§5.5 from the record under the composed map
`L = B·[U V N]` with the composed translation, both read exactly (§5.3):
the stations and trig are recomputed, and the held table, `β`, `δ`,
orientation are rebuilt, with a new unrun audit. `δ` never accumulates across placements.
The four readings are re-derived from the closed forms under the composed
map: `Volume` is the plane-coordinate closed form times the composed
`|det L|`, and `Area` the plane-coordinate closed forms widened by the
composed defect, so each stays within both bodies' bounds of the unplaced
reading and is bit-identical only when the placement's basis is exactly
orthonormal; `Centroid` is the composed image of the plane-coordinate
centroid, rounded once; `Bounds` reads the new held table.
§11.1's arc brackets depend on the profile, axis, pitch and turns alone, so a
placement keeps the first build's brackets and widens them by the composed defect.

## 6. Table CB — the result

For loop `i` (`0` the outer loop, `1 + h` for hole `h`), recorded profile
segment `j` of that loop, and junction `v`, the walk start of a segment:

| Entity | Count | Geometry | Role |
|---|---|---|---|
| start cap | 1 | `Plane` over the recorded region, frame from three held corners, `NormalRecord` its tilt | `capStart` |
| end cap | 1 | `Plane` over the section at `θ = Θ`, frame from three held corners, within `δ`, `NormalRecord` its tilt | `capEnd` |
| wall | one per `(i, j)` | `Faceted{Bound}` — the whole helicoidal band of segment `j` over every turn, `Bound` the largest `β` over the vertices its triangles touch | `side(i, j)` |
| rim edge | one per profile segment per cap | `Line3` between the cap's two held vertices; `Arc3` for an `ArcSeg`, its centre and axis the arc's centre and the section plane's normal lifted through `Φ` at `θ = 0` or `θ = Θ`, signed so the rim runs counter-clockwise from its start vertex to its end vertex; `Circle3` for a whole circle or an arc whose `End` is its `Start` alone in its loop, which closes on one vertex. Every circular rim carries `topo.Edge.CurveBound`: twice the axial reach `|A·D| + r·(|A·u| + |A·v|)`, plus `|D|`, `r·e` and `|r − R|`, with `D` the denoted centre less the held one, `u`, `v` the denoted map's images of the turned in-plane axes, `e` their orthonormality defect, `A` the held axis and `R` the held radius (`coilRimCurveBound`) | through its two faces' origins |
| helix edge | one per junction | `FacetedCurve{Bound}`: the chain of held chords of junction `v` over every station, `Bound` the largest `β` along it | through its two walls' origins |
| vertex | one per junction per cap; a whole circle's walk start is its seam vertex | position the held station-`0` or station-`N` point, bound its `β` | — |

Interior stations, helix and chord alike, are mesh vertices, never
topology: a wall is ONE face whose loop is rim, helix edge, rim reversed,
helix edge reversed. For a hole-free profile of `m` segments the body has
`2 + m` faces, `3m` edges and `2m` vertices. A whole circle has no
junction: its wall is a band with two loops, its two rim circles, the
prism's closed-band rule, so a round wire has 3 faces, 2 edges and 2
vertices. An `ArcSeg` whose `End` is its `Start`, alone in its loop, sweeps
the same whole turn and builds the same band, so no wall loop holds one
edge twice. One lump, one outer shell; a hole loop is a void passage
through every turn, never a second lump.

`Edge.IsConvex` keeps evaluator §3's meanings. A helix edge is a junction
edge and takes the sign of the profile's own corner turn at `v`, exactly as
a prism's vertical edge does: left turn convex, read off the two exact
walk tangents there (a line's run, an arc's radius turned a quarter turn in
the walk's sense), so a tangent junction is not convex, and neither `Convex()` nor
`Concave()` picks it. A rim edge takes
the rim rule: a straight wall by the role of its loop, outer convex, hole
concave; a circular one by its walk, counter-clockwise convex.

The wall's `Faceted` variant is the honest surface kind: the true band is
a helicoidal surface no sealed analytic variant names, and `Faceted`'s
contract (`internal/surfacegeom/geometry.go`) is that the face IS its
polygons within `Bound` of the surface it stands for. `Face.Area()` on a
wall reads Table CM's closed form for its segment, not the held triangles'
sum.

## 7. Table CM — measurements and bounds

Let `Q = ∫_Ω ρ dA`, `I = ∫_Ω ρ² dA` and `M = ∫_Ω ρζ dA` be the profile's
axis-frame moments and `A_Ω` its area. For a `LineSeg`-only profile they
are the polygon's own integrals over every recorded vertex's `(ζ, ρ)`
interval (`coil.RegionMoments` over `coil.Profile.Corners`, the segments'
walk starts, never a chorded line's generated stations), exact rationals
for an exact axis frame, and `A_Ω` is the exact shoelace area of the
recorded vertices. A profile with an arc
reads the recorded region's plane-origin integrals `∫dA`, `∫u dA`, `∫v dA`,
`∫u² dA`, `∫uv dA` and `∫v² dA`, the ones `Revolve` reads, each enclosed by
its own proven bound, and re-references them into the axis frame over
intervals (`coil.Axis.Moments`): with `x = u − a_U`, `y = v − a_V`,
`ρ = e_r·(x, y)` and `ζ = d·(x, y)`, so `Q`, `I` and `M` are linear in the
anchor-relative first and second moments.

| Reading | Closed form | Exactness and bound |
|---|---|---|
| `Volume` | `\|det L\| · Θ · Q = \|det L\| · 2π · turns · Q` (CP4, Pappus, under §5.3's map) | `Approximate` always: `2π` enters through `proofbound.TwoPiInterval` and `det L` is exact, so the enclosure is that interval times the exact `turns · Q · \|det L\|`, rounded once. Relative width is of order `1e-16` |
| `Centroid` | `C + (I/Q)·(sin Θ / Θ)·e_r + σ·(I/Q)·((1 − cos Θ)/Θ)·e_t + (M/Q + pitch·turns/2)·n`, in plane coordinates, mapped through §5.3's `L` exactly | `sin Θ`, `cos Θ` from `TurnSinCosInterval(turns)`; at a whole number of turns both are exact and the transverse terms vanish, leaving `C + (M/Q + pitch·turns/2)·n`, which is `Exact` when the frame is exact and the rationals round exactly |
| `Area` | `2·A_Ω` for the two caps, plus per `LineSeg` `v → w` with `Δρ = ρ_w − ρ_v`, `Δζ = ζ_w − ζ_v`, `L² = Δρ² + Δζ²`: for `Δρ = 0`, `Θ · ρ_v · \|Δζ\|`; otherwise `(1 / (L·\|Δρ\|)) · [ Θ·(F₁ − F₀) + (turns · pitch² · Δρ² / 4π) · (asinh(u₁/m) − asinh(u₀/m)) ]` with `u = L·ρ`, `u₀ ≤ u₁`, `m = k·\|Δρ\|`, `F(u) = (u/2)·sqrt(u² + m²)`. Where `Δρ`'s enclosure contains zero without being exactly zero (a segment parallel to a tilted axis), the integrand lies between `L·ρ` and `L·ρ + m²/(2·L·ρ_min)`, so the area lies between `Θ·L·(ρ_v + ρ_w)/2` and that plus `Θ·m²/(2·L·ρ_min)`; per `ArcSeg` or whole `CircleSeg`, §11.1's bracket | `Approximate`: the π enclosure, the certified square root (`proofbound.SqrtFixed`) and `proofbound.AsinhInterval` (§7.1) each contribute their width; a cylindrical band (`Δρ = 0`) carries the π enclosure alone; an arc's wall carries §11.1's remainder. Every area, and every rim and helix edge length, is then widened to `[lo·(1 − e), hi·(1 + e)]` by §5.3's defect, a no-op when `e = 0` |
| `Bounds` | per-axis extremes over the held vertex table, widened outward by `δ` | `Approximate` with bound `δ` plus the largest station rounding plus the widening's outward step: the box holds the true body, and every held vertex is within its own rounding of a true point; `Exact` only when `δ = 0`, which no coil reaches |

The area integrand is derived once: `∂Φ/∂λ = Δρ·e_r(θ) + Δζ·n` and
`∂Φ/∂θ = ρ·σ e_t(θ) + k·n` give `|∂λ × ∂θ|² = L²·ρ² + k²·Δρ²`, so a
segment's wall area is `Θ · ∫₀¹ sqrt(L²·ρ(λ)² + k²·Δρ²) dλ` with
`ρ(λ) = ρ_v + λ·Δρ`; the substitution `u = L·ρ` gives the stated
antiderivative. A hand-written integrator never replaces it: §13's tests
compare the published value against an independent quadrature, and the
published BOUND must enclose that quadrature's own error.

Every bound composes through `proofbound.BoundedAdd`/`BoundedMul` and
rounds outward at every publication. `Exact` requires every term exact;
operation history grants nothing.

The tolerance-gate diameter (`internal/gatediameter/`) is `diameter.PointsContext` over the held table less
`2·δ`, rounded down (`diameter.LowerForDisplacement`).

### 7.1 `proofbound.AsinhInterval`

`internal/proofbound/log.go` holds `LnInterval(x RatInterval) (RatInterval, bool)`
(false for an interval not above zero), `AsinhInterval(x RatInterval) RatInterval` and the
square-root enclosures `SqrtFixed`/`SqrtInterval`, on the fixed-point grid
`turn_trig.go` uses:

- `ln y` for a rational `y > 0`: write `y = 2^e · m` with `m ∈ [1, 2)`
  (exact), then `ln y = e·ln 2 + 2·artanh((m − 1)/(m + 1))`; the artanh
  series `Σ w^(2n+1)/(2n+1)` has positive terms and the tail bound
  `w^(2K+1) / ((2K+1)(1 − w²))`, with `w ≤ 1/3`; `ln 2` is the same series
  at `w = 1/3`. Evaluate at both ends of `x` and take the outer interval;
  `ln` is increasing, so the ends decide the enclosure.
- `asinh x = ln(x + sqrt(x² + 1))`, the square root enclosed by
  `SqrtFixed`: with `N = floor(q·4^P)` and `s = isqrt(N)`,
  `s/2^P ≤ sqrt(q) < (s + 1)/2^P`, a point when `q·4^P` is itself `s²`; odd
  symmetry for `x < 0`; exactly zero at zero.

Tests (`internal/proofbound/log_test.go`): `ln 1 = 0` exactly, `ln 2` against
the held constant, random rationals against `math.Log`/`math.Asinh`
(enclosure contains), and the §13 area fixtures.

## 8. Table CD — downstream

| CD | Consumer | Status |
|---|---|---|
| **CD1** | structural `Verify` + tolerance gate | Validity is proven by construction: CP5 over CS5/CS6 proves the true solid simple, and `Verify` runs the held audit (CS9), which proves the shell embedded. `Payload.ProvesSimple` (`topo.SimpleProver`) states the first half and answers true for a `coilPayload`. All four readings are judged. The gate diameter is §7's |
| **CD2** | `Tessellate` / STL / OBJ / 3MF / faceted STEP | `coilshell.Tessellate`: an exact restatement of the held triangles at any tolerance at or above `δ` (below it `ErrUnsupported`, `agent-docs/tessellation-design.md` §7's rule): each vertex's `β` as its `vertexBound`, `sourceBound(face)` the largest corner `β` over that face's triangles, `Bound` `δ`, `areaSlack` §8.1's term, `volSymDiff` §8.2's with `symDiffOK == true`, and the boundary proof CS9's audit. `agent-docs/tessellation-design.md` §2's table carries the `coilPayload` row |
| **CD3** | mesh booleans | an operand on `agent-docs/tessellation-design.md` §11's terms, through CD2's proof. A coil raises the pair's chord tolerance to its `δ` (`booloperand.heldPrimitiveFloor`, `agent-docs/faceted-vertex-bounds-design.md` §5), so every facet it touches the partner with holds `β ≤ δ ≤ tol` and the chain-depth gate admits it; the partner is meshed at that tolerance, more coarsely than the pair's size alone would ask, with its own bounds proven. §9 is the use case |
| **CD4** | interference | through `Verify`'s read-only mesh intersection (`agent-docs/interference-design.md` §5) for every partner the mesh boolean admits; a partner the chain-depth gate refuses reads the pair as unsupported |
| **CD5** | clearance | `WithClearances` reads the exact planar arm (`internal/verifyrun/clearance.go`; `planarpose.coilSolid` in `internal/planarpose/pose.go` lifts the held shell with `δ` the payload's) against a prism or a stitched solid, the held gap widened by `δ` outward; a held touch or a gap or overlap within `δ` stays undecided. `Suspect` against every other payload, a mitred sweep, a faceted result and another coil included |
| **CD6** | `Wall`, `Undercut`, `ConcaveRadius` | `Unavailable` with the unsupported-survey diagnostic |
| **CD7** | `Transform`, `Copy` | §5.6 |
| **CD8** | modify operations | `ErrUnsupported`; no receiver row |
| **CD9** | mass properties (`dynamics`) | through the verified-mesh ladder (`internal/massdispatch/dispatch.go`): the restated mesh settles at its first step, its occupied volume widened by §8.2's `volSymDiff` |
| **CD10** | STEP | the faceted AP214 writer: a `Faceted` wall has no analytic arm, so the whole body writes as held facets, which `agent-docs/step-export-design.md` already states for any body with a non-planar, non-cylindrical face |

### 8.1 `areaSlack`

The area allowance follows every wall cell along a chain of three surfaces,
then adds the caps:

1. held triangles → bilinear patch on the held corners: the gap between the
   patch's area and the triangle pair's, per cell, the loft's own
   cancellation-preserving treatment (`agent-docs/loft-design.md` §5.2). It reads
   `proofbound.CellTwistAreaProjectedAllow`, which charges only the part of
   the area element's variation normal to its mean: on a coil cell the twist
   runs along the surface, so that part is second order in the station step
   and the cell's gap is third order. Where the arm states no bound it falls
   back to `proofbound.CellTwistAreaAllow`;
   A coil wall reads the projected arm once per cell, so the arm first
   evaluates in double-double with a proven error bound and returns only a
   float that arithmetic proves to be the exact route's own; any sign or
   rounding it cannot decide goes to the exact route
   (`internal/proofbound/cell_twist_filter.go`);
2. that patch → bilinear patch on the TRUE corners: each corner moves at
   most `r`, the largest station rounding, so each derivative moves at most
   `2r` and the density at most `2r·|∂sB| + (|∂λB| + 2r)·2r`, with
   `|∂λB|` at most the world ruling and `|∂sB|` the world chord, each bounded
   by its plane-coordinate value times `1 + e` (§5.3);
3. that patch → the true cell at matched parameters, pointwise. Both
   densities have closed forms: in the frame at the cell's mid angle
   `B = (ρ(λ)·c(s), ζ(λ) + k·θ(s))` with `c(s)` the unit circle's chord, so
   `J_S² = 4h²(Δζ²ρ² + k²Δρ² + Δρ²ρ²)` and
   `J_B² = 4sin²h(Δρ(2s − 1)hk − Δζρ)² + 4h²k²Δρ²cos²h + 4ρ²Δρ²sin²h·cos²h`.
   `|J_S − J_B| = |J_S² − J_B²|/(J_S + J_B)` with
   `J_S = 2h·sqrt(L²ρ² + k²Δρ²) ≥ 2h·sqrt(L²ρ_min² + k²Δρ²)`, `k` and `|Δρ|`
   read at their lower ends (never below `2h·L·ρ_min`), and
   the difference integrates over the cell to at most
   `(16/3)h⁴k²Δρ² + (16/3)ρ_max²Δρ²h⁴ + (4/3)Δζ²ρ_max²h⁴ + 4h³k|ΔζΔρ|ρ_max`
   (`coil.CellProof.Density`; its doc comment derives each term). It is
   derived in plane coordinates; `L` carries a density by a factor in
   `[1 − e, 1 + e]` that differs between the two surfaces' tangent planes,
   so the world gap adds `2e` times the patch's own area, at most
   `L·helix`, to `(1 + e)` times the plane gap. On an arc chord the true
   cell is the arc piece's sweep, not the chord's, and the leg adds the gap
   between the two: both densities are `2h·|(L·ρ, k·a)|`, `a` the radial
   part of `∂λ`, so they differ by at most
   `2h·[(Arc − L)·(ρ_max + arcSag) + L·arcSag + (8/3)·k·arcSag]`, with
   `Arc = r·Δφ` the arc piece's length (the derivation sits on
   `coil.CellProofUpper`).

Both caps add `proofbound.PerturbedTriangleAreaAllow` at `r` per triangle: the
true corners lie within `r` of the held ones, and the true cap's area is the
sum of the triples' signed areas there. Each true plane corner lies within the
profile's `Round` of its recorded point, so the exact cross product on the
recorded points shows whether a triple can turn over. A coil with a triple
that may turn over takes the wider proof whole: `c = min(1, ρ_min/|Δρ|)` on
every cell, the density floor `2h·L·ρ_min`, the caps at `δ`, and no located
cells.

The allowance at `r` bounds `|S − H|`, and so `||S| − |H||`, `H` the held
triple's area vector and `S` its true one. That covers a triple that keeps the
cap's orientation, whose signed area is `|S|`. One that turns over has signed
area `−|S|`, and `|S|` is then at most `τ`, half the amount by which the exact
cross product on the recorded points falls short of what the corners can move
it by, times the squared stretch of the frame map. Its signed area therefore
lies within the allowance at `r` plus `2τ` of `|H|`, and it is charged the
larger of that and its allowance at `δ`.

The true cap also adds or removes the circular segment between each arc chord
and its arc, of area at most `r²·Δφ³/12 ≤ Arc·arcSag`, which each cap adds
once per arc chord. Every term goes through `proofbound.AbsSumUpper`.

### 8.2 `volSymDiff`

Two homotopies of the whole closed boundary, each keeping it a closed
2-cycle, carry the held shell `M` to the true boundary `B`; any point whose
membership changes is swept, so their swept volumes bound `B △ M`
(`agent-docs/tessellation-design.md` §11's argument):

1. `M` → the triangles on the TRUE corners, every vertex moving at most `r`
   along a straight line: `proofbound.SweptVolumeAllow(r, proofbound.PerturbedAreaUpperContext(M, r))`,
   whose area argument covers every surface on the path. On a line-only
   profile the caps are then exact: the true cap is the planar section on
   the true corners.
2. Those triangles → the true walls under §5.4's shifted correspondence
   `H`, cell by cell: `G(λ, s, τ) = Tri + τ·(H − Tri)`. `H` agrees with the
   matched map on every cell edge (`ε` vanishes there), so adjacent cells
   share their edge motion. A line's rim edge is a ruling the triangles hold
   exactly, so its cap stays put; an arc chord's rim moves from the chord to
   the arc inside the cap's own plane, and the cap follows it there, which
   sweeps no volume. Per cell the swept volume is
   at most `∫|∂τG|·|∂λG|·|∂sG|`, with `|∂τG| ≤ sag + twist + shift + arcSag`
   (§5.4's plane-coordinate departure), `|∂sG| ≤ helix·(1 + q)` and
   `|∂λG| ≤ max(L, Arc) + helix·q·(1 + |Δρ|/(4ρ_min))`, `helix` read at
   `ρ_max + arcSag`, where `q = c·|Δρ|/ρ_min ≤ 1`
   bounds `|∂sε| ≤ 2h·q` and `|∂λε| ≤ 2h·q·(1 + |Δρ|/(4ρ_min))`
   (`coil.CellProof.Swept`). The homotopy runs in plane coordinates, and
   `L` maps its swept set to one of exactly `|det L|` times its volume.

The mesh also says where that volume is (`agent-docs/tessellation-design.md`
§2.1). Every point `G` of a cell lies between `Tri`, within `maxRound` of the
held triangles, and `H`, within the cell's departure of `Tri`, so it lies
within `δ` of the box of the cell's four held corners. Each wall cell is one
`topo.ErrorCell`: that box grown by `δ`, holding `|det L|·CellProof.Swept`.
The first homotopy moves every point by at most `r ≤ δ`, so its volume is one
more cell, the box of all held corners grown by `δ`.

```text
volSymDiff = proofbound.SweptVolumeAllow(r, proofbound.PerturbedAreaUpperContext(M, r))
           + |det L| · N · Σ_chords CellProof.Swept
```

`symDiffOK` is true. No `Mesh.Bound × area` shortcut.

## 9. The thread use case

Both threads are a `Cut` whose tool is a coil. The cylinder stays what it
was built as; the coil is the mesh-path operand CD3 admits; the result is a
`facetedPayload` (`agent-docs/evaluator-design.md` §9).

**External thread.** A cylinder of radius `R` and height `L` from
`Revolve` or `Extrude`. In a sketch on a plane through the cylinder's
axis, draw the groove profile — a V or trapezoid whose root lies at radius
`R − depth` and whose mouth opens past `R` — beside a construction line on
the axis. `Coil` it with the thread's pitch over `turns` chosen so the coil
starts and ends INSIDE the cylinder's height: the coil's two caps then meet
the cylinder wall transversally and nothing is coplanar. `decad.Cut(cylinder,
coil).Do(ctx)`.

```go
coil, err := decad.Coil(doc, s, s.Profiles()[0], decad.SketchLine{Start: a, End: b},
    units.Millimeters(1.5), units.Scalar(8)).Do(ctx)
threaded, err := decad.Cut(cylinder, coil).Do(ctx)
```

A thread that runs out of the cylinder's end is a coil that crosses the end
plane: start the groove a fraction of a pitch outside it, or build the coil
longer than the cylinder, and let the boolean trim it. The cut then removes
`∫_Ω ρ·(Θ − max(0, −ζ/k)) dA` over the groove's part inside `R`, measured
from the end plane: `Θ·Q + M⁻/k`, with `M⁻ = ∫ρζ dA` over that part below
the plane. A coil's cap never lies in the cylinder's end plane: `Φ(Ω, θ)`
lies in a plane through the axis, the axis plane at angle `θ`. What is
refused is a cap flush with another face in that same half-plane, such as
the start cap of a cylinder revolved through half a turn from the coil's own
sketch plane: that is the coplanar contact the mesh boolean's hidden-tangency
gate refuses (`agent-docs/tessellation-design.md` §11), and the repair is to
start the coil, or the half turn, at another angle.

**Internal thread.** A block with a bore (an `Extrude` of an annular
profile, or a block minus a cylinder). The groove profile sits at the bore
wall with its root at `R + depth` and its mouth opening into the bore past
`R`. `Coil` and `Cut` as above.

**What the result reads.** The cylinder's interior `ρ ≤ R` is invariant
under the screw motion, so the material the cut removes is the screw sweep
of the CLIPPED profile `Ω ∩ {ρ ≤ R}` (external) or `Ω ∩ {ρ ≥ R}`
(internal), and its volume is `Θ · Q(clipped)` by CP4. For a `LineSeg`
profile the clipped region is a polygon whose moment is an exact rational,
so the expected result volume `V_cylinder − Θ·Q(clipped)` is a closed form
the test computes independently.

| Reading on the threaded body | Value |
|---|---|
| `Volume` | `Approximate`: the mesh boolean composes the cylinder operand's own chord `volSymDiff` at the pair tolerance, the coil's §8.2 term, and the rim terms of `agent-docs/faceted-vertex-bounds-design.md` §3. The published interval encloses the closed form above (`TestR6863b0e934416833`) |
| `Area`, `Centroid`, `Bounds` | `Approximate`, composed the same way |
| faces | `Faceted` throughout: a boolean result loses analytic identity (`agent-docs/api-design.md` §6.1) |
| `Verify` | `Validity` is `verifyrun.BodyValidityEvidence`'s structural boundary audit of the faceted result (every edge bounds two faces, every face has a loop). The faceted feature-scale guard of `agent-docs/payload-verification-design.md` §6.3 and §6.4 is design only, so validity does not read the crest-to-crest gap against `2·δ`. `Status` is the tolerance gate's answer over the composed bounds. The eight-turn end-reaching V-groove in `_gallery/thread.go` reads valid and `Suspect` on `Area`, `Volume` and `Centroid` |

The thread fixtures of `apitest/coil_test.go` (`TestR6863b0e934416833`; the external one is
also `examples/thread_cut_example_test.go`) assert one lump, a `Volume` interval that encloses the closed form,
and `ValidityValid`:

| Fixture | Closed form |
|---|---|
| external, `R = 5`, `L = 20` cylinder, groove root `4.1`, mouth `5.3`, one turn | `π·(500 − 2·Q(Ω ∩ {ρ ≤ 5}))` ≈ `1556.99 mm³` |
| internal, annulus `5 ≤ ρ ≤ 10`, 20 mm, groove root `5.9`, mouth `4.7`, one turn | `π·(1500 − 2·Q(Ω ∩ {ρ ≥ 5}))` ≈ `4696.82 mm³` |

The gallery cuts an eight-turn V-groove from an `R = 5`, `L = 14` cylinder, starting at `ζ = -0.375` so the cut
opens through its end. It checks held-mesh parity inside the groove and crest on opposite sides, including
quarter-pitch and half-pitch advances. These visual checks do not certify true-solid point membership. The model
specifies neither a standard thread nor a mating fit. At the default relative tolerance `1e-3` its `Area`,
`Volume` and `Centroid` bounds exceed their tolerance limits, so the valid body is `Suspect`, and
`_gallery/thread.go` requires exactly those three tolerance diagnostics.

The independent end-clipped volume of a `T`-turn cut from an `R = 5`, length-`L` cylinder is
`π·(25L − 2T·Q − (4/3)·M⁻)`, where `Q = ∫ρ dA` over the profile inside `ρ ≤ 5` and `M⁻ = ∫ρζ dA` over its
part below `ζ = 0`. The gallery's `T = 8` and `L = 14` make it `π·(350 − 16Q − (4/3)·M⁻)`. The screw sweep's
lower angle is `max(0, −ζ/k)`, with `k = 1.5/(2π)`; the turns do not overlap, and the upper end stays below the
blank's top. `TestR26cd10a98817d906` (`apitest/coil_test.go`) checks the same form on a two-turn cut
from an `L = 5` cylinder. It computes `Q` and `M⁻` over exact rational coordinates and requires the published
volume interval to hold the closed form at both endpoints of a π enclosure. This enclosure does not tighten the
body's reported bound or change its tolerance verdict.

**What the station count buys.** Raising the station count shrinks `δ` but does not make the eight-turn groove
`Sound`. The rims' amplification `(δ_coil + δ_cylinder)/sin θ` keeps the cylinder's own chord, the pair tolerance
`2e-5 ×` its diameter, as the floor once the coil's `δ` falls below it. Past 256 stations per turn the 8-turn
tool's crossing audit also exceeds `proofbound.MaxFacetPairTestsPerCall` (`8 × 10⁶`) by its enumeration's work,
although its candidate pairs stay under it. The triangle ceiling `loftmesh.MaxLoftAuditTriangles = 65 528`
admits 1024 stations per turn for that tool (`8 · 1024 · 6 + 2 = 49 154` triangles). The count stays 256.

A coil built directly (no boolean) reads Table CM: `Volume` within
`1e-16` relative, `Area` and `Centroid` tight, and `Bounds` within `δ`.

## 10. Determinism, cancellation and budgets

For coils exceeding the generic loft triangle ceiling, audit held triangles in
consecutive blocks of 2048. Build bounding-box trees over the actual held
triangles. Tiled walks read the tree nodes, member order and held world boxes.
Generic row and flat pair walks use separate flat box arrays. Reject strictly separated boxes.
Preflight all block and tree visits
against one 64 million scan ceiling and all retained pairs against one eight
million pair ceiling. A second traversal classifies the preflighted pairs.
The potential exact tables for block pairs with candidates have a shared
eight million facet ceiling, checked before the second traversal. The ceiling
counts every such table.
An ordinary same-block preflight can retain each candidate with the scan
debit at its callback, within an 8 MiB workspace cap. The second pass
replays the debit between the same callbacks and at the end of the tile.
A tile whose candidates do not fit runs the original second traversal,
as do cross-block tiles and checks with custom or replay meters.
For each candidate on the second traversal, charge the pair visit and apply
the Loft float certificates to the held vertices. A certificate can prove
separation or contact confined to the shared edge or shared vertex. If the
certificates give no verdict, compact the block pair's original vertex identities
and build its exact table on first use. Apply the generic exact contact rules
using that table for each unresolved pair in the block.
Finite-coordinate, index and collapsed-triangle checks precede both traversals.
The generic loft audit and its limits remain unchanged.

Equal profile record, axis, pitch, turns, hand and placement produce the
same stations, held table, triangle order, roles and readings: every trig
value is a fixed-precision enclosure's midpoint, and every float product and
sum of §5.3's station evaluation is rounded by an explicit conversion, so no
step reads a transcendental library or depends on FMA contraction. The build polls `ctx`
per station ring, inside the audit's pair loop, per segment of the area
sum and per piece of §11.1's bracket, and returns `ctx.Err()` unchanged.
CS8's caps bound `N` and the facet count before any allocation; the trig enclosure runs once per distinct
first-octant residual (at most `N + 1` fixed 200-bit series, 33 for a whole
number of turns at 256 stations per turn), every vertex costs a dozen
float operations, and the audit's work is charged against
`proofbound.MaxFacetPairTestsPerCall`. The crossing audit takes most of
`Build`'s time: its candidate enumeration and exact per-triangle tables, with
almost every pair decided by a float certificate (agent-docs/loft-design.md §6).

## 11. Increments

`Coil` is built in four layers, all present. Each layer's tests assert computed geometry against closed forms
(§13), and every bound fixture is shown to fail first: delete the leg it guards, watch the assertion go red,
restore it, and record the legs shown to fail in the test's own comment.

| Layer | Contents |
|---|---|
| **1** | `Coil`, `CoilCommand`, `CoilCommand.LeftHand`; Table CS; §5's construction over a `LineSeg` profile; Table CB; Table CM with `proofbound.LnInterval`, `AsinhInterval` and `SqrtFixed`; CD1 and CD7; the executable example `examples/coil_example_test.go` (a square-wire spring) |
| **2** | `internal/coilshell/tessellate.go`: CD2 with §5.4's `β`, §8.1 and §8.2; CD3, CD4 and CD9; the thread example `examples/thread_cut_example_test.go` |
| **3** | `ArcSeg` and `CircleSeg` profile segments: the profile station chain for an arc (loft §5.1's chord chain, so a cell is chorded in both directions), `sag` folding the profile chord's own departure as `arcSag`, the arc wall area by §11.1's bracket, `Arc3` rim edges. The chord count is a fixed `coilshell.ArcChordsPerTurn` per turn of arc (§5.3), where loft §5.1 walks a count up to a sagitta target, because the crossing audit's triangle ceiling, not the sagitta, decides what a coil of several turns can hold. A whole circle's rim is a closed `Circle3`, the edge contract every builder follows for a closed circle. A profile with an arc reads its region moments from the recorded region's bounded plane integrals (§7) |
| **4** | CD5: `coilPayload` in the planar pair admission and the planar snapshot |

Not implemented: `CoilChain`, `SurfaceResult` and modify operations on a coil (§1).

### 11.1 The arc wall area bracket (PR 3)

For an arc segment `ρ(φ) = c_ρ + r cos φ`, `ζ(φ) = c_ζ + r sin φ` the
integrand `sqrt(h(φ))`, `h = r²·ρ(φ)² + k²·r²·sin²φ`, has no elementary
antiderivative. Over each station sub-interval of the arc expand
`sqrt(h)` at the cell's `h_m` to second order: the linear and quadratic
terms integrate exactly (`h` and `h²` are trig polynomials, their
integrals certified sines and cosines at the ends), and the remainder
`|h − h_m|³ / (16·h_lo^{5/2})` is bounded by the cell's own `h` range.

`coil.ArcArea` reads it in the arc's own angle `α` about its centre, with
`A = e_r·(cos α, sin α)` and `B = A'`, so `ρ = ρ_c + r·A` and
`h = a₀ + a₁·A + a₂·A² + a₃·B²` with `a₀ = r²ρ_c²`, `a₁ = 2r³ρ_c`,
`a₂ = r⁴` and `a₃ = k²r²`. It cuts the arc into `coil.ArcAreaPieces = 1024`
equal pieces and reads `A` and `B` at every piece's two ends and midpoint:
a whole circle at exact turn fractions through `TurnSinCos`, read through one
`proofbound.TurnTrigMemo` per segment, an arc by
turning its `Start` direction step by step through one enclosed sine and
cosine of the step. Over a piece of width `Δ`, `h_m = g²` with `g` the
float nearest `√h` at the midpoint, so `√h_m` is exact; `∫A`, `∫A²`, `∫B²`,
`∫A³`, `∫A·B²`, `∫A⁴`, `∫B⁴` and `∫A²·B²` are closed forms in `Δ` and the
ends' `A` and `B` (`A = cos φ`, `B = −sin φ` up to a phase), so `∫h` and
`∫h²` are exact intervals. `|h'| = |a₁·B + (a₂ − a₃)·2A·B| ≤ |a₁| + |a₂ − a₃|`
bounds the drift from the midpoint, which gives both `|h − g²|` and
`h_lo` over the piece. Every per-piece enclosure is rounded outward onto a
`2⁻¹⁶⁰` grid. On §13's round wire the bracket's relative width is below `1e-9`.
The Taylor remainder is odd about each midpoint, so the true error cancels far
below the bound, and over four pieces the bound is what holds the bracket
around the integral.
The 1024 independent pieces run on up to four workers. Their exact rational
interval sums fold in piece order, so the result does not depend on the worker
count.

For a circle or arc, the eight station antiderivative intervals and their
weighted sums share exact integer denominators. Let `S` be the exponent of
the station grid. The antiderivatives use at most four station factors and
divide by 2, 3 or 8, so every endpoint lifts to `3·2^(4S+3)`. The weighted
sums multiply by coefficient intervals with at most two grid factors, so
their denominator is `3·2^(6S+3)`. Positive scaling commutes with the
endpoint subtraction. Otherwise the polynomial block keeps the order of
the interval operations and selects the minimum and maximum of the same
signed endpoint products. It converts the two integral intervals back to
rationals before the Taylor expression. The midpoint seed, remainder,
outward grid, worker fold and context polls keep their existing rules.

### 11.2 Files

| File | Owns |
|---|---|
| `coil.go` | `Coil`, `CoilCommand`, `LeftHand`, Table CS's gates in §4's order |
| `internal/coilshell/` | §5 and §8: stations, `β`, triangles, crossing audit, mesh proofs and the CD2 mesh (`Tessellate`); the coil payload and its placement (`Payload`, `BuildBody`); Table CB's topology and Table CM's four readings (`body.go`) |
| `internal/coil/` | station fractions and trig, the profile station chain (§5.3), the lift to axis coordinates, the segment area closed form, §11.1's arc bracket, the cell departure terms, §8.1 and §8.2's sums — every function pure over `big.Rat`/`RatInterval` inputs and unit-tested against hand values |
| `internal/proofbound/log.go` | `LnInterval`, `AsinhInterval` (§7.1) |

## 12. Coil and helical Sweep

`Coil` names the in-plane axis and the meridional region. Those inputs fix
the screw motion that cuts the thread profile. A start point off the axis
in the same plane would add no information to that operation.

A helical `Sweep` names a spatial centerline whose initial point fixes
its phase and radius. A fractional-turn endpoint can have coordinates that
require rounding to binary64. A following span shares the denoted endpoint
and tangent through the path record. Sweep's **Helical path**
section owns the shared derived endpoint and normal-section semantics.

The following restrictions concern the meridional Coil evaluator.

- **Reuse `r3.Screw.At` or `internal/sweeppath`'s screw pose as the
  geometry.** Those are float poses for the pair-sweep motion checker; a
  held station is an interval-enclosed point with a published rounding
  gap, never a float pose.
- **Prove simplicity by the facet audit.** CP5 is the proof; the audit
  proves the HELD shell embedded. A held crossing on a solid CP5 admits is
  CS9's `ErrUnsupported`, never `ErrDegenerate`.
- **Read `Volume` or `Area` off the held triangles.** The tetrahedron sum
  carries `δ·A`; the closed forms carry `1e-16`. The held table serves
  `Bounds`, topology and the mesh alone.
- **Refine the station count on an audit failure.** One count per turn
  count, decided before allocation; a loop that doubles until the audit
  passes makes the body's facet count depend on a predicate's outcome and
  the build's cost unbounded.
- **Admit a wide profile over one turn by a per-fibre test.** CS6's extent
  rule is sufficient and reject-only; a fibre test that ADMITS is an
  admission gate on decad's own arithmetic, which `CLAUDE.md` forbids.
- **Let a zero pitch reduce to `Revolve`.** Two spellings of one solid; CS4
  refuses and names the other verb.
- **Publish the wall as a `NURBSSurface`.** A helix is not rational; the
  wall would be a surface the variant's own contract says it is not.

## 13. Required tests

Every row asserts computed geometry or a proof bound. Each bound leg is deleted once and watched fail, and the
legs shown to fail are recorded in the test's own comment. Fixtures assert against the production path, never a
local model.

**Tests that exist.**

- `TestR98d1a86df49976ce` (`apitest/coil_test.go`): a `1 × 1` square section at `ρ ∈ [2, 3]`,
  `ζ ∈ [0, 1]` about the sketch's `V` axis, pitch `1.5`, `2` turns. `Volume` is within its bound of `10π`
  (bound plus `1e-12`), `Centroid` is within its bound of `(0, 2, 0)`, and `Bounds` spans `y ∈ [0, 4]`.
- `TestR6863b0e934416833` (same file): the external and the internal thread of §9, one turn
  each, give one lump, a `Volume` within bound of the closed form, and `ValidityValid`.
- `TestR26cd10a98817d906` (same file): §9's end-clipped volume.
- `TestR7aa1d90cafcad84b`: a round-wire spring (wire radius `0.5` at `ρ = 3`) publishes two
  `Circle3` rims of that radius and centre distance, and its mesh is boundary- and volume-verified.
- `TestR396e64bb44dd5443`: a slot profile's arc rims are `Arc3`, concave, of the expected radius,
  with the axis sign of the profile's arc orientation.
- `TestR3bd22771bec08104`: a whole-turn arc builds 3 faces and 2 edges, each a closed rim
  circle with two incident faces.
- `internal/coil/coil_test.go`: `TestR10d6e309098f3099`, `TestR7fff676f4602059b`,
  `TestR7549403dd778180f`, `TestRae1ab676522ff45e`, `TestRad479aa746555c6e` and
  `TestR916c2c311d8ebed0` pin §5.2, §7 and §5.4's terms; `TestRd6813c2b012557a1` pins
  the line station chain.
- `internal/coil/line_chords_test.go`: `TestR9e28b7de75329250` (the spring's annulus and band and a
  thread flank keep one chord), `TestR9cd2abb8fd7c9348` (shallow and steep radial lines at
  `ρ ∈ [3, 11]`, `ρ ∈ [2.5, 14]` and `ρ ∈ [2.7, 11.3]`, and one at `ρ ∈ [0.5, 3]`, take graded chords whose
  exact `coil.CellDepartureUpper` meets the target, or the target the ceiling raises, with `c = 1`),
  `TestR4ab0fef9aa260c16` (`LinePlan.MaxChords`) and `TestR8a20c7c224086450` (§5.3's line
  chords: exact corners, generated stations within their rounds, no sagitta, `Corners`).
- `TestRe1fc14136f0c931c` (`internal/coilshell/loops_test.go`): the profile
  `ρ ∈ [0.5, 3]` is chorded at 2 turns, and held at one chord per line at 20 turns and when a derived coil asks
  for whole lines.
- `TestRe8cebdf260813de7` (`apitest/coil_line_chords_test.go`): a rectangle `z ∈ [−5.4, 0]` at
  `ρ ∈ [3, 11]` and at `ρ ∈ [2.5, 14]`, rising `4 mm` over `32.5°` and over `3.5°`, reads `Bounds` within
  `0.003 mm`, `Volume` within bound of `Θ·Q`, and dense samples of both helicoidal walls within the mesh's
  bound. With chording off, the bound check fails on all four.
- `TestR0289ec0dc5184e88` (same file): a rectangle `ρ ∈ [2.7, 11.3]` falling `4 mm` per
  `3.5°` over `38°` builds inside the chorded wall budget, reads `Bounds` below `0.02 mm` (about `0.4 mm` with
  one chord per line) and `Volume` within bound of `Θ·Q`. With 256 chords per line the audit's pair ceiling
  refused it.
- `TestRe7121f5103adb344` and `TestR5bd8eeaeedb4fb02` (same file): each wedge,
  trimmed to `z ≥ −0.4` by `Intersect` with a slab, joins a revolved ring (`ρ ∈ [2.5, 14]` for the
  `ρ ∈ [3, 11]` wedge, `ρ ∈ [2, 14.5]` for the `ρ ∈ [2.5, 14]` wedge) under `WithChainTolerance(0.1 mm)`. The
  trimmed wedge and the union enclose their closed-form volumes, and the union's box bound stays below
  `0.05 mm`. With chording off, both steep cases refuse at the chain-depth gate.
- `internal/coil/arc_area_test.go`: `TestR0f8e5010fcbabdff` (§5.3's arc chords and refusals),
  `TestR7f74ebbccca3763e` (§11.1's bracket against an independent quadrature of a whole circle and a
  semicircle), `TestR2e13813162116042` and `TestR16ee9d4fadf2ad22`.
- `internal/coil/gate_test.go` (`TestRb623914a18c9f0ef`, `TestRcf146738a1c3f163`: CS4 and CS8's counts) and
  `internal/coil/side_test.go` (`TestRa14f1633f441be61`: CS5).
- `internal/proofbound/log_test.go`: `LnInterval`, `AsinhInterval` and `SqrtFixed` as §7.1 states.
- `TestR17d9fe08eb13eb72` (`internal/coilshell/tessellate_test.go`): the mesh equals the held
  shell with each vertex's `vertexBound` its `β`, `Bound` equal to `δ`, closed triangles, wall roles
  `side(i, k)` and cap roles, `SymDiffOK` true, the held mesh's signed volume within `VolSymDiff` of the Pappus
  volume, `VolSymDiff` below one percent of it, a positive `AreaSlack`, and `ErrUnsupported`-class refusals below
  `δ`.
- `TestR11722cb298e37a01` (`export/coil_test.go`): STL, 3MF and STEP of a spring.
- `TestR8f975f97240b8b15` and `TestRa96540976b4f898c`
  (`apitest/clearance_coil_test.go`): CD5's gap within its bound against a prism, and `Suspect` against a revolve.
- `_gallery/thread.go` renders the eight-turn end-reaching V-groove during gallery CI and requires `ValidityValid`,
  `Suspect`, and exactly `Area`, `Volume` and `Centroid` tolerance diagnostics.
- `examples/coil_example_test.go` and `examples/thread_cut_example_test.go` print the spring's and the external
  thread's volume.

**Specified, with no test that asserts it by this description.** Each stays a requirement.

- The square spring's two cylindrical bands read `8π` and `12π`, its two flat annular walls read
  `4π·∫₂³ sqrt(ρ² + k²) dρ` against an independent quadrature, `Bounds` encloses dense samples of `Φ` and exceeds
  them by at most `δ`, and the body has `6` faces, `12` edges and `8` vertices with two faces on every edge.
  Legs to show failing: the π enclosure, the asinh term, the `δ` widening.
- The same section at `2.5` turns: `Centroid` is `Approximate`, its transverse part is
  `(I/Q)·(sin Θ/Θ, (1 − cos Θ)/Θ)` with `sin Θ = 0`, `cos Θ = −1` exactly, and `Volume` is `12.5π`.
- `LeftHand()`: the right-hand readings with the `e_t` term negated, every held vertex the right-hand vertex
  mirrored in the sketch plane.
- A tilted `ConstructionAxis` in the plane: `Volume` and `Area` agree with the axis-aligned case within both
  bounds, and `Centroid` is `Approximate`.
- A hole loop sweeps to a void passage: `Volume` subtracts the hole's `Θ·Q` exactly, with one lump and one outer
  shell.
- Each Table CS row refuses with its sentinel before any commit, leaving the live set, order and next producer
  identity unchanged. CS5 at a profile touching the axis (`ErrDegenerate`) and at a straddling tilted axis
  (`ErrUnsupported`); CS6 at `H = pitch` with `turns = 1` (refuses) and `turns = 0.75` (builds); CS6 at a round
  wire whose diameter equals the pitch.
- Repeated construction and `Transform` under a rotation reproduce bit-identical held tables, roles and
  readings. `Transform` keeps `Volume` and `Area` within both bodies' bounds and maps `Centroid` within its bound;
  `Volume`'s exact enclosure holds `det L · 12.5π` and the start cap's `Area` holds `|L·U × L·V|`. Legs to show
  failing: the `|det L|` factor, the cap area's defect widening.
- §5.4's `β`: dense samples of every cell's true wall lie within the cell's facet bound of its two held
  triangles, on the square spring, a profile `ρ ∈ [2, 4]`, a profile `ρ ∈ [0.5, 3]` at 20 turns (one chord per
  line, `c < 1`), a profile whose middle band touches no annular wall, chorded lines, and arc chords. Legs to
  show failing: twist, sag, twist's `(1 − c)` part, `arcSag`.
- `Verify` on the spring: validity proven, every reading within the default tolerance, the gate diameter equal
  to the held diameter less `2δ`.
- The held mesh's area lies within `areaSlack` of `Area` on the spring, the profile `ρ ∈ [2, 4]` and the profile
  `ρ ∈ [0.5, 3]`. Legs to show failing: §8.2's wall homotopy, the arc legs of `CellProof.Swept` and
  `CellProof.Density`.
- The spring with a 60 mm coaxial core of radius `2.5`: `Verify` measures the overlap as `4.5π` and `Union`
  encloses `380.5π`. A union of a coil with a coaxial cylinder through its core encloses
  `V_cylinder + Θ·Q(Ω ∩ {ρ ≥ R})`.
- §9's external thread (`R = 5`, `L = 20`, a `60°` V of depth `0.9` at pitch `1.5`) has a watertight faceted mesh
  and the box holds the true extremes within its bound; the internal thread has the same enclosure with
  `Ω ∩ {ρ ≥ R}`. Leg to show failing: without the coil's arm in the pair tolerance, `Cut` refuses at the
  chain-depth gate.
- The cylinder meshed at the raised pair tolerance is coarser than at the diameter-derived one, and its mesh
  volume and area still lie within its own `volSymDiff` and `areaSlack` of `500π` and `250π`.
- A groove started `pitch/4` below the cylinder's end plane builds, and the cut's `Volume` encloses
  `π·(500 − 6Q − (4/3)·M⁻)` at three turns. A coil cap flush with the start cap of a cylinder revolved through
  half a turn, in either sense, refuses with the boolean's hidden-tangency code.
- `TestR26cd10a98817d906`'s leg to show failing: with the coil's per-turn advance scaled by `1.1`, the
  published interval no longer reaches the closed form.
- `MassProperties` of the spring settles at the ladder's first step and its mass encloses `density·10π`.
- The round-wire spring (wire radius `0.5` at `ρ = 3`, pitch `1.5`, `5` turns): `Volume` encloses
  `2π·5·3·π·0.25`, `Area` encloses an independent quadrature of the wall within a bound below `1e-9` relative,
  and its mesh volume lies within `volSymDiff` of `Θ·Q`.
- §11.1's bracket over a whole circle, a semicircle and an arc walked in reverse, below `1e-9` relative; over
  four pieces only the remainder holds it. Leg to show failing: the remainder.
- `Verify` `WithClearances` on a coil beside a prism reads a gap within `δ` of the hand-computed value; beside a
  revolve it reads `Suspect`.

## 14. Companion edits

Other documents point here for `Coil`:

- `agent-docs/api-design.md` §8 lists `Coil` and points here for its signature, axis and extent contract;
- `agent-docs/layout/` lists this document and every file of §11.2;
- `agent-docs/missing-features.md` records CS7's refusal of free-form, elliptical and trimmed profile segments;
- `doc.go`'s support map lists `Coil`;
- `agent-docs/evaluator-design.md` §11 points to §11's delivery summary;
- `agent-docs/tessellation-design.md` §2 and `agent-docs/payload-verification-design.md` §1 carry the
  `coilPayload` row;
- `agent-docs/sweep-design.md` owns the separate normal-section helical path.

No 2D answer this design needs is one `sketch` cannot give: the profile's axis-frame extremes and moments are
read off decad's own recorded walk exactly as `Revolve` reads them, and no hand-off to `sketch`, `r3` or `units`
is required.
