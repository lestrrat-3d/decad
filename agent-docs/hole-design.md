# Hole design

`Hole` cuts a round hole into a planar face of a solid. It is a feature-level entry point over tools the library
already builds and cuts: it adds placement, validation and an atomic commit, and no new geometry kernel. The public
contract is in `agent-docs/api-design.md` §8; this document owns the decisions behind it.

## 1. Contract

```go
func Hole(b *Body, face FaceSelector, at r3.Vec, diameter units.Value, depth HoleDepth) *HoleCommand
func HoleShaped(b *Body, face FaceSelector, at r3.Vec, shape HoleShape, depth HoleDepth) *HoleShapedCommand

func (c *HoleCommand) Head(head HoleHead) *HoleCommand
func (c *HoleCommand) Thread(thread HoleThread) *HoleCommand
func (c *HoleCommand) Draft(angle units.Value) *HoleCommand
func (c *HoleCommand) Do(ctx context.Context) (*Body, error)
```

`Hole` takes `face` (a `FaceSelector`), `at` (a world `r3.Vec`), `diameter` and `depth` (`ThroughHole` or
`BlindHole`). `Head` (`Counterbore` or `Countersink`), `Thread` (§8) and `Draft` (§9) are its optional methods.
`HoleShaped` takes a `shape` (`RectangularHole`, §5, `SlotHole`, §6, `PolygonHole`, §10, or `OutlineHole`, §13) in place
of the diameter and has no method, since a shaped hole takes no head, thread or draft (command rule M6). The command
form is `agent-docs/command-api-design.md`. `Do` retires `b` and returns the drilled body, tagged `OperationHole`.
A method value that is refused names its method as the diagnostic's subject.

| Decision | Rule |
|---|---|
| H1 | `Face` resolves under the exactly-one rule of `FaceSelector.SelectFaces`. The face MUST have an analytic `Plane` or `Cylinder` surface (§7); any other surface is `ErrUnsupported`. |
| H2 | `At` is a world point. `Frame.ToLocal` gives its plane coordinates. A point more than `holeplan.OnPlaneTol` (1e-6 mm) off the plane is `ErrDegenerate`; the point is never moved onto the plane. |
| H3 | The hole runs along the face's inward normal. The outward normal is `Face.NormalAt` at the plane origin. The tool sweeps against the frame normal exactly when that normal points outward. |
| H4 | `Diameter`, a blind `Depth`, a counterbore's diameter and depth, and a countersink's diameter are positive finite lengths. A countersink angle is the included angle, strictly between 0 and π. A violation is `ErrDegenerate`, or `ErrUnitKind` for a wrong unit kind. |
| H5 | A head must be wider than the hole. A counterbore must be shallower than the hole. A countersink's cone depth, `(Dhead/2 − D/2)/tan(angle/2)`, must be shallower than the hole. A violation is `ErrDegenerate`. |
| H6 | A through hole runs `holeplan.Reach` deep: the extent of the body's bounds behind the face, plus the bounds' own bound, plus `holeplan.ThroughMargin`. No tool face lies in a body face at the far side. |
| H7 | Every tool starts `holeplan.MouthMargin` outside the face. No tool face lies in the face plane, because a coplanar contact is `BooleanUnsupportedContact`. |
| H8 | `Body.LocatePoint` classifies points on the hole axis: a quarter of the bore in, then each a quarter as deep as the last, down to 1e-5 mm. `ErrDegenerate` needs a certified `PointOutside` at every depth. Any other answer, including an error, lets the hole proceed: the check can refuse and never admits. One depth is not enough, because a through hole's bore is as long as the body's bounding box and can reach far past a thin plate that was turned. |

## 2. Tools and the cut

- The bore is a circle sketched on the face frame moved `MouthMargin` outward, extruded inward by the bore depth plus
  `MouthMargin`.
- A counterbore is a second, wider circle extruded the same way by its depth plus `MouthMargin`.
- A countersink is a quadrilateral revolved a full turn about the hole axis. It is sketched on a plane holding the
  axis, with radial and outward-height coordinates. Its corners are the axis at the cone bottom, the bore radius at
  the cone bottom, the cone at an overshoot height of half the head diameter above the face, and the axis at that
  height. The cone's base never lies in the face plane (H7).
- The bore is cut first and the head second, so the head tool's inner part lies in empty space. An undrafted or tapped
  bore and its countersink are one tool instead: the revolved outline runs on down the bore's wall to the bore's end. Two
  tools would put the cone's foot exactly on the bore's rim. Their meshes do not share that circle, so slivers of the foot
  would stay behind as flat faces, and a thread's groove would find corners there that no proof covers.
- Each cut runs through `booleanBody` with no commit. The final body replaces `b` in one operation commit, and private tools never enter
  the live body set. A failure in any step removes the tools and leaves `b` live and the document unchanged.
- A tool is live in the document between its build and the removal. A concurrent `Document.Bodies` can see it.

## 3. Exactness

`Hole` returns what `Cut` returns for the same tools. A round hole is `Approximate` because no `CircleSeg` build is
exact (`agent-docs/prism-boolean-design.md` §7). The bore wall is one cylinder face and a countersink wall is one cone
face. On a plate that is one straight prism, countersunk holes clear of each other and of every wall stay exact too
(`agent-docs/coplanar-contact-design.md` §29.6). Any other countersink cut gives a faceted result, in which each planar
face of the body stays one face. Beside a drafted
bore the cone's foot is a flat ring of its own.

## 4. Not covered

- A hole in a face that is not an analytic plane or cylinder, or in a sheet. A draft in a hole on a cylindrical face.
- A noncircular hole other than `RectangularHole`, `SlotHole`, a regular `PolygonHole` and an `OutlineHole`, a threaded shaped hole, and a thread on a counterbore or countersink.
- Several holes in one call. Call `Hole` per hole, or build one hole and use `Patterned`.

## 5. Rectangular holes

`HoleShaped` replaces the round bore with its shape. `RectangularHole` holds `Width` and `Height` (positive lengths) and
`Angle`. The rectangle is centred on `At`, with `Width` along the face frame's U axis before `Angle` turns it
counter-clockwise about the hole axis.

| Decision | Rule |
|---|---|
| R1 | `HoleShaped` takes no diameter and has no `Head` method, so a shaped hole with either cannot be written. A nil shape is `ErrDegenerate`. |
| R2 | `Width` and `Height` are positive finite lengths and `Angle` is a finite angle. A violation is `ErrDegenerate`, or `ErrUnitKind` for a wrong unit kind. |
| R3 | Placement (H2, H3), depth (H6, H7) and the axis check (H8) are the round hole's. |
| R4 | The bore tool is the rectangle sketched on the mouth plane and extruded inward by the bore depth plus `holeplan.MouthMargin`. Its four corners are fixed sketch points joined by lines. |

The cut is a prism cut, so a rectangle turned by a multiple of a quarter turn about the face frame keeps the planar
walls of the prism classes. Every wall is a plane, and a blind hole adds one planar floor.

## 6. Slot holes

`SlotHole` holds `Length`, `Width` and `Angle`. The bore is a stadium: a strip `Width` wide whose two ends are half
circles, `Length` long end to end, centred on `At`. Its long axis lies along the face frame's U axis before `Angle`
turns it counter-clockwise about the hole axis.

| Decision | Rule |
|---|---|
| L1 | R1 and R3 apply. |
| L2 | `Length` and `Width` are positive finite lengths with `Length` greater than `Width`, and `Angle` is a finite angle. A violation is `ErrDegenerate`, or `ErrUnitKind` for a wrong unit kind. A `Length` equal to `Width` is a round hole and is refused. |
| L3 | The bore tool is the stadium sketched on the mouth plane and extruded inward as in R4. Two fixed lines join two counter-clockwise arcs about the end centres, which are `(Length − Width)/2` from the axis along the slot. |

The walls are two planes and two cylinders, so a slot hole is `Approximate` as a round hole is (§3).

## 7. Holes on a cylindrical face

A face that is an analytic `Cylinder` takes a radial hole: the axis runs along the radial line through `At`, into the
material, whether the face is a rod's outer wall or a bore's inner wall.

| Decision | Rule |
|---|---|
| Y1 | `At` lies within `holeplan.OnPlaneTol` of the cylinder's surface, a distance from its axis within 1e-6 mm of the radius, and not on the axis. A violation is `ErrDegenerate`. |
| Y2 | The site is the plane tangent to the cylinder at `At`, with the face's outward normal there as its normal. Placement, depth, reach and the axis check (H2 to H8) then read it as they read a plane. A blind `Depth` is measured from the surface at `At`. |
| Y3 | The tools start `holeplan.CurvedMargin` outside the tangent plane. A rod's wall falls away from the plane, so the margin is `holeplan.MouthMargin`. A bore's wall rises toward it by the sagitta `R − sqrt(R² − r²)` at distance `r`, so the margin is `MouthMargin` plus the sagitta of the largest radius the bore's section reaches, and no sliver of wall stands above the tool's start. |
| Y4 | The largest radius is half the diameter of a round hole or of its head if wider, half the diagonal of a `RectangularHole` and half the length of a `SlotHole`. In a bore it MUST be less than the bore's radius, or the hole is `ErrUnsupported`. |
| Y5 | A `Head` on a cylindrical face follows §11. |

A plain round hole, through or blind, with no head or thread keeps exact faces where the same `Cut` does, on a round rod,
a pipe or a round step of a turned part (`agent-docs/bored-shaft-design.md` §3). `combineTools` asks `deferredBars` for that
body first, and its mesh is built by the first reader that needs one. That mesh stands for the same solid and states its
area (`agent-docs/bored-shaft-design.md` §8). A later `Chamfer` or `Fillet` reads that mesh, so its area bound holds what
the blend adds and not the chording of the whole rod. Every other hole is a mesh Boolean's result, faceted, with the Cut's own
bounds. The tests compare volumes against integrals
computed independently: the chord of the rod weighted by the hole's section, and the wall's thickness weighted by the
hole's section.

## 8. Tapped holes

`HoleCommand.Thread` taps a round hole in the same commit that drills it.

```go
func NewHoleThread(pitch units.Value) HoleThread
func (t HoleThread) LeftHand() HoleThread
func (t HoleThread) Length(length units.Value) HoleThread
```

`HoleThread` is a value: `LeftHand` and `Length` return a changed copy, and a second `Length` replaces the first.

| Decision | Rule |
|---|---|
| X1 | The hole's `Diameter` is the thread's minor (tap drill) diameter, and the groove is the internal ISO profile of `agent-docs/thread-design.md` T5 about that bore. |
| X2 | The coil is built as `Thread` builds one, with its frame on the hole axis where the bore proper starts: the face for a plain hole, the floor of a counterbore, the bottom of a countersink's cone (`holeplan.Plan.HeadDepth`). Its V axis runs into the body, and the thread is right-handed unless `HoleThread.LeftHand` is called. |
| X3 | The coil is one more tool after the bore and its head. `combineTools` cuts the tools in order, so the thread is cut from the holed body and the whole is one `OperationHole` commit. A failure leaves the plate live and the document unchanged. |
| X4 | `Length` is measured from where the bore proper starts. Without a `Length` call the thread runs the whole bore: a through hole's groove runs out of its far end, and a blind hole's stops with the coil's flat end `0.01` of the pitch short of the bottom, because a groove that ended on the bottom would touch it at one point no mesh Boolean can place. A positive `Length` no longer than the bore stops the groove there likewise. A longer one is `ErrDegenerate`. |
| X5 | A `Pitch` that is zero is `ErrDegenerate`, a negative one `ErrNegativeMagnitude` and a wrong unit kind `ErrUnitKind`. A pitch too coarse for the bore, so that the groove reaches the axis, is `ErrDegenerate`. |
| X6 | A thread needs a round hole, and `HoleShaped` has no `Thread` method. A hole on a cylindrical face with a thread follows §12. |
| X7 | The groove under a counterbore's floor lies inside the counterbore's radius, so the head void holds the groove's start: a counterbore narrower than the thread's major diameter would be cut into by the groove and is the caller's to avoid. |

## 9. Drafted holes

`HoleCommand.Draft` leans the round bore's wall. It passes `Taper` to the `Extrude` that builds the bore tool, as
`agent-docs/modify-design.md` Part D §2 states it.

| Decision | Rule |
|---|---|
| Z1 | `Diameter` is the bore's diameter at the face. A positive `Draft` makes the bore narrower toward its bottom, with the radius `Diameter/2 − t·tan(Draft)` at the depth `t`, and a negative one wider. A zero angle, or no `Draft` call, is a straight bore. |
| Z2 | The tool starts `Margin` outside the face (H7) and the taper runs from there, so its circle is wider than the bore by `Margin·tan(Draft)`: the wall is then the stated diameter at the face (`holeplan.Plan.BoreDraft`, `holeCylinder`). |
| Z3 | A counterbore's or countersink's own tool is not drafted. The bore proper below a counterbore leans from the face, so its radius at the counterbore's floor is `Diameter/2 − HeadDepth·tan(Draft)`. |
| Z4 | `Draft` is read as a signed angle. A wrong unit kind is `ErrUnitKind`, a magnitude at or past a right angle is `ErrDegenerate`, and a draft that closes the bore before its bottom is the drafted `Extrude`'s own refusal, `ErrUnsupported`. |
| Z5 | A thread with a draft (a tapped hole is straight) and a draft in a hole on a cylindrical face are `ErrDegenerate` and `ErrUnsupported`. `HoleShaped` has no `Draft` method. |
| Z6 | `BossBore.Draft` is the same for a boss's pilot (`agent-docs/boss-design.md` §5). |

## 10. Polygonal holes

`PolygonHole` holds `Sides`, `AcrossFlats` and `Angle`. The bore is a regular polygon centred on `At`, built as `RectangularHole`'s is:
a prism over the polygon from `holeplan.Plan.Corners`.

| Decision | Rule |
|---|---|
| P1 | `Sides` is from 3 to 64: any other is `ErrDegenerate`. `AcrossFlats` is a positive length, the distance between two opposite flats of an even polygon and twice the inradius of any. `Angle` is an angle, so a zero value of no kind is `ErrUnitKind`: write `units.Degrees(0)`. |
| P2 | The corners lie at the circumradius `AcrossFlats / (2·cos(π/Sides))` from the axis, at the angles `Angle + π/Sides + 2π·i/Sides`, counter-clockwise from the face frame's U axis. With a zero `Angle` a flat faces +U, between the corners at ±π/Sides, whatever the number of sides. |
| P3 | The polygon replaces the round bore as `RectangularHole` does: `Diameter` stays zero, a head is `ErrDegenerate`, and a through or blind depth reads as for a round hole. The mouth margin and the reach gates take the circumradius as the largest radius of the bore (Y4). |
| P4 | The removed volume is `Sides · (AcrossFlats/2)² · tan(π/Sides) · depth`, which the tests compute independently, and the polygon's walls are planes. |

## 11. A head on a cylindrical face

A `Counterbore` or `Countersink` on a hole in a cylindrical face (§7) cuts its recess from the plane tangent to the
cylinder at `At`, the plane Y2 reads a blind `Depth` from.

| Decision | Rule |
|---|---|
| C1 | The head's depth is measured from the tangent plane, as the bore's is: a counterbore of depth `d` ends `d` from that plane along the hole axis, and a countersink's cone has its stated diameter in that plane and narrows from there. Where the wall of a rod has fallen away from the plane the recess is the shallower there, and where a bore's wall has risen toward it the recess takes the lens of wall between them. The head's gates of H5 to H7 are those of a plane. |
| C2 | Y3's margin reads the head's radius when it is wider than the bore, so the tools clear the wall as far out as the head reaches. A head as wide as a bore it starts in is `ErrUnsupported`, as Y4 says of the bore. |
| C3 | A countersink's cone rises at least that margin over the plane, so a bore's wall that has risen into it is cut. |
| C4 | The bore and its head are one cut. On the mesh path a second cut would meet a target that already holds the first cut's coarse mesh and be refused, so a counterbore's cylinders are united before the cut, and a countersink is one revolve of the bore and the cone together (§2). |
| C5 | The tests state the removed volume of each case from an integral over the hole's section of the length between the wall and the recess floor, the wall at `√(R² − y²)`, and require it inside the result's own bound. A counterbore wide enough that the wall rises more than `MouthMargin` toward the plane checks C2. |

## 12. A thread in a hole on a cylindrical face

`HoleCommand.Thread` taps a hole in a cylindrical face (§7) as it taps one in a plane (§8).

| Decision | Rule |
|---|---|
| T1 | The thread's frame, span and handedness are §8's, read from the tangent plane at `At`: the groove starts there, a head's floor if there is one, and runs the bore's depth or `HoleThread.Length`. The groove's first turn lies in the plane's side of the wall by the margin a plain hole takes (Y3). |
| T2 | The bore, its head and the coil are one cut by their union (C4): on the mesh path a second cut meets a target that already holds the first cut's coarse mesh and is refused. A united tool is coarser than a pair's tolerance on a thin rod, whose cylinder asks for a finer one, and the cut is then the evaluator's own `ErrUnsupported`, which leaves the body live. A bore's wall and a rod of radius 14 mm or more are cut. |
| T3 | The tests state the removed volume of a tapped blind hole as the bore's integral plus the groove's: the groove's axial overlap with the material along the hole axis, at each radius and angle about the bore, the angle taken from the cylinder's axis, and require it inside the result's own volume bound. A thin rod's refusal is tested as such. |

## 13. Outline holes

The shape of `HoleShaped` may be an `OutlineHole{Corners, Angle}`: an arbitrary simple polygon, such as a keyed or L-shaped bore.

| Decision | Rule |
|---|---|
| O1 | `Corners` are `Point2` values in millimetres in the face frame's U and V about the hole axis, in order round the polygon either way; `Angle` turns them counter-clockwise about the axis, as for the other shapes, and the zero `units.Value` is no turn. A shaped hole takes no `Diameter`, head or thread, as before. |
| O2 | The polygon has from 3 to 256 corners, all finite, encloses an area, repeats no corner, and no side crosses or touches a non-neighbouring one (`holeplan.checkOutline`, `segmentsTouch`): each failure is `ErrDegenerate`. The gate only rejects; the section the sketch closes is what the tool is cut from. |
| O3 | The bore is the same prism as a rectangular or regular polygonal one, from `Plan.Corners`, so depth, blind and through holes, the tool margin and the axis-inside-body check hold unchanged. On a cylindrical face the margin is taken from the farthest corner's distance from the axis (`Outline.Reach`). `Boss` does not take the shape. |
| O4 | The tests cut an L-shaped bore through a plate and read the volume (the bore's 48 mm² times the depth), the bounds, twelve plane faces and points in each arm, in the removed quadrant and past a side; the same bore listed clockwise and turned a quarter; a blind irregular triangle; and the refusals. A corner lying on another side is a refusal only this gate makes. |
