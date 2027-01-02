# decad API reference

This is the user-facing reference for the `decad` module. It names what the library offers and how the pieces fit.
Exact signatures and full behaviour live in the Go doc comments:
[pkg.go.dev/github.com/lestrrat-3d/decad](https://pkg.go.dev/github.com/lestrrat-3d/decad).
Runnable, output-checked usage lives in [`examples/`](../examples).
The values these functions take and return are described in [Data structures](data-structures.md).

Root-package identifiers carry the `decad.` prefix. `apitest/api_reference_test.go` checks that each one exists.

## Contents

- [Packages](#packages)
- [The modeling loop](#the-modeling-loop)
- [Conventions](#conventions)
- [Documents and bodies](#documents-and-bodies)
- [Concurrent build steps](#concurrent-build-steps)
- [Operation history and diagnostics](#operation-history-and-diagnostics)
- [Building bodies](#building-bodies)
- [Modifying bodies](#modifying-bodies)
- [Booleans](#booleans)
- [Copies, patterns, mirrors and placement](#copies-patterns-mirrors-and-placement)
- [Sheets and surfaces](#sheets-and-surfaces)
- [Selecting topology](#selecting-topology)
- [Reading bodies](#reading-bodies)
- [Verification](#verification)
- [Motion, linkages and contact](#motion-linkages-and-contact)
- [Parts, exploded views and diagrams](#parts-exploded-views-and-diagrams)
- [Import](#import)
- [Export](#export)
- [Errors](#errors)

## Packages

| Package | Purpose |
|---|---|
| `decad` | Documents, bodies, features, selectors, measurement and verification. |
| `decad/export` | Writes a body as STEP, IGES, STL, OBJ, 3MF or glTF, draws it as a PNG image, writes a 2D DXF drawing of it, or writes its print layers as G-code. |
| `decad/dynamics` | Rigid-body worlds, stepping and replayable timelines. |
| `decad/parts` | The parts and joints of a build: an exploded view and a connection diagram. |

decad builds on three sibling modules. `sketch` solves 2D profiles, `r3` supplies vectors, frames and transforms,
and `units` supplies typed quantities.

## The modeling loop

1. Solve a 2D profile in a `sketch.Sketch`.
2. Create a `decad.Document` with `decad.New`.
3. Turn the profile into a body with a feature command such as `decad.Extrude`, and run it with `Do(ctx)`.
4. Modify or combine bodies with further feature commands.
5. Call `Document.Verify` and gate on `Report.Passed`.
6. Read measurements, tessellate, or export.

The full loop is the executable example in `example_quickstart_test.go`.

## Conventions

### Immutable bodies

A `*decad.Body` never changes. A feature returns a new body and retires its inputs from the document.
`decad.Offset`, `decad.Copy`, `decad.MirroredCopy` and `decad.PatternCopies`, and their forms for several bodies, leave
their input live.

### Features build and methods ask

A feature is a command. A package function such as `decad.Fillet` takes the bodies and the mandatory inputs and
returns the command. Each optional input is a method that sets it and returns the same command. `Do(ctx)` runs the
command once and returns what the feature builds, usually `(*Body, error)`.

`Do` refuses a nil context before it reads any input, and a canceled context returns `ctx.Err()` unchanged with
nothing built. A command runs once: a second `Do` returns `decad.ErrConsumed`, so build a new command to retry.
Calling an option method twice keeps the second value.

Methods on bodies, faces and edges only read. A read that takes a context, such as `Body.Tessellate` or
`Document.Verify`, takes it first and its options last, as functional options.

### Typed quantities

Lengths, angles and tolerances are `units.Value`, for example `units.Millimeters(10)`. A bare `float64` is never a
measurement. Coordinates are `r3.Vec` in millimetres.

### Measurements carry their error

A `decad.Measurement` holds a value, a `decad.Exactness` (`decad.Exact` or `decad.Approximate`) and an absolute
error bound.

### Selectors, not indices

Features take queries such as `decad.Edges(decad.Convex())`, never an edge index.

### Sealed option sets

`decad.Extent`, `decad.AngularExtent`, `decad.Axis`, `decad.PatternSpec` and `decad.MirrorPlane` list every legal
variant, so an illegal combination does not compile.

### Loud failure

An unsupported or unprovable request returns an error wrapping a sentinel. It never returns a guessed body.
See [Errors](#errors).

### Concurrency

A `decad.Document` is not safe for concurrent mutation. Bodies are immutable and safe to read from any goroutine.
`Document.Bodies`, `RemoveCommand.Do` and `Document.Verify` may run concurrently with each other.
A feature command is not safe for concurrent use. When two goroutines call `Do` on one command, the feature runs
once and the other call returns `decad.ErrConsumed`.

`decad.RunSteps` builds independent parts of one model at the same time. See [Concurrent build steps](#concurrent-build-steps).

## Documents and bodies

| Identifier | Meaning |
|---|---|
| `decad.New` | Creates an empty `decad.Document`. |
| `Document.Bodies` | Lists the live bodies. |
| `Document.OperationHistory` | Returns an immutable snapshot of recorded successful modeling calls. |
| `Document.Root`, `Container.NewChild` | Read the document's root container and add named children to a container. A container groups sketches, planes and bodies and changes no geometry. `NewChild` refuses a name a sibling has. |
| `Container.ChildNamed`, `Container.NewUniqueChild` | `ChildNamed` returns the child with that name, adding it when missing. `NewUniqueChild` adds a child and, when a sibling has the name, appends " 2", " 3", ... |
| `Container.Name`, `Container.Parent`, `Container.Children`, `Container.Path` | Read a container's name, parent (nil for the root), children in creation order and its "/"-joined path. |
| `Container.AddSketch`, `Container.AddPlane` | Place a sketch or plane in a container, taking it out of the container it was in. Unplaced ones belong to the root. |
| `Container.Sketches`, `Container.Planes`, `Container.Bodies` | List a container's members in creation order. |
| `Document.ContainerOf`, `Document.ContainerOfSketch` | Read the container of a body or a sketch. |
| `Container.AddBody` | Places a live body in the container, taking it out of the container it was in, and changes nothing else. |
| `Container.Remove` | Deletes an empty container: one with no child container, sketch, plane or live body. It moves no member. The root cannot be removed. |
| `Document.VerifyContainers`, `decad.ContainerReport`, `decad.ErrContainerLayout` | Report live bodies left directly in the root and non-root containers holding no bodies beneath them. `Passed` and `Err` summarise the report. |
| `decad.Remove(b)` | Retires a body from its document. `Do` returns only an error, refuses a nil body or a body with no document with `decad.ErrDegenerate`, and returns `decad.ErrRetiredBody` for a retired one. A canceled context returns `ctx.Err()` and removes nothing, so a cleanup `Remove` after a canceled call needs `context.WithoutCancel(ctx)`. |
| `decad.Body` | An immutable solid or sheet. |
| `decad.BodyKind` | `decad.BodySolid` or `decad.BodySheet`. `Body.Kind` and `Body.IsSolid` read it. |

## Concurrent build steps

`decad.RunSteps(ctx, doc, steps, opts...)` runs `[]decad.Step` on one document and returns when every step has
finished. Each step makes every decad call on the document through the `ctx` its `Build` receives.

- A step sees the bodies that were live when `RunSteps` began and the bodies it built. It never sees another step's.
- A step may read a body from before the run (copy it, stop an extent at it, `Verify` it) but may only consume bodies
  it built. Using a body another step built, or an outer ctx, is `decad.ErrStepScope`.
- `Remove`, a `Container` mutation, `Param`, `Expr` and `ParamInt` cannot name their step, so they are refused while
  steps run. `Remove` of a body the step built passes through its ctx.
- Each step draws its identities from its own block, so ids, `Bodies()` order and mesh bits are the same for every
  worker count. When `RunSteps` returns, `Bodies()`, `OperationHistory()` and every `Container` list the earlier
  bodies first, then step 0's, then step 1's.
- While steps run, `Bodies`, `OperationHistory`, `VerifyContainers` and a `Verify` made without a step's ctx see only
  the bodies live before the run.
- Every step runs, also after one fails. `RunSteps` returns the failures joined in step order.

| Identifier | Meaning |
|---|---|
| `decad.RunSteps`, `decad.Step` | Run the steps of a build. `Step.Name` labels errors and `Step.Build` makes the bodies. |
| `decad.WithStepWorkers(n)` | Runs at most `n` steps at a time. The default is `runtime.GOMAXPROCS(0)`. The count never changes a result. |
| `decad.WithStepIdentities(n)` | Gives each step `n` identities of each kind. The default is `1 << 32`. A step that uses them up gets `decad.ErrStepIdentities`. |

## Operation history and diagnostics

`Document.OperationHistory` snapshots recorded calls in commit order. Use
`Operations`, `Producer` and `Consumers` to inspect body dependencies, including
retired bodies. Each operation reports its public kind, ordered body inputs and
outputs. `FaceSuccessors` reports `HistoryUnknown` when the operation has no
complete face map.

Every document records successful public body-producing calls and successful `Remove` calls. Temporary tools used
inside `Hole`, `WebPath` and `Emboss` do not create separate history entries. A failed or canceled call creates
no entry. History collection has no option.

`Body.OperationDiagnostics` returns warnings attached to the call that created
the body. An accepted shifted Boolean retry reports `OpDiagGapShiftApplied`
with its charged displacement bound. A Boolean that uses a configured chain
allowance reports `OpDiagChainAllowanceApplied` with the touched bound, pair
chord limit and allowance. A tolerant Stitch merge reports
`OpDiagStitchMergeApplied` with its charged displacement bound. Calls that make
no reported adjustment return an empty warning slice. A held-mesh repair that
uses its positive-reach stage reports `OpDiagEmbeddingReachApplied` with the
repair's displacement bound; ordinary coordinate rounding does not add it.
An empty Boolean result after an accepted shift includes both the empty-result
failure and the shift warning on its error.

Use `errors.As` with `OperationDiagnosticError` to inspect structured reasons,
including through caller `%w` wrapping. `BooleanError` and `SelectionError`
keep their concrete types. `OperationError` wraps other mapped Decad errors and
preserves `errors.Is` behavior. Cancellation and deadline errors pass through
unchanged. Existing bounded work-limit refusals report their resource and
observed and maximum counts when the producer knows them. See
`Example_xe4b3d5c6cdd6641c` for code-based branching.

## Building bodies

Section-fed features accept a closed `*sketch.Profile`, which builds a solid, or an open `*sketch.Chain`, which builds
a sheet. The `decad.Section` type constraint covers both.

| Function | Builds |
|---|---|
| `decad.Extrude(d, s, sec, e)` | A prism along the sketch normal, sized by a `decad.Extent`. `ExtrudeCommand.StartOffset` starts it off the sketch plane, `ExtrudeCommand.Taper` leans the walls and `ExtrudeCommand.SurfaceResult` builds a sheet. |
| `decad.Revolve(d, s, sec, axis, a)` | A solid of revolution about a `decad.Axis`, sized by a `decad.AngularExtent`. `RevolveCommand.SurfaceResult` builds a sheet. A section that touches the axis at a corner, with no side along it, builds a solid below a full turn; over a full turn or as a sheet the surface would pinch to a point there, and `Do` returns `ErrDegenerate`. |
| `decad.SheetMetal(d, thickness, innerRadius, width, legs, bends)` | A bent strip of flat legs and circular bends as a solid. `Do` returns the body and a `decad.SheetMetalReport` with its flat pattern length, from the K-factor 0.44 or the one `SheetMetalCommand.KFactor` sets. An error from `Do` carries `OperationSheetMetal`, and the history records the strip's `OperationExtrude`. |
| `decad.Sweep(d, s, sec, path)` | A section moved along a `*decad.Path`. `SweepCommand.Twist` turns the section as it travels, `SweepCommand.MitredJoins` admits corners, `SweepCommand.SectionScale` states a factor per span and `SweepCommand.SurfaceResult` builds a sheet. |
| `decad.Loft(d, s0, p0, s1, p1)` | A ruled solid between two profiles on different planes. `LoftCommand.Alignment` and `LoftCommand.Splits` state the correspondence, which may join a line, an arc and a piece of a circle to one another (a square lofts to a circle once one side is cut at its middle and the circle at its eighths 1, 3, 5 and 7), and `LoftCommand.SurfaceResult` builds a sheet. A curved side may be built from straight chords: each wall face's area and rim's length then read those straight pieces, while a cap's area bound and the body's readings cover the recorded curve. A cap `Chamfer` of such a Loft offsets the straight polygon and charges the curve to the body only. The curve term widens a cap's area bound: a finite one can exceed a `Verify` tolerance, and where it is no longer finite `Unstitch` and `Stitch` refuse the derived body. `Body.Area` of a sheet of Loft pieces is the sum of the pieces' own areas, each counted as often as the sheet holds it; a `Stitch` that merges corners widens the bounds and keeps those areas. A piece of such a face, alone or stitched, keeps its corners as its box's `Min` and `Max` and adds to the `Bound` how far the face may lie from its chords; its `DistanceToPoint` and `ClosestPoint` bounds cover the same. `Verify` widens such a sheet's gap from a solid by it, and leaves held faces that cross undecided. STEP writes such a sheet as facets, which hold the chords. A cap of such a Loft keeps the allowance as an unstitched piece and in one `Stitch` of pieces that moves none of its corners. A weld that moves a corner, a second `Stitch` or `PatchEdges` gives it new triangles, and that sheet refuses as follows. So after `decad.PatchEdges` of a sheet holding such a cap, as to fill the hole of an unstitched holed cap, the result has no box, mesh or face distance. No allowance is proven for a cap `Chamfer` of a curved Loft, so a sheet of its pieces too refuses with `ErrUnsupported`: `Bounds`, `Tessellate`, `DistanceToPoint`, `ClosestPoint`, and every export and body file. `Verify` leaves its pairs undecided, and its body report states the box with an infinite `Bound`, so the body is `Suspect`. |
| `decad.LoftChain(d, s0, c0, s1, c1)` | A ruled sheet between two open chains. |
| `decad.LoftSections(d, sections...)` | A smooth solid through three or more profiles. Three whole circles on one axis along X, Y or Z become one exact turned body, whose radius is the parabola in height through the three radii. Other sections include fitted-edge sections that turn about the plane origin, whose volume, area and centroid are read from the exact wall rather than the mesh, and a four-arc circular section transitioning to fitted-edge sections. `LoftSectionsCommand.CircularCorrespondence` gives a circular-to-spline loft caller-supplied rational quarter correspondence maps. |
| `decad.LoftFaces(sections)` | A solid through ordered cap faces. `decad.LoftFacesToCone(sections, cone, radial)` ends it with a section tangent to a cone. |
| `decad.LoftFromPoint(d, apex, s, p)` | A solid from an apex point to a profile. |
| `decad.PatchProfile(d, s, p)` | A one-face sheet on the sketch plane from a profile. |
| `decad.Coil(d, s, p, axis, pitch, turns)` | A profile moved along a screw motion, such as a thread or spring. `CoilCommand.LeftHand` turns it left-handed. |
| `decad.ConeFromFace(body, face, far)` | The cone that extends a face's straight meridian. |

### Extents

`decad.Extent` is what `decad.Extrude` accepts: `decad.Distance`, `decad.Symmetric`, `decad.TwoSided`,
`decad.ThroughAll` and `decad.ToFace`. `Extrude` to a planar face of a mesh solid that is tilted from the sweep cuts the extrusion at the face's plane, if the face is a convex outline holding the whole profile seen along the sweep. To a tilted wall or cap of an extruded solid, or a tilted chamfer face with exact corners, it gives an exact body with a slanted planar end, for a profile of lines, arcs and circles. A tilted stop face must hold the whole profile, seen along the sweep; a square stop face stops the sweep at its whole plane. A `decad.Direction` is `decad.Along` or `decad.Against` the sketch normal.
`decad.Between` joins two placements along a screw path for motion checks.

`decad.AngularExtent` is what `decad.Revolve` accepts: `decad.FullRevolution`, `decad.AngleExtent`,
`decad.SymmetricAngle`, `decad.TwoSidedAngle` and `decad.ToFaceAngular`. A stated angle within `1e-12` rad of a
full turn builds the same closed body as `decad.FullRevolution`.

### Axes and paths

A revolve or coil axis is a `decad.SketchLine`, a `decad.ConstructionAxis` or a `decad.EdgeAxis`.
Build a sweep path with `decad.NewPath` and `decad.LineTo`, `decad.ArcThrough`, `decad.ArcAround`,
or `decad.Helix` segments.
`ArcAround` takes a center, an oriented axis, and an endpoint. The start and end must have equal nonzero
distances from the center and lie perpendicular to the axis. The positive turn about the axis is less than one full turn.
The points may carry the rounding of decimal coordinates or of a turned plane. `Sweep` then builds the tangent path they
stand for and adds the difference to the bounds of every reading.

`Helix` takes `AxisPoint` and the oriented `Axis`, a positive length as `Pitch`, and positive dimensionless `Turns`.
The path's preceding point fixes the helix radius and starting angle. Set `LeftHand` to reverse winding while
keeping the axial advance. `Path.WithTangentExtensions(before, after)` takes two lengths and returns a new
path with the same helix. A positive length adds an extension along the exact endpoint tangent. A zero length
omits it. `Path.Segments` reports each extension as a `TangentLine`. Use `SweepCommand.AttachAtPathStart` with
a whole circle centered on the sketch origin.

A wire that reaches the center of curvature returns `ErrDegenerate`. The interval separation check returns
`ErrUnsupported` when it cannot prove a gap between distant parts of the path, including overlapping turns
or crossing tangent extensions.

`Coil`, a helical `Sweep`, a mitred or scaled `Sweep`, and a `Union`, `Cut` or `Intersect` that builds a mesh do not
check that the built mesh is free of contact with itself, and neither does an operation that takes such a body.
The check runs only in the `Verify` family: `Document.Verify`, `Document.VerifyMotion`, `Document.VerifyLinkage` and `Document.VerifyJointBox`.
A helical `Sweep` is judged without its mesh, and after that the first call that relies on the mesh runs the mesh's check. `Document.Verify`
reports a mitred or scaled sweep whose faces cross as invalid, and every other failure as validity undecided. The
other three judge each body the same way.

Until one of these has run the check, other calls answer as follows. For `parts` there is one rule: a result whose
`Unproven` list is not empty describes the bodies as built, and none of its fields is a finding. Run `Document.Verify`
and ask again. `BOM`, `JointReport`, `Exploded` and `Views` have that list.

- `Body.Volume`, `Body.Bounds` and `Document.IntersectionVolume` describe a body as its operations built it.
- `Document.ContactPair`, `Document.SweepPair` and `Document.SweptBox` return `ErrUnsupported`, because each answer is a
  proof about the body. `Document.ProvePairSeparated` returns false. `dynamics.World.Step` is `Undecided` with
  `StepTravelUnbounded`, and its `Trace` holds no state: `Trace.Sample` is `dynamics.ErrUnsupported` at time zero too.
  `Timeline.Sample` refuses the start state of a timeline with no advanced step in the same way.
- `Body.Section` returns `ErrUnsupported` for a section it cuts from the mesh, such as that of a `SolidFromMesh` body. A
  section that follows from a record, such as a prism's or a Boolean's operands, answers without `Verify`.
- `parts.Set.Check` leaves every joint of the body that it judges `Undecided`, without a measurement or a witness, and
  names the part in `JointReport.Unproven`.
- `parts.Set.Explode` draws the same layout and states no finding about any part. `Exploded.Unproven` names the parts
  to verify. Every path is `PathUnproven`, every `Blocker` is empty, and every `Clearance`, `Leader.Separation` and
  `BlockedPair.Height` is the zero `Value`. A pair missing from `Overlaps` is then not proven apart.
  `Exploded.Hidden` returns `ErrUnsupported`, because an empty list would say that no part hides another.
- `parts.Set.BOM` leaves `Volume` and `Mass` nil in the body's row and names the part in `BOM.Unproven`, and
  `parts.Set.Infer` gives `Measured` an infinite `Bound`.
- `parts.Set.Views` names the part in `Views.Unproven`. `PartView.Bounds` is then the box of the body as built, also when
  it reads `Exact`.
- `parts.Set.Linkage` returns `ErrUnsupported` when it needs an axis or slot direction read from the body's faces. A
  joint's declared `Axis` or `Direction` does not wait.
- `parts.Summary.WriteMarkdown` names these parts under the bill of materials, the joints and the exploded view.
- Once `Verify` has found a check failing, `Check`, `Explode`, `Exploded.Hidden`, `Infer`, `Views`, `BOM`, `Linkage`
  (where it reads the faces), `Timeline.Sample` (at an unadvanced start) and `Summary.WriteMarkdown` return that check's
  error.
- `Body.Tessellate` returns a mesh whose `BoundaryVerified` and `VolumeVerified` are false. STEP and IGES write that
  mesh.
- `Body.SectionOutline` returns `ErrUnsupported`. So do `DistanceToPoint` and `ClosestPoint` for a point that needs the
  mesh, and `Body.LocatePoint` returns `PointUndecided` for one. They need a verified mesh, so call `Verify` first.
- `Body.MassProperties` returns `ErrUnsupported` for a body it reads from its mesh, such as a mesh Boolean or a retained
  blend. Call `Verify` first. A prism, sweep, cup or revolve that it integrates from its own record answers without
  `Verify`, as does a plate with exact turned holes or bosses, a stacked prism, a turned shaft with flats, or a round
  shaft or pipe with round bores cut through or into it (not crossing round bars). `dynamics.NewWorld` returns `ErrUnsupported` for any body with a `Density` and an unrun check.

After a failed check, `Body.Tessellate` at `VerifyBoundary` or above, the section and point queries that read the
mesh, STEP, IGES, `MassProperties` and the contact queries forward the error that the check returned.

The joins, bores and mirrored bores of `LoftSections` and `LoftFromPoint` teeth, pattern joins and their root
fillets, sector unions of a `Revolve` with its teeth, their bores and their trim cuts, and a `Revolve` meshed inside an operation
follow the same rule. None of them checks the built mesh for contact with itself. `Document.Verify` reports a
failure as validity undecided, and `Body.Tessellate` at `VerifyBoundary` or above returns it as an error. A
result that passes through its own faces therefore builds and reports success.

`Loft`, `LoftChain`, `LoftSections`, `LoftFromPoint`, `LoftFaces`, a twisted `Sweep` and the `Shell` of one follow the
same rule. A crossing loft correspondence or a folded twisted wall therefore builds. `Verify` reports it as invalid for
`Loft`, `LoftChain` and a twisted `Sweep`, and as validity undecided for the others.

A `Fillet` or `Chamfer` of a mesh solid follows the same rule. It does not check whether the new faces meet another
part of the body, such as a cavity beside the edge, or lie closer to one than the body's bounds can separate.
`Document.Verify` reports either as validity undecided and names the point. Where the other part leaves no closed mesh
to build, the operation still returns an error.

A Boolean or a placement rounds its corners to `float64`. A spike or fin whose foot is thinner than that rounding can
resolve is dropped from the result. The operation succeeds, and `Document.Verify` reports the body's validity as
undecided, because the body's bounds do not reach the lost tip. Every body built from that result reports the same,
including an `Intersect` that keeps only a region away from the spike.

A twisted `Sweep` along one straight line picks its number of ruled cells from the section and the angle, so that the
faces of each cell cannot cross. A thin section or a large angle takes more cells. A section that would need more than
64 cells returns `ErrUnsupported`. This rule does not cover the line-and-arc path, whose straight span is one cell:
a wide, thin section can cross itself there, and `Verify` reports it as invalid.

A helical sweep makes its mesh when a call first needs one. The standard mesh has 96 stations a turn, and at most 1020. A path
of more than 10.625 turns spaces them wider, so its mesh bound is larger. For example, a 5 mm helix radius and 1 mm wire
radius with 3 mm pitch, a half turn, and two 5 mm tangent extensions give a bound of about 0.0112 mm. A finer chord gets a
mesh with more stations and more chords around the wire, up to 262144 triangles. `Tessellate`, STEP and a mesh Boolean such as
`Union` or `Cut` refuse a chord that needs more, and the error names the smallest tolerance that is accepted. For a 1.5 mm
wire on a 10 mm helix radius that is about 0.0009 mm for 2 turns and 0.0085 mm for 20.

### Feature methods

Each command declares its own methods. A method called twice keeps the second call.

| Method | Command |
|---|---|
| `StartOffset`, `Taper` | `ExtrudeCommand`, `CutExtrudeCommand`, `CutExtrudeBodiesCommand` |
| `Alignment`, `Splits` | `LoftCommand` |
| `CircularCorrespondence` | `LoftSectionsCommand` |
| `MitredJoins`, `SectionScale`, `Twist` | `SweepCommand` |
| `AttachAtPathStart` | `SweepCommand` places a centered circle normal to the start of a helical path. |
| `LeftHand` | `CoilCommand` |
| `RimFillet`, `Draft` | `EmbossCommand` |
| `Draft`, `Overrun` | `WebPathCommand` |
| `SurfaceResult` | `ExtrudeCommand`, `RevolveCommand`, `SweepCommand`, `LoftCommand`: build a sheet instead of a solid. |

`LoftChainCommand`, `LoftFromPointCommand`, `LoftFacesCommand`, `PatchProfileCommand`, `CutRevolveCommand` and `CutRevolveBodiesCommand`
have no method.

`StartOffset(d)` takes a signed length along the sketch plane's normal, positive on the `decad.Along` side. The sweep
starts on the plane that far from the sketch plane: a distance runs from it, a `ThroughAll` or `ToFace` stop lies beyond
it, and a `Taper` leans the walls from it. The result is what a sketch on a plane offset by `d` would extrude. A
`ToFace` stop at a face tilted from the sweep or at a face of a faceted body, and a bounded `Body.Section` profile, take
an offset too; a tilted stop face must lie wholly beyond or wholly behind the offset plane where the sweep meets it.

## Modifying bodies

Each of these returns a new body and retires its input.

| Function | Effect |
|---|---|
| `decad.Fillet(b, sel, r)` | Rounds selected edges with a tangent arc of a given radius. Three square edges at one corner, two convex and one concave or the reverse, such as a notch shoulder, round into a smooth torus corner. A Boolean result may show an edge inside one round wall, where the circle starts; `Fillet` and `Chamfer` pass over it when other edges are selected with it. On a mesh solid, straight edges that meet end to end on one face at right-angle corners, such as a box's top loop, are rounded together and their arcs meet in a mitre at each corner; three edges meeting at a corner of three perpendicular faces end in a sphere octant. Complete loops of adjacent planar faces round together, with a sphere octant where three rounded edges meet. The whole top or bottom rim of joined prisms of one height, such as a cylinder united with a box, rounds as one exact blend, with the small uncertainty of where the outlines cross carried into the bounds. Select every edge of the rim; a cylinder's arc that comes in two edges is one wall in the result. A closed rim where two spheres cross on a mesh solid, such as two united balls, rounds with a torus. On a loft, a radius that consumes a short line between a circle and a fit spline removes the line: the arc touches the fit spline, or, where the fit spline turns away from the arc, ends at the line's far end and leaves a corner there no sharper than the line's own. A loft's two sections may differ, such as a helical gear outline lofted to the same outline turned about its axis, when they have the same kinds of curves in the same order; each section's selected corner gets its own tangent arc of the radius. Where `Fillet` cannot round the named edges alone, it runs again as `FilletCommand.TangentChain` does, taking the edges that continue them tangentially. A `Union` of crossing cylinders of different heights splits a rim into arcs where the cylinders meet; select every arc, or one arc with `TangentChain`, to round the rim. On a `Sweep` of one circle along several segments, such as a bent pipe, an end rim rounds (and `Chamfer` bevels it evenly) where the end segment is straight and longer than the radius. A straight edge that ends on an earlier chamfer, or on a wall that meets it at a slant, also rounds on an exact Boolean or edge-blend result, and a prism cap edge that ends that way and the other routes refuse; these results are held as triangles with plane and cylinder faces, not as exact records. |
| `decad.Chamfer(b, sel, d)` | Bevels selected edges. A chamfer of a flat face's whole loops also takes straight edges whose walls lean in or out, and the flat bevel of an earlier chamfer. `ChamferCommand.Asymmetric` sets a second distance. Around a whole cap loop, the bevels of two straight walls meet in a mitre at every corner, inward ones such as a square hole's mouth included; an inward corner beside a circular wall is a cone, as is every inward corner of the call where a mitre would reach other material or the outline is known only to within a small distance. The whole top or bottom rim of joined prisms of one height bevels as `Fillet` rounds it. Selecting the whole outer cap loop of a prism whose section is a smooth chain of fit splines bevels it within a measured ratio of the ideal chamfer, with one flat-faceted bevel per segment, or as a cut when the prism has holes that are not round or its bevel cannot be meshed directly. Several convex edges that share corners, on an axis-square mesh solid or on an exact Boolean result, are bevelled as the solid less each edge's wedge, and several concave ones whose ends lie in material or open to air as the solid plus each edge's wedge; where three such edges meet, a flat triangle through the points where the chamfer lines on the three faces meet closes the corner. Selecting both whole outer cap loops of a straight loft with matching sections bevels its held polygon. Drawn on the XY directions with both section origins on the Z axis, a height that rounds widens the upper level's bounds; on other frames the upper cap's corners are not proven against the drawn section. Selecting one whole outer cap loop or both of a straight loft, such as a helical gear outline lofted to the same outline turned about its axis or the top rim of a tapered octagon, or of a `LoftSections` through three homothetic sections drawn with straight lines, bevels its held facets (two matching sections with both loops selected bevel as above), with or without a centered through-bore: each cap is inset by the distance and joined by a band to the walls cut at that height, and the bore stays sharp. The same holds for such a loft joined to its mirror image, as for a herringbone gear, including after its through-bore. Selecting whole loops of lines and arcs with sharp corners on a flat face of a mesh Boolean result, such as the windows of a cover, bevels them by cutting with a polyhedral cutter, with the Cut's faceted readings. An edge that ends at a tangent junction takes the edges that continue it tangentially, as `ChamferCommand.TangentChain` does; along a prism's outer outline, such as a box with rounded upright edges, the bevel is a plane along each line and a cone along each arc. A tangent chain of a mesh Boolean result that runs over several flat faces, such as the rim of a bar rounded about different axes at its two ends or of a slot through its rounded end, is bevelled with one setback as a plane along each line and a cone along each arc, also where it ends on an earlier bevel; a chain whose faces state a displacement is bevelled by cutting with the bevel's section swept along the chain, with the Cut's faceted readings. On a straight prism whose section is one convex polygon, an `Asymmetric` chamfer of cap edges short of a whole loop builds, and a later `Chamfer` of that result's remaining cap edges rebuilds both sets of bevels, with the Cut's faceted readings. Two such calls give the same body whenever both orders build and each call selects at least two cap edges, or one cap edge that the single-edge routes refuse; a first call on one cap edge that those routes build leaves nothing for a later call to rebuild from. A cutter's own checks run in `Verify`, which reports validity undecided when one fails. One straight rim edge of a pocket or a through opening with square corners bevels exactly, the bevel ending on the walls beside it; a second rim edge is refused. The twelve straight edges of an axis-aligned box bevel in one call, with a flat triangle cutting off each corner where three bevels would otherwise come to a point; holes and pockets inside the box stay as they were, or have their own selected edges bevelled in the same call, and one that reaches a bevel is refused. On an axis-square shell or mesh Boolean result, a cavity may also reach into a corner triangle, which then opens into it, as in a closed 40 mm hollow box of wall 3.5 mm chamfered by 6 mm; a cavity within about `d/32` of a bevel is refused. On another straight prism, side edges selected with whole cap loops bevel in one call; where an outline corner of interior angle 120° or more has its side edge and both cap edges selected, the face closing the corner takes a cap setback of `d·sin(θ/2)`, as OpenCASCADE builds it, and a sharper corner keeps `d`. Fewer of those twelve edges, such as a top edge with the upright edge it meets, also bevel in one call: two bevels that meet end in a mitre, three that meet end on a corner triangle, and a later `Chamfer` or `Fillet` of a sharp edge that the exact routes refuse builds with faceted readings. Whole cap loops can be chamfered over several calls: the result is the body one call naming every loop builds, provided each end face keeps one distance. A straight edge of an exact Boolean or edge-blend result that ends on an earlier chamfer, or on a wall that meets it at a slant, also bevels with one distance; that result is held as triangles with plane faces, not as an exact record. |
| `decad.FilletChord(b, sel, chord)` | Rounds convex or concave edges between two planar faces, or circular ones between a plane and a surface of revolution, with an arc stated by its chord length. |
| `decad.ChamferAngle(b, sel, d, reference, angle)` | Bevels convex or concave edges between two planar faces, or circular ones between a plane and a surface of revolution, by a distance along a reference face and an angle from that face. |
| `decad.Stretch` | Returns a command that scales a faceted solid, such as a mesh solid, by a separate factor along each world axis about an anchor, and returns a solid. |
| `decad.MoveFace(b, sel, distance)` | Press-pulls one face of a mesh solid whose faces all square to an axis along its normal; a positive distance grows the body and a negative one cuts it, and the walls beside it follow. |
| `decad.Shell(b, sel, thickness)` | Removes the selected faces and lines the rest with a wall. A rectangular plate with one or more bent round bars standing on it, apart along an axis of the plate, shells inward with the plate's far face removed, and each bar is lined along its path to a closed end. `ShellCommand.FaceThickness` gives the walls facing one world axis direction their own thickness on a mesh solid whose faces all square to an axis, and a second call for the same direction replaces its thickness. `ShellCommand.Sense` picks `decad.Inward`, `decad.Outward` or, for a mesh solid whose faces all square to an axis, `decad.Centered`, a wall half the thickness each side of the surface. `decad.ShellClosed(b, thickness)`, which has the same `Sense` and `FaceThickness` methods, keeps every face and hollows the body into one outer shell around a cavity: for a straight prism, a revolve, or a drilled bar whose hole runs straight through, where the cavity is a ring round a tube lining the hole. Outward, the cavity is the original body and each hole's lining grows into the hole, so a hole whose radius is at most the thickness is `decad.ErrUnsupported`. A wall at least as thick as a rounded upright edge of a prism leaves a sharp corner in its place, where both walls beside the edge are kept and flat; at a corner that is not square to the axes the wall must also go inward and both walls must be at least twice the thickness long. Otherwise it is `decad.ErrUnsupported`. Where a prism shelled inward through one cap has a round hole whose wall meets the wall behind a kept side, the two walls join into one; holes whose walls meet each other stay `decad.ErrUnsupported`. Where such a hole lies within `thickness` of the side, `Verify` leaves the shell's minimum wall undecided. A mesh solid whose faces all square to an axis, such as an imported STL part, shells inward with sharp corners. Such a solid, or a Boolean result of such solids, still shells after `decad.Transform` has moved or turned it (`FaceThickness` excepted). Its wall runs along the faces that stay: a removed face takes no wall from the faces beside it, and no wall stands along an edge two removed faces share. A Boolean result shells inward with a rounded edge inside each inner corner of the part, so its wall is `thickness` there too; where that shell cannot be built, a result whose faces all square to an axis keeps sharp corners. A bent round bar, a solid `decad.Sweep` of one circle along an arc or several spans, shells inward with both ends removed into a tube on the same path; with one end kept it is `decad.ErrUnsupported`. A convex mesh Boolean result with planar faces (a tilted `decad.Cut` of a plate, say) shells inward with `decad.ShellClosed` into a cavity with one plane face per outer face, unless the thickness drops a face. So does a box with round bores cut right through it along world axes, crossing or not: the result is a mesh solid whose cavity is the smaller box with wider bores. It needs the bores as `decad.Cut` made them (not moved afterwards), a wall that adds to each radius and box coordinate without rounding, and a volume above its own error bound. |
| `decad.Draft(b, sel, neutral, angle)` | Leans selected walls about a `decad.NeutralPlane` (`decad.NeutralFace`). Two walls left upright may meet at any angle. Every wall of a mesh solid with exact vertices that is a straight prism along a world axis, about one of its two caps, is drafted as the tapered extrude of its section. |
| `decad.Hole(b, face, at, diameter, depth)` | Returns a command that cuts a round hole at a point on a planar face (a planar face of a mesh solid tilted from every axis too, along its normal), or radially into a cylindrical one, through or blind (`decad.ThroughHole` or `decad.BlindHole`). `HoleCommand.Head` adds a `decad.Counterbore` or `decad.Countersink`, `HoleCommand.Thread` taps the bore with a `decad.HoleThread` built by `decad.NewHoleThread`, and `HoleCommand.Draft` leans its wall. |
| `decad.HoleShaped(b, face, at, shape, depth)` | Returns a command that cuts a rectangular, slot, regular polygonal or outline hole (`decad.RectangularHole`, `decad.SlotHole`, `decad.PolygonHole` or `decad.OutlineHole`) in place of the round bore. It takes no head, thread or draft. |
| `decad.LookupThread` | Reads a thread designation such as `M10`, `M10x1.25`, `1/4-20`, `#10-24` or `G1/2` into its major diameter and pitch. |
| `decad.Thread(b, face, pitch)` | Returns a command that cuts an ISO metric thread into a cylindrical face, a rod or a bore, from its pitch, along the whole face. `ThreadCommand.Length` stops it after a stated length, `ThreadCommand.LeftHand` makes it left-handed, `ThreadCommand.Form` sets a trapezoidal or buttress groove (`decad.TrapezoidThreadForm` or `decad.ButtressThreadForm`), and `ThreadCommand.LeadIn` or `ThreadCommand.LeadInAngle` chamfers the face's ends first. A thread that runs out of flat or chamfered ends meshes within about 0.015 mm. One cut into a bore that is already a mesh, such as a countersunk hole, stays coarser; tap that hole with `HoleCommand.Thread` instead. |
| `decad.Boss(b, face, at, diameter, height)` | Returns a command that raises a round boss on a planar (a planar face of a mesh solid tilted from every axis too) or cylindrical face. `BossCommand.Bore` drills a blind pilot hole built by `decad.NewBossBore`, which may carry a counterbore, a countersink or a thread. `BossCommand.RootFillet` rounds the root, `BossCommand.Draft` leans the wall, `BossCommand.Ribs` braces the root with the gusset ribs of `decad.NewBossRibs`, and `BossCommand.Tilt` leans the boss. |
| `decad.BossShaped(b, face, at, shape, height)` | Returns a command that raises a boss with a rectangular, slot or polygonal section. It takes `BossShapedCommand.Bore`, `BossShapedCommand.Draft` and `BossShapedCommand.Ribs`, and no root fillet or tilt. |
| `decad.CutExtrude(target, s, profiles, e)`, `decad.CutRevolve(target, s, profiles, axis, a)` | Cut a solid by one or more profiles of a sketch swept by an extent or revolved, as one feature with no tool body. Profiles are removed together as one feature; where cutting the united tools is refused, or the tools lie apart and each cut is exact, they are cut in turn. Results record `OperationCutExtrude` or `OperationCutRevolve`. |
| `decad.CutExtrudeBodies(targets, s, profiles, e)`, `decad.CutRevolveBodies(targets, s, profiles, axis, a)` | Cut several solids by the same profiles as one feature. Each result is the body the one-body cut gives for that target alone, and stays in that target's container. `Do` returns `[]*decad.Body` in the order of the targets. Any refusal leaves every target live. The history records one `OperationCutExtrude` or `OperationCutRevolve` with every target consumed. |
| `decad.WebPath(b, s, path, thickness, e)` | Thickens each line and arc of a run of sketch entities, extrudes it by a `decad.Extent` and joins the ribs to the body in one step. A run of one line or one arc is one rib, and a polyline or a slot-shaped run becomes one rib. `WebPathCommand.Overrun` buries the rib ends in the walls, and `WebPathCommand.Draft` leans the walls. |
| `decad.TextProfiles` | Draws lines of text from a TrueType font (Go Regular by default) as closed sketch profiles for `decad.Emboss`. |
| `decad.Emboss(b, s, profiles, face, mode, height)` | Raises or engraves closed profiles on a planar face (a planar face of a mesh solid tilted from every axis too), or on a cylindrical face from a sketch plane tangent to it. `decad.EmbossRaised` or `decad.EmbossEngraved` picks the mode, `EmbossCommand.Draft` leans the walls and `EmbossCommand.RimFillet` rounds the rim. |
| `decad.Thicken(b, thickness)` | Turns a sheet into a solid. `ThickenCommand.Side` picks the side. |
| `decad.QuarterTurn` | Returns a command that turns a solid whose vertices carry no bound by whole quarter turns about a world axis. It is `Transform` by that rotation with nothing rounded, so the faces, their names and the bounds are kept. |
| `decad.Offset(b, distance)` | Builds a second sheet at a normal distance and leaves the source live; for a mesh solid or an extrusion whose faces all square to an axis it moves every face and builds a second solid. |

`Fillet` can round the complete concave seam where a capsule prism joins
two tangent circular walls of a perpendicular prism. Each capsule line
must meet its adjacent circular arcs at their recorded endpoints.
The blend is clipped at the original cap planes, and the result can take
a later `Cut` under the usual mesh Boolean tolerances.

## Booleans

A full Revolve with a linear, axially monotone solid-core profile can retain
analytic cone and cylinder walls when cut by a coaxial, full-length prism.
The tool must fit strictly inside the outer walls and meet both end planes
exactly. Tessellation carries bounds for rounding at the two cap rims.

| Function | Result |
|---|---|
| `decad.Union(bodies...)` | The volume enclosed by two or more bodies. `Do` refuses fewer than two with `decad.ErrDegenerate`. |
| `decad.Union(plate, bar)` | A plate extruded straight, with or without holes through it, and a round bar with bends whose one end or both stand on its top or bottom, or in it, join exactly: the curved faces stay curved and the volume's bound is far under a cubic millimetre. A second such plate, for example a flange, joins at the bar's other end the same way. `Cut` of a thinner round bar along the same path then bores all of them, and stays as exact. Its ends must reach the outer faces. A tube joins as a mesh, so bore it after the join. |
| `decad.Union(head, shank)` | A prism of flat sides whose corners a cone took off, such as a bolt head, and a round solid on the cone's axis join with exact faces, in either order. The round solid is a full `Revolve` of straight lines or an extruded circle. It passes through one end, stays inside the prism there, and ends on its axis with a flat face outside. It may widen outside, as a flange does. Every curved edge is a `decad.Circle3`, a `decad.Arc3` or a `decad.NURBSCurve`, each with an `Edge.Length`. The head must have no bore. A later `Cut` by a cone gives a mesh. |
| `decad.Union(bodies...).RefineTo(maxBound)` | A bevel gear join of three or more bodies (a revolved blank and two or more tooth copies), built once at the bound you ask for and returned as `decad.Union` followed by `decad.Refine` returns it, with the faces of `Union` and one history entry. `Do` returns the joined body or an error with nothing committed. A set that is not such a join (a pair, a union of another kind, a join folded two bodies at a time) is `decad.ErrUnsupported` before anything is built, and a join that cannot meet the bound is `decad.ErrUnsupported` too; the message says to call `decad.Union`, then `decad.Refine`. A bad bound is refused by `Do` and names `RefineTo` as its subject. |
| `decad.Cut(target, tool)` | The target minus the tool. A `Sweep` along one line joins, cuts and intersects as the extrusion it equals. A straight-profile twisted `Sweep` is an admitted tool: a boolean restates its closer stationed boundary, and refuses a crossing or gap narrower than the two operands' held bounds together. A straight through-bore of a loft, including one whose upper section is the lower one turned about the axis, keeps the result a loft, so `CapStart` and `CapEnd` of the result still name its caps. A straight through-bore of a loft joined to its mirror image, such as a herringbone gear, bores both halves. A round bore straight through the wall of one round shaft, clear of the shaft's ends and of earlier such bores, keeps exact faces: each mouth is a `decad.CylinderCrossing`, whose `Bound` states how far the true mouth can lie from the two cylinders it names, and `Edge.Length` reads its length with a proven bound where the two bars' sketch planes are exact, as planes along the coordinate axes are, and both bars were moved alike; it refuses a bar on a plane turned to another angle. That cut builds no mesh; `Verify` or the first reader of a mesh does. If that mesh is refused, the reader returns the cut's `BooleanError`, and `Verify` reports it and never `Sound`. A `Copy` or a `Transform` that is no reflection keeps those exact faces, for this cut, for crossing round bars and for a bored pipe. Flats, ramps and steps cut off a turned shaft beside its axis, by one prism of straight sides or a union of such prisms that are apart, keep exact faces too: the edges are lines, arcs, a `decad.Ellipse3` for a ramp on a cylinder and a `decad.NURBSCurve` for any flat on a cone, each with an `Edge.Length`. That cut also leaves its mesh to the first reader, and a `Copy` or a `Transform` of its result is a mesh. A cone that runs out over the flat sides of a straight prism, as on a chamfered nut, a bolt head or a countersink wider than the part beside it, keeps exact faces as well: each curve on a side is a `decad.NURBSCurve` with an `Edge.Length`, and the cone meets the end in a circle or arcs. That cut leaves its mesh to the first reader, and a `Copy` or a `Transform` that is no reflection keeps the faces. On such a body `Circular` and `LongerThan` select only edges that `Chamfer` and `Fillet` can read on the mesh, so a cone's own circle is not among them unless no other edge matches. A tube running through a prism inside its walls, cut on the prism's own plane, gives two exact solids: the prism with a round hole, and the island inside the tube's hole. Tessellation, exports, `Verify`, pair queries and later operations on it read the mesh result. |
| `decad.Intersect(a, b)` | The volume common to both bodies. `BooleanEmpty` says that they are proven to share none. Intersecting a drafted body with an axis-parallel rectangular block that cuts it from one side, sharing its plane and covering its height, keeps the result a draft with the cut face upright, where the cut points are exact and every corner the cut passes stays on its side of it from one end of the sweep to the other. Where they touch or overlap by less than the evaluator can tell, the answer is `BooleanUnsupportedContact`, and its message states the most volume they can share. A `Cut` whose tool covers the target up to such a skin answers the same way. |
| `Document.IntersectionVolume(ctx, a, b)` | The volume `decad.Intersect(a, b).Do(ctx)` would return, as the same `Measurement` bit for bit, except for two whole balls whose spheres cross, which get the closed-form lens volume with a bound near float64 rounding. It runs with nothing committed: no body is retired or added and the history is unchanged. The operands may sit in different containers. It returns `Intersect`'s errors with the same `OperationIntersect` diagnostics, an empty result as a `*decad.BooleanError` with `BooleanEmpty` that reports any gap shift, and, where `Intersect` cannot tell a touch from a thin overlap, a volume of 0 whose `Bound` is the most the bodies can share. It returns a retired operand as `decad.ErrRetiredBody`. Concurrent calls and calls beside `Verify` on one document are safe; a call beside an operation is not. |
| `decad.Split(target, tool)` | One solid per arranged target cell. A `decad.PatchProfile` sheet across a prism's sweep cuts it at that height and returns the lower piece first; draw the sheet past the target's outline on every side, on the target's sketch plane or an offset of it. A `decad.PatchProfile` sheet at any other angle cuts any solid along its plane and returns two bodies, the one behind the sheet's normal first; draw it past the target's bounding box. `Do` retires both operands. |
| `decad.Refine(source, maxBound)` | The same held mesh with a tighter proven surface bound, for mesh Unions of extruded, revolved, swept or coiled circles, then Cuts by extruded circles. A straight extrusion with a hole, such as a plate drilled through, comes back as the same extrusion. A straight-bevel join of a revolved blank and point-Loft teeth is rebuilt with finer cone caps instead. |

An analytic `Union`, `Cut` or `Intersect` of two prisms places the second operand's section in the first's frame with
rounding. The published bound covers where that puts the section on the routes that build one prism from two plain
prisms, and in `Verify`'s overlap reading, when the two have equal section axes and placement bases, their offset lies
exactly in the section plane, and the second section is made of lines and whole circles. Outside those cases, a result
built on the rounded placement can return a bound that is too small or record geometry in the wrong place, even where
the two frames share one origin: with an arc in the second section, with operands turned against each other, with an
offset whose exact part off the plane the level check rounds to zero, or on a stacked, grouped or face-by-face route. A
`Cut` that bores a stepped Revolve through with a prism tool keeps its analytic bore only where the composed placement,
offset and turn together, is exact; otherwise it takes the mesh path. The translated blind-`Cut` route, for operands
with one stored frame and basis, charges its own translation. The through-bore `Cut` of a full Revolve whose
straight-sided meridian has at least one sloped wall checks its placement exactly. The missed position error grows with
the distance from the world origin; 1e-10 mm at 1e6 mm is an observed example.

A chain of mesh `decad.Union` calls over wire-like solids (extruded cylinders, revolved rings, swept round cords, coils)
publishes a held bound well above its chording where two walls meet nearly tangent, as they do at every bend of a
tube built from straight spans. `Body.Tessellate` refuses any tolerance below a proven held bound. `decad.Cut` by extruded
cylinders, such as a bore, may follow. `decad.Refine(body, maxBound).Do(ctx)` proves how far the held mesh lies from the
true solid those operations denote, facet by facet, and returns a new body, retiring the old one, whose `Tessellate`
publishes that surface bound and succeeds at any tolerance at or above it. No vertex moves; volume, area, vertex and edge readings,
and the bounds a later Boolean reads, stay as they were. A later `decad.Transform` keeps the refined bound, grown by
its rounding, so refine a Union result before placing it. A chain with a corner of no proven position states a bound
larger than the whole body until `decad.Refine` proves its surface. A straight extrusion with a hole keeps no held mesh, so
`decad.Refine` returns the same extrusion once it tessellates within `maxBound`. A body made any other way, an already placed Union
result, or a bound that cannot be proven within `maxBound` is `decad.ErrUnsupported`.

A bevel gear join, a `decad.Union` of a revolved blank and copies of one `decad.LoftFromPoint` tooth trimmed by toe and
heel cones, holds up to 0.1 mm because its cone caps stop refining there. `decad.Refine` of that join, before any later
`Cut` or placement, is the one case that moves vertices: it rebuilds the join with finer cone caps until the held bound
is at most `maxBound`, at two to five times the triangles and several seconds more per member. Cuts and unions after it
keep the finer bound. `decad.Union(bodies...).RefineTo(maxBound)` returns the same refined join of a blank and its teeth without
building the 0.1 mm join first.

After ordinary analytic admission misses, a blind prism Cut can use translated
placements with the same stored frame and transform basis when their exact
in-section translation is nonzero. Pure-axial pairs continue through their
preexisting route. The Cut keeps the exact axial offset when deciding which
end of the tool lies inside the target.

Two full `decad.Revolve` bodies about one axis combine exactly, with no `Faceted` face, when their meridians
are lines, arcs or circles: a sphere cut by a coaxial disk or shaft, or two coaxial spheres, keep their
sphere, torus, cone, cylinder and plane faces (an off-axis circle meridian gives torus faces). Meridians may share an
arc span when both record the same circle exactly, so a dome intersected with a ball of its radius is the dome and a
ball unioned onto an equal ball is that ball. Arcs whose recorded centres or radii differ, two equal whole-circle
meridians, and a contact at a pole or an edge are not joined this way.

A round composite `decad.Sweep`, such as a U-bent rod, takes an exact `Cut` or `CutRevolve` by a full revolution
about the line of one of its straight spans. The groove must lie inside that span, and the tool profile must be lines
on one side of the axis, such as a groove turned into one leg. The span becomes a full revolve of its cut meridian,
and the body keeps its exact volume and `Verify` Sound. Each straight span takes one such cut. Any other Boolean on a
sweep that holds an arc span takes the mesh path, which refuses a half turn at its facet limits
(`agent-docs/sweep-design.md` §19).

A plain turned shaft, a full `decad.Revolve` of a rectangle with one side on an axis that runs along the sketch's
U or V, is cut exactly as the circular `decad.Extrude` it equals. A box tool at right angles to the shaft, drawn
on a datum plane and running past both shaft ends, gives a D-flat or a keyway with no `Faceted` face, and a
`decad.Thread` on its cut wall builds. A stepped shaft, a full `decad.Revolve` of a staircase of such rectangles
with one side on the axis, is cut the same way: the flat or keyway may cross any run of consecutive steps, a step
it misses keeps its whole wall, and each shoulder keeps the part the tool leaves. Both operands must keep the same
placement: a shaft or a tool placed by `decad.Transform` takes the faceted path, as do a tool that ends inside the
shaft's length, a tool that meets two steps but not a narrower step between them in one of its planes, a slot
that splits a step holding a narrower step's shoulder, a tool passing beside a narrower step within its
shoulder's bounding square, and a tube. On a plain shaft, `Fillet` and `Chamfer` of the flat's or keyway's
long edges build from the shaft's exact plane and cylinder when the selection includes every edge where the cut
meets the cylinder: the fillet keeps the exact measurement, and the chamfer's bound carries the crossing's
rounding. A stepped shaft's edges, and other selections, refuse. To blend those, place the tool by `decad.Transform`: the faceted result keeps the
shaft's plane and cylinder faces, and the blend builds on them.

A shaft drawn as a `decad.Extrude` of one circle, cut by a four-walled tool, such as a box, that opens its round wall and ends
inside its length, is exact too when the two share one placement: a closed keyway keeps one round wall face, with the
opening as a loop of its own. A `Fillet` or `Chamfer` that selects the same edges on the ordinary faceted result reads
that result, and so does every later step that refuses the exact one, so they answer as they do on a faceted body. The
exact body costs more than a faceted one in some later steps: a refusal takes tens of milliseconds.

A pin drawn at right angles to a plate, on a datum plane, whose end cap lies flat inside one of the plate's faces
combines exactly, with no `Faceted` face. A `Union` of a pin standing on the face from outside adds it, and a `Cut`
of a pin ending in the face from inside leaves a blind hole that opens there; an `Intersect` of that pin is the pin.
The cap and the face must hold the same level exactly. A pin that stops short by any gap, a length that only rounds
onto the face (such as an inch distance), and a section touching the face's edge take the faceted path.

A pin whose two end caps lie flat in two opposite faces combines exactly in the same way. A `Union` of a pin bridging
the gap of a U-shaped plate, from one prong's inner face to the other's, adds the pin with no end cap. A `Cut` of a
pin running from one wall of a plate exactly to the opposite wall drills a through hole, and an `Intersect` of it is
the pin. A `Cut` or `Intersect` of the bridging pin, which touches the plate only in its two end disks, returns a
`BooleanError` with code `BooleanUnsupportedContact`.

A pin that passes through several faces of a plate combines exactly too, such as a pin through both prongs of a
U-shaped plate, a pin across a slotted plate, or a pin that bridges the U's gap and runs on into the far prong. Each
end may lie strictly inside the plate, strictly outside it, or flat in a face. A `Union` adds the pin's parts outside
the plate, and a `Cut` removes its parts inside the plate. An `Intersect` is exact when the pin lies inside the plate
over one stretch only; through two prongs it takes the faceted path. Every face the pin meets must lie across it with
the pin's section strictly inside the face. A section that crosses a face's edge, and a pin or face level that
carries rounding (such as an inch distance), take the faceted path.

A blind pocket `Cut` from either cap of an extruded plate that partly overlaps the plate's one through hole builds
with no `Faceted` face when the plate, the hole and the pocket are drawn on parallel sketch planes with the same
placement and every outline is made of lines along the sketch axes, circles and arcs: a rectangular pocket across a
round hole or a slot, or a round pocket across a square or round hole. Any circle or arc in the result makes the volume
read `Approximate` with a small proven bound. A pocket wall at an angle to the sketch axes, a pocket edge tangent to the
hole, a pocket drawn with lines overshooting its corners, and a pocket that also crosses the plate's outline take the
faceted path.

Blind pockets `Cut` from the two caps of an extruded plate that meet at one level and overlap there in plan build with
no `Faceted` face under the same drawing conditions: every outline is made of lines along the sketch axes, circles and
arcs, such as a round pocket across a rectangular one, a slot across a rectangle, or a counterbore drilled from both
faces. The level must hold no rounding. Any circle or arc in the result makes the volume read `Approximate` with a
small proven bound; rectangles alone read `Exact`. A second pocket on one face that meets nothing of the other
face's pockets at that level takes the faceted path. Pockets that only touch, along an edge, at a corner or where a
circle is tangent to the other pocket's edge, two circles of opposite pockets that meet, and a pocket wall at an angle
to the sketch axes take the faceted path. It classifies the coplanar contact of exact faces, and of two planar faces
held within a bound that lie in one exact plane and whose outlines keep their arrangement under that bound (a flush
pair, such as a tool cap with a true arc far from the other face's edges). Under `ExactOnly` it refuses a coplanar
contact of a curved face, or of a face with a positive bound that is no flush pair, with a `BooleanError` of code
`BooleanUnsupportedContact`.

A round or rectangular tool drawn on the plate's own plane and raised along its axis by `decad.Transform` cuts as one
drawn at that height, for every hole of a row of blind holes. For a target other than a plain cylinder, a cut that
would produce a stack or BRep with a displaced section takes the faceted path so later blends can use its edges.
A prism with a displaced outer loop takes the faceted path for the same reason. A raised slot or polygon tool
cuts exactly in a plain round disc and takes the faceted path in another target. A `Union` or an `Intersect` with a
raised tool can take the faceted path too.

A `Cut` whose round tool touches a wall of the target at one point without crossing it, such as a round pocket
tangent to a square hole or to the plate's side, takes the faceted path. A blind pocket gives an `Approximate`
faceted result that meshes. A tool through the whole target takes the faceted path too, which may refuse the
contact with a `BooleanError` of code `BooleanUnsupportedContact`, as for a round tool tangent to a box's side, or
build a faceted result, as for one tangent inside a cylinder's wall.

A flat side of the tool can pass a round wall of the target by less than the facets of that wall resolve, and leave a
sliver of the target too thin for them. Where a `Cut` takes the faceted path and moves no operand, it can return a
`BooleanError` of code `BooleanUnsupportedContact`: it does so when it proves that its facets miss a point of the true
boundary, at the tip of an extruded target's round wall. A result that comes back is no proof that no such sliver is missing.

A tapered `decad.Extrude` (`ExtrudeCommand.Taper`) is an operand when every corner where a circular wall meets its
neighbour is tangent. A line and an arc, or two arcs, that meet tangent up to rounding, turning by an angle whose sine
is at most 2⁻³², count as tangent, and the sliver between them is charged into the result's volume bound. A larger
turn is refused with `decad.ErrUnsupported`, as is a trimmed segment; the body still meshes for export.

An arc that meets a line at an angle, as in a D outline, tapers on one side of the sketch plane, with parabolic corner
edges. Volume, area and centroid come from closed forms and the body tessellates. It is not a Boolean operand, has no
pull-direction survey, and `export.STEP` writes it as facets. Two arcs that meet at an angle are refused.

Two faceted solids every face of which squares to an axis, such as mesh solids, combine exactly on a grid of their
coordinates under `Union`, `Cut` and `Intersect`, any contact between them included. A two-body `Union`, `Cut` or
`Intersect` that would be refused because an operand is the mesh result of earlier Booleans is retried from the
source bodies of that chain. The retry first combines source pairs by analytic routes. A final pair uses the
ordinary Boolean routes; two remaining cut tools may first be united. The result denotes the same solid, and its
history records one call. A face made by the analytic steps names a source body's role only where it lies inside
exactly one source face, so select other faces by geometry.

A refused two-body `Union` is also rebuilt from the source bodies when a gap shift moved the whole second body of an
earlier `Union` in its chain. Its volume, bounds and `OpDiagGapShiftApplied` warning cover the earlier shifts as well as
its own, and that warning has an empty `Subject`. The rebuild declines when those displacements together pass the gap
tolerance, and when an earlier shift grew or shrank a body.

A two-body `Union` that is still refused because a facet it touches holds an earlier rim's bound is rebuilt: every
`Union` in its operands' history is repeated, in the recorded order and grouping, with rim splitting on
(`decad.WithRimSplit`), and the two rebuilt operands are joined. A cylinder or cone wall holds facets that run its
whole length, so a strut joined to a post leaves its rim's bound along the wall, and the next strut or the plate
the post stands on would touch it; after the rebuild each join touches the wall's own bound wherever the split is
proven. A join that lands on a piece the split cannot prove, such as a sliver beside a rim, is still refused. The
result denotes the same solid, its history records one call, and its faces hold split facets that a later `Fillet`
or `Chamfer` may refuse. A rebuild that needs more than 32 `Union` calls, the final join included, is not tried.

A three-body `Union` over admitted prism sources can also retry its grouping
when its second pair touches a coarse held rim. It joins the last two sources
first, then joins that result with the first source. Both pairs keep their
ordinary proof limits, and a successful call records one operation in the
original input order. The route is specified in
[`prism-boolean §4.7`](../agent-docs/prism-boolean-design.md#47-three-source-prism-pair-retry).

`CutCommand.MatchingFaces` and `IntersectCommand.MatchingFaces` say faces of the two bodies are meant to match
where they meet, such as a cap drawn to touch a cone. A miss of a few last-place steps is then taken as the
match you intended and charged into the result's error bounds; a larger miss is still refused. See
`Example_x217621910a9be90a`.

Two prisms can share a wall whose corners agree only to a rounding, such as blocks drawn on two parallel planes turned in
the world. `sketch` draws such a wall once. Where the ends of the wall still tell which two records it stands for, the
pair can stay on the exact path if its other checks pass. Where they do not, the shared wall is unnamed and the pair
takes the faceted path. There `Union` can return both blocks with the wider bound of that path, or refuse. `Intersect` of blocks that only touch at an
unnamed wall is empty or refused with a `BooleanError` of code `BooleanUnsupportedContact`, and `Document.Verify` may
leave the pair undecided. The same refusal can meet two blocks that coincide but for that rounding. Two full revolutions
about one axis, such as a ball and a dome whose radii differ in the last digit, take the faceted path too and can be
refused there. Draw such walls from the same values to keep the exact answer.

A boolean never takes a result parameter and never changes an operand. It retires its operands and returns the
result. A faceted result is not checked: its mesh may touch itself, or its operands may pass so close that their
facets cannot tell a touch from a gap or a crossing. Call `Document.Verify` before you rely on it. It leaves the
validity of such a result undecided. A geometric failure is a `*decad.BooleanError`; read its `Code` with
`errors.As`. Booleans that cannot be proven exact may return a faceted body whose measurements are `decad.Approximate` with a proven bound.

## Copies, patterns, mirrors and placement

| Function | Effect |
|---|---|
| `decad.Copy` | Returns a command that makes a new live body and leaves the source live. `CopyCommand.Place` takes a `decad.CopyTransform`, a `decad.CopyRotation` or a `decad.CopyLiftTranslation` to place it, and a second call replaces the first. `CopyLiftTranslation{Lift, From, To}` moves a body by the exact world vector `lift·(to − from)`, formed in rationals, and `Verify` reads a faceted copy made this way as its source moved by that vector. A rotated copy of a mesh Boolean result keeps the retained plane, cylinder, sphere and torus surfaces of its faces; its other faces read `Faceted`. On a faceted copy rotated about z, the retained +z and -z cap planes stay exact, so `ToFace` and `MirrorFace` accept them; a retained plane the rotation turns refuses both. |
| `decad.WithChainTolerance` | A `decad.New` option. Sets the coarsest bound, as a length, that a facet of an earlier boolean's result may carry where a later boolean touches it. The default is the pair's own chord tolerance. `Document.Verify` leaves the validity of a result with a contact on a coarser facet undecided. A boolean that cuts across a facet an earlier cut rimmed, such as a prism window over a bored tube wall, meets it; set the tolerance to a tenth of a millimetre for that, or cut the window first. A value admits contacts up to it and the result's bound grows to match. |
| `decad.WithRimSplit` | A `decad.New` option. Makes the document's mesh booleans split the facets a rim touches near the rim, so a later boolean that crosses them far from the rim reads the face's own bound and not the rim's. Use it with `decad.WithChainTolerance` for a chain of cuts across a curved wall. A later boolean already reads a retained cylinder wall's own departure without a split, so the option matters for a cone, sphere, torus or free-form wall, and for a cylinder whose tag a placement moved off its surface. A facet is split only where an exact distance proves the whole far piece clear of the other operand's boundary by the bounds both operands hold, so a facet beside a contact chain may stay whole and keep the rim's bound. The result holds more facets, and a planar face is never split. `Fillet` and `Chamfer` may refuse a split face. One that succeeds reads the split facets' own bounds, which are proven the same way. Leave the option off for a document that edge-finishes its mesh results. A document without the option still splits when a two-body `Union` is refused because a facet it touches carries an earlier rim's bound: the `Union` rebuilds its recorded `Union` history with splitting on and joins, and only the body it returns holds split facets. |
| `decad.WithGapTolerance` | A `decad.New` option. Sets how far, as a length, the evaluator may move a vertex of a faceted result, or the second operand of a boolean whose faces lie in one plane, off its exact place to keep the operation from refusing. The default is 0.01 mm, and the move is added to the result's bound. |
| `decad.WithParams` | A `decad.New` option. Makes the document read parameters from a `sketch/param` table, such as `sketch.World.Params()`. |
| `Document.Param`, `Document.Expr`, `Document.ParamInt` | Read a named parameter, an expression or a whole-number parameter as the value a feature takes. Editing the table and running the builder again rebuilds the model. |
| `Document.Bindings` | Lists every parameter read in call order: name, source text, value and direct dependencies. |
| `decad.ExactOnly` | A `decad.New` option. Refuses any operation that only such a move would allow. |
| `decad.Transform` | Returns a command that moves a body by an `r3.Transform` and retires the input. Rounding a faceted body's moved vertices can fold its held mesh; `Copy` and `Transform` build the body and `Verify` reports the fold. |
| `decad.ScaledAt` | Returns a command that scales a supported body uniformly about an anchor point. A solid `Revolve`, or a solid prism or BRep that has a curve, whose scaled numbers are all exact floats (scaling by 2 about the origin, for one) stays an exact record: its faces are analytic, and `Verify`, meshing, STEP export and modify operations read the record. A `Revolve` or a placed body also keeps the mesh of the scaled body, which `Union`, `Cut`, `Intersect`, `IntersectionVolume`, `Verify`'s pair checks and the pattern commands read. A prism or BRep that was never placed keeps no mesh and answers every operation as a body built at the new size does, including a `Cut` by a coinciding solid or an `IntersectionVolume` with a solid that only touches it, both `ErrBooleanFailed`. The rest of this row describes every other source. An exact `Union`, `Cut` or `Intersect` result with round walls scales too, and its volume keeps the tighter of the scaled source volume and the mesh reading. A prism, a `Revolve` and an exact Boolean result keep the plane, cylinder, cone, sphere or torus of each face with its radii scaled; on a cone face that reaches its axis `NormalAt` states only the bound 2 where the face has a normal, and refuses the apex. A scaled mesh Boolean result keeps its retained surfaces of these kinds; its other faces read `Faceted`. Other faceted solids, such as `LoftSections` and `LoftFromPoint` results or a fillet of a mesh Boolean result, scale too, and `Verify` runs the self-crossing audit of the result; they keep their plane faces and retained cylinder, cone, sphere and torus faces, and their other curved faces read `Faceted`. Sheets are refused. |
| `decad.Patterned` | Returns a command that makes one body holding every instance of a `decad.PatternSpec`. |
| `decad.PathPattern` | Returns a command that copies a body along a `decad.Path`. Its `decad.PathStations` argument is a `decad.PathCount`, which spaces a count of instances at equal arc length, or a `decad.PathSpacing`, which places them a stated arc-length distance apart. The copies keep the body's orientation, or turn to follow the path with `PathPatternCommand.Follow`, about its start or the point `PathPatternCommand.FollowAbout` names. |
| `decad.PatternCopies` | Returns a command that makes the extra instances as separate bodies. |
| `decad.Arrange` | Returns a command that moves bodies to lie side by side on a flat bed, each resting on its surface and a gap apart; `ArrangeCommand.Turns` lets it turn them a quarter turn to fit and `ArrangeCommand.Angle` turns each to the angle of least footprint. |
| `decad.Mirrored` | Returns a command that makes the mirror image across a `decad.MirrorPlane` and retires the input. |
| `decad.MirroredJoin` | Returns a command that mirrors a body across one of its own planar walls and joins the image to it, as one body. |
| `decad.MirroredCopy` | Returns a command that makes the mirror image and leaves the source live. |
| `decad.CopyEach` | Returns a command that copies several bodies in one operation. `CopyEachCommand.Place` moves every copy by one placement. |
| `decad.MirroredCopyEach` | Returns a command that mirrors several bodies across one plane in one operation and leaves them live. |
| `decad.PatternCopiesEach` | Returns a command that repeats several bodies by one layout in one operation. Instance `i` of body `k` of `n` is at `(i-1)*n+k`. |

Each of these is a command: build it, then call `Do(ctx)` once. `PatternCopies`, `PathPattern`, `Arrange`, `CopyEach`,
`MirroredCopyEach` and `PatternCopiesEach` return `[]*decad.Body`.

`CopyEach`, `MirroredCopyEach` and `PatternCopiesEach` take distinct live bodies of one document. Each result is the
body that the single-body call gives. The whole call is one entry of the operation history, and a refusal of any body
commits nothing. Pattern layouts are `decad.LinearPattern` and `decad.CircularPattern`. Mirror planes are
`decad.MirrorFrame` and `decad.MirrorFace`.

To repeat one feature and join the copies to a base, call `decad.PatternCopies`, or
`decad.PathPattern` along a path, and pass the base, the feature and its copies to one `decad.Union`. A refused
`decad.Union` leaves every operand live, the copies included; remove them with `decad.Remove`. When the feature and the base are extrusions between the same two planes and the
pattern keeps those planes (a turn about the sweep axis, or a slide in the plane), the result is one extrusion of the
joined section, and its bound includes the rounding of the placed copies. A pattern that tilts the planes is refused.

A `Union` or `Patterned` whose extrusions touch at one point without crossing, such as a disc tangent to a plate's side
or to another disc, a boss on a plate's top tangent inside its edge, or a triangle's apex on a square's side, takes the
faceted path and gives an `Approximate` result that meshes. That path can still refuse: three or more tangent
`Patterned` copies in a row return `decad.ErrUnsupported`, because the joined mesh is held more coarsely than the next
pair's chord tolerance. A disc tangent inside the plate at the same height adds nothing and stays exact.

One `Union` of three or more extrusions of different heights from one sketch plane is exact when their outlines are
lines, arcs and circles without holes: it takes up to 256 circles, and its volume bound stays near float64 rounding.
Outlines that enclose an empty space between them, touch at one point, or pass three through one point take the faceted
path, and so do more than 256 circles at one height.

Joining such extrusions in several `Union` calls gives the same exact result as one call when one of them has a round
wall: a joined body remembers the extrusions it came from, also after a `Copy` or `Transform`. `Cut` and
`Intersect` with such a body are exact too, and their results remember the same way. They take the faceted path where
the result has a closed cavity or two parts that touch at one point. Where the other body meets a round wall of the
joined body below or above a rim it leaves alone, such as a low notch in a tall wall, the rim stays one edge and the
wall is cut along its circle at the other body's height. A body forgets
its extrusions after any other operation, and a body moved apart from the others combines by its own shape. Every call
builds from all the extrusions again, so one call is faster.

A Boolean of two bodies that lie apart, or of which one lies inside the other, gives back one of them exactly where that is the
answer, and so does one of a body with its own double. A `Cut` or an `Intersect` that leaves nothing is a `BooleanError` with
the code `BooleanEmpty`. A ball or another turned body cut out of the inside of an extrusion leaves an exact cavity.

## Sheets and surfaces

A sheet encloses no material, so `Body.Volume` and `Body.Centroid` return `decad.ErrNotSolid` for it.

| Function | Effect |
|---|---|
| `decad.PatchProfile` | Builds a one-face sheet from a profile. |
| `decad.PatchEdges(b, sel)` | Fills closed chains of free edges. |
| `decad.Stitch(bodies...)` | Welds matching free edges across bodies. Stitching a closed sheet yields a solid. `Verify` checks that the result's vertex links are manifold, its lumps separate and its boundary free of self-contact. The bodies are copied when the command is built. A solid stitched from a circle's `SurfaceResult` extrusion and its `PatchEdges` caps has a centroid bound that covers the recorded circle's prism. Faces of a curved `Loft` or twisted `Sweep` close only as the unmoved `Unstitch` pieces (or their `Copy`s) of one `Loft`, every face once, when no corner is merged and the weld gives that `Loft`'s own edges and corners; this returns the `Loft` again, if it builds again with faces that agree. Any other closed set of them is `ErrUnsupported`. For a `Loft`'s own faces, stitch all the pieces in one call, then move the result. Faces of a twisted `Sweep` close in no set. A cap `Chamfer` of a curved `Loft` states the `Loft`'s bow as an allowance, which `Stitch` does not drop: a closed set holding its walls or bands is `ErrUnsupported`, while its flat caps are not restricted. |
| `decad.Unstitch(b)` | Splits a body into one single-face sheet per face. Where a solid is a straight prism, a stacked prism or a cap blend with flat faces and straight edges, and its record shows one corner at each junction, one level at each joined slab and, for a cap blend, untrimmed straight walls on each chamfered loop, each sheet's loops run outer counter-clockwise and holes clockwise seen from outside the solid where a proof decides the direction, so `Stitch` of those sheets uses every shared edge once each way. A large corner bound, an open volume sign, surfaces whose boxes are not strictly apart or the proof's work ceiling leave every face walking as it did. So does a cap `Chamfer` of a `Loft` that states a departure from its held faces. A `Loft` states none only where its sides are straight and both sections are drawn on the X and Y directions about an origin on the Z axis. |
| `decad.Trim(b, tool, side)` | Cuts a sheet where it meets a tool and keeps `decad.KeepInside` or `decad.KeepOutside`. |
| `decad.Extend(b, edges, tool)` | Lengthens a sheet's chosen edges until they meet a tool. |

Each of these is a command with no method. Run it with `Do(ctx)`; a command built over a nil body records that fault and `Do` returns it as `decad.ErrDegenerate`.

## Selecting topology

Features choose edges and faces with queries.

- `decad.Edges` returns a `*decad.EdgeQuery`. Edge predicates are `decad.Circular`, `decad.Concave`, `decad.Convex`,
  `decad.Reflex`, `decad.Salient`, `decad.Free`, `decad.LongerThan`, `decad.ParallelTo`, `decad.EndpointAt`,
  `decad.CreatedBy` and `decad.OuterLoopOf`.
- `decad.Convex` and `decad.Concave` read `Edge.IsConvex`. A reflex edge, such as a boss root or a notch floor, is
  never convex, so `Concave` picks it. Elsewhere the reading follows the walked profile, so a hole's rim is concave
  too. Neither picks an edge where two walls meet tangentially, though `Edge.IsConvex`
  is false there. `decad.Reflex` and `decad.Salient` read `Edge.Wedge`, the material angle
  across the edge: `Edges(decad.Reflex())` picks boss roots and inside corners. `Convex` and `Concave` both skip a
  spline edge that bends both ways, which `Edge.ConvexityUndecided` reports. An edge whose wedge
  `Edge.Wedge` reports `decad.WedgeUndecided` matches neither.
- `decad.Faces` returns a `*decad.FaceQuery`. Face predicates are `decad.Planar`, `decad.Cylindrical`,
  `decad.Facing`, `decad.NormalTo`, `decad.FaceCreatedBy` and `decad.Walls`.
- `EdgeQuery` and `FaceQuery` chain `Or`, `Exactly` and `AtLeast`.
- `decad.CapStart` and `decad.CapEnd` name the two caps of a body as a `decad.FeatureRef`.
- After an exact (analytic) `Union`, `Cut` or `Intersect`, `decad.FaceCreatedBy(decad.CapEnd(boss))` still selects a
  face of the result that lies inside the boss's end cap and inside no other operand face on that plane, such as the top of a boss joined
  to a plate. On an exact result, a face two operands share, such as the floor of two flush blocks, names neither operand, and a face on a
  plane parallel to an operand's extrude direction may name none.
- A mesh `Union`, `Cut` or `Intersect` merges adjacent, exactly coplanar, same-facing faces of its two operands into one face, so
  `decad.FaceCreatedBy` with either operand's role selects that one face, and a count such as
  `Faces(decad.Facing(v)).Exactly(2)` sees one face where the operands had two.
- A query that matches nothing, or the wrong count, returns a `*decad.SelectionError` that lists how many
  elements each clause matched.

## Reading bodies

| Reading | Methods |
|---|---|
| Size | `Body.Volume`, `Body.Area`, `Body.Centroid`, `Body.Bounds`, `Body.MassProperties` |
| Position | `Body.LocatePoint`, `Body.DistanceToPoint`, `Face.DistanceToPoint`, `Body.ClosestPoint`, `Face.ClosestPoint` |
| Topology | `Body.Lumps`, `Body.Shells`, `Body.Faces`, `Body.Edges`, `Body.Vertices`, `Face.Loops`, `Edge.Faces` |
| Geometry | `Face.Surface`, `Edge.Curve`, `Face.NormalAt`, `Face.Centroid` (point-loft caps, mesh-solid planar faces and flat, straight-sided faces of extrusions or line-only blind cuts with exact corners), `Edge.Length`, `Edge.Wedge`, `Vertex.Position` |
| Cross-section | `Body.Section` returns a sketch and its profiles on a plane. A matching axial `Loft`, including one with a certified D-shaped or closed line-and-arc-profile through-bore, returns its exact profile at an interior world-XY plane. A full `Revolve` about a world-axis line sections exactly by a world-axis plane that holds the axis, as the meridian and its mirror, or that is normal to it, as one disk or ring per material interval. The cut must pass no meridian vertex, every cut radius and corner must be a binary64 value, and a plane holding the axis refuses a meridian that meets the axis outside one run of axis lines. A partial `Revolve`, or a `Sweep` along one arc, of a profile made of lines and whole circles sections by a plane that holds the axis and reaches the solid on one side only, away from both ends: the profile turned into that plane. Where its coordinates are not binary64 values, the profile carries the bound and enters only a straight solid `Extrude`. A faceted solid every face of which squares to an axis, such as a mesh solid, sections exactly by a plane square to an axis, each region of the cut a profile of the returned sketch. A mesh `Union`, `Cut` or `Intersect` result of two prism, stacked-prism, slab-stack BRep or full `Revolve` bodies sections exactly from its operation history when both operands have exact sections there made of whole lines, arcs and circles. One of them may also be a `Sweep` of a circle along lines and bends, such as a handle, where the plane misses it or cuts its straight runs square. The result is one profile per region with its holes. Every corner where the two sections cross must be a line crossing whose point binary64 holds exactly, and Sketch must prove which operand each piece of the plane lies in; a section that cuts an arc or circle, or two regions that share a corner, refuse. Operands that touch tangentially are refused earlier, by the mesh Boolean itself. `Body.SectionOutline` returns the closed outlines of the verified mesh cut by a plane, for bodies `Body.Section` refuses. `SectionOutline.Clearance` returns the least distance between the material two outlines of one plane enclose, with the closest pair of points, whether the regions overlap, and a bound from both outlines' `OffSurface`. For a faceted body, `SectionOutline` charges the largest facet bound near the plane rather than the whole mesh's, so a tolerance below the mesh floor can succeed for a plane away from the coarse facets, and a `MeshBoundError`'s `Floor` from it depends on the plane. Its `Lower` reading is positive only when the gap is certified. `SectionOutline.Regions` groups an outline's loops into regions, each an outer loop with the holes directly inside it, and refuses loops that touch or cross. |
| Mesh | `Body.Tessellate` returns a `*decad.Mesh` with its chord error bound. A pipe with round bores through its walls is meshed at the asked tolerance where that is at least four times the chord tolerance of the cut's Booleans, so its mesh is coarser than theirs; a finer tolerance returns theirs. It refuses a body whose cavity or outer shell winds the wrong way, and `Document.Verify` reports such a body as an invalid solid. |

An original `SolidFromMesh` body also admits `Body.Section` on a plane that
misses all mesh vertices and cuts at most 64 loops and 2048 edges. Its rounded
profiles are bounded and can enter a straight solid `Extrude` with an
independent `Distance` extent.

Joined cylinders, and other bodies whose recorded outline lies a proven tiny
distance from the exact one, admit `Body.Section` on a plane parallel to their
caps and strictly between two steps. It returns one profile per region, made of
lines, arcs and circles. Only a straight solid `Extrude` with an independent
`Distance` extent accepts these profiles, and it adds that distance to its
bounds. An upright or tilted plane refuses; use `Body.SectionOutline` there.

`Body.MassProperties` uses certified source moments for some strictly
contained prism Cuts when they produce tighter readings that agree with the
verified mesh. Other faceted results continue to use their verified mesh.

`Body.LocatePoint` classifies a point in exact arithmetic against a prism with
an undisplaced section and exact denoted levels, including distances in other
units. Its profile must be made of lines, whole circles with a millimetre radius and
whole arcs whose end lies exactly on the start's radius. A blind pocket, a
boss united onto a plate and other stacked prisms with undisplaced levels and
such profiles answer the same way. So does a rounded outward shell of a rectangular block (below), for every
point, on its round faces too. So does a `Shell`'s cup over such a profile whose offset outline and thickness are
exact, an `Extrude` that ends on a slanted face, and the BRep a `Union` builds when
a boss stands flush with the plate's outline or crosses it. A full solid `Revolve` answers
exactly when its meridian is made of whole lines, whole circles and such
whole arcs, its axis is resolved exactly, and its sweep is `FullRevolution`
or a whole turn in degrees; points on the axis are included. A partial solid
`Revolve` whose section keeps clear of the axis, a solid `Sweep` along lines
and arcs and a `Coil` with one of these sections answer without a mesh for a
point off their boundary. A sweep along rounded numbers,
such as a line and a bend of 37 degrees, answers so for a point with enough clearance from its walls, ends and joints,
where the clearance needed is a few times the distance by which the built body may differ from the path's own.
A `Fillet` or an equal `Chamfer` along edges of such a body's end faces answers from the
record too: whole loops, or some straight edges of an extrude's end, except beside the ends of a blended edge whose
neighbour is not blended. Such a body
answers `PointOnBoundary` for a point exactly on its boundary and
`PointInside` or `PointOutside` for a point off it. An extrude whose computed level lacks an exact denotation,
a pocket crossing a through hole, a revolve stated as a whole turn in radians, every
other body except the Boolean results described next, and a point on an
arc's chord or on two loops at once are classified through the verified mesh
at the given tolerance and can read `PointUndecided` near the boundary.
Where that mesh is refused, a point that the body's record or its operands decide is still answered, and only a point
that needs the mesh returns the refusal.
`Body.DistanceToPoint` and `Body.ClosestPoint` measure a point outside such a full `Revolve`, or such an extrude or stack
with an arc or circle in a profile, from the record too, and their bounds hold no mesh error. They are of
rounding size, except very near the center of an arc or a circle, where the nearest piece or point is not known and the
bound can reach twice the point's distance from that center. So do an extrude with turned
bosses, and one with turned holes where the nearest point lies beside the holes.

No point query needs `Document.Verify` where the record answers it. A point the record puts in or on the body has
distance zero, and a point outside one of the bodies above is measured, before `Verify` too. So is a point outside a
`Union`, `Cut` or `Intersect` of such bodies, also after a move, where the nearest point of one operand certainly lies on
the result, and a point inside a hole that an extrude cut, where the nearest point of the hole's wall lies in the target.
Any other point of a body with a check only `Verify` runs returns `ErrUnsupported` with "call Document.Verify first", such
as one whose nearest point is the edge of a hole.
The tolerance of `Body.LocatePoint` and `Body.DistanceToPoint` is a tessellation chord, not an accuracy. A body
that holds a coarser mesh than the tolerance asks for, such as some Boolean results, is read at the mesh it holds: no
error is returned, and the `Bound` of the distance shows the mesh that answered.
`Body.DistanceToPoint` from a point the mesh puts outside, near a bore or slot
of a large body, reads within the mesh bound of the exact distance when a chain
of points clear of the mesh by more than its bound leads out of the body's box.

A `Union`, `Cut` or `Intersect` result that its own record does not decide
first combines its operands' exact answers through the operation history. A point inside either operand
of a `Union` is inside it; a point inside the target of a `Cut` and on the
tool's boundary is on its boundary; a point outside either operand of an
`Intersect` is outside it. Each operand answers from its own exact record as
described above, and an operand that is itself such a result is read the same
way. A point on the boundary of two operands at once, or where an
operand has no exact answer, falls back to the verified mesh. A result with
any operation diagnostic other than `OpDiagChainAllowanceApplied` (a shifted
retry or an embedding reach, for example) and a Boolean that trims a `LoftFromPoint` cone always read the verified mesh. A
moved, mirrored or copied result answers as its source does at the point carried back.

Surfaces are `decad.Plane`, `decad.Cylinder`, `decad.Cone`, `decad.Sphere`, `decad.Torus`, `decad.Faceted`,
`decad.NURBSSurface` and others, told apart by `decad.SurfaceKind`. A `decad.Mesh` is an output only. It is never
the body representation.

## Verification

For an unadjusted mesh Cut, Verify can prove non-overlap with an exact same-set
analytic copy of its consumed tool. If a requested gap cannot be measured, the
report has an undecided-clearance diagnostic and no clearance row.

`Document.Verify` checks every live body and returns a `*decad.Report`. Pass options to add checks:

| Option | Check |
|---|---|
| `decad.WithTolerance` | Sets the relative tolerance. |
| `decad.WithMinWallThickness` | Finds walls thinner than a minimum. A wall that misses it by no more than the rounding of the body's coordinates meets it. A body turned by an angle, or drawn on a tilted plane, reads its wall `Approximate`. |
| `decad.WithPullDirection` | Finds undercuts along a mold pull direction, read to within the rounding of its numbers and of the body's placement. |
| `decad.WithConcaveRadius` | Reports concave corner radii. |
| `decad.WithClearances` | Reports the gaps between bodies. |
| `decad.WithSkippedPair` | Leaves one body pair out of the pair checks; `Report.SkippedPairs` lists it. |

Two bodies designed to touch can differ from a touch by the rounding of their numbers. Where `Verify` can bound such
a pair, `Report.Touches` lists it with a `Width`: every point inside both bodies is within that width of each
body's boundary. The pair has `decad.DiagTouchWithinWidth` and the report stays `decad.Suspect`.
`Report.OnlyTouches` is true when no pair overlaps and every finding about a pair is such a touch.
Today this covers a round wire revolved in the groove of a solid of revolution on the same axis, facing flat
caps of two extrusions, and a shaft of extrusions, their unions and cuts in the round hole of an extrusion whose axis
it shares within rounding.

`decad.Status` is the verdict, from best to worst: `decad.Sound`, `decad.Suspect`, `decad.Violating`,
`decad.Interfering`, `decad.Unsound`. `decad.Unverified` means nothing was decided.
`Report.Passed` is true only for `decad.Sound`. `Report.ForBody` returns one body's `*decad.BodyReport`.
A `decad.Diagnostic` states each reason a report is not sound, with its `decad.DiagnosticCode`.

A threaded body can keep two shapes: its own surface, which its queries and exports use, and the thread as cut, which
later operations read. A plate with a ball, cone or torus cut out of a flat face, and some other joined parts, keep two
shapes too. Where the body's own shape leaves a question open, `Verify` answers that question from the cut and lists the
body in `Report.Rechecked`. Every other reading stays that of the own shape, so an option never makes a proven area or
volume less exact.

| Field | What it says is read from the cut |
|---|---|
| `BodyReport.AsCut`, `Report.ReadAsCut` | The body's validity, area, volume, centroid and box |
| `AsCut` of `WallResult`, `UndercutResult` and `ConcaveRadiusResult` | That check's result |
| `ACut` and `BCut` of `Interference`, `Clearance` and `DiagnosticPair` | The answer of that pair, for body A or B |

Each `decad.Recheck` holds the row of the body's own shape, the reasons for the second reading, and the cut as a body for
reading and exporting only.

`decad.Thread` makes such a body of a plain extruded rod or plate, for whole and stopped threads without a lead-in.
`decad.Hole` makes one where it taps a through or blind hole without a head, or a through hole with a counterbore, in a
plain extruded plate. Further such threads in the same plate keep it so. The first other operation on it, such as a
`decad.Cut`, also makes the thread's cut, so it takes longer than the next ones.

`decad.Union` can join bodies that touch only along an edge or at a corner into one body, by moving one within the
gap tolerance. `Verify` reads such a body as `decad.Suspect` with `decad.DiagUnprovenConnection`: parts of it may only
touch there. Overlap them by a real depth, or keep them as separate bodies. A turned body that a Boolean leaves
pinched at a point of its axis, such as a round bar less a ball that touches its end face, reads the same.

A rectangular block with a top slot or corner notch can keep exact rounded inner corners in a closed inward shell
or in one opened at the opposite cap. Such a block can also be
opened at one flat side wall that its cut does not reach. `Verify` reads these shells as `decad.Sound`,
but a minimum-wall check can stay undecided. A blend of one of their inner edges may answer on the body's mesh, with
wider bounds than the shell's own. A blend selected with `ParallelTo` alone can also take smooth tangent edges and be
refused.

A block with rectangular pockets, rectangular through holes or rectangular bosses, made by a Boolean, keeps exact
rounded inner corners in an inward shell opened at one flat side that every feature stays more than twice the wall away
from. The opened side may be several rectangles apart, such as the two tops beside a slot that runs across a block.
A blend of an edge of such a slot shell may answer on the body's mesh, and may take smooth tangent edges with it.
`Verify` reads it as `decad.Sound`. With through holes, `Body.Section` answers it on planes square to
a world axis; a plane that crosses a rounded corner carries a bound. With rectangular bosses, `Body.Section` refuses
an upright plane that enters the cavity through the opened side.

A plate with one rectangular boss flush with one of its sides, or with two adjacent ones, also keeps exact rounded
inner corners in a closed inward shell or one opened at the boss top or the plate bottom, and `Verify` reads it as
`decad.Sound`. A blend of one of its inner edges answers on the body's mesh, and some edges at the rounding refuse.
A second `decad.ShellClosed` refuses it, and a `Body.Section` plane through the rounding carries a bound. Opening a side wall of such a plate still leaves the
corner sharp.

An inward `decad.Shell` of a mesh solid, or of a Boolean result it cannot shell exactly, can leave an inner corner sharp
where the true wall is rounded with the thickness as radius. `Verify` reads that body, and every body built from it, as
`decad.Suspect` with `decad.DiagSharpInnerCorner`. Its volume and area bounds do not cover the rounding.

An outward `decad.Shell` or `decad.ShellClosed` of a rectangular block, keeping every face or all but one, rounds every
outer edge and corner with the thickness as radius. It does so where each coordinate of the block grown by the
thickness is an exact float: whole and dyadic millimetre sizes are, a 10 mm side with a 0.1 mm wall is not. The block
must also be drawn on a sketch frame that lies along world axes; a rectangle drawn on a tilted frame stays sharp, while
a block turned by `decad.Transform` after it is built is rounded. The minimum wall of a rounded shell reads the
thickness exactly, or with a small bound where a turn is not exact in floats, such as one by 45°. `LocatePoint` answers every point
of that shell from its record, `decad.PointOnBoundary` on each of its faces, and a pull along the removed face's normal reports an undercut at
the rounded edges under the opposite face. Every other outward or centered shell that keeps a sharp outer corner reads
`decad.Suspect` with `decad.DiagSharpOuterCorner`, and so does every body built from it. A prism with both caps removed
and a revolve carry no such mark.

## Motion, linkages and contact

- `Document.VerifyMotion` sweeps moving bodies along a `decad.Motion` and reports collisions. Tune it with
  `decad.WithResolution`, `decad.WithMotionTolerance` and `decad.WithMinClearance`.
- A `decad.Linkage` (from `decad.NewLinkage`) joins links with `decad.Revolute` and `decad.Prismatic` joints.
  `Document.VerifyLinkage` checks a `decad.Drive`, and `Document.VerifyJointBox` checks a whole box of joint values.
- `Document.ContactPair` classifies how two posed bodies touch, and `Document.SweepPair` finds first contact along
  two paths. Where a faceted body's surface bound is wider on some edges than elsewhere, `ContactPair` charges an edge's
  bound only where the edge can reach the other body, so a gap far from it stays provable; `SweepPair` charges the widest
  bound everywhere. A `ContactPair` band or undecided answer with no manifold is read again with each faceted body's distance
  between surfaces in place of its vertex bounds, so it can narrow to a smaller band or to `ContactSeparated`. `Document.ProvePairSeparated` returns whether an exact planar proof certifies a strict gap between two
  posed bodies; false means the caller must use its existing contact check. It returns false for a body whose checks
  `Verify` has not run, and the refusal once `Verify` has found one. `ContactPair`, `SweepPair` and `Document.SweptBox`
  return `ErrUnsupported` for such a body, so call `Verify` first.
- `Body.Digest` and `Document.PairDigest` return a `decad.Digest`, an identity of everything the evaluator reads from
  a body or an ordered pair of bodies. When both bodies are live and in one container, equal pair digests mean
  `Intersect` gives the same answer, so a caller can prove one pair once. A body that keeps live sketch entities has no digest and returns
  `ErrUnsupported`.
- The `dynamics` package builds a `dynamics.World` from a document, steps it, and records a `dynamics.Timeline`.

## Parts, exploded views and diagrams

The `parts` package names the placed bodies of one document and the joints between them. A `parts.Set` is a builder
(`parts.NewSet`, `Set.Add`, `Set.Join`) and edits only itself; every other method is a query that leaves the document
as it found it.

- `Set.Explode` pulls each part away from the part it joins, along the joint's axis or contact normal, and returns
  a `parts.Exploded`: a `Placement` and `Offset` per part, a label `Anchor`, `Leaders` that join the two ends of each
  joint and the part pairs whose exploded boxes still meet. Tune it with `parts.WithExplodeGround` and
  `parts.WithExplodeGap`.
- A `parts.Joint` is a `parts.PinInBore`, `parts.PinInSlot`, `parts.FaceContact`, `parts.Contact`, `parts.Keepout` or
  `parts.Tie`. Its axis is read from the matched cylinder faces; where the faces show none, `Joint.Axis` is used,
  and `ExplodedPart.Pull` says which source gave each direction. `parts.WithFitTolerance`,
  `parts.WithAxisTolerance` and `parts.WithMaxFit` tune the matching.
- `Set.Views` poses each part alone for a part sheet: centred in the assembled orientation, or by `parts.WithPartPose`,
  with its bounds, a label anchor and a `parts.Port` at each joint.
- `Set.BOM` returns the bill of materials: one `parts.BOMRow` per `Spec`, with quantity, material, the volume of one part
  and its mass. `parts.Summary.WriteMarkdown` writes the bill, the joints, the exploded layout and the connection diagram
  as one Markdown page.
- `Set.Explode` also takes stages: `parts.WithExplodeStages` runs ordered `parts.Stage` values, each moving named parts or
  container groups along their joints or a stated direction, by what they must clear (`parts.ClearJoined` or
  `parts.ClearAll`), alone or together. `parts.WithPartGap` sets one part's gap and `parts.WithExplodeScale` scales
  every offset. `Joint.Pull` states the direction a part leaves its neighbour. Each `parts.ExplodedPart` reports its
  stage, direction, travel, clearance and `parts.PathState`, each `parts.Leader` its `Separation`, and
  `Exploded.Hidden` lists the pairs where one part may hide another along a view direction.
- `parts.WithDerivedExplode` derives the removal order and direction of the parts no stage names from their
  tessellations: a part leaves along a joint axis or a world axis once nothing still present blocks it, and parts that
  block each other leave as one rigid group. `parts.WithRemoval` takes a `parts.Removal` (`Direction`, `After`, `Before`,
  `Group`) per part. A pair the tessellation cannot decide counts as free, so the result is a layout, not a proof; a
  part with no free direction is `decad.ErrDegenerate`. A part nothing blocks leaves in the round just before the
  first part it blocks, so it sits next to that part. The layout places the part removed last nearest the assembly
  and each part removed earlier beyond the parts removed after it. Identical parts of one round placed by
  translation end beyond the same parts of their round, so they travel the same distance unless a part removed
  later stands in the way of only some of them; `Exploded.Stages` lists the rounds in that placing order. The
  result sets `Exploded.Derived`
  (layout-grade). Each derived
  `parts.ExplodedPart` reports its `Order` and `Round` and a `Pull` of `AxisFromFaces`, `AxisDeclared`, `PullDeclared`,
  `WorldAxis` or `RemovalDirection`. `Exploded.Blocked` lists each `parts.BlockedPair` that forced the order (mover,
  blocker, direction and the witness point and height), and `Exploded.Undecided` each `parts.UndecidedPair` read as
  free. Identical bodies at different positions share one projection per direction.
- A derived explode of a thin assembly whose layers are not coaxial keeps every layer on its axis. Each explicit stage
  that moves parts along a direction gets a layer of its own, nearest the base. A derived rigid group whose members are
  joined by pins along the spread's axis is stacked along it, the largest footprint nearest the assembly, and
  `ExplodedPart.Stack` gives each member's place. A layer steps along `Spread.Shear` only where a part joined to it,
  not on a shared axis, would be covered. The layers are settled along the axis so no two parts of different layers
  meet. `Exploded.Spread` (a `parts.Spread`) reports whether it ran, the axis, `Shear`, the extents `Width`, `Depth` and
  `Height` and a `View`; each `parts.ExplodedPart` carries its `Layer` and the `Slide` the spread added to its
  `Offset`. `parts.WithoutExplodeSpread` keeps the layers stacked and needs `parts.WithDerivedExplode`,
  else `decad.ErrDegenerate`. Every `Explode` fills `Exploded.Guides`: a `parts.Guide` per moved part, from where it
  assembles on its joint partner (its parent in the joint walk, else the ground) to its `Anchor`, with the `Partner`,
  the `Joint` and the part's `Size` so a caller can skip small parts. Each guide's `Inline` says whether the part sits
  on its partner's line. decad draws nothing; draw the guides as segments
  with a renderer that draws 3D lines, for example solidlens `Scene.Lines`. `Exploded.Hidden` lists a pair only when
  the two boxes' exact projections overlap.
- `Set.Check` judges each declared joint against the faces and bounds of its two parts and lists the pairs of parts whose
  boxes meet with no joint naming them. It never runs `Document.Verify`, and a `Contact` or `Keepout` joint of a body
  whose checks `Verify` has not passed is `Undecided`. Each `parts.JointResult` is `Confirmed`,
  `Contradicted`, `Undecided` or `NotChecked`, and one that is not `Confirmed` carries a typed `parts.Cause`.
  `parts.WithContactTolerance` sets how near parts must come to be listed. A `Contact` or `Keepout` joint is read from
  box gaps and point witnesses; `parts.WithWitnessSearch` also looks for a proven contact in each listed pair, and
  `parts.WithVerifyReport` lets a `Verify` report the caller already has settle what the structural rules leave open.
- `Set.Infer` lists the pin-in-bore and pin-in-slot joints the faces suggest between the parts, with the clearance it
  measured, and `Check` reports those no declared joint covers in `JointReport.Inferred`. Nothing is added to the `Set`.
- `Set.Linkage` builds a `decad.Linkage` from the joints, rooted at a ground part: parts held by fixed joints form a link,
  a turning joint becomes a revolute about its axis and a sliding one a prismatic. It returns the joints it could not place,
  for `Linkage.Close` or for repair, and `Document.VerifyLinkage` checks the result.
- `Set.Graph` returns the connection diagram as nodes and edges, and `Graph.WriteMermaid` writes it as a Mermaid
  flowchart.
- A `JointReport` or `Exploded` belongs to the `Set` that returned it. `Set.Linkage` and `Summary.WriteMarkdown` return
  `ErrDegenerate` for one of another `Set`, and `Set.Graph` leaves every edge `NotEvaluated`.

## Import

`decad.ReadSTL`, `decad.ReadOBJ`, `decad.ReadThreeMF`, `decad.ReadSTEP` and `decad.ReadIGES` read a triangle mesh file, a STEP solid or a planar-faced IGES solid B-rep into a `decad.MeshBody`. A `decad.MeshBody` is not a
`decad.Body`: no feature or Boolean takes it. `decad.SolidFromMesh(d, m)` builds a command whose `Do` turns a closed one into a solid body that does take part. `Verify` proves that mesh does not cross itself and leaves the body's validity undecided where it does. A vertex that no triangle uses is left out of the solid. A `decad.MeshBody` reports whether its triangles close into a surface, and its bounds,
area and enclosed volume.

`decad.ReadSTEP`, `decad.ReadSTEPAssembly` and `decad.ReadIGES` cut each planar face on their own. A face with a
corner on a straight side can give a triangle of no area there, which leaves the mesh open. Where the triangles read do
not close and some have no area, the readers split the triangles beside such a one at its middle corner and drop the
flat one, as `decad.WithMeshSplitFlat` does. They use the result only if no triangle with area is dropped, the number
of triangles is the same, it closes and its signed volume is positive; otherwise the mesh is as read. A closed mesh is
not proven to be a solid: `decad.SolidFromMesh` decides that.

`decad.ReadThreeMF` reads the package's model part. A component or build item of it may name an object of another model
part by a 3MF production extension path, as slicer project files do; that part is read when the build first follows such
a reference, with its own object ids. A part in another unit than the model part is `decad.ErrUnsupported`, a path on a
component of such a part is `decad.ErrMalformedMesh`, and the byte and triangle limits are over all the parts read
together. A package read this way need not give a closed mesh.
Its build may place at most three times the triangle limit plus the vertices the parts read declare, counting an object's
vertices each time it is placed; more is `decad.ErrMeshTooLarge`. The limits do not promise a safe peak memory.

`decad.ReadSTEPAssembly` reads a single-level STEP assembly, such as one `export.STEPItems` writes, into a
`decad.STEPAssembly`: the assembly's name, one `decad.STEPProduct` per distinct part and one `decad.STEPOccurrence` per
placed use. A product holds its name, its colour when the file states one colour for it through the style chain
`export.STEPItems` writes (otherwise nil; a channel outside [0, 1] there is `decad.ErrMalformedMesh`), and its
`decad.MeshBody` in its own coordinates, read once, as `decad.ReadSTEP` reads it, however many occurrences name it. An occurrence holds its name, a
pointer to the shared product and an `r3.Transform` that moves the product's mesh into the assembly.
`decad.WithMaxMeshTriangles` is one budget across all the products. A file without assembly structure reads as one
product with one occurrence at the identity. A nested assembly, a mapped item, a part with several shape
representations, a reversed or missing placement, an axis or reference direction left unset, and representations
in different length units are `decad.ErrUnsupported`.
The whole read fails when one part fails, and a part's B-rep error names that part.

`decad.WithChordTolerance` sets how far a circular edge that `decad.ReadSTEP` or `decad.ReadSTEPAssembly` reads may lie
from the chords that replace it, 0.01 mm by default. An arc takes at least 2 chords and a whole circle at least 3.
`decad.ReadSTL`, `decad.ReadOBJ`, `decad.ReadThreeMF` and `decad.ReadIGES` check the option and ignore it, because
they read no curved edges, and `bodywire.Body.Tessellate` refuses it with `decad.ErrDegenerate`, because its
tolerance argument is the chord.

| Reading | Method |
|---|---|
| Connectivity | `MeshBody.Report` counts boundary, non-manifold and misoriented edges, shells and zero-area triangles. |
| Size | `MeshBody.Bounds`, `MeshBody.Area`, `MeshBody.Volume` |
| Triangles | `MeshBody.Vertices`, `MeshBody.Triangles` |
| Position | `MeshBody.LocatePoint`, `MeshBody.DistanceToPoint`, `MeshBody.ClosestPoint` answer exactly for a closed mesh. `MeshBody.Clearance` measures the least distance between the regions two closed meshes enclose, zero when they share a point, as a `decad.MeshClearance` with a witness point on each. |
| Mass | `MeshBody.MassProperties` reads the uniform-density mass, centre and centroidal inertia of a closed, outward-wound mesh, exact up to the rounding of each float. |
| Section | `MeshBody.Section` cuts a closed mesh with a plane into a `decad.MeshSection`: its outline, and its area and perimeter, exact for the mesh up to their bounds. `SectionOutline.Regions` groups the loops into outer loops with their holes. |

`MeshBody.Volume` is `decad.ErrNotSolid` unless the mesh is closed and wound counter-clockwise seen from outside.
`MeshBody.MassProperties` counts a region where the mesh crosses itself by winding, as `MeshBody.Volume` does, while
the point queries and `MeshBody.Clearance` read such a region by ray parity.

`decad.RepairMesh` returns a mended copy of a mesh body and a `decad.MeshRepairReport` of what changed. It always drops
triangles that carry no surface, and `decad.WithMeshWeld`, `decad.WithMeshOrient` and `decad.WithMeshFillHoles` merge
close vertices, wind shells consistently and close simple holes. `decad.WithMeshSplitFlat` mends a mesh that is
closed only through triangles of no area: it splits the triangle beside such a one at its middle corner, moves no
vertex and keeps the signed volume, and the report counts the split and skipped groups of flat triangles. Its zero-area test is exact, so it can drop a triangle that the default test keeps, and a mesh with no other triangle
is then `decad.ErrDegenerate`. A neighbour wound the wrong way leaves its group skipped, even with `decad.WithMeshOrient`. Read `MeshBody.Report` on the result to
see whether the mesh closed. `decad.ReduceMesh` thins a mesh body by clustering its vertices into cells of a stated size, and `decad.ReduceMeshWithin` picks the cell for a stated surface distance and proves it. `decad.CollapseMesh` thins a closed mesh by merging its shortest edges to a stated triangle count, keeping it closed and without a proven surface distance (a part that has come down to a tetrahedron stays, so a mesh of several parts can end above the count), and `decad.RemeshMesh` rebuilds one from near-equilateral triangles of a stated edge length. `decad.RefineMesh` splits the long edges of a mesh body at their
midpoints, so it covers the same surface with shorter edges. `decad.SubDMesh` refines a polygon cage by Catmull-Clark subdivision into a mesh body, a smooth shape drawn by moving the cage's vertices. `decad.GyroidLattice`,
`decad.SchwarzPLattice`, `decad.DiamondLattice`, `decad.NeoviusLattice`, `decad.IWPLattice`, `decad.FischerKochSLattice`, `decad.LidinoidLattice` and `decad.SplitPLattice` fill a box with a gyroid, Schwarz P, diamond, Neovius, IWP, Fischer-Koch S, Lidinoid or Split P lattice, the walls used for print infill, as a closed mesh body, and `decad.Infill(b, kind, cell, level)` returns a command that fills a solid body with one, keeping the lattice material inside it. `InfillCommand.Resolution` sets the samples to a cell and `InfillCommand.Skin` keeps a solid skin of that thickness round the part. An error from `Do` carries `OperationInfill`, except a bare Boolean error, which keeps `OperationIntersect` or `OperationUnion`. The history records the `OperationIntersect`, or with a skin the `OperationUnion`. `decad.ScaleMesh`
stretches a mesh body by a separate factor along each axis about a point; a negative factor mirrors it.
`decad.ScaleBodyMesh` does the same to a solid body, as a mesh, after tessellating it.

### Mesh facet print reading

`Mesh.FacetPrintReading` measures whole stored facets in a print pose with +Z up.
The near-bed area includes facets whose vertices all lie within the requested height
of the lowest referenced vertex. The steep area includes other downward facets
whose squared downward normal ratio strictly exceeds the requested threshold;
the maximum ratio also excludes near-bed facets. A sheet uses its positive side.
The measurement bounds cover stored facets, while `MeshBound` reports positional
displacement separately. The reading does not establish physical bed contact or
true-body area and slope. A mesh without boundary verification is `ErrUnsupported`;
more than 65,536 facets returns a `FacetPrintLimitError` wrapping `ErrUnsupported`.
Invalid geometry or threshold returns `ErrDegenerate`, wrong units `ErrUnitKind`,
nonfinite requests or unrepresentable results `ErrNotFinite`, and a negative
height tolerance `ErrNegativeMagnitude`.

### Mesh surfaces

`decad.NewMeshSurface` snapshots a tessellated `Mesh` with its proven bound.

`decad.NewMeshBodySurface` snapshots a `MeshBody` with a caller-stated bound.
Both accept open and closed meshes. `MeshSurface.Bound` and `MeshSurface.Bounds`
return the displacement bound and corner box. `MeshSurface.Transformed` returns
an immutable rigid image with transform error added to the bound.

`MeshSurface.Distance` reads boundary distance. `MeshSurface.ProveFartherThan`
proves a strict separation, while false leaves the surface distance undecided.
`MeshSurface.DistanceToPoint` and `MeshSurface.LeastDistanceToPoints` measure a
point or a point set against the boundary. Each `MeshSurfaceDistance` carries
`Distance`, `MeshDistance`, witness points and rounding bound; `Lower` returns a
proven lower limit. A surface inside a closed surface can have positive boundary
separation even when `MeshBody.Clearance` reads zero for the enclosed regions.

## Export

`export.STEP`, `export.IGES`, `export.STL`, `export.OBJ`, `export.ThreeMF` and `export.GLTF` write a body to an `io.Writer` at a chord tolerance. `export.IGES` writes the body's tessellation as planar-faced solid B-reps of an IGES 5.3 file, a solid for each lump with a void shell for each cavity, which `decad.ReadIGES` reads back to the same vertices.
`export.GLTF` writes a glTF 2.0 JSON file with its mesh embedded, in metres.
The chord tolerance limits the chording alone: `Mesh.Bound` also covers how far the body holds its own vertices, so it
can exceed the tolerance, and `Body.Tessellate` and the mesh writers answer with that bound. An analytic STEP file
states exact surfaces instead, so `export.STEP` returns `decad.ErrUnsupported` there for a tolerance below the largest
bound `Vertex.Position` states on a body that is not faceted, or below the distance from an end of a
circle or arc to the circle the file would state.
`export.STLAlignedCircles` requests forward circle sampling for whole reversed holes in an eager XY extrusion
or its single eager axis mirror. It checks liveness at capture and rejects unsupported history or deferred placement.
Use millimetres and a fresh body. A matching VerifyAll cache entry or a failed optional proof writes ordinary STL.
The result is true only after a complete aligned write. Only the ordinary mesh enters the cache.

`export.STL`, `export.OBJ` and `export.GLTF` send their file in blocks of 32 KiB. The first write error, a short write
included, ends the writing: the writer is not called after it, and the export returns that error. For `export.STL` and
`export.OBJ` a cancellation seen after it is returned instead. A cancellation the export sees before writing leaves
the writer untouched. Once `export.STL` or `export.OBJ` sees its context cancelled it calls the writer no more, so the
writer holds only the blocks already sent: whole blocks, unless a short or failed write took part of one before that
check. `export.GLTF`, once it writes, writes every block unless a write fails: a cancellation first seen at its last
check returns the context's error with the whole file written.
`export.NewFacetedSTEPFile` writes the tessellation as planar STEP faces. Each faceted solid face is named
`decad:face:<k>`, numbering the facet's source face from 0 in the order the faces first appear. STEP also writes supported
sheets as surface models, preserving supported analytic faces when possible. `decad.ReadSTEP` reads these models into
a `MeshBody`, retaining their open or closed boundaries. STEP assemblies also accept sheet parts.
`bodywire.Write` prefers analytic STEP geometry and falls back to facets when needed, including when the receiver
cannot read an analytic STEP surface. It sends sheet bodies as facets. `bodywire.Read` returns a read-only body,
and `bodywire.Body.IsSheet` identifies a sheet. The receiver can tessellate analytic geometry at its requested
tolerance. Faceted records retain the sender's claimed boundary bound, available through
`bodywire.Body.SourceBoundaryBound`, and refuse a finer tolerance. `bodywire.ReadSTEP` reads a STEP file into the same
received-body representation. `bodywire.ReadSTEPAssembly` reads each distinct assembly product into a received body,
sharing that product across its placed occurrences. The bodies retain their faces and edges in product coordinates;
each occurrence carries the placement into assembly coordinates. The input byte limit applies at read, and the
triangle limit applies when each body is tessellated.

`bodywire.WriteDisplay` writes a solid's boundary-verified `VerifyAll` tessellation as a display mesh.
`bodywire.WithUnverifiedDisplay` requests `VerifyNone` for a solid or sheet and marks the record;
`bodywire.Body.IsUnverified` reports the mark. Tessellation may still refuse invalid geometry.
`bodywire.Body.IsDisplayMesh` identifies the frame on receipt. It preserves the held vertices and triangle
indices, carries the sender's claimed boundary bound, and provides no source face identity or exact solid geometry.

A received analytic body, or a STEP file that is not a decad faceted product, keeps its faces and
edges: `bodywire.Body.Faces` and `bodywire.Body.Edges` return `bodywire.Face` and `bodywire.Edge` handles,
`bodywire.Face.Area` and `bodywire.Edge.Length` measure the received geometry in closed form with only rounding as
the bound (planar, cylinder, cone, sphere and torus faces, lines, circles and hyperbolas; a face shape the readings do not
cover is `decad.ErrUnsupported`), and
`bodywire.Body.TessellateTopology` returns a `bodywire.Tessellation`: `Tessellate`'s mesh plus the face of every
triangle and the mesh vertices along every edge. A faceted record whose faces carry the writer's source-face labels
(a `DCS2` frame, or a decad faceted solid STEP file read with `bodywire.ReadSTEP`) has one `decad.KindFaceted` face
per source face, measured as the sum of its facets. A sheet frame carries the same faceted faces, one per source
face of the sheet. An unlabelled faceted record and a sheet frame from an older writer carry no faces; a receiver
built before sheet faces refuses a new sheet frame as malformed, so upgrade receivers first.
The returned `MeshBody` does not carry a proven
error bound to the original body. The receiver reads planes, cylinders, cones, sphere caps, sphere patches of great-circle arcs, whole spheres and
tori whose loops are a ring, band, patch, horn patch or pipe bend, and tessellates spheres and tori at its own tolerance, so a
filleted box, a filleted rod or a ring torus arrives as analytic geometry. It supports only the analytic geometry its
STEP reader accepts.
`bodywire.Body.Tessellate` takes `decad.WithMaxMeshTriangles` and `decad.WithMaxMeshBytes` and returns
`decad.ErrMeshTooLarge` past either, before it allocates the sampling that would exceed it. A triangle limit can lower
the 5,000,000 default but not raise it. `bodywire.Read` reads the frame's compressed bytes in bounded chunks, so a
header that declares more bytes than the reader supplies fails as a malformed frame without a matching allocation.
`export.ThreeMFItems` writes several bodies as one 3MF file of named objects, each moved by a rigid `export.ThreeMFItem.Placement`, for a whole build in the assembled pose or pulled apart.
`export.PNG` draws a body as an orthographic, flat-shaded PNG image from a `export.View`, such as `export.IsometricView`. `export.PNGBodies` draws several bodies together in one image, each in its own colour when `export.View.Colors` gives them. Set `export.View.Outlines` to draw the visible feature edges over the shading, `export.View.HiddenEdges` for the hidden ones as dashes, `export.View.Shadows` for the key light's shadows, `export.View.ShadowSoftness` for soft ones, `export.View.Gloss` for a specular highlight, `export.View.Opacity` for translucent bodies, `export.View.BackColor` for the colour of faces looking away, or `export.View.FieldOfView` for a perspective camera, which draws outlines, hidden edges and shadows too.
`export.GCodePerimeters` writes the outline of each print layer of a body, and rectilinear infill inside it when the spec sets an infill spacing, as G-code from an `export.GCodeSpec` (layer height, line width, filament diameter, feed rate, an optional infill spacing, solid layers, a perimeter inset, a retraction, nozzle and bed temperatures, a fan, a skirt and start and end code). `export.DXF` writes the feature edges of a body as an ASCII DXF drawing along an `export.DrawingView`, with hidden edges on their own dashed layer. `export.DXFViews` lays several views of a body in a row on one sheet. `export.DXF` and its siblings draw a whole circle that faces the view as a `CIRCLE` and an arc as an `ARC`. `export.DXFSheet` draws them at a stated scale on paper of a stated size, inside a border with a title block of a title, up to six labelled fields and the scale, with the overall size of each view, the diameter of each whole circle and the radius of each whole arc as dimensions, and a centre cross on each whole circle and arc when `CentreLines` is set. `export.DXFSection` draws the cut of a body by a plane with its outline and hatching, as a section view.
`export.MeshSTL`, `export.MeshOBJ`, `export.MeshGLTF`, `export.MeshPNG` and `export.MeshDXF` write a `decad.MeshBody` in the same formats, as it is, with no tolerance.
`export.STEP` writes planes, cylinders, cones, spheres and tori as analytic surfaces when every face of the body allows it, and otherwise writes the body's mesh facets. A cone that flat sides cut, such as a chamfered nut's, keeps its face too, with hyperbola edges. A file with analytic surfaces states an uncertainty of 1e-7 mm in its representation context: every face, edge and vertex in it is proven to lie at most that far from the body. A body without that proof is written as facets, and a file of facets states no uncertainty.
When this faceted stream has one solid with one closed outer shell, `export.STEP` writes it as a compact
`FACETED_BREP` with polygon loops that share the mesh's Cartesian points.
A body with a facet edge shorter than 1e-7 mm is written with the same facets as edge-and-vertex `ADVANCED_FACE`s,
as `export.NewSTEPFile` writes them: a polygon loop that short reads as an invalid solid.
A fillet's horn torus corner, which closes on its axis at a vertex, such as a pocket mouth's, is written as a torus. A
whole sphere or ring with no edge on it, such as a revolved ball or torus, is written as one complete analytic surface. A bend of a round bar or pipe swept along lines and arcs is written as a torus. A sphere face bounded by one circle, such as a hemisphere, a dome or a capsule end, is written analytic.
An edge curve wrapped in `SURFACE_CURVE` or `SEAM_CURVE` is read as its 3D curve; the pcurves' 2D geometry is ignored. A wrapper
or `PCURVE` with a missing field or an undefined reference is `decad.ErrMalformedMesh`.
`decad.ReadSTEP` reads sphere caps, sphere patches of great-circle arcs, whole spheres, and the ring, band, patch,
horn patch and pipe bend of a torus, each cut into points on its surface at the read's chord.
A cylinder, cone, sphere or torus face whose edges do not lie on the surface it states, all the way round, within 1e-6 mm
and rounding is `decad.ErrUnsupported`, as is a cone face in a file that assigns no plane angle unit.
`export.STEP` writes a solid with a cavity as a `BREP_WITH_VOIDS` of its outer shell and the cavity shells, and a body of several lumps as one solid per lump. A round cavity that a `Cut` left strictly inside a prism is written with its exact faces, although the body itself holds a mesh. `Body.Area` and `Face.Area` of the body `Cut` returned read those exact faces too, so its flat faces state no meshing error. A moved or copied one is written as flat faces and states the mesh's areas.
`export.STEPItems` writes several bodies as one STEP assembly, and `export.NewSTEPItemsFile` builds it in memory. Each
`export.STEPItem` places a body by a rigid `Placement` under a unique `Name`, and may set a `Color` and a chord
`Tolerance`. Each distinct body is one named part, encoded as in `export.NewSTEPFile`, and each item is one named
occurrence. A held faceted body that refuses the call's tolerance is written at its own minimum mesh bound, which
keeps all its facets. `export.STEPItemsFile.Parts` reports the tolerance each body used. A non-zero `STEPItem.Tolerance`
is used as given and its refusal is returned. `decad.ReadSTEP` refuses an assembly with `decad.ErrUnsupported`, and
`decad.ReadSTEPAssembly` reads its names, placements and colours when `decad.ReadSTEP` reads each part alone.
`export.NewSTEPFile` builds a read-only `step.Document` in memory and returns the header and model
validation errors of `step.Builder.Build`. STEP header fields use `export.WithSTEPAuthor`,
`export.WithSTEPName`, `export.WithSTEPOrganization` and `export.WithSTEPTimestamp`.

## Errors

Branch on a sentinel with `errors.Is`.

| Sentinel | Meaning |
|---|---|
| `decad.ErrUnsupported` | The evaluator does not build that combination. |
| `decad.ErrDegenerate` | The input is nil, empty or geometrically degenerate. |
| `decad.ErrNegativeMagnitude` | A length or angle magnitude was negative. |
| `decad.ErrNotFinite` | A number was NaN or infinite. |
| `decad.ErrUnitKind` | A quantity had the wrong unit kind. |
| `decad.ErrNoMatch` | A selector matched nothing. |
| `decad.ErrCardinality` | A selector matched the wrong count. |
| `decad.ErrBooleanFailed` | A boolean could not produce a result. |
| `decad.ErrNotSolid` | A solid-only reading was asked of a sheet. |
| `decad.ErrForeignBody` | A body belongs to another document. |
| `decad.ErrCrossContainer` | One operation read bodies or sketches from different containers. |
| `decad.ErrContainerLayout` | `ContainerReport.Err` found a body in the root or an empty container. |
| `decad.ErrContainerNotEmpty` | `Container.Remove` named a container that still holds a member. |
| `decad.ErrRemovedContainer` | A mutation named a container `Container.Remove` had deleted. |
| `decad.ErrRetiredBody` | A body was already consumed by a feature. |
| `decad.ErrConsumed` | `Do` was called on a feature command that already ran. |
| `decad.ErrStepScope` | A call broke the rules of `decad.RunSteps`: no step ctx, another step's body, a pre-run body consumed, a call that cannot name its step, or a step ctx used after its run. |
| `decad.ErrStepIdentities` | A step used up its identity block. |
| `decad.ErrMalformedMesh`, `decad.ErrMeshTooLarge` | An STL or OBJ file was malformed, or held more than the import limits allow. |
| `decad.ErrForeignProfile`, `decad.ErrStaleProfile`, `decad.ErrInvalidProfile`, `decad.ErrUnrecordableProfile` | A sketch profile was rejected. A region where straight walls or whole circles meet, such as a hole that touches the outline or another hole, is `ErrInvalidProfile`. Walls a positive distance apart, however small, build, and a touch on an arc or part of a circle is not checked. |

`Tessellate` of a faceted body at a tolerance below its minimum mesh bound returns a `*decad.MeshBoundError`, which
also satisfies `errors.Is(err, decad.ErrUnsupported)`. Read it with `errors.As`: `Floor()` is the smallest accepted
tolerance and `Requested()` the refused one. Every tolerance at or above `Floor()` restates the same held facets.
`Body.LocatePoint` and `Body.DistanceToPoint` do not return it: they read the held facets.
`Mesh.Bound()` can be larger at a coarser tolerance: once the tolerance reaches the largest position bound of the body's
vertices, the mesh states that one. Where an edge leaves a curved wall at a small angle, that vertex bound can be ten times
the distance between the mesh and the solid.
