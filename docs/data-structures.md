# decad data structures

This page describes the values that decad functions take and return. It starts with an index of every exported type,
then explains the model, topology, geometry, measurement and report structures in prose.
The functions that build and read these values are in the [API reference](api.md).

## Contents

- [Type index](#type-index)
- [Document and body](#document-and-body)
- [Topology](#topology)
- [Surfaces and curves](#surfaces-and-curves)
- [Measurement values](#measurement-values)
- [Meshes](#meshes)
- [Reports](#reports)
- [Paths and profiles](#paths-and-profiles)
- [Linkages](#linkages)
- [Parts](#parts)

## Type index

Every exported type of the `decad` package appears in the tables below, grouped by area. The kind column says whether
a type is a struct you read fields from, a sealed interface whose variants are listed, an enumeration, or a
configuration option.

### Model and topology

| Type | Kind | Holds | Obtained from |
|---|---|---|---|
| `decad.Document` | struct | The live set of bodies, provenance identities and operation records. | `decad.New` |
| `decad.Container` | struct | A named, nestable group of sketches, planes and bodies of one document. | `Document.Root`, `Container.NewChild` |
| `decad.ContainerReport` | struct | `RootBodies` (live bodies directly in the root) and `EmptyContainers` (non-root containers with no body beneath them), with `Passed` and `Err`. | `Document.VerifyContainers` |
| `decad.Step` | struct | `Name` and `Build`: one independent part of a model build, which `decad.RunSteps` may run beside others. | The caller |
| `decad.Binding` | struct | One parameter read: name, source text, value and direct dependencies. | `Document.Bindings` |
| `decad.Body` | struct | An immutable solid or sheet. | A feature function |
| `decad.BodyKind` | enum | `decad.BodySolid` or `decad.BodySheet`. | `Body.Kind` |
| `decad.Lump` | struct | A connected solid piece of a body. | `Body.Lumps` |
| `decad.FaceShell` | struct | A connected set of faces, open or void. | `Lump.Shells`, `Body.Shells` |
| `decad.Face` | struct | A surface bounded by loops. | `Body.Faces`, `FaceShell.Faces` |
| `decad.Loop` | struct | One boundary loop of a face. | `Face.Loops` |
| `decad.CoEdge` | struct | One directed use of an edge by a loop. | `Loop.CoEdges` |
| `decad.Edge` | struct | A curve between two vertices, with its adjacent faces. | `Body.Edges`, `Face.Edges` |
| `decad.EdgeWedge` | enum | `decad.WedgeSalient`, `decad.WedgeReflex` or `decad.WedgeUndecided`: the material angle across an edge. | `Edge.Wedge` |
| `decad.Vertex` | struct | A topological point. | `Body.Vertices`, `Edge.Start` |
| `decad.FeatureRef` | struct | The stable role that made a body, face or edge. | `Face.Origins`, `Body.Origin` |
| `decad.HeldTopology` | struct | A body's lump and void counts. | `BodyReport.Topology` |
| `decad.OperationHistory` | struct | An immutable snapshot of successful modeling calls. | `Document.OperationHistory` |
| `decad.Operation` | struct | One public call, its kind, body inputs and outputs. | `OperationHistory.Operations` |
| `decad.OperationInput` | struct | One body argument, role and consumed or referenced use. | `Operation.Inputs` |
| `decad.InputUse` | enum | `InputConsumed` or `InputReferenced`. | `OperationInput.Use` |
| `decad.HistoryCoverage` | enum | `HistoryUnknown` or `HistoryComplete` for a face map. | `FaceHistory.Coverage` |
| `decad.FaceHistory` | struct | Known successor faces and correspondence coverage. | `Operation.FaceSuccessors` |
| `decad.OperationKind` | enum | The public modeling or selector-resolution entry point. | `Operation.Kind` |

### Geometry

| Type | Kind | Holds | Obtained from |
|---|---|---|---|
| `decad.Surface` | sealed interface | Face geometry: one of the surface structs below. | `Face.Surface` |
| `decad.SurfaceKind` | enum | Names a surface variant, such as `decad.KindPlane`. | `Surface.Kind` |
| `decad.Plane` | struct | A frame whose U and V axes span the plane. | `Face.Surface` |
| `decad.Cylinder` | struct | Origin, axis and radius. | `Face.Surface` |
| `decad.Cone` | struct | Origin, axis, radius and half angle. | `Face.Surface` |
| `decad.Sphere` | struct | Center and radius. | `Face.Surface` |
| `decad.Torus` | struct | Center, axis, major radius and minor radius. | `Face.Surface` |
| `decad.NURBSSurface` | struct | Marks a free-form face. The control net is private. | `Face.Surface` |
| `decad.Faceted` | struct | Marks a polygonal face, with a bound on its displacement from the true surface. | `Face.Surface` |
| `decad.Curve` | sealed interface | Edge geometry: one of the curve structs below. | `Edge.Curve` |
| `decad.Line3` | struct | A straight edge between its vertices. | `Edge.Curve` |
| `decad.Circle3` | struct | Center, axis and radius. | `Edge.Curve` |
| `decad.Arc3` | struct | Center, axis and radius, swept counter-clockwise from start to end. | `Edge.Curve` |
| `decad.Ellipse3` | struct | Center, axis, major direction and semi-axes. | `Edge.Curve` |
| `decad.NURBSCurve` | struct | Marks a free-form edge. The control points are private. | `Edge.Curve` |
| `decad.FacetedCurve` | struct | A polygonal edge, with a bound on its displacement from the true curve. | `Edge.Curve` |
| `decad.FilletMiter3` | struct | The intersection edge of two analytic fillet patches. | `Edge.Curve` |
| `decad.CylinderCrossing` | struct | The closed edge where a round bore passes a round shaft's wall: both cylinders, which mouth, and how far the true edge can lie from them. | `Edge.Curve` |
| `decad.Mesh` | struct | Triangles as positions and index triples, with a chord bound. | `Body.Tessellate` |
| `decad.Path` | struct | An immutable ordered spatial curve in millimetres. | `decad.NewPath` |
| `decad.PathSegment` | sealed interface | One directed segment of a spatial path. | `Path.Segments` |
| `decad.LineTo` | struct | A straight segment to `End`. | The caller |
| `decad.ArcThrough` | struct | A circular arc through a point to `End`. | The caller |
| `decad.ArcAround` | struct | A circular arc about `Center` and oriented `Axis` to `End`. | The caller |
| `decad.Helix` | struct | A circular helix about an oriented axis, with a positive pitch and turn count and an optional left hand. The preceding path point fixes its radius and phase. | The caller |
| `decad.TangentLine` | struct | A straight segment along the exact tangent ray of an adjacent helix endpoint. | `Path.WithTangentExtensions` |
| `decad.Point2` | struct | A plane-local coordinate in millimetres. | The caller |
| `decad.PoseSegment` | struct | A motion between two placements, relative to the body's current placement. | The caller |

### Measurements

| Type | Kind | Holds | Obtained from |
|---|---|---|---|
| `decad.Measurement` | struct | A value, its exactness and an absolute error bound. | `Body.Volume`, `Body.Area`, `Edge.Length` |
| `decad.VecMeasurement` | struct | A position or direction with its exactness and bound. | `Body.Centroid`, `Vertex.Position` |
| `decad.Box` | struct | An axis-aligned bound with its own exactness and bound. | `Body.Bounds` |
| `decad.Digest` | array | A 32-byte SHA-256 identity of a body's or an ordered pair's evaluator state. | `Body.Digest`, `Document.PairDigest` |
| `decad.Exactness` | enum | `decad.Exact` or `decad.Approximate`. | `Measurement.Exactness` |
| `decad.MassProperties` | struct | Mass, center and inertia of a solid, with certified source moments used for some contained prism Cuts when they improve the verified-mesh reading. | `Body.MassProperties` |
| `decad.InertiaReading` | struct | The symmetric inertia tensor about the mass center in world axes. | `MassProperties.Inertia` |
| `decad.QuantityVec` | struct | Three components of one physical kind. | The caller |
| `decad.MeasuredProfile` | struct | A snapshot of a validated profile for plane-local measurement. | `decad.MeasureProfile` |
| `decad.SecondMoments` | struct | Second moments of area about the plane origin. | `MeasuredProfile.SecondMoments` |
| `decad.PointLocation` | enum | Inside, outside, on the boundary or undecided. | `Body.LocatePoint` |

### Extents, axes and sections

| Type | Kind | Holds | Obtained from |
|---|---|---|---|
| `decad.Section` | type constraint | A closed `*sketch.Profile` or an open `*sketch.Chain`. | The caller |
| `decad.Extent` | sealed interface | A linear extent for `decad.Extrude`. | The caller |
| `decad.SideExtent` | sealed interface | One side of a `decad.TwoSided`. | The caller |
| `decad.Distance` | struct | A distance and a direction. | The caller |
| `decad.Symmetric` | struct | A distance each way, or in total. | The caller |
| `decad.TwoSided` | struct | An independent extent on each side. | The caller |
| `decad.DistanceSide` | struct | One side of a two-sided extent: a distance. | The caller |
| `decad.ThroughAll` | struct | A sweep to the far side of every live body. | The caller |
| `decad.ThroughAllSide` | struct | The through-all variant for one side of a two-sided extent. | The caller |
| `decad.ToFace` | struct | A sweep that stops at a face of another body, with a signed offset. | The caller |
| `decad.Direction` | enum | `decad.Along` or `decad.Against`. | The caller |
| `decad.AngularExtent` | sealed interface | An angular extent for `decad.Revolve`. | The caller |
| `decad.SideAngular` | sealed interface | One side of a `decad.TwoSidedAngle`. | The caller |
| `decad.FullRevolution` | struct | A full turn. | The caller |
| `decad.AngleExtent` | struct | An angle and a direction. | The caller |
| `decad.SymmetricAngle` | struct | An angle each way, or in total. | The caller |
| `decad.TwoSidedAngle` | struct | An independent angle on each side. | The caller |
| `decad.AngleSide` | struct | One side of a two-sided angle. | The caller |
| `decad.ToFaceAngular` | struct | A revolve that stops at a face of another body. | The caller |
| `decad.Axis` | sealed interface | A revolve or coil axis. | The caller |
| `decad.SketchLine` | struct | An axis line in the sketch plane. | The caller |
| `decad.ConstructionAxis` | struct | A world-space point and a direction. | The caller |
| `decad.EdgeAxis` | struct | A linear edge of a body, selected by query. | The caller |
| `decad.LoftSection` | struct | One recorded section of a smooth `decad.LoftSections` feature, including its sketch and profile. | The caller |
| `decad.CircularLoftCorrespondence` | struct | Four exact rational Bernstein maps for a circular loft's cardinal quarters. | The caller |
| `decad.LoftSplit` | struct | One recorded segment of one loop and the parameter fractions at which `LoftCommand.Splits` cuts it. | The caller |
| `decad.ClosestPoint` | struct | The nearest point of a body or face to a query point, its distance reading and how far it can lie from the true surface. | `Body.ClosestPoint`, `Face.ClosestPoint` |
| `decad.MeshBody` | struct | An imported triangle mesh: vertices, triangles and what they say. Not a `decad.Body`. | `decad.ReadSTL`, `decad.ReadOBJ`, `decad.ReadThreeMF`, `decad.ReadSTEP`, `decad.STEPProduct`, `decad.NewMeshBody` |
| `decad.MeshSurface` | struct | An immutable mesh boundary with a displacement bound for distance queries. | `decad.NewMeshSurface`, `decad.NewMeshBodySurface` |
| `decad.FacetPrintRequest` | struct | Height band and squared downward ratio for a stored-mesh print reading. | `Mesh.FacetPrintReading` |
| `decad.FacetPrintReading` | struct | Bounded whole-facet areas and maximum downward ratio, with a separate mesh displacement bound. | `Mesh.FacetPrintReading` |
| `decad.FacetPrintLimitError` | struct | Facet count and limit when a mesh print reading exceeds its work ceiling. | `Mesh.FacetPrintReading` |
| `decad.MeshImportOption` | option set | A limit on `decad.ReadSTL`, `decad.ReadOBJ`, `decad.ReadThreeMF`, `decad.ReadSTEP` or `decad.ReadIGES`: `decad.WithMaxMeshTriangles` or `decad.WithMaxMeshBytes`, or the STEP chord `decad.WithChordTolerance`. | The caller |
| `decad.STEPAssembly` | struct | A STEP file's single-level product structure: the assembly's name, its distinct products and their placed occurrences. | `decad.ReadSTEPAssembly` |
| `decad.STEPProduct` | struct | One distinct part of a STEP assembly: its name, its `decad.MeshBody` in its own coordinates and its colour, if any. | `decad.ReadSTEPAssembly` |
| `decad.STEPOccurrence` | struct | One placed use of a `decad.STEPProduct`: its name, the shared product and the rigid placement into assembly coordinates. | `decad.ReadSTEPAssembly` |
| `export.ThreeMFItem` | struct | One object of a 3MF package: a name, a body and a rigid placement. | The caller |
| `bodywire.Body` | struct | Decoded read-only geometry that yields a `MeshBody` within the `decad.WithMaxMeshTriangles` and `decad.WithMaxMeshBytes` limits. `IsDisplayMesh` identifies held display facets; `IsUnverified` identifies a display record sent without mesh verification. | `bodywire.Read`, `bodywire.ReadSTEP` |
| `bodywire.DisplayOption` | struct | Configures display mesh writing. | `bodywire.WithUnverifiedDisplay` |
| `bodywire.STEPAssembly` | struct | A STEP assembly's name, distinct received products and placed occurrences. | `bodywire.ReadSTEPAssembly` |
| `bodywire.STEPProduct` | struct | One received body in product coordinates, with its name and optional colour. | `bodywire.ReadSTEPAssembly` |
| `bodywire.STEPOccurrence` | struct | A named use of a shared product with a placement into assembly coordinates. | `bodywire.ReadSTEPAssembly` |
| `bodywire.Face` | struct | A face of a received body: its surface kind, its edges and its area measured in closed form on the received geometry, or as the sum of its facets for a faceted face. | `bodywire.Body.Faces`, `bodywire.Edge.Faces`, `bodywire.Tessellation.TriangleFaces` |
| `bodywire.Edge` | struct | An edge of a received body: its faces, whether it is a seam and its length measured in closed form, or as the sum of its segments for a faceted edge. | `bodywire.Body.Edges`, `bodywire.Face.Edges` |
| `bodywire.Tessellation` | struct | A received body's mesh with the face of every triangle and the mesh vertices along every edge. | `bodywire.Body.TessellateTopology` |
| `decad.SubDCage` | struct | A polygon cage: vertices and the faces that index them, wound counter-clockwise seen from outside. | `decad.SubDMesh` |
| `decad.LatticeKind` | enum | Which lattice an infill uses: `GyroidInfill`, `SchwarzPInfill`, `DiamondInfill`, `NeoviusInfill`, `IWPInfill`, `FischerKochSInfill`, `LidinoidInfill` or `SplitPInfill`. | `decad.Infill` |
| `decad.SheetMetalReport` | struct | The flat pattern of a strip: each bend's allowance and the blank's length. | `SheetMetalCommand.Do` |
| `decad.LatticeSpec` | struct | A lattice: the box, the cell length, the wall level and the samples to a cell. | `decad.GyroidLattice`, `decad.SchwarzPLattice`, `decad.DiamondLattice`, `decad.NeoviusLattice`, `decad.IWPLattice`, `decad.FischerKochSLattice`, `decad.LidinoidLattice`, `decad.SplitPLattice` |
| `decad.MeshReduceReport` | struct | The counts and the greatest vertex move `decad.ReduceMesh` reports: vertices merged, triangles dropped. | `decad.ReduceMesh` |
| `decad.MeshRepairOption` | option set | A repair step of `decad.RepairMesh`: `decad.WithMeshWeld`, `decad.WithMeshOrient`, `decad.WithMeshFillHoles` or `decad.WithMeshSplitFlat`. | The caller |
| `decad.MeshRepairReport` | struct | The counts `decad.RepairMesh` changed: vertices welded, triangles dropped and flipped, loops filled or skipped, triangles added, flat-triangle groups split or skipped. | `decad.RepairMesh` |
| `decad.MeshReport` | struct | The counts a mesh body reads from its triangles: edges by use, shells, zero-area triangles, closed and inverted. | `MeshBody.Report` |
| `decad.PathStations` | sealed interface | Where `decad.PathPattern` puts its instances: a `decad.PathCount` or a `decad.PathSpacing`. | The caller |
| `decad.PathCount` | struct | A count of instances at equal arc length. | The caller |
| `decad.PathSpacing` | struct | A length between instances along the path. | The caller |
| `decad.CopyPlacement` | sealed interface | How `CopyCommand.Place` places a copy: a `decad.CopyTransform`, `decad.CopyRotation` or `decad.CopyLiftTranslation`. | The caller |
| `decad.CopyTransform` | struct | A rigid transform that places a copy. | The caller |
| `decad.CopyRotation` | struct | A center, an axis and an angle that place a copy by an exact rotation. | The caller |
| `decad.CopyLiftTranslation` | struct | A lift transform and two lift-local points: the copy moves by the exact world vector between them. | The caller |
| `decad.ArrangeBed` | struct | The flat area `decad.Arrange` fills: a corner, a width, a depth, a gap and an optional height to stack in layers. | The caller |
| `decad.ThreadSize` | struct | A thread's major diameter and pitch, as `decad.LookupThread` reads them from a designation like `M10` or `1/4-20`. | `decad.LookupThread` |
| `decad.ThreadForm` | struct | A thread groove: the zero value is the ISO profile, `decad.TrapezoidThreadForm` makes a symmetric trapezoid from the included flank angle, depth and root flat, and `decad.ButtressThreadForm` an asymmetric one from two flank leans, depth and root flat. | `decad.TrapezoidThreadForm`, `decad.ButtressThreadForm` |
| `decad.BossRibs` | struct | The gusset ribs that brace a boss's root: their count, thickness, length and height, and `BossRibs.Angle` for the first rib's angle. | `decad.NewBossRibs` |
| `decad.BossBore` | struct | A boss's blind pilot hole: diameter and depth from the boss's top, with `BossBore.Head`, `BossBore.Thread` and `BossBore.Draft` for the optional parts. | `decad.NewBossBore` |
| `decad.SectionOutline` | struct | The closed outlines where a body's verified mesh meets a plane, and how far they lie from the true surface. | `Body.SectionOutline`, `MeshBody.Section` |
| `decad.MeshClearance` | struct | The least distance between the regions two closed mesh bodies enclose, with a witness point on each, exact up to rounding. | `MeshBody.Clearance` |
| `decad.MeshSurfaceDistance` | struct | Boundary and triangle-set distance readings with witnesses and rounding bound. | `MeshSurface.Distance`, `MeshSurface.DistanceToPoint`, `MeshSurface.LeastDistanceToPoints` |
| `decad.MeshSection` | struct | The cut of a closed mesh body by a plane: its outline and the enclosed area and perimeter, exact for the mesh up to their bounds. | `MeshBody.Section` |
| `decad.SectionRegion` | struct | One material region of a section outline: an outer loop and the holes directly inside it. | `SectionOutline.Regions` |
| `decad.SectionClearance` | struct | The least distance between the material two section outlines enclose in their plane, the closest pair of points and whether the regions overlap. | `SectionOutline.Clearance` |
| `decad.HoleThread` | struct | The thread of a tapped hole or pilot: its pitch, with `HoleThread.LeftHand` and `HoleThread.Length` for the optional parts. | `decad.NewHoleThread` |
| `decad.HoleShape` | sealed interface | The cross-section of a hole that is not round. | The caller |
| `decad.RectangularHole` | struct | A hole with a rectangular bore: width, height and a turn about the hole axis. | The caller |
| `decad.OutlineHole` | struct | A hole with an arbitrary simple polygonal bore: corners about the hole axis in the face frame and a turn about it. | The caller |
| `decad.PolygonHole` | struct | A hole with a regular polygonal bore: sides, width across flats and a turn about the hole axis. | The caller |
| `decad.SlotHole` | struct | A hole with a stadium bore: length, width and a turn about the hole axis. | The caller |
| `decad.HoleDepth` | sealed interface | How deep a hole runs. | The caller |
| `decad.ThroughHole` | struct | A hole that runs out of the far side. | The caller |
| `decad.BlindHole` | struct | A hole that stops at a depth below the face. | The caller |
| `decad.HoleHead` | sealed interface | The widening at a hole's mouth. | The caller |
| `decad.Counterbore` | struct | A flat-bottomed cylindrical recess. | The caller |
| `decad.TextSpec` | struct | A line of lettering: the text, the font size, where its baseline starts, an optional tolerance, an optional font and an optional arc to set it along. | The caller |
| `decad.TextArc` | struct | A circle to set lettering along: centre, radius, start angle and the way round. | `decad.TextSpec` |
| `decad.EmbossMode` | enum | `decad.EmbossRaised` or `decad.EmbossEngraved`. | The caller |
| `decad.Countersink` | struct | A conical recess with an included angle. | The caller |

### Selection, patterns and placement

| Type | Kind | Holds | Obtained from |
|---|---|---|---|
| `decad.EdgeSelector` | interface | An unresolved edge query accepted by fillet and chamfer. | `decad.Edges` |
| `decad.EdgeQuery` | struct | Branches of edge predicates plus a count assertion. | `decad.Edges` |
| `decad.EdgePredicate` | struct | One clause of an edge query. | `decad.Convex`, `decad.Free` and others |
| `decad.FaceSelector` | interface | An unresolved face query. | `decad.Faces` |
| `decad.FaceQuery` | struct | Branches of face predicates plus a count assertion. | `decad.Faces` |
| `decad.FacePredicate` | struct | One clause of a face query. | `decad.Planar`, `decad.Walls` and others |
| `decad.SelectionError` | struct | A failed query, with the count after each clause. | A failing feature |
| `decad.PredicateResidual` | struct | The running count after one query clause. | `SelectionError.Residuals` |
| `decad.SelectorKind` | enum | Whether a selector picks edges or faces. | `SelectionError.Kind` |
| `decad.PatternSpec` | sealed interface | A pattern layout. | The caller |
| `decad.LinearPattern` | struct | A direction, a step and a count. | The caller |
| `decad.CircularPattern` | struct | A center, an axis and a count. | The caller |
| `decad.MirrorPlane` | sealed interface | A plane to mirror across. | The caller |
| `decad.MirrorFrame` | struct | A plane given by a frame. | The caller |
| `decad.MirrorFace` | struct | A planar face of a body, selected by query. | The caller |
| `decad.NeutralPlane` | interface | The plane a draft tilts faces about. | The caller |
| `decad.NeutralFace` | struct | A cap face of the body being drafted. | The caller |
| `decad.NeutralFrame` | struct | A plane given by a frame. | The caller |
| `decad.TrimSide` | enum | `decad.KeepOutside` or `decad.KeepInside`. | The caller |
| `decad.ShellSense` | enum | `decad.Inward` or `decad.Outward`. | The caller |
| `decad.OffsetSide` | enum | The side of a sheet an offset takes. | The caller |
| `decad.ThickenSide` | enum | The side of a sheet that receives material. | The caller |

### Verification

| Type | Kind | Holds | Obtained from |
|---|---|---|---|
| `decad.Report` | struct | Request, body reports, interferences, clearances, diagnostics, skipped pairs and status. | `Document.Verify` |
| `decad.VerifyRequest` | struct | The effective settings of one verification call. | `Report.Request` |
| `decad.BodyReport` | struct | One body's status, validity, topology counts and survey results. | `Report.ForBody` |
| `decad.Recheck` | struct | One body with two shapes for which the report read an answer from the cut: the cut, the row of the body's own shape, and the reasons. | `Report.Rechecked` |
| `decad.Status` | enum | `decad.Sound`, `decad.Suspect`, `decad.Violating`, `decad.Interfering`, `decad.Unsound` or `decad.Unverified`. | `Report.Status` |
| `decad.Diagnostic` | struct | A structured reason for a verdict. | `Report.Diagnostics` |
| `decad.DiagnosticCode` | enum | A diagnostic's stable reason code. | `Diagnostic.Code` |
| `decad.DiagnosticPair` | struct | Two bodies named in a pair finding. | `Diagnostic.Pair` |
| `decad.ReadingKind` | enum | The bounded quantity a diagnostic carries. | `Diagnostic.Reading` |
| `decad.SurveyKind` | enum | The optional survey a diagnostic concerns. | `Diagnostic.Survey` |
| `decad.ValidityResult` | struct | A body's held-boundary verdict. | `BodyReport.Validity` |
| `decad.ValidityOutcome` | enum | The validity verdict. | `ValidityResult.Outcome` |
| `decad.ScalarReading` | struct | A measurement with its tolerance verdict. | `BodyReport.Area` |
| `decad.VectorReading` | struct | A vector measurement with its tolerance verdict. | `BodyReport` readings |
| `decad.BoundsReading` | struct | A box measurement with its tolerance verdict. | `BodyReport.Bounds` |
| `decad.RegionReadings` | struct | A solid's volume and centroid. | `BodyReport.Region` |
| `decad.ToleranceResult` | struct | One reading's tolerance verdict. | `ScalarReading.Tolerance` |
| `decad.ToleranceState` | enum | A reading's verdict against the relative tolerance. | `ToleranceResult` |
| `decad.WallRequest` | struct | The effective wall-thickness settings. | `VerifyRequest.Wall` |
| `decad.WallResult` | struct | One body's wall survey. | `BodyReport.Wall` |
| `decad.UndercutRequest` | struct | The effective pull direction. | `VerifyRequest.Undercut` |
| `decad.UndercutResult` | struct | One body's undercut survey. | `BodyReport.Undercut` |
| `decad.ConcaveRadiusResult` | struct | One body's concave-radius survey. | `BodyReport.ConcaveRadius` |
| `decad.Coverage` | enum | An undercut survey's face-membership result. | `UndercutResult` |
| `decad.Assessment` | enum | A verdict against a stated survey requirement. | Survey results |
| `decad.ScalarOutcome` | enum | A whole-body scalar survey's result. | Survey results |
| `decad.Interference` | struct | A proven overlap between two bodies, with its volume. | `Report.Interferences` |
| `decad.Touch` | struct | A pair of bodies that touch within a stated `Width`. | `Report.Touches` |
| `decad.Clearance` | struct | A measured gap between two bodies. | `Report.Clearances` |
| `decad.BooleanError` | struct | The typed failure of a boolean. | `decad.Union`, `decad.Cut`, `decad.Intersect` |
| `decad.BooleanErrorCode` | enum | The fine reason a boolean failed. | `BooleanError.Code` |
| `decad.MeshBoundError` | struct | The refusal of a tessellation tolerance below a faceted body's minimum mesh bound; `Floor()` is the smallest accepted tolerance. | `Body.Tessellate` |
| `export.STEPItem` | struct | One occurrence of a body in a STEP assembly: a name, a body, a rigid placement, an optional chord tolerance and an optional colour. | The caller of `export.STEPItems` |
| `export.STEPItemsFile` | struct | An AP214 assembly `step.Document` and one `export.STEPPart` per distinct body: its name, whether it was written analytic, the tolerance used and whether that was the body's held mesh floor. | `export.NewSTEPItemsFile` |
| `decad.OperationDiagnosticError` | interface | An error that returns structured operation diagnostics. | `errors.As` |
| `decad.OperationError` | struct | An original error plus structured operation reasons. | Modeling calls |
| `decad.OperationDiagnostic` | struct | One operation failure or successful-call warning. | Errors, `Body.OperationDiagnostics` |
| `decad.OperationDiagnosticCode` | enum | A stable failure or warning reason, including shifted Booleans, chain allowances, Stitch merges and positive-reach repairs. | `OperationDiagnostic.Code` |
| `decad.OperationDiagnosticSeverity` | enum | Unknown, warning or failure. | `OperationDiagnostic.Severity` |
| `decad.OperationStage` | enum | The broad stage where a diagnostic occurred. | `OperationDiagnostic.Stage` |
| `decad.OperationSubject` | struct | The public argument location associated with a diagnostic. | `OperationDiagnostic.Subject` |
| `decad.OperationChangeMechanism` | enum | The kind of accepted geometry adjustment. | `OperationChange.Mechanism` |
| `decad.OperationChange` | struct | A bounded geometry adjustment and its allowed reach. | `OperationDiagnostic.Change` |
| `decad.OperationChainDetail` | struct | The three values used by the local chain-depth gate. | `OperationDiagnostic.Chain` |
| `decad.OperationWorkLimit` | struct | An existing resource limit and its observed count. | `OperationDiagnostic.WorkLimit` |

### Motion, linkages and contact

| Type | Kind | Holds | Obtained from |
|---|---|---|---|
| `decad.Motion` | sealed interface | A one-parameter rigid motion. | The caller |
| `decad.Between` | struct | A motion joining two placements along the shorter screw path. | The caller |
| `decad.RigidDriftSegment` | struct | A center that moves linearly while its orientation rotates. | The caller |
| `decad.PairPath` | interface | One body's motion during a two-body sweep. | The caller |
| `decad.MotionRequest` | struct | The effective settings of a motion check. | `MotionReport.Request` |
| `decad.MotionReport` | struct | The path report of `Document.VerifyMotion`. | `Document.VerifyMotion` |
| `decad.MotionInterval` | struct | The certificate between two adjacent poses. | `MotionReport` |
| `decad.IntervalOutcome` | enum | What a motion interval proves. | `MotionInterval` |
| `decad.Collision` | struct | A proven overlap at one pose. | `MotionReport` |
| `decad.PoseResult` | struct | One evaluated pose and its pair findings. | `MotionReport` |
| `decad.Linkage` | struct | A tree of links joined by joints. | `decad.NewLinkage` |
| `decad.Link` | struct | A rigid set of bodies and the joint that attaches it to its parent. | `Linkage.Ground`, `Linkage.Links` |
| `decad.Joint` | interface | How a link moves against its parent. | `Link` |
| `decad.Revolute`, `decad.Prismatic` | struct | A rotation about an axis, or a translation along a direction. | The caller |
| `decad.RevoluteJoint`, `decad.PrismaticJoint` | struct | The joint a link carries, with its value. | `Link.Revolute`, `Link.Prismatic` |
| `decad.JointLimits` | struct | A joint's working range. | The caller |
| `decad.JointConfiguration` | struct | Every link's joint value and world pose. | `Linkage.Configuration` |
| `decad.LinkageLoop` | struct | A loop-closing joint and the links it ties together. | `Linkage.Close` |
| `decad.LoopBar` | struct | The length that a loop holds a link's two pins apart. | `LinkageLoop` |
| `decad.Drive` | slice | A one-parameter motion of a linkage. | The caller |
| `decad.JointSweep` | struct | The waypoints of one link's joint. | The caller |
| `decad.Schedule` | struct | A drive prepared for repeated pose queries. | `Linkage.Schedule` |
| `decad.LinkagePose` | struct | Every link's pose at one parameter value. | `Linkage.PoseAt` |
| `decad.LinkagePoseResult` | struct | One evaluated pose and its pair findings. | `LinkageReport` |
| `decad.LinkageReport` | struct | The drive report of `Document.VerifyLinkage`. | `Document.VerifyLinkage` |
| `decad.LinkCollision` | struct | A proven overlap at one linkage pose. | `LinkageReport` |
| `decad.JointBox` | slice | A box of joint values. | The caller |
| `decad.JointRange` | struct | One link's range of joint values. | The caller |
| `decad.JointBoxRequest` | struct | The effective settings of a joint-box check. | `JointBoxReport` |
| `decad.JointBoxReport` | struct | The cell subdivision and verdict. | `Document.VerifyJointBox` |
| `decad.JointCell` | struct | One closed cell of joint values; a loop's dependent whose enclosure was refused holds the zero `units.Value` at both ends, claiming no range. | `JointBoxReport` |
| `decad.JointCellResult` | struct | One leaf cell and its center's findings. | `JointBoxReport` |
| `decad.JointBoxCollision` | struct | A proven overlap at one evaluated center. | `JointBoxReport` |
| `decad.CellOutcome` | enum | What a cell result proves. | `JointCellResult` |
| `decad.ContactRequest` | struct | The maximum position and normal error a manifold may publish. | The caller |
| `decad.ContactReport` | struct | A read-only pair result at two poses. | `Document.ContactPair` |
| `decad.ContactRelation` | enum | The proven relation of the two occupied sets. | `ContactReport` |
| `decad.ContactReason` | enum | Why a relation or manifold is undecided or absent. | `ContactReport` |
| `decad.ContactManifold` | struct | A reduction of the certified contact patch. | `ContactReport` |
| `decad.ContactPoint` | struct | Two boundary witnesses and their normal. | `ContactManifold` |
| `decad.ContactFeature` | struct | An original topological feature. | `ContactPoint` |
| `decad.SweepRequest` | struct | The time search bound and contact resolution. | The caller |
| `decad.SweepReport` | struct | The first certified event or the earliest unresolved span. | `Document.SweepPair` |
| `decad.SweepEvent` | struct | The path relation at one sampled instant. | `SweepReport` |
| `decad.SweepSample` | struct | A query pose and its transferred pair finding. | `SweepReport` |
| `decad.SweepInstant`, `decad.SweepInterval` | struct | A dyadic fraction of the duration, or an interval of it. | `SweepReport` |
| `decad.SweepOutcome` | enum | The certified relation over the path. | `SweepReport` |
| `decad.SweepCause` | enum | Why a continuous claim was not proved. | `SweepReport` |
| `decad.SweepStartPolicy` | enum | What to prove when the bodies start touching. | `SweepRequest` |
| `decad.SweepContactTrack` | struct | The source geometry and affine motion of a touching prefix. | `SweepReport` |
| `decad.SweepDeparture` | struct | Certified separation after an initial touch. | `SweepReport` |
| `decad.SweptBox` | struct | A box enclosing every point a body occupies along a path. | `Document.SweptBox` |

### Commands

A command is built by a package function, configured by chained methods and run once by `Do(ctx)`. A second `Do`
returns `decad.ErrConsumed`.

| Type | Kind | Holds | Obtained from |
|---|---|---|---|
| `decad.UnionCommand` | struct | The bodies to join and the optional refinement bound set by `UnionCommand.RefineTo`. `Do` returns `*decad.Body`. | `decad.Union` |
| `decad.CutCommand` | struct | The target, the tool and the `CutCommand.MatchingFaces` declaration. `Do` returns `*decad.Body`. | `decad.Cut` |
| `decad.IntersectCommand` | struct | The two operands and the `IntersectCommand.MatchingFaces` declaration. `Do` returns `*decad.Body`. | `decad.Intersect` |
| `decad.RefineCommand` | struct | The source body and the refinement bound. `Do` returns `*decad.Body`. | `decad.Refine` |
| `decad.FilletCommand` | struct | The body, the edge selector, the radius and the `FilletCommand.TangentChain` declaration. `Do` returns `*decad.Body`, including for a complete concave seam between admitted perpendicular prisms. | `decad.Fillet` |
| `decad.ChamferCommand` | struct | The body, the edge selector, the setback, the `ChamferCommand.TangentChain` declaration and the `ChamferCommand.Asymmetric` reference and second distance. `Do` returns `*decad.Body`. | `decad.Chamfer` |
| `decad.FilletChordCommand` | struct | The body, the edge selector and the chord length. `Do` returns `*decad.Body`. | `decad.FilletChord` |
| `decad.ChamferAngleCommand` | struct | The body, the edge selector, the distance, the reference face selector and the angle. `Do` returns `*decad.Body`. | `decad.ChamferAngle` |
| `decad.ShellCommand` | struct | The body, the face selector naming the openings, the thickness, the `ShellCommand.Sense` wall sense and the `ShellCommand.FaceThickness` thickness of each world axis direction. `Do` returns `*decad.Body`. | `decad.Shell` |
| `decad.ShellClosedCommand` | struct | The body, the thickness and the `ShellClosedCommand.Sense` and `ShellClosedCommand.FaceThickness` settings. A closed shell removes no face. `Do` returns `*decad.Body`. | `decad.ShellClosed` |
| `decad.DraftCommand` | struct | The body, the wall selector, the neutral plane and the angle. `Do` returns `*decad.Body`. | `decad.Draft` |
| `decad.OffsetCommand` | struct | The sheet or axis-square solid, the distance and the `OffsetCommand.Side` side. `Do` returns the second body and leaves the first live. | `decad.Offset` |
| `decad.ThickenCommand` | struct | The sheet, the thickness and the `ThickenCommand.Side` side. `Do` returns `*decad.Body`. | `decad.Thicken` |
| `decad.MoveFaceCommand` | struct | The body, the face selector and the signed distance. `Do` returns `*decad.Body`. | `decad.MoveFace` |
| `decad.ConeFromFaceCommand` | struct | The Revolve body, the face selector and the far plane. `Do` returns the cone and leaves the Revolve live. | `decad.ConeFromFace` |
| `decad.ExtrudeCommand` | struct | The document, sketch, section, extent and the `ExtrudeCommand.StartOffset`, `ExtrudeCommand.Taper` and `ExtrudeCommand.SurfaceResult` settings. `Do` returns `*decad.Body`. | `decad.Extrude` |
| `decad.RevolveCommand` | struct | The document, sketch, section, axis, angular extent and the `RevolveCommand.SurfaceResult` setting. `Do` returns `*decad.Body`. | `decad.Revolve` |
| `decad.SweepCommand` | struct | The document, sketch, section, path and the `SweepCommand.Twist`, `SweepCommand.MitredJoins`, `SweepCommand.SectionScale` and `SweepCommand.SurfaceResult` settings. `Do` returns `*decad.Body`. | `decad.Sweep` |
| `decad.CoilCommand` | struct | The document, sketch, profile, axis, pitch, turns and the `CoilCommand.LeftHand` setting. `Do` returns `*decad.Body`. | `decad.Coil` |
| `decad.LoftCommand` | struct | The document, the two sketches and profiles and the `LoftCommand.Alignment`, `LoftCommand.Splits` and `LoftCommand.SurfaceResult` settings. `Do` returns `*decad.Body`. | `decad.Loft` |
| `decad.LoftChainCommand` | struct | The document and the two sketches and open chains. `Do` returns `*decad.Body`, always a sheet. | `decad.LoftChain` |
| `decad.LoftFromPointCommand` | struct | The document, the apex, the sketch and the profile. `Do` returns `*decad.Body`. | `decad.LoftFromPoint` |
| `decad.LoftSectionsCommand` | struct | The document, the sections and the `LoftSectionsCommand.CircularCorrespondence` maps. `Do` returns `*decad.Body`. | `decad.LoftSections` |
| `decad.LoftFacesCommand` | struct | The cap faces and, for a cone-tangent end, the cone and its radial direction. `Do` returns `*decad.Body`. | `decad.LoftFaces`, `decad.LoftFacesToCone` |
| `decad.PatchProfileCommand` | struct | The document, the sketch and the profile. `Do` returns a one-face sheet. | `decad.PatchProfile` |
| `decad.EmbossCommand` | struct | The body, the sketch, the profiles, the face selector, the mode, the height and the `EmbossCommand.RimFillet` and `EmbossCommand.Draft` settings. `Do` returns `*decad.Body`. | `decad.Emboss` |
| `decad.WebPathCommand` | struct | The body, the sketch, the path entities, the thickness, the extent and the `WebPathCommand.Draft` and `WebPathCommand.Overrun` settings. `Do` returns `*decad.Body`. | `decad.WebPath` |
| `decad.CutExtrudeCommand` | struct | The target, the sketch, the profiles, the extent and the `CutExtrudeCommand.StartOffset` and `CutExtrudeCommand.Taper` settings. `Do` returns `*decad.Body`. | `decad.CutExtrude` |
| `decad.CutRevolveCommand` | struct | The target, the sketch, the profiles, the axis and the angular extent. `Do` returns `*decad.Body`. | `decad.CutRevolve` |
| `decad.CutExtrudeBodiesCommand` | struct | The targets, the sketch, the profiles, the extent and the `CutExtrudeBodiesCommand.StartOffset` and `CutExtrudeBodiesCommand.Taper` settings. `Do` returns `[]*decad.Body`. | `decad.CutExtrudeBodies` |
| `decad.CutRevolveBodiesCommand` | struct | The targets, the sketch, the profiles, the axis and the angular extent. `Do` returns `[]*decad.Body`. | `decad.CutRevolveBodies` |
| `decad.TransformCommand` | struct | The body and the rigid transform. `Do` returns the placed body and retires the input. | `decad.Transform` |
| `decad.CopyCommand` | struct | The source body and the `CopyCommand.Place` placement. `Do` returns `*decad.Body` and leaves the source live. | `decad.Copy` |
| `decad.MirroredCommand` | struct | The body and the mirror plane. `Do` returns the mirror image and retires the input. | `decad.Mirrored` |
| `decad.MirroredJoinCommand` | struct | The body and the mirror plane, a face of the body. `Do` returns the body joined to its image. | `decad.MirroredJoin` |
| `decad.MirroredCopyCommand` | struct | The body and the mirror plane. `Do` returns the mirror image and leaves the source live. | `decad.MirroredCopy` |
| `decad.CopyEachCommand` | struct | The bodies and the `CopyEachCommand.Place` placement. `Do` returns one copy per body as `[]*decad.Body` and leaves the sources live. | `decad.CopyEach` |
| `decad.MirroredCopyEachCommand` | struct | The bodies and the mirror plane. `Do` returns one mirror image per body and leaves the sources live. | `decad.MirroredCopyEach` |
| `decad.PatternCopiesEachCommand` | struct | The bodies and the pattern layout. `Do` returns the extra instances of every body, ordered by instance and then by body. | `decad.PatternCopiesEach` |
| `decad.ScaledAtCommand` | struct | The body, the anchor point and the dimensionless factor. `Do` returns `*decad.Body`. | `decad.ScaledAt` |
| `decad.QuarterTurnCommand` | struct | The mesh solid, the world axis, a point on it and the number of quarter turns. `Do` returns `*decad.Body`. | `decad.QuarterTurn` |
| `decad.StretchCommand` | struct | The mesh solid, the anchor point and one factor per world axis. `Do` returns `*decad.Body`. | `decad.Stretch` |
| `decad.PatternCopiesCommand` | struct | The body and the pattern layout. `Do` returns the extra instances as `[]*decad.Body` and leaves the body live. | `decad.PatternCopies` |
| `decad.PatternedCommand` | struct | The body and the pattern layout. `Do` returns one body holding every instance. | `decad.Patterned` |
| `decad.PathPatternCommand` | struct | The body, the path, the stations and the `PathPatternCommand.Follow` or `PathPatternCommand.FollowAbout` turn. `Do` returns the copies as `[]*decad.Body`. | `decad.PathPattern` |
| `decad.ArrangeCommand` | struct | The bodies, the bed and the `ArrangeCommand.Turns` and `ArrangeCommand.Angle` settings. `Do` returns the moved bodies as `[]*decad.Body`. | `decad.Arrange` |
| `decad.HoleCommand` | struct | The body, the face, the point, the diameter, the depth and the `HoleCommand.Head`, `HoleCommand.Thread` and `HoleCommand.Draft` settings. `Do` returns `*decad.Body`. | `decad.Hole` |
| `decad.HoleShapedCommand` | struct | The body, the face, the point, the shape and the depth. `Do` returns `*decad.Body`. | `decad.HoleShaped` |
| `decad.BossCommand` | struct | The body, the face, the point, the diameter, the height and the `BossCommand.Bore`, `BossCommand.Draft`, `BossCommand.RootFillet`, `BossCommand.Ribs` and `BossCommand.Tilt` settings. `Do` returns `*decad.Body`. | `decad.Boss` |
| `decad.BossShapedCommand` | struct | The body, the face, the point, the section shape, the height and the `BossShapedCommand.Bore`, `BossShapedCommand.Draft` and `BossShapedCommand.Ribs` settings. `Do` returns `*decad.Body`. | `decad.BossShaped` |
| `decad.ThreadCommand` | struct | The body, the cylindrical face, the pitch and the `ThreadCommand.LeftHand`, `ThreadCommand.Length`, `ThreadCommand.Form`, `ThreadCommand.LeadIn` and `ThreadCommand.LeadInAngle` settings. `Do` returns `*decad.Body`. | `decad.Thread` |
| `decad.InfillCommand` | struct | The body, the lattice kind, the cell length, the wall level and the `InfillCommand.Resolution` and `InfillCommand.Skin` settings. `Do` returns `*decad.Body`. | `decad.Infill` |
| `decad.SheetMetalCommand` | struct | The document, the thickness, the inner radius, the width, the legs, the bends and the `SheetMetalCommand.KFactor` setting. `Do` returns the body, a `decad.SheetMetalReport` and an error. | `decad.SheetMetal` |
| `decad.PatchEdgesCommand` | struct | The body and the edge selector. `Do` returns the body with one planar face per closed chain of free edges and retires the input. | `decad.PatchEdges` |
| `decad.StitchCommand` | struct | The sheet bodies to weld. `Do` returns `*decad.Body` and retires every operand. | `decad.Stitch` |
| `decad.UnstitchCommand` | struct | The body to take apart. `Do` returns one single-face sheet per face as `[]*decad.Body` and retires the input. | `decad.Unstitch` |
| `decad.TrimCommand` | struct | The sheet, the tool and the `decad.TrimSide` to keep. `Do` returns `*decad.Body` and retires both operands. | `decad.Trim` |
| `decad.ExtendCommand` | struct | The sheet, the edge query and the tool. `Do` returns the lengthened sheet and retires both operands. | `decad.Extend` |
| `decad.SplitCommand` | struct | The target solid and the tool sheet. `Do` returns one solid per target cell, or the two pieces on either side of a flat sheet, as `[]*decad.Body` and retires both operands. | `decad.Split` |
| `decad.SolidFromMeshCommand` | struct | The document and the closed mesh. `Do` returns the solid `*decad.Body`. | `decad.SolidFromMesh` |
| `decad.RemoveCommand` | struct | The body to retire. `Do` returns only an error. | `decad.Remove` |

### Options

Option types configure one feature each. The `With...` constructors in [Building bodies](api.md#building-bodies) and the
other sections return them.

| Type | Configures |
|---|---|
| `decad.TessellateOption` | `Body.Tessellate` |
| `decad.Verification` | How much of the tessellation proof runs, set by `decad.WithVerification`. |
| `decad.VerifyOption`, `decad.WallOption` | `Document.Verify`, `decad.WithMinWallThickness` |
| `decad.MotionOption` | `Document.VerifyMotion`, `Document.VerifyLinkage` |
| `decad.JointBoxOption`, `decad.JointOption` | `Document.VerifyJointBox`, joints |
| `decad.DocumentOption` | `decad.WithGapTolerance`, `decad.ExactOnly`, `decad.WithChainTolerance`, `decad.WithRimSplit`, `decad.WithParams` |
| `decad.RunStepsOption` | `decad.RunSteps`: `decad.WithStepWorkers`, `decad.WithStepIdentities` |

## Document and body

A `decad.Document` owns the live set of bodies and records successful public
calls. `Document.OperationHistory` returns an immutable snapshot whose records
keep the input and output body handles. A `decad.Body` is an immutable boundary
representation. It holds topology, the geometry attached to that topology, and
the error bounds of its readings. A body is never a triangle mesh and never
exposes indices; faces, edges and vertices are pointers you read from the body.

`Body.OperationDiagnostics` returns successful-call warnings. A shifted Boolean,
a raised chain allowance and a tolerant Stitch merge each report the adjustment
and its measured bound. The slice is empty when the operation produced no
warning.

## Topology

Topology is a tree from the body down to its vertices.

```
Body -> Lump -> FaceShell -> Face -> Loop -> CoEdge -> Edge -> Vertex
```

`Body.Lumps` returns the connected solid pieces of a body. `Lump.Shells` returns its `decad.FaceShell` values, and
`FaceShell.Faces` returns the faces of one shell. `FaceShell.IsOpen` is true when the shell has a free edge, and
`FaceShell.IsVoid` is true when the shell bounds an internal cavity. The two questions are independent.

`Face.Loops` returns the boundary loops of a face. `Loop.IsOuter` marks the outer loop, and any other loop is a hole.
`Loop.CoEdges` returns the directed uses of edges in walk order. A `decad.CoEdge` is one use of an edge by a loop. Its
`CoEdge.Start` and `CoEdge.End` follow the loop walk, and `CoEdge.IsForward` says whether that walk agrees with the
edge's own `Edge.Start` to `Edge.End` direction. An edge shared by two faces appears as one `decad.Edge` with two
co-edges, so `Edge.Faces` returns the faces on either side. `Edge.IsFree` marks an edge with only one face, which
is how a sheet's rim shows.

A curved side of a `decad.Loft` may be built from straight chords. Each of those wall faces and rim edges is then the
straight piece, and `Face.Area` and `Edge.Length` read it. A cap face's area bound covers the recorded curve, and so do
the body's readings. A cap `Chamfer` of such a loft offsets the straight polygon and charges the curve to the body only.
The curve term widens a cap's area bound: a finite one can exceed a `Verify` tolerance, and where it is no longer finite
`Unstitch` and `Stitch` refuse the derived body. `Verify` judges an unstitched piece's readings where every corner of
the face it was split from is exact and no `Stitch` built it; any other piece reports a charged reading as
`DiagToleranceReferenceUnavailable`.

`Edge.Wedge` returns a `decad.EdgeWedge`: `decad.WedgeReflex` where the material angle across the edge is over a half
turn, as at a boss root or an inside corner, and `decad.WedgeSalient` where it is under a half turn, as at a box's
outer edge or a hole's rim. It answers only where the two faces' outward normals decide the sign beyond their proven
bounds, on a line between two planes, a line between a plane and a parallel cylinder, or a circle or arc on a plane
meeting a coaxial cylinder, cone, sphere or torus. Every other edge, such as a tangent junction or an edge of a
`decad.Faceted` face, is `decad.WedgeUndecided`. `Edge.IsConvex` is never true on a reflex edge. Elsewhere it follows
the profile walk, so it calls a hole's rim concave, and an edge at a tangent junction is not convex, though `decad.Concave` does not pick it. The rim of a spline wall that bends both ways is
neither: `Edge.IsConvex` is false and `Edge.ConvexityUndecided` is true.

`Body.Faces`, `Body.Edges` and `Body.Vertices` return the same elements as flat lists. `Face.Origins` returns the
`decad.FeatureRef` values that name the feature role that made a face, such as `capStart` or a side wall. A face of
an exact `Union`, `Cut` or `Intersect` result also lists the roles of the operand face it lies inside, such as
`decad.CapEnd(boss)` on the top of a boss joined to a plate. A flat face that several operands' faces merged into, such
as the floor of two flush boxes, lists the roles of each one that provably shares area with it. A face of a faceted (mesh) result lists the roles of the operand face
it was cut from; where two operands' faces are adjacent and exactly coplanar, the one merged face lists the roles of
both. Moving such a result with `Transform` keeps these roles and adds the ones the body had itself, so
`decad.CapEnd(u)` still finds the top of `u` after a move. `Copy` keeps only the inherited roles of an exact result.
Selectors such as `decad.FaceCreatedBy` match on any of these roles.

## Surfaces and curves

`Face.Surface` returns a `decad.Surface` and `Edge.Curve` returns a `decad.Curve`. Both are sealed sets, so a type
switch needs a default case.

| Surface | Fields |
|---|---|
| `decad.Plane` | `Frame`, an `r3.Frame` whose U and V axes span the plane. |
| `decad.Cylinder` | `Origin` on the axis, unit `Axis` and `Radius`. |
| `decad.Cone` | `Origin`, `Axis` toward growing radius, `Radius` at the origin and `HalfAngle`. |
| `decad.Sphere` | `Center` and `Radius`. |
| `decad.Torus` | `Center`, `Axis`, `Major` radius and `Minor` tube radius. |
| `decad.NURBSSurface` | A free-form face. Its control net is private. |
| `decad.Faceted` | A polygonal face. `Bound` limits how far its polygons sit from the surface they stand for. |

`Surface.Kind` returns the matching `decad.SurfaceKind`, such as `decad.KindPlane` or `decad.KindFaceted`.
Edge curves are `decad.Line3`, `decad.Circle3`, `decad.Arc3`, `decad.Ellipse3`, `decad.NURBSCurve` and
`decad.FacetedCurve`.
On a mesh Boolean result, the edge where two retained spheres cross is a `decad.Circle3`, or a `decad.Arc3` when open,
so `decad.Circular` selects it. A selection of `decad.EndpointAt(p)` with `decad.Circular()` can therefore match such an
arc that ends at `p`.

## Measurement values

A `decad.Measurement` is a `units.Value`, a `decad.Exactness` and an absolute error bound. `decad.VecMeasurement` does
the same for a point or direction, and `decad.Box` does it for an axis-aligned bound. A `decad.Approximate` reading is
correct to within its bound.

`decad.MassProperties` holds a mass, a centre and an inertia, each with its bound. `decad.QuantityVec` holds three
components of one physical kind. `decad.Point2` is a plane-local coordinate in millimetres, and `r3.Vec` is a world
coordinate in millimetres.

## Meshes

`Body.Tessellate` returns a `*decad.Mesh`, which is an output. `Mesh.Vertices` and `Mesh.Triangles` hold the triangles
as positions and index triples. `Mesh.Bound` limits how far the mesh can sit from the body's boundary. For a body
`decad.Refine` returned, a tolerance below the held crossing bound restates the same triangles under the refined
surface bound instead, so `Mesh.Bound` reads the smaller figure there. `decad.Refine` of a bevel gear join is the exception:
it returns a rebuilt mesh with finer cone caps and a smaller `Mesh.Bound` at every tolerance.
`Mesh.BoundaryVerified` and `Mesh.VolumeVerified` say which proofs the mesh carries. `Mesh.BoundaryVerified` is false
on a `VerifyNone` mesh of a body whose contact check only the `Verify` family runs, and of every body built from it. Both
readings are false on every mesh of such a body until `Verify` has run the check.
`Mesh.SourceFaces` lists the
faces the triangles come from.

A mesh Boolean can leave a corner whose position it cannot bound, where an edge of one body runs almost along a face of
the other. `Document.Verify` then reports the body's validity undecided. `Body.Tessellate` still returns the body's mesh
at any tolerance, so it exports, but `Mesh.Bound`, `Body.Bounds`, `Vertex.Position` and the edge and face readings state
a bound larger than the whole body. `Body.Volume` keeps its own bound after a Boolean.

An edge can also run along a face of the other body from end to end, as at a flush cap or on a cone both bodies share. The
corner at its end has no proven place, so `Vertex.Position` states how far the edges found there reach, or a bound larger
than the whole body where none is found and after a placement, a scale or another Boolean. The surfaces still lie close
together, and `Mesh.Bound`, `Body.Bounds` and the area readings state how close. The first of these readings, or the
first `Verify`, computes that and keeps it. Only `Verify` can be cancelled, so call it first on a large body.

## Reports

`Document.Verify` returns a `*decad.Report`. The report holds the effective `Request`, one `decad.BodyReport` per body,
the `Interferences`, `Clearances` and `Touches` between bodies, the `Diagnostics` that explain any verdict, the
`SkippedPairs` the caller left out with `decad.WithSkippedPair`, and an overall `decad.Status`. A `decad.BodyReport` holds that body's `Status`, `Validity`, `Topology` (lump and void counts), area,
bounds and the optional wall, undercut and concave-radius results. A `decad.Diagnostic` names a
`decad.DiagnosticCode`, the body or pair it concerns, the observed and required values, and a message.

## Paths and profiles

A `*decad.Path` is an immutable curve built by `decad.NewPath` from a start point and `decad.PathSegment` values.
`Path.WithTangentExtensions` adds straight legs to a one-helix path. Derived endpoints exposed by `Path.Start`
or `Path.End` are rounded readings of the path's own geometry.
Section-fed features read a closed `*sketch.Profile` or an open `*sketch.Chain` from the `sketch` module.
`decad.MeasureProfile` returns a `decad.MeasuredProfile` for 2D area,
centroid and second moments without building a body.

## Linkages

A `*decad.Linkage` is a tree of `*decad.Link` values rooted at `Linkage.Ground`. Joints join a link to its parent, and
`Linkage.Close` adds a loop-closing joint. A `decad.Drive` lists the `decad.JointSweep` values that move the joints.

## Parts

A `*parts.Set` holds `parts.Part` values (a name, a `parts.Kind`, an optional `*decad.Body`, a material and a
quantity) and `parts.Joint` values. A part's group is the path of its body's `*decad.Container`. A `parts.Joint` joins
part A, the inserted or moving member, to part B, the receiver, with a `parts.JointKind`, a `parts.Motion`, an optional
declared `parts.Axis`, and a declared clearance, minimum gap or direction where its kind uses one.

| Type | Kind | Holds | Obtained from |
|---|---|---|---|
| `parts.Set` | struct | Parts and joints of one document. | `parts.NewSet` |
| `parts.Part`, `parts.Material` | struct | One piece of the build and what it is made of. | The caller |
| `parts.Kind` | enum | `parts.Manufactured` or `parts.Purchased`. | The caller |
| `parts.Joint`, `parts.Axis` | struct | A connection between two parts, and a line with a unit direction. | The caller |
| `parts.JointKind`, `parts.Motion` | enum | The form of a connection and what it lets part A do. | The caller |
| `parts.Exploded`, `parts.ExplodedPart`, `parts.Leader` | struct | The exploded layout: a rigid placement and label anchor per part, and the segment each joint draws. | `Set.Explode` |
| `parts.Spread`, `parts.Guide` | struct | The layer spread of a derived explode (gate, axis, step axis, extents, a view) and the dotted line from where one part assembles on its joint partner to its exploded place, with the part's size and whether it lies on its partner's line. | `Exploded.Spread`, `Exploded.Guides` |
| `parts.PullSource` | enum | Where a part's pull direction came from: faces, a declared axis, a contact normal or box centres. | `ExplodedPart.Pull` |
| `parts.Stage`, `parts.Clearing`, `parts.PathState`, `parts.Occlusion` | struct, enum | One step of a staged explosion and what it must clear; what a part's path met; a pair where one part may hide another along a view. | The caller, `ExplodedPart.Path`, `Exploded.Hidden` |
| `parts.Graph`, `parts.Node`, `parts.Edge` | struct | The connection diagram: parts as nodes, joints as typed edges. | `Set.Graph` |
| `parts.Views`, `parts.PartView`, `parts.Port` | struct | Each part posed for drawing alone: a placement, bounds, label anchor and the points where its joints attach, and the parts whose checks have not run. | `Set.Views` |
| `parts.BOM`, `parts.BOMRow` | struct | The bill of materials: a row per spec with its parts, quantity, material, volume and mass, and the parts whose checks have not run. | `Set.BOM` |
| `parts.Summary` | struct | The set, and optionally a joint report and an exploded layout, to write as one Markdown page. | The caller |
| `parts.JointStatus`, `parts.Cause`, `parts.AxisSource` | enum | Whether a joint check confirmed a joint, why not, and where its axis came from. | `JointResult` |
| `parts.JointReport`, `parts.JointResult`, `parts.CheckRequest`, `parts.PartMesh` | struct | What `Set.Check` found: a result per joint, the settings used and how each part's faces were meshed. | `Set.Check` |
| `parts.InferredJoint` | struct | A joint the geometry suggests: a pin joint with its axis, measured clearance and the faces it was read from. | `Set.Infer`, `JointReport.Inferred` |
| `parts.PairFinding` | struct | A pair of parts whose boxes meet and that no joint names, with where they meet. | `JointReport.Unexplained` |
| `parts.ExplodeOption`, `parts.ViewOption`, `parts.CheckOption` | option set | Settings on `Set.Explode` and the other queries. | `parts.WithExplodeGround` and the other `With` functions |
