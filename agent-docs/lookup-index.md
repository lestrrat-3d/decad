# Layout lookup index

Run `go -C _lookup run .` from the repository root to regenerate.
Run `go -C _lookup run . -check` to check freshness.
Read the named layout file for the matching code and design pointers.
Internal package descriptions are in the linked layout files.
This router lists selected symbols, not every declaration, constant, variable or test.

Public API tests use `apitest/`; private tests come from the pinned `decad-test` overlay.
Shard manifests are `.github/test-shards.txt` and `.github/test-shards-apitest.txt`; `_shardgen/` assigns tests.
Read `agent-docs/testing.md` for the private-test and shard rules.

## Public packages

| Package | Purpose |
|---|---|
| `./` | Package decad is a headless CAD engine for Go: the 3D modeling layer above the [sketch] 2D constraint engine and the [r3] coordinate-math layer, with every scalar quantity a typed [units] value. |
| `bodywire/` | Read-only binary body writer and receiver, `ReadSTEP`, and the received face, edge and tessellation handles |
| `decadtest/` | Package decadtest is the kit a decad test author calls instead of reading decad's struct definitions directly. |
| `dynamics/` | Rigid-body worlds and their scheduled step |
| `export/` | STL, OBJ, 3MF, glTF, PNG, DXF and AP214 writers, and mesh writers for a `MeshBody` |
| `linkage/` | Package linkage holds the linkage model of agent-docs/linkage-check-design.md — Linkage, Link, the sealed Joint set, Drive, LinkageLoop and Schedule — and the engines that pose a linkage and verify a drive or a box of joint values over the motion engine. |
| `parts/` | Parts and joints of one document: exploded view with guide lines and, for a thin derived explode, the layer spread (`explode_spread.go`), connection diagram and part views |
| `report/` | Package report holds the result vocabulary the decad contact, sweep, motion and linkage queries publish. |

## agent-docs/layout/booleans.md

Boolean files and modify operations. The rules for rows live in `agent-docs/layout.md`.

Asymmetric, Body, CapRecord, Chamfer, ChamferAngle, ChamferAngleCommand, ChamferCommand, Cut, Digest, Do
Document, Edge, ExtendCommand, FaceThickness, Fillet, FilletChord, FilletChordCommand, FilletCommand
Intersect, IntersectionVolume, MoveFace, MoveFaceCommand, PairDigest, QuarterTurn, Refine, RefineTo
RefinedSurfaceBounds, ScaledAt, Sense, Shell, ShellClosed, ShellClosedCommand, ShellCommand, ShellSense
SplitCommand, TangentChain, TrimCommand, Union, Upstream, boolupstream/, capplane/, facemerge/, flushface/
occupancyleaf/, unionmany/

## agent-docs/layout/design-docs-gaps.md

Design documents of the features that close rows of `agent-docs/missing-features.md`.

Arrange, Body, Boss, Chamfer, CutExtrude, CutRevolve, DXF, GCodePerimeters, GLTF, GyroidLattice, IGES
MeshBody, MoveFace, Offset, PNG, PNGBodies, Path, PathPattern, ReadIGES, ReadOBJ, ReadSTEP, ReadSTEPAssembly
ReadSTL, Refine, Regions, Section, SectionOutline, SheetMetal, Shell, SolidFromMesh, SubDMesh, TextProfiles
Thread, ThreeMF, ThreeMFItems, Verify

## agent-docs/layout/design-docs.md

Design documents, user guides, seam and records, mass properties and free-form curves.

A, AddBody, Body, BooleanError, Chamfer, Clearance, Coil, Container, CurveSegment, Cut, Digest, Do, Document
EdgeQuery, Emboss, ErrCrossContainer, ErrUnrecordableProfile, Extend, FaceQuery, Fillet, Hole, Intersect, Loft
LoftFromPoint, MassProperties, MeasureProfile, MotionReport, P, PairDigest, Path, Point2, Regions, RunSteps
SecondMoments, Section, SectionOutline, Shell, Split, Sweep, TExact, Timeline, Trim, Union, Verify
VerifyJointBox, VerifyLinkage, VerifyMotion, WebPath, WithTolerance

## agent-docs/layout/features.md

Feature files and the cap-loop chamfer.

Alignment, Angle, Arrange, ArrangeBed, ArrangeCommand, Axis, Bindings, Body, Boss, BossBore, BossRibs
BossShaped, Build, ChildNamed, CircularCorrespondence, Coil, CoilCommand, ConeFromFace, ConeFromFaceCommand
Container, Copy, CopyPlacement, Cut, CutExtrude, CutRevolve, Do, Document, Draft, DraftCommand, Emboss
EmbossCommand, EmbossMode, ErrCrossContainer, ExactOnly, Expr, Extrude, ExtrudeCommand, Fillet, Follow
FollowAbout, FromChains, FromProfiles, Hole, HoleShape, HoleShaped, HoleThread, KFactor, LeftHand, Loft
LoftChain, LoftFaces, LoftFacesCommand, LoftFacesToCone, LoftFromPoint, LoftSections, LoftSectionsCommand
LookupThread, MirrorPlane, Mirrored, MirroredCopy, MirroredJoin, NeutralPlane, NewUniqueChild, Offset
OffsetCommand, Overrun, Param, ParamInt, Params, PatchEdgesCommand, PatchProfile, PatchProfileCommand
PathCount, PathPattern, PathSpacing, PatternCopies, Patterned, Payload, RemoveCommand, ReplayNodeSize, Revolve
RevolveCommand, RimFillet, RunSteps, SheetMetal, SheetMetalCommand, SheetMetalReport, Side, Splits, Step
StitchCommand, SurfaceResult, Sweep, SweepCommand, Taper, TextProfiles, TextSpec, Thicken, ThickenCommand
Thread, ThreadCommand, ThreadForm, ThreadSize, ToFace, ToFaceAngular, Transform, Turns, UnstitchCommand
VerifyContainers, Vertex, Walls, WebPath, WebPathCommand, WithChainTolerance, WithGapTolerance, WithParams
WithRimSplit, WithStepIdentities, WithStepWorkers

## agent-docs/layout/internal-blend.md

Internal packages of the edge blends that rewrite a mesh Boolean result, and the interval arithmetic of their proofs.

intervaljet/, obliqueboss/, retainedblend/, saddlecanal/, spherepipe/

## agent-docs/layout/internal-checks.md

Internal packages for records, bounds, surveys, sweeps and clearance.

Bindings, Build, BuildTwoSided, Document, Edge, Emboss, Extend, Extrude, FromPrism, Hole, KeptWalls
MeshBoundError, NeutralCap, Placed, Prism, Receiver, RecordProfile, Reflex, Salient, Split, Trim, View
WebPath, Wedge, booleandispatch/, booleaneval/, booloperand/, boolshift/, capband/, capcontour/, chainrecord/
circularbounds/, compositemesh/, compositesweep/, decaderr/, denotation/, diameter/, draftrecord/, edgetable/
edgewedge/, embossplan/, exactrotation/, facetedtopology/, featureoption/, filletband/, freeform/
gatediameter/, holeplan/, linkagebound/, linkagebound/loopchain/, loftface/, loopscene/, massmoment/
meshbool/, mirrorjoin/, modifyoption/, motionbound/, motionoption/, motionrun/, occupancy/, offset2d/
orderedwork/, parambind/, patternassembly/, patternrecord/, planarband/, pointquery/, polynomial/, proofbound/
prooflineage/, radiusmemo/, ribplan/, ringmemo/, sectioncert/, sectionclip/, sectionhistory/, spherepath/
statedigest/, stitchflux/, stitchrecord/, surfacenormal/, surfacetrim/, tangentchain/, thickenaxis/
thickenbuild/, tolerance/, twistsweep/, verifyoption/

## agent-docs/layout/internal-clearance.md

clearance/, clearance/curvecells/, clearance/facepair/, clearance/ruling/, clearance/spine/, clearance/tier/

## agent-docs/layout/internal-contact.md

Internal packages for contact classification and manifold publication.

contactruling/, contactruling/placed/

## agent-docs/layout/internal-core.md

Internal packages for arithmetic, records, geometry and mesh construction.

Alloc, ChainsFromEdges, Curve, Edge, Env, ExactnessOf, Face, FeatureRef, FiniteValues, Group, Payload, Point2
RoleBody, RoleCapEnd, RoleCapStart, SimpleProver, SourcePatch, Surface, SweepContactTrackOf, SweepReport
ToFace, ToFaceAngular, alledgechamfermesh/, boundaryaudit/, boundarywalk/, brepbandmesh/, brepfilletmesh/
brepgeom/` / `internal/stackedbrep/, breploop/, breprecord/, brepwallmesh/, capblend/, capedge/, classbgeom/
contactbox/, contactfaceted/, contactpair/, contactround/, crossbore/, cuptess/, extent/, facetedrecord/
facetgroup/, facetproof/, gatewitness/, massdispatch/, measurement/, modifyselect/, momentinput/, momentline/
momentregion/, motionconclude/, motionengine/, pair/, pair/box/, pair/planar/, pair/sphere/, partialband/
partialchamfer/, patchchain/, patchmesh/, payloadclass/, placedruling/, planarfeaturemap/, planarpose/
planarsnapshot/, proof/, provenance/, seal/, sectionaudit/, sectionrecord/, selectorquery/, sketchrecord/
splinebezier/, stationbound/, stitchtess/, surfacegeom/, surfaceplace/, sweepproof/, sweeprun/, tessaudit/
tessellation/, throughshell/, topo/, topobuild/, triangulation/, verifiedmesh/, verifypublish/, verifyrun/

## agent-docs/layout/internal-features.md

Internal packages of Loft, prism and Shell, body placement and the trim graph. The rules for rows live in `agent-docs/layout.md`.

ApplyOpposedBlindCut, Bound, Build, FromChains, FromProfiles, FromProfilesReusing, Mesh, PairingReuse, Placed
Plan, PlanCapShell, RefuseClosed, anasurf/, arrangeplan/, axialsection/, brepmodify/, cupwall/, displacedface/
explodeblock/, explodeorder/, explodeplan/, facemesh/, glyphs/, igesbrep/, igesread/, jointcheck/, jointinfer/
loftcontact/, loftcylinder/, loftdirect/, loftfillet/, loftmesh/, loftmirror/, loftrecord/, loftsplit/
pathsample/, pointcone/, pointloft/, polytri/, prismboolean/, prismcells/, prismextent/, prismpattern/
prismplacement/, prismrecord/, prismshell/, prismtess/, rimextension/, rimoffset/, rimstrip/, shellseparation/
shellsurvey/, smoothloft/, stackedrecord/, stackedshell/, stackedunion/, stepasm/, stepbrep/, stepread/
surfacegroup/, tessdispatch/, trimgraph/, trimrebuild/, trimshell/, trimtest/

## agent-docs/layout/internal-revolve-sweep.md

Internal packages for Revolve, Sweep, and coil geometry and records, and for pair-sweep paths.

AxisVec, BuildArc, BuildClosedCyclic, BuildComposite, Collect, Path, Placed, ReplayChainWork, coil/
coilshell/, coneaxis/, loftfacestrim/, planarsweep/, revolveangle/, revolveaxis/, revolvebore/
revolveboretess/, revolveloftfaces/, revolvemass/, revolvemesh/, revolveplan/, revolveproof/, revolvesampling/
revolveshell/, revolvetess/, sweeparc/, sweepbuild/, sweepdeparture/, sweepinput/, sweepmemo/, sweepmitre/
sweeppath/, sweeprecord/, sweepreplay/, sweeptransport/, threadplan/

## agent-docs/layout/internal-stitch.md

Internal packages for Stitch and Unstitch assembly, bounds and mass.

stitchbounds/, stitchweld/

## agent-docs/layout/output-repository.md

Tessellation and export files, then examples, test kits, tooling and CI.

Body, BuildWithProof, Clearance, CollapseMesh, DXF, DXFSection, DiamondLattice, ErrMalformedMesh
ErrMeshTooLarge, FischerKochSLattice, GyroidLattice, HeldMeshIntervals, IWPLattice, Infill, InfillCommand
LatticeKind, LatticeSpec, LidinoidLattice, MassProperties, Mesh, MeshBody, MeshClearance, MeshReduceReport
MeshRepairReport, MeshReport, MeshSection, NeoviusLattice, NewMeshBody, PNG, PublishMeshIntervals, ReadItems
ReadOBJ, ReadSTEP, ReadSTEPAssembly, ReadSTL, ReadThreeMF, ReduceMesh, ReduceMeshWithin, RefineMesh
RemeshMesh, RepairMesh, Resolution, STEPAssembly, STEPOccurrence, STEPProduct, ScaleBodyMesh, ScaleMesh
SchwarzPLattice, Section, Skin, SliceExact, SolidFromMesh, SolidFromMeshCommand, SplitPLattice, Stretch
SubDCage, SubDMesh, Tessellate, Verification, WithVerification, closedstep/, drawing/, facedeparture/
lattice/, meshbody/, meshparse/, meshplane/, meshreduce/, meshrefine/, meshrepair/, meshslice/, orthoshell/
outlineclear/, raster/, stepwire/

## agent-docs/layout/verification.md

Verification, survey and check files, the wall, undercut and concave-radius survey packages, and the operation

Cache, ContactPair, Document, Expandable, Pair, SheetSolid, Slot, State, SweepPair, Verify, VerifyJointBox
VerifyLinkage, VerifyMotion, WithCellBudget, analyticundercut/, boolchain/, capblendsurvey/, chaintol/
clearance/pairkernel/, gaptol/, meshthick/, opcommand/, opdiagnostic/, radiussurvey/, revolveclearance/
revolvesurvey/, rimsplit/, survey2d/, wallsurvey/
