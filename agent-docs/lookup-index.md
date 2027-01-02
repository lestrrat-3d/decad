# Layout lookup index

Run `go -C _lookup run .` from the repository root to regenerate.
Run `go -C _lookup run . -check` to check freshness.
Read the named layout file for the matching code and design pointers.
Internal package descriptions below are shortened; read the linked layout files for details.
This router lists selected symbols, not every declaration, constant, variable or test.

Public API tests use `apitest/`; private tests come from the pinned `decad-test` overlay.
Shard manifests are `.github/test-shards.txt` and `.github/test-shards-apitest.txt`; `_shardgen/` assigns tests.
Read `agent-docs/testing.md` for the private-test and shard rules.

## Public packages

| Package | Purpose |
|---|---|
| `./` | Package decad is a headless CAD engine for Go: the 3D modeling layer above the [sketch] 2D constraint engine and the [r3] coordinate-math layer, with every scalar quantity a typed [units] value. |
| `bodywire/` | Read-only binary body writer and receiver, STEP body and assembly readers, and received face, edge and tessellation handles |
| `decadtest/` | Package decadtest is the kit a decad test author calls instead of reading decad's struct definitions directly. |
| `dynamics/` | Rigid-body worlds and their scheduled step |
| `export/` | STL, OBJ, 3MF, glTF, PNG, DXF and AP214 writers, and mesh writers for a `MeshBody` |
| `linkage/` | Package linkage holds the linkage model of agent-docs/linkage-check-design.md — Linkage, Link, the sealed Joint set, Drive, LinkageLoop and Schedule — and the engines that pose a linkage and verify a drive or a box of joint values over the motion engine. |
| `parts/` | Parts and joints of one document: exploded view with guide lines and, for a thin derived explode, the layer spread (`explode_spread.go`), connection diagram and part views |
| `report/` | Package report holds the result vocabulary the decad contact, sweep, motion and linkage queries publish. |

## agent-docs/layout/booleans.md

Boolean files and modify operations. The rules for rows live in `agent-docs/layout.md`.

Asymmetric, AttachKept, AttachWhole, Body, CapRecord, Chamfer, ChamferAngle, ChamferAngleCommand
ChamferCommand, Cut, Digest, Do, Document, Edge, ExtendCommand, FaceThickness, Fillet, FilletChord
FilletChordCommand, FilletCommand, Intersect, IntersectionVolume, MoveFace, MoveFaceCommand, PairDigest
QuarterTurn, Refine, RefineTo, RefinedSurfaceBounds, ScaledAt, Sense, Shell, ShellClosed, ShellClosedCommand
ShellCommand, ShellSense, SplitCommand, TangentChain, TrimCommand, Union, Upstream

Internal packages:
- `apartrecord/`: The record of solids proven apart
- `boolupstream/`: Attributes an analytic Boolean result's faces to the operand face each lies inside
- `boreshell/`: Closed inward shell of a box with cylinders cut through it
- `capplane/`: Reads a `CapRecord` plane
- `cavityrecord/`: A solid cut strictly inside another
- `facemerge/`: Relabels a mesh Boolean result's source groups so adjacent exactly coplanar same-facing faces of the two operands become one face
- `facetedrecord/`: Faceted payloads
- `facetproof/`: Faceted shell audits
- `flushface/`: Decides whether two coplanar held outlines keep their arrangement under their vertex bounds
- `heldmass/`: Volume and centroid of a Boolean
- `lyingpair/`: Answers a Boolean of two parts that lie apart
- `occupancyleaf/`: Reads a Boolean operand payload
- `unionmany/`: Orders certified many-operand Union routes

## agent-docs/layout/design-docs-gaps.md

Design documents of the features that close rows of `agent-docs/missing-features.md`.

Arrange, Body, Boss, Chamfer, CutExtrude, CutRevolve, DXF, GCodePerimeters, GLTF, GyroidLattice, IGES
MeshBody, MoveFace, Offset, PNG, PNGBodies, Path, PathPattern, ReadIGES, ReadOBJ, ReadSTEP, ReadSTEPAssembly
ReadSTL, Refine, Regions, Section, SectionOutline, SheetMetal, Shell, SolidFromMesh, SubDMesh, TextProfiles
Thread, ThreeMF, ThreeMFItems, Verify

## agent-docs/layout/design-docs.md

Design documents, user guides, seam and records, mass properties and free-form curves.

A, AddBody, Body, BooleanError, Chamfer, Clearance, Coil, Container, CurveSegment, Cut, Digest, Do, Document
EdgeQuery, Emboss, ErrCrossContainer, ErrUnrecordableProfile, Extend, FaceQuery, Fillet, Hole, Intersect
IntersectionVolume, Loft, LoftFromPoint, MassProperties, MeasureProfile, MeshSurface, MotionReport, P
PairDigest, Path, Point2, Regions, RunSteps, SecondMoments, Section, SectionOutline, Shell, Split, Sweep
TExact, Timeline, Trim, Union, Verify, VerifyJointBox, VerifyLinkage, VerifyMotion, WebPath, WithTolerance

## agent-docs/layout/features-profile.md

Feature files of Extrude, Draft, sheet metal, Sweep, coil, Revolve and Loft.

Alignment, Axis, Build, CircularCorrespondence, Coil, CoilCommand, ConeFromFace, ConeFromFaceCommand, Draft
DraftCommand, Extrude, ExtrudeCommand, FromChains, FromProfiles, KFactor, LeftHand, Loft, LoftChain, LoftFaces
LoftFacesCommand, LoftFacesToCone, LoftFromPoint, LoftSections, LoftSectionsCommand, NeutralPlane, Payload
Revolve, RevolveCommand, SheetMetal, SheetMetalCommand, SheetMetalReport, Splits, StartOffset, SurfaceResult
Sweep, SweepCommand, Taper, ToFace, ToFaceAngular, Walls

Internal packages:
- `extent/`: Exact `ToFace` level for a planar Revolve wall or angular cap

## agent-docs/layout/features.md

Feature files and the cap-loop chamfer.

Angle, Arrange, ArrangeBed, ArrangeCommand, Bindings, Body, Boss, BossBore, BossRibs, BossShaped, Build
ChildNamed, Coil, Container, Copy, CopyEach, CopyPlacement, Cut, CutExtrude, CutExtrudeBodies, CutRevolve
CutRevolveBodies, Do, Document, Draft, Emboss, EmbossCommand, EmbossMode, ErrCrossContainer, ExactOnly, Expr
Extrude, Fillet, Follow, FollowAbout, Hole, HoleShape, HoleShaped, HoleThread, LookupThread, MirrorPlane
Mirrored, MirroredCopy, MirroredCopyEach, MirroredJoin, NewUniqueChild, Offset, OffsetCommand, Overrun, Param
ParamInt, Params, PatchEdgesCommand, PatchProfile, PatchProfileCommand, PathCount, PathPattern, PathSpacing
PatternCopies, PatternCopiesEach, Patterned, RemoveCommand, ReplayNodeSize, Revolve, RimFillet, RunSteps, Side
Step, StitchCommand, SurfaceResult, TextProfiles, TextSpec, Thicken, ThickenCommand, Thread, ThreadCommand
ThreadForm, ThreadSize, Transform, Turns, Union, UnstitchCommand, Verify, VerifyContainers, Vertex, WebPath
WebPathCommand, WithChainTolerance, WithGapTolerance, WithParams, WithRimSplit, WithStepIdentities
WithStepWorkers

## agent-docs/layout/internal-blend.md

Internal packages of the edge blends that rewrite a mesh Boolean result, the interval arithmetic of


Internal packages:
- `capband/`: Cap-band loop walks
- `capcontour/`: Cap contour displacement
- `filletband/`: Loop-fillet closed forms
- `intervaljet/`: Outward-rounded float intervals with first-
- `loopmotion/`: Proves that a complete-loop blend keeps its faces when the recorded outline stands within a known distance of the true one
- `obliqueboss/`: Recognizes a complete oblique boss junction
- `retainedblend/`: Admits Table RR edges including sphere chains
- `saddlecanal/`: Rolling-ball geometry and interval cell proofs for a cross-bore saddle
- `spherepipe/`: The pipes of a concave fillet chain on a retained sphere

## agent-docs/layout/internal-checks.md

Internal packages for records, bounds, surveys, sweeps and clearance.


Internal packages:
- `booleandispatch/`: Boolean route order
- `booleaneval/`: The mesh-boolean pipeline
- `booloperand/`: Per-operand mesh boolean readings from the topology node
- `boolshift/`: Labels mesh pieces
- `chainrecord/`: The chain ribbon record
- `circularbounds/`: Circular endpoints
- `decaderr/`: The sentinel error values and the `MeshBoundError` type `errors.go` re-exports
- `denotation/`: Level and curve identity certificates
- `diameter/`: Lower-bound diameter of held witness points
- `draftrecord/`: Draft and two-sided draft records
- `edgetable/`: Flat open-addressing map from a directed edge `[2]int` to an `int`
- `edgewedge/`: The material-wedge reading behind `Edge.Wedge`
- `embossplan/`: Plans `Emboss`
- `exactrotation/`: Exact rigid motion recorded at Copy time
- `facetedtopology/`: Chains audited mesh face boundaries
- `featureoption/`: Profile-fed feature option records
- `freeform/`: Free-form curve and surface proofs
- `gatediameter/`: Selects non-faceted Verify gate diameter
- `holeplan/`: Plans `Hole`
- `linkagebound/`: Link bounds and projections
- `linkagebound/loopchain/`: Sketch loop enclosures
- `loftface/`: LoftFaces exact cap maps
- `loftfill/`: Union of a holed straight-walled Loft
- `loopscene/`: Closed-loop sketch scenes
- `massmoment/`: Rational moments
- `meshbool/`: Pair chord inputs
- `mirrorjoin/`: Exact line admission
- `modifyoption/`: Fillet
- `motionbound/`: Motion variants
- `motionoption/`: Motion options
- `motionrun/`: Static mover/stationary pair validity
- `occupancy/`: Exact outer pieces of convex leaves
- `offset2d/`: Offset carriers
- `orderedwork/`: Runs independent jobs and returns results in input order.
- `parambind/`: The ledger of parameter reads behind `Document.Bindings`
- `patternassembly/`: Pattern frame-keeping instances
- `patternrecord/`: Pattern spec gates
- `planarband/`: Planar contact report from the exact relation
- `pointquery/`: Exact point-to-mesh distance and nearest point
- `polynomial/`: Exact polynomial arithmetic and root brackets
- `proofbound/`: Certified bounds
- `prooflineage/`: Compact source-volume
- `radiusmemo/`: Body rotational sweep-radius keys
- `ribplan/`: Plans `WebPath`'s ribs
- `ringmemo/`: Bounded first-write memo that evicts its oldest key once full
- `sectioncert/`: Bounded section reconstruction
- `sectionclip/`: Exact section records for prism
- `sectionframe/`: Exact plane-local coordinates of rational points on a frame
- `sectionhistory/`: Exact section of a mesh Boolean result as the private-scene 2D operation of its two operands' sections of whole lines
- `spherepath/`: Sphere path gaps
- `statedigest/`: Canonical reflect encoder and SHA-256 of a value graph
- `surfacenormal/`: Exact enclosures and error bounds for analytic face normals
- `surfacetrim/`: Prism-family `Trim`
- `tangentchain/`: Ordered tangent-chain walk and analytic continuation decisions over topology nodes
- `thickenaxis/`: Holds certified section pairs
- `thickenbuild/`: Dispatches Thicken and Offset by sheet payload
- `tolerance/`: Relative tolerance comparisons
- `twistsweep/`: The twisted sweep payloads and their builder over nodes
- `verifyoption/`: Verify options

## agent-docs/layout/internal-clearance.md


Internal packages:
- `clearance/`: Clearance geometry
- `clearance/contactpoint/`: Exact point shared by two carrier faces
- `clearance/curvecells/`: Face-edge and edge-edge cells
- `clearance/facepair/`: Face-pair cells
- `clearance/ruling/`: Exact cylinder ruling certificates
- `clearance/spine/`: Point
- `clearance/tier/`: Vertex cells

## agent-docs/layout/internal-contact.md

Internal packages for contact classification and manifold publication.


Internal packages:
- `contactbox/`: Source-box and oriented-box admission over body nodes
- `contactfaceted/`: Exact faceted support-face proof
- `contactpair/`: The contact-pair classifier and its proof-only strict-separation query
- `contactround/`: Source sphere and cylinder admission over body nodes
- `contactruling/`: Publishes a contact manifold from the clearance kernel's exact ruling certificate
- `contactruling/placed/`: Classifies a placed source cylinder against an exact planar body
- `pair/box/`: Exact box paths and oriented-box translation
- `pair/diskrect/`: A disk against an axis-aligned rectangle in one plane

## agent-docs/layout/internal-core.md

Internal packages for arithmetic, records, geometry and mesh construction.


Internal packages:
- `boundaryaudit/`: Solid and sheet boundary audits
- `boundarywalk/`: Bounded walks
- `brepbandmesh/`: Meshes a brep body
- `brepfilletmesh/`: Places full and selected BRep fillet rings
- `brepgeom/`: BRep geometry
- `breploop/`: Route L/V selected-edge matching
- `breprecord/`: BRep records
- `brepwallmesh/`: Chords BRep swept walls
- `capblend/`: Chamfer payload/build
- `capedge/`: Convex cap-edge cutter admission
- `chamferarea/`: States the closed-form area of a flat-sided prism whose corners a revolved cone ring was cut from
- `classbgeom/`: Class B
- `crossbore/`: Recognizes the perpendicular cylinder Cut
- `cuptess/`: Builds a cup payload's chorded mesh node
- `exactscale/`: Maps a prism or BRep or Revolve record under a uniform scale only where every number stays exact
- `extent/`: Unit bounds
- `facetgroup/`: Faces and edges of a faceted body from per-triangle groups
- `gatewitness/`: Selects payload witness prisms and their displacement for Verify's fallback diameter
- `massdispatch/`: Mass properties and mesh ladder
- `measurement/`: Bounded reading carriers and volumes
- `modifyselect/`: Modify's selected-edge context
- `momentinput/`: Profile records
- `momentline/`: Computes line moments
- `momentregion/`: Accumulates record moments
- `motionconclude/`: The motion conclusion
- `motionengine/`: The motion check engine over nodes
- `pair/`: Shared contact relation
- `pair/planar/`: Planar solid relations
- `pair/sphere/`: Exact sphere-pair relation
- `partialband/`: Selected cap-edge fillet band sample layouts
- `partialchamfer/`: Exact partial-chamfer quad gates
- `patchchain/`: Patch payloads and node builders
- `patchmesh/`: Builds PatchProfile and PatchEdges sheet mesh nodes with face
- `payloadclass/`: Hooks for payload class and held-facet identification
- `placedruling/`: Placed cylinder staging
- `planarfeaturemap/`: The map from a planar patch feature to the face
- `planarpose/`: Planar admission of a body at a query pose
- `planarsnapshot/`: Planar contact snapshots
- `proof/`: Exact dyadic arithmetic
- `provenance/`: Producer identity
- `seal/`: The key that opens the sealed accessors on `report/` sweep records
- `sectionaudit/`: Rewrite audit order
- `sectionrecord/`: Curve records
- `selectorquery/`: Selector matching on node views
- `sketchrecord/`: Sketch snapshot authentication
- `splinebezier/`: Bézier conversion of recorded splines
- `stackedbrep/`: BRep geometry
- `stationbound/`: Bounds circular chord stations and offset cap stations against their exact recorded parameters.
- `surfacegeom/`: Private face and edge geometry carriers
- `surfaceplace/`: Rigid placement of face surfaces
- `sweepproof/`: The exact sweep proofs
- `sweeprun/`: The pair sweeps over nodes
- `tessaudit/`: Names the payload classes whose tessellation runs a facet-contact audit that a lower verification level may decline
- `tessellation/`: Recorded-loop and band chording
- `throughshell/`: Through-cut record recognition
- `topo/`: Node data behind the root topology handles
- `topobuild/`: Topology assembly over nodes
- `triangulation/`: Hole bridging
- `verifiedmesh/`: Names the one tessellation internal builders borrow from the root
- `verifypublish/`: Verify report publication
- `verifyrun/`: Verify over nodes

## agent-docs/layout/internal-features.md

Internal packages of Loft, prism and Shell, body placement and the trim graph. The rules for rows live in `agent-docs/layout.md`.


Internal packages:
- `anasurf/`: Exact plane tags with interval offsets
- `arrangeplan/`: Shelf packing of rectangular footprints onto a bed with a gap
- `axialsection/`: Joins prisms and matching axial lofts
- `brepmodify/`: Fillet
- `cornerfamily/`: The corners of a section whose walls move at their own rates
- `ctxpoll/`: One look at a context for each stride of work
- `cupwall/`: The cup record and view with denoted levels
- `displacedface/`: Identifies displaced walls
- `facemesh/`: Meshes one planar face of a trim graph over `internal/triangulation`
- `glyphs/`: TrueType layout of a line of text
- `igesbrep/`: Planar-faced manifold solid B-rep entities into a welded
- `igesread/`: IGES 5.3 fixed-format records into entities
- `joinedwall/`: Names the operand cylinder of a stacked BRep wall
- `loftcontact/`: Varying Loft/prism carrier
- `loftcylinder/`: Cap and source-circle audits
- `loftdirect/`: Curved-contact spans
- `loftfillet/`: Loft fit/circle root-fillet candidate
- `loftmesh/`: Loft and chain mesh assembly
- `loftmirror/`: Joins one authenticated axial Loft to its end-cap reflection into one faceted body that records the join
- `loftrecord/`: The loft and chain loft payloads
- `loftsplit/`: Cuts recorded profile segments at stated parameter fractions into pieces of the same curves
- `pointcone/`: Point-loft cone crossing samples about an exact axis
- `pointloft/`: Builds the point-section Loft apex fan
- `polytri/`: Ear-clipping triangulation of a planar polygon with holes
- `prismboolean/`: Analytic Boolean admission
- `prismcells/`: Analytic prism entry and pair admission
- `prismextent/`: Prism and profile boundary extremes
- `prismpattern/`: Prism-pattern Union blank and copy authentication
- `prismplacement/`: Exact prism axis shifts
- `prismrecord/`: The prism record and its node builder
- `prismshell/`: Prism cap-shell gates with tube
- `prismtess/`: Builds a prism payload's chorded mesh node
- `rimbevel/`: Meshes a prism with a chamfered free-form rim
- `rimextension/`: Proves material occupancy and rebuilds the exposed bevel between a stopped cut
- `rimoffset/`: Offsets a smooth loop of fit splines
- `rimstrip/`: Checks angular and axial coverage of finite cylindrical patches
- `runchamfer/`: The exact chamfer of whole runs of a prism's cap loops
- `shellseparation/`: Bounded source-shell and held-copy separation
- `shellsurvey/`: Shell inradius
- `smoothloft/`: Three-section homothety
- `spherecylcut/`: Certified sphere–cylinder graph cuts
- `stackedrecord/`: Stacked record and node builder
- `stackedshell/`: Exact stacked-shell admission from two-slab records
- `stackedunion/`: Builds A1 stacked Union slabs
- `stepasm/`: A STEP file's single-level product structure into names
- `stepbrep/`: STEP solid and surface-model B-reps into a welded triangle mesh at a caller chord
- `stepread/`: ISO 10303-21 file syntax into entity numbers
- `subd/`: Subdivides polygon cages into Catmull-Clark surfaces
- `surfacegroup/`: Groups connected surface elements by topology.
- `tessdispatch/`: Routes a body to the tessellator of its payload
- `trimgraph/`: Lifts a retained faceted body into faces
- `trimrebuild/`: Splices new faces into a receiver's held mesh
- `trimshell/`: Shell over a trim graph
- `trimtest/`: Hand-made retained prisms and a pyramid with exact plane frames
- `turnedoutline/`: Union
- `turnedtouch/`: Depth bound of a round wire against a coaxial solid

## agent-docs/layout/internal-revolve-sweep.md

Internal packages for Revolve, Sweep, and coil geometry and records, and for pair-sweep paths.


Internal packages:
- `boredshaft/`: Round bores through a shaft
- `coil/`: Coil magnitude
- `coilshell/`: The coil payload and its builder
- `compositemesh/`: Plans shared composite Sweep stations
- `compositesweep/`: Composite Sweep limits
- `coneaxis/`: Exact axis vector of a Revolve about a coordinate-plane line
- `conedprism/`: Cones across the flat sides of a prism
- `conesection/`: The hyperbola where a plane along a cone's axis meets the cone
- `crossmesh/`: Meshes straight from exact faces
- `crossprism/`: The common part of two hole-free extrusions whose sweeps are at right angles
- `cutshape/`: Rules for a body with two shapes
- `equalbars/`: The meshes of the union or common part of two crossing round bars of one radius
- `flatshaft/`: Flats
- `helicalpath/`: Records the exact inputs
- `helicalsweep/`: Builds and certifies the centered round-section Sweep over a helical span
- `keptmesh/`: What a mesh leaves for its body under another placement
- `loftfacestrim/`: Certifies the one-use LoftFaces toe Cut to heel Intersect cone continuation
- `pipejoin/`: The record of a bent round bar and the one or two straight prisms that its ends stand on or in
- `planarsweep/`: Prepared sweep body paths
- `revolveangle/`: Exact angle denotations and certified sweep extremes
- `revolveaxis/`: Axis frames
- `revolvebore/`: Gates and axial maps for a prism bore through a Revolve
- `revolveboretess/`: Cap rim extraction and exact held-plane checks for Revolve bore meshes
- `revolvecontactmemo/`: Exact keys and bounded document-owned certificates for completed Revolve facet-contact audits
- `revolveinset/`: The records of a prism or turned body with turned holes
- `revolveloftfaces/`: Builds LoftFaces bodies and authenticates their cap sections
- `revolvemass/`: Revolve moments and centroid bounds.
- `revolvemesh/`: Revolve rings
- `revolveplan/`: Revolve and chain records
- `revolveproof/`: Meridian envelopes
- `revolvesampling/`: Revolve meridian junctions
- `revolveseat/`: Clips a full Revolve at a coaxial prism's cap level
- `revolveshell/`: Shells a Revolve
- `revolvetess/`: Assembles Revolve and chain Sweep angular meshes over topology nodes
- `screwshell/`: The threaded wall built directly on the true groove surface
- `slantend/`: The slanted end of a sweep as one linear level over the section
- `slantprism/`: The record
- `slantstop/`: Reads a flat face as the slanted end of a sweep
- `slanttess/`: The mesh of an extrude with a slanted cap
- `spherelens/`: Closed-form enclosure of the volume two crossing balls share
- `sweeparc/`: Exact circle carriers
- `sweepbuild/`: Dispatches profile-fed and chain-fed Sweep builds over nodes
- `sweepdeparture/`: Exact source-box departure proofs
- `sweepinput/`: Recorded Sweep `Path`
- `sweepmemo/`: Sweep path memo tables
- `sweepmitre/`: The mitred sweep payload and its builder over nodes
- `sweeppath/`: Pair paths
- `sweeprecord/`: Sweep records
- `sweepreplay/`: Replay fraction keys
- `sweeptransport/`: Bounded rotation-minimizing endpoint frames over recorded line
- `threadpart/`: A directly built thread on a circular wall
- `threadplan/`: Thread groove polygons
- `tiltedcut/`: Volume

## agent-docs/layout/internal-stitch.md

Internal packages for Stitch and Unstitch assembly, bounds and mass.


Internal packages:
- `stitchbounds/`: Bounded component separation
- `stitchflux/`: Stitch exact revolve tag admission
- `stitchrecord/`: Stitch/Unstitch payloads and node builders
- `stitchtess/`: Restates Stitch's held planar triangles
- `stitchweld/`: Stitch vertex and edge welding

## agent-docs/layout/output-repository.md

Tessellation and export files, then examples, test kits, tooling and CI.

Body, BuildWithProof, Clearance, CollapseMesh, DXF, DXFSection, DiamondLattice, ErrMalformedMesh
ErrMeshTooLarge, FacetPrintLimitError, FacetPrintReading, FacetPrintRequest, FischerKochSLattice
GyroidLattice, HeldMeshIntervals, IWPLattice, Infill, InfillCommand, LatticeKind, LatticeSpec, LidinoidLattice
MassProperties, Mesh, MeshBody, MeshClearance, MeshReduceReport, MeshRepairReport, MeshReport, MeshSection
MeshSurface, MeshSurfaceDistance, NeoviusLattice, NewMeshBody, PNG, PublishMeshIntervals, ReadItems, ReadOBJ
ReadSTEP, ReadSTEPAssembly, ReadSTL, ReadThreeMF, ReduceMesh, ReduceMeshWithin, RefineMesh, RemeshMesh
RepairMesh, Resolution, STEPAssembly, STEPOccurrence, STEPProduct, ScaleBodyMesh, ScaleMesh, SchwarzPLattice
Section, Skin, SliceExact, SolidFromMesh, SolidFromMeshCommand, SplitPLattice, Stretch, SubDCage, SubDMesh
Surface, Tessellate, Verification, WithVerification

Internal packages:
- `cellkey/`: Index of the cubic cell that holds a point
- `closedstep/`: Bridges authenticated complete-surface data to the STEP writer.
- `drawing/`: Feature-edge projection of a mesh with depth-buffer hidden-line runs
- `facedeparture/`: The hook through which `export`'s STEP writer reads how far a face
- `gridshell/`: The inward shell of an axis-square Boolean result
- `heldproof/`: Hooks through which `parts` and `dynamics` ask whether a body's held checks have passed
- `lattice/`: Gyroid field sampled on a grid and cut by marching tetrahedra into a closed triangle mesh
- `meshbody/`: Exact edge classification
- `meshparse/`: STL
- `meshplane/`: Exact dyadic plane groups of a mesh's triangles
- `meshreduce/`: Vertex-clustering reduction of an indexed triangle mesh
- `meshrefine/`: Midpoint splitting of the long edges of an indexed triangle mesh
- `meshrepair/`: Weld
- `meshslice/`: Cuts a triangle mesh into closed outlines
- `orthoshell/`: Grid operations and mesh admission for orthogonal polyhedra
- `outlineclear/`: Least distance between the material regions of two sets of closed plane polylines
- `printfacet/`: Exact stored-facet print readings
- `raster/`: Orthographic flat-shaded triangle rasterizer
- `stepwire/`: STEP frame codec

## agent-docs/layout/verification.md

Verification, survey and check files, the wall, undercut and concave-radius survey packages, and the operation

Bound, Cache, ContactPair, Document, Expandable, Mesh, Pair, SheetSolid, Slot, State, SweepPair, Verify
VerifyJointBox, VerifyLinkage, VerifyMotion, WithCellBudget

Internal packages:
- `analyticundercut/`: Maps prism
- `boolchain/`: Flattens a refused two-body Boolean over mesh Boolean results into source-body literals
- `capblendsurvey/`: Cap-blend and Draft undercut readers
- `chaintol/`: The chain tolerance carried by Boolean evaluation contexts
- `clearance/pairkernel/`: The pair kernel over topology nodes
- `explodeblock/`: Projection of a tessellation along a direction
- `explodeorder/`: Removal-order search over per-direction blocker lists
- `explodeplan/`: Breadth-first walk of a joint graph from a ground part
- `gaptol/`: The gap tolerance a root operation puts on its context
- `jointcheck/`: Box gaps
- `jointinfer/`: Matches cylinder and plane face records of two parts into pin-in-bore
- `meshthick/`: Ray-cast wall thickness and pull undercuts of a closed triangle mesh through a bounding-volume tree
- `opcommand/`: `State`
- `opdiagnostic/`: Bounded plain-data summaries and aggregation for accepted Boolean
- `pathsample/`: Equal-arc-length points along a path of lines
- `planarpose/`: Planar admission
- `radiussurvey/`: Prism
- `revolveclearance/`: Revolve meridian conversion and analytic clearance carrier construction with displacement bounds
- `revolvesurvey/`: Revolve wall
- `rimsplit/`: The rim split choice carried by Boolean evaluation contexts
- `survey2d/`: 2D disks
- `wallsurvey/`: Prism and revolve wall record preparation
