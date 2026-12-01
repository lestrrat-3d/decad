# Layout lookup index

Run `go -C _lookup run .` from the repository root to regenerate.
Run `go -C _lookup run . -check` to check freshness.
Read the named layout file for the matching code and design pointers.
This index summarizes layout rows; it does not list every declaration or test.
For shard manifests and assignment rules, read `agent-docs/testing.md`.

## agent-docs/layout/booleans.md

| File or package | Responsibility |
|---|---|
| `boolean.go` | Public `Union`/`Cut`/`Intersect` commands and their `Do` over… |
| `boolean_group_blind.go` | Binds root history and handles for bounded blind group Cuts and commits their… |
| `boolean_group_cache.go` | Replays and compares a cached blind Cut mesh before returning it. See… |
| `boolean_group_history.go` | Authenticates ordered public source bodies for a prism group Union;… |
| `boolean_group_tessellate.go` | Replays a blind group Cut mesh and verifies its source history. See… |
| `boolean_many.go` | Validates and commits multi-body Union through `internal/unionmany`, prism pair… |
| `internal/unionmany/` | Orders certified many-operand Union routes and fallback prism pair chains over… |
| `internal/flushface/` | Decides whether two coplanar held outlines keep their arrangement under their… |
| `internal/facemerge/` | Relabels a mesh Boolean result's source groups so adjacent exactly coplanar… |
| `boolean_regroup.go` | Root history, handle, error and commit adapters for chain regroup, rim-split… |
| `body_digest.go` | Public `Digest`, `Body.Digest` and `Document.PairDigest`: the skip, refuse and… |
| `intersection_volume.go` | `Document.IntersectionVolume`: the read-only `Intersect` query, built on… |
| `surface_trim.go` | `TrimCommand`, `ExtendCommand` and `SplitCommand` over `trim`, `extend` and… |
| `point_plane_scale.go` | The `ScaledAt` command: resolves the similarity source by payload kind and… |
| `prism_scale.go` | Admits prism and full-Revolve certified similarity sources and transfers their… |
| `stack_brep_scale.go` | Admits exact line-only stacks and stack-backed BReps for certified similarity.… |
| `point_cap_extremes.go` | Resolves Split cap faces and selects the ends using facetedrecord's… |
| `internal/boolupstream/` | Attributes an analytic Boolean result's planar faces to the one operand face… |
| `internal/capplane/` | Reads a `CapRecord` plane, a sweep axis and plane identity as exact rationals… |
| `union_refined.go` | `Union(...).RefineTo` implementation: builds a straight-bevel sector join of a… |
| `refine.go` | Public `Refine` command and its `refine` implementation: re-certifies a held… |
| `internal/occupancyleaf/` | Reads a Boolean operand payload (circle prism, coaxial stack, recorded Union… |
| `fillet.go` | `Fillet` and `FilletCommand`: the `TangentChain` method, selector and thickness… |
| `chamfer.go` | `Chamfer` and `ChamferCommand`: method, selector, chain, reference and setback… |
| `rim_extension.go` | Publishes a straight Chamfer ending on a tangent cylindrical support. See… |
| `rim_extension_history.go` | Binds held faces to their original extrusions and ruled cutting tool for a… |
| `rim_outer_native.go` | Binds the terminal profile arc on the original flange when the cap joins a… |
| `rim_outer.go` | Binds a circular pad and its earlier cone to a stopped flange shoulder before… |
| `native_cheek_band.go` | Registers the held arc strip and checks the surviving native face boundary. |
| `native_cheek_contact_bounds.go` | Bounds the whole Loft tool and selects the native arc for a local Cut contact. |
| `native_cheek_cut.go` | Replays the aligned pad and Cut inputs for a cylindrical contact proof. |
| `native_rim_aligned.go` | Checks the cheek faces along the lower edge of a pad chamfer. |
| `native_rim_annulus.go` | Verifies the full cap and cylindrical band of a native pad on later edited… |
| `native_rim_chamfer.go` | Authenticates the retained cylinder, Boolean history, and stock clearance for a… |
| `native_rim_surface.go` | Builds the finite chamfer band and verifies the edited shell before publication. |
| `native_rim_chart.go` | Checks angular coverage, orientation, and the cone approximation bound. |
| `chamfer_wedges.go` | `chamferByWedges`: several convex edges of an axis-square mesh solid that share… |
| `fillet_chord.go` | Public `FilletChord` and `FilletChordCommand`: reads the chord, gates each edge… |
| `edge_dihedral.go` | `Edge.planarDihedral`, the angle across the corner of a convex or concave… |
| `chamfer_angle.go` | Public `ChamferAngle` and `ChamferAngleCommand`: reads the angle, gates each… |
| `modify_options.go` | The `TangentChain` and `Asymmetric` settings the Fillet and Chamfer commands… |
| `move_face.go` | Public `MoveFace` and `MoveFaceCommand`: gates on a faceted receiver and one… |
| `quarter_turn.go` | The `QuarterTurn` command: exact quarter turns of a faceted solid about a world… |
| `boolean_orthogonal.go` | Pair handle and result adapters for `internal/booleandispatch`; many-body… |
| `shell_orthogonal.go` | The orthogonal-polyhedron route of `Shell`: gates on a faceted receiver, then… |
| `shell.go` | Public `ShellSense`, `Shell`, `ShellCommand`, `ShellClosed`,… |
| `brep_modify.go` | The prism cap faces a modify op classifies against, the modify commit, and the… |
| `brep_modify_partial.go` | `TangentChain`'s public handles, selectors and refusals over… |

## agent-docs/layout/design-docs-gaps.md

| File or package | Responsibility |
|---|---|
| `agent-docs/thread-design.md` | `Thread`: ISO metric thread cut into a cylindrical face through a coil, and its… |
| `agent-docs/text-design.md` | `TextProfiles`: lettering from font outlines as sketch profiles, its layout and… |
| `agent-docs/subd-design.md` | `SubDMesh`: Catmull-Clark subdivision of a polygon cage into a `MeshBody`. |
| `agent-docs/sheet-metal-design.md` | `SheetMetal`: a bent strip of legs and circular bends as one solid, and its… |
| `agent-docs/lattice-design.md` | `GyroidLattice`: the gyroid field, its box cap and the marching tetrahedra that… |
| `agent-docs/mesh-solid-design.md` | `SolidFromMesh`: a closed `MeshBody` as a Faceted solid `Body`, its proofs and… |
| `agent-docs/mesh-import-design.md` | `MeshBody`, `ReadSTL` and `ReadOBJ`: the mesh readers, the mesh report and its… |
| `agent-docs/path-pattern-design.md` | `PathPattern`: copies along a `Path` by count or by arc-length spacing, and the… |
| `agent-docs/arrange-design.md` | `Arrange`: shelf packing of body footprints onto a flat bed by translation. |
| `agent-docs/parts-design.md` | `parts`: staged exploded view and schematic of placed bodies; typed joints,… |
| `agent-docs/section-outline-design.md` | `Body.SectionOutline`: the mesh cut by a plane as closed outlines, its on-plane… |
| `agent-docs/boss-design.md` | `Boss`: a round boss and its blind pilot hole in one atomic union-and-cut… |
| `agent-docs/cut-profile-design.md` | `CutExtrude` and `CutRevolve`: cut a body by sketch profiles and an extent with… |
| `agent-docs/charged-window-chamfer-design.md` | `Chamfer` of a window rim of a holed A1 stacked BRep after a retained edge… |
| `agent-docs/boss-root-overflow-design.md` | Design only: a `Boss` root fillet that runs off its face and ends on the cliff… |
| `agent-docs/mesh-wall-survey-design.md` | The wall and undercut surveys of a faceted body by rays through its held mesh:… |
| `agent-docs/dxf-export-design.md` | `export.DXF`: feature-edge projection, hidden-line runs and the release-12 file. |
| `agent-docs/png-export-design.md` | `export.PNG` and `export.PNGBodies`: the orthographic flat-shaded renderer, its… |
| `agent-docs/trim-graph-design.md` | General modify reach over retained analytic faces: trim graph, offsets,… |
| `agent-docs/revolve-loft-design.md` | The Revolve and Loft contact graph, the sector Boolean and the operand… |
| `agent-docs/body-refine-design.md` | `Refine`: surface bounds for held Union meshes of convex leaves, the occupancy… |
| `agent-docs/orthogonal-design.md` | Axis-square faceted solids on a shared grid: `Shell`, the Booleans,… |
| `agent-docs/format-io-design.md` | The small readers and writers: `ReadSTEP`, `ReadSTEPAssembly`, `ReadIGES`,… |

## agent-docs/layout/design-docs.md

| File or package | Responsibility |
|---|---|
| `agent-docs/container-design.md` | `Container`: grouping of sketches, planes and bodies, result placement,… |
| `agent-docs/api-design.md` | Public API contract for modeling, features, selectors, and verification. |
| `agent-docs/body-digest-design.md` | `Body.Digest` and `Document.PairDigest`: what the walk covers, id relabeling,… |
| `agent-docs/command-api-design.md` | Operation commands: constructor and method rules, the `Do` run order, error… |
| `docs/api.md` | User-facing API reference by task; `apitest/api_reference_test.go` checks its… |
| `docs/data-structures.md` | User-facing type index and structure guide; `apitest/api_reference_test.go`… |
| `agent-docs/sketch-seam-design.md` | `sketch` recording: `TExact`, `CurveSegment`, and `ErrUnrecordableProfile`. |
| `agent-docs/steps-design.md` | `RunSteps`: independent build steps on one document, identity blocks, step… |
| `agent-docs/verification-design.md` | `Verify` reports, statuses, interference costs, deadlines, `WithTolerance`, and… |
| `agent-docs/payload-verification-design.md` | Per-payload proofs, certificates, bounded validity/clearance/survey algorithms. |
| `agent-docs/evaluator-design.md` | Evaluator topology, payloads, mass properties, feature builds, and mesh… |
| `agent-docs/tessellation-design.md` | Tessellation: curve samples, manifold proofs, source faces, certificates,… |
| `agent-docs/body-wire-design.md` | Binary read-only body interchange, representations, validation, and tests. |
| `agent-docs/clearance-design.md` | Pair disjointness and bounded gap proofs. |
| `agent-docs/proofs-design.md` | Lean proofs of decad's bounded arithmetic: layout, assumptions, trace manifest,… |
| `agent-docs/clearance-band-design.md` | Band readings of the clearance cells for placed carriers the degeneracy oracle… |
| `agent-docs/point-containment-design.md` | Public point classification, distance, mesh-to-body proofs, the exact… |
| `agent-docs/section-design.md` | Read-only planar section gate and Sketch reconstruction proof. |
| `agent-docs/interference-design.md` | Read-only pair overlap and bounded volume proofs. |
| `agent-docs/coplanar-contact-design.md` | Exact coplanar contact classification in the mesh boolean and exact planar… |
| `agent-docs/tiny-bound-contact-design.md` | Exact planar face carriers, the carrier snap of rounded vertices, and rational… |
| `agent-docs/flush-contact-design.md` | Admitting the coplanar contact of two planar faces held within a bound when… |
| `agent-docs/union-face-merge-design.md` | Merging adjacent coplanar same-facing faces of different operands in a mesh… |
| `agent-docs/exact-chamfer-design.md` | Exact setback points and bounds for the retained R1 straight-edge `Chamfer` of… |
| `agent-docs/hole-design.md` | `Hole`: face and point placement, size gates, tool shapes and the atomic cut. |
| `agent-docs/rib-design.md` | `WebPath`: line and arc outlines, extent, overrun, draft, touch and volume… |
| `agent-docs/emboss-design.md` | `Emboss`: face-derived sweep, plane checks, margin, volume checks and the… |
| `agent-docs/modify-design.md` | `Fillet`/`Chamfer`/`Shell` tables, section rewrite, exact offset, build audit,… |
| `agent-docs/twist-sweep-cut-design.md` | Stationed refinement of a twisted Sweep so Cut, Union and Intersect admit it,… |
| `agent-docs/spline-design.md` | Free-form kinds, exactness tiers, refusals, Tier A moments, work budget, proven… |
| `agent-docs/loft-design.md` | `Loft` pairing, refusals, results, consumers, chains, mass properties,… |
| `agent-docs/loft-sections-design.md` | Smooth-section loft classes, held meshes and proofs. |
| `agent-docs/loft-face-sections-design.md` | Source-cap nine-section loft, cap correspondence, embedding, occupied-volume… |
| `agent-docs/revolve-axis-design.md` | Revolve/point-Loft sector Union and point-cone trims about a coordinate-plane… |
| `agent-docs/loft-gear-bounds-design.md` | Loft gear bounds: per-cell residuals, centroid shift, `A/P` target, audit,… |
| `agent-docs/loft-boolean-design.md` | Loft Booleans with a mirror image and with a cylinder. |
| `agent-docs/sweep-design.md` | `Path`/`Sweep`, its chain section (§15), mitred sweeps (§16) and bounded… |
| `agent-docs/helix-design.md` | `Coil`: a profile screwed about an in-plane axis. |
| `agent-docs/prism-boolean-design.md` | Analytic `Union`/`Cut`/`Intersect` over co-directional prisms, and as parts the… |
| `agent-docs/mirror-pattern-design.md` | Mirror and pattern entry points, the exact mirror join, the prism group. |
| `agent-docs/tessellation-reach-design.md` | Tessellation reach for lofts, free-form prisms, revolves and cap-loop chamfers. |
| `agent-docs/faceted-vertex-bounds-design.md` | Per-vertex displacement bounds on faceted bodies and their boolean composition. |
| `agent-docs/param-binding-design.md` | Reading feature values from a `sketch/param` table, and the ledger of those… |
| `agent-docs/gap-tolerance-design.md` | The document's gap tolerance: the reach of the held-mesh embedding repair, its… |
| `agent-docs/operation-history-design.md` | Computational proof lineage, source-derived quantity calculations, operation… |
| `agent-docs/contained-cut-moments-design.md` | Certified contained-Cut V/P/Q source moments, faceted mass-property selection,… |
| `agent-docs/operation-diagnostics-design.md` | Operation failure diagnostics, successful-call warnings, delivery APIs,… |
| `agent-docs/faceted-source-retention-design.md` | Analytic source surfaces carried onto mesh Boolean result faces: claim,… |
| `agent-docs/surface-intersection-design.md` | `Trim`/`Extend`/`Split` over shared-generator sweeps. |
| `agent-docs/surface-design.md` | Sheet bodies, surface operations, verification and export. |
| `agent-docs/linkage-check-design.md` | `VerifyLinkage` and `VerifyJointBox`, and as a part `VerifyMotion`: motions,… |
| `agent-docs/multibody-dynamics-design.md` | N-body dynamics, islands, `Timeline`, and as parts the system map, rigid… |
| `agent-docs/planar-convex-filter-design.md` | Float pre-test of the §9.2 convexity certificate: error bound, range guard,… |
| `agent-docs/step-export-design.md` | Export package entry points and the AP214 faceted writer contract. |
| `agent-docs/collision-v1-support.md` | Certified collision paths, response limits, and refusal outcomes. |
| `agent-docs/missing-features.md` | Index of what decad refuses or lacks, each row pointing at its owner. |
| `doc.go` | Package scope, support map and layering. |
| `errors.go` | Sentinel errors (from `internal/decaderr/`) and `BooleanError`. See api §12,… |
| `measurement.go` | Public bounded reading types and their internal adapters. |
| `record.go` | Root-owned `Point2`, structural record and payload aliases (including the… |
| `seam.go` | Sketch chain recording adapters, `MeasureProfile` and `SecondMoments`; profile… |
| `section_outline.go` | Public `SectionOutline`, `Body.SectionOutline` (the verified mesh cut by a… |
| `section_orthogonal.go` | The orthogonal-polyhedron route of `Body.Section`: gates the frame and body,… |
| `section.go` | Planar section query over certified prism, stack-backed BRep, stacked prism,… |
| `path.go` | The immutable spatial `Path`, sealed segments and its recorded… |
| `extent.go` | Public linear and angular extent variants and normalization. See API §8.1. |
| `selector.go` | `EdgeQuery`/`FaceQuery`, which resolve against live bodies through… |
| `selection_error.go` | Public selector error types and query rendering adapters. See API §9. |
| `mass_properties.go` | Public mass and inertia types and the `Body.MassProperties` conversion over… |

## agent-docs/layout/features.md

| File or package | Responsibility |
|---|---|
| `steps.go` | `RunSteps`, `Step`, `WithStepWorkers`, `WithStepIdentities`; the step gate… |
| `topology.go` | Topology types from `Body` to `Vertex` and public surface and curve variants.… |
| `topology_handles.go` | Born-handle constructors, node-to-handle mapping, `handleAlloc` (with… |
| `container.go` | `Container`, the document's grouping of sketches, planes and bodies; placement… |
| `document.go` | `Document`: live body set, atomic operation publication, `RemoveCommand`,… |
| `circle_affine_replay.go` | Exact affine differences for replay of placed circle sources. |
| `circle_placement_replay.go` | Ordered placement witness and rounding checks for circle sources. |
| `circle_primitive_seal.go` | Private circle source interface and candidate replay with placement bounds. |
| `circle_source_replay.go` | Circle Extrude and Transform history capture under one replay budget. |
| `operation_history.go` | Immutable public operation snapshots, body dependency indexes, and… |
| `operation_kind.go` | Shared public operation-kind vocabulary and stable string tokens. See… |
| `operation_diagnostics.go` | Public operation diagnostic values, typed error accessors and body warning… |
| `operation_command.go` | `runCommand`, the shared `Do` of every operation command, `subjectError`,… |
| `params.go` | `WithParams`, `Document.Params`, `Param`, `Expr`, `ParamInt`, `Bindings`. See… |
| `chain_tolerance.go` | `WithChainTolerance`, the document option that moves the chain-depth refusal.… |
| `rim_split.go` | `WithRimSplit`, the document option that keeps a rim's bound beside the rim.… |
| `gap_tolerance.go` | `WithGapTolerance`, `ExactOnly` and the context the root hands the evaluator.… |
| `mirror.go` | `MirrorPlane`, `copyMirrorPlane` and the `Mirrored`/`MirroredCopy` commands.… |
| `mirror_join.go` | The `MirroredJoin` command, face selection and document commit around… |
| `arrange_angle.go` | `ArrangeCommand.Angle` and its footprint probes: copies turned by each angle… |
| `arrange.go` | The `Arrange` command, `ArrangeBed` (with its layers) and `Turns`: gates,… |
| `thread_table.go` | Public `LookupThread` and `ThreadSize`: the metric coarse and Unified pitch… |
| `thread.go` | `Thread`, `ThreadCommand` with its methods, `ThreadForm` and its constructors:… |
| `path_pattern.go` | The `PathPattern` command, its `PathCount` and `PathSpacing` stations and… |
| `pattern.go` | The `PatternCopies` and `Patterned` commands, pattern specs, admission,… |
| `surface.go` | The sheet refusal of Table X. See surface §2–§4, §7, §11. |
| `feature_options.go` | Shared settings of the sketch-fed commands: `SurfaceResult`, the extrude taper,… |
| `patch.go` | `PatchProfile` and `PatchProfileCommand`: records the profile and builds its… |
| `boss.go` | `Boss`, `BossShaped`, their commands, `BossBore` and `BossRibs`: face and size… |
| `cut_profile.go` | `CutExtrude`, `CutRevolve` and their commands: one private `Extrude` or… |
| `boss_shape.go` | The non-round section of a `Boss`: reads a `HoleShape` and sketches it, grown… |
| `boss_fillet.go` | Root fillet of a `Boss`: finds the boss's root circle in the result and calls… |
| `hole.go` | `Hole`, `HoleShaped`, their commands, `HoleThread`, depth, head and shape… |
| `hole_faceted_site.go` | `facetedHoleSite`: the hole site of a convex planar face of an exact-vertex… |
| `rib.go` | `WebPath` and `WebPathCommand` with `Draft` and `Overrun`: line and arc… |
| `text.go` | Public `TextProfiles` and `TextSpec`: gates, then `internal/glyphs/` lays the… |
| `emboss.go` | `Emboss`, `EmbossCommand` with `Draft` and `RimFillet`, and `EmbossMode`:… |
| `emboss_rim.go` | Rim fillet of an `Emboss` relief: finds the rim edges in the result and calls… |
| `planar_face.go` | Resolves a selector to one analytic planar face and its outward normal; `Hole`… |
| `tool_combine.go` | Shared by composite features: chains Boolean steps, of one kind… |
| `thicken.go` | Public `Thicken`, `ThickenCommand` with its `Side` method, thickness and sheet… |
| `offset.go` | `Offset` and `OffsetCommand` with its `Side` method: distance and sheet gates… |
| `patch_body.go` | `PatchEdgesCommand` over `patchEdges`: selection and commit; the chain gates,… |
| `stitch.go` | `StitchCommand` over `stitch`; builds through `internal/stitchrecord/`. See… |
| `unstitch.go` | `UnstitchCommand` over `unstitch`, the sheet split; builds through… |
| `extrude.go` | `Extrude`, `ExtrudeCommand` with `Taper` and `SurfaceResult`, linear-extent… |
| `extrude_tilted_face.go` | `extrudeToTiltedFace`: `Extrude` to a planar face of an exact-vertex faceted… |
| `draft.go` | `Draft`, `DraftCommand`, `NeutralPlane`, `Walls` gates, plus the tapered… |
| `draft_mesh_prism.go` | `draftMeshPrism`: Draft of every wall of an exact-vertex faceted straight… |
| `sheet_metal.go` | `SheetMetal`, `SheetMetalCommand` with `KFactor`, and `SheetMetalReport`:… |
| `sweep.go` | `Sweep` and `SweepCommand`: nil and seam gates, then `internal/sweepbuild/`… |
| `coil.go` | `Coil`, `CoilCommand` with `LeftHand`, and the Table CS gates. Root… |
| `revolve.go` | `Revolve`, `RevolveCommand` with `SurfaceResult`, the `Axis` variants, angular… |
| `stops.go` | Body-relative stop resolution: live stop bodies, face selection and angular… |
| `internal/extent/stop_revolve.go` | Exact `ToFace` level for a planar Revolve wall or angular cap. See evaluator… |
| `loft.go` | `Loft`, `LoftChain` and their commands, with `Alignment`, `Splits` and… |
| `loft_sections.go` | `LoftSections` and `LoftSectionsCommand` with `CircularCorrespondence`, and the… |
| `cone_from_face.go` | `ConeFromFace` and `ConeFromFaceCommand`: the full tool cone one float step off… |
| `loft_faces.go` | `LoftFaces`, `LoftFacesToCone` and `LoftFacesCommand`; the commit of the loft… |
| `loft_point.go` | `LoftFromPoint` and its command: admits a point-section Loft from Sketch and… |

## agent-docs/layout/internal-blend.md

| File or package | Responsibility |
|---|---|
| `internal/obliqueboss/` | Recognizes a complete oblique boss junction, admits its junction fillet and… |
| `internal/retainedblend/` | Admits Table RR edges (plane-sphere arcs, sphere chains) and retained tangent… |
| `internal/saddlecanal/` | The rolling-ball fillet of a saddle in the cross-bore pose, the ball inside or… |
| `internal/intervaljet/` | Outward-rounded float intervals with first- and second-order jets in two… |
| `internal/spherepipe/` | The pipes of a concave fillet chain on a retained sphere: members, junctions,… |

## agent-docs/layout/internal-checks.md

| File or package | Responsibility |
|---|---|
| `internal/chainrecord/` | The chain ribbon record, with denoted sweep levels, and its builder over nodes… |
| `internal/draftrecord/` | Draft and two-sided draft records and their builder over nodes (`Build`,… |
| `internal/twistsweep/` | The twisted sweep payloads and their builder over nodes, with polygon… |
| `internal/sectionclip/` | Exact section records for prism, stack slab and Loft (parallel, D-shaped or… |
| `internal/sectionhistory/` | Exact section of a mesh Boolean result as the private-scene 2D operation of its… |
| `internal/sectioncert/` | Private bounded-section Sketch provenance, guarded Extrude recording, and… |
| `internal/exactrotation/` | Exact rigid motion recorded at Copy time: an orthogonal rational rotation or an… |
| `internal/proofbound/` | Certified bounds, intervals, work budgets and trig. See file comments. |
| `internal/edgetable/` | Flat open-addressing map from a directed edge `[2]int` to an `int`, with the… |
| `internal/prooflineage/` | Compact source-volume, centroid, and immutable contained-Cut V/P/Q evidence… |
| `internal/compositemesh/` | Plans shared composite Sweep stations, maps reduced span rings and source… |
| `internal/compositesweep/` | Composite Sweep limits, span assembly (cap pairing, rim sewing, cap removal),… |
| `internal/diameter/` | Lower-bound diameter of held witness points, including vertex, axis-extreme and… |
| `internal/gatediameter/` | Selects non-faceted Verify gate diameter and pair point witnesses over payload… |
| `internal/tolerance/` | Relative tolerance comparisons, body reference formulas, and reading… |
| `internal/verifyoption/` | Verify options. See verification §2. |
| `internal/featureoption/` | Profile-fed feature option records and validation. See evaluator §5–§6,… |
| `internal/modifyoption/` | Fillet, Chamfer and Shell option codecs. See modify-reach §2. |
| `internal/tangentchain/` | Ordered tangent-chain walk and analytic continuation decisions over topology… |
| `internal/orderedwork/` | Runs independent jobs and returns results in input order. |
| `internal/circularbounds/` | Circular endpoints, lengths, area, moment and arc-box bounds over neutral… |
| `internal/surfacetrim/` | Prism-family `Trim`, `Extend` and `Split` pair gates, the S1 family and S7… |
| `internal/mirrorjoin/` | Exact line admission, reflection, prism and stacked record rewrites, splice and… |
| `internal/patternrecord/` | Pattern spec gates, instance motion, record mapping and the exact plane map… |
| `internal/patternassembly/` | Pattern frame-keeping instances and disjoint group planning over recorded… |
| `internal/massmoment/` | Rational moments, inertia, prism composition, translation enclosure, and axis… |
| `internal/capcontour/` | Cap contour displacement, shell offset intervals, and edge and arc bounds. See… |
| `internal/offset2d/` | Offset carriers, proofs, profile offsets and corner loops, rewrite and offset… |
| `internal/capband/` | Cap-band loop walks, offset joins, contour, loop boundary, patch, locus,… |
| `internal/filletband/` | Loop-fillet closed forms, reference-frame band mass, and the near-tangent… |
| `internal/decaderr/` | The sentinel error values and the `MeshBoundError` type `errors.go` re-exports,… |
| `internal/parambind/` | The ledger of parameter reads behind `Document.Bindings`. See param-binding §3. |
| `internal/holeplan/` | Plans `Hole`: places the axis on the face plane, gates sizes, and returns the… |
| `internal/ribplan/` | Plans `WebPath`'s ribs: the outline from a line or an arc, thickness and… |
| `internal/embossplan/` | Plans `Emboss`: the sketch-versus-face plane test, the two tool sides and the… |
| `internal/thickenaxis/` | Holds certified section pairs, checks offsets, ribbons and interval clearance,… |
| `internal/thickenbuild/` | Dispatches Thicken and Offset by sheet payload, computes its amounts and… |
| `internal/motionbound/` | Motion variants, exact parameters, poses, box bounds, pair certificates, record… |
| `internal/motionrun/` | Static mover/stationary pair validity, swept-box exclusion and sheet… |
| `internal/motionoption/` | Motion options. See motion-check §3. |
| `internal/planarband/` | Planar contact report from the exact relation: manifold witnesses and order,… |
| `internal/radiusmemo/` | Body rotational sweep-radius keys and bounded memo readings. See contact-sweep… |
| `internal/ringmemo/` | Bounded first-write memo that evicts its oldest key once full; backs the pair… |
| `internal/statedigest/` | Canonical reflect encoder and SHA-256 of a value graph: first-visit ids,… |
| `internal/spherepath/` | Sphere path gaps, face corridors, point transfer, track bounds, brackets and… |
| `internal/linkagebound/` | Link bounds and projections. See linkage §5, §15. |
| `internal/loopscene/` | Closed-loop sketch scenes. See linkage §15.2. |
| `internal/linkagebound/loopchain/` | Sketch loop enclosures. See linkage §15. |
| `internal/polynomial/` | Exact polynomial arithmetic and root brackets, and exact Bernstein rows:… |
| `internal/loftface/` | LoftFaces exact cap maps, band gates, root isolation, source cells,… |
| `internal/freeform/` | Free-form curve proofs. |
| `internal/meshbool/` | Pair chord inputs, mesh boolean contact, the tangency gate and its source-pair… |
| `internal/booloperand/` | Per-operand mesh boolean readings from the topology node: the pair chord… |
| `internal/booleandispatch/` | Boolean route order, orthogonal pair admission, mesh pipeline, chain regroup,… |
| `internal/booleaneval/` | The mesh-boolean pipeline: both operand meshes, proximity and spiral-join… |
| `internal/boolshift/` | Labels mesh pieces, builds moved meshes and source tags, and meters replay… |
| `internal/pointquery/` | Exact point-to-mesh distance and nearest point, the body and face distance and… |
| `internal/facetedtopology/` | Chains audited mesh face boundaries, proves axial chain directions, selects… |
| `internal/stitchflux/` | Stitch exact revolve tag admission, face flux and mass proofs. See surface… |
| `internal/stitchrecord/` | Stitch/Unstitch payloads and node builders, weld/topology/flux proofs, one-face… |
| `internal/denotation/` | Level and curve identity certificates. See surface §5.2, §6.2. |
| `internal/surfacenormal/` | Exact enclosures and error bounds for analytic face normals. See… |
| `internal/edgewedge/` | The material-wedge reading behind `Edge.Wedge` and the `Reflex`/`Salient`… |
| `internal/occupancy/` | Exact outer pieces of convex leaves (circle prisms under exact affine… |

## agent-docs/layout/internal-clearance.md

| File or package | Responsibility |
|---|---|
| `internal/clearance/` | Clearance geometry, edge carriers, shell witnesses and cell sums. See clearance… |
| `internal/clearance/facepair/` | Face-pair cells. See clearance §4 and clearance-band §4–§5. |
| `internal/clearance/curvecells/` | Face-edge and edge-edge cells. See clearance §4 and clearance-band §4–§5. |
| `internal/clearance/tier/` | Vertex cells. See clearance §3. |
| `internal/clearance/ruling/` | Exact cylinder ruling certificates. See clearance §6. |
| `internal/clearance/spine/` | Point, line and circle spine cell pairs. See clearance §4. |

## agent-docs/layout/internal-contact.md

| File or package | Responsibility |
|---|---|
| `internal/contactruling/` | Publishes a contact manifold from the clearance kernel's exact ruling… |
| `internal/contactruling/placed/` | Classifies a placed source cylinder against an exact planar body and publishes… |

## agent-docs/layout/internal-core.md

| File or package | Responsibility |
|---|---|
| `internal/motionengine/` | The motion check engine over nodes: per-pose pairs, interval certificates,… |
| `internal/verifyrun/` | Verify over nodes: body audits, surveys, pair proofs, interference, tolerance… |
| `internal/sweeprun/` | The pair sweeps over nodes: producer choice, sampling, contact transfer,… |
| `internal/sweepproof/` | The exact sweep proofs: the contact track behind `report.SweepContactTrackOf`,… |
| `internal/seal/` | The key that opens the sealed accessors on `report/` sweep records, so only… |
| `internal/payloadclass/` | Hooks for payload class and held-facet identification. See… |
| `internal/proof/` | Exact dyadic arithmetic, rational intervals and float rounding. |
| `internal/measurement/` | Bounded reading carriers and volumes, inflated-box separation, `ExactnessOf`… |
| `internal/pair/` | Shared contact relation, reason and reading types; a scalar reading publishes… |
| `internal/pair/box/` | Exact box paths and oriented-box translation, contact, oriented, sphere-box and… |
| `internal/contactbox/` | Source-box and oriented-box admission over body nodes, with their exact… |
| `internal/contactround/` | Source sphere and cylinder admission over body nodes and their contact… |
| `internal/planarpose/` | Planar admission of a body at a query pose: snapshots by payload, the held-mesh… |
| `internal/contactfaceted/` | Exact faceted support-face proof, bounded strict separation from a source-box… |
| `internal/contactpair/` | The contact-pair classifier and its proof-only strict-separation query. It… |
| `internal/massdispatch/` | Mass properties and mesh ladder; contained-Cut quantities and exact-Copy… |
| `internal/pair/sphere/` | Exact sphere-pair relation, gap and bounded response witness. See… |
| `internal/pair/planar/` | Planar solid relations, gaps, patches, support faces, and convexity. |
| `internal/planarsnapshot/` | Planar contact snapshots, cached records, pose gates and placement. See… |
| `internal/placedruling/` | Placed cylinder staging, support and relation proofs. See contact-geometry… |
| `internal/facetproof/` | Faceted shell audits, placement, similarity and revolve sector-separation… |
| `internal/facetedrecord/` | Faceted payloads, source records, bounds, placement, mesh and exact-copy… |
| `internal/sectionrecord/` | Curve records and validation. |
| `internal/selectorquery/` | Selector matching on node views, query rendering, residual counts, face-role… |
| `internal/modifyselect/` | Modify's selected-edge context and corner match. See modify §6. |
| `internal/provenance/` | Producer identity, feature-role reference,… |
| `internal/surfacegeom/` | Private face and edge geometry carriers, the public type names that errors… |
| `internal/surfaceplace/` | Rigid placement of face surfaces and edge curves, and the placed circle bound.… |
| `internal/verifypublish/` | Verify report publication: body, validity, wall, undercut and radius rows,… |
| `internal/motionconclude/` | The motion conclusion: a pose's findings folded into span outcomes and one… |
| `internal/boundaryaudit/` | Solid and sheet boundary audits, and the pair, interference and sheet-solid… |
| `internal/planarfeaturemap/` | The map from a planar patch feature to the face, edge and vertex it names on a… |
| `internal/extent/` | Unit bounds, `ToFace`, `ToFaceAngular` and through-all stops for extents. See… |
| `internal/patchchain/` | Patch payloads and node builders; `ChainsFromEdges`, chain partition, exact and… |
| `internal/patchmesh/` | Builds PatchProfile and PatchEdges sheet mesh nodes with face and area bounds.… |
| `internal/sectionaudit/` | Rewrite audit order, signed area, cutback, crossing, contact, nesting and… |
| `internal/sketchrecord/` | Sketch snapshot authentication, edge conversion, and join checks. See… |
| `internal/splinebezier/` | Bézier conversion of recorded splines. See `agent-docs/spline-design.md` §5.1. |
| `internal/boundarywalk/` | Bounded walks, coalescing, junction vertices, rim convexity, and analytic… |
| `internal/classbgeom/` | Class B: the entry over two payloads, stepped shaft crossing and coaxial-bore… |
| `internal/crossbore/` | Recognizes the perpendicular cylinder Cut, admits the bore-mouth chamfer,… |
| `internal/brepgeom/` / `internal/stackedbrep/` | BRep geometry, topology and shared endpoint matching. See general-boolean… |
| `internal/brepwallmesh/` | Chords BRep swept walls and checks clearance between their mesh loops. See… |
| `internal/brepbandmesh/` | Meshes a brep body: walls, planar faces, closure audits and the occupied-volume… |
| `internal/brepfilletmesh/` | Places full and selected BRep fillet rings, and a boss shell's rings turned… |
| `internal/throughshell/` | Through-cut record recognition, section and cavity construction, strips, rim… |
| `internal/capedge/` | Convex cap-edge cutter admission, quarter-cylinder profile, chamfer wedge and… |
| `internal/gatewitness/` | Selects payload witness prisms and their displacement for Verify's fallback… |
| `internal/cuptess/` | Builds a cup payload's chorded mesh node and its face, area and occupied-volume… |
| `internal/stitchtess/` | Restates Stitch's held planar triangles and admitted Revolve-backed curved… |
| `internal/momentinput/` | Profile records, exact comparison, area falsifiers, rectangle bounds, moments,… |
| `internal/momentline/` | Computes line moments. See evaluator §4. |
| `internal/momentregion/` | Accumulates record moments. See evaluator §4. |
| `internal/tessellation/` | Recorded-loop and band chording, cap-band motion and slab volume, BRep wall… |
| `internal/tessaudit/` | Names the payload classes whose tessellation runs a facet-contact audit that a… |
| `internal/verifiedmesh/` | Names the one tessellation internal builders borrow from the root: a body's… |
| `internal/partialband/` | Selected cap-edge fillet band sample layouts and open boundary polylines. See… |
| `internal/partialchamfer/` | Exact partial-chamfer quad gates and mass. See modify-general §4.3a. |
| `internal/stationbound/` | Bounds circular chord stations and offset cap stations against their exact… |
| `internal/breprecord/` | BRep records, route E gates and rewrite, reference-face identity, all-edge… |
| `internal/alledgechamfermesh/` | Builds the all-edge Chamfer mesh and its face, area and occupied-volume bounds.… |
| `internal/breploop/` | Route L/V selected-edge matching, loop decisions, loop networks, asymmetric… |
| `internal/capblend/` | Chamfer payload/build: setbacks, draft bounds, offsets, patches, cap edges,… |
| `internal/facetgroup/` | Faces and edges of a faceted body from per-triangle groups, and their facet… |
| `internal/triangulation/` | Cap hole bridging and ear clipping over recorded `Point2`; indexed triangles… |
| `internal/topo/` | Node data held by value in root topology handles (Vertex, Edge, CoEdge, Loop,… |
| `internal/topobuild/` | Topology assembly over nodes: faces and their roles, edges, shells, lumps, loft… |

## agent-docs/layout/internal-features.md

| File or package | Responsibility |
|---|---|
| `internal/pointcone/` | Point-loft cone crossing samples about an exact axis, far-cap subdivision and… |
| `internal/pointloft/` | Builds the point-section Loft apex fan and proves its source stations,… |
| `internal/loftrecord/` | The loft and chain loft payloads and builders: `FromProfiles`/`FromChains`,… |
| `internal/loftsplit/` | Cuts recorded profile segments at stated parameter fractions into pieces of the… |
| `internal/loftmesh/` | Loft and chain mesh assembly, point-plane and LoftFaces cap layouts and proofs,… |
| `internal/smoothloft/` | Three-section homothety, constant curved-section admission and independent… |
| `internal/loftfillet/` | Loft fit/circle root-fillet candidate, the fillet that rests on a consumed… |
| `internal/loftcylinder/` | Cap and source-circle audits, cap tags, mirrored blank and pairs, Join seams,… |
| `internal/loftcontact/` | Varying Loft/prism carrier, hull, exact arithmetic, source partition and paired… |
| `internal/loftdirect/` | Curved-contact source spans, quarter-arc crossing and wall-order certificates,… |
| `internal/loftmirror/` | Joins one authenticated axial Loft to its end-cap reflection into one faceted… |
| `internal/axialsection/` | Reads prisms and matching axial lofts as axial extrusions and joins their… |
| `internal/prismboolean/` | Analytic Boolean admission, group-source replay, bounded cap selection and… |
| `internal/stackedunion/` | Builds A1 stacked Union slabs, private scenes, and BRep faces after… |
| `internal/stackedshell/` | Admits and records the exact stacked shells (nested rectangular boss, circular… |
| `internal/prismshell/` | Prism cap-shell gates with tube, band and closed-shell records; side sections,… |
| `internal/brepmodify/` | Fillet, Chamfer, Shell engines: brep and stacked routes P (and its displaced… |
| `internal/rimstrip/` | Checks angular and axial coverage of finite cylindrical patches. See the… |
| `internal/rimextension/` | Proves material occupancy and rebuilds the exposed bevel between a stopped cut… |
| `internal/rimoffset/` | Offsets a smooth closed loop of fit splines and lines for the free-form rim… |
| `internal/prismrecord/` | The prism record and its node builder (`Build`, `Placed`, extents, map charge);… |
| `internal/prismtess/` | Builds a prism payload's chorded mesh node and its face, area and… |
| `internal/tessdispatch/` | Routes a body to the tessellator of its payload, and builds the composite… |
| `internal/stackedrecord/` | Stacked record and node builder (`Build`, `Placed`, `Plan`, extents, runs,… |
| `internal/prismextent/` | Prism and profile boundary extremes, bounds and extent readings. See evaluator… |
| `internal/prismplacement/` | Exact prism axis shifts, sweep spans, relative placement, exact rectangular… |
| `internal/prismcells/` | Analytic prism entry and pair admission, scene construction, §4.2 union, cut,… |
| `internal/prismpattern/` | Prism-pattern Union blank and copy authentication, radial source gaps, wall… |
| `internal/cupwall/` | The cup record and view with denoted levels, its node builder (`Build`,… |
| `internal/shellsurvey/` | Shell inradius, section cavity limit, work budget and contained-disk witness.… |
| `internal/shellseparation/` | Bounded source-shell and held-copy separation, exact slab projections, and… |
| `internal/arrangeplan/` | Shelf packing of rectangular footprints onto a bed with a gap; plain millimetre… |
| `internal/jointinfer/` | Matches cylinder and plane face records of two parts into pin-in-bore,… |
| `internal/jointcheck/` | Box gaps, interval verdicts, line offsets and the overlap witness of two planar… |
| `internal/explodeplan/` | Breadth-first walk of a joint graph from a ground part, with box travels and… |
| `internal/explodeblock/` | Projection of a tessellation along a direction, the pairwise blocking test with… |
| `internal/explodeorder/` | Removal-order search over per-direction blocker lists: rounds of free parts,… |
| `internal/pathsample/` | Equal-arc-length points along a path of lines and circular arcs; plain… |
| `internal/glyphs/` | TrueType layout of a line of text and flattening of its glyph outlines to… |
| `internal/igesread/` | IGES 5.3 fixed-format records into entities, delimiters and the unit. See… |
| `internal/igesbrep/` | Planar-faced manifold solid B-rep entities into a welded, consistently wound… |
| `internal/stepread/` | ISO 10303-21 file syntax into entity numbers, names and parameter values. See… |
| `internal/stepasm/` | A STEP file's single-level product structure into names, placements, colours… |
| `internal/stepbrep/` | STEP solid and surface-model B-reps into a welded triangle mesh at a caller… |
| `internal/polytri/` | Ear-clipping triangulation of a planar polygon with holes. See step-import… |
| `internal/anasurf/` | Exact plane tags with interval offsets, three-plane meets as enclosures and… |
| `internal/trimgraph/` | Lifts a retained faceted body into faces, edges and vertices on exact plane… |
| `internal/trimtest/` | Hand-made retained prisms and a pyramid with exact plane frames, for the… |
| `internal/facemesh/` | Meshes one planar face of a trim graph over `internal/triangulation`, refusing… |
| `internal/trimrebuild/` | Splices new faces into a receiver's held mesh, composes the volume, area and… |
| `internal/trimshell/` | Shell over a trim graph: the closed inward shell of a convex planar receiver,… |

## agent-docs/layout/internal-revolve-sweep.md

| File or package | Responsibility |
|---|---|
| `internal/sweeppath/` | Pair paths, validation, rounded poses, motion travel bounds, and the node's… |
| `internal/planarsweep/` | Prepared sweep body paths (ideal pose, point deviation, rounded box, corner… |
| `internal/sweepdeparture/` | Exact source-box departure proofs. See multibody §10.2. |
| `internal/sweepmemo/` | Sweep path memo tables, pose bits, corner spans and hull gaps. See… |
| `internal/sweepreplay/` | Replay fraction keys, pose memo values and outcome coverage checks. See… |
| `internal/coneaxis/` | Exact axis vector of a Revolve about a coordinate-plane line, the frame and… |
| `internal/revolveaxis/` | Axis frames, walks, side/contact gates, snap and section charges, extent… |
| `internal/revolveshell/` | Shells a Revolve; surveys shell walls; certifies Revolve sections, conical… |
| `internal/revolveloftfaces/` | Builds LoftFaces bodies and authenticates their cap sections (`Collect`);… |
| `internal/loftfacestrim/` | Certifies the one-use LoftFaces toe Cut to heel Intersect cone continuation:… |
| `internal/revolvemass/` | Revolve moments and centroid bounds. |
| `internal/revolveangle/` | Exact angle denotations and certified sweep extremes. See evaluator §6 and… |
| `internal/sweeparc/` | Exact circle carriers, rational vectors, axis lines, plane gates and angle… |
| `internal/sweepinput/` | Recorded Sweep `Path`, exact path records, tangent gates, path validation,… |
| `internal/sweepmitre/` | The mitred sweep payload and its builder over nodes: profile gates, exact… |
| `internal/sweeprecord/` | The sweep and chain sweep records, their span payloads, builders over nodes… |
| `internal/sweepbuild/` | The profile-fed and chain-fed Sweep builds over nodes: twisted, mitred, closed,… |
| `internal/coil/` | Coil magnitude, profile side and pitch gates, preflight gates, stations, axis… |
| `internal/threadplan/` | Thread groove polygons, coil turns, and profile-based helix sampling density… |
| `internal/coilshell/` | The coil payload and its builder over nodes: the held shell, Table CB topology,… |
| `internal/sweeptransport/` | Bounded rotation-minimizing endpoint frames over recorded line and arc spans,… |
| `internal/revolvemesh/` | Revolve rings, cells, caps, cap frames, construction and area proofs,… |
| `internal/revolvetess/` | Assembles Revolve and chain Sweep angular meshes over topology nodes, including… |
| `internal/revolveplan/` | Revolve and chain records, node builders, mesh walks, pair gates and complete… |
| `internal/revolvebore/` | Operand gates for an axial prism bore through a Revolve. |
| `internal/revolveboretess/` | Cap rim extraction and exact held-plane checks for Revolve bore meshes. |
| `internal/revolvesampling/` | Revolve meridian junctions, stations, samples and section readings. |
| `internal/revolveproof/` | Meridian envelopes, facet budgets, circular and fitted-spline meridian volume… |

## agent-docs/layout/internal-stitch.md

| File or package | Responsibility |
|---|---|
| `internal/stitchweld/` | Stitch vertex and edge welding, topology and closure checks. See surface… |
| `internal/stitchbounds/` | Bounded component separation, vertex-bound summaries, and unstitch placement… |

## agent-docs/layout/output-repository.md

| File or package | Responsibility |
|---|---|
| `tessellate.go` | `Mesh`, `Body.Tessellate`, its mesh cache and proof withholding, and the call… |
| `tessellate_verification.go` | `Verification`, `WithVerification` and mesh proof publication. See tessellation… |
| `bodywire/` | Read-only binary body writer and receiver, `ReadSTEP`, and the received face,… |
| `internal/stepwire/` | STEP frame codec, STEP file read, receiver-side tessellation, received topology… |
| `mesh_body.go` | Public `MeshBody`, `MeshReport` and `NewMeshBody`: the imported triangle mesh… |
| `mesh_body_mass.go` | `MeshBody.MassProperties`: gates on the private report and exact signed volume,… |
| `mesh_clearance.go` | Public `MeshClearance` and `MeshBody.Clearance`: gates on both private reports,… |
| `mesh_section.go` | Public `MeshSection` and `MeshBody.Section`: gates on the private triangles and… |
| `solid_from_mesh.go` | `SolidFromMeshCommand` over `solidFromMesh`, and the unregistered… |
| `internal/meshplane/` | Exact dyadic plane groups of a mesh's triangles and each group's exact area… |
| `mesh_import.go` | Public `ReadSTL`, `ReadOBJ`, `ReadThreeMF`, `ReadSTEP`, their options and… |
| `step_assembly.go` | Public `ReadSTEPAssembly`, `STEPAssembly`, `STEPProduct` and `STEPOccurrence`:… |
| `mesh_repair.go` | Public `RepairMesh`, its options and `MeshRepairReport`: option gates, then… |
| `mesh_refine.go` | Public `RefineMesh`: gates, then `internal/meshrefine/` splits long edges and… |
| `internal/meshrefine/` | Midpoint splitting of the long edges of an indexed triangle mesh. See… |
| `stretch.go` | The `Stretch` command: gates a faceted solid with no vertex bound, stretches… |
| `mesh_scale.go` | Public `ScaleMesh` and `ScaleBodyMesh`: gates, per-axis stretch about an… |
| `subd.go` | Public `SubDMesh` and `SubDCage`: gates, then `internal/subd/` refines the cage… |
| `infill.go` | `Infill`, `InfillCommand` with `Resolution` and `Skin`, and `LatticeKind`:… |
| `lattice.go` | Public `GyroidLattice`, `SchwarzPLattice`, `DiamondLattice`, `NeoviusLattice`,… |
| `internal/orthoshell/` | Grid operations and mesh admission for orthogonal polyhedra, plus… |
| `internal/lattice/` | Gyroid field sampled on a grid and cut by marching tetrahedra into a closed… |
| `mesh_reduce.go` | Public `ReduceMesh`, `ReduceMeshWithin`, `CollapseMesh`, `RemeshMesh` and… |
| `internal/meshreduce/` | Vertex-clustering reduction of an indexed triangle mesh. See mesh-import design… |
| `internal/meshrepair/` | Weld, degenerate-triangle drop, shell orientation and boundary-loop fill of an… |
| `internal/meshparse/` | STL, OBJ and 3MF parsing into welded vertices and triangles, with size limits.… |
| `internal/meshbody/` | Exact edge classification, shell count and shell representatives, signed volume… |
| `export/` | STL, OBJ, 3MF, glTF, PNG, DXF and AP214 writers, and mesh writers for a… |
| `internal/meshslice/` | Cuts a triangle mesh with a plane and chains the cut into closed outlines by… |
| `internal/outlineclear/` | Least distance between the material regions of two sets of closed plane… |
| `internal/drawing/` | Feature-edge projection of a mesh with depth-buffer hidden-line runs, and the… |
| `internal/closedstep/` | Bridges authenticated complete-surface data to the STEP writer. |
| `internal/facedeparture/` | The hook through which `export`'s STEP writer reads whether a face's tag is not… |
| `internal/raster/` | Orthographic flat-shaded triangle rasterizer, projection and depth buffer, for… |
| `linkage/` | The generic linkage model, its loop and drive solver, and the linkage and… |
| `report/` | Result vocabulary generic over body, face, edge and vertex references:… |
| `examples/` | Executable Go examples with verified output. Thread forms and lead-ins use… |
| `examples/operation_diagnostics_example_test.go` | Builds an exact body, reads its empty warning list, and branches on a wrapped… |
| `dynamics/` | Rigid-body worlds and their scheduled step. See… |
| `parts/` | Parts and joints of one document: exploded view with guide lines and, for a… |
| `apitest/` | Tests of the exported API alone. See `apitest/doc.go`. |
| `_lookup/` | Generates the layout lookup index. See `agent-docs/lookup-index.md`. |
| `step_closed_surface.go` | Authenticates complete Revolve surfaces for the STEP writer through the… |
| `reader_install.go` | Installs internal readers for face departure and body payload class. See STEP… |
| `_gallery/` | Nested module for README images, landing and linkage clips, dynamics scenes;… |
| `_shardgen/` | Nested module packing root and `apitest` tests into race shards. See `main.go`. |
| `_proofs/` | Nested Lake project and Go module: Lean proofs, `trace.json`, trace checker.… |
| `.github/workflows/proofs.yml` | Path-filtered Lean build, axiom audit and trace check. See… |
| `.github/workflows/` | `ci.yml`: lint, tests, tidy, vulnerability; `docs.yml`: daily regeneration of… |
| `docs/reference/` | Generated package reference. Regenerate with `docgen --out docs/reference`… |

## agent-docs/layout/verification.md

| File or package | Responsibility |
|---|---|
| `verify.go` | Public verification option tiers and the `Document.Verify` gate: it runs… |
| `report.go` | Public verdict and diagnostic enums, diagnostic and pair result types, and… |
| `verify_result.go` | Public survey outcome enums, reports, requests, bounded readings and survey… |
| `internal/clearance/pairkernel/` | The pair kernel over topology nodes: `Pair`, `SheetSolid`, axis-aligned box… |
| `contact_pair.go` | Pair gates, public contact report aliases of `report/`, the proof-only… |
| `internal/planarpose/pose.go` | Planar admission, snapshots and convexity cache; publication through… |
| `point_containment.go` | Public point location through the exact prism record, Boolean history or a… |
| `motion.go` / `motion_verify.go` | Public motion inputs and options, the report aliases of `report/`, and the… |
| `linkage.go` | The linkage aliases of `linkage/`, the `VerifyLinkage` and `VerifyJointBox`… |
| `contact_sweep.go` | `SweepPair` gates, the sweep hooks over `ContactPair`, the lift of the node… |
| `swept_box.go` | Whole-path box. See multibody §4.2. |
| `internal/capblendsurvey/` | Cap-blend and Draft undercut readers, patch normal ranges, and cap-blend… |
| `internal/analyticundercut/` | Maps prism, revolve and cup records to their own-step faces and decides their… |
| `internal/survey2d/` | 2D disks, prism readers, walks, corner loops, Bézier carriers. See… |
| `internal/revolvesurvey/` | Revolve wall, undercut and concave-radius readers. See verification §6. |
| `internal/wallsurvey/` | Prism and revolve wall record preparation and bounded readings. See… |
| `internal/revolveclearance/` | Revolve meridian conversion and analytic clearance carrier construction with… |
| `internal/radiussurvey/` | Prism, revolve, cup and BRep concave-radius readings. See verification §6. |
| `internal/meshthick/` | Ray-cast wall thickness and pull undercuts of a closed triangle mesh through a… |
| `internal/gaptol/` | The gap tolerance a root operation puts on its context, and the default. See… |
| `internal/chaintol/` | The chain tolerance carried by Boolean evaluation contexts. See… |
| `internal/rimsplit/` | The rim split choice carried by Boolean evaluation contexts. See… |
| `internal/opdiagnostic/` | Bounded plain-data summaries and aggregation for accepted Boolean and Stitch… |
| `internal/opcommand/` | `State` (consumed-once flag and first recorded fault) and `Slot` (a method's… |
| `internal/boolchain/` | Flattens a refused two-body Boolean over mesh Boolean results into source-body… |
