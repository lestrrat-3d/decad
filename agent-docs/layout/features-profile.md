# decad file layout: profile features

Feature files of Extrude, Draft, sheet metal, Sweep, coil, Revolve and Loft.
The rules for rows live in `agent-docs/layout.md`.

## Layout

### Features

| Path | Responsibility |
|---|---|
| `extrude.go` | `Extrude`, `ExtrudeCommand` with `StartOffset`, `Taper` and `SurfaceResult`, linear-extent resolution and the chain ribbon entry point. See evaluator §5 and surface §13.2. |
| `extrude_tilted_face.go` | `extrudeToTiltedFace`: `Extrude` to a planar face of an exact-vertex faceted solid that is tilted from the sweep, as an extrusion past the face cut by a prism on the face's own outline. See orthogonal Boolean B19. |
| `extrude_slanted_face.go` | `extrudeToSlantedFace`: `Extrude` to a tilted flat face with an exact record, as an exact body with a slanted cap; reads the stop and builds through `internal/slantstop/` and `internal/slantprism/`. See orthogonal Boolean B22. |
| `draft.go` | `Draft`, `DraftCommand`, `NeutralPlane`, `Walls` gates, plus the tapered extrude angle and surface-result gates, extent resolution and slab dispatch. See draft §5, §7, §10. |
| `draft_mesh_prism.go` | `draftMeshPrism`: Draft of every wall of an exact-vertex faceted straight prism, read on the grid and swept with a taper. See orthogonal Boolean B21. |
| `sheet_metal.go` | `SheetMetal`, `SheetMetalCommand` with `KFactor`, and `SheetMetalReport`: gates, the thickened centreline as a sketch outline, `Extrude`, and the flat pattern. See sheet-metal design. |
| `sweep.go` | `Sweep` and `SweepCommand`: nil and seam gates, then `internal/sweepbuild/` builds and root commits. Also the mitred join and section scale methods, built through `sweepmitre.Build`. See sweep §3.3, §15.8–§15.9, §16. |
| `coil.go` | `Coil`, `CoilCommand` with `LeftHand`, and the Table CS gates. Root `coilPayload` aliases `coilshell.Payload`. See helix §2, §4, §5.6. |
| `revolve.go` | `Revolve`, `RevolveCommand` with `SurfaceResult`, the `Axis` variants, angular extents and the public axis adapter to `internal/revolveaxis/`. See evaluator §6 and surface §13.2. |
| `stops.go` | Body-relative stop resolution: live stop bodies, face selection and angular stops; `internal/extent` admits a `ToFace` or `ToFaceAngular` face and computes its stop, and resolves through-all stops. See evaluator §5/§6/§11. |
| `internal/extent/stop_revolve.go` | Exact `ToFace` level for a planar Revolve wall or angular cap. See evaluator §5. |
| `loft.go` | `Loft`, `LoftChain` and their commands, with `Alignment`, `Splits` and `SurfaceResult`. Builds through `loftrecord.FromProfiles` and `FromChains`. See loft §2/§4/§10/§16. |
| `loft_sections.go` | `LoftSections` and `LoftSectionsCommand` with `CircularCorrespondence`, and the source-face assembly. See loft-sections design. |
| `cone_from_face.go` | `ConeFromFace` and `ConeFromFaceCommand`: the full tool cone one float step off a Revolve blank's selected conical face. See loft-face-sections design. |
| `loft_faces.go` | `LoftFaces`, `LoftFacesToCone` and `LoftFacesCommand`; the commit of the loft `internal/revolveloftfaces` assembles and proves; shared rational helpers. See loft-face-sections design. |
| `loft_point.go` | `LoftFromPoint` and its command: admits a point-section Loft from Sketch and publishes the `internal/pointloft/` payload. See loft-point design. |
