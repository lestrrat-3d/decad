# decad file layout: output and repository

Tessellation and export files, then examples, test kits, tooling and CI.
The rules for rows live in `agent-docs/layout.md`.

## Layout

### Output

| Path | Responsibility |
|---|---|
| `tessellate.go` | `Mesh`, `Body.Tessellate`, its mesh cache and proof withholding, and the call into `internal/tessdispatch/`. See tessellation design, surface §10.1. |
| `stl_alignment.go` | Captures live prism identity for export.STLAlignedCircles and caches only the ordinary verified mesh. |
| `facet_print.go` | `FacetPrintRequest`, `FacetPrintReading`, `FacetPrintLimitError` and the adapter to `internal/printfacet/`. See facet-print design. |
| `internal/printfacet/` | Exact stored-facet print readings. See facet-print design. |
| `tessellate_verification.go` | `Verification`, `WithVerification` and mesh proof publication. See tessellation §1, §4. |
| `bodywire/` | Read-only binary body writer and receiver, STEP body and assembly readers, and received face, edge and tessellation handles. See `agent-docs/body-wire-design.md`. |
| `internal/stepwire/` | STEP frame codec, STEP file read, receiver-side tessellation, received topology and its published readings. See `agent-docs/body-wire-design.md`. |
| `mesh_body.go` | Public `MeshBody`, `MeshReport` and `NewMeshBody`: the imported triangle mesh and its bounds, area, volume and point readings. `internal/meshbody/` reads the triangles. See mesh-import design. |
| `mesh_body_mass.go` | `MeshBody.MassProperties`: gates on the private report and exact signed volume, integrates the private vertices and triangles once through `massmoment.HeldMeshIntervals` into a private cache, then publishes through `massmoment.PublishMeshIntervals`. See mesh-import design §15. |
| `mesh_clearance.go` | Public `MeshClearance` and `MeshBody.Clearance`: gates on both private reports, then `pointquery.MeshClearance` reads both meshes' cached prepared query data. See mesh-import design §16. |
| `mesh_surface.go` | Public `MeshSurface`, `MeshSurfaceDistance` and their constructors: gates and unwraps the private mesh data, then `pointquery.Surface` measures boundary distance. See mesh-surface design. |
| `mesh_section.go` | Public `MeshSection` and `MeshBody.Section`: gates on the private triangles and report, then `meshslice.SliceExact` cuts and the readings are published. See section-outline design §7. |
| `solid_from_mesh.go` | `SolidFromMeshCommand` over `solidFromMesh`, and the unregistered `solidFromMeshBody`: gates, the exact crossing audit and mesh audit, plane groups by `internal/meshplane/` tagged when square to an axis, then `facetedrecord.BuildWithProof` and one commit. See mesh-solid design. |
| `internal/meshplane/` | Exact dyadic plane groups of a mesh's triangles and each group's exact area centroid, and the same centroid of a flat polygon given by its loops. See mesh-solid design M4, §7. |
| `mesh_import.go` | Public `ReadSTL`, `ReadOBJ`, `ReadThreeMF`, `ReadSTEP`, their options and `ErrMalformedMesh`, `ErrMeshTooLarge`: limits, then `internal/meshparse/` parses and `newOwnedMeshBody` reads the result. See mesh-import design. |
| `mesh_read_flat.go` | The STEP and IGES readers' split beside flat triangles: a thin root adapter over `internal/meshrepair/`, in root because it builds the mesh body. See format-io design, STEP import I21. |
| `step_assembly.go` | Public `ReadSTEPAssembly`, `STEPAssembly`, `STEPProduct` and `STEPOccurrence`: a thin adapter over `internal/stepasm/` and `stepbrep.ReadItems`. See format-io design, STEP assembly import. |
| `mesh_repair.go` | Public `RepairMesh`, its options and `MeshRepairReport`: option gates, then `internal/meshrepair/` mends and `NewMeshBody` reads the result. See mesh-import design §7. |
| `mesh_refine.go` | Public `RefineMesh`: gates, then `internal/meshrefine/` splits long edges and `NewMeshBody` reads the result, or a uniform cut keeps the readings of the input. See mesh-import design §11. |
| `internal/meshrefine/` | Midpoint splitting of the long edges of an indexed triangle mesh, and the check that a cut was uniform and exact (`certify.go`). See mesh-import design §11. |
| `stretch.go` | The `Stretch` command: gates a faceted solid with no vertex bound, stretches its mesh by `ScaleMesh` and reads it back by `solidFromMeshBody`. See mesh-solid design §3. |
| `mesh_scale.go` | Public `ScaleMesh` and `ScaleBodyMesh`: gates, per-axis stretch about an anchor, reversed winding under an odd number of negative factors, then `NewMeshBody`. See mesh-import design §10. |
| `subd.go` | Public `SubDMesh` and `SubDCage`: gates, then `internal/subd/` refines the cage and `NewMeshBody` reads the result. See subd design. |
| `infill.go` | `Infill`, `InfillCommand` with `Resolution` and `Skin`, and `LatticeKind`: builds the lattice over the body's box plus a margin, makes it a solid by `SolidFromMesh` and intersects it with the body. See lattice design §5. |
| `lattice.go` | Public `GyroidLattice`, `SchwarzPLattice`, `DiamondLattice`, `NeoviusLattice`, `IWPLattice`, `FischerKochSLattice`, `LidinoidLattice`, `SplitPLattice` and `LatticeSpec`: gates, then `internal/lattice/` builds fresh slices for private mesh-body construction. See lattice design. |
| `internal/orthoshell/` | Grid operations and mesh admission for orthogonal polyhedra, plus straight-prism section preparation for Draft. Used by Boolean, Shell, MoveFace, Section, and Draft. See orthogonal-shell, orthogonal-move, orthogonal-section, orthogonal-boolean, and orthogonal-design B21. |
| `internal/gridshell/` | The inward shell of an axis-square Boolean result: reads the mesh as a stack of exact sections, states it as a prism, stack or BRep record and shells that. See orthogonal-design O13. |
| `internal/lattice/` | Gyroid field sampled on a grid and cut by marching tetrahedra into a closed triangle mesh. See lattice design. |
| `mesh_reduce.go` | Public `ReduceMesh`, `ReduceMeshWithin`, `CollapseMesh`, `RemeshMesh` and `MeshReduceReport`: gates, then `internal/meshreduce/` clusters vertices, collapses edges or remeshes and `NewMeshBody` reads the result. See mesh-import design §9, §12, §13 and §14. |
| `internal/meshreduce/` | Vertex-clustering reduction of an indexed triangle mesh. See mesh-import design §9. |
| `internal/cellkey/` | Index of the cubic cell that holds a point. Used by mesh reduction and the mesh weld. |
| `internal/meshrepair/` | Weld, degenerate-triangle drop, the split beside flat triangles, shell orientation and boundary-loop fill of an indexed triangle mesh. See mesh-import design §7. |
| `internal/meshparse/` | STL, OBJ and 3MF parsing into welded vertices and triangles, with size limits. See mesh-import design. |
| `internal/meshbody/` | Exact edge classification, shell count and shell representatives, signed volume and area interval of an imported mesh, and the slices a read mesh keeps. See mesh-import design. |
| `export/` | STL, OBJ, 3MF, glTF, PNG, DXF and AP214 writers, and mesh writers for a `MeshBody`. See `agent-docs/step-export-design.md`, `agent-docs/format-io-design.md`, `agent-docs/format-io-design.md`, `agent-docs/png-export-design.md`, `agent-docs/dxf-export-design.md`. |
| `export/block_writer.go` | Gathers the STL, OBJ and glTF writers' output into 32 KiB blocks and keeps the caller writer's first error. See format-io design, STL and OBJ export. |
| `internal/meshslice/` | Cuts a triangle mesh into closed outlines, computes exact cut readings and rational frame cuts, and groups loops into regions. See section-outline design §7, §8. |
| `internal/outlineclear/` | Least distance between the material regions of two sets of closed plane polylines: bounding-box trees, crossing and containment tests. See section-outline design §5. |
| `internal/drawing/` | Feature-edge projection of a mesh with depth-buffer hidden-line runs, and the even-odd hatch of a section, for `export.DXF` and `export.DXFSection`; plain millimetre data. See dxf-export design. |
| `internal/closedstep/` | Bridges authenticated complete-surface data to the STEP writer. |
| `internal/facedeparture/` | The hook through which `export`'s STEP writer reads how far a face, its edges and its vertices are proven to lie from the surface a file states. See step-export design. |
| `internal/heldproof/` | Hooks through which `parts` and `dynamics` ask whether a body's held checks have passed, and callers with a context read its surface. See verification design. |
| `internal/raster/` | Orthographic flat-shaded triangle rasterizer, projection and depth buffer, for `export.PNG` and `export.DXF`; plain millimetre data. See png-export design. |
| `linkage/` | The generic linkage model, its loop and drive solver, and the linkage and joint-box checks over the motion engine. `decad` aliases it. See `agent-docs/linkage-check-design.md`. |
| `report/` | Result vocabulary generic over body, face, edge and vertex references: measurements, outcome enums, contact, sweep and Verify records. `decad` aliases it. See api-design §6.4. |

### Repository

| Path | Responsibility |
|---|---|
| `examples/` | Executable Go examples with verified output. Thread forms and lead-ins use separate packages under `thread/`. See testing guidance. |
| `examples/operation_diagnostics_example_test.go` | Builds an exact body, reads its empty warning list, and branches on a wrapped selection diagnostic. See operation-diagnostics-design. |
| `dynamics/` | Rigid-body worlds and their scheduled step. See `agent-docs/multibody-dynamics-design.md`. |
| `parts/` | Parts and joints of one document: exploded view with guide lines and, for a thin derived explode, the layer spread (`explode_spread.go`), connection diagram and part views. See `agent-docs/parts-design.md`. |
| `apitest/` | Tests of the exported API alone. See `apitest/doc.go`. |
| `decadtest/` | Test helpers for body readings and verification. See `decadtest/doc.go`. |
| `_lookup/` | Generates the layout lookup index. See `agent-docs/lookup-index.md`. |
| `step_closed_surface.go` | Authenticates complete Revolve surfaces for the STEP writer through the internal bridge. |
| `reader_install.go` | Installs internal readers for face departure, body payload class and held-check answers. See STEP export, body wire and verification designs. |
| `_gallery/` | Nested module for README images, landing and linkage clips, dynamics scenes; excludes SolidLens. See `main.go`. |
| `_testselect/` | Nested module running the tests a change needs, locally and in PR CI. See `main.go`. |
| `_shardgen/` | Nested module packing root and `apitest` tests into race shards. See `main.go`. |
| `_proofs/` | Nested Lake project and Go module: Lean proofs, `trace.json`, trace checker. See `agent-docs/proofs-design.md`. |
| `.github/workflows/proofs.yml` | Path-filtered Lean build, axiom audit and trace check. See `agent-docs/proofs-design.md`. |
| `.github/workflows/` | `ci.yml`: lint, tests, tidy, vulnerability; `nightly-platforms.yml`: Windows, macOS; `docs.yml`: daily `docs/reference/` refresh; `focused-go-test.yml`: one capped test; `refresh-gallery-images.yml`: gallery images; `codeql.yml`: CodeQL; `test-shards*.txt`: race shards. |
| `docs/reference/` | Generated package reference. Regenerate with `docgen --out docs/reference` (github.com/lestrrat-go/docgen); `.github/workflows/docs.yml` refreshes it daily. NEVER edit by hand. |
