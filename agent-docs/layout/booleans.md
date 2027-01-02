# decad file layout: Booleans and modify

Boolean files and modify operations. The rules for rows live in `agent-docs/layout.md`.

## Layout

| Path | Responsibility |
|---|---|
| `boolean.go` | Public `Union`/`Cut`/`Intersect` commands and their `Do` over `union`/`cut`/`intersect`, error mapping, scale-source marking, and the mesh Boolean over two bodies (`internal/booleaneval`). Routes: `internal/booleandispatch`, `internal/massdispatch`. See evaluator §9, operation-history-design. |
| `boolean_group_blind.go` | Binds root history and handles for bounded blind group Cuts and commits their result. `internal/prismboolean` owns cap selection and geometry proofs. See prism-boolean design. |
| `boolean_group_cache.go` | Replays and compares a cached blind Cut mesh before returning it. See tessellation design. |
| `boolean_group_history.go` | Authenticates ordered public source bodies for a prism group Union; `internal/prismboolean` replays their region and cap proofs. |
| `boolean_group_tessellate.go` | Replays a blind group Cut mesh and verifies its source history. See tessellation design. |
| `boolean_many.go` | Validates and commits multi-body Union through `internal/unionmany`, prism pair chains, and the two-at-a-time fold no certified route takes. See API §8, prism-boolean §4.6–§4.7, union-fold design. |
| `union_fold_journal.go` | Stages a many-body Union fold's live bodies, history and container changes before publication. See prism-boolean design Part U. |
| `internal/unionmany/` | Orders certified many-operand Union routes and fallback prism pair chains, joined in halves where they can be, over nodes. See prism-boolean §4.6–§4.8, axial-section-boolean, loft-cylinder-boolean, loft-mirror-boolean, prism-pattern-union and revolve-loft-sector designs. |
| `internal/flushface/` | Decides whether two coplanar held outlines keep their arrangement under their vertex bounds: padded box clearance, exact distances, robust crossings and crossing circle intervals with their zones. See flush-contact design §4.4 and §4.4.1. Also outlines on one cone. |
| `internal/facetproof/` | Faceted shell audits, placement, similarity, sector separation, seams, angular gaps, centroid slack. See evaluator §9. |
| `internal/heldmass/` | Volume and centroid of a Boolean, blend, placement or scale, and the area of a Cut or Union, from its source bodies' own readings. See evaluator §9, "Mass from the operands" and "Area from the operands". |
| `internal/facetedrecord/` | Faceted payloads, source records, bounds, placement, mesh and exact-copy moments. Root aliases its records. See evaluator §8 and contained-cut-moments-design. |
| `internal/facemerge/` | Relabels a mesh Boolean result's source groups so adjacent exactly coplanar same-facing faces of the two operands become one face. See union-face-merge design §4. |
| `boolean_regroup.go` | Root history, handle, error and commit adapters for chain regroup, rim-split and shifted-Union rebuilds and paired Cut continuation. `internal/booleandispatch` owns the private node plan. See boolean-chain-regroup-design. |
| `boolean_rewall.go` | Root adapter that rebuilds a coarse Boolean operand finer after a chain-depth refusal. Root owns the history, handles and checks it reads. See faceted-vertex-bounds-design §5. |
| `bored_record.go` | Root adapter that chooses what a Boolean reads of a bore past its tool's ends: the kept mesh, or the record for a turned cut on its axis. It reads the private mesh of a body. See coplanar-contact §29.18. |
| `body_digest.go` | Public `Digest`, `Body.Digest` and `Document.PairDigest`: the skip, refuse and id-field lists and the document side tables handed to `internal/statedigest`. See body-digest-design. |
| `intersection_volume.go` | `Document.IntersectionVolume`: the read-only `Intersect` query, built on `buildBoolean` with no commit; crossing balls go to `internal/spherelens`. See API §8. |
| `surface_trim.go` | `TrimCommand`, `ExtendCommand` and `SplitCommand` over `trim`, `extend` and `split`: entry checks and commits; `internal/surfacetrim/` builds them. See surface-intersection §2–§3. |
| `point_plane_scale.go` | The `ScaledAt` command: resolves the similarity source by payload kind and commits the image; facetedrecord.ScaleImage admits and scales it. See loft-point design and evaluator §8. |
| `exact_scale.go` | Builds the `ScaledAt` image as a prism or BRep record and carries the source face roles. See evaluator design "Exact record". |
| `prism_scale.go` | Admits prism and full-Revolve certified similarity sources and transfers their face roles. See evaluator §8. |
| `stack_brep_scale.go` | Admits solid stacks, and solid BReps with no blend face or band, for certified similarity. See evaluator §8. |
| `point_cap_extremes.go` | Resolves Split cap faces and selects the ends using facetedrecord's centroid-order proof. See loft-point design. |
| `internal/lyingpair/` | Answers a Boolean of two parts that lie apart, one in the other (also with a flat side in its face), or are the same solid with one part's own record, and a Union that puts a Cut's tool back. See prism-boolean Part L. |
| `internal/apartrecord/` | The record of solids proven apart: a `Union` keeps each one's own record, and a `Cut` or `Intersect` runs on one solid at a time. See prism-boolean Part L §4. |
| `internal/boolupstream/` | Attributes an analytic Boolean result's faces to the operand face each lies inside, caps by exact plane, others by surface and outline, in `Upstream`. `AttachWhole` names a stack that replaces joins, `AttachKept` an operand kept whole. Hands on blend rounding (evaluator §6). See prism-boolean §11. |
| `internal/capplane/` | Reads a `CapRecord` plane, a sweep axis and plane identity as exact rationals for Loft cap levels and Boolean attribution. See prism-boolean §11, loft §18. |
| `union_refined.go` | `Union(...).RefineTo` implementation: builds a straight-bevel sector join of a blank and its teeth once, at the refinement bound, or refuses before building. See body-refine §7.1. |
| `refine.go` | Public `Refine` command and its `refine` implementation: re-certifies a held mesh Boolean result under a surface bound; it unwraps the faceted payload, whose `RefinedSurfaceBounds` (`internal/facetedrecord`) runs the `internal/occupancy` certificate. See body-refine §7. |
| `internal/occupancyleaf/` | Reads a Boolean operand payload (circle prism, coaxial stack, recorded Union result) as an occupancy record. See body-refine §4, §6. |

### Modify

| Path | Responsibility |
|---|---|
| `fillet.go` | `Fillet` and `FilletCommand`: the `TangentChain` method, selector and thickness gates, then `internal/brepmodify/` builds the fillet. See modify §6. |
| `run_chamfer.go` | The adapter from `Chamfer` to `internal/runchamfer/`: identities, the kept cutter recipe and the readers that take its mesh. See modify-reach §8.3.5. |
| `chamfer.go` | `Chamfer` and `ChamferCommand`: method, selector, chain, reference and setback gates, then `internal/brepmodify/`. See modify §7, modify-reach §8.3.2–§8.3.3, retained-modify-reach §15b. |
| `rim_extension.go` | Publishes a straight Chamfer ending on a tangent cylindrical support. See modify design. |
| `rim_extension_history.go` | Binds held faces to their original extrusions and ruled cutting tool for a straight Chamfer. See modify design. |
| `rim_outer_native.go` | Binds the terminal profile arc on the original flange when the cap joins a concentric cone heel. |
| `rim_outer.go` | Binds a circular pad and its earlier cone to a stopped flange shoulder before publication. |
| `native_cheek_band.go` | Registers the held arc strip and checks the surviving native face boundary. |
| `native_cheek_contact_bounds.go` | Bounds the whole Loft tool and selects the native arc for a local Cut contact. |
| `native_cheek_cut.go` | Replays the aligned pad and Cut inputs for a cylindrical contact proof. |
| `native_rim_aligned.go` | Checks the cheek faces along the lower edge of a pad chamfer. |
| `native_rim_annulus.go` | Verifies the full cap and cylindrical band of a native pad on later edited stock. |
| `native_rim_chamfer.go` | Authenticates the retained cylinder, Boolean history, and stock clearance for a circular chamfer. |
| `native_rim_surface.go` | Builds the finite chamfer band and verifies the edited shell before publication. |
| `native_rim_chart.go` | Checks angular coverage, orientation, and the cone approximation bound. |
| `chamfer_wedges.go` | `chamferByWedges`: several convex edges of an axis-square mesh solid that share corners, chamfered as the solid less each edge's wedge, with the fit check on the grid. See orthogonal Boolean B17. |
| `fillet_chord.go` | Public `FilletChord` and `FilletChordCommand`: reads the chord, gates each edge as right-angled, then calls the `Fillet` implementation with the radius. See fillet-chord design. |
| `edge_dihedral.go` | `Edge.planarDihedral`, the angle across the corner of a convex or concave planar edge that `ChamferAngle` and `FilletChord` share. |
| `chamfer_angle.go` | Public `ChamferAngle` and `ChamferAngleCommand`: reads the angle, gates each edge as right-angled, then calls the `Chamfer` implementation with the second setback. See chamfer-angle design. |
| `modify_options.go` | The `TangentChain` and `Asymmetric` settings the Fillet and Chamfer commands share, and asymmetric reference resolution (SX3). See modify-reach §2, §6. |
| `move_face.go` | Public `MoveFace` and `MoveFaceCommand`: gates on a faceted receiver and one selected face, then `internal/orthoshell/` presses the face and `solidFromMeshBody` makes the result. See orthogonal-move design. |
| `quarter_turn.go` | The `QuarterTurn` command: exact quarter turns of a faceted solid about a world axis by exchanging coordinates, each sum proved exact. See orthogonal-boolean design B10. |
| `boolean_orthogonal.go` | Pair handle and result adapters for `internal/booleandispatch`; many-body admission and `internal/orthoshell/` grid assembly. See orthogonal-boolean design. |
| `shell_orthogonal.go` | The orthogonal-polyhedron route of `Shell`: gates on a faceted receiver, hands an inward Boolean result to `internal/gridshell/`, then `internal/orthoshell/` builds the walls and `solidFromMeshBody` makes them the result. See orthogonal-shell design. |
| `shell.go` | Public `ShellSense`, `Shell`, `ShellCommand`, `ShellClosed`, `ShellClosedCommand` and the `Sense` and `FaceThickness` settings both commands share: method values, selector and thickness gates, then `internal/brepmodify/` builds the shell. Also `shellTol`. See modify §7–§9 and Table R. |
| `shell_history.go` | Root adapter of the bored-box closed shell: reads the operation history, mints private identities and commits. `internal/boreshell` owns the route. See modify design Part S. |
| `internal/cavityrecord/` | A solid cut strictly inside another (a prism in a ring torus or ball, a ring torus in a cylinder or a straight-walled turned solid), kept as both records: exact clearance, build and placement. See prism-boolean Part N. |
| `internal/boreshell/` | Closed inward shell of a box with cylinders cut through it, rebuilt from the Cut history: exact admission, the shrunk box and widened tools, the private Booleans and `cavity(k)` roles. See modify design Part S. |
| `brep_modify.go` | The prism cap faces a modify op classifies against, the modify commit, and the conversions to `internal/brepmodify/`, which owns the brep and stacked receiver routes. See brep-modify. |
| `brep_modify_partial.go` | `TangentChain`'s public handles, selectors and refusals over `internal/tangentchain/`. See modify-reach §5. |
