# decad file layout: internal revolve and sweep packages

Internal packages for Revolve, Sweep, and coil geometry and records, and for pair-sweep paths.
The rules for rows live in `agent-docs/layout.md`.

## Layout

### Internal packages

| Path | Responsibility |
|---|---|
| `internal/sweeppath/` | Pair paths, validation, rounded poses, motion travel bounds, and the node's checked rotational radius reader. |
| `internal/planarsweep/` | Prepared sweep body paths (ideal pose, point deviation, rounded box, corner spans and their memo), support-plane records, motion, vertex rates and depth bounds, and the §10.2–§10.4 departure, band, track and rolling certificates with their replay checks. See contact-sweep §3, §7 and multibody §10. |
| `internal/sweepdeparture/` | Exact source-box departure proofs. See multibody §10.2. |
| `internal/sweepmemo/` | Sweep path memo tables, pose bits, corner spans and hull gaps. See contact-sweep §6–§7. |
| `internal/sweepreplay/` | Replay fraction keys, pose memo values and outcome coverage checks. See contact-sweep §6–§7. |
| `internal/coneaxis/` | Exact axis vector of a Revolve about a coordinate-plane line, the frame and axis predicates, A-scaled readings, their millimetre conversions, the exact triangle clearance and the recorded `AxisVec`. See revolve-axis §3, §9.5. |
| `internal/revolveaxis/` | Axis frames, walks, side/contact gates, snap and section charges, extent readings, the simple-revolution radial proof, and wall and cap denotations. See evaluator §6. |
| `internal/revolveshell/` | Shells a Revolve; surveys shell walls; certifies Revolve sections and trimmed sectors; routes the Revolve/point-Loft sector Unions; builds and audits their joins; admits their cylinder and trim Cuts. See modify-reach §9.3, revolve-loft-sector, revolve-axis. |
| `internal/revolveloftfaces/` | Builds LoftFaces bodies and authenticates their cap sections (`Collect`); certifies sources and Revolve contacts; builds seams, strips, the audited blank-shell mesh with its rays and labels, and vertical-trace paths. See loft-face-sections and revolve-loft-contact-graph. |
| `internal/loftfacestrim/` | Certifies the one-use LoftFaces toe Cut to heel Intersect cone continuation: toe record, heel Boolean and the tangent heel's extended tooth operand. See loft-face-sections design. |
| `internal/revolvemass/` | Revolve moments and centroid bounds. |
| `internal/revolveangle/` | Exact angle denotations and certified sweep extremes. See evaluator §6 and sweep §3. |
| `internal/spherelens/` | Closed-form enclosure of the volume two crossing balls share. See sphere-lens-design. |
| `internal/equalbars/` | The meshes of the union or common part of two crossing round bars of one radius and of bored tees of one radius, with their bounds. See equal-bars-design. |
| `internal/slantend/` | The slanted end of a sweep as one linear level over the section: levels, extremes, edge lengths, wall areas, volume and moments over lines and arcs, and their placed readings. See orthogonal Boolean B22. |
| `internal/slantprism/` | The record, build and placement of an extrude with a slanted cap. See orthogonal Boolean B22. |
| `internal/slantstop/` | Reads a flat face as the slanted end of a sweep: its exact plane, its outline, and whether it holds a profile. See orthogonal Boolean B22. |
| `internal/slanttess/` | The mesh of an extrude with a slanted cap. See orthogonal Boolean B22. |
| `internal/tiltedcut/` | Volume, area, centroid and mesh of a prism cut by one tilted plane. See prism-boolean Part T. |
| `internal/sweeparc/` | Exact circle carriers, rational vectors, axis lines, plane gates, angle bounds and the rounding allowance of a stated circle. See sweep §3, §3.6. |
| `internal/sweepinput/` | Recorded Sweep `Path`, exact path records, tangent gates, path validation, recorded section gates and closed-path class gates. See sweep §3, §5, §15.4. |
| `internal/sweepmitre/` | The mitred sweep payload and its builder over nodes: profile gates, exact sections, placement, rounding, triangle assembly, Table BM topology and measurements. See sweep §16, evaluator §8. |
| `internal/sweeprecord/` | Sweep records, spans, node builders, chain reductions, `AxialCut` (sweep §19), `BlendEndRims` (sweep §20), `RingWall` (modify §8), joint gaps (`Payload.Joints`) and rounded path tangents (`BuildRounded`, `OffPath`). Root `sweepPayload` aliases it. See sweep §3, §15, evaluator §8. |
| `internal/sweepbuild/` | Dispatches profile-fed and chain-fed Sweep builds over nodes. See sweep design. |
| `internal/helicalpath/` | Records the exact inputs, bounded stations, and tangent extensions for a helical Sweep path. See sweep §18. |
| `internal/helicalsweep/` | Builds and certifies the centered round-section Sweep over a helical span and its tangent extensions. See sweep §18. |
| `internal/coil/` | Coil magnitude, profile side and pitch gates, preflight gates, stations and their split runs, axis coordinates, moments and closed forms. See helix §4, §5, §7. |
| `internal/threadplan/` | Thread groove polygons, coil turns, and profile-based helix sampling density and split runs from plain millimetre data. See thread design. |
| `internal/screwshell/` | The threaded wall built directly on the true groove surface: stations, facets, rounded-up bounds, and how far corners may move before facets touch. See thread-surface design. |
| `internal/threadpart/` | A directly built thread on a circular wall: section test, parts read as a prism or stack (turned tube, moved head), shoulders, plate, strips, blind floor, counterbore, record and bounds. See thread-surface §3 to §6. |
| `internal/cutshape/` | Rules for a body with two shapes: the cell that builds the cut once, face matching, the names a contact or sweep report takes from one shape to the other, the room and area floor of an image, the passes `Verify` runs, and when a blind pocket's record reads its cut. See thread-surface §2, §7. |
| `internal/coilshell/` | The coil payload and its builder: the held shell, topology, readings, mesh and proofs, the ring check that proves its facets apart from one ring, wall-area enclosures, exact screw surfaces and the floors under a thread cut's bounds. Root `coilPayload` aliases it. See helix §5, §7, §8, evaluator §8. |
| `internal/sweeptransport/` | Bounded rotation-minimizing endpoint frames over recorded line and arc spans, and frames along a recorded path. See sweep §3.2. |
| `internal/revolvemesh/` | Revolve rings, cells, caps, cap frames, construction and area proofs, the section proof that a full turn's facets stay apart, quarter-turn cap-rim blend stations, faceted mesh and bounds, and sector-bore cap fans, station steps and projected patches. |
| `internal/revolvecontactmemo/` | Exact keys and bounded document-owned certificates for completed Revolve facet-contact audits. See tessellation §9. |
| `internal/keptmesh/` | What a mesh leaves for its body under another placement: how far the move shifts a vertex, what that adds to areas and volume, and the facet checks proven with room for it. See tessellation §1.1. |
| `internal/revolvetess/` | Assembles Revolve and chain Sweep angular meshes over topology nodes, including station coordinates, retries, sheet and solid audits, and proof publication. See tessellation §8–§11 and sweep §15.8–§15.9. |
| `internal/revolveplan/` | Revolve and chain records, node builders, mesh walks, pair gates and complete ring proof. Root `revolvePayload` aliases its record. See evaluator §6, §8; general-boolean §3; surface-intersection §2.1; revolve-axis. |
| `internal/revolvebore/` | Gates and axial maps for a prism bore through a Revolve, the round post a `Union` stands on it, a bore off the axis, a blind pocket over a coaxial hole, and a bore whose tool runs past both ends. See coplanar-contact §29.11, §29.12, §29.15, §29.18. |
| `internal/revolveseat/` | Clips a full Revolve at a coaxial prism's cap level, admits a turned hole into a prism, clips a partial Revolve (§29.10), halves a ring torus (§29.14) and reads a chamfered round prism as a Revolve (§29.16). See coplanar-contact §29. |
| `internal/revolveboretess/` | Cap rim extraction and exact held-plane checks for Revolve bore meshes, the meshes of a prism or turned body with turned holes and bosses, of a joined pipe, of a turned part with straight holes and of one with a blind pocket, and the proof that a whole cap is clear. |
| `internal/pipejoin/` | The record of a bent round bar and the one or two straight prisms that its ends stand on or in, of a prism with several such bars, of a bore along the bar, and of its shell from below (`Line`): its admission and body. See coplanar-contact §29.7. |
| `internal/revolveinset/` | The records of a prism or turned body with turned holes, cavities and bosses, of a turned part less straight holes and of a turned body bored from its floor: cuts, joins, body and face names. See coplanar-contact §29.6, §29.8, §29.17. |
| `internal/boredshaft/` | Round bores through a shaft, turned solid or slanted plate; crossing bars joined, common or bored: records, class proofs, integrals, topology. See bored-shaft design. |
| `internal/flatshaft/` | Flats, ramps and steps on a turned shaft: the record, the class proof, integrals, inertia, edges and topology. See flat-shaft design. |
| `internal/conesection/` | The hyperbola where a plane along a cone's axis meets the cone, with its points, distances and the area beside a chord; `arclen/` encloses its length. See step-export design, Hyperbola edges. |
| `internal/conedprism/` | Cones across the flat sides of a prism, and a round solid joined through an end (`post.go`): the record, the class proof, closed-form readings, edges, topology and box. See coned-prism design. |
| `internal/crossprism/` | The common part of two hole-free extrusions whose sweeps are at right angles: admission, outline clipping, faces and edges, integrals, inertia, mesh. See cross-extrusion design. |
| `internal/crossmesh/` | Meshes straight from exact faces, with their proven bounds and held check: bored round shafts, joined bars, bored turned solids, turned shafts with flats (`flat.go`) and prisms with coned ends and joined round solids (`coned.go`). See bored-shaft §8, flat-shaft §6, coned-prism §6. |
| `internal/revolvesampling/` | Revolve meridian junctions, stations, samples and section readings. |
| `internal/revolveproof/` | Meridian envelopes, facet budgets, circular and fitted-spline meridian volume charges, cell bounds, chain-arc source density, and point-Loft sector source contacts, root, seat and exterior-path proofs. See tessellation §8–§11, sweep §15.9, revolve-loft-sector and revolve-axis. |
| `internal/compositemesh/` | Plans shared composite Sweep stations, maps reduced span rings and source roles, and assembles a transient mesh node with its numeric audits. See sweep Table D. |
| `internal/compositesweep/` | Composite Sweep limits, span assembly (cap pairing, rim sewing, cap removal), boundary and vertex-link audits, bounded and body measurements, separation, body-extent and cross-span facet audits, rim-join certificate, side-role and cap-role rewrites. See sweep §7, §9. |
