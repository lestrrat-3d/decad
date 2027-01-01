# decad file layout: verification, surveys and observability

Verification, survey and check files, the wall, undercut and concave-radius survey packages, and the operation
history and diagnostics internals. The rules for rows live in `agent-docs/layout.md`.

## Layout

### Verification and surveys

| Path | Responsibility |
|---|---|
| `verify.go` | Public verification option tiers and the `Document.Verify` gate: it runs `internal/verifyrun/` and lifts its report to handles. See verification §1–§3. |
| `report.go` | Public verdict and diagnostic enums, diagnostic and pair result types, and private report adapters. |
| `verify_result.go` | Public survey outcome enums, reports, requests, bounded readings and survey results. |
| `internal/clearance/pairkernel/` | The pair kernel over topology nodes: `Pair`, `SheetSolid`, axis-aligned box pairs, the per-call carrier `Cache`, carrier models, the cell walk, the body and pair gate diameters, and the planar disjoint enclosure. See clearance §1–§7 and verification §3. |
| `contact_pair.go` | Pair gates, public contact report aliases of `report/`, the proof-only separation query, the lift from the node report to the handle report, the bit-exact pair report memo key and cap, and the `internal/contactpair/` call. See contact-geometry §1 and §6. |
| `internal/planarpose/pose.go` | Planar admission, snapshots and convexity cache, and the held prism admission for pairs the exact paths leave undecided; publication through `internal/planarband/`. See multibody §9–§10. |
| `point_containment.go` | Public point location through the exact prism record, Boolean history or a verified mesh, and body/face distance and closest point through verified meshes. See point-containment design. |
| `motion.go` / `motion_verify.go` | Public motion inputs and options, the report aliases of `report/`, and the `VerifyMotion` gate over `internal/motionengine/`. See motion-check §2–§6. |
| `linkage.go` | The linkage aliases of `linkage/`, the `VerifyLinkage` and `VerifyJointBox` gates, and `WithCellBudget`. See linkage design. |
| `contact_sweep.go` | `SweepPair` gates, the sweep hooks over `ContactPair`, the lift of the node report to handles, and the report, request, outcome and track aliases of `report/`. See contact-sweep §7. |
| `swept_box.go` | Whole-path box. See multibody §4.2. |

### Internal packages

| Path | Responsibility |
|---|---|
| `internal/capblendsurvey/` | Cap-blend and Draft undercut readers, patch normal ranges, and cap-blend concave-radius reading. See modify-reach Table DX and draft DD7. |
| `internal/analyticundercut/` | Maps prism, revolve and cup records to their own-step faces and decides their undercut surveys. See verification §6. |
| `internal/survey2d/` | 2D disks, prism readers, walks, corner loops, Bézier carriers. See verification §6. |
| `internal/revolvesurvey/` | Revolve wall, undercut and concave-radius readers. See verification §6. |
| `internal/wallsurvey/` | Prism and revolve wall record preparation and bounded readings. See verification §6. |
| `internal/revolveclearance/` | Revolve meridian conversion and analytic clearance carrier construction with displacement bounds, and the carriers of a prism with turned holes and bosses. See clearance §2. |
| `internal/radiussurvey/` | Prism, revolve, cup, BRep, Sweep and holed-prism concave-radius readings. See verification §6. |
| `internal/meshthick/` | Ray-cast wall thickness and pull undercuts of a closed triangle mesh through a bounding-volume tree. See mesh-wall-survey design. |
| `internal/gaptol/` | The gap tolerance a root operation puts on its context, and the default. See gap-tolerance §1. |
| `internal/chaintol/` | The chain tolerance carried by Boolean evaluation contexts. See operation-diagnostics-design. |
| `internal/rimsplit/` | The rim split choice carried by Boolean evaluation contexts. See faceted-vertex-bounds §3.7. |
| `internal/opdiagnostic/` | Bounded plain-data summaries and aggregation for accepted Boolean and Stitch adjustments. See operation-diagnostics-design. |
| `internal/opcommand/` | `State` (consumed-once flag and first recorded fault) and `Slot` (a method's value and its validation error). See command-api-design §14. |
| `internal/boolchain/` | Flattens a refused two-body Boolean over mesh Boolean results into source-body literals and runs the regrouped plan or the rim-split rebuild; `Expandable` also gates point location through history. See boolean-chain-regroup-design. |
| `internal/jointinfer/` | Matches cylinder and plane face records of two parts into pin-in-bore, pin-in-slot and face-contact joints. See parts design §7.1. |
| `internal/jointcheck/` | Box gaps, interval verdicts, line offsets and the overlap witness of two planar faces for the structural joint check. See parts design §7.2. |
| `internal/explodeplan/` | Breadth-first walk of a joint graph from a ground part, with box travels and offsets for an exploded view, and the layer spread of a derived explode (`spread.go`: coaxial test, stacks, steps, settle); plain millimetre boxes. See parts design §5, §5.9 and §5.10. |
| `internal/explodeblock/` | Projection of a tessellation along a direction, the pairwise blocking test with `Mesh.Bound` rules (blocked, free, undecided, with a witness), translated-copy grouping, candidate directions, the triangle grid and the blocking table. See parts design §5.7. |
| `internal/explodeorder/` | Removal-order search over per-direction blocker lists: rounds of free parts, strongly connected components leaving as rigid groups, order and direction constraints, no-free-direction and conflict errors; plain part indices. See parts design §5.8. |
| `internal/pathsample/` | Equal-arc-length points along a path of lines and circular arcs. See path-pattern. |
