# decad file layout: Stitch packages

Internal packages for Stitch and Unstitch assembly, bounds and mass.
The rules for rows live in `agent-docs/layout.md`.

## Layout

### Internal packages

| Path | Responsibility |
|---|---|
| `internal/stitchweld/` | Stitch vertex and edge welding, topology and closure checks. See surface §6.2–6.4. |
| `internal/stitchbounds/` | Bounded component separation, vertex-bound summaries, and unstitch placement boxes. See surface §6.2–6.4. |
| `internal/stitchflux/` | Stitch exact revolve tag admission, face flux and mass proofs. See surface §6.4. |
| `internal/stitchrecord/` | Stitch/Unstitch payloads and node builders, weld/topology/flux proofs, one-face copies, and sibling-revolve source identity for tessellation. Root aliases its payloads. See surface §6, §10 and evaluator §8. |
| `internal/stitchtess/` | Restates Stitch's held planar triangles and admitted Revolve-backed curved sheets as mesh nodes, and yields a stitched body's vertex bounds. See tessellation §2 and surface §10. |
