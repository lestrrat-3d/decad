# decad file layout: edge-blend internal packages

Internal packages of the edge blends that rewrite a mesh Boolean result, and the interval arithmetic of their proofs.
The rules for rows live in `agent-docs/layout.md`.

## Layout

### Internal packages

| Path | Responsibility |
|---|---|
| `internal/obliqueboss/` | Recognizes a complete oblique boss junction, admits its junction fillet and builds the mesh with its boundary, volume and area proofs. See oblique-boss-fillet design. |
| `internal/retainedblend/` | Admits Table RR edges (plane-sphere arcs, sphere-sphere rims, sphere chains with bridged corners) and retained tangent chains, rewrites the held mesh, cuts or fillets an R7 saddle, refuses a strip that meets another facet, and bounds the area and volume change. See retained-edge-blend and retained-modify-reach designs. |
| `internal/saddlecanal/` | The rolling-ball fillet of a saddle in the cross-bore pose, the ball inside or outside the larger cylinder: existence, rows, points and the interval cell proofs on `internal/intervaljet`. See retained-edge-blend §4.10. |
| `internal/intervaljet/` | Outward-rounded float intervals with first- and second-order jets in two parameters, for the interval cell proofs of rolling-ball pipes. See retained-edge-blend §4.10. |
| `internal/spherepipe/` | The pipes of a concave fillet chain on a retained sphere: members, junctions, rows, stations, the interval cell proofs, band areas, side margins, end columns, and the pole junctions, burial proofs, circles and closed-form areas of bridged corners. See retained-edge-blend §4.11. |
