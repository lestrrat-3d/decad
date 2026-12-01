# decad file layout: edge-blend internal packages

Internal packages of the edge blends that rewrite a mesh Boolean result, and the interval arithmetic of their proofs.
The rules for rows live in `agent-docs/layout.md`.

## Layout

### Internal packages

| Path | Responsibility |
|---|---|
| `internal/obliqueboss/` | Recognizes a complete oblique boss junction, admits its junction fillet and builds the mesh with its boundary, volume and area proofs. See oblique-boss-fillet design. |
| `internal/retainedblend/` | Admits Table RR edges (plane-sphere arcs, sphere chains) and retained tangent chains, rewrites the held mesh into the blend, cuts or fillets an R7 saddle, refuses a strip that meets another facet, and bounds the area and volume change. See retained-edge-blend and retained-modify-reach designs. |
| `internal/saddlecanal/` | The rolling-ball fillet of a saddle in the cross-bore pose, the ball inside or outside the larger cylinder: existence, rows, points and the interval cell proofs on `internal/intervaljet`. See retained-edge-blend §4.10. |
| `internal/intervaljet/` | Outward-rounded float intervals with first- and second-order jets in two parameters, for the interval cell proofs of rolling-ball pipes. See retained-edge-blend §4.10. |
| `internal/spherepipe/` | The pipes of a concave fillet chain on a retained sphere: members, junctions, rows, stations, the interval cell proofs, band areas, side margins and end columns. For a bridged corner (a corner sphere buried under a flat tangent to it at its pole) it also holds the junction at the pole, the clearance and cap-burial proofs, the sphere-base and seam circles, and the closed-form cap and flat-corner areas. See retained-edge-blend §4.11. |
