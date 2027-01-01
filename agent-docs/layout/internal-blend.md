# decad file layout: edge-blend internal packages

Internal packages of the edge blends that rewrite a mesh Boolean result, the interval arithmetic of
their proofs, the proof of a blend on a displaced outline, and the cap-edge bands.
The rules for rows live in `agent-docs/layout.md`.

## Layout

### Internal packages

| Path | Responsibility |
|---|---|
| `internal/loopmotion/` | Proves that a complete-loop blend keeps its faces when the recorded outline stands within a known distance of the true one, and bounds how far it moves. See loop-fillet §5.11. |
| `internal/obliqueboss/` | Recognizes a complete oblique boss junction, admits its junction fillet and builds the mesh with its boundary, volume and area proofs. See oblique-boss-fillet design. |
| `internal/retainedblend/` | Admits Table RR edges including sphere chains, retained tangent chains, and open rectangular roots. Rewrites the held mesh and bounds area and volume change. See retained-edge-blend and retained-modify-reach designs. |
| `internal/saddlecanal/` | Rolling-ball geometry and interval cell proofs for a cross-bore saddle and an exterior collar. Samples, clips and assembles the collar against its source rim. See retained-edge-blend §4.10 and §4.10a. |
| `internal/intervaljet/` | Outward-rounded float intervals with first- and second-order jets in two parameters, for the interval cell proofs of rolling-ball pipes. See retained-edge-blend §4.10. |
| `internal/spherepipe/` | The pipes of a concave fillet chain on a retained sphere: plane-, cylinder- and sphere-wall members, line and circle junctions, rows, stations, the interval cell proofs, band areas, side margins, end columns, and bridged corners. See retained-edge-blend §4.11. |
| `internal/capcontour/` | Cap contour displacement, shell offset intervals, and edge and arc bounds. See modify-reach §8.3-§8.4. |
| `internal/capband/` | Cap-band loop walks, offset joins, contour, loop boundary, patch, locus, volume, first-moment and centroid bounds, cap-loop chamfer refusals, and the occupied-volume admission with its near-tangent and off-radius restatement terms. See modify-reach §8.3–§8.4 and tessellation-reach §7, §7.1. |
| `internal/filletband/` | Loop-fillet closed forms, reference-frame band mass, the near-tangent (LF5′) corner allowances, and the LF9′ pole corners, each read once per fillet. See loop-fillet §5, §5.5, §5.10. |
