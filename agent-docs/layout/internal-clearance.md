# Decad internal clearance layout

## Layout

| Path | Responsibility |
|---|---|
| `internal/clearance/` | Clearance geometry, edge carriers, shell witnesses and cell sums. See clearance design. |
| `internal/clearance/facepair/` | Face-pair cells. See clearance §4 and clearance-band §4–§5. |
| `internal/clearance/curvecells/` | Face-edge and edge-edge cells. See clearance §4 and clearance-band §4–§5. |
| `internal/clearance/contactpoint/` | Exact point shared by two carrier faces, for a gap of zero. See clearance §6.1. |
| `internal/clearance/tier/` | Vertex cells. See clearance §3. |
| `internal/clearance/ruling/` | Exact cylinder ruling certificates. See clearance §6. |
| `internal/clearance/spine/` | Point, line and circle spine cell pairs. See clearance §4. |
