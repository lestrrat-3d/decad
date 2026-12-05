# Mesh facet print reading

## Facet reading API

```go
type FacetPrintRequest struct {
    BedHeightTolerance units.Value // Length, finite and nonnegative
    DownwardRatioSquared units.Value // Dimensionless, finite, in [0, 1]
}
type FacetPrintReading struct {
    BedHeightTolerance units.Value
    DownwardRatioSquared units.Value
    MeshBound units.Value // Length, copied from the input mesh
    MeshNearBedArea Measurement // Area
    MeshSteepFacetArea Measurement // Area
    MeshMaxDownwardRatio Measurement // Dimensionless
}
func (m *Mesh) FacetPrintReading(ctx context.Context, req FacetPrintRequest) (FacetPrintReading, error)
```

The mesh is already in the print pose with +Z up. Take the minimum Z over vertices referenced by at least one facet;
unused vertices have no effect. A facet is near bed when all three vertices are at or below that minimum plus
`BedHeightTolerance`. `MeshNearBedArea` sums their complete facet areas. For every other facet with winding normal
`n.z < 0`, include its full area in `MeshSteepFacetArea` exactly when `n.z²/(n·n)` is strictly greater than
`DownwardRatioSquared`. `MeshMaxDownwardRatio` is the maximum `-n.z/|n|` over those same non-bed downward facets, or
zero if none. The latter's inverse sine is the angle between a facet's plane and vertical. A horizontal downward facet
has ratio 1 and angle 90 degrees. A threshold of 0.5 selects angles strictly over 45 degrees. The band and threshold
classify whole facets, so changing pose, mesh, triangulation, or tolerance can change the result discontinuously. This
is a near-bed facet metric, not the true-body pointwise height-band area, not a physical bed contact guarantee and
not a support simulation. All three `Measurement` bounds enclose only the specified quantities of the stored mesh.
The separate `MeshBound` is positional and is not included in these bounds.

Admit a mesh only when `BoundaryVerified()` is true. This is a checkable published invariant: the payload's boundary
audits ran, including its facet-contact audit where present. Do not infer a requested verification level from it. The
volume flag has no role in admission; both true/false combinations of `VolumeVerified()` with boundary true are tested.
A solid's winding points outward. A sheet's winding uses its positive side, so its result is a side-dependent reading
of that oriented sheet, not an outward-solid claim. Test one solid and one sheet. A boundary-false mesh is
`ErrUnsupported`; changing only verification level may make it admissible.

A nil receiver or context, an empty triangle list, invalid index, nonfinite coordinate or an exactly degenerate
triangle returns `ErrDegenerate`; do not access an invalid index. A kind mismatch returns `ErrUnitKind`; a nonfinite
request or unrepresentable result returns `ErrNotFinite`; a negative band returns `ErrNegativeMagnitude`; a threshold
outside [0,1] returns `ErrDegenerate`. More than 65,536 facets returns a dedicated `*FacetPrintLimitError` containing
`Count` and `Limit`, wrapping `ErrUnsupported`, with no partial result. It is actionable by using fewer facets, or by
requesting a future larger-work-budget API. Check the limit before traversal. Context cancellation is returned
unchanged, checked before the first scan and at least once per 64 facets in each pass. Never call this method with a
typed-nil context.

## Enclosure algorithm

All finite binary64 coordinates and input base values denote exact rationals for this reading. Find the minimum and
perform band comparisons with exact rationals, including equality. Form each cross product exactly. A positive-area
facet is down iff `n.z < 0`. Compare `n.z² > q(n·n)` exactly, so a facet at the threshold is excluded, including 0 and
1. Face-area values are `sqrt(n·n)/2` and ratios are `sqrt(n.z²/(n·n))`.

For any nonnegative rational `a/b`, let `N = floor((a << 256)/b)` and `L = isqrt(N)`. The lower endpoint is
`L * 2^-128`. If `(L*L)*b == a*2^256`, the upper endpoint equals the lower endpoint; otherwise it is
`(L+1)*2^-128`. The integer comparison handles perfect squares and the division remainder. Sum area endpoints
exactly and take the maximum of all ratio lower endpoints and all ratio upper endpoints. The output interval encloses
the metric. Form a finite binary64 midpoint and upward-round the greater distance to the endpoints, including
subnormal rounding, outward conversion to the units base representation and overflow. A result is `Exact` only when a
singleton interval's value is exactly representable after conversion; its bound is zero. Otherwise it is `Approximate`
with a nonzero outward bound. Return `ErrNotFinite` if no finite value and bound enclose the interval. The 2^-128
absolute square-root step can dwarf tiny nonzero areas or ratios; it is stated accuracy, not a relative-error guarantee.
With 65,536 triangles the area enclosure width from root discretization is at most 65,536 * 2^-128 mm² before final
output rounding; the maximum ratio width is at most 2^-128 before rounding. Tests cover smaller nonzero values and
underflow without rounding an interval inward.

Implement the exact kernel in `internal/printfacet` on plain coordinates, index triples and request scalars. A thin
root adapter needs private `Mesh.n.Vertices`, `Triangles`, `BoundaryOK` and `Bound`, validates units and lifts results.
The design applies to all verified, finite meshes independent of construction. Update `agent-docs/api-design.md`, this
owning design and `agent-docs/layout/` before implementation; add public reference entries to both `docs/api.md` and
`docs/data-structures.md`. Add meaningful independent-oracle tests for exact square roots, irrational roots,
perfect-square division remainder, threshold equality and neighboring floats, band equality, horizontal, vertical,
tilted and reversed facets, translation and reflection, zero and invalid triangles, unused vertices, tiny and huge
coordinates, cancellation, wrong units, nonfinite values and unrepresentable outputs. Cross-check enclosures using a
separate higher-precision oracle, and exercise verified solid and sheet meshes with each volume-proof flag combination.
Test boundary-false refusal, the facet limit and its first refusal without expensive geometry construction.
