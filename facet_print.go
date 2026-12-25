package decad

import (
	"context"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/printfacet"
	"github.com/lestrrat-3d/units"
)

// FacetPrintRequest specifies the near-bed height band and squared downward ratio.
// BedHeightTolerance is a finite, nonnegative length; DownwardRatioSquared is
// finite and dimensionless, between zero and one inclusive.
type FacetPrintRequest struct {
	BedHeightTolerance   units.Value
	DownwardRatioSquared units.Value
}

// FacetPrintReading describes whole facets in the mesh's print pose.
type FacetPrintReading struct {
	BedHeightTolerance   units.Value
	DownwardRatioSquared units.Value
	MeshBound            units.Value
	MeshNearBedArea      Measurement
	MeshSteepFacetArea   Measurement
	MeshMaxDownwardRatio Measurement
}

// FacetPrintLimitError reports a facet count above the fixed work limit.
type FacetPrintLimitError struct{ Count, Limit int }

func (e *FacetPrintLimitError) Error() string {
	return fmt.Sprintf("%s: facet print reading has %d facets; limit %d", ErrUnsupported, e.Count, e.Limit)
}
func (e *FacetPrintLimitError) Unwrap() error { return ErrUnsupported }

// FacetPrintReading measures stored facets with +Z up. Near-bed and steep areas
// count whole facets; downward slopes exclude near-bed facets. The lowest
// referenced vertex sets the band. A downward facet is steep when the square
// of its vertical normal divided by its squared normal length strictly exceeds
// the requested ratio. A ratio of one describes a horizontal downward facet.
// A sheet's winding describes its positive side. Bounds enclose mesh quantities
// only, and MeshBound separately describes positional displacement. The mesh
// must have a verified boundary; otherwise this returns [ErrUnsupported]. This
// reading does not establish contact or a true-body area or slope. A mesh above
// 65,536 facets returns *FacetPrintLimitError. A nil receiver or context, invalid
// or empty geometry, or out-of-range ratio returns [ErrDegenerate]. Wrong units
// return [ErrUnitKind], a negative band [ErrNegativeMagnitude], and nonfinite
// requests or unrepresentable results [ErrNotFinite]. Cancellation is returned
// unchanged. ctx must not be a typed-nil context.
func (m *Mesh) FacetPrintReading(ctx context.Context, req FacetPrintRequest) (FacetPrintReading, error) {
	if m == nil || ctx == nil {
		return FacetPrintReading{}, fmt.Errorf("%w: nil mesh or context", ErrDegenerate)
	}
	if err := ctx.Err(); err != nil {
		return FacetPrintReading{}, err
	}
	if len(m.n.Triangles) > 65536 {
		return FacetPrintReading{}, &FacetPrintLimitError{Count: len(m.n.Triangles), Limit: 65536}
	}
	if len(m.n.Triangles) == 0 {
		return FacetPrintReading{}, fmt.Errorf("%w: no facets", ErrDegenerate)
	}
	if req.BedHeightTolerance.Kind() != units.Length || req.DownwardRatioSquared.Kind() != units.Dimensionless {
		return FacetPrintReading{}, ErrUnitKind
	}
	band, q := req.BedHeightTolerance.Base(), req.DownwardRatioSquared.Base()
	if math.IsInf(band, 0) || math.IsNaN(band) || math.IsInf(q, 0) || math.IsNaN(q) {
		return FacetPrintReading{}, ErrNotFinite
	}
	if band < 0 {
		return FacetPrintReading{}, ErrNegativeMagnitude
	}
	if q < 0 || q > 1 {
		return FacetPrintReading{}, ErrDegenerate
	}
	if !m.n.BoundaryOK {
		return FacetPrintReading{}, ErrUnsupported
	}
	// The adapter reads private node vertices and facets for the internal kernel.
	result, err := printfacet.Read(ctx, m.n.Vertices, m.n.Triangles, band, q)
	if err != nil {
		return FacetPrintReading{}, err
	}
	measure := func(iv printfacet.Interval, area bool) (Measurement, error) {
		value, bound, ok := iv.Float()
		if !ok {
			return Measurement{}, ErrNotFinite
		}
		exactness := Exact
		if bound != 0 {
			exactness = Approximate
		}
		if area {
			return Measurement{Value: units.SquareMillimeters(value), Bound: units.SquareMillimeters(bound), Exactness: exactness}, nil
		}
		return Measurement{Value: units.Scalar(value), Bound: units.Scalar(bound), Exactness: exactness}, nil
	}
	bed, err := measure(result.Bed, true)
	if err != nil {
		return FacetPrintReading{}, err
	}
	steep, err := measure(result.Steep, true)
	if err != nil {
		return FacetPrintReading{}, err
	}
	maximum, err := measure(result.Max, false)
	if err != nil {
		return FacetPrintReading{}, err
	}
	bound, err := m.n.SurfaceBound(ctx)
	if err != nil {
		return FacetPrintReading{}, err
	}
	return FacetPrintReading{BedHeightTolerance: req.BedHeightTolerance, DownwardRatioSquared: req.DownwardRatioSquared,
		MeshBound: units.Millimeters(bound), MeshNearBedArea: bed, MeshSteepFacetArea: steep, MeshMaxDownwardRatio: maximum}, nil
}
