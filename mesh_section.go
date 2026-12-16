package decad

import (
	"context"
	"errors"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/meshbody"
	"github.com/lestrrat-3d/decad/internal/meshslice"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// MeshSection is the cut of a closed [MeshBody] by a plane
// (agent-docs/section-outline-design.md §7).
type MeshSection struct {
	// Outline holds the loops, each point rounded to the nearest float from
	// the exact cut point. Outline.OffSurface is that rounding alone.
	Outline SectionOutline
	// Area is the area the loops enclose seen from the plane's normal: outer
	// loops positive, holes negative. It is computed from the exact cut points
	// and is exact for the mesh up to Bound.
	Area Measurement
	// Perimeter is the total length of every loop, holes included, from the
	// exact cut points.
	Perimeter Measurement
}

// Section cuts the closed mesh with plane (agent-docs/section-outline-design.md
// §7). The mesh is its own boundary, so the section is the mesh's exact
// section: a vertex's side of the plane is decided in exact arithmetic, a
// vertex on the plane counting as on the side of its normal, and the area and
// perimeter enclose the exact polygons' readings, each Exact when its Bound is
// zero. The loops follow [Body.SectionOutline]'s rules: an outer loop runs
// counter-clockwise seen from the tip of the plane's normal and a hole
// clockwise, and a plane that misses the mesh gives no loop and zero readings.
// Zero-area triangles add nothing. Where the mesh crosses itself, Area counts
// the overlap as [MeshBody.Volume] does. The readings describe the mesh only,
// not a body it was tessellated from.
//
// A nil mesh or context, or an invalid plane, is ErrDegenerate. A mesh that is
// not closed and consistently wound, or that is wound inside out, is
// ErrNotSolid. A reading that does not fit a float is ErrNotFinite, and a
// canceled context returns its error.
//
// Section reads the private vertices, triangles and report of m, which only
// this package holds, and passes them to meshslice.SliceExact.
func (m *MeshBody) Section(ctx context.Context, plane r3.Frame) (MeshSection, error) {
	if m == nil || ctx == nil || !plane.IsValid() {
		return MeshSection{}, fmt.Errorf(`%w: a mesh section needs a mesh body, context and valid plane`, ErrDegenerate)
	}
	if err := ctx.Err(); err != nil {
		return MeshSection{}, err
	}
	if !m.report.Closed {
		return MeshSection{}, fmt.Errorf(`%w: the mesh is not closed and consistently wound`, ErrNotSolid)
	}
	if m.report.Inverted {
		return MeshSection{}, fmt.Errorf(`%w: the mesh is wound inside out`, ErrNotSolid)
	}
	cut, err := meshslice.SliceExact(ctx, m.vertices, m.triangles, plane.Origin(), plane.N())
	switch {
	case errors.Is(err, meshslice.ErrOpen):
		return MeshSection{}, fmt.Errorf(`%w: %s`, ErrUnsupported, err)
	case errors.Is(err, meshslice.ErrRange):
		return MeshSection{}, fmt.Errorf(`%w: %s`, ErrNotFinite, err)
	case err != nil:
		return MeshSection{}, err
	}
	scale := max(meshslice.MaxAbs(cut.Outlines), meshslice.VertexMaxAbs(m.vertices))
	o := plane.Origin()
	scale = max(scale, o.X, o.Y, o.Z, -o.X, -o.Y, -o.Z)
	// The mesh bound is zero, so only the rounding of each point remains. The
	// floor covers subnormal coordinates, whose half ulp can exceed the
	// allowance at their scale.
	out := MeshSection{Outline: SectionOutline{Plane: plane,
		OffSurface: units.Millimeters(max(sectionRoundingUp(0, scale), math.SmallestNonzeroFloat64))}}
	out.Outline.Loops = slices.Grow(out.Outline.Loops, len(cut.Outlines))
	for _, outline := range cut.Outlines {
		out.Outline.Loops = append(out.Outline.Loops, outline.Points)
	}
	// Both readings are published as MeshBody.Area publishes its enclosure.
	value, bound, ok := meshbody.Interval(cut.AreaLow, cut.AreaHigh)
	if !ok {
		return MeshSection{}, fmt.Errorf(`%w: the section area is not representable`, ErrNotFinite)
	}
	out.Area = Measurement{Value: units.SquareMillimeters(value), Bound: units.SquareMillimeters(bound),
		Exactness: measurement.ExactnessOf(bound)}
	value, bound, ok = meshbody.Interval(cut.PerimeterLow, cut.PerimeterHigh)
	if !ok {
		return MeshSection{}, fmt.Errorf(`%w: the section perimeter is not representable`, ErrNotFinite)
	}
	out.Perimeter = Measurement{Value: units.Millimeters(value), Bound: units.Millimeters(bound),
		Exactness: measurement.ExactnessOf(bound)}
	return out, nil
}
