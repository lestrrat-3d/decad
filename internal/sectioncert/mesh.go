package sectioncert

import (
	"context"
	"errors"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/meshslice"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/sketch"
)

// MeshSection builds a bounded section of an exact mesh on an unshifted XY
// frame. The caller authenticates the mesh as the solid's exact boundary.
func MeshSection(ctx context.Context, verts []r3.Vec, tris [][3]int, frame r3.Frame) (
	*sketch.Sketch, *sketch.Profile, bool, error,
) {
	if frame.Origin().X != 0 || frame.Origin().Y != 0 ||
		frame.U() != (r3.Vec{X: 1}) || frame.V() != (r3.Vec{Y: 1}) || frame.N() != (r3.Vec{Z: 1}) {
		return nil, nil, false, nil
	}
	for i, v := range verts {
		if i%4096 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, nil, false, err
			}
		}
		if v.Z == frame.Origin().Z {
			return nil, nil, false, nil
		}
	}
	cut, err := meshslice.SliceExact(ctx, verts, tris, frame.Origin(), frame.N())
	if err != nil {
		if errors.Is(err, meshslice.ErrOpen) {
			return nil, nil, false, fmt.Errorf("%w: %s", decaderr.ErrUnsupported, err)
		}
		if errors.Is(err, meshslice.ErrRange) {
			return nil, nil, false, fmt.Errorf("%w: %s", decaderr.ErrNotFinite, err)
		}
		return nil, nil, false, err
	}
	if len(cut.Outlines) != 1 || len(cut.Outlines[0].Points) < 3 || len(cut.Outlines[0].Points) > 256 {
		return nil, nil, false, nil
	}
	points := cut.Outlines[0].Points
	polygon := make([]planePoint, len(points))
	scale := 1.0
	for i, point := range points {
		polygon[i] = planePoint{U: point.X, V: point.Y}
		scale = max(scale, math.Abs(point.X), math.Abs(point.Y))
	}
	// Each exact coordinate is rounded once; this also covers subnormals.
	delta := math.Nextafter(8*math.Ldexp(scale, -52), math.Inf(1))
	if math.IsInf(delta, 0) {
		return nil, nil, false, nil
	}
	s, p, err := ReconstructBoundedSection(ctx, polygon, frame, delta)
	if err != nil {
		if ctx.Err() != nil {
			return nil, nil, false, ctx.Err()
		}
		return nil, nil, false, nil
	}
	return s, p, true, nil
}
