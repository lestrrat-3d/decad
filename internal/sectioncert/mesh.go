package sectioncert

import (
	"context"
	"errors"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/meshslice"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionframe"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/sketch"
)

// MeshSection builds a bounded section of an exact mesh on frame.
// The caller authenticates the mesh as the solid's exact boundary.
func MeshSection(ctx context.Context, verts []r3.Vec, tris [][3]int, frame r3.Frame) (
	*sketch.Sketch, []*sketch.Profile, bool, error,
) {
	cut, admitted, err := meshslice.FrameCuts(ctx, verts, tris, frame)
	if err != nil {
		if errors.Is(err, meshslice.ErrOpen) {
			return nil, nil, false, fmt.Errorf("%w: %s", decaderr.ErrUnsupported, err)
		}
		if errors.Is(err, meshslice.ErrRange) {
			return nil, nil, false, fmt.Errorf("%w: %s", decaderr.ErrNotFinite, err)
		}
		return nil, nil, false, err
	}
	if !admitted || len(cut) == 0 || len(cut) > 64 {
		return nil, nil, false, nil
	}
	polygons := make([][]planePoint, len(cut))
	exact := make([][]sectionframe.Point, len(cut))
	delta := 0.0
	uNorm := proofbound.DvLenUpper(proofarith.DyVec(frame.U()))
	vNorm := proofbound.DvLenUpper(proofarith.DyVec(frame.V()))
	count := 0
	for loop, ring := range cut {
		count += len(ring)
		if len(ring) < 3 || count > 2048 {
			return nil, nil, false, nil
		}
		polygons[loop] = make([]planePoint, len(ring))
		exact[loop] = make([]sectionframe.Point, len(ring))
		for i, world := range ring {
			point, ok := sectionframe.Coordinates(world, frame)
			if !ok {
				return nil, nil, false, nil
			}
			u, _ := point.U.Float64()
			v, _ := point.V.Float64()
			if math.IsInf(u, 0) || math.IsInf(v, 0) || math.IsNaN(u) || math.IsNaN(v) {
				return nil, nil, false, nil
			}
			polygons[loop][i] = planePoint{U: u, V: v}
			exact[loop][i] = point
			ue := proofarith.RationalFloatError(point.U, u)
			ve := proofarith.RationalFloatError(point.V, v)
			local := proofbound.AbsSumUpper(ue, ve)
			worldError := proofbound.AbsSumUpper(proofbound.ProductUpper(ue, uNorm), proofbound.ProductUpper(ve, vNorm))
			delta = max(delta, local, worldError)
		}
	}
	delta = proofbound.UpRound(delta)
	if math.IsInf(delta, 0) || math.IsNaN(delta) {
		return nil, nil, false, nil
	}
	regions, ok, err := meshRegions(ctx, exact, polygons)
	if err != nil || !ok {
		return nil, nil, false, err
	}
	s, profiles, err := reconstructMeshSections(ctx, polygons, regions, frame, delta)
	if err != nil {
		if ctx.Err() != nil {
			return nil, nil, false, ctx.Err()
		}
		return nil, nil, false, nil
	}
	return s, profiles, true, nil
}
