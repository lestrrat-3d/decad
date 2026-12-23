package booleaneval

import (
	"math"

	"github.com/lestrrat-3d/units"

	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/stitchflux"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
)

// trueSurfaces names the exact surface under each facet of an operand, for the corners of a thread cut
// (meshbool.WithCornerCharge). groups holds the result group of each source face in body order, and src each facet's
// source, counted from first. A plane or a cylinder is the tag the result keeps for that face, under the terms
// retainedPlaneOf and retainedCylinderOf set. A face with no tag and the one role of a groove's wall is a piece of that wall.
func trueSurfaces(walls meshbool.ThreadWalls, groups []facetedrecord.Group, src []int, first int) func(int) meshbool.TrueSurface {
	surfaces := make([]meshbool.TrueSurface, len(groups))
	for i, g := range groups {
		surfaces[i] = groupSurface(g)
		if g.Surface == nil && len(g.Origins) == 1 {
			if s, ok := walls[g.Origins[0]]; ok {
				surfaces[i] = meshbool.TrueSurface{Screw: &s}
			}
		}
	}
	return func(facet int) meshbool.TrueSurface { return surfaces[src[facet]-first] }
}

func groupSurface(g facetedrecord.Group) meshbool.TrueSurface {
	var none meshbool.TrueSurface
	if !g.Retained || g.NormalBound != 0 || g.ExtentDelta != 0 ||
		g.Denoted != nil && !stitchflux.TagIsDenoted(stitchflux.TaggedFace{Denoted: g.Denoted, Surface: g.Surface}) {
		return none
	}
	delta := 0.0
	if g.HasAxialDelta {
		delta = g.AxialDelta
	}
	if !(delta >= 0) || math.IsInf(delta, 0) {
		return none
	}
	switch tag := g.Surface.(type) {
	case surfacegeom.Plane:
		if plane, ok := meshbool.SourcePlaneOfFrame(tag.Frame, delta); ok {
			return meshbool.TrueSurface{Plane: &plane}
		}
	case surfacegeom.Cylinder:
		if radius, err := tag.Radius.In(units.Millimeter); err == nil {
			return meshbool.TrueSurface{Cylinder: &meshbool.SlabCylinder{Origin: tag.Origin, Axis: tag.Axis, Radius: radius, Delta: delta}}
		}
	}
	return none
}
