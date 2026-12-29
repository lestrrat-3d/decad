package booleaneval

import (
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"

	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// exactSurfaces names the plane or the cylinder that holds the true piece of a facet of owner's mesh m, only where that
// is proven to the last bit (meshbool.BoolMesh.ExactSurfaceOf). A tag alone does not prove it: a build rounds the lift of
// its origin and states no departure for that. walls are owner's displaced walls.
//
//   - A flat face counts when its TruePlane is exact (planarFaceTruth).
//   - A face that chords a curve, or may denote another surface, does not count. The wall of a chamfered curved loft
//     has an exact plane, but the loft it stands for bulges out of it.
//   - A round wall counts on a prism, when a rim about the tag's origin has a proven bound of zero. That bound covers
//     the lift of the center, the tilt of the axis, the radius and the section's displacement.
//
// noCylinder reports that owner is not a prism, so the reader answers no facet with a cylinder
// (meshbool.BoolMesh.NoExactCylinder).
func exactSurfaces(owner *topo.Body, m *topo.Mesh, walls map[*topo.Face]struct{}) (surfaceOf func(facet int) meshbool.TrueSurface, noCylinder bool) {
	_, prism := owner.Payload.(prismrecord.Payload)
	return func(facet int) meshbool.TrueSurface {
		var none meshbool.TrueSurface
		if facet >= len(m.Source) || m.Source[facet] == nil {
			return none
		}
		f := m.Source[facet]
		if _, displaced := walls[f]; displaced || f.InsetPlane || f.DenotationMayDiffer || f.ChordAllow != 0 {
			return none
		}
		switch tag := f.Surface.(type) {
		case surfacegeom.Plane:
			if planarFaceTruth(owner, f).Exact() {
				return exactSurface(tag, 0)
			}
		case surfacegeom.Cylinder:
			if prism && exactRim(f, tag) {
				return exactSurface(tag, 0)
			}
		}
		return none
	}, !prism
}

// exactRim reports whether an edge of f is proven to lie exactly on a circle of the cylinder tag about its origin.
func exactRim(f *topo.Face, tag surfacegeom.Cylinder) bool {
	on := func(center, axis r3.Vec, radius units.Value) bool {
		return center == tag.Origin && radius == tag.Radius && (axis == tag.Axis || axis == tag.Axis.Scale(-1))
	}
	for _, loop := range f.Loops {
		for _, use := range loop.CoEdges {
			e := use.Edge
			if e == nil || !e.CurveBounded || e.CurveBound != 0 {
				continue
			}
			switch c := e.Curve.(type) {
			case surfacegeom.Circle3:
				if on(c.Center, c.Axis, c.Radius) {
					return true
				}
			case surfacegeom.Arc3:
				if on(c.Center, c.Axis, c.Radius) {
					return true
				}
			}
		}
	}
	return false
}
