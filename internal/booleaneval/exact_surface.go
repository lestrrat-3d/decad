package booleaneval

import (
	"slices"
	"sync"

	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"

	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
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
	// The answer depends on the face alone, and the gate asks once per facet pair, so it is kept per face. The map is safe
	// for the workers of the rim passes: two that miss a face together may each build its answer, and both get the one
	// stored first. An answer is not written to after it is built.
	var read sync.Map // *topo.Face to meshbool.TrueSurface
	return func(facet int) meshbool.TrueSurface {
		if facet >= len(m.Source) || m.Source[facet] == nil {
			return meshbool.TrueSurface{}
		}
		f := m.Source[facet]
		if held, ok := read.Load(f); ok {
			return held.(meshbool.TrueSurface) //nolint:forcetypeassert // the map holds nothing else
		}
		_, displaced := walls[f]
		held, _ := read.LoadOrStore(f, exactFaceSurface(owner, f, prism, displaced))
		return held.(meshbool.TrueSurface) //nolint:forcetypeassert // the map holds nothing else
	}, !prism
}

// exactFaceSurface is exactSurfaces' answer for one face of owner.
func exactFaceSurface(owner *topo.Body, f *topo.Face, prism, displaced bool) meshbool.TrueSurface {
	var none meshbool.TrueSurface
	if displaced || f.InsetPlane || f.DenotationMayDiffer || f.ChordAllow != 0 {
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

// creaseLiesIn is meshbool.BoolMesh.CreaseLiesIn over m, a tessellation of owner, whose faces m names: every edge the
// two facets' faces share is a circle or an arc proven to be where its record puts it (a zero CurveBound), and that
// circle lies in plane. It is nil unless owner is a Revolve whose record states no displacement of its meridian or
// origin. A zero CurveBound does not count a junction blend's rounding (BlendDelta), and no other producer's curve
// bound is read here.
func creaseLiesIn(owner *topo.Body, m *topo.Mesh) func(f, g int, plane meshbool.SourcePlane) bool {
	rp, turned := owner.Payload.(revolveplan.Payload)
	if !turned || rp.ReadingDelta() != 0 || rp.OriginRest != (r3.Vec{}) {
		return nil
	}
	return func(f, g int, plane meshbool.SourcePlane) bool {
		if f >= len(m.Source) || g >= len(m.Source) || m.Source[f] == nil || m.Source[g] == nil {
			return false
		}
		held := false
		for _, loop := range m.Source[f].Loops {
			for _, use := range loop.CoEdges {
				e := use.Edge
				if e == nil || !slices.Contains(e.Faces, m.Source[g]) {
					continue
				}
				if !e.CurveBounded || e.CurveBound != 0 {
					return false
				}
				switch c := e.Curve.(type) {
				case surfacegeom.Circle3:
					held = plane.HoldsCircle(c.Center, c.Axis)
				case surfacegeom.Arc3:
					held = plane.HoldsCircle(c.Center, c.Axis)
				default:
					return false
				}
				if !held {
					return false
				}
			}
		}
		return held
	}
}
