package booleaneval

import (
	"math"

	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"

	"github.com/lestrrat-3d/decad/internal/coilshell"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/stitchflux"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// loadCoilWalls has bm read a coil operand's screw walls when a corner of the rim first asks for a surface
// (meshbool.BoolMesh.LoadSurfaces). name adds them to the operand's surfaces. The walls are optional evidence: where
// they cannot be read, their facets stay as held. Only the caller's meter and context end the read with an error. An
// operand that is no coil, or whose walls the operation already named, has nothing to read.
func loadCoilWalls(bm *meshbool.BoolMesh, body *topo.Body, named meshbool.ThreadWalls, name func(meshbool.ThreadWalls)) {
	cp, ok := body.Payload.(coilshell.Payload)
	if !ok {
		return
	}
	bm.LoadSurfaces = func(step func(int) error) error {
		if len(named) > 0 {
			if err := step(cp.FaceWork()); err != nil {
				return err
			}
			for _, f := range topobuild.Faces(body) {
				if len(f.Origins) == 1 {
					if _, ok := named[f.Origins[0]]; ok {
						return nil
					}
				}
			}
		}
		var stopped error
		walls, err := coilshell.WallsByRole(body, func(n int) error {
			stopped = step(n)
			return stopped
		})
		if stopped != nil {
			return stopped
		}
		if err == nil {
			name(walls)
		}
		return nil
	}
}

// trueSurfaces names the exact surface under each facet of an operand, for the corners of the rim
// (meshbool.TrueSurface). groups holds the result group of each source face in body order, and src each facet's
// source, counted from first. A plane or a cylinder is the tag the result keeps for that face, under the terms
// retainedPlaneOf and retainedCylinderOf set. A face with no tag and the one role of a groove's wall is a piece of that wall.
// The parts of a split face lie on the one surface split names for it, if any. name adds walls read later to the
// surfaces surface answers.
func trueSurfaces(walls meshbool.ThreadWalls, split meshbool.SplitSurfaces, groups []facetedrecord.Group, src []int,
	first int) (surface func(int) meshbool.TrueSurface, name func(meshbool.ThreadWalls)) {
	surfaces := make([]meshbool.TrueSurface, len(groups))
	name = func(walls meshbool.ThreadWalls) {
		for i, g := range groups {
			if g.Split != nil || g.Surface != nil || len(g.Origins) != 1 {
				continue
			}
			if s, ok := walls[g.Origins[0]]; ok {
				surfaces[i] = meshbool.TrueSurface{Screw: &s}
			}
		}
	}
	for i, g := range groups {
		if g.Split != nil {
			surfaces[i] = split[g.Split]
			continue
		}
		surfaces[i] = groupSurface(g)
	}
	name(walls)
	return func(facet int) meshbool.TrueSurface { return surfaces[src[facet]-first] }, name
}

// restsSurface reports that g keeps a torus or a cylinder, the only surfaces meshbool.BoolMesh.StatedSurfaceOf is read for.
func restsSurface(g facetedrecord.Group) bool {
	switch g.Surface.(type) {
	case surfacegeom.Torus, surfacegeom.Cylinder:
		return true
	}
	return false
}

// exactWall is the TrueWall of g's tag, nil where the tag states no exact curved surface.
func exactWall(g facetedrecord.Group) *topo.TrueWall {
	if _, plane := g.Surface.(surfacegeom.Plane); plane || tagSurface(g) == (meshbool.TrueSurface{}) {
		return nil
	}
	return &topo.TrueWall{Surface: g.Surface, Delta: g.AxialDelta}
}

// placedWall is the TrueWall of a built curved tag that a placement moved, from the departure the placement charges
// (facetedrecord.PlacedBuiltDeparture). That charge is at least 2·(2·shift)/r, for r the radius of a cylinder, a sphere or a
// torus's tube and shift how far the true patch may lie off the moved tag, so shift is at most a quarter of it times r.
func placedWall(tag surfacegeom.Surface, departure float64) *topo.TrueWall {
	var radius units.Value
	switch s := tag.(type) {
	case surfacegeom.Cylinder:
		radius = s.Radius
	case surfacegeom.Sphere:
		radius = s.Radius
	case surfacegeom.Torus:
		radius = s.Minor
	default:
		return nil
	}
	r, err := radius.In(units.Millimeter)
	if err != nil || !(r > 0) || !(departure < 1) {
		return nil
	}
	return &topo.TrueWall{Surface: tag, Delta: proofbound.ProductUpper(proofbound.ProductUpper(departure, r), 0.25)}
}

// groupSurface is the exact surface under group g: the one its TrueWall states, or else its tag's.
func groupSurface(g facetedrecord.Group) meshbool.TrueSurface {
	if g.TrueWall == nil {
		return tagSurface(g)
	}
	var out meshbool.TrueSurface
	switch {
	case g.TrueWall.Twist != nil:
		out = meshbool.TrueSurface{Twist: g.TrueWall.Twist, Delta: g.TrueWall.Delta}
	case g.TrueWall.Surface != nil:
		out = exactSurface(g.TrueWall.Surface, g.TrueWall.Delta)
	default:
		out = tagSurface(g)
	}
	var rims []meshbool.TrueRim
	for _, r := range g.TrueWall.Rims {
		if plane, ok := meshbool.SourcePlaneOfFrame(r.Plane.Frame, 0); ok {
			rims = append(rims, meshbool.TrueRim{Plane: plane, Curve: exactSurface(r.Curve, r.Delta)})
		}
	}
	if len(rims) > 0 {
		out.Rims = &rims
	}
	return out
}

// tagSurface is the exact surface g's own tag states.
func tagSurface(g facetedrecord.Group) meshbool.TrueSurface {
	var none meshbool.TrueSurface
	if !g.Retained || g.NormalBound != 0 || g.ExtentDelta != 0 ||
		g.Denoted != nil && !stitchflux.TagIsDenoted(stitchflux.TaggedFace{Denoted: g.Denoted, Surface: g.Surface}) {
		return none
	}
	delta := 0.0
	if g.HasAxialDelta {
		delta = g.AxialDelta
	}
	return exactSurface(g.Surface, delta)
}

// exactSurface is the surface of a tag that a true patch lies within delta of.
func exactSurface(surface surfacegeom.Surface, delta float64) meshbool.TrueSurface {
	var none meshbool.TrueSurface
	if !(delta >= 0) || math.IsInf(delta, 0) {
		return none
	}
	switch tag := surface.(type) {
	case surfacegeom.Plane:
		if plane, ok := meshbool.SourcePlaneOfFrame(tag.Frame, delta); ok {
			return meshbool.TrueSurface{Plane: &plane}
		}
	case surfacegeom.Cylinder:
		if radius, err := tag.Radius.In(units.Millimeter); err == nil {
			return meshbool.TrueSurface{Cylinder: &meshbool.SlabCylinder{Origin: tag.Origin, Axis: tag.Axis, Radius: radius, Delta: delta}}
		}
	case surfacegeom.Sphere:
		if radius, err := tag.Radius.In(units.Millimeter); err == nil {
			return meshbool.TrueSurface{Torus: &meshbool.TrueTorus{Center: tag.Center, Axis: r3.Vec{Z: 1}, Minor: radius, Delta: delta}}
		}
	case surfacegeom.Torus:
		major, errM := tag.Major.In(units.Millimeter)
		minor, err := tag.Minor.In(units.Millimeter)
		if errM == nil && err == nil && major > minor {
			return meshbool.TrueSurface{Torus: &meshbool.TrueTorus{Center: tag.Center, Axis: tag.Axis, Major: major, Minor: minor, Delta: delta}}
		}
	case surfacegeom.Cone:
		radius, errR := tag.Radius.In(units.Millimeter)
		half, errH := tag.HalfAngle.In(units.Radian)
		axis, ok := tag.Axis.Normalize()
		if errR != nil || errH != nil || !ok || !(half > 0 && half < math.Pi/2-0x1p-20) {
			return none
		}
		radial, ok := axis.Cross(leastAxis(axis)).Normalize()
		if !ok {
			return none
		}
		return meshbool.TrueSurface{Screw: &surfacegeom.Screw{Origin: tag.Origin, Axis: axis, Radial: radial, Turn: axis.Cross(radial),
			Rho1: radius, Rho2: radius + math.Sin(half), Z2: math.Cos(half), Delta: delta}}
	}
	return none
}

// leastAxis is the coordinate axis that lies most across v.
func leastAxis(v r3.Vec) r3.Vec {
	x, y, z := math.Abs(v.X), math.Abs(v.Y), math.Abs(v.Z)
	switch {
	case x <= y && x <= z:
		return r3.Vec{X: 1}
	case y <= z:
		return r3.Vec{Y: 1}
	}
	return r3.Vec{Z: 1}
}
