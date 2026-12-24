package topo

import "github.com/lestrrat-3d/decad/internal/surfacegeom"

// TrueWall states the exact surface that the true patch of a face lies on, within Delta: Twist, a wall of a twisted sweep,
// or else Surface, a plane, a cylinder, a cone, a sphere or a torus, or neither where only Rims is known. A face keeps it
// when its held bound no longer proves a normal on its tag and a mesh Boolean drops the tag. It proves nothing about the
// held facets: only the corners of a later Boolean's rim read it (agent-docs/faceted-vertex-bounds-design.md §3.2.1). It is
// immutable, and groups and faces may share one.
type TrueWall struct {
	Surface surfacegeom.Surface
	Twist   *surfacegeom.Twist
	Delta   float64
	// Rims lists the curves the true patch meets some planes in.
	Rims []WallRim
}

// WallRim states that every point the true patch shares with Plane lies within Delta of Curve, a cylinder or a plane that
// stands square to Plane on the curve.
type WallRim struct {
	Plane surfacegeom.Plane
	Curve surfacegeom.Surface
	Delta float64
}
