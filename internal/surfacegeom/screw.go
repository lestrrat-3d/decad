package surfacegeom

import "github.com/lestrrat-3d/r3"

// Screw is the exact surface a straight line sweeps when it turns about an axis and slides along it by Pitch per turn.
// At angle zero the line runs in the half plane of Radial through (Rho1, Z1) and (Rho2, Z2), each a distance from the
// axis and a height over Origin along Axis. It turns from Radial toward Turn. Axis, Radial and Turn are unit vectors
// square to each other. Delta is the proven displacement of the true piece from it.
type Screw struct {
	Origin, Axis, Radial, Turn r3.Vec
	Rho1, Z1, Rho2, Z2         float64
	Pitch                      float64
	Delta                      float64
}
