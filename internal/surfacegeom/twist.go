package surfacegeom

import "github.com/lestrrat-3d/r3"

// Twist is the exact surface a straight line sweeps when it slides along an axis square to it and turns about that axis by
// Lead radians per millimetre. At height zero over Origin the line lies square to Radial, at the distance Offset along it.
// It turns from Radial toward Turn. Axis, Radial and Turn are unit vectors square to each other.
type Twist struct {
	Origin, Axis, Radial, Turn r3.Vec
	Offset, Lead               float64
}
