// Package conesection states the curve where a plane that runs along a cone's axis meets the cone: one branch of a hyperbola
// (agent-docs/step-export-design.md "Hyperbola edges").
package conesection

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// Hyperbola is the branch Center + Along·Semi·√(1 + (x/Imag)²) + Across·x. Along and Across are unit vectors at right angles,
// and Semi and Imag are millimetres.
type Hyperbola struct {
	Center, Along, Across r3.Vec
	Semi, Imag            float64
}

// The most a plane may lean against a cone's axis, and the least distance from the axis, for Of to read a hyperbola.
const (
	maxLean = 0x1p-30
	minImag = 1e-6
)

// Of is the hyperbola where the plane meets the cone. ok is false for a plane that leans against the cone's axis or runs
// through it. A lean of at most maxLean is dropped, and Lean states it.
func Of(plane surfacegeom.Plane, cone surfacegeom.Cone) (Hyperbola, bool) {
	radius, errRadius := cone.Radius.In(units.Millimeter)
	angle, errAngle := cone.HalfAngle.In(units.Radian)
	if errRadius != nil || errAngle != nil || !(angle > 0 && angle < math.Pi/2) {
		return Hyperbola{}, false
	}
	slope := math.Tan(angle)
	across := plane.Frame.N().Sub(cone.Axis.Scale(plane.Frame.N().Dot(cone.Axis)))
	normal, ok := across.Normalize()
	if !ok || !(Lean(plane, cone) <= maxLean) {
		return Hyperbola{}, false
	}
	apex := cone.Origin.Sub(cone.Axis.Scale(radius / slope))
	far := plane.Frame.Origin().Sub(apex).Dot(normal)
	if far < 0 {
		normal, far = normal.Scale(-1), -far
	}
	if !(far > minImag) || math.IsInf(far, 0) {
		return Hyperbola{}, false
	}
	return Hyperbola{Center: apex.Add(normal.Scale(far)), Along: cone.Axis, Across: normal.Cross(cone.Axis),
		Semi: far / slope, Imag: far}, true
}

// Lean is the sine of the angle between the plane and the cone's axis.
func Lean(plane surfacegeom.Plane, cone surfacegeom.Cone) float64 {
	return math.Abs(plane.Frame.N().Dot(cone.Axis))
}

// Meeting is Of for the surfaces of the two faces beside an edge, in either order.
func Meeting(a, b surfacegeom.Surface) (Hyperbola, surfacegeom.Cone, bool) {
	plane, isPlane := a.(surfacegeom.Plane)
	cone, isCone := b.(surfacegeom.Cone)
	if !isPlane || !isCone {
		plane, isPlane = b.(surfacegeom.Plane)
		cone, isCone = a.(surfacegeom.Cone)
	}
	if !isPlane || !isCone {
		return Hyperbola{}, surfacegeom.Cone{}, false
	}
	h, ok := Of(plane, cone)
	return h, cone, ok
}

// Param is how far along Across p lies.
func (h Hyperbola) Param(p r3.Vec) float64 { return p.Sub(h.Center).Dot(h.Across) }

// At is the point at x.
func (h Hyperbola) At(x float64) r3.Vec {
	return h.Center.Add(h.Along.Scale(h.height(x))).Add(h.Across.Scale(x))
}

func (h Hyperbola) height(x float64) float64 { return h.Semi * math.Hypot(1, x/h.Imag) }

// Off bounds how far p lies from the branch, but for rounding.
func (h Hyperbola) Off(p r3.Vec) float64 { return p.Sub(h.At(h.Param(p))).Len() }

// Reach bounds how far the branch goes from Center between two of its points a and b: it bends one way, so it is nowhere
// farther along or across than at an end.
func (h Hyperbola) Reach(a, b r3.Vec) float64 {
	x := max(math.Abs(h.Param(a)), math.Abs(h.Param(b)))
	return x + h.height(x)
}

// Stretch is how much a distance can grow when it is read along the axis rather than across it, or the other way.
func (h Hyperbola) Stretch() float64 { return 1 + h.Semi/h.Imag + h.Imag/h.Semi }

// Bulge is the area between the branch from a to b and its chord, in the sense in which ½∮(u dv − v du) counts about the unit
// normal n of its plane.
func (h Hyperbola) Bulge(a, b, n r3.Vec) float64 {
	from, to := h.Param(a), h.Param(b)
	under := func(x float64) float64 {
		t := x / h.Imag
		return h.Semi * h.Imag / 2 * (t*math.Hypot(1, t) + math.Asinh(t))
	}
	area := (h.height(from)+h.height(to))/2*(to-from) - (under(to) - under(from))
	return area * math.Copysign(1, h.Across.Cross(h.Along).Dot(n))
}
