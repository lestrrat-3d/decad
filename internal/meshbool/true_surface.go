package meshbool

import (
	"math"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
)

// TrueSurface is the exact plane, cylinder or screw surface that a facet's true piece lies on. At most one is set.
type TrueSurface struct {
	Plane    *SourcePlane
	Cylinder *SlabCylinder
	Screw    *surfacegeom.Screw
}

// slab is the set of points x with |normal·x − height| ≤ half, for a unit normal.
type slab struct {
	normal       r3.Vec
	height, half float64
}

// tangentSlab returns a slab, relative to at, that holds every point of facet f's true piece within reach of at. The
// piece lies on a surface F = 0 whose gradient g is known at that point, and F departs from its tangent there by at most
// K·reach²/2, for K the largest second derivative within reach. It reports false for a facet that names no exact surface.
func (bm *BoolMesh) tangentSlab(f int, at r3.Vec, reach float64) (slab, bool) {
	plane, delta, ok := bm.truePlane(f)
	if bm.TrueSurfaceOf != nil {
		s := bm.TrueSurfaceOf(f)
		switch {
		case s.Screw != nil:
			return screwSlab(s.Screw, at, reach)
		case s.Cylinder != nil:
			return cylinderTangent(s.Cylinder, at, reach)
		case s.Plane != nil:
			plane, delta, ok = s.Plane.plane, s.Plane.delta, true
		}
	}
	if !ok {
		return slab{}, false
	}
	float := func(d proof.Dyadic) float64 { x, _ := d.Float64(); return x }
	n := r3.Vec{X: float(plane.n[0]), Y: float(plane.n[1]), Z: float(plane.n[2])}
	unit, ok := n.Normalize()
	height := -float(plane.along(at)) / n.Len()
	return slab{normal: unit, height: height,
		half: proofbound.AbsSumUpper(delta, 4*cornerSlack*(coordinateSize(at)+math.Abs(height)))}, ok
}

// cylinderTangent is tangentSlab for F = ρ − Radius, whose second derivative is at most 1/ρ.
func cylinderTangent(c *SlabCylinder, at r3.Vec, reach float64) (slab, bool) {
	axis, ok := c.Axis.Normalize()
	from := at.Sub(c.Origin)
	away := from.Sub(axis.Scale(from.Dot(axis)))
	rho := away.Len()
	least := rho - 2*reach
	if !ok || !(least > 0) || !(c.Radius > 0) || !(c.Delta >= 0) {
		return slab{}, false
	}
	size := coordinateSize(at) + coordinateSize(c.Origin) + from.Len() + c.Radius
	return slab{normal: away.Scale(1 / rho), height: c.Radius - rho,
		half: proofbound.AbsSumUpper(c.Delta, bend(1/least, reach), 8*cornerSlack*size)}, true
}

// screwSlab is tangentSlab for a screw surface. In the half plane at angle θ about the axis the swept line has slid by
// Pitch·θ/2π, so with (a, b) the line's unit normal over (ρ, z)
//
//	F = a·(ρ − Rho1) + b·(z − Pitch·θ/2π − Z1).
//
// The second derivatives of ρ and θ are at most 1/ρ and 1/ρ². Turns lie b·Pitch apart in F, and the slab is that of the
// nearest, so the reach must stay short of half way to the next.
func screwSlab(s *surfacegeom.Screw, at r3.Vec, reach float64) (slab, bool) {
	from := at.Sub(s.Origin)
	r, t := from.Dot(s.Radial), from.Dot(s.Turn)
	rho := math.Hypot(r, t)
	least := rho - 2*reach
	dr, dz := s.Rho2-s.Rho1, s.Z2-s.Z1
	length := math.Hypot(dr, dz)
	if !(least > 0) || !(length > 0) || !(s.Delta >= 0) {
		return slab{}, false
	}
	a, b := -dz/length, dr/length
	lead := s.Pitch / (2 * math.Pi)
	f := a*(rho-s.Rho1) + b*(from.Dot(s.Axis)-lead*math.Atan2(t, r)-s.Z1)
	outward := s.Radial.Scale(r / rho).Add(s.Turn.Scale(t / rho))
	around := s.Turn.Scale(r / rho).Sub(s.Radial.Scale(t / rho))
	g := outward.Scale(a).Add(s.Axis.Scale(b)).Sub(around.Scale(b * lead / rho))
	steep := g.Len()
	if apart := math.Abs(b * s.Pitch); apart > 0 {
		f = math.Remainder(f, apart)
		most := math.Hypot(1, b*lead/least)
		if !(proofbound.AbsSumUpper(f, 2*most*reach, s.Delta) < apart/2) {
			return slab{}, false
		}
	}
	size := coordinateSize(at) + coordinateSize(s.Origin) + from.Len() + math.Abs(s.Rho1) + math.Abs(s.Z1) + math.Abs(s.Pitch)
	second := math.Abs(a)/least + math.Abs(b*lead)/(least*least)
	// The line's direction is known to the rounding of its ends over its length.
	half := proofbound.AbsSumUpper(s.Delta, bend(second, reach), 64*cornerSlack*size*max(1, size/length))
	return slab{normal: g.Scale(1 / steep), height: -f / steep, half: proofbound.DivUpper(half, steep*(1-cornerSlack))}, steep > 0
}

// bend is how far a function whose second derivative is at most second departs from its tangent within reach.
func bend(second, reach float64) float64 {
	return proofbound.ProductUpper(second*(1+cornerSlack)/2, proofbound.ProductUpper(reach, reach))
}

func coordinateSize(v r3.Vec) float64 { return max(math.Abs(v.X), math.Abs(v.Y), math.Abs(v.Z)) }
