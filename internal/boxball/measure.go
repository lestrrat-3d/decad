package boxball

import (
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/units"
)

func (p Payload) width(i int) proofbound.BoundedScalar {
	return proofbound.BoundedSub(exact(p.hi[i]), exact(p.lo[i]))
}

func (p Payload) diskArea() proofbound.BoundedScalar {
	r := exact(p.radius)
	return proofbound.BoundedMul(piScalar(), proofbound.BoundedMul(r, r))
}

func (p Payload) planeArea(i int, cut bool) proofbound.BoundedScalar {
	area := proofbound.BoundedMul(p.width((i+1)%3), p.width((i+2)%3))
	if cut {
		area = proofbound.BoundedSub(area, proofbound.BoundedMul(p.diskArea(), exact(1/float64(int(1)<<(p.supports-1)))))
	}
	return area
}

func (p Payload) sphereArea() proofbound.BoundedScalar {
	return proofbound.BoundedMul(p.diskArea(), exact(4-4/float64(int(1)<<p.supports)))
}

func measureArea(b *topo.Body, faces []*topo.Face) {
	area := exact(0)
	for _, f := range faces {
		area = proofbound.BoundedAdd(area, proofbound.MeasuredScalar(f.Area, f.AreaBound))
	}
	b.Area = measurement.Measurement{Value: units.SquareMillimeters(area.Value),
		Bound: units.SquareMillimeters(area.Bound), Exactness: measurement.ExactnessOf(area.Bound)}
}

// measureCut reads the ball less one octant. Its bounding box is the ball's: each of the ball's six axis points lies on
// the solid.
func (p Payload) measureCut(b *topo.Body, faces []*topo.Face) {
	sub, mul, div := proofbound.BoundedSub, proofbound.BoundedMul, proofbound.BoundedDiv
	measureArea(b, faces)
	r := exact(p.radius)
	volume := div(mul(p.sphereArea(), r), exact(3))
	b.Volume = measurement.CubicMillimeters(volume.Value, volume.Bound)
	// The octant's first moment about the centre is πr⁴/16 along each axis, and the full ball's is zero.
	moment := mul(mul(p.diskArea(), mul(r, r)), exact(1.0/16))
	var center [3]float64
	bound := 0.0
	for i := range 3 {
		at := sub(exact(p.center[i]), div(mul(moment, exact(float64(p.inward[i]))), volume))
		center[i], bound = at.Value, proofbound.AbsSumUpper(bound, at.Bound)
	}
	p.hull(b, center, bound, p.ballLo, p.ballHi)
}

func (p Payload) hull(b *topo.Body, center [3]float64, bound float64, lo, hi [3]float64) {
	b.Centroid = measurement.VecMeasurement{Value: xyz(center), Bound: units.Millimeters(bound), Exactness: measurement.ExactnessOf(bound)}
	b.Bounds = measurement.Box{Min: xyz(lo), Max: xyz(hi), Bound: units.Millimeters(0), Exactness: measurement.ExactnessOf(0)}
}

func (p Payload) measure(b *topo.Body, faces []*topo.Face) {
	add, sub, mul, div := proofbound.BoundedAdd, proofbound.BoundedSub, proofbound.BoundedMul, proofbound.BoundedDiv
	measureArea(b, faces)
	box := mul(mul(p.width(0), p.width(1)), p.width(2))
	// The exterior ball volume has the same spherical fraction as its area.
	gain := div(mul(p.sphereArea(), exact(p.radius)), exact(3))
	volume := add(box, gain)
	b.Volume = measurement.CubicMillimeters(volume.Value, volume.Bound)
	// The removed overlap's first moment about the centre is πr⁴/4 divided
	// by two for each other cut support. The full ball has zero moment there.
	r := exact(p.radius)
	moment := mul(mul(p.diskArea(), mul(r, r)), exact(1/float64(int(2)<<p.supports)))
	var center, lo, hi [3]float64
	bound := 0.0
	for i := range 3 {
		c := exact(p.center[i])
		mid := add(exact(p.lo[i]), mul(p.width(i), exact(0.5)))
		local := sub(mul(box, sub(mid, c)), mul(moment, exact(float64(p.inward[i]))))
		at := add(c, div(local, volume))
		center[i], bound = at.Value, proofbound.AbsSumUpper(bound, at.Bound)
		lo[i], hi[i] = min(p.lo[i], p.ballLo[i]), max(p.hi[i], p.ballHi[i])
	}
	p.hull(b, center, bound, lo, hi)
}
